// Stores control and release (W06 P1, docs/plans/W06-stores-and-release.md):
// the six acceptance cases of the plan, each with its hand calculation, plus
// the actions, the start-up resolution of the store -> weapon mapping and a
// snapshot in the middle of a ripple.
//
// The stores of data/fm name the weapon they launch (kestrel -> kestrel; the
// merlin store and the tank launch nothing yet). The cases that need a round
// that falls and does nothing else map the MERLIN store to test_round with
// Flight::arm's replacement list, in the test: no data file is added.
#include "test_harness.hpp"

#include <viper/fm/f16.hpp>
#include <viper/flight/f16_vehicle.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/replay.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>

#include <array>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace viper;
namespace fl = viper::flight;
namespace wp = viper::weapons;
using fm::Store;

namespace {

std::filesystem::path data_dir() {
    return std::filesystem::path(VIPER_DATA_DIR);
}

using Loadout = std::array<Store, fm::kStations>;

// Station numbers in the plan are 1 to 9; indices here are 0 to 8.
constexpr Loadout tips(Store s) {
    return {s,
            Store::kNone,
            Store::kNone,
            Store::kNone,
            Store::kNone,
            Store::kNone,
            Store::kNone,
            Store::kNone,
            s};
}
constexpr Loadout four(Store s) {
    return {s, s, Store::kNone, Store::kNone, Store::kNone, Store::kNone, Store::kNone, s, s};
}

struct Options {
    bool airborne = true;
    std::vector<fl::StoreWeapon> replace{{Store::kMerlin, "test_round"}};
};

// The jet in the air (or on the runway) with a loadout, in a Session: armed
// with the session's library and event buffer, the munition system after the
// jet in the Physics order (a round spawned by the jet's step is stepped in
// its spawn tick).
struct Rig {
    sim::World world{0x57A6};
    Options options;
    session::Session session;
    wp::WeaponLibrary& library = session.library;
    sim::EventBuffer& events = session.events;

    explicit Rig(const Loadout& loadout, const Options& o = {}, bool populate = true)
        : options(o), session(world, data_dir(), nullptr, options.replace) {
        if (populate) {
            fl::Spawn spawn;
            spawn.loadout = loadout;
            spawn.lat_deg = 36.5;
            spawn.lon_deg = -115.5;
            if (o.airborne) {
                spawn.altitude = 3000.0;
                spawn.tas = 200.0;
            }
            session.flight.populate(world, spawn);
        }
    }

    void run(sim::Tick ticks) { world.run_until(world.tick() + ticks); }
    // The rail seeker's display cache (the JetView seeker fields) refreshes on
    // the Systems group's due ticks, not every Physics tick (W10b P4, review
    // 160 m2): the evaluation is raycasts and the display runs at the seeker's
    // own 100 Hz. Step one full Systems period so a state change (arm, select,
    // designation, target move) has landed in JetView before it is read.
    void run_systems() { run(sim::divisor(sim::RateGroup::Systems)); }
    // A command for the tick about to run.
    void send(sim::CommandType type, std::uint32_t target, double value) {
        CHECK(world.submit({world.tick(), type, target, value}));
    }
    [[nodiscard]] fl::JetView view() const { return session.flight.view(world); }
    [[nodiscard]] std::size_t munition_count() const {
        std::size_t n = 0;
        world.ecs().each_chunk<wp::MunitionBody>(
            [&](std::uint32_t k, const sim::Entity*, const wp::MunitionBody*) { n += k; });
        return n;
    }
    [[nodiscard]] const fm::StoresState& stores() const { return session.flight.jet().stores(); }
    // The jet's mass properties now (what the next step integrates with).
    [[nodiscard]] fm::MassProperties mass() const {
        const fm::F16& jet = session.flight.jet();
        return fm::mass_properties(jet.data().mass, jet.data().aero->geometry(), jet.fuel(),
                                   jet.data().stores, jet.stores());
    }
};

void arm_and_select(Rig& r, std::uint32_t station) {
    r.send(fl::command::kMasterArm, 0, 1.0);
    r.send(fl::command::kSelectStation, station, 0.0);
}

std::size_t loaded_count(const fm::StoresState& s) {
    std::size_t n = 0;
    for (const Store k : s.store) {
        n += k != Store::kNone ? 1 : 0;
    }
    return n;
}

}  // namespace

// --- 1. mass and balance on the release tick -------------------------------------

VIPER_TEST("stores: a release from the left tip changes mass and lateral CG on that tick") {
    Rig r(tips(Store::kMerlin));
    r.run(400);
    const fm::F16& jet = r.session.flight.jet();
    const double merlin = jet.data().stores[Store::kMerlin].mass;  // 150 kg (invented, tuning)
    const double y_right = jet.data().stores.station[8].y;         // the right tip, m
    CHECK(merlin == 150.0);

    // Before: one missile on each tip, the CG exactly on the plane of
    // symmetry (the two arms are exact negatives, the masses equal).
    const double m0 = r.view().data.mass;
    CHECK(r.mass().cg_right == 0.0);

    // The release tick: arm, select the left tip, release (all stamped for it).
    arm_and_select(r, 0);
    r.send(fl::command::kRelease, 0, 1.0);
    r.run(1);

    // After that one step: the left store is gone, the right one is not.
    CHECK(r.stores().store[0] == Store::kNone);
    CHECK(r.stores().store[8] == Store::kMerlin);
    CHECK(r.view().refusal == fl::refusal::kNone);
    // Mass: down by the store's mass; the one step also burned fuel, at most
    // 0.05 kg (idle to afterburner is under 20 kg/s, times 2.5 ms).
    const double dm = m0 - r.view().data.mass;
    CHECK(std::abs(dm - merlin) < 0.05);
    // Lateral CG: the right missile alone, cy = m * y / M, to the right (+).
    // The model's own M (the clean jet and its fuel plus the 150 kg).
    const fm::MassProperties after = r.mass();
    const double want = merlin * y_right / after.m;
    CHECK(after.cg_right > 0.0);
    CHECK(std::abs(after.cg_right - want) < 1e-12);
    std::printf("  left tip released: mass -%.2f kg, CG %.3f m right\n", dm, after.cg_right);
    // The jet can see it: the next station to fire is the other tip.
    CHECK(r.view().selected_station == 8);
    CHECK(r.view().stores[0] == Store::kNone && r.view().stores[8] == Store::kMerlin);
    CHECK(r.munition_count() == 1);
}

// --- 2. every refusal returns its reason and changes nothing ---------------------

namespace {

// What a refusal must leave alone: the stores, the selection and arm state,
// the number of entities, munitions and events, and the time of the last release.
struct Observed {
    Loadout stores;
    std::uint8_t selected;
    bool armed;
    std::size_t entities;
    std::size_t munitions;
    std::size_t events;
    // The whole StoresControl but last_refusal, the one field a refusal may
    // write (and the ripple, which a refusal ends: tests start without one).
    fl::StoresControl control;
};

Observed observe(Rig& r) {
    fl::StoresControl sc;
    r.world.ecs().each<fl::StoresControl>([&](sim::Entity, fl::StoresControl& c) { sc = c; });
    sc.last_refusal = fl::refusal::kNone;
    return {r.stores().store,
            r.view().selected_station,
            r.view().master_arm,
            r.world.ecs().alive_count(),
            r.munition_count(),
            r.events.size(),
            sc};
}

bool same_control(const fl::StoresControl& a, const fl::StoresControl& b) {
    // Every saved field, through the component's own field list.
    std::vector<std::uint64_t> x;
    std::vector<std::uint64_t> y;
    fl::StoresControl::fields(a, [&](const char*, const auto& f) { x.push_back(f); });
    fl::StoresControl::fields(b, [&](const char*, const auto& f) { y.push_back(f); });
    return !x.empty() && x == y;
}

bool same(const Observed& a, const Observed& b) {
    return a.stores == b.stores && a.selected == b.selected && a.armed == b.armed &&
           a.entities == b.entities && a.munitions == b.munitions && a.events == b.events &&
           same_control(a.control, b.control);
}

// Presses the trigger and checks the answer `reason` and that nothing changed.
// `count` is what the press asks the ripple to carry (kRelease's target): a
// refused ripple press must change no more than a refused single press.
void refused(Rig& r, std::uint8_t reason, const char* what, std::uint32_t count = 0) {
    const Observed before = observe(r);
    r.send(fl::command::kRelease, count, 1.0);
    r.run(1);
    const bool ok = r.view().refusal == reason && same(before, observe(r));
    if (!ok) {
        std::printf("  refusal case '%s': reason %u, wanted %u\n", what,
                    static_cast<unsigned>(r.view().refusal), static_cast<unsigned>(reason));
    }
    CHECK(ok);
    r.send(fl::command::kRelease, 0, 0.0);  // let go of the trigger
    r.run(1);
}

// A target entity for the rail seeker to evaluate (W10b P4): the kinematics
// and the signature the sensor functions read, nothing else. The aspect is
// uniform ({1, 1, 1}), so the attitude does not decide the signal; the
// attitude rides along as the jet's, the sane default.
sim::Entity make_target(sim::World& world, const sim::Vec3& ecef, double heat = 100.0) {
    sim::Ecs& ecs = world.ecs();
    const sim::Entity e = ecs.create<world::Kinematics, world::Signature>();
    world::Kinematics& k = ecs.get<world::Kinematics>(e);
    world::Signature& s = ecs.get<world::Signature>(e);
    k.ecef = ecef;
    k.attitude = sim::Quat{};
    s.heat = heat;
    s.heat_aspect = {1.0, 1.0, 1.0};
    s.category = world::category::kAir;
    s.side = 1;
    return e;
}

// Designates `target` on the jet — what the radar or a pre-launch seeker
// writes — and returns the jet's Designation for further writes (null if the
// jet lacks one). The pointer is fetched after the caller's entity creation:
// a new entity may have moved the chunk storage.
world::Designation* designate(sim::World& world, sim::Entity target) {
    world::Designation* d = nullptr;
    world.ecs().each<fl::StoresControl, world::Designation>(
        [&](sim::Entity, fl::StoresControl&, world::Designation& des) { d = &des; });
    if (d != nullptr) {
        d->target = world.ecs().sim_id(target);
        d->kind = world::designation::kTrack;
    }
    return d;
}

// The jet's nose and a square axis: the rail seeker's boresight is the nose
// (the launch attitude's body x), and the tests place targets at known
// angles from it (a nose*5 + side direction is atan(1/5) = 0.197 rad off,
// nose + side is 45 deg — inside and outside the kestrel's 0.4 rad
// max_off_boresight).
sim::Vec3 jet_nose(const fm::F16& jet) {
    return sim::rotate(jet.state().attitude, {1.0, 0.0, 0.0});
}
sim::Vec3 jet_side(const fm::F16& jet) {
    return sim::rotate(jet.state().attitude, {0.0, 1.0, 0.0});
}

}  // namespace

VIPER_TEST("stores: each refusal gives its reason and changes nothing") {
    // Safe: the master arm is off (the default), a station is selected.
    {
        Rig r(tips(Store::kMerlin));
        r.send(fl::command::kSelectStation, 0, 0.0);
        r.run(1);
        CHECK(!r.view().master_arm && r.view().selected_station == 0);
        refused(r, fl::refusal::kSafe, "safe", 4);
        // ... and armed with the same selection it goes: the refusal was the arm.
        r.send(fl::command::kMasterArm, 0, 1.0);
        r.send(fl::command::kRelease, 0, 1.0);
        r.run(1);
        CHECK(r.view().refusal == fl::refusal::kNone && r.munition_count() == 1);
    }
    // No station selected: nothing is selected until the pilot picks one.
    {
        Rig r(tips(Store::kMerlin));
        r.send(fl::command::kMasterArm, 0, 1.0);
        r.run(1);
        CHECK(r.view().selected_station == fl::kNoStation);
        refused(r, fl::refusal::kNoSelection, "no station");
    }
    // Empty: station 3 holds nothing.
    {
        Rig r(tips(Store::kMerlin));
        arm_and_select(r, 2);
        r.run(1);
        refused(r, fl::refusal::kEmpty, "empty", 4);
    }
    // Weight on wheels: on the runway with the stores loaded.
    {
        Options o;
        o.airborne = false;
        Rig r(tips(Store::kMerlin), o);
        arm_and_select(r, 0);
        r.run(1);
        CHECK(r.view().data.weight_on_wheels);
        refused(r, fl::refusal::kOnGround, "weight on wheels");
    }
    // Too soon: the second release inside the minimum interval (80 ticks).
    // The first goes at tick t; at t + 79 the second is one tick short, at
    // t + 80 it goes.
    for (const sim::Tick later : {sim::Tick{79}, sim::Tick{80}}) {
        Rig r(tips(Store::kMerlin));
        arm_and_select(r, 0);
        const sim::Tick t = r.world.tick();
        r.send(fl::command::kRelease, 0, 1.0);
        r.run(1);
        r.send(fl::command::kRelease, 0, 0.0);
        r.world.run_until(t + later);
        CHECK(r.munition_count() == 1 && r.view().selected_station == 8);
        if (later == 79) {
            refused(r, fl::refusal::kTooSoon, "too soon");
        } else {
            r.send(fl::command::kRelease, 0, 1.0);
            r.run(1);
            CHECK(r.view().refusal == fl::refusal::kNone && r.munition_count() == 2);
        }
    }
    // No weapon: a store that launches nothing (the tank), an unarmed world,
    // and a store whose weapon is empty in the data (merlin).
    {
        Loadout tank{};
        tank[3] = Store::kTank370;
        Rig r(tank);
        arm_and_select(r, 3);
        r.run(1);
        refused(r, fl::refusal::kNoWeapon, "tank");
    }
    {
        Options o;  // no armament connected: every store launches nothing
        o.replace = {{Store::kKestrel, ""}, {Store::kMerlin, ""}, {Store::kTank370, ""}};
        Rig r(tips(Store::kMerlin), o);
        arm_and_select(r, 0);
        r.run(1);
        refused(r, fl::refusal::kNoWeapon, "no armament");
    }
    {
        Options o;
        o.replace = {};  // the data: merlin has no weapon yet
        Rig r(tips(Store::kMerlin), o);
        arm_and_select(r, 0);
        r.run(1);
        refused(r, fl::refusal::kNoWeapon, "merlin without a weapon");
    }
}

namespace {

// Spawns airborne and holds the stick until the load factor is outside the
// release limits; returns the achieved nz.
double pull(Rig& r, double stick) {
    for (int i = 0; i < 400; ++i) {
        r.send(fl::command::kAxis, fl::axis::kPitch, stick);
        r.run(1);
    }
    return r.view().data.nz;
}

}  // namespace

VIPER_TEST("stores: a release outside the load factor limits is refused, inside it goes") {
    {
        Rig r(tips(Store::kMerlin));
        arm_and_select(r, 0);
        r.run(1);
        const double nz = pull(r, 1.0);  // full back stick
        std::printf("  pulled to %.1f g\n", nz);
        CHECK(nz > fl::kReleaseNzMax);
        refused(r, fl::refusal::kLoadFactor, "pulling");
    }
    {
        Rig r(tips(Store::kMerlin));
        arm_and_select(r, 0);
        r.run(1);
        const double nz = pull(r, -1.0);  // full forward stick
        std::printf("  pushed to %.1f g\n", nz);
        CHECK(nz < fl::kReleaseNzMin);
        refused(r, fl::refusal::kLoadFactor, "pushing");
    }
    {
        Rig r(tips(Store::kMerlin));  // level flight is 1 g
        arm_and_select(r, 0);
        r.run(1);
        CHECK(r.view().data.nz > fl::kReleaseNzMin && r.view().data.nz < fl::kReleaseNzMax);
    }
}

VIPER_TEST("stores: a seeker weapon needs the rail seeker in Track, a ballistic one does not") {
    // KESTREL (infrared seeker) on station 2, from the data: store -> weapon.
    Loadout l{};
    l[1] = Store::kKestrel;
    Options o;
    o.replace = {};
    Rig r(l, o);
    arm_and_select(r, 1);
    r.run(1);
    refused(r, fl::refusal::kNoLock, "no designated target");
    world::Designation* d = nullptr;
    r.world.ecs().each<fl::StoresControl, world::Designation>(
        [&](sim::Entity, fl::StoresControl&, world::Designation& des) { d = &des; });
    CHECK(d != nullptr);
    if (d == nullptr) {
        return;
    }
    // A designation with no entity behind it is not a lock: the seeker sees
    // nothing to evaluate, so the release stays refused (W10b P4: Track, not
    // merely a designated target — a ground-point designation names no entity).
    d->kind = world::designation::kTrack;
    refused(r, fl::refusal::kNoLock, "designated, no entity");
    // A designation of a target the seeker can lock (2 km ahead of the jet,
    // hot enough for a signal ~20x the sensitivity) releases, and the round
    // is the data's kestrel.
    const fm::BodyState& s = r.session.flight.jet().state();
    const sim::Vec3 forward = sim::rotate(s.attitude, {1.0, 0.0, 0.0});
    const sim::Entity target = make_target(r.world, s.position + forward * 2000.0);
    // Re-fetch the designation: the new entity may have moved the chunk storage.
    d = nullptr;
    r.world.ecs().each<fl::StoresControl, world::Designation>(
        [&](sim::Entity, fl::StoresControl&, world::Designation& des) { d = &des; });
    CHECK(d != nullptr);
    if (d == nullptr) {
        return;
    }
    d->target = r.world.ecs().sim_id(target);
    d->kind = world::designation::kTrack;
    r.send(fl::command::kRelease, 0, 1.0);
    r.run(1);
    CHECK(r.view().refusal == fl::refusal::kNone);
    CHECK(r.munition_count() == 1);
    const auto kestrel = r.library.find("kestrel");
    CHECK(kestrel.has_value());
    r.world.ecs().each<wp::MunitionBody>(
        [&](sim::Entity, wp::MunitionBody& b) { CHECK(b.type == kestrel.value_or(65535)); });
}

// --- W10b P4: the pre-launch (rail) seeker ---------------------------------------

VIPER_TEST("stores: the rail seeker is alive only when the station is selected and armed") {
    // KESTREL on station 2 and a merlin mapped to test_missile (SeekerKind::
    // None, ir_sensitivity 0, Air mask) on station 3, from the data.
    Loadout l{};
    l[1] = Store::kKestrel;
    l[2] = Store::kMerlin;
    Options o;
    o.replace = {{Store::kMerlin, "test_missile"}};
    Rig r(l, o);
    const auto kestrel = r.library.find("kestrel");
    CHECK(kestrel.has_value());
    const double sensitivity = r.library[*kestrel].seeker.ir.sensitivity;
    CHECK(sensitivity > 0.0);

    // Safe, nothing selected: the seeker is not alive, the view shows nothing.
    r.run_systems();
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_signal == 0.0);
    CHECK(r.view().seeker_threshold == 0.0);

    // Armed, nothing selected: still not alive. The threshold is the only
    // field that separates dead from alive here (an alive seeker with nothing
    // designated also shows no lock and no signal), so it is asserted too
    // (review 160 m4).
    r.send(fl::command::kMasterArm, 0, 1.0);
    r.run_systems();
    CHECK(r.view().selected_station == fl::kNoStation);
    CHECK(!r.view().seeker_locked && r.view().seeker_signal == 0.0);
    CHECK(r.view().seeker_threshold == 0.0);

    // Armed and selected on the kestrel: alive. Nothing designated: the head
    // sits on boresight, no signal, and the threshold is the weapon's plain
    // sensitivity (what the in-flight evaluation reports for a head with
    // nothing in view).
    arm_and_select(r, 1);
    r.run_systems();
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_signal == 0.0);
    CHECK(r.view().seeker_threshold == sensitivity);

    // Selected and alive, then master arm off: dead again, threshold back to
    // 0. This is the case where the master_arm check in update_rail_seeker is
    // the deciding gate (the release path has its own kSafe), so it is what
    // pins that check (review 160 m4).
    r.send(fl::command::kMasterArm, 0, 0.0);
    r.run_systems();
    CHECK(!r.view().master_arm);
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_threshold == 0.0);

    // Armed again, and a selected empty station: nothing launchable there, not
    // alive (threshold 0, the dead/alive separator).
    r.send(fl::command::kMasterArm, 0, 1.0);
    r.send(fl::command::kSelectStation, 0, 0.0);  // station 1 holds nothing here
    r.run_systems();
    CHECK(!r.view().seeker_locked && r.view().seeker_signal == 0.0);
    CHECK(r.view().seeker_threshold == 0.0);

    // A ballistic station: armed and selected on a weapon that carries no
    // infrared seeker (the merlin store, mapped to test_missile —
    // SeekerKind::None, ir_sensitivity 0, Air mask), with a hot designated
    // Air target ahead. Not alive: the kind gate keeps it out of the infrared
    // model, where sensitivity 0 would lock any hot source (review 160 m1/m4).
    // (Both shipped None-seeker weapons carry max_off_boresight 0, so the cone
    // gate independently blocks any lock; the fixture a dropped kind gate would
    // need a usable cone to be caught by is noted in the fix report.)
    r.send(fl::command::kSelectStation, 2, 0.0);  // station 3 holds the merlin
    const fm::F16& jet = r.session.flight.jet();
    const sim::Entity hot = make_target(r.world, jet.state().position + jet_nose(jet) * 2000.0);
    world::Designation* dh = designate(r.world, hot);
    CHECK(dh != nullptr);
    if (dh == nullptr) {
        return;
    }
    r.run_systems();
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_threshold == 0.0);
}

VIPER_TEST("stores: the rail seeker slaves to the designation inside the cone, locks only what it can see") {
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig r(l);
    arm_and_select(r, 1);
    r.run(1);
    const fm::F16& jet = r.session.flight.jet();
    const sim::Vec3 nose = jet_nose(jet);
    const sim::Vec3 side = jet_side(jet);
    const fm::BodyState& s = jet.state();

    // A target 2 km away, hot (signal ~20x the sensitivity at 2 km).
    const sim::Entity target = make_target(r.world, s.position + nose * 2000.0);
    world::Designation* d = designate(r.world, target);
    CHECK(d != nullptr);
    if (d == nullptr) {
        return;
    }

    // Outside the slaving cone (45 deg off the nose, well past the data's
    // 0.4 rad): the head stays on boresight, the target is not evaluated —
    // no signal, no lock, however hot it is.
    r.world.ecs().get<world::Kinematics>(target).ecef = s.position + sim::normalized(nose + side) * 2000.0;
    r.run_systems();
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_signal == 0.0);

    // Inside the cone (atan(1/5) = 0.197 rad off the nose) and lockable:
    // slaved to the designation and locked — the signal strictly above the
    // threshold.
    r.world.ecs().get<world::Kinematics>(target).ecef =
        s.position + sim::normalized(nose * 5.0 + side) * 2000.0;
    r.run_systems();
    CHECK(r.view().seeker_locked);
    CHECK(r.view().seeker_signal > r.view().seeker_threshold);

    // The same target, far (8 km, drone heat): designated and in the cone,
    // but the signal has fallen below the sensitivity — not lockable, no
    // Track. (The 1/r^2 falloff and the atmosphere loss: ~2e-7 against the
    // 1e-6 sensitivity.)
    r.world.ecs().get<world::Kinematics>(target).ecef = s.position + nose * 8000.0;
    r.world.ecs().get<world::Signature>(target).heat = 25.0;
    r.run_systems();
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_signal < r.view().seeker_threshold);

    // Designated, in the cone, but not lockable: the release stays refused —
    // Track, not merely a designation (the counterpart of the test above:
    // allowed with a lock, refused without).
    refused(r, fl::refusal::kNoLock, "designated, not lockable");
}

VIPER_TEST("stores: the rail seeker refuses a category the weapon's seeker does not admit") {
    // KESTREL on station 2, from the data: store -> weapon. Its target mask is
    // Air only (target_categories 1).
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig r(l);
    arm_and_select(r, 1);
    r.run(1);
    const fm::F16& jet = r.session.flight.jet();
    // A hot Ground target in the cone, 2 km ahead: the in-flight seeker would
    // drop it at its first update (is_candidate, seeker.cpp), so the rail
    // seeker must not lock it either (review 160 M1) — no wasted round.
    const sim::Entity target = make_target(r.world, jet.state().position + jet_nose(jet) * 2000.0);
    r.world.ecs().get<world::Signature>(target).category = world::category::kGround;
    world::Designation* d = designate(r.world, target);
    CHECK(d != nullptr);
    if (d == nullptr) {
        return;
    }
    // A full Systems period: the evaluation (and the category check) only runs
    // on a due tick, so the read below is of the post-designation state, not
    // the stale pre-designation cache.
    r.run_systems();
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_signal == 0.0);  // not evaluated at all
    refused(r, fl::refusal::kNoLock, "designated, category not admitted");
}

// W10b P4 (review 160 m5): looking down at a cluttered surface raises the
// threshold. The rail seeker's threshold is sensors::ir_threshold — the
// sensitivity times the clutter of the ground the look ray meets behind the
// source — not the plain sensitivity. Replacing ir_threshold with the plain
// sensitivity at f16_vehicle.cpp ~482 would make the first check below fail
// (threshold == sensitivity), so it is what pins that line.
VIPER_TEST("stores: looking down at cluttered ground raises the rail seeker's threshold") {
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig r(l);
    arm_and_select(r, 1);
    r.run_systems();
    const fm::F16& jet = r.session.flight.jet();
    const sim::Vec3 nose = jet_nose(jet);
    const sim::Vec3 down = sim::rotate(jet.state().attitude, {0.0, 0.0, 1.0});
    // 0.354 rad below the nose (body z is down; inside the data's 0.4 rad
    // cone), 6 km out and hot: the look ray extended past the target meets the
    // level ground (the test plane is Bare, clutter 1.2), so the threshold is
    // the sensitivity times the clutter — above the plain sensitivity.
    const sim::Vec3 dir = sim::normalized(nose + down * 0.37);
    const sim::Entity target = make_target(r.world, jet.state().position + dir * 6000.0);
    world::Designation* d = designate(r.world, target);
    CHECK(d != nullptr);
    if (d == nullptr) {
        return;
    }
    r.run_systems();
    const auto kestrel = r.library.find("kestrel");
    CHECK(kestrel.has_value());
    const double sensitivity = r.library[*kestrel].seeker.ir.sensitivity;
    CHECK(r.view().seeker_threshold > sensitivity);
    // The clutter raised the bar but did not close it: the target is hot
    // enough to lock above the raised threshold too.
    CHECK(r.view().seeker_locked);
    CHECK(r.view().seeker_signal > r.view().seeker_threshold);
}

// --- W10b P4b: boresight self-acquisition ----------------------------------------

// Nothing in the live game writes Designation, so before P4b an infrared
// weapon could never lock or release in the real game: with no valid
// designation inside the slaving cone the head must scan for a lockable
// source itself (the plan: "axis slaved to boresight, or to the jet's
// `Designation` if within `max_off_boresight"").
VIPER_TEST("stores: the rail seeker self-acquires with no designation, strongest first") {
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig r(l);
    arm_and_select(r, 1);
    r.run(1);
    const fm::F16& jet = r.session.flight.jet();
    const sim::Vec3 nose = jet_nose(jet);
    const sim::Vec3 side = jet_side(jet);
    const fm::BodyState& s = jet.state();

    // No designation and nothing in the world but the jet: the scan has no
    // candidate (the launching jet is not its own target), no lock.
    r.run_systems();
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_signal == 0.0);

    // Two hot targets inside the cone, nothing designated: the weaker one is
    // first in the ECS order (created first), the stronger one dead ahead at
    // half the range and four times the heat — sixteen times the signal
    // (heat / range^2). The scan must pick the strongest lockable, not the
    // first it meets.
    const sim::Entity weak =
        make_target(r.world, s.position + sim::normalized(nose * 5.0 + side) * 2000.0);
    const sim::Entity strong = make_target(r.world, s.position + nose * 1000.0, 400.0);
    r.run_systems();
    CHECK(r.view().seeker_locked);
    CHECK(r.view().seeker_signal > r.view().seeker_threshold);
    const fl::RailSeeker& rs = r.session.flight.rail_seeker();
    CHECK(rs.target == r.world.ecs().sim_id(strong));
    CHECK(rs.target != r.world.ecs().sim_id(weak));
    // The head points at the pick: dead ahead, the nose direction (the
    // tolerance covers the jet's motion since the state was captured).
    CHECK(sim::norm(rs.axis - nose) < 0.01);
    CHECK(sim::norm(rs.axis - sim::normalized(nose * 5.0 + side)) > 0.1);

    // The live-game payoff: the self-acquired lock releases. The round
    // inherits Track on the pick — the in-flight field of view (0.05 rad)
    // is far narrower than the slaving cone (0.4 rad), so the release hands
    // the round the named target (W10b P4b).
    r.send(fl::command::kRelease, 0, 1.0);
    r.run(1);
    CHECK(r.view().refusal == fl::refusal::kNone);
    CHECK(r.munition_count() == 1);
    int found = 0;
    r.world.ecs().each<wp::MunitionSeeker>([&](sim::Entity, wp::MunitionSeeker& sk) {
        ++found;
        CHECK(sk.state == wp::seeker_state::kTrack);
        CHECK(sk.target == r.world.ecs().sim_id(strong));
        CHECK(sk.intended == r.world.ecs().sim_id(strong));
        CHECK(sk.signal > sk.threshold);
    });
    CHECK(found == 1);
}

VIPER_TEST("stores: a designation inside the cone keeps priority over the scan") {
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig r(l);
    arm_and_select(r, 1);
    r.run(1);
    const fm::F16& jet = r.session.flight.jet();
    const sim::Vec3 nose = jet_nose(jet);
    const sim::Vec3 side = jet_side(jet);
    const fm::BodyState& s = jet.state();
    // The weaker in-cone target is the designation; the stronger one sits
    // undesignated. The scan would pick the stronger — the designation must
    // keep priority over it, lockable or not.
    const sim::Entity weak =
        make_target(r.world, s.position + sim::normalized(nose * 5.0 + side) * 2000.0);
    const sim::Entity strong = make_target(r.world, s.position + nose * 1000.0, 400.0);
    world::Designation* d = designate(r.world, weak);
    CHECK(d != nullptr);
    if (d == nullptr) {
        return;
    }
    r.run_systems();
    CHECK(r.view().seeker_locked);
    CHECK(r.view().seeker_signal > r.view().seeker_threshold);
    CHECK(r.session.flight.rail_seeker().target == r.world.ecs().sim_id(weak));
    // Drop the designation: the same world now self-acquires, and the pick is
    // the stronger target — the priority above was the designation's, not a
    // coincidence of strength.
    d->kind = world::designation::kNone;
    r.run_systems();
    CHECK(r.view().seeker_locked);
    CHECK(r.session.flight.rail_seeker().target == r.world.ecs().sim_id(strong));
}

// W10b P4b (review 163 m5): the priority is the designation's, lockable or
// not. The scan runs on `!slaved`, not `!rs.locked` (f16_vehicle.cpp ~555):
// an in-cone designation whose signal is at or below its threshold does not
// lock, and must not fall through to the scan — the head stays slaved to the
// cold designation with a hot undesignated source beside it. Running the scan
// on `!rs.locked` would fall through here and lock the hot source instead.
VIPER_TEST("stores: an in-cone designation that cannot lock still owns the head — no fall-through to the scan") {
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig r(l);
    arm_and_select(r, 1);
    r.run(1);
    const fm::F16& jet = r.session.flight.jet();
    const sim::Vec3 nose = jet_nose(jet);
    const fm::BodyState& s = jet.state();
    // The designation: in the cone (dead ahead) but cold — 8 km at drone heat
    // puts the signal below the sensitivity, the same fixture as the
    // designation-path test above — so it designates without locking.
    const sim::Entity cold = make_target(r.world, s.position + nose * 8000.0, 25.0);
    // The trap: a hot, lockable, undesignated source in the same cone. Were
    // the scan to run while the cold designation owns the head, this is what
    // it would lock.
    const sim::Entity hot = make_target(r.world, s.position + nose * 1000.0, 400.0);
    world::Designation* d = designate(r.world, cold);
    CHECK(d != nullptr);
    if (d == nullptr) {
        return;
    }
    r.run_systems();
    CHECK(!r.view().seeker_locked);  // the cold designation does not lock...
    CHECK(r.view().seeker_signal < r.view().seeker_threshold);
    const fl::RailSeeker& rs = r.session.flight.rail_seeker();
    CHECK(rs.target == r.world.ecs().sim_id(cold));  // ...but the head stays on it
    CHECK(sim::norm(rs.axis - nose) < 0.01);         // pointing at it, dead ahead
    // The same world with the designation dropped: the scan runs now and
    // picks the hot source — proof that the priority above was the
    // designation's, and that the hot source was lockable all along (a
    // fall-through past the cold designation would have shown it).
    d->kind = world::designation::kNone;
    r.run_systems();
    CHECK(r.view().seeker_locked);
    CHECK(r.session.flight.rail_seeker().target == r.world.ecs().sim_id(hot));
}

VIPER_TEST("stores: an out-of-cone designation falls back to boresight self-acquisition") {
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig r(l);
    arm_and_select(r, 1);
    r.run(1);
    const fm::F16& jet = r.session.flight.jet();
    const sim::Vec3 nose = jet_nose(jet);
    const sim::Vec3 side = jet_side(jet);
    const fm::BodyState& s = jet.state();
    // 45 deg off the nose, well past the data's 0.4 rad cone: the designation
    // is not valid inside the cone, so it falls through to the scan — which
    // runs the same cone and cannot see the target either.
    const sim::Entity out =
        make_target(r.world, s.position + sim::normalized(nose + side) * 2000.0);
    world::Designation* d = designate(r.world, out);
    CHECK(d != nullptr);
    if (d == nullptr) {
        return;
    }
    r.run_systems();
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_signal == 0.0);
    // A hot target inside the cone, undesignated: the scan locks it through
    // the out-of-cone designation.
    const sim::Entity in = make_target(r.world, s.position + nose * 2000.0);
    r.run_systems();
    CHECK(r.view().seeker_locked);
    CHECK(r.view().seeker_signal > r.view().seeker_threshold);
    CHECK(r.session.flight.rail_seeker().target == r.world.ecs().sim_id(in));
    // And the head points at the in-cone pick, not at the designation.
    CHECK(sim::norm(r.session.flight.rail_seeker().axis - nose) < 0.01);
}

VIPER_TEST("stores: the scan applies the category filter — a designated Ground falls through, an Air target locks") {
    // KESTREL on station 2, from the data: store -> weapon. Its target mask is
    // Air only (target_categories 1).
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig r(l);
    arm_and_select(r, 1);
    r.run(1);
    const fm::F16& jet = r.session.flight.jet();
    const sim::Vec3 nose = jet_nose(jet);
    const sim::Vec3 side = jet_side(jet);
    // A hot Ground target in the cone, designated: the category gate refuses
    // the designation (review 160 M1), which falls through to the scan — and
    // the scan runs the same filter before it evaluates anything, so the
    // Ground target locks nothing (the counterpart of the designation-path
    // test above: the fall-through must not smuggle it in).
    const sim::Entity ground = make_target(r.world, jet.state().position + nose * 2000.0);
    r.world.ecs().get<world::Signature>(ground).category = world::category::kGround;
    world::Designation* d = designate(r.world, ground);
    CHECK(d != nullptr);
    if (d == nullptr) {
        return;
    }
    r.run_systems();
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_signal == 0.0);  // filtered before evaluation
    // A hot Air target inside the cone, undesignated: the scan locks that one.
    const sim::Entity air =
        make_target(r.world, jet.state().position + sim::normalized(nose * 5.0 + side) * 2000.0);
    r.run_systems();
    CHECK(r.view().seeker_locked);
    CHECK(r.view().seeker_signal > r.view().seeker_threshold);
    CHECK(r.session.flight.rail_seeker().target == r.world.ecs().sim_id(air));
}

// W10b P4b (review 163 m6): the scan's lockability gates need negative tests
// of their own — a source in the cone that is below its threshold, or without
// line of sight, must not lock: no false self-acquisition. The designation
// path has these fixtures (cold target, cluttered ground); these are their
// scan-path twins. A pick the scan skips shows no signal at all — a source
// that became the pick, lockable or not, would show its signal.
VIPER_TEST("stores: the scan does not lock a sub-threshold or a masked source in the cone") {
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig r(l);
    arm_and_select(r, 1);
    r.run(1);
    const fm::F16& jet = r.session.flight.jet();
    const sim::Vec3 nose = jet_nose(jet);
    const sim::Vec3 down = sim::rotate(jet.state().attitude, {0.0, 0.0, 1.0});
    const fm::BodyState& s = jet.state();

    // Sub-threshold: dead ahead, 8 km at drone heat — the signal has fallen
    // below the sensitivity (the designation-path fixture above). The scan
    // must skip it rather than lock whatever it finds.
    const sim::Entity cold = make_target(r.world, s.position + nose * 8000.0, 25.0);
    r.run_systems();
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_signal == 0.0);

    // Masked: inside the cone (atan(0.3) = 0.29 rad below the nose) but below
    // the test plane, so there is no line of sight and ir_signal is zero —
    // the scan sees nothing there, however hot. On the flat test plane,
    // below the surface stands in for terrain masking.
    r.world.ecs().destroy(cold);
    (void)make_target(r.world, s.position + sim::normalized(nose + down * 0.3) * 15000.0, 400.0);
    r.run_systems();
    CHECK(!r.view().seeker_locked);
    CHECK(r.view().seeker_signal == 0.0);
}

// W10b P5 (review 163 m2): the scan's pick has memory now. Two near-equal
// sources used to make the pick hop between refreshes — the tone and the HUD
// gave no hint, and the round went to whichever was stronger at the release
// tick. While the scan's own previous pick stays a valid lockable candidate
// the head holds it; the hold breaks only when the pick stops being lockable
// (cooled here). A designation lock is not the scan's memory — dropping a
// designation still re-acquires on strength (the priority test above pins
// that).
VIPER_TEST("stores: the scan holds its previous pick while it stays lockable — no hopping") {
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig r(l);
    arm_and_select(r, 1);
    r.run(1);
    const fm::F16& jet = r.session.flight.jet();
    const sim::Vec3 nose = jet_nose(jet);
    const sim::Vec3 side = jet_side(jet);
    const fm::BodyState& s = jet.state();

    // Two sources in the cone (0.197 rad off the nose, inside the 0.4 rad
    // cone), near-equal by heat at the same 2 km range: A 10 % hotter dead
    // ahead, B a hair weaker off-axis. The first scan picks the strongest: A.
    // (The jet flies on between refreshes, ~1 m per Systems period at 200 KTAS
    // — a fraction of a percent of the 2 km range, far inside the heats' gap.)
    const sim::Entity a = make_target(r.world, s.position + nose * 2000.0, 110.0);
    const sim::Entity b =
        make_target(r.world, s.position + sim::normalized(nose * 5.0 + side) * 2000.0, 100.0);
    r.run_systems();
    CHECK(r.view().seeker_locked);
    CHECK(r.session.flight.rail_seeker().target == r.world.ecs().sim_id(a));
    CHECK(r.session.flight.rail_seeker().from_scan);

    // B warms past A. Without the hold the pick would hop to the stronger
    // source; the head keeps A while A is still lockable.
    r.world.ecs().get<world::Signature>(b).heat = 120.0;
    r.run_systems();
    CHECK(r.view().seeker_locked);
    CHECK(r.session.flight.rail_seeker().target == r.world.ecs().sim_id(a));  // held
    CHECK(r.session.flight.rail_seeker().from_scan);

    // A goes cold: no longer lockable, the hold breaks and the scan picks the
    // strongest it can — B.
    r.world.ecs().get<world::Signature>(a).heat = 0.0;
    r.run_systems();
    CHECK(r.view().seeker_locked);
    CHECK(r.session.flight.rail_seeker().target == r.world.ecs().sim_id(b));
    CHECK(r.session.flight.rail_seeker().from_scan);
}

VIPER_TEST("stores: a released round inherits the rail seeker's Track") {
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig r(l);
    arm_and_select(r, 1);
    r.run(1);
    const fm::F16& jet = r.session.flight.jet();
    // A lockable target inside the cone but off the nose: the round must
    // inherit the slaved axis, not the launch attitude's boresight.
    const sim::Vec3 want = sim::normalized(jet_nose(jet) * 5.0 + jet_side(jet));
    const sim::Entity target =
        make_target(r.world, jet.state().position + want * 2000.0, 100.0);
    world::Designation* d = designate(r.world, target);
    CHECK(d != nullptr);
    if (d == nullptr) {
        return;
    }
    const sim::Tick spawn_tick = r.world.tick();
    r.send(fl::command::kRelease, 0, 1.0);
    r.run(1);
    CHECK(r.view().refusal == fl::refusal::kNone);
    CHECK(r.munition_count() == 1);

    // The seeker: Track stamped at the spawn tick (the timer contract), on
    // the designated target, with the slaved axis — the target's direction,
    // 0.197 rad from the boresight — and the signal and threshold it
    // inherited. The release lands on a tick the Systems group (every 4
    // ticks) is not due, so the in-flight seeker has not run yet: los, range
    // and closing are still the spawn's zero-order hold (los = axis, range 0,
    // closing -1 = "closing unknown", not the misleading 0). The Session
    // test covers the hand-over when the in-flight seeker does run. The axis
    // check is a tolerance, not an equality: the rail axis is the direction
    // to the target from the jet at release, and `want` from the jet's
    // attitude — equal up to the normalisation and any tiny jet motion.
    int found = 0;
    r.world.ecs().each<wp::MunitionSeeker>([&](sim::Entity, wp::MunitionSeeker& sk) {
        ++found;
        CHECK(sk.state == wp::seeker_state::kTrack);
        CHECK(sk.state_since_tick == static_cast<std::uint32_t>(spawn_tick));
        CHECK(sk.target == r.world.ecs().sim_id(target));
        CHECK(sk.intended == r.world.ecs().sim_id(target));
        CHECK(sim::norm(sk.axis - want) < 0.01);
        CHECK(sim::norm(sk.los - sk.axis) < 1e-12);
        CHECK(sk.signal > 0.0 && sk.threshold > 0.0);
        CHECK(sk.signal > sk.threshold);
        CHECK(sk.range == 0.0 && sk.closing == -1.0);
    });
    CHECK(found == 1);
    // And the boresight is not what the head inherited: 0.197 rad away.
    r.world.ecs().each<wp::MunitionSeeker>([&](sim::Entity, wp::MunitionSeeker& sk) {
        const sim::Vec3 boresight =
            sim::rotate(r.session.flight.jet().state().attitude, {1.0, 0.0, 0.0});
        CHECK(sim::norm(sk.axis - boresight) > 0.05);
    });
}

// --- 3. the round starts at the station with the jet's velocity plus rotation ----

VIPER_TEST("stores: a released round starts at the station, with the jet's velocity and rotation") {
    for (const std::uint8_t station : {std::uint8_t{0}, std::uint8_t{1}}) {
        // Asymmetric load: both left stations and the right tip; the station that
        // goes is the left tip (z = 0) and then the left underwing station (z =
        // 0.45 m, so the z column of the attitude matters).
        Rig r(Loadout{Store::kMerlin, Store::kMerlin, Store::kNone, Store::kNone, Store::kNone,
                      Store::kNone, Store::kNone, Store::kNone, Store::kMerlin},
              {});
        arm_and_select(r, station);
        // Roll right for a second: the rotation term is not zero.
        for (int i = 0; i < 400; ++i) {
            r.send(fl::command::kAxis, fl::axis::kRoll, 1.0);
            r.run(1);
        }
        r.send(fl::command::kAxis, fl::axis::kRoll, 1.0);

        // The jet as the release sees it: the state at the end of the last tick.
        const fm::F16& jet = r.session.flight.jet();
        const fm::BodyState s = jet.state();
        const fm::MassProperties m = r.mass();
        // The same formula as station_state (the independent checks are the finite
        // difference and the tip-to-tip distance in test_fm.cpp); this test is
        // the plumbing: station_state -> LaunchState -> the spawned body.
        // Hand calculation (a left station). r from the CG, body axes:
        //   x = station x + cg_aft, y = station y - cg_right, z = station z.
        // The Earth-relative rates in body axes: w = omega - R^T (0, 0, wE).
        // Position  = p_jet + R r.            Velocity = v_jet + R (w x r) + R (0, 0, 5)
        // (test_round ejects at 5 m/s along body down).
        const auto& st = jet.data().stores.station[station];
        const sim::Vec3 arm{st.x + m.cg_aft, st.y - m.cg_right, st.z};
        const sim::Vec3 earth =
            sim::rotate(sim::conjugate(s.attitude), sim::Vec3{0.0, 0.0, 7.292115e-5});
        const sim::Vec3 w = s.omega - earth;
        const sim::Vec3 rotation = sim::rotate(s.attitude, sim::cross(w, arm));
        const sim::Vec3 want_pos = s.position + sim::rotate(s.attitude, arm);
        const sim::Vec3 want_vel =
            s.velocity + rotation + sim::rotate(s.attitude, sim::Vec3{0.0, 0.0, 5.0});
        std::printf("  rolling %.0f deg/s: rotation term %.2f m/s, arm %.2f m\n",
                    w.x * 180.0 / 3.14159265358979, sim::norm(rotation), sim::norm(arm));
        CHECK(sim::norm(rotation) > 1.0);  // the left tip is going up fast

        r.send(fl::command::kRelease, 0, 1.0);
        r.run(1);
        CHECK(r.view().refusal == fl::refusal::kNone);

        // The round: one body, spawned at the release tick. The session's dynamics
        // system steps it in that same tick (it runs after the jet), so the body
        // has already moved by one step; the Launch event carries the state as
        // spawned, stamped for the tick it shows in.
        int found = 0;
        r.world.ecs().each<wp::MunitionBody>([&](sim::Entity, wp::MunitionBody& b) {
            ++found;
            CHECK(b.launcher.valid());
            CHECK(b.type == r.library.find("test_round").value_or(65535));
            CHECK(b.s.age > 0.0);  // stepped in its spawn tick
        });
        CHECK(found == 1);
        std::vector<sim::PresentationEvent> out;
        r.events.drain(r.world.tick(), out);
        CHECK(out.size() == 1 && out[0].kind == sim::EventKind::Launch);
        if (!out.empty()) {
            CHECK(out[0].tick == r.world.tick());
            CHECK(sim::norm(out[0].ecef - want_pos) < 1e-6);
            CHECK(sim::norm(out[0].velocity - want_vel) < 1e-6);  // m/s
        }
    }
}

// --- 4. the jet rolls toward the heavy wing --------------------------------------

VIPER_TEST("stores: hands off, the jet rolls toward the heavy wing after an asymmetric release") {
    const auto roll_after = [](bool release_left) {
        Rig r(tips(Store::kMerlin));
        r.run(400);
        if (release_left) {
            arm_and_select(r, 0);
            r.send(fl::command::kRelease, 0, 1.0);
        }
        r.run(sim::Tick{3} * 400);  // hands off: no command touches the axes
        return r.view().data.roll;
    };
    const double balanced = roll_after(false);
    const double right_heavy = roll_after(true);  // the left store went: the right wing is heavy
    std::printf("  roll after 3 s: balanced %.3f deg, right wing heavy %.3f deg\n",
                balanced * 180.0 / 3.14159265358979, right_heavy * 180.0 / 3.14159265358979);
    // Sign only: + is right wing down. The balanced jet stays near level.
    CHECK(std::abs(balanced) < 0.2 * 3.14159265358979 / 180.0);
    CHECK(right_heavy > balanced + 1.0 * 3.14159265358979 / 180.0);
}

// --- 5. a flight with two releases replays to the same hashes --------------------

VIPER_TEST("stores: a flight with two releases replays with every hash equal") {
    Rig live(tips(Store::kMerlin));
    sim::Recorder recorder{live.world, "test", 1200};
    live.run(400);
    live.send(fl::command::kMasterArm, 0, 1.0);
    live.send(fl::command::kSelectStation, 0, 0.0);
    live.run(100);
    live.send(fl::command::kRelease, 0, 1.0);  // the left tip
    live.run(1);
    live.send(fl::command::kRelease, 0, 0.0);
    live.run(399);
    live.send(fl::command::kRelease, 0, 1.0);  // the other tip (selected by the first)
    live.run(1);
    live.send(fl::command::kRelease, 0, 0.0);
    live.run(sim::Tick{5} * 400);  // the rounds fall for 5 s from 3000 m: still flying
    const sim::Recording rec = recorder.finish();
    CHECK(live.munition_count() == 2);
    CHECK(live.stores().store[0] == Store::kNone && live.stores().store[8] == Store::kNone);

    // A fresh world built by the same setup: armed, the munition system after
    // the jet, no populate (the recording's snapshot brings the jet).
    Rig fresh(tips(Store::kMerlin), {}, false);
    const sim::ReplayResult res = sim::replay(fresh.world, rec);
    if (!res.ok) {
        std::printf("  replay: %s\n", res.error.c_str());
    }
    CHECK(res.ok);
    CHECK(res.hashes_checked >= 7);  // every whole second of the 7.25 s flight
    CHECK(res.final_hash == live.world.state_hash());
    CHECK(fresh.stores().store[0] == Store::kNone);
    CHECK(fresh.view().master_arm);

    // Seek from the keyframe: the same final hash.
    Rig seek(tips(Store::kMerlin), {}, false);
    const sim::ReplayResult res2 = sim::replay(seek.world, rec, sim::Tick{4} * 400);
    CHECK(res2.ok && res2.final_hash == res.final_hash);
}

// --- 6. ripple -------------------------------------------------------------------

VIPER_TEST("stores: a ripple of four alternates the wings and keeps the interval to the tick") {
    Rig r(four(Store::kMerlin));
    arm_and_select(r, 0);  // the outer left station
    r.run(10);
    const sim::Tick press = r.world.tick();
    r.send(fl::command::kRelease, 4, 1.0);  // four stores in this press
    // The stations that go, in order: left tip, then the mirror (right tip),
    // then the other left station, then the other right one.
    //   from 0 (left): candidates 1 (left), 7, 8 (right): other wing first,
    //   nearest the mirror image of 0 (= 8): station 8 (index).
    //   from 8 (right): 1 (left), 7 (right): 1.   from 1 (left): 7.
    const std::array<std::size_t, 4> order{0, 8, 1, 7};
    const sim::Tick interval = fl::kRippleTicks;
    CHECK(interval >= fl::kMinReleaseTicks);

    std::vector<sim::Tick> release_tick;
    std::vector<std::size_t> station_gone;
    Loadout previous = r.stores().store;
    for (sim::Tick t = press; t < press + 5 * interval; ++t) {
        r.run(1);
        const Loadout now = r.stores().store;
        for (std::size_t i = 0; i < fm::kStations; ++i) {
            if (previous[i] != Store::kNone && now[i] == Store::kNone) {
                release_tick.push_back(t);  // the tick whose step released it
                station_gone.push_back(i);
            }
        }
        previous = now;
    }
    CHECK(release_tick.size() == 4);
    CHECK(station_gone.size() == 4);
    if (release_tick.size() == 4 && station_gone.size() == 4) {
        for (std::size_t k = 0; k < 4; ++k) {
            CHECK(release_tick[k] == press + k * interval);  // exactly, to the tick
            CHECK(station_gone[k] == order[k]);
        }
        // Left, right, left, right.
        CHECK(station_gone[0] < 4 && station_gone[1] > 4 && station_gone[2] < 4 &&
              station_gone[3] > 4);
    }
    CHECK(loaded_count(r.stores()) == 0);
    CHECK(r.munition_count() == 4);
    // The Launch events carry the same ticks (published one tick later).
    std::vector<sim::PresentationEvent> out;
    r.events.drain(r.world.tick(), out);
    std::vector<sim::Tick> launches;
    for (const sim::PresentationEvent& e : out) {
        if (e.kind == sim::EventKind::Launch) {
            launches.push_back(e.tick);
        }
    }
    CHECK(launches.size() == 4);
    for (std::size_t k = 0; k < launches.size(); ++k) {
        CHECK(launches[k] == press + k * interval + 1);
    }
    // No fifth: nothing is loaded and the ripple is over.
    r.run(3 * interval);
    CHECK(r.munition_count() == 4);
}

VIPER_TEST("stores: a new press during a ripple is refused too soon and ends the ripple") {
    Rig r(four(Store::kMerlin));
    arm_and_select(r, 0);
    r.send(fl::command::kRelease, 4, 1.0);
    r.run(1);  // the first is out
    r.run(10);
    r.send(fl::command::kRelease, 4, 1.0);  // pressed again inside the minimum interval
    r.run(1);
    CHECK(r.view().refusal == fl::refusal::kTooSoon);
    r.run(sim::Tick{4} * fl::kRippleTicks);
    CHECK(loaded_count(r.stores()) == 3);  // one went, the ripple is over
}

VIPER_TEST("stores: a new press past the minimum interval restarts the ripple") {
    Rig r(four(Store::kMerlin));
    arm_and_select(r, 0);
    const sim::Tick t0 = r.world.tick();
    r.send(fl::command::kRelease, 4, 1.0);
    r.run(1);  // the first is out
    // 85 ticks after the press: past the 80-tick minimum interval, before the
    // next ripple store is due. The press restarts the ripple with three more.
    r.world.run_until(t0 + 85);
    r.send(fl::command::kRelease, 3, 1.0);
    r.run(1);
    CHECK(r.view().refusal == fl::refusal::kNone);
    r.world.run_until(t0 + 400);  // the restarted ripple runs to the end
    CHECK(loaded_count(r.stores()) == 0);
    CHECK(r.munition_count() == 4);
}

VIPER_TEST("stores: letting go of the trigger ends the ripple") {
    Rig r(four(Store::kMerlin));
    arm_and_select(r, 0);
    r.send(fl::command::kRelease, 4, 1.0);
    r.run(1);  // the first is out
    r.send(fl::command::kRelease, 0, 0.0);
    r.run(sim::Tick{4} * fl::kRippleTicks);
    CHECK(loaded_count(r.stores()) == 3);
    CHECK(r.munition_count() == 1);
}

VIPER_TEST("stores: a refused store ends the ripple") {
    Rig r(four(Store::kMerlin));
    arm_and_select(r, 0);
    r.send(fl::command::kRelease, 4, 1.0);
    r.run(1);
    r.send(fl::command::kMasterArm, 0, 0.0);  // back to safe in the middle of the ripple
    r.run(sim::Tick{4} * fl::kRippleTicks);
    CHECK(loaded_count(r.stores()) == 3);
    CHECK(r.view().refusal == fl::refusal::kSafe);
}

VIPER_TEST("stores: a snapshot in the middle of a ripple resumes it identically") {
    Rig a(four(Store::kMerlin));
    arm_and_select(a, 0);
    a.send(fl::command::kRelease, 4, 1.0);
    a.run(fl::kRippleTicks + 10);  // two are out, the third is due in 90 ticks
    CHECK(loaded_count(a.stores()) == 2);
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(a.world);

    Rig b(four(Store::kMerlin), {}, false);
    const sim::LoadResult lr = sim::load_snapshot(b.world, bytes);
    CHECK(lr.ok);
    CHECK(b.world.state_hash() == a.world.state_hash());
    a.run(sim::Tick{3} * fl::kRippleTicks);
    b.run(sim::Tick{3} * fl::kRippleTicks);
    CHECK(loaded_count(a.stores()) == 0 && loaded_count(b.stores()) == 0);
    CHECK(a.world.state_hash() == b.world.state_hash());
}

// W10b P4 (review 160 m6): the rail-seeker cache is derived, not saved, so a
// snapshot load refreshes it (F16Vehicle::restore calls update_rail_seeker) —
// a load into a paused sim shows the restored lock at once, not the pre-load
// one until the next step.
VIPER_TEST("stores: a snapshot load refreshes the rail seeker's display") {
    // A jet locked on a designated target.
    Loadout l{};
    l[1] = Store::kKestrel;
    Rig a(l);
    arm_and_select(a, 1);
    a.run_systems();
    const fm::F16& jet = a.session.flight.jet();
    const sim::Entity target = make_target(a.world, jet.state().position + jet_nose(jet) * 2000.0);
    world::Designation* d = designate(a.world, target);
    CHECK(d != nullptr);
    if (d == nullptr) {
        return;
    }
    a.run_systems();
    CHECK(a.view().seeker_locked);
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(a.world);

    // A fresh world (no jet): the snapshot brings the jet, the target and the
    // designation back, and restore() refreshes the rail-seeker cache. Read
    // before any step: with the refresh the lock shows at once; without it the
    // fresh cache is dead until the next step.
    Rig b(l, {}, false);
    const sim::LoadResult lr = sim::load_snapshot(b.world, bytes);
    CHECK(lr.ok);
    CHECK(b.view().seeker_locked);
    CHECK(b.view().seeker_signal > b.view().seeker_threshold);
}

// --- actions, selection and start-up ----------------------------------------------

VIPER_TEST("stores: the actions do what the commands do, and Tab picks the next store") {
    Loadout l{};
    l[0] = Store::kMerlin;
    l[1] = Store::kKestrel;
    l[7] = Store::kMerlin;
    Rig r(l);
    // Master arm toggles on the press (the release of the key does nothing).
    r.send(fl::command::kAction, fl::action::kMasterArmToggle, 1.0);
    r.run(1);
    r.send(fl::command::kAction, fl::action::kMasterArmToggle, 0.0);
    r.run(1);
    CHECK(r.view().master_arm);
    r.send(fl::command::kAction, fl::action::kMasterArmToggle, 1.0);
    r.run(1);
    r.send(fl::command::kAction, fl::action::kMasterArmToggle, 0.0);
    r.run(1);
    CHECK(!r.view().master_arm);
    r.send(fl::command::kMasterArm, 0, 1.0);
    r.run(1);
    CHECK(r.view().master_arm);

    // Nothing selected: the first station that holds a weapon (merlin is
    // mapped to test_round here; the kestrel store names a weapon too).
    CHECK(r.view().selected_station == fl::kNoStation);
    r.send(fl::command::kAction, fl::action::kStationNext, 1.0);
    r.run(1);
    CHECK(r.view().selected_station == 0);
    // Next station with the same store: 0 -> 7 (merlin), skipping the kestrel
    // on 1; then back around to 0.
    r.send(fl::command::kAction, fl::action::kStationNext, 0.0);
    r.send(fl::command::kSelectStation, fl::kNoStation, 0.0);
    r.run(1);
    CHECK(r.view().selected_station == 7);
    r.send(fl::command::kSelectStation, fl::kNoStation, 0.0);
    r.run(1);
    CHECK(r.view().selected_station == 0);
    // An explicit station, and an invalid one that is ignored.
    r.send(fl::command::kSelectStation, 1, 0.0);
    r.run(1);
    CHECK(r.view().selected_station == 1);
    r.send(fl::command::kSelectStation, 30, 0.0);
    r.run(1);
    CHECK(r.view().selected_station == 1);

    // The weapon_release action is the trigger: press, then let go.
    r.send(fl::command::kSelectStation, 0, 0.0);
    r.send(fl::command::kAction, fl::action::kWeaponRelease, 1.0);
    r.run(1);
    r.send(fl::command::kAction, fl::action::kWeaponRelease, 0.0);
    r.run(1);
    CHECK(r.stores().store[0] == Store::kNone);
    CHECK(r.munition_count() == 1);
}

VIPER_TEST("stores: the stores actions are in the control set after the local ones") {
    const input::ControlSet& cs = fl::control_set();
    CHECK(cs.actions.size() == fl::action::kCount);
    CHECK(cs.actions[fl::action::kMasterArmToggle].name == "master_arm_toggle");
    CHECK(cs.actions[fl::action::kStationNext].name == "station_next");
    CHECK(cs.actions[fl::action::kWeaponRelease].name == "weapon_release");
    CHECK(!cs.actions[fl::action::kWeaponRelease].local);
    CHECK(cs.actions[fl::action::kBindingScreen].name == "binding_screen");  // order kept
    CHECK(fl::command::kMasterArm == sim::kFirstGameCommand + 18);
    CHECK(fl::command::kSelectStation == sim::kFirstGameCommand + 19);
    CHECK(fl::command::kRelease == sim::kFirstGameCommand + 20);
}

VIPER_TEST("stores: arming resolves the store weapons and fails loudly on a missing one") {
    const wp::WeaponLibrary library{data_dir() / "weapons"};
    sim::EventBuffer events;
    {
        sim::World w{1};
        session::Session s{w, data_dir(), nullptr};
        s.flight.arm(w, library, &events);  // the data's names: kestrel exists
    }
    {
        sim::World w{1};
        session::Session s{w, data_dir(), nullptr};
        bool threw = false;
        try {
            const std::array<fl::StoreWeapon, 1> bad{{{Store::kMerlin, "no_such_weapon"}}};
            s.flight.arm(w, library, &events, bad);
        } catch (const std::runtime_error& e) {
            threw = std::string(e.what()).find("no_such_weapon") != std::string::npos &&
                    std::string(e.what()).find("merlin") != std::string::npos;
        }
        CHECK(threw);
    }
}
