// The fight scenario (crude-fight slice S10b): the player's F-16 with its
// radar on and a bandit ahead; the radar finds and locks the bandit; the
// ACMI radar points at it; fights replay identically. Plus the W-gate P4
// seam tests: the radar lock feeding launcher support and the rail seeker
// against the live bandit (DR-74, DR-75, review 176 S1).
#include "test_harness.hpp"

#include <viper/fight/fight.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/munition.hpp>

#include <array>
#include <cmath>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace sim = viper::sim;
namespace fl = viper::flight;
namespace av = viper::avionics;
namespace fi = viper::fight;
namespace wp = viper::weapons;
namespace fm = viper::fm;
namespace world = viper::world;

namespace {

struct FightWorld {
    std::unique_ptr<sim::World> world;
    std::unique_ptr<fi::FlightWorld> flying;
    viper::session::Session* session = nullptr;
    fl::Flight* flight = nullptr;
    fi::Fight* fight = nullptr;

    explicit FightWorld(bool populate = true, const fi::Setup& setup = {},
                        const std::array<fm::Store, fm::kStations>& loadout = {},
                        std::span<const fl::StoreWeapon> replace = {}) {
        world = std::make_unique<sim::World>(5);
        flying = std::make_unique<fi::FlightWorld>(*world, std::filesystem::path{VIPER_DATA_DIR},
                                                   nullptr, replace);
        session = &flying->session;
        flight = &session->flight;
        fight = &flying->fight;
        if (populate) {
            fl::Spawn s;
            s.lat_deg = 36.75;
            s.lon_deg = -115.45;
            s.heading_deg = 0.0;
            s.elevation = 1000.0;
            s.altitude = 6096.0;
            s.tas = 206.0;  // 400 kt
            s.loadout = loadout;
            flight->populate(*world, s);
            CHECK(fight->populate(*world, setup));
        }
    }

    [[nodiscard]] sim::SimId jet() const { return fight->player(*world); }
    [[nodiscard]] av::RadarView radar() const { return fight->radar().view(*world, jet()); }

    void run(double seconds) {
        world->run_until(world->tick() + static_cast<sim::Tick>(seconds * sim::kBaseRateHz));
    }
};

std::vector<sim::VehicleState> bandits(const FightWorld& f) {
    std::vector<sim::VehicleState> out;
    for (const sim::VehicleState& v : f.flight->vehicles().states(*f.world)) {
        if (v.kind == fl::kind::kBandit) {
            out.push_back(v);
        }
    }
    return out;
}

// The radar finds the bandit and TMS-up locks it (the fight test's path):
// run up to 60 s for the first contact, designate it, then let the acquire
// finish. True once the mode is Track.
bool lock_bandit(FightWorld& f) {
    for (int i = 0; i < 600; ++i) {  // up to 60 s
        f.run(0.1);
        if (!f.radar().contacts.empty()) {
            const av::RadarView v = f.radar();
            (void)f.world->submit({f.world->tick(), av::command::kRadar,
                                   av::radar_setting::kDesignate,
                                   av::radar::pack_cursor(v.contacts[0].range, v.contacts[0].az)});
            break;
        }
    }
    f.run(2.0);
    return f.radar().mode == av::RadarMode::Track;
}

// A straight-flying bandit close enough for a fast, certain lock: the seam
// tests are about the geometry of the lock, not about the fight AI.
fi::Setup seam_setup() {
    fi::Setup setup;
    setup.range_nm = 15.0;
    setup.behaviour = fl::BanditBehaviour::Straight;
    return setup;
}

// A static, hot source `m` from the jet, as the stores tests' make_target:
// Kinematics and Signature only, heat 100 — far inside the rail seeker's
// cone and far above the KESTREL's sensitivity at 2 km.
sim::Entity hot_source(const FightWorld& f, const sim::Vec3& ecef) {
    sim::Ecs& ecs = f.world->ecs();
    const sim::Entity e = ecs.create<world::Kinematics, world::Signature>();
    ecs.get<world::Kinematics>(e).ecef = ecef;
    world::Signature& s = ecs.get<world::Signature>(e);
    s.heat = 100.0;
    s.heat_aspect = {1.0, 1.0, 1.0};
    s.category = world::category::kAir;
    s.side = 1;
    return e;
}

}  // namespace

VIPER_TEST("fight: the bandit starts ahead at the set range, coming at the jet") {
    FightWorld f;
    const std::vector<sim::VehicleState> b = bandits(f);
    CHECK(b.size() == 1);
    CHECK(f.jet().valid());
    if (b.size() != 1) {
        return;
    }
    sim::Vec3 jet_pos{};
    for (const sim::VehicleState& v : f.flight->vehicles().states(*f.world)) {
        if (v.id == f.jet()) {
            jet_pos = v.ecef;
        }
    }
    const sim::Vec3 rel = b[0].ecef - jet_pos;
    CHECK(std::abs(sim::norm(rel) - 25.0 * 1852.0) < 300.0);
    CHECK(sim::dot(sim::normalized(b[0].velocity), sim::normalized(rel)) < -0.99);
    CHECK(f.radar().mode == av::RadarMode::Search);
}

VIPER_TEST("fight: the radar finds the bandit, locks it, and ACMI names it") {
    FightWorld f;
    bool found = false;
    for (int i = 0; i < 600 && !found; ++i) {  // up to 60 s
        f.run(0.1);
        found = !f.radar().contacts.empty();
    }
    CHECK(found);
    if (!found) {
        return;
    }
    const av::RadarView v = f.radar();
    CHECK(f.world->submit({f.world->tick(), av::command::kRadar, av::radar_setting::kDesignate,
                           av::radar::pack_cursor(v.contacts[0].range, v.contacts[0].az)}));
    f.run(2.0);
    CHECK(f.radar().mode == av::RadarMode::Track);
    const fl::AcmiRadar a = f.fight->acmi_radar(*f.world);
    CHECK(a.locked);
    const std::vector<sim::VehicleState> b = bandits(f);
    CHECK(b.size() == 1 && a.locked_object == b[0].id.value);
}

VIPER_TEST("fight: no player jet, no fight") {
    FightWorld f{false};
    CHECK(!f.fight->populate(*f.world));
}

// DR-75 (review 176 S3): with the bandit seam-compatible, a radar lock plus
// KESTREL selected lets update_rail_seeker take its designation path — the
// head slaves to the designation and keeps priority over the self-acquisition
// scan. The scan-side counterparts (no designation: the scan runs; a stronger
// undesignated source: the designation still wins) are pinned in
// test_stores.cpp; this is the live path the decision describes.
VIPER_TEST("fight: the radar lock slaved the KESTREL rail seeker to the bandit") {
    std::array<fm::Store, fm::kStations> loadout{};
    loadout[1] = fm::Store::kKestrel;  // station 2, as the stores tests
    FightWorld f(true, seam_setup(), loadout);
    CHECK(lock_bandit(f));
    if (f.radar().mode != av::RadarMode::Track) {
        return;
    }
    const std::vector<sim::VehicleState> b = bandits(f);
    CHECK(b.size() == 1);
    if (b.size() != 1) {
        return;
    }
    // Armed, KESTREL selected: the head is alive and slaved to the lock. The
    // scan cannot be what put the bandit there: at this range its heat is far
    // below the IR sensitivity, so a head that ran the scan would show no
    // target at all — the designation owns it, lockable or not.
    CHECK(f.world->submit({f.world->tick(), fl::command::kMasterArm, 0, 1.0}));
    CHECK(f.world->submit({f.world->tick(), fl::command::kSelectStation, 1, 0.0}));
    f.run(0.1);  // a full Systems period: the head refreshes on it
    const fl::RailSeeker& rs = f.flight->rail_seeker();
    CHECK(rs.alive);
    CHECK(rs.target == b[0].id);
    CHECK(rs.signal > 0.0);  // it evaluates the designation...
    CHECK(!rs.locked);       // ...but 15 nm is far beyond the IR lock range
    // TMS down: the lock is over and the designation cleared — the head falls
    // back to the scan, which finds nothing lockable at this range.
    CHECK(f.world->submit(
        {f.world->tick(), av::command::kRadar, av::radar_setting::kBreakLock, 0.0}));
    f.run(0.1);
    CHECK(f.radar().mode == av::RadarMode::Search);
    const fl::RailSeeker& after = f.flight->rail_seeker();
    CHECK(!after.target.valid());
    CHECK(after.signal == 0.0);
}

// Row 21's data path: the view carries the radar's lock as the cockpit's
// target picture — the Designation's filtered point as target_ecef. And the
// shoot cue asks the release rule's question per weapon (review 189 M1):
// armed with the KESTREL station, the radar's lock alone is NOT a shot — the
// KESTREL releases on its own infrared seeker, and 15 nm is far beyond its
// IR range — so the cue stays down.
VIPER_TEST("flight: the view carries the radar lock as the target picture") {
    std::array<fm::Store, fm::kStations> loadout{};
    loadout[1] = fm::Store::kKestrel;  // station 2, as the stores tests
    FightWorld f(true, seam_setup(), loadout);
    const fl::JetView cold = f.flight->view(*f.world);
    CHECK(!cold.has_target);
    CHECK(!cold.shoot_cue);
    CHECK(lock_bandit(f));
    if (f.radar().mode != av::RadarMode::Track) {
        return;
    }
    const fl::JetView tracked = f.flight->view(*f.world);
    CHECK(tracked.has_target);
    // The picture is the Designation's point, and the Designation is the
    // bandit (within the track's measurement noise and carry-forward).
    world::Designation* des = nullptr;
    f.world->ecs().each<fl::StoresControl, world::Designation>(
        [&](sim::Entity, fl::StoresControl&, world::Designation& d) { des = &d; });
    CHECK(des != nullptr);
    if (des == nullptr) {
        return;
    }
    CHECK(tracked.target_ecef == des->point_ecef);
    const std::vector<sim::VehicleState> b = bandits(f);
    CHECK(b.size() == 1);
    if (b.size() == 1) {
        CHECK(sim::norm(tracked.target_ecef - b[0].ecef) < 500.0);
    }
    // A lock alone is not a shot: safe, no station selected.
    CHECK(!tracked.shoot_cue);
    // Armed with the KESTREL station, but only the radar's lock: the pickle
    // would be refused kNoLock (the KESTREL needs its own IR seeker), so no
    // cue — the cue never says a shot is valid the release rule refuses
    // (review 189 M1).
    CHECK(f.world->submit({f.world->tick(), fl::command::kMasterArm, 0, 1.0}));
    CHECK(f.world->submit({f.world->tick(), fl::command::kSelectStation, 1, 0.0}));
    f.run(0.1);
    CHECK(!f.flight->view(*f.world).shoot_cue);
    // TMS down: the lock is over — no target, no cue.
    CHECK(f.world->submit(
        {f.world->tick(), av::command::kRadar, av::radar_setting::kBreakLock, 0.0}));
    f.run(0.1);
    const fl::JetView dark = f.flight->view(*f.world);
    CHECK(!dark.has_target);
    CHECK(!dark.shoot_cue);
}

// Row 21's cue per weapon, the radar side (review 189 M1): the MERLIN
// (RadarActive) needs no lock to release, but the cue still means "radar
// lock plus this weapon", not just "MERLIN on the rail" — armed and selected
// with the radar's Track, the cue rises. The data gives the merlin store no
// weapon, so the rig maps it to the merlin weapon itself.
VIPER_TEST("flight: the MERLIN's cue is the radar lock plus the weapon") {
    std::array<fm::Store, fm::kStations> loadout{};
    loadout[1] = fm::Store::kMerlin;
    const std::array<fl::StoreWeapon, 1> replace{{{fm::Store::kMerlin, "merlin"}}};
    FightWorld f(true, seam_setup(), loadout, replace);
    // Safe: the lock alone is not a shot.
    CHECK(lock_bandit(f));
    if (f.radar().mode != av::RadarMode::Track) {
        return;
    }
    CHECK(!f.flight->view(*f.world).shoot_cue);
    CHECK(f.world->submit({f.world->tick(), fl::command::kMasterArm, 0, 1.0}));
    CHECK(f.world->submit({f.world->tick(), fl::command::kSelectStation, 1, 0.0}));
    f.run(0.1);
    CHECK(f.flight->view(*f.world).shoot_cue);
}

// Row 21's cue per weapon, the infrared side (review 189 M1): the KESTREL's
// cue rises with its own rail-seeker lock and no radar lock at all — the
// rail seeker self-acquires a hot source inside its cone (W10b P4b). The
// rig plants one 2 km dead ahead (the stores tests' make_target): the bandit
// at 15 nm is far too cold to lock, so only the self-acquisition can raise
// the cue — and the cue must not need the radar's Track to do so.
VIPER_TEST("flight: the KESTREL's cue rises with its own rail lock, no radar lock") {
    std::array<fm::Store, fm::kStations> loadout{};
    loadout[1] = fm::Store::kKestrel;
    FightWorld f(true, seam_setup(), loadout);
    CHECK(f.world->submit({f.world->tick(), fl::command::kMasterArm, 0, 1.0}));
    CHECK(f.world->submit({f.world->tick(), fl::command::kSelectStation, 1, 0.0}));
    const fm::BodyState& s = f.flight->jet().state();
    const sim::Vec3 nose = sim::rotate(s.attitude, {1.0, 0.0, 0.0});
    const sim::Entity hot = hot_source(f, s.position + nose * 2000.0);
    f.run(0.1);  // a full Systems period: the seeker refreshes on it
    const fl::JetView shot = f.flight->view(*f.world);
    CHECK(shot.seeker_locked);  // the head self-acquired the hot source
    CHECK(f.flight->rail_seeker().target == f.world->ecs().sim_id(hot));
    CHECK(!shot.has_target);  // ...and the radar never locked: no Track
    CHECK(shot.shoot_cue);    // the cue is the KESTREL's own lock
}

// Row 21's cue gates (review 189 m5): a selected station that holds nothing
// (kNone), or a store that launches nothing (a tank: the data gives it no
// weapon), is not a shot, however the arm switch and the radar agree.
VIPER_TEST("flight: the cue refuses an empty station and a non-weapon store") {
    // An empty station: armed, but nothing on station 1.
    FightWorld f;
    CHECK(f.world->submit({f.world->tick(), fl::command::kMasterArm, 0, 1.0}));
    CHECK(f.world->submit({f.world->tick(), fl::command::kSelectStation, 0, 0.0}));
    f.run(0.1);
    CHECK(!f.flight->view(*f.world).shoot_cue);
    // A tank: a store with no weapon behind it (kNoWeapon in release()).
    std::array<fm::Store, fm::kStations> loadout{};
    loadout[1] = fm::Store::kTank370;
    FightWorld t(true, seam_setup(), loadout);
    CHECK(t.world->submit({t.world->tick(), fl::command::kMasterArm, 0, 1.0}));
    CHECK(t.world->submit({t.world->tick(), fl::command::kSelectStation, 1, 0.0}));
    t.run(0.1);
    CHECK(!t.flight->view(*t.world).shoot_cue);
}

// The view's target picture blends in JetView::lerp: the position interpolates
// when both ticks hold a target, and the has_target and shoot_cue flags snap
// to the newer tick (b), like the stores. Deterministic: no blend across a
// lock edge, and the same inputs give the same result.
VIPER_TEST("flight: JetView::lerp blends the target position and snaps the flags") {
    fl::JetView a;
    a.has_target = true;
    a.target_ecef = {0.0, 0.0, 0.0};
    a.shoot_cue = false;
    fl::JetView b;
    b.has_target = true;
    b.target_ecef = {2000.0, 0.0, 0.0};
    b.shoot_cue = true;
    // Both ticks hold a target: the position blends, the flags snap to b.
    const fl::JetView mid = fl::JetView::lerp(a, b, 0.5);
    CHECK(mid.has_target);
    CHECK(mid.shoot_cue);
    CHECK(mid.target_ecef.x == 1000.0);
    CHECK(fl::JetView::lerp(a, b, 0.0).target_ecef.x == 0.0);
    CHECK(fl::JetView::lerp(a, b, 1.0).target_ecef.x == 2000.0);
    // The newer tick lost the lock: the flags snap to false, the position is
    // b's (no blend back to a's target).
    fl::JetView lost;
    lost.has_target = false;
    lost.target_ecef = {777.0, 0.0, 0.0};
    const fl::JetView m2 = fl::JetView::lerp(a, lost, 0.5);
    CHECK(!m2.has_target);
    CHECK(!m2.shoot_cue);
    CHECK(m2.target_ecef.x == 777.0);
    // The newer tick gained the lock: the flags snap to true, the position is
    // b's (no blend from a, which held none).
    fl::JetView gained;
    gained.has_target = true;
    gained.target_ecef = {500.0, 0.0, 0.0};
    const fl::JetView m3 = fl::JetView::lerp(lost, gained, 0.5);
    CHECK(m3.has_target);
    CHECK(m3.target_ecef.x == 500.0);
}

// Review 176 S1: the seam end to end — the real radar's lock, the real
// LauncherSupportSystem and a launched round. The target is the live bandit:
// the configuration S1 found broken (support rejected the lock every tick,
// because the bandit carried no world components) is now the tested path.
// The assertion the review asked for: the aim point appears while supported
// and stops on kBreakLock.
VIPER_TEST("fight: the radar lock supports the launched round, and stops on TMS down") {
    FightWorld f(true, seam_setup());
    CHECK(lock_bandit(f));
    if (f.radar().mode != av::RadarMode::Track) {
        return;
    }
    const std::vector<sim::VehicleState> b = bandits(f);
    CHECK(b.size() == 1);
    if (b.size() != 1) {
        return;
    }
    // Launch a test round at the locked bandit, from the jet's state: the
    // launcher is the jet, the intended target the bandit (what the radar's
    // Designation names).
    const sim::SimId jet = f.jet();
    CHECK(jet.valid());
    sim::Vec3 jet_pos{};
    sim::Vec3 jet_vel{};
    sim::Quat jet_att{};
    for (const sim::VehicleState& s : f.flight->vehicles().states(*f.world)) {
        if (s.id == jet) {
            jet_pos = s.ecef;
            jet_vel = s.velocity;
            jet_att = s.attitude;
        }
    }
    const std::optional<std::uint16_t> type = f.session->library.find("test_missile");
    CHECK(type.has_value());
    if (!type.has_value()) {
        return;
    }
    wp::LaunchState ls;
    ls.ecef = jet_pos;
    ls.velocity = jet_vel;
    ls.attitude = jet_att;
    ls.launcher = jet;
    ls.target = b[0].id;
    const sim::SimId munition = f.world->ecs().sim_id(
        wp::spawn_munition(*f.world, f.session->library, type.value_or(0), ls, nullptr));
    // Re-fetched by id at every read: a new entity may have moved the chunk
    // storage (the stores tests carry the same caution).
    const auto guidance = [&]() -> const wp::MunitionGuidance& {
        return f.world->ecs().get<wp::MunitionGuidance>(f.world->ecs().find(munition));
    };
    // The first support refresh: the aim point appears. It is the
    // designation's point — up to one support interval (0.5 s) old when read,
    // so within the bandit's travel over that long — not the launch point.
    f.run(1.0);
    const sim::Vec3 aim1 = guidance().aim_point;
    CHECK(sim::norm_squared(aim1) > 0.0);
    world::Designation* des = nullptr;
    f.world->ecs().each<fl::StoresControl, world::Designation>(
        [&](sim::Entity, fl::StoresControl&, world::Designation& d) { des = &d; });
    CHECK(des != nullptr);
    if (des == nullptr) {
        return;
    }
    CHECK(des->kind == world::designation::kTrack);
    CHECK(des->target == b[0].id);
    CHECK(sim::norm(aim1 - des->point_ecef) < 200.0);
    // It keeps refreshing while the lock holds: the bandit moves, the
    // designation point moves with it.
    f.run(1.0);
    const sim::Vec3 aim2 = guidance().aim_point;
    CHECK(aim2 != aim1);
    // TMS down: the lock is over, the designation cleared — the refresh
    // stops where it stood.
    CHECK(f.world->submit(
        {f.world->tick(), av::command::kRadar, av::radar_setting::kBreakLock, 0.0}));
    f.run(0.5);  // the command lands; at most one last refresh before it does
    const std::uint32_t frozen_tick = guidance().last_support_tick;
    const sim::Vec3 frozen_aim = guidance().aim_point;
    f.run(2.0);  // four support intervals with no lock
    CHECK(f.radar().mode == av::RadarMode::Search);
    CHECK(guidance().last_support_tick == frozen_tick);
    CHECK(guidance().aim_point == frozen_aim);
}

VIPER_TEST("fight: snapshots carry the fight; runs stay identical") {
    FightWorld a;
    a.run(20.0);
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(*a.world);
    FightWorld b{false};
    CHECK(sim::load_snapshot(*b.world, bytes).ok);
    CHECK(b.world->state_hash() == a.world->state_hash());
    a.run(40.0);
    b.run(40.0);
    CHECK(b.world->state_hash() == a.world->state_hash());
    FightWorld c;
    c.run(60.0);
    CHECK(c.world->state_hash() == a.world->state_hash());
}
