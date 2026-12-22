// L1 AI bandit (crude-fight slice S10): the point-mass flight model, the
// behaviours, and that bandits are deterministic state like everything else.
// Plus W-gate P5: the bandit is a killable target — the fuze's generic damage
// path kills it and the damage log names the shot.
#include "guidance_test_support.hpp"
#include "test_harness.hpp"

#include <viper/core/dmath.hpp>
#include <viper/flight/bandit.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <vector>

namespace sim = viper::sim;
namespace fl = viper::flight;
namespace dm = viper::core::dm;
namespace world = viper::world;
namespace wp = viper::weapons;

namespace {

// kLat, kLon and kDeg come from guidance_test_support.hpp — the shared test
// site, the same values this file's bandits have always flown at.
constexpr double kMetresPerDegLat = 111000.0;

const fl::BanditData& data() {
    static const fl::BanditData d =
        fl::BanditData::load(std::filesystem::path{VIPER_DATA_DIR} / "ai" / "bandit_l1.csv");
    return d;
}

struct BanditWorld {
    std::unique_ptr<sim::World> world;
    viper::world::Environment env;
    std::unique_ptr<sim::Vehicles> vehicles;
    fl::BanditType* bandits = nullptr;

    BanditWorld() {
        world = std::make_unique<sim::World>(11);
        sim::register_engine_components(world->ecs());
        vehicles = std::make_unique<sim::Vehicles>(*world);
        bandits = &vehicles->add(std::make_unique<fl::BanditType>(*world, *vehicles, env, data()));
    }

    // A bandit `north` m north of the reference point.
    sim::SimId add(double north, double alt, double heading, double speed,
                   fl::BanditBehaviour b = fl::BanditBehaviour::Straight, sim::SimId target = {}) {
        const sim::Entity e = bandits->spawn(*world, {.lat_deg = kLat + north / kMetresPerDegLat,
                                                      .lon_deg = kLon,
                                                      .altitude = alt,
                                                      .heading_deg = heading,
                                                      .speed = speed,
                                                      .behaviour = b,
                                                      .target = target});
        return world->ecs().sim_id(e);
    }

    [[nodiscard]] std::optional<sim::VehicleState> state(sim::SimId id) const {
        for (const sim::VehicleState& v : vehicles->states(*world)) {
            if (v.id == id) {
                return v;
            }
        }
        return std::nullopt;
    }

    [[nodiscard]] const fl::Bandit& bandit(sim::SimId id) const {
        return world->ecs().get<fl::Bandit>(world->ecs().find(id));
    }

    void run(double seconds) {
        world->run_until(world->tick() + static_cast<sim::Tick>(seconds * sim::kBaseRateHz));
    }
};

double height_of(const sim::VehicleState& v) {
    return sim::geo::to_geodetic(v.ecef).height.si();
}

double heading_of(const sim::VehicleState& v) {
    const sim::geo::Geodetic g = sim::geo::to_geodetic(v.ecef);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    return dm::atan2(sim::dot(v.velocity, n.east), sim::dot(v.velocity, n.north)) / kDeg;
}

double angle_deg(const sim::Vec3& a, const sim::Vec3& b) {
    return dm::atan2(sim::norm(sim::cross(a, b)), sim::dot(a, b)) / kDeg;
}

}  // namespace

VIPER_TEST("bandit: the data file loads and its curves join up") {
    const fl::BanditData& d = data();
    CHECK(d.fingerprint != 0);
    CHECK(d.mass > 5000.0 && d.n_max > 5.0 && d.roll_rate > 1.0);
    const double rho0 = viper::fm::kSeaLevelDensity;
    CHECK(std::abs(d.thrust(0.8, rho0, 0.0) - d.thrust_mil) < 1e-6);
    CHECK(std::abs(d.thrust(1.0, rho0, 0.0) - d.thrust_max) < 1e-6);
    CHECK(d.thrust(1.0, 0.5 * rho0, 0.0) < d.thrust_max);
    CHECK(std::abs(d.zero_lift_drag(d.mach_drag_rise) - d.cd0) < 1e-12);
    CHECK(std::abs(d.zero_lift_drag(d.mach_supersonic) - d.cd0_supersonic) < 1e-12);
}

VIPER_TEST("bandit: Straight holds heading, altitude and speed") {
    BanditWorld w;
    const sim::SimId id = w.add(0.0, 6000.0, 90.0, 220.0);
    w.run(120.0);
    const std::optional<sim::VehicleState> s = w.state(id);
    CHECK(s.has_value());
    if (s) {
        CHECK(std::abs(height_of(*s) - 6000.0) < 50.0);
        CHECK(std::abs(sim::norm(s->velocity) - 220.0) < 15.0);
        CHECK(std::abs(heading_of(*s) - 90.0) < 2.0);
    }
}

VIPER_TEST("bandit: a break turn stays inside the load limit and bleeds speed") {
    BanditWorld w;
    // The attacker 3 km behind, pointing at the fighter: it breaks.
    const sim::SimId attacker = w.add(-3000.0, 4500.0, 0.0, 230.0);
    const sim::SimId id = w.add(0.0, 4500.0, 0.0, 230.0, fl::BanditBehaviour::Fight, attacker);
    double peak_load = 0.0;
    double peak_rate = 0.0;
    double last_heading = 0.0;
    bool defended = false;
    for (int i = 0; i < 80; ++i) {
        w.run(0.1);
        const std::optional<sim::VehicleState> s = w.state(id);
        CHECK(s.has_value());
        if (!s) {
            return;
        }
        peak_load = std::max(peak_load, w.bandit(id).load);
        defended |= w.world->ecs().get<fl::BanditAi>(w.world->ecs().find(id)).phase ==
                    fl::BanditPhase::Defend;
        const double h = heading_of(*s);
        if (i > 0) {
            peak_rate =
                std::max(peak_rate, std::abs(dm::wrap_pi((h - last_heading) * kDeg)) / kDeg / 0.1);
        }
        last_heading = h;
    }
    CHECK(defended);
    CHECK(peak_load <= data().n_max + 1e-9);
    CHECK(peak_load > 6.0);
    CHECK(peak_rate > 12.0 && peak_rate < 30.0);  // deg/s: a fighter's break turn
    const std::optional<sim::VehicleState> end = w.state(id);
    CHECK(end.has_value() && sim::norm(end->velocity) < 230.0);
}

VIPER_TEST("bandit: Fight gets behind a straight-flying target from head-on") {
    BanditWorld w;
    const sim::SimId target = w.add(25000.0, 6000.0, 180.0, 220.0);
    const sim::SimId id = w.add(0.0, 6000.0, 0.0, 230.0, fl::BanditBehaviour::Fight, target);
    bool saw_intercept = false;
    bool behind = false;
    for (int i = 0; i < 1800 && !behind; ++i) {  // 180 s
        w.run(0.1);
        const std::optional<sim::VehicleState> a = w.state(id);
        const std::optional<sim::VehicleState> t = w.state(target);
        CHECK(a.has_value() && t.has_value());
        if (!a || !t) {
            return;
        }
        const sim::Entity e = w.world->ecs().find(id);
        saw_intercept |= w.world->ecs().get<fl::BanditAi>(e).phase == fl::BanditPhase::Intercept;
        const sim::Vec3 rel = t->ecef - a->ecef;
        const double range = sim::norm(rel);
        behind = range < 2500.0 && angle_deg(t->velocity, rel) < 45.0 &&
                 angle_deg(a->velocity, rel) < 30.0;
    }
    CHECK(saw_intercept);
    CHECK(behind);
}

VIPER_TEST("bandit: it pulls up above the floor instead of flying into the ground") {
    BanditWorld w;
    const sim::SimId id = w.add(0.0, 1500.0, 0.0, 250.0);
    w.world->ecs().get<fl::BanditAi>(w.world->ecs().find(id)).altitude = 100.0;  // asks to go low
    double lowest = 1e9;
    for (int i = 0; i < 600; ++i) {
        w.run(0.1);
        const std::optional<sim::VehicleState> s = w.state(id);
        CHECK(s.has_value());
        if (!s) {
            return;
        }
        lowest = std::min(lowest, height_of(*s));
    }
    CHECK(lowest > 600.0);
    CHECK(w.bandit(id).status == fl::BanditStatus::Flying);
}

VIPER_TEST("bandit: destroyed bandits are no longer vehicles") {
    BanditWorld w;
    const sim::SimId id = w.add(0.0, 6000.0, 0.0, 220.0);
    CHECK(w.state(id).has_value());
    CHECK(fl::BanditType::destroy(*w.world, id));
    CHECK(!w.state(id).has_value());
    CHECK(!fl::BanditType::destroy(*w.world, sim::SimId{999}));
    w.run(1.0);
    CHECK(!w.state(id).has_value());
}

VIPER_TEST("bandit: snapshots carry bandits; runs stay identical") {
    const auto setup = [](BanditWorld& w) {
        const sim::SimId t = w.add(20000.0, 5000.0, 180.0, 220.0, fl::BanditBehaviour::Weave);
        (void)w.add(0.0, 6000.0, 0.0, 230.0, fl::BanditBehaviour::Fight, t);
    };
    BanditWorld a;
    setup(a);
    a.run(30.0);
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(*a.world);

    BanditWorld b;
    CHECK(sim::load_snapshot(*b.world, bytes).ok);
    CHECK(b.world->state_hash() == a.world->state_hash());
    a.run(60.0);
    b.run(60.0);
    CHECK(b.world->state_hash() == a.world->state_hash());

    BanditWorld c;
    setup(c);
    c.run(90.0);
    CHECK(c.world->state_hash() == a.world->state_hash());
}

// --- W-gate P4 (DR-74): the bandit carries the world components the seam reads ---
// The bandit stays the source of truth for its motion; Kinematics mirrors it
// every tick, so the radar-lock→weapons seam (launcher support, the rail
// seeker) sees the live bandit like any other world entity.

VIPER_TEST("bandit: the spawn carries the world components the seam reads") {
    BanditWorld w;
    const sim::SimId id = w.add(0.0, 6000.0, 90.0, 220.0);
    const sim::Entity e = w.world->ecs().find(id);
    CHECK(w.world->ecs().has<world::Kinematics>(e));
    CHECK(w.world->ecs().has<world::Signature>(e));
    if (!w.world->ecs().has<world::Kinematics>(e) || !w.world->ecs().has<world::Signature>(e)) {
        return;
    }
    // The spawn state, mirrored exactly: what the Bandit starts with, and
    // what the vehicle state (the radar's view) reports.
    const fl::Bandit& b = w.bandit(id);
    const world::Kinematics& k = w.world->ecs().get<world::Kinematics>(e);
    CHECK(k.ecef == b.ecef);
    CHECK(k.velocity == b.velocity);
    CHECK(k.attitude == b.attitude);
    CHECK(k.acceleration == sim::Vec3{});  // the mirror leaves it zero
    const std::optional<sim::VehicleState> s = w.state(id);
    CHECK(s.has_value() && s->ecef == k.ecef && s->velocity == k.velocity);

    // The signature: the drone's figures at military power at a fighter's
    // length (DR-64 tuning values; the kill scenarios tune against these).
    const world::Signature& sig = w.world->ecs().get<world::Signature>(e);
    CHECK(sig.category == world::category::kAir);
    CHECK(sig.side == 1);  // hostile: the player jet is side 0
    CHECK(sig.heat == 25.0);
    CHECK(sig.skin_heat == 0.0);
    const std::array<double, 3> want_aspect{0.2, 0.6, 1.0};
    const std::array<double, 3> want_rcs{1.5, 5.0, 2.5};
    CHECK(sig.heat_aspect == want_aspect);
    CHECK(sig.rcs == want_rcs);
    CHECK(sig.size == 15.0);
    CHECK(sig.hardness == 1);

    // The Health the fuze damages: kBanditHealth, pinned so the unit suite
    // carries the value the kill scenarios tune against (the kill test's round
    // does 1.0 damage, so it would pass for any Health up to 1).
    CHECK(w.world->ecs().has<world::Health>(e));
    if (w.world->ecs().has<world::Health>(e)) {
        CHECK(w.world->ecs().get<world::Health>(e).value == 0.5);
        CHECK(w.world->ecs().get<world::Health>(e).dead == 0);
    }
}

VIPER_TEST("bandit: Kinematics mirrors the flight every tick, every behaviour") {
    BanditWorld w;
    const sim::SimId straight = w.add(0.0, 6000.0, 90.0, 220.0);
    const sim::SimId fighter =
        w.add(20000.0, 6000.0, 180.0, 230.0, fl::BanditBehaviour::Fight, straight);
    const sim::Vec3 start_straight = w.bandit(straight).ecef;
    const sim::Vec3 start_fighter = w.bandit(fighter).ecef;
    // A straight flyer and a fight flyer, checked after every step: the
    // mirror is in the same tick as the motion, so it is exact, never a tick
    // behind (a mirror moved before the motion update fails the first check).
    for (int i = 0; i < 100; ++i) {
        w.run(0.1);
        for (const sim::SimId id : {straight, fighter}) {
            const sim::Entity e = w.world->ecs().find(id);
            const fl::Bandit& b = w.bandit(id);
            const world::Kinematics& k = w.world->ecs().get<world::Kinematics>(e);
            CHECK(k.ecef == b.ecef);
            CHECK(k.velocity == b.velocity);
            CHECK(k.attitude == b.attitude);
            CHECK(k.acceleration == sim::Vec3{});
        }
    }
    // The mirror tracks real motion, not the spawn state: both flew.
    CHECK(sim::norm(w.bandit(straight).ecef - start_straight) > 1000.0);
    CHECK(sim::norm(w.bandit(fighter).ecef - start_fighter) > 1000.0);
}

VIPER_TEST("bandit: the crash mirrors too — the Kinematics shows the wreck at rest") {
    BanditWorld w;
    const sim::SimId id = w.add(0.0, 6000.0, 90.0, 220.0);
    const sim::Entity e = w.world->ecs().find(id);
    fl::Bandit& b = w.world->ecs().get<fl::Bandit>(e);
    // 100 m below the flat plane: the next step crashes it.
    sim::geo::Geodetic g = sim::geo::to_geodetic(b.ecef);
    g.height = sim::metres(-100.0);
    b.ecef = sim::geo::to_ecef(g);
    w.run(0.1);
    CHECK(b.status == fl::BanditStatus::Crashed);
    const world::Kinematics& k = w.world->ecs().get<world::Kinematics>(e);
    CHECK(k.ecef == b.ecef);
    CHECK(k.velocity == sim::Vec3{});  // the crash zeroes it; the mirror shows it
    CHECK(k.attitude == b.attitude);
}

// --- W-gate P5: the bandit is a killable target -------------------------------
// The fuze's damage model is generic over the world components — it iterates
// entities carrying Health + Kinematics + Signature (game/weapons fuze.cpp) —
// and the spawn carries Health with the P4 seam components, so a burst near a
// bandit damages it and the scenario runner's hit verdict (Health dead plus
// this shot's burst in the damage log) can fire. Driven through the real
// munition and fuze systems with the real test_round (an impact-fuze round,
// armed at once): head-on into the bandit's half-size it is a direct hit, the
// burst kills it, and the damage log names the target and the munition.

namespace {

// The kill test's world: the bandit mover (BanditType's own step, through a
// Vehicles container registered ahead of the fuze, as the flight is in the
// session), the munition dynamics and the fuze over it, and the real weapon
// library. No generic mover of its own: the bandit moves under its own step
// only, so what the fuze tests is the bandit's real motion.
struct KillWorld {
    std::unique_ptr<sim::World> world;
    viper::world::Environment env;
    std::unique_ptr<sim::Vehicles> vehicles;
    fl::BanditType* bandits = nullptr;
    std::unique_ptr<wp::MunitionSystem> munitions;
    std::unique_ptr<wp::FuzeSystem> fuze;
    sim::EventBuffer events;
    std::unique_ptr<wp::WeaponLibrary> lib;

    KillWorld()
        : lib(std::make_unique<wp::WeaponLibrary>(std::filesystem::path{VIPER_DATA_DIR} /
                                                  "weapons")) {
        world = std::make_unique<sim::World>(11);
        sim::register_engine_components(world->ecs());
        world::register_components(world->ecs());
        wp::register_components(world->ecs());
        vehicles = std::make_unique<sim::Vehicles>(*world);
        bandits = &vehicles->add(std::make_unique<fl::BanditType>(*world, *vehicles, env, data()));
        munitions = std::make_unique<wp::MunitionSystem>(*world, env, *lib);
        munitions->set_event_sink(&events);
        fuze = std::make_unique<wp::FuzeSystem>(*world, env, *lib, *munitions);
        fuze->set_event_sink(&events);
    }
};

}  // namespace

VIPER_TEST("bandit: a warhead burst kills it and the damage log names the shot") {
    KillWorld w;
    // The bandit: straight, south, 220 m/s at 6000 m.
    const sim::Entity e = w.bandits->spawn(*w.world, {.lat_deg = kLat,
                                                      .lon_deg = kLon,
                                                      .altitude = 6000.0,
                                                      .heading_deg = 180.0,
                                                      .speed = 220.0,
                                                      .behaviour = fl::BanditBehaviour::Straight,
                                                      .target = {}});
    const sim::SimId id = w.world->ecs().sim_id(e);
    // The spawn carries the Health the fuze damages (the killable target).
    CHECK(w.world->ecs().has<world::Health>(e));
    if (!w.world->ecs().has<world::Health>(e)) {
        return;
    }
    CHECK(w.world->ecs().get<world::Health>(e).value > 0.0);
    CHECK(w.world->ecs().get<world::Health>(e).dead == 0);

    // The round: 80 m south of the bandit, head-on at 1500 m/s. The bandit
    // flies south along the same line, so they meet on it; inside the
    // bandit's half-size (7.5 m of its 15 m size) the impact fuze reads a
    // direct hit, and test_round's burst (damage_at_centre 1, every factor
    // 1) out-damages the bandit's Health.
    const std::optional<std::uint16_t> type = w.lib->find("test_round");
    CHECK(type.has_value());
    if (!type.has_value()) {
        return;
    }
    const world::Kinematics& bk = w.world->ecs().get<world::Kinematics>(e);
    const sim::geo::Geodetic bg = sim::geo::to_geodetic(bk.ecef);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(bg.latitude, bg.longitude);
    wp::LaunchState ls;
    ls.ecef = bk.ecef - ned.north * 80.0;  // 80 m south of the bandit
    ls.velocity = ned.north * 1500.0;      // head-on along the same line
    // Body x along the flight path, z local down (the weapons tests'
    // convention, via the shared quat_from_axes).
    ls.attitude = quat_from_axes(ned.north, sim::cross(ned.down, ned.north), ned.down);
    const sim::Entity m = wp::spawn_munition(*w.world, *w.lib, *type, ls, &w.events);
    const sim::SimId mun_id = w.world->ecs().sim_id(m);

    // Fly: head-on at 1720 m/s closing, the 80 m close in ~0.05 s.
    bool dead = false;
    for (int i = 0; i < 400 && !dead; ++i) {  // 1 s: far past the meeting
        w.world->step();
        dead = w.world->ecs().get<wp::MunitionBody>(m).phase == wp::phase::kDead;
    }
    CHECK(dead);
    if (!dead) {
        return;
    }
    CHECK(w.world->ecs().get<wp::MunitionBody>(m).end_reason == wp::end_reason::kFuzed);

    // The burst killed the bandit...
    const world::Health& h = w.world->ecs().get<world::Health>(e);
    CHECK(h.dead == 1);
    CHECK(h.value == 0.0);
    // ...and the damage log names the target and this shot's burst.
    const wp::DamageLog* log = wp::damage_log(*w.world);
    CHECK(log != nullptr);
    if (log == nullptr) {
        return;
    }
    bool named = false;
    for (std::size_t i = 0; i < log->size(); ++i) {
        const wp::DamageRecord rec = log->at(i);
        if (rec.event.target == id && rec.event.munition == mun_id) {
            named = true;
            CHECK(rec.event.direct);  // inside the bandit's half-size
            CHECK(rec.amount > 0.0);
        }
    }
    CHECK(named);
}

VIPER_TEST("bandit: a bandit without the mirror components still steps (an old save)") {
    BanditWorld w;
    sim::Ecs& ecs = w.world->ecs();
    // A world from before the alignment: Bandit and BanditAi, no world
    // components (a save from before DR-74 loads such an entity). It is
    // invisible to the seam and unkillable until components are added on load
    // (future work); this test only pins that the step tolerates their absence.
    const sim::Entity e = ecs.create<fl::Bandit, fl::BanditAi>();
    fl::Bandit& b = ecs.get<fl::Bandit>(e);
    const sim::Vec3 pos = sim::geo::to_ecef(
        {sim::radians(kLat * kDeg), sim::radians(kLon * kDeg), sim::metres(6000.0)});
    b.ecef = pos;
    b.velocity = {0.0, 0.0, -220.0};  // any direction: the step normalises it
    fl::BanditAi& ai = ecs.get<fl::BanditAi>(e);
    ai.behaviour = fl::BanditBehaviour::Straight;
    ai.altitude = 6000.0;
    ai.speed = 220.0;
    w.bandits->step(*w.world);  // the step must not assume the components exist
    CHECK(b.status == fl::BanditStatus::Flying);
    CHECK(sim::norm(b.ecef - pos) > 0.0);   // it flew one tick
    CHECK(!ecs.has<world::Kinematics>(e));  // and none was added
}
