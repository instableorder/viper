// The target drone (W03): the scripted point-mass model, its triggers, and
// that a drone is deterministic state like everything else.
#include "test_harness.hpp"

#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/sim/world.hpp>
#include <viper/targets/drone.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace sim = viper::sim;
namespace tg = viper::targets;
namespace wd = viper::world;
namespace dm = viper::core::dm;

namespace {

constexpr double kDeg = 0.017453292519943295;
constexpr double kG0 = viper::fm::kG0;
constexpr double kLat = 36.6;
constexpr double kLon = -115.5;

const tg::DroneData& data() {
    static const tg::DroneData d =
        tg::DroneData::load(std::filesystem::path{VIPER_DATA_DIR} / "world");
    return d;
}

struct DroneWorld {
    std::unique_ptr<sim::World> world;
    viper::world::Environment env;
    std::unique_ptr<sim::Vehicles> vehicles;
    tg::DroneType* drones = nullptr;

    DroneWorld() {
        world = std::make_unique<sim::World>(11);
        sim::register_engine_components(world->ecs());
        wd::register_components(world->ecs());
        vehicles = std::make_unique<sim::Vehicles>(*world);
        drones = &vehicles->add(std::make_unique<tg::DroneType>(*world, env, data()));
    }

    sim::SimId add(const tg::DroneSpawn& spawn) {
        const sim::Entity e = drones->spawn(*world, spawn);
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

    [[nodiscard]] const tg::Drone& drone(sim::SimId id) const {
        return world->ecs().get<tg::Drone>(world->ecs().find(id));
    }

    [[nodiscard]] const sim::Vec3& position(sim::SimId id) const {
        return world->ecs().get<wd::Kinematics>(world->ecs().find(id)).ecef;
    }

    void run(double seconds) {
        world->run_until(world->tick() + static_cast<sim::Tick>(seconds * sim::kBaseRateHz));
    }
};

// A stationary dummy munition (Signature category Munition) at a point.
sim::Entity add_munition(DroneWorld& w, const sim::Vec3& ecef, std::uint8_t side) {
    sim::Ecs& ecs = w.world->ecs();
    const sim::Entity e = ecs.create<wd::Signature, wd::Kinematics>();
    ecs.get<wd::Signature>(e).category = wd::category::kMunition;
    ecs.get<wd::Signature>(e).side = side;
    ecs.get<wd::Kinematics>(e).ecef = ecef;
    return e;
}

double height_of(const sim::VehicleState& v) {
    return sim::geo::to_geodetic(v.ecef).height.si();
}

double heading_of(const sim::VehicleState& v) {
    const sim::geo::Geodetic g = sim::geo::to_geodetic(v.ecef);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    return dm::atan2(sim::dot(v.velocity, n.east), sim::dot(v.velocity, n.north)) / kDeg;
}

}  // namespace

VIPER_TEST("targets: the data files load") {
    const tg::DroneData& d = data();
    CHECK(d.mass > 1000.0);
    CHECK(d.n_max > 5.0 && d.n_min < 0.0);
    CHECK(d.twr_mil.a.size() >= 2 && d.twr_mil.b.size() >= 2);
    CHECK(d.twr_ab.a.size() >= 2 && d.twr_ab.b.size() >= 2);
    // The drag curve joins up at the drag rise.
    CHECK(std::abs(d.zero_lift_drag(d.mach_drag_rise) - d.cd0) < 1e-12);
    CHECK(std::abs(d.zero_lift_drag(d.mach_supersonic) - d.cd0_supersonic) < 1e-12);
    // Idle below military, military below afterburner.
    CHECK(d.thrust_per_weight(0.0, 0.4, 0.0) < d.thrust_per_weight(1.0, 0.4, 0.0));
    CHECK(d.thrust_per_weight(1.0, 0.4, 0.0) < d.thrust_per_weight(2.0, 0.4, 0.0));
    // Thrust falls with height.
    CHECK(d.thrust_per_weight(1.0, 0.4, 15000.0) < d.thrust_per_weight(1.0, 0.4, 0.0));
    // Heat follows the throttle.
    CHECK(d.heat(0.0) < d.heat(1.0) && d.heat(1.0) < d.heat(2.0));
    // The trim throttle sits between idle and full for a sane cruise.
    const double trim = d.trim_throttle(220.0, 6000.0, 0.66, 316.0);
    CHECK(trim > 0.0 && trim < 2.0);
}

VIPER_TEST("targets: level 1 g at trim throttle holds speed") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 90.0;
    s.tas = 220.0;
    // No legs: the drone holds wings level at 1 g at its trim throttle.
    const sim::SimId id = w.add(s);
    const std::optional<sim::VehicleState> first = w.state(id);
    CHECK(first.has_value());
    if (first) {
        CHECK(first->kind == wd::kind::kDrone);  // published as kind 2
    }
    w.run(60.0);
    const std::optional<sim::VehicleState> v = w.state(id);
    CHECK(v.has_value());
    if (v) {
        CHECK(std::abs(sim::norm(v->velocity) - 220.0) < 1.0);
        CHECK(std::abs(height_of(*v) - 6000.0) < 50.0);
    }
    CHECK(w.drone(id).load > 0.9 && w.drone(id).load < 1.1);
}

VIPER_TEST("targets: a sustained 6 g turn at military power loses speed") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 500.0;  // low and dense: the 6 g stays above the lift limit
    s.heading_deg = 0.0;
    s.tas = 220.0;
    // A coordinated level turn to the right: the bank whose cos is 1/6 keeps
    // the lift's vertical part at 1 g.
    const double bank = std::acos(1.0 / 6.0);
    s.legs.push_back(tg::Leg{
        .until_tick = 40000, .n = 6.0F, .bank = static_cast<float>(bank), .throttle = 1.0F});
    const sim::SimId id = w.add(s);

    // The hand calculation from the data: a coordinated level turn at n g
    // turns at g sqrt(n^2 - 1) / V and bleeds speed at g (T - D) / W, the
    // drag from the polar at the load factor. Integrated separately, with
    // the same ordering as the sim step (everything from the old velocity).
    const tg::DroneData& d = data();
    const viper::fm::Air air = viper::fm::isa(500.0, 0.0);
    const double weight = d.mass * kG0;
    double v = 220.0;
    double heading = 0.0;
    double t = 0.0;
    const double dt_ref = 1e-4;
    for (int guard = 0; heading < dm::kPi && guard < 10000000; ++guard) {
        const double q = 0.5 * air.density * v * v;
        const double n_flown = std::min(6.0, q * d.wing_area * d.cl_max / weight);
        const double cl = n_flown * weight / (q * d.wing_area);
        const double drag =
            q * d.wing_area * (d.zero_lift_drag(v / air.sound_speed) + d.induced_k * cl * cl);
        const double twr = d.thrust_per_weight(1.0, v / air.sound_speed, 500.0);
        const double v_next = v + kG0 * (twr - drag / weight) * dt_ref;
        heading += kG0 * std::sqrt(n_flown * n_flown - 1.0) / v * dt_ref;
        v = v_next;
        t += dt_ref;
    }
    const double v_ref = v;

    w.run(t);
    const std::optional<sim::VehicleState> got = w.state(id);
    CHECK(got.has_value());
    if (got) {
        const double v_sim = sim::norm(got->velocity);
        CHECK(v_sim < 215.0);  // the turn costs speed
        CHECK(std::abs(v_sim - v_ref) <= 0.02 * v_ref);
        const double turned = std::abs(heading_of(*got) - 0.0);
        CHECK(turned > 175.0 && turned < 185.0);
        CHECK(std::abs(height_of(*got) - 500.0) < 30.0);  // the turn stayed level
    }
}

VIPER_TEST("targets: the lift limit caps the load factor and the log says so") {
    // A capturing sink for the drone's log lines.
    class CaptureSink final : public viper::core::LogSink {
    public:
        std::vector<std::string> lines;
        void write(const viper::core::LogRecord&, std::string_view line) override {
            lines.push_back(std::string(line));
        }
        void flush() override {}
    };
    auto sink = std::make_shared<CaptureSink>();
    viper::core::Logger& log = viper::core::Logger::instance();
    log.add_sink(sink);

    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 15000.0;  // thin air: 7 g is far above what the lift can give
    s.heading_deg = 0.0;
    s.tas = 220.0;
    s.legs.push_back(tg::Leg{.until_tick = 4000, .n = 7.0F, .bank = 0.0F, .throttle = 1.0F});
    const sim::SimId id = w.add(s);
    w.run(2.0);

    log.remove_sink(sink.get());
    CHECK(w.drone(id).lift_limited == 1);
    CHECK(w.drone(id).load < 7.0);
    int limit_lines = 0;
    for (const std::string& line : sink->lines) {
        if (line.find("lift-limited") != std::string::npos &&
            line.find("7.0 g") != std::string::npos) {
            ++limit_lines;
        }
    }
    CHECK(limit_lines == 1);  // once per leg, not once per tick
}

VIPER_TEST("targets: a dead drone flies ballistically to the ground") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 90.0;
    s.tas = 220.0;
    const sim::SimId id = w.add(s);
    const sim::Vec3 start = w.position(id);
    w.world->ecs().get<wd::Health>(w.world->ecs().find(id)).dead = 1;

    w.run(5.0);
    const std::optional<sim::VehicleState> v = w.state(id);
    CHECK(v.has_value());
    if (v) {
        // Falling, but still moving forward: ballistic, not dropped.
        const sim::geo::Geodetic g = sim::geo::to_geodetic(v->ecef);
        const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
        CHECK(height_of(*v) < 5990.0 && height_of(*v) > 5000.0);
        CHECK(sim::dot(v->velocity, n.down) > 10.0);
        CHECK(sim::norm(v->velocity) > 150.0);
    }

    w.run(40.0);
    CHECK(w.drone(id).crashed == 1);
    CHECK(w.world->ecs().get<wd::Health>(w.world->ecs().find(id)).dead == 1);
    CHECK(sim::norm(w.position(id) - start) > 5000.0);  // it flew, it did not drop
    CHECK(!w.state(id).has_value());                    // a crashed drone is no longer a vehicle
}

VIPER_TEST("targets: OnRangeBelow waits for a munition on another side") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 0.0;
    s.tas = 220.0;
    s.side = 0;
    s.legs.push_back(tg::Leg{.until_tick = 2000,
                             .n = 4.0F,
                             .bank = 1.0F,
                             .throttle = 1.0F,
                             .trigger = tg::trigger::kOnRangeBelow,
                             .trigger_value = 3000.0F});
    const sim::SimId id = w.add(s);
    const sim::Vec3 pos = w.position(id);
    const sim::geo::Geodetic g = sim::geo::to_geodetic(pos);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);

    // A munition on the drone's own side: the leg must not start.
    add_munition(w, pos + n.north * 1000.0, 0);
    w.run(1.0);
    CHECK(w.drone(id).leg == 0);
    CHECK(w.drone(id).armed == 0);
    CHECK(w.drone(id).load < 1.05);  // still holding 1 g

    // A hostile one inside 3 km: the leg starts and flies.
    add_munition(w, pos + n.north * 2000.0, 1);
    w.run(0.5);
    CHECK(w.drone(id).armed == 1);
    CHECK(w.drone(id).load > 2.0);  // turning at 4 g now
    w.run(5.0);
    CHECK(w.drone(id).leg == 1);  // past the last leg
    CHECK(w.drone(id).leg_count == 1);
    CHECK(w.drone(id).load < 1.05);  // holding again
}

VIPER_TEST("targets: legs run in order and the drone holds after the last leg") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 0.0;
    s.tas = 220.0;
    s.legs.push_back(tg::Leg{.until_tick = 800, .n = 1.5F, .bank = 0.6F, .throttle = 1.0F});
    s.legs.push_back(tg::Leg{.until_tick = 1600, .n = 1.0F, .bank = 0.0F, .throttle = 0.25F});
    const sim::SimId id = w.add(s);
    // The first leg ends at tick 800: one tick past it, the second flies.
    w.run(2.0 + 1.0 / sim::kBaseRateHz);
    CHECK(w.drone(id).leg == 1);  // the first leg ended at tick 800
    const std::optional<sim::VehicleState> mid = w.state(id);
    CHECK(mid.has_value());
    if (!mid) {
        return;
    }
    const double heading_mid = heading_of(*mid);
    CHECK(std::abs(heading_mid) > 1.0);  // the first leg turned it
    w.run(2.0);
    CHECK(w.drone(id).leg == 2);  // past the last leg
    CHECK(std::abs(w.drone(id).hold_throttle - 0.25F) < 1e-6F);
    const std::optional<sim::VehicleState> at_end = w.state(id);
    CHECK(at_end.has_value());
    if (!at_end) {
        return;
    }
    const double heading_end = heading_of(*at_end);
    w.run(2.0);
    const std::optional<sim::VehicleState> after = w.state(id);
    CHECK(after.has_value());
    if (after) {
        // Wings level at 1 g: the heading holds.
        CHECK(std::abs(heading_of(*after) - heading_end) < 0.1);
    }
}

VIPER_TEST("targets: a script longer than the legs is refused") {
    DroneWorld w;
    tg::DroneSpawn s;
    for (int i = 0; i < 17; ++i) {
        s.legs.push_back(tg::Leg{});
    }
    CHECK(w.drones->spawn(*w.world, s).is_null());
    s.legs.resize(16);
    CHECK(!w.drones->spawn(*w.world, s).is_null());
}

VIPER_TEST("targets: snapshots carry drones; runs stay identical") {
    const auto setup = [](DroneWorld& w) {
        tg::DroneSpawn s;
        s.lat_deg = kLat + 0.1;
        s.lon_deg = kLon;
        s.altitude = 6000.0;
        s.heading_deg = 30.0;
        s.tas = 230.0;
        s.legs.push_back(tg::Leg{.until_tick = 8000, .n = 3.0F, .bank = 0.5F, .throttle = 1.0F});
        s.legs.push_back(tg::Leg{.until_tick = 12000, .n = 1.0F, .bank = 0.0F, .throttle = 0.5F});
        // A triggered leg that never fires: the drone holds after 12000.
        s.legs.push_back(tg::Leg{.until_tick = 0,
                                 .n = 5.0F,
                                 .bank = -1.0F,
                                 .throttle = 2.0F,
                                 .trigger = tg::trigger::kOnRangeBelow,
                                 .trigger_value = 3000.0F});
        (void)w.add(s);
    };
    DroneWorld a;
    setup(a);
    a.run(15.0);  // mid-script: the first leg is still flying
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(*a.world);

    DroneWorld b;
    CHECK(sim::load_snapshot(*b.world, bytes).ok);
    CHECK(b.world->state_hash() == a.world->state_hash());
    a.run(45.0);
    b.run(45.0);
    CHECK(b.world->state_hash() == a.world->state_hash());

    DroneWorld c;
    setup(c);
    c.run(60.0);
    CHECK(c.world->state_hash() == a.world->state_hash());
}

VIPER_TEST("targets: the same script gives the same final state hash") {
    const auto run_once = []() {
        DroneWorld w;
        tg::DroneSpawn s;
        s.lat_deg = kLat - 0.2;
        s.lon_deg = kLon + 0.1;
        s.altitude = 8000.0;
        s.heading_deg = 210.0;
        s.tas = 240.0;
        s.side = 1;
        s.legs.push_back(tg::Leg{.until_tick = 4000, .n = 2.0F, .bank = -0.8F, .throttle = 1.0F});
        s.legs.push_back(tg::Leg{.until_tick = 8000, .n = 5.0F, .bank = 0.4F, .throttle = 2.0F});
        s.legs.push_back(tg::Leg{.until_tick = 2000,
                                 .n = 6.0F,
                                 .bank = 0.0F,
                                 .throttle = 1.0F,
                                 .trigger = tg::trigger::kOnSeekerActive});
        (void)w.add(s);
        w.run(60.0);
        return w.world->state_hash();
    };
    CHECK(run_once() == run_once());
}