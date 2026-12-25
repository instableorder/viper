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
#include <cstdio>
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

// A capturing sink for the drone's log lines.
class CaptureSink final : public viper::core::LogSink {
public:
    std::vector<std::string> lines;
    void write(const viper::core::LogRecord&, std::string_view line) override {
        lines.push_back(std::string(line));
    }
    void flush() override {}
};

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
    // Spot checks straight from the CSV numbers (data/world/drone_twr_mil.csv,
    // drone_twr_ab.csv, drone.csv), independent of the loader's interpolation:
    // exact table cells and hand-blended values. A wrong axis order, a wrong
    // interpolation or a wrong drag-rise blend would move these by O(0.1).
    CHECK(std::abs(d.thrust_per_weight(1.0, 0.4, 5000.0) - 0.35) < 1e-12);
    CHECK(std::abs(d.thrust_per_weight(2.0, 0.8, 10000.0) - 0.425) < 1e-12);
    // Idle to military is linear: at half throttle, half of idle plus half of
    // military: 0.5 (0.05 0.48 + 0.48) = 0.252.
    CHECK(std::abs(d.thrust_per_weight(0.5, 0.4, 0.0) - 0.5 * (0.05 * 0.48 + 0.48)) < 1e-12);
    // The drag rise blends cd0 to cd0_supersonic: at M 1.025, halfway.
    CHECK(std::abs(d.zero_lift_drag(1.025) - 0.036) < 1e-12);
}

VIPER_TEST("targets: level 1 g at trim throttle holds speed") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 90.0;
    s.speed = 220.0;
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
    s.speed = 220.0;
    // A coordinated level turn to the right: the bank whose cos is 1/6 keeps
    // the lift's vertical part at 1 g.
    const double bank = std::acos(1.0 / 6.0);
    s.legs.push_back(tg::Leg{
        .until_tick = 40000, .n = 6.0F, .bank = static_cast<float>(bank), .throttle = 1.0F});
    const sim::SimId id = w.add(s);

    // The hand calculation, from the CSV numbers straight (data/world/
    // drone.csv and drone_twr_mil.csv), not from the loader or the blend
    // code under test: a coordinated level turn at n g turns at
    // g sqrt(n^2 - 1) / V and bleeds speed at g (T - D) / W, the drag from
    // the polar at the load factor. Integrated separately, with the same
    // ordering as the sim step (everything from the old velocity). The
    // plain constants (mass, wing area, cl_max, induced_k) and the ISA come
    // from the data and the atmosphere library; the drag and thrust to
    // weight come from the CSV cells below. At 500 m the whole turn stays
    // below the drag rise (mach_drag_rise 0.85, M about 0.5 to 0.65), so
    // the zero-lift drag is just cd0 = 0.022, and the lift cap (about
    // 11.5 g here) never binds at 6 g.
    const tg::DroneData& d = data();
    const viper::fm::Air air = viper::fm::isa(500.0, 0.0);
    constexpr double kCd0 = 0.022;  // drone.csv: cd0
    // Military thrust to weight at 500 m, bilinear between the CSV cells
    // (0.4, 0) 0.48, (0.8, 0) 0.46, (0.4, 5000) 0.35, (0.8, 5000) 0.35,
    // clamped outside, as the table lookup does.
    const auto twr_mil_500 = [](double mach) {
        double tm = (mach - 0.4) / (0.8 - 0.4);
        tm = std::clamp(tm, 0.0, 1.0);
        const double at_0 = 0.48 + tm * (0.46 - 0.48);
        const double at_5000 = 0.35;  // both 5000 m cells are 0.35
        const double ta = 500.0 / 5000.0;
        return at_0 + ta * (at_5000 - at_0);
    };
    const double weight = d.mass * kG0;
    double v = 220.0;
    double heading = 0.0;
    double t = 0.0;
    const double dt_ref = 1e-4;
    for (int guard = 0; heading < dm::kPi && guard < 10000000; ++guard) {
        const double q = 0.5 * air.density * v * v;
        const double n_flown = std::min(6.0, q * d.wing_area * d.cl_max / weight);
        const double cl = n_flown * weight / (q * d.wing_area);
        const double drag = q * d.wing_area * (kCd0 + d.induced_k * cl * cl);
        const double twr = twr_mil_500(v / air.sound_speed);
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
        // The plan: the loss after 180 degrees matches within 2 %. The band
        // is on the loss, not on the speed: 2 % of 220 m/s is about 3.4 m/s,
        // most of a loss of about 45 to 50 m/s.
        CHECK(std::abs((220.0 - v_sim) - (220.0 - v_ref)) <= 0.02 * (220.0 - v_ref));
        const double turned = std::abs(heading_of(*got) - 0.0);
        CHECK(turned > 175.0 && turned < 185.0);
        CHECK(std::abs(height_of(*got) - 500.0) < 30.0);  // the turn stayed level
    }
}

VIPER_TEST("targets: the lift limit caps the load factor and the log says so") {
    auto sink = std::make_shared<CaptureSink>();
    viper::core::Logger& log = viper::core::Logger::instance();
    log.add_sink(sink);

    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 15000.0;  // thin air: 7 g is far above what the lift can give
    s.heading_deg = 0.0;
    s.speed = 220.0;
    s.legs.push_back(tg::Leg{.until_tick = 4000, .n = 7.0F, .bank = 0.0F, .throttle = 1.0F});
    const sim::SimId id = w.add(s);
    w.run(2.0);

    log.remove_sink(sink.get());
    const tg::DroneData& d = data();
    CHECK(w.drone(id).lift_limited == 1);
    CHECK(w.drone(id).load < 7.0);
    // The limited value itself: n_lift = 0.5 rho V^2 S cl_max / (m g0) from
    // the ISA and the CSV constants, at the drone's speed and height now.
    // The last step flew one tick earlier; the difference is far below 1 %.
    {
        const std::optional<sim::VehicleState> v = w.state(id);
        CHECK(v.has_value());
        if (v) {
            const double n_lift = 0.5 * viper::fm::isa(height_of(*v), 0.0).density *
                                  sim::norm(v->velocity) * sim::norm(v->velocity) * d.wing_area *
                                  d.cl_max / (d.mass * kG0);
            CHECK(std::abs(w.drone(id).load - n_lift) <= 0.01 * n_lift);
        }
    }
    int limit_lines = 0;
    for (const std::string& line : sink->lines) {
        if (line.find("lift-limited") != std::string::npos &&
            line.find("7.0 g") != std::string::npos) {
            ++limit_lines;
        }
    }
    CHECK(limit_lines == 1);  // once per leg, not once per tick
    // The logged number: the line fires on the first tick of the leg, at the
    // spawn speed and height, so it says n_lift at 220 m/s and 15 000 m.
    {
        const double n0 = 0.5 * viper::fm::isa(15000.0, 0.0).density * 220.0 * 220.0 * d.wing_area *
                          d.cl_max / (d.mass * kG0);
        char want[48];
        std::snprintf(want, sizeof(want), "lift-limited to %.1f g", n0);
        bool found = false;
        for (const std::string& line : sink->lines) {
            if (line.find(want) != std::string::npos) {
                found = true;
            }
        }
        CHECK(found);
    }
}

VIPER_TEST("targets: a command past the structure alone is structure-limited") {
    auto sink = std::make_shared<CaptureSink>();
    viper::core::Logger& log = viper::core::Logger::instance();
    log.add_sink(sink);

    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 500.0;  // dense air: at 220 m/s the lift gives about 11.5 g
    s.heading_deg = 0.0;
    s.speed = 220.0;
    const tg::DroneData& d = data();
    s.legs.push_back(tg::Leg{.until_tick = 4000,
                             .n = static_cast<float>(d.n_max + 1.0),
                             .bank = 0.0F,
                             .throttle = 1.0F});  // 10 g: past the 9 g structure
    const sim::SimId id = w.add(s);
    // One second: the turn bleeds speed, but the lift limit has not fallen
    // to the structure yet, so the structure is what cuts.
    w.run(1.0);

    log.remove_sink(sink.get());
    CHECK(std::abs(w.drone(id).load - d.n_max) < 0.01);  // cut to 9 g, not less
    CHECK(w.drone(id).lift_limited == 0);                // not a lift cut
    int struct_lines = 0;
    int lift_lines = 0;
    char want[48];
    std::snprintf(want, sizeof(want), "structure-limited to %.1f g", d.n_max);
    for (const std::string& line : sink->lines) {
        if (line.find("structure-limited") != std::string::npos) {
            ++struct_lines;
            CHECK(line.find(want) != std::string::npos);
        }
        if (line.find("lift-limited") != std::string::npos) {
            ++lift_lines;
        }
    }
    CHECK(struct_lines == 1);  // logged once, as structure-limited
    CHECK(lift_lines == 0);    // and never as lift-limited
}

VIPER_TEST("targets: a dead drone flies ballistically to the ground") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 90.0;
    s.speed = 220.0;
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

VIPER_TEST("targets: a live drone that reaches the ground is dead, crashed, uncollected") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 300.0;
    s.heading_deg = 0.0;
    s.speed = 220.0;
    // A dive: negative n pushes the lift down with gravity.
    s.legs.push_back(tg::Leg{.until_tick = 8000, .n = -1.0F, .bank = 0.0F, .throttle = 1.0F});
    const sim::SimId id = w.add(s);

    w.run(10.0);  // from 300 m at about 2 g down: it is on the ground well inside
    CHECK(w.drone(id).crashed == 1);
    const wd::Health& health = w.world->ecs().get<wd::Health>(w.world->ecs().find(id));
    CHECK(health.dead == 1);
    CHECK(health.value == 0.0);
    const wd::Kinematics& kin = w.world->ecs().get<wd::Kinematics>(w.world->ecs().find(id));
    CHECK(sim::norm(kin.velocity) == 0.0);  // stopped
    CHECK(sim::norm(kin.acceleration) == 0.0);
    CHECK(!w.state(id).has_value());  // left out of the vehicle states
    // The wreck is no longer a radar target (A12): RCS zeroed, heat cold.
    const wd::Signature& sig = w.world->ecs().get<wd::Signature>(w.world->ecs().find(id));
    CHECK(sig.rcs[0] == 0.0 && sig.rcs[1] == 0.0 && sig.rcs[2] == 0.0);
    CHECK(sig.heat == 0.0);
}

VIPER_TEST("targets: Signature.heat follows the flown throttle, and goes cold") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 0.0;
    s.speed = 220.0;
    s.legs.push_back(tg::Leg{.until_tick = 800, .n = 1.0F, .bank = 0.0F, .throttle = 1.0F});
    s.legs.push_back(tg::Leg{.until_tick = 1600, .n = 1.0F, .bank = 0.0F, .throttle = 0.25F});
    const sim::SimId id = w.add(s);
    const tg::DroneData& d = data();

    w.run(1.0);  // tick 400: leg 1, military power
    CHECK(std::abs(w.world->ecs().get<wd::Signature>(w.world->ecs().find(id)).heat - d.heat(1.0)) <
          1e-9);
    w.run(1.5);  // tick 1000: leg 2 at quarter throttle
    CHECK(w.drone(id).leg == 1);
    CHECK(std::abs(w.world->ecs().get<wd::Signature>(w.world->ecs().find(id)).heat - d.heat(0.25)) <
          1e-9);
    w.run(1.5 + 1.0 / sim::kBaseRateHz);  // tick 1601: past the last leg, holding at 0.25
    CHECK(w.drone(id).leg == 2);
    CHECK(std::abs(w.world->ecs().get<wd::Signature>(w.world->ecs().find(id)).heat - d.heat(0.25)) <
          1e-9);

    w.world->ecs().get<wd::Health>(w.world->ecs().find(id)).dead = 1;
    w.run(0.5);
    CHECK(w.world->ecs().get<wd::Signature>(w.world->ecs().find(id)).heat == 0.0);  // cold
}

VIPER_TEST("targets: the ballistic fall matches gravity plus zero-lift drag") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 90.0;
    s.speed = 220.0;
    const sim::SimId id = w.add(s);
    const sim::Vec3 v0 = w.world->ecs().get<wd::Kinematics>(w.world->ecs().find(id)).velocity;
    const sim::Vec3 p0 = w.position(id);
    w.world->ecs().get<wd::Health>(w.world->ecs().find(id)).dead = 1;

    // One second of fall: the change of velocity against the first-order
    // expectation from the start state, -g up - (q S CD0 / m) v_hat, a few
    // percent (the drag direction turns about 2.5 degrees in that second).
    w.run(1.0);
    const sim::Vec3 v1 = w.world->ecs().get<wd::Kinematics>(w.world->ecs().find(id)).velocity;
    const tg::DroneData& d = data();
    const sim::geo::Geodetic g0 = sim::geo::to_geodetic(p0);
    const sim::Vec3 up = -sim::geo::ned_frame(g0.latitude, g0.longitude).down;
    const viper::fm::Air air = viper::fm::isa(6000.0, 0.0);
    const double q = 0.5 * air.density * 220.0 * 220.0;
    const sim::Vec3 expected = -up * kG0 - (v0 / 220.0) * (q * d.wing_area * d.cd0 / d.mass);
    const sim::Vec3 actual = v1 - v0;
    CHECK(sim::norm(actual - expected) <= 0.03 * sim::norm(expected));
}

VIPER_TEST("targets: OnRangeBelow waits for a munition on another side") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 0.0;
    s.speed = 220.0;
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

VIPER_TEST("targets: an until bearing leg ends when the threat draws astern") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 0.0;  // north, straight at the threat
    s.speed = 220.0;
    s.side = 0;
    // Turn left at 3 g until the nearest hostile bears 180 degrees: the
    // plan's beam/drag helper leg. The bank is the coordinated one for the
    // load factor (acos of 1/n, negative for left). 3 g is near the thrust-
    // drag balance at 220 m/s and 6000 m, so the speed — and with it the turn
    // rate — holds up while the bearing sweeps.
    s.legs.push_back(tg::Leg{.n = 3.0F,
                             .bank = -static_cast<float>(dm::acos(1.0 / 3.0)),
                             .throttle = 1.0F,
                             .until_kind = tg::until::kThreatBearing,
                             .until_value = 180.0F});
    const sim::SimId id = w.add(s);
    const sim::Vec3 pos = w.position(id);
    const sim::geo::Geodetic g = sim::geo::to_geodetic(pos);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);

    // No threat: the condition never fires and the leg runs on.
    w.run(10.0);
    CHECK(w.drone(id).leg == 0);
    CHECK(w.drone(id).load > 2.0);  // still turning

    // A hostile 5 km dead ahead: the drone turns away, the threat's bearing
    // sweeps from 0 through the beam towards astern, and the leg ends within
    // a degree of 180. A 3 g turn at 220 m/s is a ~47 s circle, and the
    // bearing passes 179 about 40% of the way round, so 45 s is past the
    // crossing with room to spare.
    add_munition(w, pos + n.north * 5000.0, 1);
    w.run(45.0);
    CHECK(w.drone(id).leg == 1);  // the leg ended
    // And it ended for the right reason: the drone is now roughly southbound,
    // the threat behind it (its velocity has a negative north component).
    const sim::Vec3 vel = w.world->ecs().get<wd::Kinematics>(w.world->ecs().find(id)).velocity;
    CHECK(sim::dot(vel, n.north) < 0.0);

    // The version and the fields: the leg carried the new fields across the
    // component, and the component says version 3 (W08 added them, W15 the
    // target altitude).
    CHECK(tg::Drone::kVersion == 3);
}

VIPER_TEST("targets: a target altitude leg dives there and levels off") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 4000.0;
    s.speed = 200.0;
    s.legs.push_back(
        {.until_tick = 60 * 400, .throttle = tg::Leg::kThrottleHold, .target_altitude = 1500.0F});
    const sim::SimId id = w.add(s);
    const auto height = [&] {
        const auto& kin = w.world->ecs().get<wd::Kinematics>(w.world->ecs().find(id));
        return sim::geo::to_geodetic(kin.ecef).height.si();
    };
    w.run(10.0);
    CHECK(height() < 3200.0);
    CHECK(height() > 1500.0);
    w.run(35.0);
    CHECK(height() > 1450.0);
    CHECK(height() < 1550.0);
}

VIPER_TEST("targets: an until range leg ends when the threat closes inside the value") {
    const auto setup = [](DroneWorld& w, float until_m) {
        tg::DroneSpawn s;
        s.lat_deg = kLat;
        s.lon_deg = kLon + 0.5;  // its own drone, away from the other test's
        s.altitude = 6000.0;
        s.heading_deg = 0.0;
        s.speed = 220.0;
        s.side = 0;
        // Straight at the threat (1 g, wings level) until it is inside
        // until_m: the leg ends on the condition, not on a tick.
        s.legs.push_back(tg::Leg{.n = 1.0F,
                                 .bank = 0.0F,
                                 .throttle = tg::Leg::kThrottleHold,
                                 .until_kind = tg::until::kThreatRange,
                                 .until_value = until_m});
        return w.add(s);
    };

    // The threat closes at 220 m/s from 5 km: inside 2 km after ~13.6 s.
    DroneWorld w;
    const sim::SimId id = setup(w, 2000.0F);
    const sim::Vec3 pos = w.position(id);
    const sim::geo::Geodetic g = sim::geo::to_geodetic(pos);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    add_munition(w, pos + n.north * 5000.0, 1);
    w.run(10.0);  // range ~2800 m: not yet
    CHECK(w.drone(id).leg == 0);
    w.run(5.0);  // range ~1700 m: the leg has ended
    CHECK(w.drone(id).leg == 1);

    // The same script with the threat still outside the value: the leg runs.
    DroneWorld w2;
    const sim::SimId id2 = setup(w2, 1000.0F);
    const sim::Vec3 pos2 = w2.position(id2);
    const sim::geo::Geodetic g2 = sim::geo::to_geodetic(pos2);
    const sim::geo::NedFrame n2 = sim::geo::ned_frame(g2.latitude, g2.longitude);
    add_munition(w2, pos2 + n2.north * 5000.0, 1);
    w2.run(15.0);  // range ~1700 m: above the 1 km value
    CHECK(w2.drone(id2).leg == 0);
}

VIPER_TEST("targets: the hold sentinel throttle leaves the hold throttle alone") {
    // Two drones, one spawn: one with a plain leg at the hold sentinel, one
    // without legs. The sentinel leg must not move the hold throttle, so the
    // two fly identically (the same trim throttle from the same spawn).
    const auto spawn = [](DroneWorld& w, double lon, bool sentinel) {
        tg::DroneSpawn s;
        s.lat_deg = kLat + 0.3;
        s.lon_deg = lon;
        s.altitude = 6000.0;
        s.heading_deg = 90.0;
        s.speed = 230.0;
        s.side = 0;
        if (sentinel) {
            s.legs.push_back(tg::Leg{
                .until_tick = 800, .n = 1.0F, .bank = 0.0F, .throttle = tg::Leg::kThrottleHold});
        }
        return w.add(s);
    };
    DroneWorld w;
    const sim::SimId sentinel = spawn(w, kLon, true);
    const sim::SimId plain = spawn(w, kLon + 0.5, false);
    w.run(5.0);  // past the sentinel leg's 800-tick end
    CHECK(w.drone(sentinel).leg == 1);
    CHECK(w.drone(sentinel).hold_throttle == w.drone(plain).hold_throttle);

    // A fixed throttle still becomes the hold when its leg ends (the
    // behaviour the sentinel must not disturb).
    DroneWorld w2;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon + 1.0;
    s.altitude = 6000.0;
    s.heading_deg = 90.0;
    s.speed = 230.0;
    s.side = 0;
    s.legs.push_back(tg::Leg{.until_tick = 800, .n = 1.0F, .bank = 0.0F, .throttle = 2.0F});
    const sim::SimId id = w2.add(s);
    w2.run(5.0);
    CHECK(w2.drone(id).hold_throttle == 2.0F);
}

VIPER_TEST("targets: until legs cross a snapshot with their fields") {
    // The until fields are saved: a drone with an until leg saves, reloads
    // into a second world and keeps flying the same script to the same hash.
    const auto setup = [](DroneWorld& w) {
        tg::DroneSpawn s;
        s.lat_deg = kLat - 0.1;
        s.lon_deg = kLon;
        s.altitude = 6000.0;
        s.heading_deg = 0.0;
        s.speed = 220.0;
        s.side = 0;
        // Straight and level until the threat is inside 3 km, then a plain
        // leg. With no threat the until leg never ends, so the test puts one
        // in: the run below has the until leg end mid-flight and the plain
        // leg run after it.
        s.legs.push_back(tg::Leg{.n = 1.0F,
                                 .bank = 0.0F,
                                 .throttle = tg::Leg::kThrottleHold,
                                 .until_kind = tg::until::kThreatRange,
                                 .until_value = 3000.0F});
        s.legs.push_back(tg::Leg{.until_tick = 4000, .n = 1.0F, .bank = 0.0F, .throttle = 1.0F});
        return w.add(s);
    };
    DroneWorld a;
    const sim::SimId id = setup(a);
    const sim::Vec3 pos = a.position(id);
    const sim::geo::Geodetic g = sim::geo::to_geodetic(pos);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    // 5 km ahead: the until leg ends when the range closes inside 3 km,
    // about 9.1 s in; the plain leg then runs its 4000 ticks.
    add_munition(a, pos + n.north * 5000.0, 1);
    a.run(4.0);  // the until leg is still flying
    CHECK(a.drone(id).leg == 0);
    const std::vector<std::uint8_t> snap = sim::save_snapshot(*a.world);
    a.run(20.0);  // both legs done, holding
    CHECK(a.drone(id).leg == 2);
    const std::uint64_t hash_a = a.world->state_hash();

    DroneWorld b;
    setup(b);
    CHECK(sim::load_snapshot(*b.world, snap).ok);
    b.run(20.0);
    CHECK(b.world->state_hash() == hash_a);
}

VIPER_TEST("targets: a plain leg after a triggered leg runs after it") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 0.0;
    s.speed = 220.0;
    s.side = 0;
    // A break, then a roll-out, then a second plain leg: the classic
    // "break, then ..." script.
    s.legs.push_back(tg::Leg{.until_tick = 800,
                             .n = 4.0F,
                             .bank = 1.0F,
                             .throttle = 1.0F,
                             .trigger = tg::trigger::kOnRangeBelow,
                             .trigger_value = 3000.0F});
    s.legs.push_back(tg::Leg{.until_tick = 1600, .n = 1.5F, .bank = 0.0F, .throttle = 1.0F});
    // The second plain leg chains from the end of the first (4400), not
    // from the end of the triggered leg: a regression that re-based only
    // on a triggered leg would drop this one as already expired.
    s.legs.push_back(tg::Leg{.until_tick = 800, .n = 2.0F, .bank = 0.0F, .throttle = 1.0F});
    const sim::SimId id = w.add(s);

    // No munition yet: the triggered leg waits, past the tick (1600) a
    // spawn-counted plain leg would already be expired at.
    w.run(5.0);  // tick 2000
    CHECK(w.drone(id).leg == 0);
    CHECK(w.drone(id).armed == 0);

    // A hostile inside 3 km: the break starts at tick 2000 and ends at
    // 2800; the roll-out then counts its 1600 ticks from 2800, to 4400.
    const sim::Vec3 pos = w.position(id);
    const sim::geo::Geodetic g = sim::geo::to_geodetic(pos);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    add_munition(w, pos + n.north * 2000.0, 1);
    w.run(2.1);                   // tick 2840: the break ended, the roll-out is flying
    CHECK(w.drone(id).leg == 1);  // not dropped as already expired
    CHECK(w.drone(id).armed == 0);
    CHECK(std::abs(w.drone(id).load - 1.5) < 0.01);  // flying the roll-out's 1.5 g

    // The roll-out ends at 2800 + 1600 = 4400: the second plain leg then
    // runs from 4400, its 800 ticks to 5200.
    w.run(4.0);  // tick 4440
    CHECK(w.drone(id).leg == 2);
    CHECK(std::abs(w.drone(id).load - 2.0) < 0.01);
    w.run(2.0);  // tick 5240: past 5200, the hold.
    CHECK(w.drone(id).leg == 3);
    CHECK(w.drone(id).load < 1.05);
}

VIPER_TEST("targets: the W17 triggers never fire, even with a munition close") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 0.0;
    s.speed = 220.0;
    s.side = 0;
    s.legs.push_back(tg::Leg{.until_tick = 2000,
                             .n = 6.0F,
                             .bank = 1.0F,
                             .throttle = 1.0F,
                             .trigger = tg::trigger::kOnLaunchDetected});
    const sim::SimId id1 = w.add(s);
    tg::DroneSpawn s2 = s;
    s2.lat_deg = kLat + 0.1;
    s2.legs[0].trigger = tg::trigger::kOnSeekerActive;
    const sim::SimId id2 = w.add(s2);

    // A hostile munition 500 m from each drone: well inside any range a
    // range trigger would use, and the two deferred triggers must ignore it
    // until the W17 threat feed exists.
    for (const sim::SimId id : {id1, id2}) {
        const sim::Vec3 pos = w.position(id);
        const sim::geo::Geodetic g = sim::geo::to_geodetic(pos);
        const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
        add_munition(w, pos + n.north * 500.0, 1);
    }
    w.run(10.0);
    for (const sim::SimId id : {id1, id2}) {
        CHECK(w.drone(id).leg == 0);  // the leg never started
        CHECK(w.drone(id).armed == 0);
        CHECK(w.drone(id).load > 0.95 && w.drone(id).load < 1.05);  // holding 1 g
    }
}

VIPER_TEST("targets: legs run in order and the drone holds after the last leg") {
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 0.0;
    s.speed = 220.0;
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

VIPER_TEST("targets: the hold after the last leg flies at its throttle, without limit") {
    // A choice, documented: after the last leg the drone holds at the
    // throttle of the leg before. At afterburner that accelerates without
    // limit; at idle it decays. Neither re-trims.
    DroneWorld w;
    tg::DroneSpawn s;
    s.lat_deg = kLat;
    s.lon_deg = kLon;
    s.altitude = 6000.0;
    s.heading_deg = 0.0;
    s.speed = 220.0;
    s.legs.push_back(tg::Leg{.until_tick = 800, .n = 1.0F, .bank = 0.0F, .throttle = 2.0F});
    const sim::SimId id_ab = w.add(s);
    tg::DroneSpawn s2 = s;
    s2.lat_deg = kLat + 0.1;
    s2.legs[0].throttle = 0.0F;  // idle
    const sim::SimId id_idle = w.add(s2);

    w.run(30.0);  // both holds fly for 30 s past their last leg
    const std::optional<sim::VehicleState> ab = w.state(id_ab);
    const std::optional<sim::VehicleState> idle = w.state(id_idle);
    CHECK(ab.has_value());
    CHECK(idle.has_value());
    if (ab) {
        CHECK(sim::norm(ab->velocity) > 240.0);  // afterburner: faster than 220
    }
    if (idle) {
        CHECK(sim::norm(idle->velocity) < 200.0);  // idle: slower than 220
    }
    CHECK(std::abs(w.drone(id_ab).hold_throttle - 2.0F) < 1e-6F);
    CHECK(std::abs(w.drone(id_idle).hold_throttle - 0.0F) < 1e-6F);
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

VIPER_TEST("targets: an unknown trigger or dispense value is refused") {
    DroneWorld w;
    tg::DroneSpawn s;
    // A trigger past kOnSeekerActive would fall into the switch default and
    // freeze the script forever: refused at spawn, not flown half-known.
    s.legs.push_back(tg::Leg{.trigger = 4});
    CHECK(w.drones->spawn(*w.world, s).is_null());
    s.legs.clear();
    s.legs.push_back(tg::Leg{.dispense = 3});  // past kChaff
    CHECK(w.drones->spawn(*w.world, s).is_null());
    s.legs.clear();
    // The known values are fine, including the deferred W17 triggers.
    s.legs.push_back(
        tg::Leg{.trigger = tg::trigger::kOnSeekerActive, .dispense = tg::dispense::kChaff});
    CHECK(!w.drones->spawn(*w.world, s).is_null());
}

VIPER_TEST("targets: snapshots carry drones, armed legs included; runs stay identical") {
    const auto setup = [](DroneWorld& w) {
        tg::DroneSpawn s;
        s.lat_deg = kLat + 0.1;
        s.lon_deg = kLon;
        s.altitude = 15000.0;  // thin air: the 7 g leg is lift-limited
        s.heading_deg = 30.0;
        s.speed = 230.0;
        s.side = 0;
        s.legs.push_back(tg::Leg{.until_tick = 4000, .n = 7.0F, .bank = 0.5F, .throttle = 1.0F});
        s.legs.push_back(tg::Leg{.until_tick = 12000,
                                 .n = 5.0F,
                                 .bank = -1.0F,
                                 .throttle = 2.0F,
                                 .trigger = tg::trigger::kOnRangeBelow,
                                 .trigger_value = 3000.0F});
        s.legs.push_back(tg::Leg{.until_tick = 20000, .n = 1.0F, .bank = 0.0F, .throttle = 0.5F});
        return w.add(s);
    };
    // The hostile munition goes in at tick 4800 (12 s), 2 km from the drone:
    // the 7 g leg has ended (tick 4000, lift-limited, limit_noted set), the
    // drone waits at the triggered leg, and the munition arms it.
    const auto arm = [](DroneWorld& w, sim::SimId id) {
        const sim::Vec3 pos = w.position(id);
        const sim::geo::Geodetic g = sim::geo::to_geodetic(pos);
        const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
        add_munition(w, pos + n.north * 2000.0, 1);
    };

    DroneWorld a;
    const sim::SimId id = setup(a);
    a.run(12.0);  // tick 4800: waiting at the triggered leg
    CHECK(a.drone(id).leg == 1);
    CHECK(a.drone(id).armed == 0);
    CHECK(a.drone(id).limit_noted == 1);  // the 7 g leg was lift-limited
    const std::vector<std::uint8_t> waiting = sim::save_snapshot(*a.world);
    arm(a, id);
    a.run(1.0);  // tick 5200: the triggered leg is armed and flying
    CHECK(a.drone(id).armed == 1);
    CHECK(a.drone(id).leg_start_tick == 4800U);
    const std::vector<std::uint8_t> armed = sim::save_snapshot(*a.world);
    a.run(32.0);  // tick 18000: the triggered leg ended at 4800 + 12000 = 16800,
                  // so the plain leg counts from there and plain_base is
                  // non-zero while it flies.
    CHECK(a.drone(id).leg == 2);
    CHECK(a.drone(id).plain_base == 16800U);
    const std::vector<std::uint8_t> flying = sim::save_snapshot(*a.world);
    a.run(15.0);  // tick 24000 (60 s)
    const std::uint64_t hash_a = a.world->state_hash();

    // Reload from the wait: the reload, the munition and the rest of the run
    // must land on the same state as the live run.
    DroneWorld b;
    setup(b);
    b.run(12.0);
    CHECK(sim::load_snapshot(*b.world, waiting).ok);
    arm(b, id);
    b.run(48.0);  // tick 24000
    CHECK(b.world->state_hash() == hash_a);

    // Reload straight into the armed leg: armed, leg_start_tick, limit_noted
    // and hold_throttle must survive the reload.
    DroneWorld c;
    setup(c);
    CHECK(sim::load_snapshot(*c.world, armed).ok);
    CHECK(c.drone(id).armed == 1);
    CHECK(c.drone(id).leg_start_tick == 4800U);
    c.run(47.0);  // tick 24000
    CHECK(c.world->state_hash() == hash_a);

    // Reload into the plain leg flying after the trigger: plain_base must
    // cross the snapshot with its 16800, or the leg would end at 20000
    // instead of 36800 and the run would diverge.
    DroneWorld d;
    setup(d);
    CHECK(sim::load_snapshot(*d.world, flying).ok);
    CHECK(d.drone(id).plain_base == 16800U);
    d.run(15.0);  // tick 24000
    CHECK(d.world->state_hash() == hash_a);
}

VIPER_TEST("targets: the same script gives the same final state hash") {
    const auto run_once = []() {
        DroneWorld w;
        tg::DroneSpawn s;
        s.lat_deg = kLat - 0.2;
        s.lon_deg = kLon + 0.1;
        s.altitude = 8000.0;
        s.heading_deg = 210.0;
        s.speed = 240.0;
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