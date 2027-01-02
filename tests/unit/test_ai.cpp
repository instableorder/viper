// AI pilots (viper/ai): from a direction to lift and load, and a pilot who holds what they began
// with. How well they fly is viper_ai_bench's business.
#include "test_harness.hpp"

#include <viper/ai/formation.hpp>
#include <viper/ai/ground.hpp>
#include <viper/ai/leg.hpp>
#include <viper/ai/pilot.hpp>
#include <viper/ai/steer.hpp>
#include <viper/ai/traffic.hpp>
#include <viper/avionics/navigation.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/flight/flight.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/mission/route.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>
#include <viper/world/runway.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace ai = viper::ai;
namespace av = viper::avionics;
namespace fi = viper::fight;
namespace fl = viper::flight;
namespace sim = viper::sim;

namespace {

constexpr sim::Vec3 kNorth{1.0, 0.0, 0.0};
constexpr sim::Vec3 kEast{0.0, 1.0, 0.0};
constexpr sim::Vec3 kUp{0.0, 0.0, -1.0};  // north, east, down
constexpr ai::TurnLimits kGentle{.time = 2.0, .side = 9.80665, .vertical = 3.0};

bool near(double a, double b, double within = 1e-9) {
    return std::abs(a - b) < within;
}

struct Game {
    sim::World world{5};
    fi::FlightWorld flying{world, std::filesystem::path(VIPER_DATA_DIR), nullptr};
};

fl::Spawn in_the_air() {
    fl::Spawn spawn;
    spawn.altitude = 6000.0;
    spawn.tas = 220.0;
    spawn.heading_deg = 90.0;
    return spawn;
}

}  // namespace

VIPER_TEST("steer: straight on needs 1 g upwards") {
    const ai::Lift lift = ai::turn_towards(kNorth * 200.0, kNorth, kUp, kGentle);
    CHECK(near(sim::dot(lift.direction, kUp), 1.0));
    CHECK(near(lift.load, 1.0));
}

VIPER_TEST("steer: a turn banks as far as its limit and to the right side") {
    const ai::Lift right = ai::turn_towards(kNorth * 200.0, kEast, kUp, kGentle);
    CHECK(near(sim::dot(right.direction, kEast), std::sqrt(0.5)));  // 45 degrees
    CHECK(near(right.load, std::sqrt(2.0)));
    const ai::Lift left = ai::turn_towards(kNorth * 200.0, -kEast, kUp, kGentle);
    CHECK(near(sim::dot(left.direction, kEast), -std::sqrt(0.5)));
    const ai::Lift behind = ai::turn_towards(kNorth * 200.0, -kNorth, kUp, kGentle);
    CHECK(near(sim::dot(behind.direction, kEast), std::sqrt(0.5)));
}

VIPER_TEST("steer: a climb and a dive stay within their limit, and straight up is no trouble") {
    const ai::Lift climb = ai::turn_towards(kNorth * 200.0, kUp, kUp, kGentle);
    CHECK(near(climb.load, 1.0 + 3.0 / 9.80665));
    const ai::Lift dive = ai::turn_towards(kNorth * 200.0, -kUp, kUp, kGentle);
    CHECK(near(dive.load, 1.0 - 3.0 / 9.80665));
    const ai::Lift over = ai::turn_towards(kUp * 200.0, kNorth, kUp, kGentle);
    CHECK(sim::dot(over.direction, kNorth) > 0.3 && near(sim::dot(over.direction, kUp), 0.0));
    const ai::Lift on = ai::turn_towards(kUp * 200.0, kUp, kUp, kGentle);
    CHECK(near(sim::norm(on.direction), 1.0) && near(on.load, 0.0));
}

VIPER_TEST("steer: the climb rate falls to zero at the altitude, from both sides") {
    CHECK(ai::climb_to(0.0, 5.0, 3.0) == 0.0);
    CHECK(near(ai::climb_to(50.0, 5.0, 3.0), 10.0));
    CHECK(near(ai::climb_to(-50.0, 5.0, 3.0), -10.0));
    CHECK(near(ai::climb_to(75.0, 5.0, 3.0), ai::climb_to(75.0 + 1e-9, 5.0, 3.0), 1e-6));
    // Far away: braking at 3 m/s^2 from there takes the height that is left.
    const double rate = ai::climb_to(1000.0, 5.0, 3.0);
    CHECK(rate * rate / (2.0 * 3.0) < 1000.0);
}

VIPER_TEST("ai pilot: holds what it began with, above the sea and through the wind") {
    Game game;
    fl::Spawn spawn = in_the_air();
    spawn.wind_from_deg = 0.0;
    spawn.wind_kt = 40.0;
    game.flying.session.environment.atmosphere().geoid_undulation = -28.0;
    game.flying.session.flight.populate(game.world, spawn);
    const sim::Entity jet = game.flying.pilots.spawn(game.world, spawn);
    const ai::Pilot& p = game.world.ecs().get<ai::Pilot>(jet);
    CHECK(near(p.altitude, 6028.0, 0.01));
    CHECK(near(p.speed, 220.0, 0.01));
}

VIPER_TEST("ai pilot: cannot begin on the ground without a runway") {
    Game game;
    game.flying.session.flight.populate(game.world, {});
    CHECK(game.flying.pilots.spawn(game.world, {}).is_null());
    CHECK(game.flying.session.flight.vehicles().states(game.world).size() == 1);
}

VIPER_TEST("ai pilot: goes on bit for bit after a snapshot, in the middle of a turn") {
    Game a;
    a.flying.session.flight.populate(a.world, in_the_air());
    const sim::Entity jet = a.flying.pilots.spawn(a.world, in_the_air());
    a.world.ecs().get<ai::Pilot>(jet).track = 3.0;
    a.world.run_until(1013);  // between two decisions
    Game b;
    CHECK(b.flying.session.load_snapshot(b.world, sim::save_snapshot(a.world)).ok);
    CHECK(b.world.state_hash() == a.world.state_hash());
    a.world.run_until(4000);
    b.world.run_until(4000);
    CHECK(b.world.state_hash() == a.world.state_hash());
}

VIPER_TEST("ai ground: leaves a pilot alone who has room, and takes the jet from one who has not") {
    Game game;
    fl::Spawn spawn = in_the_air();
    game.flying.session.flight.populate(game.world, spawn);
    spawn.altitude = 1000.0;  // above flat ground at 570 m
    const sim::Entity jet = game.flying.session.flight.spawn_ai(game.world, spawn);
    const sim::Ecs& ecs = game.world.ecs();
    const viper::world::Environment& env = game.flying.session.environment;
    const fl::Flight& flight = game.flying.session.flight;
    const ai::GroundData rule =
        ai::PilotData::load(std::filesystem::path(VIPER_DATA_DIR) / "ai").ground;
    const viper::fm::FlightData now = flight.jet(ecs.sim_id(jet))->flight_data(env.atmosphere());
    viper::world::Kinematics motion = ecs.get<viper::world::Kinematics>(jet);
    const sim::Vec3 up = -env.down(motion.ecef);

    fl::Manoeuvre asked;
    asked.load = 0.5;
    asked.throttle = 0.3;
    fl::Manoeuvre m = asked;
    CHECK(!ai::keep_clear(false, m, motion, now, env, rule));
    CHECK(m.load == asked.load && m.throttle == asked.throttle);

    // Level it has 430 m; 60 degrees down that is not enough.
    const double speed = sim::norm(motion.velocity);
    motion.velocity = motion.velocity * 0.5 - up * (0.866 * speed);
    CHECK(ai::clearance(motion, now, {}, 0.0, env, rule) < 100.0);
    CHECK(ai::keep_clear(false, m, motion, now, env, rule));
    CHECK(m.load > 5.0 && !m.upright);
    CHECK(sim::dot(m.lift, up) > 0.4);
}

VIPER_TEST("ai pilot: told to fly into the ground, it does not") {
    Game game;
    game.flying.session.flight.populate(game.world, in_the_air());
    const sim::Entity jet = game.flying.pilots.spawn(game.world, in_the_air());
    game.world.ecs().get<ai::Pilot>(jet).altitude = -1000.0;
    double least = 1e9;
    while (game.world.tick() < sim::Tick{300} * sim::kBaseRateHz) {
        game.world.step();
        least = std::min(least, game.flying.session.environment.height_above_ground(
                                    game.world.ecs().get<viper::world::Kinematics>(jet).ecef));
    }
    CHECK(least > 100.0 && least < 400.0);
}

VIPER_TEST("leg: where a jet is on it") {
    const ai::Place from{36.0, -115.0};
    const ai::Place to{37.0, -115.0};  // 60 NM to the north
    const auto at = [&](double lat, double lon, double height) {
        constexpr double kRad = 0.017453292519943295;
        return ai::on_leg(sim::geo::to_ecef({sim::radians(lat * kRad), sim::radians(lon * kRad),
                                             sim::metres(height)}),
                          from, to);
    };
    const ai::OnLeg middle = at(36.5, -115.0, 9000.0);
    CHECK(near(middle.course, 0.0, 1e-6) && near(middle.across, 0.0, 0.1));
    CHECK(near(middle.left, 0.5 * middle.length, 200.0));
    CHECK(near(middle.length, 60.0 * 1852.0, 400.0));
    const ai::OnLeg right = at(36.5, -114.99, 9000.0);
    CHECK(near(right.across, 896.0, 5.0));
    CHECK(at(37.1, -115.0, 0.0).left < -11000.0);
    CHECK(at(35.9, -115.0, 0.0).left > middle.length + 11000.0);
    const ai::OnLeg none = ai::on_leg(sim::geo::to_ecef({}), from, from);
    CHECK(none.left < -1e6 && none.length > 0.0);
}

VIPER_TEST("leg: a turn begins early, but never so early that it misses the steerpoint by far") {
    CHECK(near(ai::turn_lead(0.0, 5000.0, 1000.0), 0.0));
    CHECK(near(ai::turn_lead(1.0, 5000.0, 1000.0), 5000.0 * std::tan(0.5), 1e-6));
    CHECK(near(ai::turn_lead(-1.0, 5000.0, 1000.0), ai::turn_lead(1.0, 5000.0, 1000.0)));
    // Turning there passes the corner 1,000 m away: the circle's middle is 5,000 m to the side.
    const double lead = ai::turn_lead(3.0, 5000.0, 1000.0);
    CHECK(near(std::hypot(lead, 5000.0) - 5000.0, 1000.0, 1e-6));
}

VIPER_TEST("ai pilot: flies the route in its own computer, and the pilot's keys do not change it") {
    namespace command = viper::world::command;
    Game game;
    game.flying.session.flight.populate(game.world, in_the_air());
    const sim::Entity jet = game.flying.pilots.spawn(game.world, in_the_air());
    const sim::SimId id = game.world.ecs().sim_id(jet);
    const sim::SimId player = game.flying.session.flight.player();
    viper::mission::Route route(3);
    route[0].lat_deg = 36.22;
    route[0].lon_deg = -114.9;
    route[1].lat_deg = 36.5;
    route[1].lon_deg = -114.5;
    route[2].lat_deg = 36.9;
    route[2].lon_deg = -114.5;
    for (viper::mission::Steerpoint& s : route) {
        s.altitude_ft = 20000.0;
    }
    av::Navigation::load(game.world, player, route, 1);
    game.flying.pilots.fly_route(game.world, jet, route, 1, 0.0);
    CHECK(game.world.ecs().get<ai::Pilot>(jet).task == ai::Task::Route);
    CHECK(game.world.submit({0, command::kSteerpoint, command::steerpoint::kPrevious, 1.0}));
    game.world.step();
    CHECK(av::Navigation::of(game.world, player)->selected == 2);
    CHECK(av::Navigation::of(game.world, id)->selected == 0);
    game.world.run_until(sim::Tick{100} * sim::kBaseRateHz);  // 7 NM to the first
    CHECK(av::Navigation::of(game.world, id)->selected == 1);
    CHECK(av::Navigation::of(game.world, player)->selected == 2);

    // Without one it holds on as before.
    const sim::Entity other = game.flying.pilots.spawn(game.world, in_the_air());
    game.flying.pilots.fly_route(game.world, other, {}, 1, 0.0);
    CHECK(game.world.ecs().get<ai::Pilot>(other).task == ai::Task::Hold);
}

namespace {

viper::mission::Route northward(double from_lat, double altitude_ft) {
    viper::mission::Route route(2);
    route[0].lat_deg = from_lat;
    route[1].lat_deg = from_lat + 0.5;
    for (viper::mission::Steerpoint& s : route) {
        s.lon_deg = -115.0525;
        s.altitude_ft = altitude_ft;
    }
    return route;
}

}  // namespace

VIPER_TEST("ai pilot: another route takes the place of the one it has flown") {
    Game game;
    game.flying.session.flight.populate(game.world, in_the_air());
    const sim::Entity jet = game.flying.pilots.spawn(game.world, in_the_air());
    const sim::SimId id = game.world.ecs().sim_id(jet);
    const ai::Pilot& p = game.world.ecs().get<ai::Pilot>(jet);
    viper::mission::Route here = northward(36.25, 20000.0);
    here.pop_back();
    game.flying.pilots.fly_route(game.world, jet, here, 1, 0.0);
    game.world.run_until(sim::Tick{90} * sim::kBaseRateHz);
    CHECK(p.arrived);

    const std::size_t entities = game.world.ecs().alive_count();
    game.flying.pilots.fly_route(game.world, jet, northward(36.6, 20000.0), 1, 300.0);
    CHECK(game.world.ecs().alive_count() == entities);
    CHECK(!p.arrived && p.side == 300.0);

    // And a snapshot on the way there goes on bit for bit.
    game.world.run_until(sim::Tick{100} * sim::kBaseRateHz + 7);
    Game other;
    CHECK(other.flying.session.load_snapshot(other.world, sim::save_snapshot(game.world)).ok);
    game.world.run_until(sim::Tick{290} * sim::kBaseRateHz);
    other.world.run_until(sim::Tick{290} * sim::kBaseRateHz);
    CHECK(other.world.state_hash() == game.world.state_hash());
    CHECK(av::Navigation::of(game.world, id)->selected == 1);
}

VIPER_TEST("ai pilot: climbs no faster than its speed allows") {
    Game game;
    fl::Spawn spawn = in_the_air();
    game.flying.session.flight.populate(game.world, spawn);
    spawn.heading_deg = 0.0;
    spawn.fuel_fraction = 1.0;
    spawn.loadout = viper::fm::parse_loadout("-,kestrel,-,tank370,-,tank370,-,kestrel,-")
                        .value_or(spawn.loadout);
    const sim::Entity jet = game.flying.pilots.spawn(game.world, spawn);
    game.flying.pilots.fly_route(game.world, jet, northward(36.5, 50000.0), 1, 0.0);
    const fl::Flight& flight = game.flying.session.flight;
    const sim::SimId id = game.world.ecs().sim_id(jet);
    double slowest = 1e9;
    while (game.world.tick() < sim::Tick{400} * sim::kBaseRateHz) {
        game.world.step();
        slowest = std::min(
            slowest, flight.jet(id)->flight_data(game.flying.session.environment.atmosphere()).cas);
    }
    CHECK(slowest > 190.0 * 1852.0 / 3600.0);
}

VIPER_TEST("ai pilots: take turns, and only an F-16 has a flight model of one") {
    Game game;
    game.flying.session.flight.populate(game.world, in_the_air());
    for (std::uint32_t i = 0; i < 4; ++i) {
        const sim::Entity jet = game.flying.pilots.spawn(game.world, in_the_air());
        game.flying.pilots.fly_route(game.world, jet, northward(36.6, 20000.0), 1, 0.0);
        CHECK(game.world.ecs().get<ai::Pilot>(jet).slot_tick == i);
    }
    const fl::Flight& flight = game.flying.session.flight;
    CHECK(flight.jet(flight.player()) == &flight.jet());
    CHECK(flight.jet({}) == nullptr);
    CHECK(flight.jet({999}) == nullptr);
}

VIPER_TEST("runway line: along, across and back, and it points the way one lands") {
    const viper::world::RunwayLine line{viper::world::kNellis03L};
    CHECK(near(line.length, 3084.0, 5.0));
    CHECK(near(line.heading / 0.017453292519943295, 41.0, 2.0));
    const viper::world::OnRunway at = line.where(line.ecef_of({1200.0, -15.0}));
    CHECK(near(at.along, 1200.0, 0.01) && near(at.across, -15.0, 0.01));
}

VIPER_TEST("ai pilot: who is shot down while waiting to land does not keep the next one waiting") {
    const auto comes_in = [](bool first_is_dead) {
        Game game;
        game.flying.session.flight.populate(game.world, in_the_air());
        sim::Ecs& ecs = game.world.ecs();
        ecs.get<viper::world::Runway>(ecs.create<viper::world::Runway>()) =
            viper::world::kNellis03L;
        const viper::world::RunwayLine line{viper::world::kNellis03L};
        const auto before_the_runway = [&](double metres, double height) {
            constexpr double kDegPerRad = 57.29577951308232;
            const sim::geo::Geodetic at = sim::geo::to_geodetic(line.ecef_of({-metres, 0.0}));
            fl::Spawn spawn;
            spawn.lat_deg = at.latitude.si() * kDegPerRad;
            spawn.lon_deg = at.longitude.si() * kDegPerRad;
            spawn.heading_deg = line.heading * kDegPerRad;
            spawn.altitude = spawn.elevation + height;
            spawn.tas = 144.0;
            const sim::Entity jet = game.flying.pilots.spawn(game.world, spawn);
            ai::Pilots::land(game.world, jet);
            return jet;
        };
        const sim::Entity first = before_the_runway(40'000.0, 3000.0);
        const sim::Entity next = before_the_runway(15'000.0, 735.0);
        ecs.get<viper::world::Health>(first).dead = first_is_dead ? 1 : 0;
        game.world.run_until(sim::Tick{5} * sim::kBaseRateHz);
        return ecs.get<ai::Pilot>(next).phase == ai::RunwayPhase::Final;
    };
    CHECK(!comes_in(false));
    CHECK(comes_in(true));
}

VIPER_TEST("ai pilot: a route that ends at the runway ends with a landing, another does not") {
    Game game;
    game.flying.session.flight.populate(game.world, in_the_air());
    sim::Ecs& ecs = game.world.ecs();
    ecs.get<viper::world::Runway>(ecs.create<viper::world::Runway>()) = viper::world::kNellis03L;
    fl::Spawn spawn = in_the_air();
    spawn.lat_deg = 36.0;
    spawn.lon_deg = -115.3;
    spawn.altitude = 3000.0;
    const auto flies_to = [&](double lat, double lon) {
        viper::mission::Route route(1);
        route[0].lat_deg = lat;
        route[0].lon_deg = lon;
        route[0].altitude_ft = 9000.0;
        const sim::Entity jet = game.flying.pilots.spawn(game.world, spawn);
        game.flying.pilots.fly_route(game.world, jet, route, 1, 0.0);
        return jet;
    };
    const sim::Entity home = flies_to(36.23, -115.04);
    const sim::Entity away = flies_to(36.9, -115.04);
    game.world.run_until(sim::Tick{120} * sim::kBaseRateHz);
    CHECK(ecs.get<ai::Pilot>(home).task == ai::Task::Land);
    CHECK(ecs.get<ai::Pilot>(away).task == ai::Task::Route);
}

namespace {

ai::FollowData formation_data() {
    return ai::PilotData::load(std::filesystem::path(VIPER_DATA_DIR) / "ai").follow;
}

}  // namespace

VIPER_TEST(
    "formation: the place turns with the lead, and moves over when he turns hard towards it") {
    const ai::FollowData d = formation_data();
    const ai::Slot slot{.back = 800.0, .right = 800.0, .below = 0.0};
    ai::Motion lead{.velocity = kNorth * 220.0};
    const ai::Motion straight = ai::place_of(lead, slot, kUp, d);
    CHECK(near(sim::dot(straight.ecef, kNorth), -800.0) &&
          near(sim::dot(straight.ecef, kEast), 800.0));
    CHECK(sim::norm(straight.velocity - lead.velocity) < 1e-9);

    // Gently to the left: on the outside one has to be faster.
    lead.acceleration = kEast * -3.0;
    CHECK(sim::norm(ai::place_of(lead, slot, kUp, d).velocity) > 225.0);
    // Hard to the right, 4 g: now on the left of his path, nearer to it.
    lead.acceleration = kEast * 38.0;
    const ai::Motion crossed = ai::place_of(lead, slot, kUp, d);
    const double radius = 220.0 * 220.0 / 38.0;
    const double from_middle = sim::norm(crossed.ecef - kEast * radius);
    CHECK(from_middle > radius && from_middle < radius + 300.0);
    // Straight up it is behind him.
    lead = {.velocity = kUp * 200.0};
    CHECK(near(sim::dot(ai::place_of(lead, slot, kUp, d).ecef, kUp), -800.0));
}

VIPER_TEST("formation: the file says who flies where") {
    const std::filesystem::path file =
        std::filesystem::path(VIPER_DATA_DIR) / "ai" / "formations.csv";
    const ai::Formation wedge = ai::load_formation(file, "wedge");
    CHECK(wedge[0].follows == 1 && wedge[1].follows == 1 && wedge[2].follows == 3);
    CHECK(wedge[0].slot.right < 0.0 && wedge[1].slot.right > 0.0);
    CHECK(near(ai::from_first(wedge, 4).right, 2.0 * wedge[1].slot.right));
}

VIPER_TEST(
    "formation: a file without the formation, a number, or a lead before the number is refused") {
    const std::filesystem::path file =
        std::filesystem::temp_directory_path() / "viper_test_formations.csv";
    const auto refused = [&file](const char* rows) {
        std::ofstream{file} << "formation,number,follows,back,right,below\n" << rows;
        try {
            (void)ai::load_formation(file, "trail");
        } catch (const std::runtime_error&) {
            return true;
        }
        return false;
    };
    CHECK(!refused("trail,2,1,100,0,0\ntrail,3,2,100,0,0\ntrail,4,3,100,0,0\n"));
    CHECK(refused("wedge,2,1,100,0,0\nwedge,3,2,100,0,0\nwedge,4,3,100,0,0\n"));
    CHECK(refused("trail,2,1,100,0,0\ntrail,3,2,100,0,0\n"));
    CHECK(refused("trail,2,1,100,0,0\ntrail,3,4,100,0,0\ntrail,4,3,100,0,0\n"));
    std::filesystem::remove(file);
}

VIPER_TEST(
    "traffic: who sits beside another is left alone, who will hit them gets out of the way") {
    const ai::TrafficData d =
        ai::PilotData::load(std::filesystem::path(VIPER_DATA_DIR) / "ai").traffic;
    const ai::Motion me{.velocity = kNorth * 220.0};
    fl::Manoeuvre m;
    const ai::Motion beside{.ecef = kEast * 30.0, .velocity = kNorth * 220.0};
    CHECK(!ai::keep_apart(m, me, {&beside, 1}, kUp, d));
    const ai::Motion past{.ecef = kNorth * 1500.0 + kEast * 400.0, .velocity = kNorth * -220.0};
    CHECK(!ai::keep_apart(m, me, {&past, 1}, kUp, d));
    const ai::Motion crossing{.ecef = kNorth * 600.0 + kEast * 560.0, .velocity = kEast * -200.0};
    CHECK(ai::keep_apart(m, me, {&crossing, 1}, kUp, d));
    CHECK(m.load > 1.0);
    const ai::Motion ahead{.ecef = kNorth * 900.0, .velocity = kNorth * -220.0};
    CHECK(ai::keep_apart(m, me, {&ahead, 1}, kUp, d));
    CHECK(sim::dot(m.lift, kEast) > 0.3);  // to the right
}
