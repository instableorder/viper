// AI pilots (viper/ai): from a direction to lift and load, and a pilot who holds what they began
// with. How well they fly is viper_ai_bench's business.
#include "test_harness.hpp"

#include <viper/ai/ground.hpp>
#include <viper/ai/pilot.hpp>
#include <viper/ai/steer.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/flight/flight.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>

namespace ai = viper::ai;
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

VIPER_TEST("ai pilot: cannot begin on the ground") {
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
    const viper::fm::FlightData now = flight.jet(ecs.sim_id(jet)).flight_data(env.atmosphere());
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
    while (game.world.tick() < 300 * sim::kBaseRateHz) {
        game.world.step();
        least = std::min(least, game.flying.session.environment.height_above_ground(
                                    game.world.ecs().get<viper::world::Kinematics>(jet).ecef));
    }
    CHECK(least > 100.0 && least < 400.0);
}
