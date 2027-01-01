#include <viper/ai/pilot.hpp>
#include <viper/ai/steer.hpp>
#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/fm/table.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/tick.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <bit>
#include <cstdint>
#include <map>
#include <string>

namespace viper::ai {

namespace dm = core::dm;

namespace {

constexpr double kRadPerDeg = 0.017453292519943295;
constexpr double kThinkSeconds =
    sim::kTickSeconds * sim::kGroupDivisor[static_cast<std::size_t>(sim::RateGroup::Tactical)];

std::uint64_t fingerprint_of(const std::map<std::string, double>& values) {
    std::uint64_t h = 0xcbf29ce484222325ULL;  // FNV-1a
    const auto add = [&h](std::uint64_t byte) { h = (h ^ byte) * 0x100000001b3ULL; };
    for (const auto& [key, value] : values) {
        for (const char c : key) {
            add(static_cast<unsigned char>(c));
        }
        for (int shift = 0; shift < 64; shift += 8) {
            add((std::bit_cast<std::uint64_t>(value) >> shift) & 0xffU);
        }
    }
    return h;
}

// Where a jet is and how it moves, as its own instruments would say.
struct Flying {
    sim::geo::NedFrame ned;
    sim::Vec3 up;
    double altitude = 0.0;     // m above mean sea level
    double speed = 0.0;        // m/s, true airspeed
    double speeding_up = 0.0;  // m/s^2
};

Flying flying_of(const world::Kinematics& k, const world::Environment& env) {
    const sim::geo::Geodetic at = sim::geo::to_geodetic(k.ecef);
    Flying f;
    f.ned = sim::geo::ned_frame(at.latitude, at.longitude);
    f.up = -f.ned.down;
    f.altitude = at.height.si() - env.atmosphere().geoid_undulation;
    const sim::Vec3 through_air = k.velocity - env.wind_ecef(k.ecef);
    f.speed = sim::norm(through_air);
    f.speeding_up = f.speed > 1.0 ? sim::dot(k.acceleration, through_air) / f.speed : 0.0;
    return f;
}

void hold(Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k, const Flying& now,
          const PilotData& d) {
    const double ground_speed = std::max(sim::norm(k.velocity), 1.0);
    const double steepest = dm::sin(d.climb_angle);
    const double climb =
        std::clamp(climb_to(p.altitude - now.altitude, d.climb_time, d.climb_load) / ground_speed,
                   -steepest, steepest);
    const sim::Vec3 level = now.ned.north * dm::cos(p.track) + now.ned.east * dm::sin(p.track);
    const sim::Vec3 wanted = level * dm::cos(dm::asin(climb)) + now.up * climb;
    const Lift lift = turn_towards(
        k.velocity, wanted, now.up,
        {.time = d.turn_time, .side = fm::kG0 * dm::tan(d.bank), .vertical = d.climb_load});
    m.lift = lift.direction;
    m.load = lift.load;
    m.upright = true;

    const double slow = p.speed - now.speed;
    const double throttle =
        p.held_throttle + slow * d.throttle_gain - now.speeding_up * d.throttle_damping;
    m.throttle = std::clamp(throttle, 0.0, 1.0);
    if (throttle == m.throttle) {  // at a stop, more of it would only have to be taken back
        p.held_throttle =
            std::clamp(p.held_throttle + slow * d.throttle_integral * kThinkSeconds, 0.0, 1.0);
    }
}

}  // namespace

PilotData PilotData::load(const std::filesystem::path& ai_dir) {
    std::map<std::string, double> c = fm::load_constants(ai_dir / "f16_pilot.csv");
    PilotData d;
    d.turn_time = fm::constant(c, "hold_turn_time");
    d.bank = fm::constant(c, "hold_bank") * kRadPerDeg;
    d.climb_time = fm::constant(c, "hold_climb_time");
    d.climb_load = fm::constant(c, "hold_climb_load") * fm::kG0;
    d.climb_angle = fm::constant(c, "hold_climb_angle") * kRadPerDeg;
    d.throttle_gain = fm::constant(c, "hold_throttle_gain");
    d.throttle_integral = fm::constant(c, "hold_throttle_integral");
    d.throttle_damping = fm::constant(c, "hold_throttle_damping");
    d.ground = GroundData::load(c, ai_dir / "f16_load.csv");
    for (std::size_t i = 0; i < d.ground.most_load.y.size(); ++i) {
        c.emplace("load " + std::to_string(i), d.ground.most_load.y[i]);
    }
    d.fingerprint = fingerprint_of(c);
    return d;
}

Pilots::Pilots(sim::World& world, flight::Flight& flight, const std::filesystem::path& data_dir)
    : flight_(flight), data_(PilotData::load(data_dir / "ai")) {
    world.ecs().register_component<Pilot>();
    world.add_system(sim::RateGroup::Tactical, "ai.pilots", [this](sim::World& w) { think(w); });
    world.on_loaded([this](sim::World& w) {
        w.ecs().each<Pilot>([&](sim::Entity, const Pilot& p) {
            if (p.data != data_.fingerprint) {
                VIPER_LOG_WARN("ai",
                               "an AI pilot was saved with other values than those of "
                               "data/ai/f16_*.csv: it will fly differently");
            }
        });
    });
}

sim::Entity Pilots::spawn(sim::World& world, const flight::Spawn& spawn) {
    if (!(spawn.altitude > 0.0)) {
        VIPER_LOG_ERROR("ai", "an AI pilot can only begin in the air");
        return {};
    }
    const sim::Entity jet = flight_.spawn_ai(world, spawn);
    sim::Ecs& ecs = world.ecs();
    const Flying now = flying_of(ecs.get<world::Kinematics>(jet), flight_.environment());
    const sim::Vec3& velocity = ecs.get<world::Kinematics>(jet).velocity;
    Pilot p;
    p.track = dm::atan2(sim::dot(velocity, now.ned.east), sim::dot(velocity, now.ned.north));
    p.altitude = now.altitude;
    p.speed = now.speed;
    p.held_throttle = ecs.get<flight::Manoeuvre>(jet).throttle;
    p.data = data_.fingerprint;
    ecs.add<Pilot>(jet, p);
    return jet;
}

void Pilots::think(sim::World& world) const {
    world.ecs().each<Pilot, flight::Manoeuvre, world::Kinematics>(
        [&](sim::Entity e, Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k) {
            const Flying now = flying_of(k, flight_.environment());
            switch (p.task) {
                case Task::Hold: hold(p, m, k, now, data_); break;
            }
            const fm::FlightData air =
                flight_.jet(world.ecs().sim_id(e)).flight_data(flight_.environment().atmosphere());
            p.recovering = keep_clear(p.recovering, m, k, air, flight_.environment(), data_.ground);
        });
}

}  // namespace viper::ai
