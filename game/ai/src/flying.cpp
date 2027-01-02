#include "flying.hpp"

#include <viper/ai/steer.hpp>
#include <viper/core/dmath.hpp>

#include <algorithm>
#include <cmath>

namespace viper::ai {

namespace dm = core::dm;

Flying flying_of(const world::Kinematics& k, const fm::FlightData& air,
                 const world::Environment& env, const PilotData& d) {
    const sim::geo::Geodetic at = sim::geo::to_geodetic(k.ecef);
    Flying f;
    f.ned = sim::geo::ned_frame(at.latitude, at.longitude);
    f.up = -f.ned.down;
    f.altitude = at.height.si() - env.atmosphere().geoid_undulation;
    f.track = dm::atan2(sim::dot(k.velocity, f.ned.east), sim::dot(k.velocity, f.ned.north));
    f.path_speed = std::max(sim::norm(k.velocity), 1.0);
    f.path = k.velocity / f.path_speed;
    f.calibrated = air.cas;
    f.most_load = d.ground.most_load(air.qbar / (air.mass * fm::kG0));
    const sim::Vec3 through_air = k.velocity - env.wind_ecef(k.ecef);
    f.speed = sim::norm(through_air);
    f.speeding_up = f.speed > 1.0 ? sim::dot(k.acceleration, through_air) / f.speed : 0.0;
    return f;
}

double level_size(double north, double east) {
    return std::sqrt(north * north + east * east);
}

double level_speed(const world::Kinematics& k, const Flying& now) {
    return std::max(
        level_size(sim::dot(k.velocity, now.ned.north), sim::dot(k.velocity, now.ned.east)), 1.0);
}

double side_of(double bank) {
    return fm::kG0 * dm::tan(bank);
}

double climb_for_ground(double wanted, double side, const world::Kinematics& k, const Flying& now,
                        const world::Environment& env, const PilotData& d) {
    constexpr double kStep = 1.0;      // s
    constexpr double kLevelOff = 1.5;  // m/s^2
    double track = now.track;
    const double turn = side_of(d.bank) / now.path_speed * kStep;
    sim::Vec3 ecef = k.ecef;
    double least = -1e9;
    const int steps = static_cast<int>(d.keep_look / kStep);
    for (int i = 1; i <= steps; ++i) {
        const double t = kStep * i;
        wanted += side / now.path_speed * kStep;
        track += std::clamp(dm::wrap_pi(wanted - track), -turn, turn);
        ecef += (now.ned.north * dm::cos(track) + now.ned.east * dm::sin(track)) *
                (now.path_speed * kStep);
        const double missing = d.keep - env.height_above_ground(ecef);
        const double later = missing > 0.0 ? 0.0 : 0.5 * kLevelOff * t * t;
        least = std::max(least, (missing - later) / t);
    }
    return least;
}

void set_throttle(flight::Manoeuvre& m, Pilot& p, double slow, double speeding_up, double brake_at,
                  const PilotData& d) {
    // Out when much too fast, in again when nearly done.
    constexpr double kBrakeIn = 0.2;  // of brake_at
    m.speed_brake = -slow > (m.speed_brake ? kBrakeIn * brake_at : brake_at);
    const double throttle =
        p.held_throttle + slow * d.throttle_gain - speeding_up * d.throttle_damping;
    m.throttle = std::clamp(throttle, 0.0, 1.0);
    if (throttle == m.throttle) {  // at a stop, more of it would only have to be taken back
        p.held_throttle =
            std::clamp(p.held_throttle + slow * d.throttle_integral * kThinkSeconds, 0.0, 1.0);
    }
}

void fly(const Course& c, Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k,
         const Flying& now, const world::Environment& env, const PilotData& d) {
    const double speed = now.path_speed;
    const double steepest = dm::sin(c.steepest);
    // It climbs only with g to spare, which means speed for its weight, and with too few it goes
    // down to get some. Ground in the way keeps it from going down, but cannot make it climb then.
    const double spare =
        std::clamp((now.most_load - d.climb_none) / (d.climb_full - d.climb_none), -0.5, 1.0);
    const double most = steepest * spare * speed;
    const double to_altitude =
        c.climb + climb_to(c.altitude - now.altitude, d.climb_time, d.climb_load);
    const double over_ground = climb_for_ground(c.track, c.side, k, now, env, d);
    const double climb = std::clamp(
        std::max(std::min(to_altitude, most), std::min(over_ground, std::max(most, 0.0))) / speed,
        -steepest, steepest);
    // turn_towards() turns in proportion to the error, so a steady turn has to aim ahead. Never
    // past abeam: the shortest way to what lies behind is not level.
    constexpr double kMostAside = 1.2;  // rad
    const double aim = dm::wrap_pi(c.track + c.side / speed * d.turn_time - now.track);
    const double track = now.track + std::clamp(aim, -kMostAside, kMostAside);
    const sim::Vec3 level = now.ned.north * dm::cos(track) + now.ned.east * dm::sin(track);
    const sim::Vec3 wanted = level * dm::cos(dm::asin(climb)) + now.up * climb;
    const Lift lift =
        turn_towards(k.velocity, wanted, now.up,
                     {.time = d.turn_time, .side = side_of(d.bank), .vertical = d.climb_load});
    m.lift = lift.direction;
    m.load = lift.load;
    m.upright = true;

    set_throttle(m, p, c.slow, now.speeding_up, d.brake_at, d);
}

}  // namespace viper::ai
