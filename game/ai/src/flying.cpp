#include "flying.hpp"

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

double side_of(double bank) {
    return fm::kG0 * dm::tan(bank);
}

double climb_for_ground(double wanted, double side, const world::Kinematics& k, const Flying& now,
                        double ground_speed, const world::Environment& env, const PilotData& d) {
    constexpr double kStep = 1.0;      // s
    constexpr double kLevelOff = 1.5;  // m/s^2
    double track = now.track;
    const double turn = side_of(d.bank) / ground_speed * kStep;
    sim::Vec3 ecef = k.ecef;
    double least = -1e9;
    const int steps = static_cast<int>(d.keep_look / kStep);
    for (int i = 1; i <= steps; ++i) {
        const double t = kStep * i;
        wanted += side / ground_speed * kStep;
        track += std::clamp(dm::wrap_pi(wanted - track), -turn, turn);
        ecef += (now.ned.north * dm::cos(track) + now.ned.east * dm::sin(track)) *
                (ground_speed * kStep);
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

}  // namespace viper::ai
