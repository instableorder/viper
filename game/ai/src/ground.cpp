#include <viper/ai/ground.hpp>
#include <viper/ai/steer.hpp>
#include <viper/core/dmath.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/fm/atmosphere.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace viper::ai {

namespace dm = core::dm;

namespace {

constexpr double kFoot = 0.3048;  // m
constexpr double kRadPerDeg = 0.017453292519943295;
constexpr double kStep = 0.25;       // s
constexpr double kFineStep = 0.125;  // s, as long as it may roll
constexpr double kRolling = 2.0;     // s
// What the hands do before the lift is near to where it should be (flight/manoeuvre.cpp).
constexpr double kRollFirst = 1.2;      // rad
constexpr double kRollFirstLoad = 1.5;  // g
constexpr double kUnload = 0.8;         // g
constexpr double kRollEase = 0.33;      // s, from the angle that is left to the roll rate
// So far up and climbing, the rest of the way out no longer matters.
constexpr double kAway = 1000.0;  // m
// Above this pressure by weight the jet turns no tighter for more speed.
constexpr double kFast = 0.25;  // 1/m^2

// Square to the path and as far up as that goes; straight up or down, where the top points.
sim::Vec3 above_of(const sim::Vec3& path, const sim::Vec3& up, const sim::Vec3& top) {
    const sim::Vec3 above = up - path * sim::dot(up, path);
    return sim::normalized(sim::norm(above) > 1e-6 ? above : top - path * sim::dot(top, path));
}

sim::Vec3 top_of(const world::Kinematics& jet) {
    return sim::rotate(jet.attitude, {0.0, 0.0, -1.0});
}

}  // namespace

GroundData GroundData::load(const std::map<std::string, double>& pilot,
                            const std::filesystem::path& load_csv) {
    GroundData d;
    d.floor = fm::constant(pilot, "ground_floor") * kFoot;
    d.react = fm::constant(pilot, "ground_react");
    d.room = fm::constant(pilot, "ground_room");
    d.look = fm::constant(pilot, "ground_look");
    d.roll_rate = fm::constant(pilot, "ground_roll_rate") * kRadPerDeg;
    d.roll_start = fm::constant(pilot, "ground_roll_start") * kRadPerDeg;
    d.load_rate = fm::constant(pilot, "ground_load_rate");
    d.pull = fm::constant(pilot, "ground_pull");
    d.share = fm::constant(pilot, "ground_share");
    d.climb = fm::constant(pilot, "ground_climb") * kRadPerDeg;
    d.most_load = fm::load_table1(load_csv);
    return d;
}

double clearance(const world::Kinematics& jet, const fm::FlightData& now,
                 const sim::Vec3& acceleration, double wait, const world::Environment& env,
                 const GroundData& d) {
    const sim::Vec3 up = -env.down(jet.ecef);
    const sim::Vec3 wind = env.wind_ecef(jet.ecef);
    const double steepest = dm::sin(d.climb);
    const double weight = now.mass * fm::kG0;
    const sim::Vec3 top = top_of(jet);

    sim::Vec3 ecef = jet.ecef + jet.velocity * wait + acceleration * (0.5 * wait * wait);
    sim::Vec3 velocity = jet.velocity + acceleration * wait;
    double least = env.height_above_ground(ecef);
    double load = now.nz;
    sim::Vec3 path = sim::normalized(velocity);
    sim::Vec3 above = above_of(path, up, top);
    // The lift from upright, and how fast it rolls; right is positive.
    double rolling = now.rates_dps.x * kRadPerDeg;
    double bank = dm::atan2(sim::dot(top, sim::cross(path, above)), sim::dot(top, above));
    bank = dm::wrap_pi(bank + rolling * wait);

    for (double t = 0.0; t < d.look;) {
        const double step = t < kRolling ? kFineStep : kStep;
        t += step;
        const double speed = std::max(sim::norm(velocity), 1.0);
        path = velocity / speed;
        above = above_of(path, up, above);
        const double climbing = sim::dot(path, up);
        const sim::Vec3 through_air = velocity - wind;
        const double pressure =
            0.5 * env.air(ecef).density * sim::dot(through_air, through_air) / weight;

        const double roll = std::clamp(-bank / kRollEase, -d.roll_rate, d.roll_rate);
        rolling += std::clamp(roll - rolling, -d.roll_start * step, d.roll_start * step);
        bank = dm::wrap_pi(bank + rolling * step);

        const double towards = dm::cos(bank);
        double wanted = climbing < steepest ? d.pull : sim::dot(up, above);
        wanted = towards > 0.0 ? 1.0 + (wanted - 1.0) * towards : 1.0 + kUnload * towards;
        if (std::abs(bank) > kRollFirst) {
            wanted = std::min(wanted, kRollFirstLoad);
        }
        load += std::clamp(wanted - load, -d.load_rate * step, d.load_rate * step);
        load = std::min(load, d.share * d.most_load(pressure));

        const sim::Vec3 lift = above * towards + sim::cross(path, above) * dm::sin(bank);
        // Falling makes it faster; on the way up the engine makes up for the height.
        const double along = -fm::kG0 * std::min(climbing, 0.0);
        const sim::Vec3 across = lift * (load * fm::kG0) - above * (fm::kG0 * sim::dot(up, above));
        // Turning does not make it faster.
        const sim::Vec3 after =
            sim::normalized(velocity + (path * along + across) * step) * (speed + along * step);
        ecef += (velocity + after) * (0.5 * step);
        velocity = after;

        const double height = env.height_above_ground(ecef);
        least = std::min(least, height);
        if (climbing >= 0.5 * steepest && height > kAway) {
            break;
        }
    }
    return least;
}

bool keep_clear(bool recovering, flight::Manoeuvre& m, const world::Kinematics& jet,
                const fm::FlightData& now, const world::Environment& env, const GroundData& d) {
    const bool danger = recovering
                            ? clearance(jet, now, {}, d.room, env, d) < d.floor
                            : clearance(jet, now, jet.acceleration, d.react, env, d) < d.floor;
    if (!danger) {
        return false;
    }
    const sim::Vec3 up = -env.down(jet.ecef);
    const double speed = std::max(sim::norm(jet.velocity), 1.0);
    const sim::Vec3 path = jet.velocity / speed;
    const sim::Vec3 above = above_of(path, up, top_of(jet));
    const double climbing = dm::asin(std::clamp(sim::dot(path, up), -1.0, 1.0));
    constexpr double kEase = 0.7;  // s, to end the pull in
    const double turn = (d.climb - climbing) * speed / (kEase * fm::kG0);
    m.lift = above;
    m.load = std::clamp(sim::dot(up, above) + turn, 0.0, d.pull);
    m.upright = false;  // the quickest way round
    m.speed_brake = false;
    m.gear_down = false;
    m.throttle = climbing < 0.0 && now.qbar > kFast * now.mass * fm::kG0 ? 0.0 : 1.0;
    return true;
}

}  // namespace viper::ai
