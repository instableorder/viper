#include <viper/core/dmath.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <string>

namespace viper::flight {

namespace {

constexpr double kDegPerRad = 57.29577951308232;
// The least of the lift that stays above the horizon when upright, g: it bounds the
// bank for a given turn.
constexpr double kUprightLift = 0.5;
// So much of a command goes through the trim inputs, as an autopilot's does, and only the rest
// through the stick. The FLCS filters the stick's force before its breakout: a hand that makes
// small corrections across it is always late, and the jet rocks.
constexpr double kTrimmedLoad = 0.5;   // g
constexpr double kTrimmedRoll = 10.0;  // deg/s
constexpr double kEitherWay = 3.0;     // rad

// The stick force that asks for `value`: a gradient of the FLCS read backwards, past the breakout.
double force_for(const fm::Table1& gradient, double value) {
    if (value == 0.0) {
        return 0.0;
    }
    const auto& force = gradient.x;
    const auto& asked = gradient.y;
    for (std::size_t i = 0; i + 1 < asked.size(); ++i) {
        const double low = asked[i];
        const double high = asked[i + 1];
        const bool inside = value > 0.0 ? low >= 0.0 && value <= high : high <= 0.0 && value >= low;
        if (inside && high > low) {
            return force[i] + (force[i + 1] - force[i]) * (value - low) / (high - low);
        }
    }
    return value > 0.0 ? force.back() : force.front();
}

struct Lift {
    sim::Vec3 direction;
    double load = 1.0;
};

// The part of the wanted lift that an upright jet can give.
Lift keep_upright(const Lift& wanted, const sim::Vec3& path, const fm::FlightData& air) {
    const sim::geo::NedFrame ned =
        sim::geo::ned_frame(sim::radians(air.latitude), sim::radians(air.longitude));
    const sim::Vec3 up = -ned.down;
    const sim::Vec3 square = up - path * sim::dot(up, path);
    if (sim::norm(square) < 1e-6) {
        return wanted;  // straight up or down: there is no upright
    }
    const sim::Vec3 above = sim::normalized(square);
    const sim::Vec3 asked = wanted.direction * wanted.load;
    const double vertical = sim::dot(asked, above);
    const sim::Vec3 side = asked - above * vertical;
    const sim::Vec3 direction = sim::normalized(side + above * std::max(vertical, kUprightLift));
    return {direction, sim::dot(asked, direction)};
}

}  // namespace

double load_while_rolling(double load, double off) noexcept {
    // Farther than this from the wanted direction the jet rolls and hardly pulls.
    constexpr double kRollFirst = 1.2;      // rad
    constexpr double kRollFirstLoad = 1.5;  // g
    // On its way round from its back it unloads: what it pulled there would go towards the ground,
    // and it rolls faster without.
    constexpr double kUnload = 0.8;  // g
    const double towards = core::dm::cos(off);
    const double part = towards > 0.0 ? 1.0 + (load - 1.0) * towards : 1.0 + kUnload * towards;
    return std::abs(off) > kRollFirst ? std::min(part, kRollFirstLoad) : part;
}

HandsData HandsData::load(const std::filesystem::path& csv, const fm::F16FlcsData& flcs) {
    const std::map<std::string, double> c = fm::load_constants(csv);
    HandsData d;
    d.roll_gain = fm::constant(c, "stick_roll_gain");
    d.roll_rate = fm::constant(c, "stick_roll_rate");
    d.roll_damping = fm::constant(c, "stick_roll_damping");
    d.calm_roll_gain = fm::constant(c, "stick_calm_roll_gain");
    d.calm_roll_rate = fm::constant(c, "stick_calm_roll_rate");
    d.load_gain = fm::constant(c, "stick_load_gain");
    d.load_integral = fm::constant(c, "stick_load_integral");
    d.load_held_most = fm::constant(c, "stick_load_held_most");
    d.alpha_limit = fm::constant(c, "stick_alpha_limit");
    d.pitch_gradient = flcs.pitch_gradient;
    d.roll_gradient = flcs.roll_gradient;
    return d;
}

Stick follow(Manoeuvre& m, const HandsData& hands, const fm::BodyState& jet,
             const fm::FlightData& air, double dt) noexcept {
    const double speed = sim::norm(jet.velocity);
    if (speed < 1.0) {
        return {};
    }
    const sim::Vec3 path = jet.velocity / speed;
    Lift lift{m.lift - path * sim::dot(m.lift, path), m.load};
    if (sim::norm(lift.direction) < 1e-6) {
        return {};
    }
    lift.direction = sim::normalized(lift.direction);
    if (m.upright) {
        lift = keep_upright(lift, path, air);
    }

    const sim::Vec3 right = sim::rotate(jet.attitude, {0.0, 1.0, 0.0});
    const sim::Vec3 top = sim::rotate(jet.attitude, {0.0, 0.0, -1.0});
    double off = core::dm::atan2(sim::dot(lift.direction, right), sim::dot(lift.direction, top));
    if (std::abs(off) > kEitherWay) {
        // Almost opposite: both ways are as long, so the one it rolls already, and no change of
        // mind.
        off = air.rates_dps.x < 0.0 ? -std::abs(off) : std::abs(off);
    }
    const double gain = m.upright ? hands.calm_roll_gain : hands.roll_gain;
    const double rate = m.upright ? hands.calm_roll_rate : hands.roll_rate;
    const double roll = std::clamp(off * kDegPerRad * gain, -rate, rate);
    const double damping = hands.roll_damping * (air.rates_dps.x - roll);

    const double load = load_while_rolling(lift.load, off);
    const double error = load - air.nz;
    if (error < 0.0 || air.alpha_deg < hands.alpha_limit) {
        m.held_load = std::clamp(m.held_load + error * hands.load_integral * dt,
                                 -hands.load_held_most, hands.load_held_most);
    }

    // The FLCS commands the load factor beyond 1 g.
    const double pull = load - 1.0 + error * hands.load_gain + m.held_load;
    const double turn = roll - damping;
    Stick stick;
    stick.pitch_trim = std::clamp(pull, -kTrimmedLoad, kTrimmedLoad);
    stick.roll_trim = std::clamp(turn, -kTrimmedRoll, kTrimmedRoll);
    const double pull_force = force_for(hands.pitch_gradient, pull - stick.pitch_trim);
    const double turn_force =
        force_for(hands.roll_gradient, turn - stick.roll_trim) * fm::F16Flcs::kNPerLb;
    stick.pitch = std::clamp(
        pull_force / (pull_force > 0.0 ? fm::F16Flcs::kPitchForceAft : fm::F16Flcs::kPitchForceFwd),
        -1.0, 1.0);
    stick.roll = std::clamp(turn_force / fm::F16Flcs::kRollForce, -1.0, 1.0);
    return stick;
}

}  // namespace viper::flight
