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
// The least lift above the horizon when upright, g: it bounds the bank for a given turn.
constexpr double kUprightLift = 0.5;
// So much of a command goes through the trim inputs, only the rest through the stick. The FLCS
// filters the stick's force before its breakout: small corrections across it come late, and the
// jet rocks.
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
    // From its back it unloads: a pull there goes towards the ground, and it rolls faster without.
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
    d.runway_bank = fm::constant(c, "stick_runway_bank");
    d.runway_wheels_bank = fm::constant(c, "stick_runway_wheels_bank");
    d.runway_roll_damping = fm::constant(c, "stick_runway_roll_damping");
    d.runway_climb = fm::constant(c, "stick_runway_climb");
    d.runway_flare = fm::constant(c, "stick_runway_flare");
    d.runway_climb_hold = fm::constant(c, "stick_runway_climb_hold");
    d.runway_held_most = fm::constant(c, "stick_runway_held_most");
    d.runway_forward = fm::constant(c, "stick_runway_forward");
    d.runway_aft = fm::constant(c, "stick_runway_aft");
    d.runway_pitch = fm::constant(c, "stick_runway_pitch");
    d.runway_pitch_damping = fm::constant(c, "stick_runway_pitch_damping");
    d.runway_across = fm::constant(c, "stick_runway_across");
    d.runway_track = fm::constant(c, "stick_runway_track");
    d.runway_heading = fm::constant(c, "stick_runway_heading");
    d.pitch_gradient = flcs.pitch_gradient;
    d.roll_gradient = flcs.roll_gradient;
    return d;
}

namespace {

// Past the breakout of the stick's gradient, which would swallow small corrections.
double past(double stick, double aft, double forward) noexcept {
    return stick > 0.0   ? aft + stick * (1.0 - aft)
           : stick < 0.0 ? -forward + stick * (1.0 - forward)
                         : 0.0;
}

double pitch_stick(Manoeuvre& m, const HandsData& h, const fm::FlightData& air,
                   double dt) noexcept {
    const double damping = h.runway_pitch_damping * air.rates_dps.y;
    if (m.hold_pitch) {
        const double off = (m.pitch - air.pitch) * kDegPerRad;
        return std::clamp(off * h.runway_pitch - damping, -h.runway_forward, h.runway_aft);
    }
    const double speed = std::max(air.ground_speed, 30.0);
    const auto path = [speed](double climb) {
        return core::dm::asin(std::clamp(climb / speed, -0.5, 0.5)) * kDegPerRad;
    };
    const double off = path(m.climb) - path(air.vertical_speed);
    m.held_pitch =
        std::clamp(m.held_pitch + (m.climb - air.vertical_speed) * h.runway_climb_hold * dt, 0.0,
                   h.runway_held_most);
    return std::clamp(m.held_pitch + off * (m.flare ? h.runway_flare : h.runway_climb) - damping,
                      -h.runway_forward, h.runway_aft);
}

Stick follow_runway(Manoeuvre& m, const HandsData& h, const fm::BodyState& jet,
                    const fm::FlightData& air, double dt) noexcept {
    const bool on_wheels = air.weight_on_wheels;
    const double wrong = ((on_wheels ? 0.0 : m.bank) - air.roll) * kDegPerRad;
    const double roll = std::clamp(wrong * (on_wheels ? h.runway_wheels_bank : h.runway_bank) -
                                       air.rates_dps.x * h.runway_roll_damping,
                                   -1.0, 1.0);

    Stick stick;
    stick.pitch = past(pitch_stick(m, h, air, dt), 9.0 / fm::F16Flcs::kPitchForceAft,
                       9.0 / fm::F16Flcs::kPitchForceFwd);
    constexpr double kRollBreakout = fm::F16Flcs::kRollBreakout / fm::F16Flcs::kRollForce;
    stick.roll = past(roll, kRollBreakout, kRollBreakout);
    if (on_wheels) {
        const sim::geo::NedFrame ned =
            sim::geo::ned_frame(sim::radians(air.latitude), sim::radians(air.longitude));
        const sim::Vec3 right = sim::cross(ned.down, m.line_along);
        const auto off_line = [&](const sim::Vec3& direction) {
            return core::dm::atan2(sim::dot(direction, right),
                                   std::max(sim::dot(direction, m.line_along), 0.1)) *
                   kDegPerRad;
        };
        constexpr double kCreeping = 10.0;  // m/s; slower, the track means little
        const double across = sim::dot(jet.position - m.line_from, right);
        const double track = off_line(jet.velocity + m.line_along * kCreeping);
        const double heading = off_line(sim::rotate(jet.attitude, {1.0, 0.0, 0.0}));
        stick.yaw = std::clamp(
            -across * h.runway_across - track * h.runway_track - heading * h.runway_heading, -1.0,
            1.0);
    }
    return stick;
}

}  // namespace

Stick follow(Manoeuvre& m, const HandsData& hands, const fm::BodyState& jet,
             const fm::FlightData& air, double dt) noexcept {
    if (m.way == Way::Runway) {
        return follow_runway(m, hands, jet, air, dt);
    }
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
        // Almost opposite, both ways are as long: the one it rolls already.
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
