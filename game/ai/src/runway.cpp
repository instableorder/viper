#include "runway.hpp"

#include <viper/core/dmath.hpp>
#include <viper/fm/table.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cmath>

namespace viper::ai {

namespace dm = core::dm;

namespace {

constexpr double kDegrees = 1.0 / sim::kRadiansPerDegree;

// The bank that keeps the track on the line `across` metres beside the centre line.
double bank_to_line(const world::Kinematics& k, const Field& field, double across,
                    const RunwayData& d) {
    const double beside = field.line.where(k.ecef).across - across;
    const double track = dm::atan2(sim::dot(k.velocity, field.line.right),
                                   std::max(sim::dot(k.velocity, field.line.along), 20.0)) *
                         kDegrees;
    const double wanted = std::clamp(-beside * d.line_back, -d.line_most_back, d.line_most_back);
    return std::clamp((wanted - track) * d.line_bank, -d.line_most_bank, d.line_most_bank) *
           sim::kRadiansPerDegree;
}

void keep_line(flight::Manoeuvre& m, const Field& field, double across) {
    m.way = flight::Way::Runway;
    m.line_from = field.line.ecef_of({0.0, across});
    m.line_along = field.line.along;
}

// Climb straight ahead, as steeply as the speed allows.
void climb_out(flight::Manoeuvre& m, const fm::FlightData& air, double height,
               const RunwayData& d) {
    m.throttle = d.throttle;
    m.brake = 0.0;
    m.speed_brake = false;
    m.hold_pitch = false;
    m.flare = false;
    m.climb =
        std::clamp(d.climb + (air.cas - d.rotate) * d.climb_by_speed, d.climb_least, d.climb_most);
    if (height > d.gear_up && air.vertical_speed > 0.0) {
        m.gear_down = false;
    }
}

double final_speed(double mass, const RunwayData& d) {
    return d.speed * std::sqrt(mass / d.speed_mass);
}

bool on_runway(const Motion& other, const Field& field) {
    constexpr double kBefore = 200.0;  // m
    constexpr double kBeside = 40.0;
    const world::OnRunway at = field.line.where(other.ecef);
    return at.along > -kBefore && at.along < field.line.length && std::abs(at.across) < kBeside &&
           on_ground(field.env, other.ecef);
}

// Somebody where one touches down and brakes. Farther along there is room behind them.
bool in_the_way(const Motion& other, const Field& field, const RunwayData& d) {
    return on_runway(other, field) && field.line.where(other.ecef).along < d.clear;
}

// On the final, and not far enough along it to follow them.
bool on_final_before(const Motion& other, const Field& field, const RunwayData& d) {
    constexpr double kBeside = 1000.0;  // m
    constexpr double kSlowest = 40.0;   // m/s
    const world::OnRunway at = field.line.where(other.ecef);
    return at.along > -d.circle_back - d.join && at.along < -d.spacing &&
           std::abs(at.across) < kBeside &&
           field.height(other.ecef) < d.circle_height + 0.5 * d.circle_step &&
           sim::dot(other.velocity, field.line.along) >
               std::max(kSlowest, 0.9 * sim::norm(other.velocity));
}

bool my_turn(const Field& field, std::span<const Motion> others, int waiting, const RunwayData& d) {
    constexpr double kStanding = 5.0;  // m/s
    return waiting == 0 && std::ranges::none_of(others, [&](const Motion& other) {
               const bool stands = sim::norm(other.velocity) < kStanding;
               return (stands && in_the_way(other, field, d)) || on_final_before(other, field, d);
           });
}

void fly_final(Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k, const Flying& now,
               const fm::FlightData& air, const Field& field, const RunwayData& d) {
    const double before = -field.line.where(k.ecef).along;
    const double slope = dm::tan(d.glide);
    const double path = (before + d.touch) * slope;
    const double ground_speed = std::max(sim::dot(k.velocity, field.line.along), 20.0);
    m.bank = bank_to_line(k, field, 0.0, d);
    m.hold_pitch = false;
    m.flare = false;
    m.brake = 0.0;
    // Level until the glide path comes down to them.
    m.climb = std::min(-ground_speed * slope + d.path * (path - field.height(k.ecef)), 0.0);
    m.gear_down = before < d.slow_from;

    const double slow = final_speed(air.mass, d);
    const double fast = std::clamp((before - d.slow_to) / (d.slow_from - d.slow_to), 0.0, 1.0);
    const double wanted = slow + (std::max(d.circle_speed, slow) - slow) * fast;
    set_throttle(m, p, wanted - air.cas, now.speeding_up, d.brake_at, d.approach);
}

bool has_to_go_around(const world::Kinematics& k, const fm::FlightData& air, const Field& field,
                      std::span<const Motion> others, const RunwayData& d) {
    return std::abs(field.line.where(k.ecef).across) > d.off_across ||
           std::abs(air.cas - final_speed(air.mass, d)) > d.off_speed ||
           std::ranges::any_of(others,
                               [&](const Motion& other) { return in_the_way(other, field, d); });
}

void flare(flight::Manoeuvre& m, const world::Kinematics& k, const Field& field, double above,
           const RunwayData& d) {
    m.flare = true;
    m.throttle = 0.0;
    m.bank = bank_to_line(k, field, 0.0, d);
    m.climb = std::max(m.climb, -std::max(d.sink, d.flare_share * (above - d.wheels)));
}

void roll_out(Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k, const fm::FlightData& air,
              const Field& field, std::span<const Motion> others, const RunwayData& d) {
    const double lower = d.nose_down * kThinkSeconds;
    const double side = p.number % 2 == 0 ? -d.side : d.side;
    const double speed = sim::dot(k.velocity, field.line.along);
    const double along = field.line.where(k.ecef).along;
    double stand = field.line.length - d.stand;
    for (const Motion& other : others) {
        const world::OnRunway at = field.line.where(other.ecef);
        if (on_runway(other, field) && at.along > along &&
            std::abs(at.across - side) < 1.5 * d.side) {
            stand = std::min(stand, at.along - d.stand_step);
        }
    }
    const double wanted = std::min(d.taxi, std::sqrt(2.0 * d.stop * std::max(stand - along, 0.0)));
    // To their side only when they are slow, and little by little: a sharp turn tips them over.
    if (speed < 1.5 * d.taxi) {
        const double step = d.slant * std::max(speed, 0.0) * kThinkSeconds;
        p.lane = std::clamp(side, p.lane - step, p.lane + step);
    }
    keep_line(m, field, p.lane);
    m.hold_pitch = true;
    m.pitch = std::max(air.pitch - lower, -lower);
    m.flare = false;
    m.speed_brake = speed > d.taxi;
    m.brake = air.pitch < d.on_nose ? std::clamp((speed - wanted) * d.brake, 0.0, 1.0) : 0.0;
    m.throttle = speed < wanted - 3.0 ? d.roll_throttle : 0.0;
    if (stand - along < 1.0 || (speed < 1.0 && wanted < 3.0)) {
        m.brake = 1.0;
        m.throttle = 0.0;
    }
}

}  // namespace

bool on_ground(const world::Environment& env, const sim::Vec3& ecef) {
    constexpr double kWithin = 10.0;  // m
    return env.height_above_ground(ecef) < kWithin;
}

Field::Field(const world::Runway& runway, const world::Environment& environment)
    : line(runway), env(environment), elevation(-environment.height_above_ground(line.begin)) {}

double Field::height(const sim::Vec3& ecef) const noexcept {
    return sim::geo::to_geodetic(ecef).height.si() - elevation;
}

RunwayData RunwayData::load(const std::map<std::string, double>& pilot) {
    constexpr double kFoot = sim::kMetresPerFoot;
    constexpr double kKnot = sim::kMetresPerSecondPerKnot;
    constexpr double kMile = sim::kMetresPerNauticalMile;
    constexpr double kDegree = sim::kRadiansPerDegree;
    const auto get = [&pilot](const char* key) { return fm::constant(pilot, key); };
    RunwayData d;
    d.line_back = get("runway_line_back");
    d.line_most_back = get("runway_line_most_back");
    d.line_bank = get("runway_line_bank");
    d.line_most_bank = get("runway_line_most_bank");
    d.gap = get("takeoff_gap");
    d.gap_speed = get("takeoff_gap_speed") * kKnot;
    d.reject = get("takeoff_reject") * kKnot;
    d.braking = get("takeoff_braking");
    d.throttle = get("takeoff_throttle");
    d.rotate = get("takeoff_rotate") * kKnot;
    d.rotate_pitch = get("takeoff_rotate_pitch") * kDegree;
    d.climb = get("takeoff_climb");
    d.climb_by_speed = get("takeoff_climb_by_speed");
    d.climb_least = get("takeoff_climb_least");
    d.climb_most = get("takeoff_climb_most");
    d.gear_up = get("takeoff_gear_up") * kFoot;
    d.done = get("takeoff_done") * kFoot;
    d.circle_back = get("land_circle_back") * kMile;
    d.circle_height = get("land_circle_height") * kFoot;
    d.circle_step = get("land_circle_step") * kFoot;
    d.circle_bank = get("land_circle_bank") * kDegree;
    d.circle_speed = get("land_circle_speed") * kKnot;
    d.join = get("land_join");
    d.join_beside = get("land_join_beside");
    d.join_angle = get("land_join_angle") * kDegree;
    d.spacing = get("land_spacing") * kMile;
    d.clear = get("land_clear");
    d.glide = get("land_glide") * kDegree;
    d.touch = get("land_touch");
    d.path = get("land_path");
    d.speed = get("land_speed") * kKnot;
    d.speed_mass = get("land_speed_mass");
    d.approach = {.gain = get("land_throttle_gain"),
                  .integral = get("land_throttle_integral"),
                  .damping = get("land_throttle_damping")};
    d.brake_at = get("land_brake_at");
    d.slow_from = get("land_slow_from") * kMile;
    d.slow_to = get("land_slow_to") * kMile;
    d.decide = get("land_decide") * kFoot;
    d.off_across = get("land_off_across");
    d.off_speed = get("land_off_speed") * kKnot;
    d.flare = get("land_flare");
    d.flare_share = get("land_flare_share");
    d.wheels = get("land_wheels");
    d.sink = get("land_sink");
    d.nose_down = get("land_nose_down") * kDegree;
    d.on_nose = get("land_on_nose") * kDegree;
    d.brake = get("land_brake");
    d.stop = get("land_stop");
    d.roll_throttle = get("land_roll_throttle");
    d.taxi = get("land_taxi") * kKnot;
    d.side = get("land_side");
    d.slant = get("land_slant");
    d.stand = get("land_stand");
    d.stand_step = get("land_stand_step");
    d.leave = get("land_leave") * kMile;
    d.leave_height = get("land_leave_height") * kFoot;
    return d;
}

bool take_off(Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k, const fm::FlightData& air,
              const Field& field, const std::optional<Motion>& before, const RunwayData& d) {
    const double height = field.height(k.ecef);
    const bool clear = !before || !on_ground(field.env, before->ecef);
    const double ahead =
        clear ? 0.0 : field.line.where(before->ecef).along - field.line.where(k.ecef).along;
    const bool before_goes =
        !clear && sim::dot(before->acceleration, field.line.along) > -d.braking;
    const bool before_is_fast =
        !clear && sim::dot(before->velocity, field.line.along) > d.gap_speed;

    if (p.phase == RunwayPhase::Wait &&
        (clear || (before_goes && before_is_fast && ahead > d.gap))) {
        p.phase = RunwayPhase::Roll;
    } else if (p.phase == RunwayPhase::Roll && !clear && !before_goes && ahead > 0.0 &&
               air.cas < d.reject) {
        p.phase = RunwayPhase::Wait;
    }
    if (p.phase == RunwayPhase::Roll && !air.weight_on_wheels && !on_ground(field.env, k.ecef)) {
        p.phase = RunwayPhase::ClimbOut;
    }

    keep_line(m, field, p.lane);
    m.gear_down = true;
    m.speed_brake = false;
    if (p.phase == RunwayPhase::ClimbOut) {
        m.bank = bank_to_line(k, field, p.lane, d);
        climb_out(m, air, height, d);
        p.held_throttle = m.throttle;
        return height < d.done;
    }
    const bool rolls = p.phase == RunwayPhase::Roll;
    m.throttle = rolls ? d.throttle : 0.0;
    m.brake = rolls ? 0.0 : 1.0;
    m.bank = 0.0;
    m.hold_pitch = true;
    m.pitch = rolls && air.cas > d.rotate ? d.rotate_pitch : air.pitch;
    return true;
}

std::optional<Circling> land(Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k,
                             const Flying& now, const fm::FlightData& air, const Field& field,
                             std::span<const Motion> others, int waiting, const PilotData& data) {
    const RunwayData& d = data.runway;
    const double height = field.height(k.ecef);
    const world::OnRunway at = field.line.where(k.ecef);

    if (p.phase == RunwayPhase::ClimbOut && height > d.done) {
        p.phase = RunwayPhase::Circle;
    }
    if (p.phase == RunwayPhase::Circle) {
        const bool there = sim::dot(now.path, field.line.along) > dm::cos(d.join_angle) &&
                           std::abs(at.across) < d.join_beside &&
                           std::abs(at.along + d.circle_back) < d.join &&
                           height < d.circle_height + 0.5 * d.circle_step;
        if (!there || !my_turn(field, others, waiting, d)) {
            const double speed = std::max(sim::norm(k.velocity), 1.0);
            const double radius = speed * speed / side_of(d.circle_bank);
            m.way = flight::Way::Lift;
            m.gear_down = false;
            return Circling{field.line.ecef_of({-d.circle_back, -radius}), radius,
                            field.elevation - field.env.atmosphere().geoid_undulation +
                                d.circle_height + d.circle_step * waiting,
                            d.circle_speed};
        }
        p.phase = RunwayPhase::Final;
        m.held_pitch = 0.0;
    }
    if (p.phase == RunwayPhase::Final && height < d.decide &&
        has_to_go_around(k, air, field, others, d)) {
        p.phase = RunwayPhase::ClimbOut;
    }
    const double above = field.env.height_above_ground(k.ecef);
    if (p.phase == RunwayPhase::Final && above < d.flare) {
        p.phase = RunwayPhase::Flare;
    }
    if (p.phase == RunwayPhase::Flare && air.weight_on_wheels) {
        p.phase = RunwayPhase::RollOut;
        p.lane = 0.0;
    }

    keep_line(m, field, 0.0);
    switch (p.phase) {
        case RunwayPhase::Final: fly_final(p, m, k, now, air, field, d); break;
        case RunwayPhase::Flare: flare(m, k, field, above, d); break;
        case RunwayPhase::RollOut: roll_out(p, m, k, air, field, others, d); break;
        default:
            m.bank = bank_to_line(k, field, 0.0, d);
            climb_out(m, air, height, d);
            break;
    }
    return std::nullopt;
}

}  // namespace viper::ai
