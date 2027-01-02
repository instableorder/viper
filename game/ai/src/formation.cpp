#include "flying.hpp"

#include <viper/ai/formation.hpp>
#include <viper/ai/steer.hpp>
#include <viper/core/dmath.hpp>
#include <viper/fm/table.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace viper::ai {

namespace dm = core::dm;

Formation load_formation(const std::filesystem::path& csv, std::string_view name) {
    constexpr double kFoot = 0.3048;  // m
    const fm::Csv file = fm::Csv::load(csv);
    Formation formation{};
    for (std::size_t i = 0; i < formation.size(); ++i) {
        const std::string number = std::to_string(i + 2);
        const auto row = std::ranges::find_if(file.rows, [&](const auto& cells) {
            return cells[file.column("formation")] == name &&
                   cells[file.column("number")] == number;
        });
        if (row == file.rows.end()) {
            throw std::runtime_error(csv.string() + ": no number " + number + " of formation " +
                                     std::string(name));
        }
        const auto at = static_cast<std::size_t>(row - file.rows.begin());
        const double follows = file.number(at, file.column("follows"));
        if (!(follows >= 1.0 && follows < static_cast<double>(i + 2))) {
            throw std::runtime_error(csv.string() + ": number " + number +
                                     " has to follow a number before it");
        }
        formation[i] = {static_cast<int>(follows),
                        {file.number(at, file.column("back")) * kFoot,
                         file.number(at, file.column("right")) * kFoot,
                         file.number(at, file.column("below")) * kFoot}};
    }
    return formation;
}

Slot from_first(const Formation& formation, int number) noexcept {
    Slot sum;
    while (number > 1) {
        const Member& member = formation[static_cast<std::size_t>(number - 2)];
        sum.back += member.slot.back;
        sum.right += member.slot.right;
        sum.below += member.slot.below;
        number = member.follows;
    }
    return sum;
}

Motion place_of(const Motion& lead, const Slot& slot, const sim::Vec3& up, const FormationData& d) {
    constexpr double kMostArc = 1.5;  // rad, of his circle
    const double speed = std::max(sim::norm(lead.velocity), 1.0);
    const sim::Vec3 path = lead.velocity / speed;
    const sim::Vec3 pull = lead.acceleration - path * sim::dot(lead.acceleration, path);
    const sim::Vec3 turn = sim::cross(path, pull) / speed;  // rad/s, around this axis
    const double rate = sim::norm(turn);

    // Back along his circle.
    const double arc = std::min(slot.back * rate / speed, kMostArc);
    sim::Vec3 from = path * -slot.back;
    sim::Vec3 along = path;
    if (arc > 1e-4) {
        const double radius = speed / rate;
        const sim::Vec3 inward = sim::normalized(pull);
        from = inward * (radius * (1.0 - dm::cos(arc))) - path * (radius * dm::sin(arc));
        along = path * dm::cos(arc) - inward * dm::sin(arc);
    }

    // And aside, straight up or down not at all.
    const double to_the_right = -sim::dot(turn, up);  // rad/s
    double right = slot.right;
    if (right * to_the_right > 0.0) {
        const double crossed = std::clamp(
            (std::abs(to_the_right) - d.cross_from) / (d.cross_to - d.cross_from), 0.0, 1.0);
        right *= 1.0 - (1.0 + d.over) * crossed;
    }
    const double most = d.slower / std::max(std::abs(to_the_right), 1e-6);
    from += sim::cross(along, up) * std::clamp(right, -most, most) - up * slot.below;

    const sim::Vec3 swing = sim::cross(turn, from);
    return {lead.ecef + from, lead.velocity + swing, lead.acceleration + sim::cross(turn, swing)};
}

void look_at_lead(Following& f, const world::Kinematics& lead) {
    std::shift_left(f.motion.begin(), f.motion.end(), 1);
    f.motion.back() = {lead.ecef, lead.velocity, lead.acceleration};
    f.seen = std::min<std::uint32_t>(f.seen + 1, Following::kMostSeen);
}

namespace {

// The velocity that leads to the place.
struct Wish {
    sim::Vec3 velocity{};
    double far_speed = 0.0;  // m/s, on the way from far away, whatever the direction
    double far = 0.0;        // 0 near the place to 1 far away
};

Wish wish_of(const Motion& lead, const Motion& place, const world::Kinematics& k,
             const FormationData& d) {
    const sim::Vec3 missing = place.ecef - k.ecef;
    const double distance = sim::norm(missing);
    const double speed = std::max(sim::norm(k.velocity), 1.0);
    const sim::Vec3 path = k.velocity / speed;
    const double lead_speed = std::max(sim::norm(lead.velocity), 1.0);

    // Near: as the place moves, and towards it: along the path as fast as engine and brake can undo
    // it, across as the wings can.
    const double behind = sim::dot(missing, path);
    const sim::Vec3 aside = missing - path * behind;
    const double off = sim::norm(aside);
    sim::Vec3 matched = place.velocity +
                        path * std::clamp(climb_to(behind, d.time, d.brake), -d.closure, d.closure);
    if (off > 1e-3) {
        matched += aside / off * std::min(climb_to(off, d.time, d.turn), d.closure);
    }
    // Far: straight to where it will be, faster the farther ahead it is. One who is ahead of it
    // turns back without slowing down.
    constexpr double kMostLead = 2.5;     // s
    constexpr double kCatchUp = 15.0;     // s
    constexpr double kMostSlower = 40.0;  // m/s
    const double lead_time = std::min(0.25 * distance / speed, kMostLead);
    const sim::Vec3 to_meeting = missing + place.velocity * lead_time;
    const sim::Vec3 meeting = to_meeting / std::max(sim::norm(to_meeting), 1e-6);
    const sim::Vec3 ahead = lead.velocity / lead_speed;
    const double faster =
        sim::dot(meeting, ahead) < -0.2
            ? 0.0
            : std::clamp(sim::dot(missing, ahead) / kCatchUp, -kMostSlower, d.closure);
    const double far_speed = lead_speed + faster;
    const double far = std::clamp((distance - d.near) / (d.far - d.near), 0.0, 1.0);
    return {matched * (1.0 - far) + meeting * (far_speed * far), far_speed, far};
}

}  // namespace

void follow(const Following& f, Pilot& p, flight::Manoeuvre& m, const world::Kinematics& k,
            const Flying& now, const world::Environment& env, const PilotData& data) {
    const FormationData& d = data.formation;
    // What they saw a moment ago, and where that has led meanwhile.
    const auto late = std::min<std::uint32_t>(
        static_cast<std::uint32_t>(std::floor(d.reaction / kThinkSeconds + 0.5)), f.seen - 1);
    Motion lead = f.motion[f.motion.size() - 1 - late];
    const double since = late * kThinkSeconds;
    lead.ecef += lead.velocity * since + lead.acceleration * (0.5 * since * since);
    lead.velocity += lead.acceleration * since;

    const Motion place = place_of(lead, {f.back, f.right, f.below}, now.up, d);
    const double distance = sim::norm(place.ecef - k.ecef);
    const double speed = std::max(sim::norm(k.velocity), 1.0);
    const sim::Vec3 path = k.velocity / speed;
    const double lead_speed = std::max(sim::norm(lead.velocity), 1.0);

    const Wish wish = wish_of(lead, place, k, d);
    const double far = wish.far;
    sim::Vec3 wanted = wish.velocity;

    // Not up after him without the speed for it: an F-16 that hangs at the top of a loop falls into
    // a deep stall and does not come out of it. And over the ground, whatever he does.
    const double spare =
        (now.most_load - data.climb_none) / std::max(d.reserve - data.climb_none, 0.1);
    // The climb that in kAhead seconds leaves it the speed to pull climb_full, without the engine.
    constexpr double kAhead = 7.0;  // s
    const double to_spend =
        speed * speed * (1.0 - data.climb_full / std::max(now.most_load, 0.5)) / (2.0 * fm::kG0);
    const double most_climb = std::clamp(to_spend / kAhead, -0.5 * speed, speed);
    const double north = sim::dot(wanted, now.ned.north);
    const double east = sim::dot(wanted, now.ned.east);
    const double over_ground = climb_for_ground(dm::atan2(east, north), 0.0, k, now,
                                                std::max(level_size(north, east), 1.0), env, data);
    const double climb = sim::dot(wanted, now.up);
    wanted += now.up * (std::max(std::min(climb, most_climb),
                                 std::min(over_ground, std::max(most_climb, 0.0))) -
                        climb);

    // Across the path what is missing of the velocity. For a place behind it is a level turn, as
    // tight as there is: straight behind nothing would be missing across, and over the top there is
    // mostly no speed to get.
    const double ahead_of_me = sim::dot(wanted, path);
    sim::Vec3 across = wanted - path * ahead_of_me;
    const sim::Vec3 right = sim::cross(path, now.up);
    if (ahead_of_me < 0.0 && sim::norm(right) > 1e-3) {
        across = right * ((sim::dot(across, right) < 0.0 ? -1.0 : 1.0) * sim::norm(wanted) /
                          sim::norm(right));
    }
    const sim::Vec3 turning = across / d.match;
    const sim::Vec3 pull = turning + place.acceleration * (1.0 - far) + now.up * fm::kG0;
    const sim::Vec3 lift = pull - path * sim::dot(pull, path);
    // No more g than it takes: who pulls hard for every metre has no speed left to follow with.
    constexpr double kUsual = 2.5;      // g, always allowed
    constexpr double kForSpeed = 0.08;  // g for each m/s faster than the lead, less if slower
    constexpr double kMostLoad = 7.0;   // g
    constexpr double kLeast = 1.8;      // g, but never less
    // Of what the jet can give; near its limit it only gets slower.
    constexpr double kOfMost = 0.9;
    constexpr double kOfMostSlow = 0.6;
    const double share = kOfMostSlow + (kOfMost - kOfMostSlow) * std::clamp(spare, 0.0, 1.0);
    const double lead_load = sim::norm(lead.acceleration + now.up * fm::kG0) / fm::kG0;
    const double allowed =
        std::max(std::max(kUsual, lead_load + d.load) - (lead_speed - speed) * kForSpeed, kLeast);
    const double most = std::min({allowed, share * now.most_load, kMostLoad}) * fm::kG0;
    const double size = sim::norm(lift);
    m.lift = size > 1e-6 ? lift / size : now.up;
    m.load = std::min(size, most) / fm::kG0;
    constexpr double kCalm = 1.6;       // g of the lead
    constexpr double kInPlace = 300.0;  // m
    m.upright = lead_load < kCalm && distance < kInPlace;

    const double along = sim::dot(wanted, path) * (1.0 - far) + wish.far_speed * far;
    // Nor does it get so slow with one who turns hard that it has no g in reserve.
    const double by_air = (data.slowest - now.calibrated) / std::max(now.calibrated, 1.0);
    const double by_load = std::sqrt(d.reserve / std::max(now.most_load, 0.5)) - 1.0;
    const double too_slow = now.speed * (lead_load < kCalm ? by_air : std::max(by_air, by_load));
    // With one who turns hard it needs every knot, whatever it costs in closure.
    constexpr double kBrakeLate = 15.0;  // m/s
    set_throttle(m, p, std::max(along - speed, too_slow),
                 now.speeding_up - sim::dot(place.acceleration, path) * (1.0 - far),
                 lead_load < kCalm ? d.brake_at : kBrakeLate, data);
    constexpr double kFaster = 8.0;      // m/s faster than the lead is enough in place
    constexpr double kFasterFar = 30.0;  // and this on the way there
    if (lead_load > d.burner && speed < lead_speed + (distance > kInPlace ? kFasterFar : kFaster)) {
        m.throttle = 1.0;
        m.speed_brake = false;
    }
}

}  // namespace viper::ai
