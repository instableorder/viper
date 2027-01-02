#include "flying.hpp"

#include <viper/ai/formation.hpp>
#include <viper/ai/steer.hpp>
#include <viper/core/dmath.hpp>
#include <viper/fm/table.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace viper::ai {

namespace dm = core::dm;

Formation load_formation(const std::filesystem::path& csv, std::string_view name) {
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
                        {file.number(at, file.column("back")) * sim::kMetresPerFoot,
                         file.number(at, file.column("right")) * sim::kMetresPerFoot,
                         file.number(at, file.column("below")) * sim::kMetresPerFoot}};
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

Motion place_of(const Motion& lead, const Slot& slot, const sim::Vec3& up, const FollowData& d) {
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

    // Aside; straight up or down not at all.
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

namespace {

void remember(Following& f, const Motion& lead) {
    std::shift_left(f.motion.begin(), f.motion.end(), 1);
    f.motion.back() = lead;
    f.seen = std::min<std::uint32_t>(f.seen + 1, Following::kMostSeen);
}

// On along the same circle.
Motion flown_on(const Motion& m, double seconds) {
    const double speed = std::max(sim::norm(m.velocity), 1.0);
    const sim::Vec3 turn = sim::cross(m.velocity, m.acceleration) / (speed * speed);
    return {m.ecef + m.velocity * seconds + m.acceleration * (0.5 * seconds * seconds),
            m.velocity + m.acceleration * seconds,
            m.acceleration + sim::cross(turn, m.acceleration) * seconds};
}

}  // namespace

void look_at_lead(Following& f, const Contact& lead, const FollowData& d) {
    const bool never_seen = f.seen == 0 && !f.blind;
    f.other = lead.seen == f.blind ? f.other + 1 : 0;
    const double wait = f.blind ? d.visual_after : d.blind_after;
    if ((never_seen && !lead.seen) || f.other * kThinkSeconds > wait) {
        f.blind = !f.blind;
        f.other = 0;
    }
    if (lead.seen) {
        remember(f, lead.motion);
    } else if (f.blind) {
        f.seen = 0;
    } else {
        remember(f, flown_on(f.motion.back(), kThinkSeconds));
    }
}

namespace {

// The velocity that leads to the place.
struct Wish {
    sim::Vec3 velocity{};
    double far_speed = 0.0;  // m/s, on the way from far away, whatever the direction
    double far = 0.0;        // 0 near the place to 1 far away
};

Wish wish_of(const Motion& lead, const Motion& place, const sim::Vec3& from, const Flying& now,
             const FollowData& d) {
    const sim::Vec3 missing = place.ecef - from;
    const double distance = sim::norm(missing);
    const double lead_speed = std::max(sim::norm(lead.velocity), 1.0);

    // Near: as the place moves, plus closure: along the path what engine and brake can undo, across
    // it what the wings can.
    const double behind = sim::dot(missing, now.path);
    const sim::Vec3 aside = missing - now.path * behind;
    const double off = sim::norm(aside);
    sim::Vec3 matched = place.velocity + now.path * std::clamp(climb_to(behind, d.time, d.brake),
                                                               -d.closure, d.closure);
    if (off > 1e-3) {
        matched += aside / off * std::min(climb_to(off, d.time, d.turn), d.closure);
    }
    // Far: straight to where it will be, faster the farther ahead it is.
    const double lead_time = std::min(0.25 * distance / now.path_speed, d.lead_time);
    const sim::Vec3 to_meeting = missing + place.velocity * lead_time;
    const sim::Vec3 meeting = to_meeting / std::max(sim::norm(to_meeting), 1e-6);
    const sim::Vec3 ahead = lead.velocity / lead_speed;
    const double faster = std::clamp(sim::dot(missing, ahead) / d.catch_up, -d.closure, d.closure);
    const double far_speed = lead_speed + faster;
    const double far = std::clamp((distance - d.near) / (d.far - d.near), 0.0, 1.0);
    return {matched * (1.0 - far) + meeting * (far_speed * far), far_speed, far};
}

// The lead as seen `reaction` ago, moved on to now.
Motion seen_late(const Following& f, double reaction) {
    const auto late = std::min<std::uint32_t>(
        static_cast<std::uint32_t>(std::floor(reaction / kThinkSeconds + 0.5)), f.seen - 1);
    Motion lead = f.motion[f.motion.size() - 1 - late];
    const double since = late * kThinkSeconds;
    lead.ecef += lead.velocity * since + lead.acceleration * (0.5 * since * since);
    lead.velocity += lead.acceleration * since;
    return lead;
}

// The velocity `wanted`, with a climb that the jet has the speed for and the ground ahead asks for.
// An F-16 that follows into a loop without the speed falls into a deep stall at the top and never
// comes out.
sim::Vec3 within_reach(const sim::Vec3& wanted, const world::Kinematics& k, const Flying& now,
                       const world::Environment& env, const PilotData& d) {
    // After climb_ahead seconds of the steepest climb, without engine, it can still pull
    // climb_full.
    const double speed = now.path_speed;
    const double to_spend =
        speed * speed * (1.0 - d.climb_full / std::max(now.most_load, 0.5)) / (2.0 * fm::kG0);
    const double most = std::clamp(to_spend / d.follow.climb_ahead, -0.5 * speed, speed);
    const double north = sim::dot(wanted, now.ned.north);
    const double east = sim::dot(wanted, now.ned.east);
    const double over_ground = climb_for_ground(dm::atan2(east, north), 0.0, k, now, env, d);
    const double climb = sim::dot(wanted, now.up);
    return wanted +
           now.up * (std::max(std::min(climb, most), std::min(over_ground, std::max(most, 0.0))) -
                     climb);
}

// What the velocity lacks across the path. To go back, a level turn as tight as possible: straight
// behind, nothing would be missing across, and over the top it lacks the speed.
sim::Vec3 missing_across(const sim::Vec3& wanted, const Flying& now) {
    const double ahead = sim::dot(wanted, now.path);
    const sim::Vec3 across = wanted - now.path * ahead;
    const sim::Vec3 right = sim::cross(now.path, now.up);
    if (ahead >= 0.0 || sim::norm(right) <= 1e-3) {
        return across;
    }
    const double side = sim::dot(across, right) < 0.0 ? -1.0 : 1.0;
    return right * (side * sim::norm(wanted) / sim::norm(right));
}

// The most g to follow with: who pulls hard for every metre has no speed left.
double most_load(double lead_load, double faster, const Flying& now, const FollowData& d) {
    const double allowed = std::max(lead_load + d.load + faster * d.load_by_speed, d.load_least);
    return std::min(allowed, d.load_share * now.most_load);
}

// Blind: to a place behind and above where the lead must be.
Course search(const Contact& contact, int lead_number, const Pilot& p, const world::Kinematics& k,
              const Flying& now, const world::Environment& env, const PilotData& data) {
    // Each of those who follow the same lead another number, also when he is not the first.
    const int steps = (p.number - lead_number + kMostInFlight) % kMostInFlight;
    const FollowData& d = data.follow;
    const Motion& lead = contact.motion;
    const auto level = [&now](const sim::Vec3& v) { return v - now.up * sim::dot(v, now.up); };
    const sim::Vec3 velocity = level(lead.velocity);
    const sim::Vec3 ahead = velocity / std::max(sim::norm(velocity), 1.0);
    const sim::Vec3 missing = level(lead.ecef - ahead * d.blind_trail - k.ecef);
    const double away = std::max(sim::norm(missing), 1.0);
    const sim::Vec3 wanted =
        velocity + missing / away * std::min(away / d.blind_time, d.blind_closure);
    const double too_slow =
        (data.slowest - now.calibrated) * now.speed / std::max(now.calibrated, 1.0);
    return {.track = dm::atan2(sim::dot(wanted, now.ned.east), sim::dot(wanted, now.ned.north)),
            .altitude = sim::geo::to_geodetic(lead.ecef).height.si() -
                        env.atmosphere().geoid_undulation + d.blind_above * steps,
            .steepest = data.route_climb_angle,
            .slow = std::max(sim::norm(wanted) - level_speed(k, now), too_slow)};
}

}  // namespace

void follow(const Following& f, const Contact& contact, int lead_number, Pilot& p,
            flight::Manoeuvre& m, const world::Kinematics& k, const Flying& now,
            const world::Environment& env, const PilotData& data) {
    if (f.blind) {
        fly(search(contact, lead_number, p, k, now, env, data), p, m, k, now, env, data);
        return;
    }
    const FollowData& d = data.follow;
    const Motion lead = seen_late(f, d.reaction);
    const Motion place = place_of(lead, f.slot, now.up, d);
    const bool in_place = sim::norm(place.ecef - k.ecef) < d.in_place;
    const double faster = now.path_speed - std::max(sim::norm(lead.velocity), 1.0);
    const double lead_load = sim::norm(lead.acceleration + now.up * fm::kG0) / fm::kG0;
    const bool calm = lead_load < d.calm;

    const Wish wish = wish_of(lead, place, k.ecef, now, d);
    const sim::Vec3 wanted = within_reach(wish.velocity, k, now, env, data);
    const sim::Vec3 with_place = place.acceleration * (1.0 - wish.far);

    const sim::Vec3 pull = missing_across(wanted, now) / d.match + with_place + now.up * fm::kG0;
    const sim::Vec3 lift = pull - now.path * sim::dot(pull, now.path);
    const double size = sim::norm(lift);
    m.lift = size > 1e-6 ? lift / size : now.up;
    m.load = std::min(size / fm::kG0, most_load(lead_load, faster, now, d));
    m.upright = calm && in_place;

    // With a lead who turns hard it stays fast enough to have g in reserve, whatever the closure.
    const double by_air = (data.slowest - now.calibrated) / std::max(now.calibrated, 1.0);
    const double by_load = std::sqrt(d.reserve / std::max(now.most_load, 0.5)) - 1.0;
    const double too_slow = now.speed * (calm ? by_air : std::max(by_air, by_load));
    const double along = sim::dot(wanted, now.path) * (1.0 - wish.far) + wish.far_speed * wish.far;
    set_throttle(m, p, std::max(along - now.path_speed, too_slow),
                 now.speeding_up - sim::dot(with_place, now.path),
                 calm ? d.brake_at : data.brake_at, data.throttle);
    if (lead_load > d.burner && faster < d.burner_until) {
        m.throttle = 1.0;
        m.speed_brake = false;
    }
}

}  // namespace viper::ai
