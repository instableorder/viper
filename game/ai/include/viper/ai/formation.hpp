// Flying with a lead: the places of a formation, and how a wingman keeps one.
//
// The place lies back along the circle the lead flies at every moment, also in a loop. In a hard
// turn towards the wingman's side it moves over behind the lead: nobody could stay on the inside.
//
// From far away a wingman flies to where the place will be. Near it they match its velocity, with
// as much closure as they can still brake.
//
// Hidden for a moment, the lead flies on in their mind as he did. Not seen for longer, they are
// blind: each goes to an altitude of its own above him, for they may not see each other either, and
// stays some way behind where the datalink says he is, until they have seen him for a while.
#pragma once

#include <viper/ai/motion.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/ids.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string_view>

namespace viper::ai {

struct Slot {  // m from whom one follows
    double back = 0.0;
    double right = 0.0;
    double below = 0.0;
};

inline constexpr int kMostInFlight = 4;
struct Member {
    int follows = 1;  // a number before their own
    Slot slot;
};
// Numbers 2 to 4.
using Formation = std::array<Member, kMostInFlight - 1>;
// Where a number is from number 1, in straight flight.
[[nodiscard]] Slot from_first(const Formation& formation, int number) noexcept;
// Throws std::runtime_error if the file has no such formation, or lacks or misplaces a number.
[[nodiscard]] Formation load_formation(const std::filesystem::path& csv, std::string_view name);

// Whom a pilot with Task::Follow follows, where, and what they have seen of them.
struct Following {
    static constexpr sim::ComponentId kComponentId = world::component::kFollowing;
    static constexpr std::string_view kComponentName = "ai.Following";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 3;  // 3: blind
    static constexpr std::size_t kMostSeen = 10;  // decisions, a second

    sim::SimId lead;
    Slot slot;
    bool gear_was_up = false;                // the lead's, since they follow
    bool blind = false;                      // does not see the lead
    std::uint32_t other = 0;                 // decisions in a row that say the opposite
    std::uint32_t seen = 0;                  // of `motion`
    std::array<Motion, kMostSeen> motion{};  // the newest last

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("lead", s.lead);
        v("back", s.slot.back);
        v("right", s.slot.right);
        v("below", s.slot.below);
        v("gear_was_up", s.gear_was_up);
        v("blind", s.blind);
        v("other", s.other);
        v("seen", s.seen);
        for (auto& m : s.motion) {
            v("ecef", m.ecef);
            v("velocity", m.velocity);
            v("acceleration", m.acceleration);
        }
    }
};

struct FollowData {              // data/ai/f16_pilot.csv, the keys that begin with follow_
    double reaction = 0.0;       // s, by which a pilot sees the lead late
    double time = 0.0;           // s, time constant of the last part of the way to the place
    double brake = 0.0;          // m/s^2, to lose closure along the path
    double brake_at = 0.0;       // m/s too fast on the way to the place: speed brake
    double turn = 0.0;           // m/s^2, the same across it
    double closure = 0.0;        // m/s, the most
    double match = 0.0;          // s, to get the velocity wanted
    double near = 0.0;           // m from the place: closer, only velocities are matched
    double far = 0.0;            // m: from here on straight to the place
    double slower = 0.0;         // m/s, how much faster or slower than the lead the place may move
    double cross_from = 0.0;     // rad/s of the lead towards the wingman's side: the place begins
    double cross_to = 0.0;       // to move over, and has moved
    double over = 0.0;           // how far to the other side, as a share of `right`
    double calm = 0.0;           // g of the lead: up to here they fly calmly
    double load = 0.0;           // g more than the lead, the most
    double reserve = 0.0;        // g it could pull: so many it keeps while the lead turns hard
    double burner = 0.0;         // g of the lead: from here on afterburner not to fall behind
    double lead_time = 0.0;      // s, the most it aims ahead of the place from far away
    double catch_up = 0.0;       // s, time constant of the speed from far away
    double climb_ahead = 0.0;    // s, for which a climb has to last without engine
    double load_by_speed = 0.0;  // g for each m/s faster than the lead
    double load_least = 0.0;     // g, and never less
    double load_share = 0.0;     // of the g the jet could pull
    double in_place = 0.0;       // m from the place: gentle hands
    double burner_until = 0.0;   // m/s faster than the lead: no more afterburner
    double blind_after = 0.0;    // s without seeing the lead
    double visual_after = 0.0;   // s of seeing him again
    double blind_trail = 0.0;    // m behind him, when blind
    double blind_above = 0.0;    // m above him, for each number from his to theirs
    double blind_time = 0.0;     // s, time constant of the way there
    double blind_closure = 0.0;  // m/s, the most on it
};

// Where the place is and how it moves.
[[nodiscard]] Motion place_of(const Motion& lead, const Slot& slot, const sim::Vec3& up,
                              const FollowData& d);

}  // namespace viper::ai
