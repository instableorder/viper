// Flying with a lead: the places of a formation, and how a wingman keeps one.
//
// The place turns with the lead. He flies a circle at every moment, also in a loop, and the place
// lies back along it, so that a wingman who is there flies as he does. In a hard turn towards the
// wingman's side it moves over behind the lead: on the inside nobody could stay.
//
// From far away a wingman flies to where the place will be; nearer it is their velocity that is
// matched, with so much closure as they can still brake.
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/components.hpp>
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
// Of numbers 2 to 4. Throws std::runtime_error if the file has no such formation, or lacks or
// misplaces one of them.
using Formation = std::array<Member, kMostInFlight - 1>;
// Where a number is from number 1, in straight flight.
[[nodiscard]] Slot from_first(const Formation& formation, int number) noexcept;
[[nodiscard]] Formation load_formation(const std::filesystem::path& csv, std::string_view name);

// How a jet moves, as another pilot sees it.
struct Motion {
    sim::Vec3 ecef{};
    sim::Vec3 velocity{};
    sim::Vec3 acceleration{};
};

// Of a pilot with Task::Follow: whom, and what they have seen of them.
struct Following {
    static constexpr sim::ComponentId kComponentId = world::component::kFollowing;
    static constexpr std::string_view kComponentName = "ai.Following";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;
    static constexpr std::size_t kMostSeen = 10;  // decisions, a second

    sim::SimId lead;
    double back = 0.0;
    double right = 0.0;
    double below = 0.0;
    std::uint32_t seen = 0;                  // of `motion`
    std::array<Motion, kMostSeen> motion{};  // the newest last

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("lead", s.lead);
        v("back", s.back);
        v("right", s.right);
        v("below", s.below);
        v("seen", s.seen);
        for (auto& m : s.motion) {
            v("ecef", m.ecef);
            v("velocity", m.velocity);
            v("acceleration", m.acceleration);
        }
    }
};

struct FormationData {        // data/ai/f16_pilot.csv, the keys that begin with follow_
    double reaction = 0.0;    // s, by which a pilot sees the lead late
    double time = 0.0;        // s, time constant of the last part of the way to the place
    double brake = 0.0;       // m/s^2, to lose closure along the path
    double brake_at = 0.0;    // m/s too fast on the way to the place: speed brake
    double turn = 0.0;        // m/s^2, the same across it
    double closure = 0.0;     // m/s, the most
    double match = 0.0;       // s, to get the velocity wanted
    double near = 0.0;        // m from the place: closer only velocities are matched
    double far = 0.0;         // m: from here on straight to the place
    double slower = 0.0;      // m/s, how much faster or slower than the lead the place may move
    double cross_from = 0.0;  // rad/s: the lead turns so fast towards the wingman's side that the
    double cross_to = 0.0;    // place begins to move over, and has
    double over = 0.0;        // how far to the other side, as a share of `right`
    double load = 0.0;        // g more than the lead, the most
    double reserve = 0.0;     // g it could pull: so many it keeps while the lead turns hard
    double burner = 0.0;      // g of the lead: from here on afterburner not to fall behind
};

// Where the place is and how it moves.
[[nodiscard]] Motion place_of(const Motion& lead, const Slot& slot, const sim::Vec3& up,
                              const FormationData& d);

}  // namespace viper::ai
