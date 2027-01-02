// When a jet that touches the ground is a wreck: a part of its hull hits it, or the wheels touch
// down too hard. Nothing breaks off and nothing bends: it flies, or it lies where it hit.
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/ids.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <string_view>

namespace viper::flight {

// On the jet's entity from the moment it hits. Its flight model stands still from then on.
struct Crashed {
    static constexpr sim::ComponentId kComponentId = world::component::kCrashed;
    static constexpr std::string_view kComponentName = "flight.Crashed";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    sim::Tick tick = 0;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("tick", s.tick);
    }
};

struct CrashData {                    // data/fm/estimated/f16_crash.csv
    double sink = 0.0;                // m/s, the wheels' hardest touchdown
    double depth = 0.0;               // m, how deep the hull may be with the gear down
    double near = 0.0;                // m above the ground: higher, the hull is not looked at
    std::array<sim::Vec3, 7> hull{};  // body axes, m

    // Throws std::runtime_error naming the key if one is missing.
    static CrashData load(const std::filesystem::path& csv);
};

// How deep the deepest point of the hull is in the ground, m; negative above it.
[[nodiscard]] double depth_of(const sim::Vec3& position, const sim::Quat& attitude,
                              const sim::Ground& ground, const CrashData& d);

// `gear_down`: all the way. `touches_down`: the wheels are on the ground and were not a tick ago.
[[nodiscard]] bool crashes(const sim::Vec3& position, const sim::Vec3& velocity,
                           const sim::Quat& attitude, bool gear_down, bool touches_down,
                           const sim::Ground& ground, const CrashData& d);

}  // namespace viper::flight
