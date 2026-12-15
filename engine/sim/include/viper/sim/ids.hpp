// Identities (DR-01).
//
// PersistentId: a thing that exists in the war (airframe, person, unit, site,
// stock, flight). 64-bit, never reused, allocated from a per-world counter so
// allocation is deterministic. Saved, sent over the network, used in tracks.
//
// SimId: a simulated entity in the detail layer, also from a per-world
// counter. Saves and messages refer to transient things (missiles, chaff,
// debris) by SimId, never by ECS handle.
//
// ECS Entity handles (ecs.hpp) are transient and never stored in state.
#pragma once

#include <compare>
#include <cstdint>

namespace viper::sim {

struct PersistentId {
    std::uint64_t value = 0;  // 0 = none

    [[nodiscard]] constexpr bool valid() const noexcept { return value != 0; }
    friend constexpr auto operator<=>(PersistentId, PersistentId) noexcept = default;
};

struct SimId {
    std::uint64_t value = 0;  // 0 = none

    [[nodiscard]] constexpr bool valid() const noexcept { return value != 0; }
    friend constexpr auto operator<=>(SimId, SimId) noexcept = default;
};

}  // namespace viper::sim
