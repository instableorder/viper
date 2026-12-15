// Sim clock (DR-02): an integer count of 2.5 ms base ticks at 400 Hz.
//
// Every rate is an integer divisor of the base rate and every state change
// happens on a tick. Time acceleration runs more ticks per wall second; it
// never changes the tick length. Sim code never reads the wall clock.
#pragma once

#include <viper/core/fp_guard.hpp>

#include <array>
#include <cstdint>

namespace viper::sim {

using Tick = std::uint64_t;

inline constexpr std::uint32_t kBaseRateHz = 400;
inline constexpr double kTickSeconds =
    1.0 / kBaseRateHz;  // 0.0025 s (rounded once, at compile time)

enum class RateGroup : std::uint8_t {
    Physics,   // 400 Hz: 6-DOF FM, FLCS, engine, missiles
    Systems,   // 100 Hz: aircraft systems, avionics, radar dwells
    Tactical,  //  10 Hz: AI decisions, ATC/AWACS, radio net
    Campaign,  //   1 Hz: campaign state, logistics, stock transactions
};

inline constexpr std::array<std::uint32_t, 4> kGroupDivisor{1, 4, 40, 400};

// Order in which groups run when several fall due on the same tick: slow to
// fast, so a campaign, AI or systems decision made on a tick reaches that
// same tick's physics step rather than the next one (fixed in M2).
inline constexpr std::array<RateGroup, 4> kGroupOrder{RateGroup::Campaign, RateGroup::Tactical,
                                                      RateGroup::Systems, RateGroup::Physics};

[[nodiscard]] constexpr std::uint32_t divisor(RateGroup g) noexcept {
    return kGroupDivisor[static_cast<std::uint8_t>(g)];
}

[[nodiscard]] constexpr std::uint32_t rate_hz(RateGroup g) noexcept {
    return kBaseRateHz / divisor(g);
}

[[nodiscard]] constexpr bool is_due(Tick tick, RateGroup g) noexcept {
    return tick % divisor(g) == 0;
}

// Sim time of a tick in seconds. Computed from the integer tick, never
// accumulated, so it does not drift.
[[nodiscard]] constexpr double seconds(Tick tick) noexcept {
    return static_cast<double>(tick) / kBaseRateHz;
}

static_assert(kBaseRateHz % kGroupDivisor[1] == 0 && kBaseRateHz % kGroupDivisor[2] == 0 &&
              kBaseRateHz % kGroupDivisor[3] == 0);
static_assert(rate_hz(RateGroup::Systems) == 100 && rate_hz(RateGroup::Tactical) == 10 &&
              rate_hz(RateGroup::Campaign) == 1);

}  // namespace viper::sim
