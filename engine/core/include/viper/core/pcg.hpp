// PCG32 random stream (O'Neill, pcg-random.org, Apache-2.0/MIT reference).
//
// DR-02: each consumer gets its own stream seeded from world seed,
// PersistentId and purpose, so a new draw in one system never shifts another.
// Only integer arithmetic: identical on every platform and compiler.
#pragma once

#include <cstdint>

namespace viper::core {

class Pcg32 {
public:
    constexpr Pcg32() noexcept = default;

    constexpr Pcg32(std::uint64_t seed, std::uint64_t stream) noexcept { reseed(seed, stream); }

    constexpr void reseed(std::uint64_t seed, std::uint64_t stream) noexcept {
        state_ = 0U;
        inc_ = (stream << 1U) | 1U;
        (void)next();
        state_ += seed;
        (void)next();
    }

    constexpr std::uint32_t next() noexcept {
        const std::uint64_t old = state_;
        state_ = old * kMultiplier + inc_;
        const auto xorshifted = static_cast<std::uint32_t>(((old >> 18U) ^ old) >> 27U);
        const auto rot = static_cast<std::uint32_t>(old >> 59U);
        return (xorshifted >> rot) | (xorshifted << ((0U - rot) & 31U));
    }

    // Uniform integer in [0, bound) without modulo bias.
    constexpr std::uint32_t next_below(std::uint32_t bound) noexcept {
        const std::uint32_t threshold = (0U - bound) % bound;
        for (;;) {
            const std::uint32_t r = next();
            if (r >= threshold) {
                return r % bound;
            }
        }
    }

    // Restore a stream from its saved state (DR-08 snapshots).
    [[nodiscard]] static constexpr Pcg32 from_state(std::uint64_t state,
                                                    std::uint64_t increment) noexcept {
        Pcg32 p;
        p.state_ = state;
        p.inc_ = increment | 1U;
        return p;
    }

    // Uniform double in [lo, hi), from 53 random bits.
    constexpr double next_double(double lo, double hi) noexcept {
        const std::uint64_t bits = (static_cast<std::uint64_t>(next()) << 21U) ^ next();
        const double unit = static_cast<double>(bits & ((1ULL << 53U) - 1U)) * 0x1p-53;
        return lo + (hi - lo) * unit;
    }

    [[nodiscard]] constexpr std::uint64_t state() const noexcept { return state_; }
    [[nodiscard]] constexpr std::uint64_t increment() const noexcept { return inc_; }

private:
    static constexpr std::uint64_t kMultiplier = 6364136223846793005ULL;
    std::uint64_t state_ = 0x853c49e6748fea9bULL;
    std::uint64_t inc_ = 0xda3e39cb94b95bdbULL;
};

}  // namespace viper::core
