// State hashing for determinism checks (DR-02: state hash every second).
//
// FNV-1a 64 over the exact bit patterns of the state. Doubles are hashed by
// their IEEE bits, so -0.0 and 0.0 differ, as do NaN payloads: the check is
// for bit identity, not numerical closeness.
#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>
#include <type_traits>

namespace viper::core {

class StateHasher {
public:
    static constexpr std::uint64_t kOffsetBasis = 0xcbf29ce484222325ULL;
    static constexpr std::uint64_t kPrime = 0x00000100000001b3ULL;

    constexpr void add_byte(std::uint8_t b) noexcept {
        state_ ^= b;
        state_ *= kPrime;
    }

    // Integers are hashed little-endian regardless of host byte order.
    template <typename T>
        requires std::is_integral_v<T>
    constexpr void add(T value) noexcept {
        using U = std::make_unsigned_t<T>;
        auto u = static_cast<U>(value);
        for (std::size_t i = 0; i < sizeof(T); ++i) {
            add_byte(static_cast<std::uint8_t>(u & 0xffU));
            u = static_cast<U>(u >> 8U);
        }
    }

    constexpr void add(double value) noexcept { add(std::bit_cast<std::uint64_t>(value)); }
    constexpr void add(float value) noexcept { add(std::bit_cast<std::uint32_t>(value)); }

    constexpr void add(std::string_view text) noexcept {
        for (char c : text) {
            add_byte(static_cast<std::uint8_t>(c));
        }
    }

    template <typename T>
    constexpr void add(std::span<const T> values) noexcept {
        add(static_cast<std::uint64_t>(values.size()));
        for (const T& v : values) {
            add(v);
        }
    }

    [[nodiscard]] constexpr std::uint64_t value() const noexcept { return state_; }

private:
    std::uint64_t state_ = kOffsetBasis;
};

}  // namespace viper::core
