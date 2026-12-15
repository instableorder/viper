#include "test_harness.hpp"

#include <viper/core/fp_guard.hpp>
#include <viper/core/hash.hpp>
#include <viper/core/pcg.hpp>

#include <array>
#include <cstdint>

using viper::core::Pcg32;
using viper::core::StateHasher;

VIPER_TEST("pcg32 matches the reference sequence") {
    // pcg32-demo from the PCG reference implementation: seed 42, stream 54.
    Pcg32 rng{42U, 54U};
    constexpr std::array<std::uint32_t, 6> expected{0xa15c02b7U, 0x7b47f409U, 0xba1d3330U,
                                                    0x83d2f293U, 0xbfa4784bU, 0xcbed606eU};
    for (std::uint32_t e : expected) {
        CHECK(rng.next() == e);
    }
}

VIPER_TEST("pcg32 streams are independent") {
    Pcg32 a{1U, 1U};
    Pcg32 b{1U, 2U};
    int same = 0;
    for (int i = 0; i < 64; ++i) {
        same += a.next() == b.next() ? 1 : 0;
    }
    CHECK(same < 4);
}

VIPER_TEST("pcg32 next_below stays in range") {
    Pcg32 rng{7U, 3U};
    for (int i = 0; i < 10000; ++i) {
        CHECK(rng.next_below(1000U) < 1000U);
    }
}

VIPER_TEST("fnv1a-64 matches published test vectors") {
    StateHasher empty;
    CHECK(empty.value() == 0xcbf29ce484222325ULL);
    StateHasher a;
    a.add(std::string_view{"a"});
    CHECK(a.value() == 0xaf63dc4c8601ec8cULL);
    StateHasher foobar;
    foobar.add(std::string_view{"foobar"});
    CHECK(foobar.value() == 0x85944171f73967e8ULL);
}

VIPER_TEST("hasher distinguishes signed zeros") {
    StateHasher pos;
    pos.add(0.0);
    StateHasher neg;
    neg.add(-0.0);
    CHECK(pos.value() != neg.value());
}

VIPER_TEST("hasher is constexpr and little-endian") {
    constexpr std::uint64_t h = [] {
        StateHasher s;
        s.add(std::uint32_t{0x01020304U});
        return s.value();
    }();
    StateHasher bytes;
    bytes.add_byte(0x04U);
    bytes.add_byte(0x03U);
    bytes.add_byte(0x02U);
    bytes.add_byte(0x01U);
    CHECK(h == bytes.value());
}
