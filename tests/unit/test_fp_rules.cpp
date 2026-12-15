// Runtime checks that the floating-point rules of DR-02 are in force in the
// binary that CI actually runs, not just on the command line.
#include "test_harness.hpp"

#include <viper/core/fp_guard.hpp>

#include <cmath>
#include <limits>

namespace {

// volatile stops constant folding, so the expression is evaluated at run time
// with whatever contraction the compiler flags allow.
volatile double g_a = 1.0 + 0x1p-27;
volatile double g_b = 1.0 - 0x1p-27;
volatile double g_c = -1.0;

volatile double g_nan_source = 0.0;

}  // namespace

VIPER_TEST("multiply-add is not contracted into an FMA") {
    const double a = g_a;
    const double b = g_b;
    const double c = g_c;
    // a*b = 1 - 2^-54 exactly. Rounded to double that is 1.0, so the unfused
    // result is 0. A fused multiply-add keeps the exact product: -2^-54.
    const double unfused = a * b + c;
    CHECK(unfused == 0.0);
    CHECK(std::fma(a, b, c) == -0x1p-54);
}

VIPER_TEST("NaN and infinity behave per IEEE 754 (no finite-math)") {
    const double zero = g_nan_source;
    const double nan = zero / zero;
    CHECK(nan != nan);
    CHECK(std::isnan(nan));
    const double inf = 1.0 / zero;
    CHECK(std::isinf(inf));
}

VIPER_TEST("addition is not reassociated") {
    volatile double big = 1e16;
    volatile double small = 1.0;
    const double x = big;
    const double y = small;
    // (x + y) - x == 0 in IEEE double (1 is below half an ulp of 1e16 = 2).
    // A reassociating compiler may simplify this to y == 1.
    CHECK((x + y) - x == 0.0);
}

VIPER_TEST("signed zero is preserved") {
    volatile double z = 0.0;
    const double neg = -static_cast<double>(z);
    CHECK(std::signbit(neg));
}
