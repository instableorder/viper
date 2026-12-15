// In-repo elementary functions (DR-02).
//
// Built only from +, -, *, /, sqrt, floor and exact power-of-two scaling,
// which IEEE 754 specifies exactly, so results do not depend on the platform
// libm (glibc and the Microsoft runtime differ). From the Phase 0b spike
// (common/dmath.hpp): sin/cos within 2 ulp and atan2 within 6 ulp of glibc.
//
// Trig is accurate for |x| below about 1e6 rad (Cody-Waite reduction with a
// three-part pi/2). Wrap angles with wrap_pi before calling, as DR-02 says.
// Sim code must use these instead of std::sin, std::cos, std::atan2, std::exp,
// std::log and std::pow. std::sqrt and std::floor are exact and allowed.
#pragma once

#include <viper/core/fp_guard.hpp>

#include <cmath>
#include <cstdint>
#include <limits>

namespace viper::core::dm {

inline constexpr double kPi = 3.14159265358979311600e+00;
inline constexpr double kTwoPi = 2.0 * kPi;
inline constexpr double kHalfPi = 1.57079632679489655800e+00;
inline constexpr double kQuarterPi = 7.85398163397448278999e-01;
inline constexpr double kTwoOverPi = 6.36619772367581382433e-01;

namespace detail {

// pi/2 split into three parts whose leading part has trailing zero bits, so
// k * part is exact for |k| < 2^20 (Cody-Waite reduction).
inline constexpr double kPio2_1 = 1.57079632673412561417e+00;
inline constexpr double kPio2_2 = 6.07710050630396597660e-11;
inline constexpr double kPio2_3 = 2.02226624871116645580e-21;

constexpr double inv_fact(int n) {
    double f = 1.0;
    for (int i = 2; i <= n; ++i) {
        f *= static_cast<double>(i);  // exact up to 18!
    }
    return 1.0 / f;
}

// Taylor series on |r| <= pi/4 (plus a little slack); truncation error < 1e-16.
inline double sin_poly(double r) {
    const double z = r * r;
    double p = inv_fact(17);
    p = p * z - inv_fact(15);
    p = p * z + inv_fact(13);
    p = p * z - inv_fact(11);
    p = p * z + inv_fact(9);
    p = p * z - inv_fact(7);
    p = p * z + inv_fact(5);
    p = p * z - inv_fact(3);
    return r + r * (z * p);
}

inline double cos_poly(double r) {
    const double z = r * r;
    double p = inv_fact(18);
    p = p * z - inv_fact(16);
    p = p * z + inv_fact(14);
    p = p * z - inv_fact(12);
    p = p * z + inv_fact(10);
    p = p * z - inv_fact(8);
    p = p * z + inv_fact(6);
    p = p * z - inv_fact(4);
    p = p * z + inv_fact(2);
    // p holds 1/2 - z/24 + ...; cos = 1 - z * p.
    return 1.0 - z * p;
}

// Reduce x to r in [-pi/4, pi/4]; the quadrant is k mod 4.
inline double reduce(double x, int& quadrant) {
    const double k = std::floor(x * kTwoOverPi + 0.5);
    const double r = ((x - k * kPio2_1) - k * kPio2_2) - k * kPio2_3;
    const auto ki = static_cast<std::int64_t>(k);
    quadrant = static_cast<int>(ki & 3);
    return r;
}

// atan for t in [0, 1]: reduce past tan(pi/8), then two argument halvings
// atan(t) = 2 atan(t / (1 + sqrt(1 + t^2))), then a short Taylor series.
inline double atan_unit(double t) {
    constexpr double kTanPi8 = 4.14213562373095145475e-01;
    double base = 0.0;
    if (t > kTanPi8) {
        t = (t - 1.0) / (t + 1.0);
        base = kQuarterPi;
    }
    t = t / (1.0 + std::sqrt(1.0 + t * t));
    t = t / (1.0 + std::sqrt(1.0 + t * t));
    const double z = t * t;  // |t| <= 0.0985
    double p = 1.0 / 17.0;
    p = 1.0 / 15.0 - z * p;
    p = 1.0 / 13.0 - z * p;
    p = 1.0 / 11.0 - z * p;
    p = 1.0 / 9.0 - z * p;
    p = 1.0 / 7.0 - z * p;
    p = 1.0 / 5.0 - z * p;
    p = 1.0 / 3.0 - z * p;
    const double a = t - t * z * p;
    return base + 4.0 * a;
}

inline constexpr double kLn2Hi = 6.93147180369123816490e-01;
inline constexpr double kLn2Lo = 1.90821492927058770002e-10;

}  // namespace detail

inline double sin(double x) {
    int q = 0;
    const double r = detail::reduce(x, q);
    switch (q) {
        case 0: return detail::sin_poly(r);
        case 1: return detail::cos_poly(r);
        case 2: return -detail::sin_poly(r);
        default: return -detail::cos_poly(r);
    }
}

inline double cos(double x) {
    int q = 0;
    const double r = detail::reduce(x, q);
    switch (q) {
        case 0: return detail::cos_poly(r);
        case 1: return -detail::sin_poly(r);
        case 2: return -detail::cos_poly(r);
        default: return detail::sin_poly(r);
    }
}

inline double tan(double x) {
    return sin(x) / cos(x);
}

inline double atan2(double y, double x) {
    if (x == 0.0 && y == 0.0) {
        return 0.0;
    }
    const double ax = x < 0.0 ? -x : x;
    const double ay = y < 0.0 ? -y : y;
    double a = (ay <= ax) ? detail::atan_unit(ay / ax) : kHalfPi - detail::atan_unit(ax / ay);
    if (x < 0.0) {
        a = kPi - a;
    }
    return y < 0.0 ? -a : a;
}

inline double atan(double x) {
    return atan2(x, 1.0);
}

inline double asin(double x) {
    return atan2(x, std::sqrt((1.0 - x) * (1.0 + x)));
}

inline double acos(double x) {
    return atan2(std::sqrt((1.0 - x) * (1.0 + x)), x);
}

// Wrap to (-pi, pi] with exact-arithmetic-only operations.
inline double wrap_pi(double a) {
    if (a > kPi || a <= -kPi) {
        a -= kTwoPi * std::floor((a + kPi) / kTwoPi);
    }
    if (a <= -kPi) {
        a += kTwoPi;
    }
    return a;
}

inline double exp(double x) {
    if (x > 709.0) {
        return std::numeric_limits<double>::infinity();
    }
    if (x < -745.0) {
        return 0.0;
    }
    const double k = std::floor(x * 1.44269504088896338700e+00 + 0.5);
    const double r = (x - k * detail::kLn2Hi) - k * detail::kLn2Lo;  // |r| <= 0.35
    double p = 1.0 / 6227020800.0;                                   // 1/13!
    p = p * r + 1.0 / 479001600.0;
    p = p * r + 1.0 / 39916800.0;
    p = p * r + 1.0 / 3628800.0;
    p = p * r + 1.0 / 362880.0;
    p = p * r + 1.0 / 40320.0;
    p = p * r + 1.0 / 5040.0;
    p = p * r + 1.0 / 720.0;
    p = p * r + 1.0 / 120.0;
    p = p * r + 1.0 / 24.0;
    p = p * r + 1.0 / 6.0;
    p = p * r + 0.5;
    p = p * r + 1.0;
    p = p * r + 1.0;
    return std::ldexp(p, static_cast<int>(k));
}

inline double log(double x) {
    if (!(x > 0.0)) {
        return x == 0.0 ? -std::numeric_limits<double>::infinity()
                        : std::numeric_limits<double>::quiet_NaN();
    }
    int e = 0;
    double m = std::frexp(x, &e);  // m in [0.5, 1)
    if (m < 7.07106781186547524401e-01) {
        m *= 2.0;
        --e;
    }
    const double s = (m - 1.0) / (m + 1.0);  // |s| <= 0.1716
    const double z = s * s;
    double p = 1.0 / 25.0;
    for (int d = 23; d >= 3; d -= 2) {
        p = p * z + 1.0 / static_cast<double>(d);
    }
    const double lm = 2.0 * s + 2.0 * s * z * p;
    const double de = static_cast<double>(e);
    return (de * detail::kLn2Hi + lm) + de * detail::kLn2Lo;
}

// b > 0 only (the uses in the sim are air-data and engine-deck powers).
inline double pow(double b, double ex) {
    return exp(ex * log(b));
}

}  // namespace viper::core::dm
