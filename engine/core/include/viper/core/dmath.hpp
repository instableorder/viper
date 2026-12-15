// In-repo sin/cos/atan2 (DR-02): built only from +, -, *, /, sqrt and floor,
// which IEEE 754 specifies exactly, so results do not depend on the libm in use.
// Accuracy target: a few ulp over |x| < 1e5 rad. Not a general libm replacement.
#pragma once
#include <cmath>
#include <cstdint>

namespace spike::dm {

inline constexpr double kPi = 3.14159265358979311600e+00;
inline constexpr double kHalfPi = 1.57079632679489655800e+00;
inline constexpr double kQuarterPi = 7.85398163397448278999e-01;
inline constexpr double kTwoOverPi = 6.36619772367581382433e-01;
// pi/2 split into three parts whose leading part has trailing zero bits,
// so k * part is exact for |k| < 2^20 (Cody-Waite reduction).
inline constexpr double kPio2_1 = 1.57079632673412561417e+00;
inline constexpr double kPio2_2 = 6.07710050630396597660e-11;
inline constexpr double kPio2_3 = 2.02226624871116645580e-21;

namespace detail {
constexpr double invFact(int n) {
    double f = 1.0;
    for (int i = 2; i <= n; ++i) f *= double(i);  // exact up to 18!
    return 1.0 / f;
}
// Taylor series on |r| <= pi/4 (+ small slack); truncation error < 1e-16.
inline double sinPoly(double r) {
    double z = r * r;
    double p = invFact(17);
    p = p * z - invFact(15);
    p = p * z + invFact(13);
    p = p * z - invFact(11);
    p = p * z + invFact(9);
    p = p * z - invFact(7);
    p = p * z + invFact(5);
    p = p * z - invFact(3);
    return r + r * (z * p);
}
inline double cosPoly(double r) {
    double z = r * r;
    double p = invFact(18);
    p = p * z - invFact(16);
    p = p * z + invFact(14);
    p = p * z - invFact(12);
    p = p * z + invFact(10);
    p = p * z - invFact(8);
    p = p * z + invFact(6);
    p = p * z - invFact(4);
    p = p * z + invFact(2);
    // 1 - z/2 + z^2(...) : p currently holds 1/2 - z/24 + ...; cos = 1 - z*p
    return 1.0 - z * p;
}
// Reduce x to r in [-pi/4, pi/4], quadrant q = k mod 4.
inline double reduce(double x, int& q) {
    double k = std::floor(x * kTwoOverPi + 0.5);
    double r = ((x - k * kPio2_1) - k * kPio2_2) - k * kPio2_3;
    auto ki = static_cast<std::int64_t>(k);
    q = static_cast<int>(ki & 3);
    return r;
}
}  // namespace detail

inline double sin(double x) {
    int q;
    double r = detail::reduce(x, q);
    switch (q) {
        case 0: return detail::sinPoly(r);
        case 1: return detail::cosPoly(r);
        case 2: return -detail::sinPoly(r);
        default: return -detail::cosPoly(r);
    }
}
inline double cos(double x) {
    int q;
    double r = detail::reduce(x, q);
    switch (q) {
        case 0: return detail::cosPoly(r);
        case 1: return -detail::sinPoly(r);
        case 2: return -detail::cosPoly(r);
        default: return detail::sinPoly(r);
    }
}

// atan for t in [0, 1]: reduce past tan(pi/8), then two argument halvings
// atan(t) = 2 atan(t / (1 + sqrt(1 + t^2))), then a short Taylor series.
inline double atanUnit(double t) {
    constexpr double kTanPi8 = 4.14213562373095145475e-01;
    double base = 0.0;
    if (t > kTanPi8) {
        t = (t - 1.0) / (t + 1.0);
        base = kQuarterPi;
    }
    t = t / (1.0 + std::sqrt(1.0 + t * t));
    t = t / (1.0 + std::sqrt(1.0 + t * t));
    double z = t * t;  // |t| <= 0.0985
    double p = 1.0 / 17.0;
    p = 1.0 / 15.0 - z * p;
    p = 1.0 / 13.0 - z * p;
    p = 1.0 / 11.0 - z * p;
    p = 1.0 / 9.0 - z * p;
    p = 1.0 / 7.0 - z * p;
    p = 1.0 / 5.0 - z * p;
    p = 1.0 / 3.0 - z * p;
    double a = t - t * z * p;
    return base + 4.0 * a;
}

inline double atan2(double y, double x) {
    if (x == 0.0 && y == 0.0) return 0.0;
    double ax = x < 0 ? -x : x, ay = y < 0 ? -y : y;
    double a = (ay <= ax) ? atanUnit(ay / ax) : kHalfPi - atanUnit(ax / ay);
    if (x < 0) a = kPi - a;
    return y < 0 ? -a : a;
}

// Wrap to (-pi, pi] with exact-arithmetic-only operations.
inline double wrapPi(double a) {
    constexpr double kTwoPi = 2.0 * kPi;
    if (a > kPi || a <= -kPi) a -= kTwoPi * std::floor((a + kPi) / kTwoPi);
    if (a <= -kPi) a += kTwoPi;
    return a;
}

// exp/log from + - * / and exact scaling (ldexp/frexp), for ISA and similar.
inline constexpr double kLn2Hi = 6.93147180369123816490e-01;
inline constexpr double kLn2Lo = 1.90821492927058770002e-10;
inline double exp(double x) {
    if (x > 709.0) return HUGE_VAL;
    if (x < -745.0) return 0.0;
    double k = std::floor(x * 1.44269504088896338700e+00 + 0.5);
    double r = (x - k * kLn2Hi) - k * kLn2Lo;  // |r| <= 0.35
    double p = 1.0 / 6227020800.0;            // 1/13!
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
    if (!(x > 0.0)) return x == 0.0 ? -HUGE_VAL : NAN;
    int e;
    double m = std::frexp(x, &e);  // m in [0.5, 1)
    if (m < 7.07106781186547524401e-01) { m *= 2.0; --e; }
    double s = (m - 1.0) / (m + 1.0), z = s * s;  // |s| <= 0.1716
    double p = 1.0 / 25.0;
    for (int d = 23; d >= 3; d -= 2) p = p * z + 1.0 / double(d);
    double lm = 2.0 * s + 2.0 * s * z * p;
    return (double(e) * kLn2Hi + lm) + double(e) * kLn2Lo;
}
inline double pow(double b, double ex) { return exp(ex * log(b)); }  // b > 0 only
inline double asin(double x) { return atan2(x, std::sqrt((1.0 - x) * (1.0 + x))); }

}  // namespace spike::dm
