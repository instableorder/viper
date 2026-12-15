// In-repo math (DR-02), units and WGS-84 coordinates (DR-03).
#include "test_harness.hpp"

#include <viper/core/dmath.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>
#include <viper/sim/vec.hpp>

#include <bit>
#include <cmath>
#include <cstdint>

namespace dm = viper::core::dm;
namespace geo = viper::sim::geo;
using viper::sim::Vec3;

namespace {

// Distance in units in the last place between two finite doubles of equal sign.
std::uint64_t ulp_distance(double a, double b) {
    if (a == b) {
        return 0;
    }
    if (std::signbit(a) != std::signbit(b)) {
        return ~0ULL;
    }
    const auto ia = std::bit_cast<std::int64_t>(a);
    const auto ib = std::bit_cast<std::int64_t>(b);
    return static_cast<std::uint64_t>(ia > ib ? ia - ib : ib - ia);
}

}  // namespace

VIPER_TEST("dmath: sin and cos within 4 ulp of libm, atan2 within 8, exp/log close") {
    std::uint64_t worst_sin = 0;
    std::uint64_t worst_cos = 0;
    std::uint64_t worst_atan2 = 0;
    double worst_exp_rel = 0.0;
    double worst_log_abs = 0.0;
    for (int i = -2000; i <= 2000; ++i) {
        const double x = static_cast<double>(i) * 0.01237 + 0.3;  // -24.4 .. 25.0 rad
        const double s = dm::sin(x);
        const double c = dm::cos(x);
        if (std::fabs(std::sin(x)) > 1e-3) {
            const auto d = ulp_distance(s, std::sin(x));
            worst_sin = d > worst_sin ? d : worst_sin;
        }
        if (std::fabs(std::cos(x)) > 1e-3) {
            const auto d = ulp_distance(c, std::cos(x));
            worst_cos = d > worst_cos ? d : worst_cos;
        }
        const double y = static_cast<double>(i) * 0.731 + 0.1;
        const double xx = static_cast<double>((i * 37) % 997) - 498.5;
        const auto da = ulp_distance(dm::atan2(y, xx), std::atan2(y, xx));
        worst_atan2 = da > worst_atan2 ? da : worst_atan2;
        const double e = static_cast<double>(i) * 0.01;
        const double rel = std::fabs(dm::exp(e) - std::exp(e)) / std::exp(e);
        worst_exp_rel = rel > worst_exp_rel ? rel : worst_exp_rel;
        const double lx = std::exp(e);
        const double la = std::fabs(dm::log(lx) - std::log(lx));
        worst_log_abs = la > worst_log_abs ? la : worst_log_abs;
    }
    CHECK(worst_sin <= 4U);
    CHECK(worst_cos <= 4U);
    CHECK(worst_atan2 <= 8U);
    CHECK(worst_exp_rel < 1e-15);
    CHECK(worst_log_abs < 1e-15);
}

VIPER_TEST("dmath: wrap_pi maps into (-pi, pi]") {
    CHECK(dm::wrap_pi(0.0) == 0.0);
    CHECK(dm::wrap_pi(dm::kPi) == dm::kPi);
    CHECK(std::fabs(dm::wrap_pi(-dm::kPi) - dm::kPi) < 1e-15);
    CHECK(std::fabs(dm::wrap_pi(3.0 * dm::kPi) - dm::kPi) < 1e-12);
    CHECK(std::fabs(dm::wrap_pi(1000.0) - std::remainder(1000.0, 2.0 * dm::kPi)) < 1e-12);
}

VIPER_TEST("units: conversions at the edges are exact definitions") {
    using namespace viper::sim;
    CHECK(feet(1.0).si() == 0.3048);
    CHECK(nautical_miles(1.0).si() == 1852.0);
    CHECK(std::fabs(to_knots(metres_per_second(1852.0 / 3600.0)) - 1.0) < 1e-15);
    CHECK(std::fabs(to_degrees(degrees(30.0)) - 30.0) < 1e-13);
    CHECK(std::fabs(to_feet(feet(1869.0)) - 1869.0) < 1e-12);
    const Length a = metres(3.0) + feet(10.0);
    CHECK(std::fabs(a.si() - 6.048) < 1e-15);
    CHECK(metres(2.0) < metres(3.0));
}

VIPER_TEST("geo: geodetic to ECEF and back at Nellis, the poles and in orbit") {
    using namespace viper::sim;
    const geo::Geodetic points[] = {
        {degrees(36.2361), degrees(-115.0342), feet(1869.0)},  // Nellis AFB
        {degrees(0.0), degrees(0.0), metres(0.0)},
        {degrees(89.9999), degrees(45.0), metres(10000.0)},
        {degrees(-89.9999), degrees(-120.0), metres(100.0)},
        {degrees(-33.9), degrees(151.2), metres(400000.0)},
    };
    for (const geo::Geodetic& g : points) {
        const Vec3 p = geo::to_ecef(g);
        const geo::Geodetic back = geo::to_geodetic(p);
        const Vec3 p2 = geo::to_ecef(back);
        CHECK(norm(p2 - p) < 1e-6);  // sub-micrometre round trip
        CHECK(std::fabs(back.height.si() - g.height.si()) < 1e-6);
    }
    // Equator, prime meridian: x = a.
    const Vec3 e = geo::to_ecef({degrees(0.0), degrees(0.0), metres(0.0)});
    CHECK(std::fabs(e.x - geo::kSemiMajor) < 1e-9);
    // North pole: z = b.
    const Vec3 n = geo::to_ecef({degrees(90.0), degrees(0.0), metres(0.0)});
    CHECK(std::fabs(n.z - geo::kSemiMinor) < 1e-6);
}

VIPER_TEST("geo: NED frame is orthonormal and down points into the Earth") {
    using namespace viper::sim;
    const geo::NedFrame f = geo::ned_frame(degrees(36.2361), degrees(-115.0342));
    CHECK(std::fabs(dot(f.north, f.east)) < 1e-15);
    CHECK(std::fabs(dot(f.north, f.down)) < 1e-15);
    CHECK(std::fabs(norm(f.down) - 1.0) < 1e-15);
    CHECK(norm(cross(f.north, f.east) - f.down) < 1e-15);
    const Vec3 p = geo::to_ecef({degrees(36.2361), degrees(-115.0342), metres(0.0)});
    CHECK(dot(f.down, p) < 0.0);
}

VIPER_TEST("geo: normal gravity is about 9.780 at the equator and 9.832 at the poles") {
    using namespace viper::sim;
    const Vec3 eq = geo::to_ecef({degrees(0.0), degrees(0.0), metres(0.0)});
    const Vec3 pole = geo::to_ecef({degrees(90.0), degrees(0.0), metres(0.0)});
    const double g_eq = norm(geo::gravity_ecef(eq));
    const double g_pole = norm(geo::gravity_ecef(pole));
    // WGS-84 normal gravity: 9.7803253 at the equator, 9.8321849 at the poles.
    // J2-only gravity lands within a few mm/s^2.
    CHECK(std::fabs(g_eq - 9.7803253) < 0.005);
    CHECK(std::fabs(g_pole - 9.8321849) < 0.005);
}

VIPER_TEST("vec: quaternion rotation matches the axis-angle definition") {
    using namespace viper::sim;
    // 90 degrees about z: x -> y.
    const double h = dm::sin(dm::kQuarterPi);
    const Quat q{dm::cos(dm::kQuarterPi), 0.0, 0.0, h};
    const Vec3 r = rotate(q, {1.0, 0.0, 0.0});
    CHECK(std::fabs(r.x) < 1e-15);
    CHECK(std::fabs(r.y - 1.0) < 1e-15);
    const Vec3 back = rotate(conjugate(q), r);
    CHECK(norm(back - Vec3{1.0, 0.0, 0.0}) < 1e-15);
    const Quat q2 = q * q;  // 180 degrees
    CHECK(norm(rotate(q2, {1.0, 0.0, 0.0}) - Vec3{-1.0, 0.0, 0.0}) < 1e-15);
}
