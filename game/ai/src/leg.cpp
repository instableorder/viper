#include <viper/ai/leg.hpp>
#include <viper/core/dmath.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cmath>

namespace viper::ai {

namespace dm = core::dm;

namespace {

constexpr double kRadius = 6.371e6;  // m, near enough to turn an angle into a distance
constexpr double kNothing = 1e-7;    // rad, two feet: too short for a direction
// Of half a turn; a turn back has no lead that would end on the next leg.
constexpr double kMostHalf = 1.3;  // rad

// From the middle of the Earth, unit, of a place at sea level.
sim::Vec3 direction_of(double latitude, double longitude) {
    return sim::normalized(
        sim::geo::to_ecef({sim::radians(latitude), sim::radians(longitude), sim::metres(0.0)}));
}

double course_at(const sim::Vec3& place, const sim::Vec3& pole) {
    const sim::Vec3 ahead = sim::cross(pole, place);
    const sim::Vec3 east = sim::normalized(sim::cross({0.0, 0.0, 1.0}, place));
    const sim::Vec3 north = sim::cross(place, east);
    return dm::atan2(sim::dot(ahead, east), sim::dot(ahead, north));
}

}  // namespace

OnLeg on_leg(const sim::Vec3& ecef, const Place& from, const Place& to) noexcept {
    constexpr double kRadPerDeg = 0.017453292519943295;
    const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
    const sim::Vec3 here = direction_of(g.latitude.si(), g.longitude.si());
    const sim::Vec3 begin = direction_of(from.lat_deg * kRadPerDeg, from.lon_deg * kRadPerDeg);
    const sim::Vec3 end = direction_of(to.lat_deg * kRadPerDeg, to.lon_deg * kRadPerDeg);
    const sim::Vec3 left = sim::cross(begin, end);
    if (sim::norm(left) < kNothing) {
        return {.left = -kRadius, .length = 1.0};  // flown already
    }
    const sim::Vec3 pole = sim::normalized(left);
    const double away = sim::dot(here, pole);
    const sim::Vec3 abeam = sim::normalized(here - pole * away);
    const auto along = [&pole](const sim::Vec3& a, const sim::Vec3& b) {
        return kRadius * dm::atan2(sim::dot(sim::cross(a, b), pole), sim::dot(a, b));
    };
    return {.course = course_at(abeam, pole),
            .end_course = course_at(end, pole),
            .across = -kRadius * dm::asin(away),
            .left = along(abeam, end),
            .length = along(begin, end)};
}

double turn_lead(double angle, double radius, double cut) noexcept {
    const double half = std::min(std::abs(angle) / 2.0, kMostHalf);
    const double onto = radius * dm::tan(half);
    const double close = std::sqrt(2.0 * radius * cut + cut * cut);
    return std::min(onto, close);
}

}  // namespace viper::ai
