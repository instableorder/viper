#include <viper/core/dmath.hpp>
#include <viper/mission/steering.hpp>
#include <viper/mission/timetable.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace viper::mission {

namespace {

constexpr double kDegrees = 180.0 / std::numbers::pi;
constexpr double kMile = 1'852.0;  // m
constexpr double kStanding = 1.0;  // m/s; slower than this there is no track

}  // namespace

Steering steer_to(const Steerpoint& to, const Motion& jet) noexcept {
    const sim::geo::Geodetic here = sim::geo::to_geodetic(jet.ecef);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(here.latitude, here.longitude);
    const auto direction = [&ned](const sim::Vec3& v) {
        return core::dm::atan2(sim::dot(v, ned.east), sim::dot(v, ned.north)) * kDegrees;
    };
    Steerpoint from;
    from.lat_deg = sim::to_degrees(here.latitude);
    from.lon_deg = sim::to_degrees(here.longitude);
    const Way way = way_between(from, to);

    const double heading = direction(sim::rotate(jet.attitude, {1.0, 0.0, 0.0}));
    const double speed =
        std::hypot(sim::dot(jet.velocity, ned.north), sim::dot(jet.velocity, ned.east));
    const double track = speed > kStanding ? direction(jet.velocity) : heading;
    const double bank =
        core::dm::atan2(sim::dot(sim::rotate(jet.attitude, {0.0, 1.0, 0.0}), ned.down),
                        sim::dot(sim::rotate(jet.attitude, {0.0, 0.0, 1.0}), ned.down)) *
        kDegrees;
    const double wanted = std::clamp(kBankPerDegree * std::remainder(way.course_deg - track, 360.0),
                                     -kSteepestBank, kSteepestBank);
    const double sea = here.height.si() - jet.altitude;  // above the ellipsoid
    return {
        .course_deg = way.course_deg,
        .distance_nm = way.distance_nm,
        .time_s = way.distance_nm * kMile / std::max(speed, kStanding),
        .off_nose_deg = std::remainder(way.course_deg - heading, 360.0),
        .roll_deg = wanted - bank,
        .ecef = sim::geo::to_ecef({sim::degrees(to.lat_deg), sim::degrees(to.lon_deg),
                                   sim::metres(sea) + sim::feet(to.altitude_ft)}),
    };
}

}  // namespace viper::mission
