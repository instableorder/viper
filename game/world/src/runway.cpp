#include <viper/core/dmath.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>
#include <viper/world/runway.hpp>

namespace viper::world {

RunwayLine::RunwayLine(const Runway& runway) noexcept {
    const sim::Angle latitude = sim::degrees(runway.lat_deg);
    const sim::Angle longitude = sim::degrees(runway.lon_deg);
    begin = sim::geo::to_ecef({latitude, longitude, sim::metres(0.0)});
    const sim::Vec3 end = sim::geo::to_ecef(
        {sim::degrees(runway.end_lat_deg), sim::degrees(runway.end_lon_deg), sim::metres(0.0)});
    const sim::geo::NedFrame ned = sim::geo::ned_frame(latitude, longitude);
    const double north = sim::dot(end - begin, ned.north);
    const double east = sim::dot(end - begin, ned.east);
    heading = core::dm::atan2(east, north);
    along = ned.north * core::dm::cos(heading) + ned.east * core::dm::sin(heading);
    right = ned.east * core::dm::cos(heading) - ned.north * core::dm::sin(heading);
    length = sim::norm(end - begin);
}

OnRunway RunwayLine::where(const sim::Vec3& ecef) const noexcept {
    return {sim::dot(ecef - begin, along), sim::dot(ecef - begin, right)};
}

sim::Vec3 RunwayLine::ecef_of(const OnRunway& at) const noexcept {
    return begin + along * at.along + right * at.across;
}

const Runway* runway_of(const sim::Ecs& ecs) noexcept {
    const Runway* found = nullptr;
    ecs.each<Runway>([&found](sim::Entity, const Runway& runway) { found = &runway; });
    return found;
}

}  // namespace viper::world
