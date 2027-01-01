#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/flight/route_check.hpp>
#include <viper/mission/timetable.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/world/components.hpp>

#include <algorithm>

namespace viper::fight {

namespace {

constexpr double kRadPerDeg = 0.017453292519943295;
constexpr double kWingmanRight = 300.0;   // m
constexpr double kWingmanBehind = 150.0;  // m

void spawn_wingmen(sim::World& world, FlightWorld& flying, const Start& start,
                   const mission::Route& route) {
    if (start.wingmen <= 0) {
        return;
    }
    if (!(start.spawn.altitude > 0.0)) {
        VIPER_LOG_WARN("fight", "no wingmen: they cannot take off yet, start in the air for them");
        return;
    }
    const sim::Ecs& ecs = world.ecs();
    const sim::Entity player = ecs.find(flying.session.flight.player());
    const sim::Vec3 from = ecs.get<world::Kinematics>(player).ecef;
    const sim::geo::Geodetic at = sim::geo::to_geodetic(from);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
    const double heading = start.spawn.heading_deg * kRadPerDeg;
    const double north = core::dm::cos(heading);
    const double east = core::dm::sin(heading);
    const sim::Vec3 ahead = ned.north * north + ned.east * east;
    const sim::Vec3 right = ned.east * north - ned.north * east;
    for (int i = 1; i <= std::min(start.wingmen, kMostWingmen); ++i) {
        const sim::geo::Geodetic place = sim::geo::to_geodetic(
            from + (right * kWingmanRight - ahead * kWingmanBehind) * static_cast<double>(i));
        flight::Spawn spawn = start.spawn;  // the height, too: the Earth is flat enough here
        spawn.lat_deg = place.latitude.si() / kRadPerDeg;
        spawn.lon_deg = place.longitude.si() / kRadPerDeg;
        const sim::Entity jet = flying.pilots.spawn(world, spawn);
        ai::Pilots::fly_route(world, flying.session.environment, jet, route,
                              start.steerpoint.value_or(1), kWingmanRight * i);
    }
}

}  // namespace

FlightWorld::FlightWorld(sim::World& world, const std::filesystem::path& data,
                         const sim::Ground* ground, std::span<const flight::StoreWeapon> replace)
    : session(world, data, ground, replace),
      fight(world, session.flight, data),
      pilots(world, session.flight, data) {}

std::vector<std::uint8_t> start_state(const Start& start, const std::filesystem::path& data,
                                      const sim::Ground* ground,
                                      std::span<const flight::StoreWeapon> replace) {
    sim::World world{start.seed};
    FlightWorld flying{world, data, ground, replace};
    flying.session.environment.atmosphere().geoid_undulation = start.geoid_undulation;
    flying.session.flight.populate(world, start.spawn);
    const mission::Route route =
        mission::with_speeds(start.route, flight::seconds_of_day(start.spawn) - start.flown_s);
    (void)flying.fight.populate(world, start.bandit, route, start.steerpoint);
    spawn_wingmen(world, flying, start, route);
    return sim::save_snapshot(world);
}

}  // namespace viper::fight
