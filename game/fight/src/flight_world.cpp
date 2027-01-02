#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/flight/route_check.hpp>
#include <viper/mission/timetable.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <array>
#include <cstddef>

namespace viper::fight {

namespace {

constexpr double kRadPerDeg = 0.017453292519943295;

// Behind the player on the runway: 2 on the left, 3 on the right, 4 behind 3.
constexpr std::array<ai::Slot, kMostWingmen> kLineUp{
    {{.back = 40.0, .right = -15.0}, {.back = 40.0, .right = 15.0}, {.back = 80.0, .right = 15.0}}};

void spawn_wingmen(sim::World& world, FlightWorld& flying, const Start& start,
                   const mission::Route& route, const std::filesystem::path& data) {
    if (start.wingmen <= 0) {
        return;
    }
    world.ecs().get<world::Runway>(world.ecs().create<world::Runway>()) = start.runway;
    const bool on_ground = !(start.spawn.altitude > 0.0);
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
    const ai::Formation formation = ai::load_formation(data / "ai" / "formations.csv", "wedge");
    std::array<sim::SimId, ai::kMostInFlight> flight{flying.session.flight.player()};
    for (int number = 2; number <= 1 + std::min(start.wingmen, kMostWingmen); ++number) {
        const ai::Slot from_lead = ai::from_first(formation, number);
        const ai::Slot& beside =
            on_ground ? kLineUp[static_cast<std::size_t>(number - 2)] : from_lead;
        const sim::geo::Geodetic place =
            sim::geo::to_geodetic(from + right * beside.right - ahead * beside.back);
        flight::Spawn spawn = start.spawn;
        spawn.lat_deg = place.latitude.si() / kRadPerDeg;
        spawn.lon_deg = place.longitude.si() / kRadPerDeg;
        spawn.altitude -= beside.below;
        const sim::Entity jet = flying.pilots.spawn(world, spawn);
        ai::Pilots::give_route(world, jet, route, start.steerpoint.value_or(on_ground ? 2 : 1));
        const ai::Member& member = formation[static_cast<std::size_t>(number - 2)];
        flying.pilots.follow(world, jet, flight[static_cast<std::size_t>(member.follows - 1)],
                             member.slot, number);
        flight[static_cast<std::size_t>(number - 1)] = ecs.sim_id(jet);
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
    spawn_wingmen(world, flying, start, route, data);
    return sim::save_snapshot(world);
}

}  // namespace viper::fight
