#include <viper/sim/geo.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

namespace viper::world {

fm::Air Environment::air(const sim::Vec3& ecef) const {
    const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
    return fm::isa(g.height.si() - atm_.geoid_undulation, atm_.delta_temperature);
}

sim::Vec3 Environment::wind_ecef(const sim::Vec3& ecef) const {
    const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
    const sim::geo::NedFrame f = sim::geo::ned_frame(g.latitude, g.longitude);
    return f.north * atm_.wind_ned.x + f.east * atm_.wind_ned.y + f.down * atm_.wind_ned.z;
}

sim::Vec3 Environment::down(const sim::Vec3& ecef) const {
    const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
    return sim::geo::ned_frame(g.latitude, g.longitude).down;
}

double Environment::height_above_ground(const sim::Vec3& ecef) const {
    sim::Vec3 up;
    return ground().height_above(ecef, up);
}

sim::Vec3 Environment::sun_direction(const sim::World& world) const {
    double epoch = 0.0;
    world.ecs().each_chunk<Clock>([&](std::uint32_t n, const sim::Entity*, const Clock* rows) {
        if (n > 0) {
            epoch = rows[0].epoch_days;
        }
    });
    return sim::sun_direction_ecef(sim_days(epoch, world.tick()));
}

double Environment::transmission(const sim::Vec3& /*a*/, const sim::Vec3& /*b*/,
                                 Band /*band*/) const {
    return 1.0;
}

}  // namespace viper::world
