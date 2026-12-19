#include <viper/core/dmath.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/sensors/infrared.hpp>
#include <viper/world/aspect.hpp>

#include <algorithm>

namespace viper::sensors {

double ir_signal(const world::Environment& env, const IrParams& p, const world::Kinematics& sensor,
                 const world::Kinematics& source, const world::Signature& sig) {
    const sim::Vec3 d = source.ecef - sensor.ecef;
    const double dist = sim::norm(d);
    if (!(dist > 0.0)) {
        return 0.0;
    }
    // The 1 m floor only keeps the 1/r^2 term finite; the direction and the
    // path length use the real distance.
    const double range = std::max(dist, 1.0);
    if (!env.line_of_sight(sensor.ecef, source.ecef)) {
        return 0.0;
    }
    const sim::Vec3 dir = d / dist;
    const auto w = world::aspect_weights(dir, source.attitude);
    const double emitted = sig.heat * world::blend(sig.heat_aspect, w) + sig.skin_heat;
    static const double sea_level = fm::isa(0.0).density;
    const double mean_density = 0.5 * (env.air(sensor.ecef).density + env.air(source.ecef).density);
    const double path_km = dist * (mean_density / sea_level) / 1000.0;
    const double loss = core::dm::exp(-p.atmosphere_loss * path_km);
    const double through = env.transmission(sensor.ecef, source.ecef, world::Band::Infrared);
    return emitted * loss * through / (range * range);
}

double ir_threshold(const world::Environment& env, const IrParams& p, const sim::Vec3& sensor,
                    const Look& l) {
    sim::Vec3 hit;
    if (!ground_hit(env, sensor, l, kBehindDistance, hit)) {
        return p.sensitivity;
    }
    const auto kind = static_cast<std::size_t>(env.surface_kind(hit));
    return p.sensitivity * (kind < p.ground_clutter.size() ? p.ground_clutter[kind] : 1.0);
}

double ir_sun(const world::Environment& env, const sim::World& world, const IrParams& p,
              const sim::Vec3& axis) {
    const double n = sim::norm(axis);
    if (!(n > 0.0)) {
        return 0.0;
    }
    const double c = std::clamp(sim::dot(axis / n, env.sun_direction(world)), -1.0, 1.0);
    return core::dm::acos(c) <= p.sun_half_angle ? p.sun_strength : 0.0;
}

}  // namespace viper::sensors
