#include <viper/core/dmath.hpp>
#include <viper/sensors/imaging.hpp>

#include <algorithm>

namespace viper::sensors {

ImagingEvaluation imaging_evaluate(const world::Environment& env, const sim::World& world,
                                   const ImagingParams& p, const world::Kinematics& sensor,
                                   const world::Kinematics& source, const world::Signature& sig,
                                   double seeker_height) {
    ImagingEvaluation ev;
    ev.required = p.sensitivity;
    const sim::Vec3 rel = source.ecef - sensor.ecef;
    const double range = sim::norm(rel);
    if (!(range > 0.0)) {
        return ev;
    }
    ev.range = range;
    const sim::Vec3 dir = rel * (1.0 / range);
    // Measured range from geometry: the target is on the surface, so the
    // vertical drop (seeker_height) over sin(depression) is the slant range.
    const double down_dot = sim::dot(dir, env.down(sensor.ecef));
    ev.measured_range = seeker_height > 0.0 && down_dot > 0.0 ? seeker_height / down_dot : range;

    if (!env.line_of_sight(sensor.ecef, source.ecef)) {
        return ev;
    }
    if (p.min_angle > 0.0 && !(sig.size / range >= p.min_angle)) {
        return ev;
    }
    if (sig.category == world::category::kAir &&
        sim::norm(source.velocity) >= p.imaging_parked_speed) {
        return ev;
    }
    const sim::Vec3 up = env.down(sensor.ecef) * -1.0;
    const double sun_elev =
        core::dm::asin(std::clamp(sim::dot(env.sun_direction(world), up), -1.0, 1.0));
    ev.sun_factor = p.sun_factor.x.empty() ? 1.0 : p.sun_factor(sun_elev);
    const auto kind = static_cast<std::size_t>(env.surface_kind(source.ecef));
    const double background = kind < p.background.size() ? p.background[kind] : 0.0;
    ev.contrast = ev.sun_factor * std::abs(sig.heat - background);
    ev.lockable = ev.contrast >= p.sensitivity;
    return ev;
}

}  // namespace viper::sensors
