#include <viper/core/dmath.hpp>
#include <viper/sensors/geometry.hpp>

#include <algorithm>

namespace viper::sensors {

Look look(const world::Kinematics& sensor, const sim::Vec3& axis_ecef,
          const world::Kinematics& source) {
    Look l;
    const double axis_norm = sim::norm(axis_ecef);
    const sim::Vec3 axis = axis_norm > 0.0 ? axis_ecef / axis_norm : sim::Vec3{1.0, 0.0, 0.0};
    const sim::Vec3 d = source.ecef - sensor.ecef;
    l.range = sim::norm(d);
    if (!(l.range > 0.0)) {
        l.direction = axis;
        return l;
    }
    l.direction = d / l.range;
    const sim::Vec3 rel_v = source.velocity - sensor.velocity;
    const double radial = sim::dot(rel_v, l.direction);
    l.closing = -radial;
    l.los_rate = (rel_v - l.direction * radial) / l.range;
    l.off_boresight = core::dm::acos(std::clamp(sim::dot(l.direction, axis), -1.0, 1.0));
    return l;
}

bool ground_hit(const world::Environment& env, const sim::Vec3& sensor, const Look& l,
                double beyond, sim::Vec3& hit) {
    const sim::Vec3 source = sensor + l.direction * l.range;
    const sim::Vec3 end = source + l.direction * beyond;
    if (env.line_of_sight(source, end)) {
        return false;
    }
    // Bisect between the source (clear, or already in the ground) and the end.
    double lo = 0.0;
    double hi = 1.0;
    for (int i = 0; i < 24; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (env.line_of_sight(source, source + (end - source) * mid)) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    hit = source + (end - source) * hi;
    return true;
}

bool ground_behind(const world::Environment& env, const sim::Vec3& sensor, const Look& l,
                   double beyond) {
    sim::Vec3 hit;
    return ground_hit(env, sensor, l, beyond, hit);
}

double radial_ground_speed(const world::Kinematics& source, const sim::Vec3& look_dir) {
    return sim::dot(source.velocity, look_dir);
}

}  // namespace viper::sensors
