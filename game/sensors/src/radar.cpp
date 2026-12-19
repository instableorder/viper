#include <viper/core/dmath.hpp>
#include <viper/sensors/radar.hpp>

#include <algorithm>
#include <cmath>

namespace viper::sensors {

double radar_range(const RadarParams& p, double rcs) {
    if (!(rcs > 0.0) || !(p.reference_rcs > 0.0)) {
        return 0.0;
    }
    return p.reference_range * std::sqrt(std::sqrt(rcs / p.reference_rcs));
}

bool bistatic_seen(const world::Environment& env, const RadarParams& p,
                   const sim::Vec3& illuminator, double illum_power, double rcs,
                   const sim::Vec3& target, const sim::Vec3& receiver) {
    if (!(rcs > 0.0) || !(illum_power > 0.0) || !(p.reference_rcs > 0.0)) {
        return false;
    }
    if (!env.line_of_sight(illuminator, target) || !env.line_of_sight(target, receiver)) {
        return false;
    }
    const double r_it = sim::norm(target - illuminator);
    const double r_tr = sim::norm(receiver - target);
    const double r4 = p.reference_range * p.reference_range * p.reference_range * p.reference_range;
    const double k = r4 / p.reference_rcs;
    const double lhs = r_it * r_tr;
    return lhs * lhs <= k * illum_power * rcs;
}

bool in_notch(const world::Environment& env, const RadarParams& p, const world::Kinematics& sensor,
              const world::Kinematics& source, const Look& l) {
    if (std::abs(radial_ground_speed(source, l.direction)) >= p.notch_speed) {
        return false;
    }
    return p.filter_without_clutter || ground_behind(env, sensor.ecef, l, kBehindDistance);
}

double multipath_error(const world::Environment& env, const RadarParams& p,
                       const world::Kinematics& source) {
    if (!(p.multipath_height > 0.0)) {
        return 0.0;
    }
    const double h = env.height_above_ground(source.ecef);
    if (h >= p.multipath_height) {
        return 0.0;
    }
    using sim::SurfaceKind;
    const SurfaceKind kind = env.surface_kind(source.ecef);
    if (kind != SurfaceKind::Water && kind != SurfaceKind::Paved && kind != SurfaceKind::Bare) {
        return 0.0;
    }
    return std::clamp(1.0 - h / p.multipath_height, 0.0, 1.0);
}

double emitter_signal(const world::Emitter& e, const world::Kinematics& owner,
                      const sim::Vec3& receiver) {
    if (!e.on || e.kind == world::emitter::kNone) {
        return 0.0;
    }
    const sim::Vec3 d = receiver - owner.ecef;
    const double range = std::max(sim::norm(d), 1.0);
    const double bn = sim::norm(e.boresight_body);
    if (!(bn > 0.0)) {
        return 0.0;
    }
    const sim::Vec3 axis = sim::rotate(owner.attitude, e.boresight_body / bn);
    const double c = std::clamp(sim::dot(axis, d / range), -1.0, 1.0);
    const double gain = core::dm::acos(c) <= e.beam_half_angle ? 1.0 : kSidelobeGain;
    return e.power * gain / (range * range);
}

}  // namespace viper::sensors
