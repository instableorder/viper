#include <viper/weapons/flyout.hpp>
#include <viper/weapons/release_cue.hpp>

#include <cmath>
#include <limits>
#include <optional>

namespace viper::weapons {
namespace {

// A bisected sign change counts as a release time only if a release there
// lands within this distance of the target (the acceptance row).
constexpr double kAcceptMissM = 10.0;

LaunchState launch_from(const world::Kinematics& jet, const sim::Vec3& station_ecef) {
    LaunchState ls;
    ls.ecef = station_ecef;
    ls.velocity = jet.velocity;
    ls.attitude = jet.attitude;
    return ls;
}

// Signed along-track error of the impact for a release `t` seconds from
// now: positive when the impact is past the target along the jet's
// velocity. Nullopt when the release point is below the ground (a dive
// carrying the jet through the terrain, where fly_out would end after one
// step as a spurious underground "impact"), when the flight is not a ground
// impact, or when the jet is not moving.
std::optional<double> signed_error(const WeaponDefinition& def, const world::Environment& env,
                                   const world::Kinematics& jet, const sim::Vec3& target_ecef,
                                   double t) {
    const sim::Vec3 release = jet.ecef + jet.velocity * t;
    if (env.height_above_ground(release) < 0.0) {
        return std::nullopt;
    }
    const ImpactPrediction p = predict_impact(def, env, jet, release);
    if (!p.valid) {
        return std::nullopt;
    }
    const double speed = sim::norm(jet.velocity);
    if (!(speed > 0.0)) {
        return std::nullopt;
    }
    return sim::dot(p.point_ecef - target_ecef, jet.velocity * (1.0 / speed));
}

// Bisect a sign-changing bracket to the 0.05 s tolerance. NaN if a midpoint
// has no usable prediction.
double bisect_root(const WeaponDefinition& def, const world::Environment& env,
                   const world::Kinematics& jet, const sim::Vec3& target_ecef, double lo, double hi,
                   double flo) {
    // Tight enough that the root's position error stays well under the
    // 10 m acceptance check even on a reverse slope that falls away
    // nearly as steeply as the bomb: 0.005 s at 250 m/s is 1.25 m.
    constexpr double kTolerance = 0.005;
    while (hi - lo > kTolerance) {
        const double mid = 0.5 * (lo + hi);
        const std::optional<double> fm = signed_error(def, env, jet, target_ecef, mid);
        if (!fm) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        if (*fm == 0.0) {
            return mid;
        }
        if ((flo < 0.0) == (*fm < 0.0)) {
            lo = mid;
            flo = *fm;
        } else {
            hi = mid;
        }
    }
    return 0.5 * (lo + hi);
}

// A bisected sign change is a release time only if a release there actually
// lands on the target: behind a ridge the impact point jumps from the crest
// to well past it, so a sign change can straddle a discontinuity with no zero
// between. Such a bracket is rejected (nullopt) and the scan continues.
std::optional<double> accepted_root(const WeaponDefinition& def, const world::Environment& env,
                                    const world::Kinematics& jet, const sim::Vec3& target_ecef,
                                    double lo, double hi, double flo) {
    const double root = bisect_root(def, env, jet, target_ecef, lo, hi, flo);
    if (!std::isfinite(root)) {
        return std::nullopt;
    }
    // The along-track error alone misses height: near a steep face a
    // release can sit within 10 m along the track while landing tens
    // of metres off in 3D. Check the actual impact point.
    const ImpactPrediction p = predict_impact(def, env, jet, jet.ecef + jet.velocity * root);
    if (!p.valid || sim::norm(p.point_ecef - target_ecef) > kAcceptMissM) {
        return std::nullopt;
    }
    return root;
}

}  // namespace

ImpactPrediction predict_impact(const WeaponDefinition& def, const world::Environment& env,
                                const world::Kinematics& jet, const sim::Vec3& station_ecef) {
    ImpactPrediction out;
    if (def.guidance.kind != GuidanceKind::None) {
        out.point_ecef = {std::numeric_limits<double>::quiet_NaN(),
                          std::numeric_limits<double>::quiet_NaN(),
                          std::numeric_limits<double>::quiet_NaN()};
        return out;
    }
    const FlyoutResult r = fly_out(def, env, launch_from(jet, station_ecef), FlyoutTarget{});
    if (r.end != end_reason::kGround) {
        out.point_ecef = {std::numeric_limits<double>::quiet_NaN(),
                          std::numeric_limits<double>::quiet_NaN(),
                          std::numeric_limits<double>::quiet_NaN()};
        return out;
    }
    out.point_ecef = r.impact_ecef;
    out.time_of_fall = r.time;
    out.valid = true;
    return out;
}

double time_to_release(const WeaponDefinition& def, const world::Environment& env,
                       const world::Kinematics& jet, const sim::Vec3& target_ecef) {
    if (def.guidance.kind != GuidanceKind::None) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    constexpr double kHorizon = 60.0;
    // Coarse scan for sign changes of the along-track error. Prefer the
    // smallest non-negative root, else the latest negative one: over
    // ridges the impact point can jump, so several roots may exist and the
    // oldest past one must not win over an upcoming one. A bracket whose
    // bisected root does not actually land within kAcceptMissM (a jump
    // over a ridge, not a zero) is dropped and the scan continues, so a
    // masked target yields NaN rather than a plausible-looking miss.
    // Samples with no usable prediction (below the ground, no ground
    // impact) are skipped and break the previous sample, so a bracket
    // cannot span an underground stretch and a climbing jet's underground
    // past does not void the call.
    std::optional<double> latest_negative;
    std::optional<double> prev_t;
    std::optional<double> prev_f;
    constexpr int kSteps = static_cast<int>(2.0 * kHorizon / 0.25);
    for (int step = 0; step <= kSteps; ++step) {
        const double t = -kHorizon + step * 0.25;
        const std::optional<double> f = signed_error(def, env, jet, target_ecef, t);
        if (!f) {
            prev_t.reset();
            prev_f.reset();
            continue;
        }
        if (*f == 0.0) {
            if (t >= 0.0) {
                return t;
            }
            latest_negative = t;
        } else if (prev_f && ((prev_f < 0.0 && *f > 0.0) || (prev_f > 0.0 && *f < 0.0))) {
            if (const std::optional<double> root =
                    accepted_root(def, env, jet, target_ecef, *prev_t, t, *prev_f)) {
                if (*root >= 0.0) {
                    return *root;
                }
                latest_negative = root;
            }
        }
        prev_t = t;
        prev_f = f;
    }
    if (latest_negative) {
        return *latest_negative;
    }
    // No accepted root in the horizon: the release point is outside it, or
    // the target is masked by terrain and no release lands on it.
    return std::numeric_limits<double>::quiet_NaN();
}

}  // namespace viper::weapons
