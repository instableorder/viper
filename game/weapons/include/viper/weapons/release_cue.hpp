// The release cue maths (docs/plans/W14-gravity-and-guided-bombs.md).
//
// predict_impact answers "where a store released now would land" and
// time_to_release "when to release for a store to land on a chosen point".
// Both fly the weapon's own dynamics through fly_out / impact_point (W07),
// so the cue and the live sim cannot disagree; neither re-implements
// dynamics. predict_impact covers GuidanceKind::None only: a guided round's
// impact needs a spot or target the signature does not take, so a guided
// definition reports valid == false rather than a plausible-looking guess.
#pragma once

#include <viper/sim/vec.hpp>
#include <viper/weapons/definition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

namespace viper::weapons {

struct ImpactPrediction {
    sim::Vec3 point_ecef{};
    double time_of_fall = 0.0;
    bool valid = false;
};

// Where a store released now from `station_ecef` would land, flying as the
// jet's velocity and attitude. The caller must put the station's velocity
// (the jet's velocity plus the rotation term from the station offset, as
// release() uses), not the jet's centre-of-gravity velocity, into `jet`.
// valid is false for a guided definition or a flight that does not end
// on the ground; an invalid prediction carries a NaN point_ecef and
// time_of_fall 0, never a plausible-looking guess.
[[nodiscard]] ImpactPrediction predict_impact(const WeaponDefinition& def,
                                              const world::Environment& env,
                                              const world::Kinematics& jet,
                                              const sim::Vec3& station_ecef);

// Time until release for a store released from the jet (station at the jet's
// position) to land on `target_ecef`, with the jet flying on at constant
// velocity and attitude. Search horizon 60 s, tolerance 0.005 s; negative
// when the release point was passed (time since it was on the point). NaN
// for a guided definition (a guided round's impact needs a spot or target
// the signature does not take), when no release in the horizon lands on the
// ground, or when every release in the horizon is below the ground. The
// search is along the flight path only: sideways (cross-track) offset from
// the target is ignored, so the caller must check it. When several roots
// exist, the smallest non-negative one is returned, else the latest
// negative one. A sign change that is a jump in the impact point (terrain
// masking the target) is not a root: the bisected time is accepted only if
// a release there actually lands within 10 m of the target, otherwise the
// bracket is dropped and the scan continues, so a masked target gives NaN.
// Cost: at most 481 coarse scan evaluations, plus at most 4 evaluations per
// sign-changing bracket examined (3 bisection steps and 1 acceptance
// check); the search returns at the first accepted non-negative root, so
// brackets after it are never examined.
[[nodiscard]] double time_to_release(const WeaponDefinition& def, const world::Environment& env,
                                     const world::Kinematics& jet, const sim::Vec3& target_ecef);

}  // namespace viper::weapons
