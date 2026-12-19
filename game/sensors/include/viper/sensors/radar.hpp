// Radar: detection range, semi-active geometry, ground-clutter notch,
// multipath, and the signal of a radiating emitter at a passive receiver.
#pragma once

#include <viper/sensors/geometry.hpp>

namespace viper::sensors {

struct RadarParams {
    double reference_range = 0.0;         // m, range at which reference_rcs is detected
    double reference_rcs = 1.0;           // m^2
    double notch_speed = 0.0;             // m/s, half-width of the rejected band
    double gimbal_limit = 0.0;            // rad
    bool filter_without_clutter = false;  // reject low radial speed even looking up
    double multipath_height = 0.0;        // m; 0 disables
};

// Signal of a sidelobe relative to the main beam, for emitter_signal.
inline constexpr double kSidelobeGain = 1e-3;

// Largest range at which this cross-section is seen by a sensor that
// transmits itself: reference_range x (rcs / reference_rcs)^(1/4).
[[nodiscard]] double radar_range(const RadarParams&, double rcs);

// Semi-active: one leg illuminator -> target, one leg target -> receiver.
// Seen if (r_it x r_tr)^2 <= k x power x rcs, with k set so that a power of 1
// and equal legs gives radar_range. Both legs need line of sight.
[[nodiscard]] bool bistatic_seen(const world::Environment&, const RadarParams&,
                                 const sim::Vec3& illuminator, double illum_power, double rcs,
                                 const sim::Vec3& target, const sim::Vec3& receiver);

// True if the return is hidden in ground clutter: |radial ground speed| is
// under notch_speed and (ground is behind the source or filter_without_clutter).
// The cross-section does not enter; the notch is about speed.
[[nodiscard]] bool in_notch(const world::Environment&, const RadarParams&,
                            const world::Kinematics& sensor, const world::Kinematics& source,
                            const Look&);

// Extra tracking error as a fraction (0..1) of the seeker's worst case: 0
// above multipath_height or over rough surfaces, rising linearly to 1 at the
// ground, over Water, Paved or Bare surface.
[[nodiscard]] double multipath_error(const world::Environment&, const RadarParams&,
                                     const world::Kinematics& source);

// Passive: signal of an emitter at a receiver: power / range^2 in the main
// beam, kSidelobeGain of that outside it. Zero if the emitter is off.
// There is no line-of-sight check (no Environment is passed): a receiver behind
// terrain still gets a signal. Callers must test
// env.line_of_sight(owner.ecef, receiver) themselves.
[[nodiscard]] double emitter_signal(const world::Emitter&, const world::Kinematics& emitter_owner,
                                    const sim::Vec3& receiver);

}  // namespace viper::sensors
