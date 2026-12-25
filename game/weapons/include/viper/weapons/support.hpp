// Launcher support, the reader half (docs/plans/W13-radar-seekers.md,
// "Launcher support"): the weapons.support Systems system that refreshes the
// midcourse aim fields of a munition while its launcher's radar holds a lock
// on the munition's target. The radar (avionics) writes world.Emitter and
// world.Designation; this reads them and writes MunitionGuidance::aim_point,
// aim_velocity and last_support_tick (W09).
//
// An entity supports a munition when, on the Systems tick (100 Hz):
//  1. its Emitter is on and of kind TrackRadar;
//  2. its Designation (Track or Illuminate) names the munition's intended
//     target;
//  3. the target is within the emitter's gimbal_limit of the launcher's body
//     axis;
//  4. the launcher has line of sight to the target;
//  5. the target is within sensors::radar_range of the launcher's radar and
//     not in the launcher's own notch (sensors::in_notch, launcher as sensor).
// While supported, a munition whose definition has a support_interval is
// refreshed when it has no aim point yet or the interval has elapsed since
// its last update. A munition with no support_interval is never touched.
//
// aim_point is the Designation's point_ecef, the radar's own filtered track.
// Designation carries no velocity, so aim_velocity is the radar's Track
// velocity estimate for the target when the launcher has one (the radar
// publishes it as a sim::Track), else zero — never the target's raw
// Kinematics velocity. Nothing here reads the munition's own seeker: the rail
// seeker's self-acquisition is unaffected.
//
// Jet and site launchers: a site's sites.track writes its Emitter and
// Designation (W15) and a SiteRadarLookup, passed at construction, gives
// the support check the site definition's track-radar params instead of
// the jet's. Scripted drones have no writer. The system runs before guidance (Physics) in the same
// tick; it is registered at session build after the seekers (SeekerSystem) and before guidance. The
// radar that writes the Designation (radar.scan) is registered after weapons.support in the same
// Systems group, so support reads the Designation as written on the previous tick (one tick, 10 ms,
// earlier).
#pragma once

#include <viper/sensors/radar.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/library.hpp>
#include <viper/world/environment.hpp>

#include <functional>
#include <optional>

namespace viper::weapons {

// The launcher radar's detection and clutter parameters for the range and
// notch conditions. The values mirror the jet radar's defaults (avionics
// radar.ref_range 35 nm anchored on 5 m^2, radar.notch_speed 30 m/s); the
// emitter supplies the gimbal limit. Estimated, like the radar's own.
inline constexpr sensors::RadarParams kJetLauncherRadar{
    .reference_range = 35.0 * 1852.0,
    .reference_rcs = 5.0,
    .notch_speed = 30.0,
    .gimbal_limit = 0.0,
    .filter_without_clutter = false,
    .multipath_height = 0.0,
};

class LauncherSupportSystem {
public:
    // `site_radar` (optional) returns the track-radar params of the
    // launcher when it is a ground site, so a site's rounds are checked
    // against the site definition's radar instead of the jet's; jets
    // (and launchers the callback does not know) keep `radar`.
    // Type-erased so weapons need not depend on sites: the session
    // passes a lookup over its SiteLibrary.
    using SiteRadarLookup =
        std::function<std::optional<sensors::RadarParams>(const sim::Ecs&, sim::Entity)>;
    LauncherSupportSystem(sim::World& world, const world::Environment& env,
                          const WeaponLibrary& library,
                          const sensors::RadarParams& radar = kJetLauncherRadar,
                          SiteRadarLookup site_radar = {});
    LauncherSupportSystem(const LauncherSupportSystem&) = delete;
    LauncherSupportSystem& operator=(const LauncherSupportSystem&) = delete;
    LauncherSupportSystem(LauncherSupportSystem&&) = delete;
    LauncherSupportSystem& operator=(LauncherSupportSystem&&) = delete;
    ~LauncherSupportSystem() = default;

    // One Systems tick (100 Hz); registered as the system, public for tests.
    void step(sim::World& world);

private:
    const world::Environment& env_;
    const WeaponLibrary& library_;
    sensors::RadarParams radar_;
    SiteRadarLookup site_radar_;
};

}  // namespace viper::weapons
