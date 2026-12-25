// Launcher support, the reader half. See support.hpp.
#include "weapons_internal.hpp"

#include <viper/core/profile.hpp>
#include <viper/sensors/geometry.hpp>
#include <viper/sim/track.hpp>
#include <viper/weapons/body.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/weapons/support.hpp>
#include <viper/world/aspect.hpp>
#include <viper/world/components.hpp>

#include <cstdint>
#include <optional>

namespace viper::weapons {
namespace {

struct Fix {
    sim::Vec3 point{};
    sim::Vec3 velocity{};
};

// The five support conditions; the fix to write when all hold.
std::optional<Fix> support_fix(const world::Environment& env, const sensors::RadarParams& radar,
                               const sim::Ecs& ecs, sim::SimId launcher_id, sim::SimId target_id) {
    if (!launcher_id.valid() || !target_id.valid()) {
        return std::nullopt;
    }
    const sim::Entity launcher = ecs.find(launcher_id);
    const sim::Entity target = ecs.find(target_id);
    if (launcher.is_null() || target.is_null() || !ecs.has<world::Emitter>(launcher) ||
        !ecs.has<world::Designation>(launcher) || !ecs.has<world::Kinematics>(launcher) ||
        !ecs.has<world::Kinematics>(target) || !ecs.has<world::Signature>(target)) {
        return std::nullopt;
    }
    const world::Emitter& em = ecs.get<world::Emitter>(launcher);
    const world::Designation& des = ecs.get<world::Designation>(launcher);
    if (!em.on || em.kind != world::emitter::kTrackRadar) {  // 1
        return std::nullopt;
    }
    if (des.target != target_id ||
        (des.kind != world::designation::kTrack && des.kind != world::designation::kIlluminate)) {
        return std::nullopt;  // 2
    }
    const world::Kinematics& lk = ecs.get<world::Kinematics>(launcher);
    const world::Kinematics& tk = ecs.get<world::Kinematics>(target);
    const sensors::Look look = sensors::look(lk, sim::rotate(lk.attitude, {1.0, 0.0, 0.0}), tk);
    if (!(look.range > 0.0) || look.off_boresight > em.gimbal_limit) {  // 3
        return std::nullopt;
    }
    if (!env.line_of_sight(lk.ecef, tk.ecef)) {  // 4
        return std::nullopt;
    }
    const double rcs = world::blend(ecs.get<world::Signature>(target).rcs,
                                    world::aspect_weights(look.direction, tk.attitude));
    if (look.range > sensors::radar_range(radar, rcs) ||  // 5
        sensors::in_notch(env, radar, lk, tk, look)) {
        return std::nullopt;
    }
    // The launcher's own radar estimate of the target's velocity, never the
    // target's true state; a launcher with no track (a scripted one) has none.
    const sim::Entity track =
        sim::find_track_entity(ecs, launcher_id, sim::SensorKind::Radar, target_id);
    sim::Vec3 velocity{};
    if (!track.is_null() && ecs.get<sim::Track>(track).has_velocity) {
        velocity = ecs.get<sim::Track>(track).velocity;
    }
    return Fix{des.point_ecef, velocity};
}

}  // namespace

LauncherSupportSystem::LauncherSupportSystem(sim::World& world, const world::Environment& env,
                                             const WeaponLibrary& library,
                                             const sensors::RadarParams& radar,
                                             SiteRadarLookup site_radar)
    : env_(env), library_(library), radar_(radar), site_radar_(std::move(site_radar)) {
    register_components(world.ecs());
    world.add_system(sim::RateGroup::Systems, "weapons.support", [this](sim::World& w) {
        VIPER_PROFILE_ZONE("weapons.support");
        step(w);
    });
}

void LauncherSupportSystem::step(sim::World& world) {
    const sim::Tick now = world.tick();
    sim::Ecs& ecs = world.ecs();
    ecs.each<MunitionBody, MunitionGuidance, MunitionSeeker>(
        [&](sim::Entity, const MunitionBody& b, MunitionGuidance& g, const MunitionSeeker& sk) {
            if (b.phase == phase::kDead || b.phase == phase::kAttached) {
                return;
            }
            const double interval = library_[b.type].guidance.support_interval;
            if (!(interval > 0.0)) {
                return;
            }
            const bool has_aim = sim::norm_squared(g.aim_point) > 0.0;
            const std::uint64_t since = now - static_cast<std::uint64_t>(g.last_support_tick);
            if (has_aim && since < ticks_for(interval)) {
                return;
            }
            std::optional<sensors::RadarParams> site_radar;
            if (site_radar_) {
                const sim::Entity launcher = ecs.find(b.launcher);
                if (!launcher.is_null()) {
                    site_radar = site_radar_(ecs, launcher);
                }
            }
            const sensors::RadarParams& radar = site_radar.value_or(radar_);
            const std::optional<Fix> fix = support_fix(env_, radar, ecs, b.launcher, sk.intended);
            if (!fix) {
                return;
            }
            g.aim_point = fix->point;
            g.aim_velocity = fix->velocity;
            g.last_support_tick = static_cast<std::uint32_t>(now);
        });
}

}  // namespace viper::weapons
