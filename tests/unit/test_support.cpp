// W-gate P2: launcher support, the reader half (weapons.support). A jet whose
// radar holds a lock (world.Emitter + world.Designation) refreshes a munition's
// midcourse aim fields every support_interval while the five conditions of
// docs/plans/W13-radar-seekers.md hold. The world is frozen (no dynamics) so
// the geometry is exact; the munition is test_missile (midcourse, support
// interval 0.5 s).
#include "guidance_test_support.hpp"

#include <viper/sensors/radar.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/track.hpp>
#include <viper/weapons/support.hpp>

#include <functional>
#include <memory>
#include <vector>

namespace {

// Flat ground whose line of sight can be switched off, for the no-LOS case.
class SwitchGround final : public sim::Ground {
public:
    bool blocked = false;
    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        return flat_.height_above(ecef, up);
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        return !blocked && flat_.line_of_sight(a, b);
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3& ecef) const override {
        return flat_.surface_kind(ecef);
    }

private:
    sim::FlatGround flat_{0.0};
};

constexpr double kGimbal = 60.0 * kDeg;
constexpr sim::Tick kInterval = 200;  // 0.5 s at 400 Hz

// A jet 8 km up with a track radar locked on a target 20 km north and 7 km
// lower, closing head-on (clear of the notch: the ground is behind it, so
// only its speed along the look direction keeps it out), and a test_missile
// launched at it.
struct SupportWorld {
    SwitchGround ground;
    sim::World world{21};
    wd::Environment env;
    Site site;
    std::unique_ptr<wp::LauncherSupportSystem> support;
    sim::Entity launcher, target;
    sim::SimId launcher_id, target_id, munition;
    sim::Vec3 designated_point;

    explicit SupportWorld(wp::LauncherSupportSystem::SiteRadarLookup site_radar = {}) {
        sim::register_engine_components(world.ecs());
        wd::register_components(world.ecs());
        wp::register_components(world.ecs());
        env.set_ground(&ground);
        support = std::make_unique<wp::LauncherSupportSystem>(world, env, library(),
                                                              wp::kJetLauncherRadar,
                                                              std::move(site_radar));

        sim::Ecs& ecs = world.ecs();
        launcher = ecs.create<wd::Kinematics, wd::Emitter, wd::Designation>();
        target = ecs.create<wd::Kinematics, wd::Signature>();
        launcher_id = ecs.sim_id(launcher);
        target_id = ecs.sim_id(target);

        wd::Kinematics& lk = ecs.get<wd::Kinematics>(launcher);
        lk.ecef = site.at(8000.0);
        lk.attitude = site.attitude(site.ned.north);
        wd::Kinematics& tk = ecs.get<wd::Kinematics>(target);
        tk.ecef = site.at(1000.0) + site.ned.north * 20000.0;
        tk.velocity = sim::normalized(lk.ecef - tk.ecef) * 200.0;
        ecs.get<wd::Signature>(target).rcs = {5.0, 5.0, 5.0};

        wd::Emitter& em = ecs.get<wd::Emitter>(launcher);
        em.kind = wd::emitter::kTrackRadar;
        em.on = 1;
        em.gimbal_limit = kGimbal;
        // Distinct from the true position, so a test can tell whose it is.
        designated_point = tk.ecef + site.ned.east * 40.0;
        wd::Designation& des = ecs.get<wd::Designation>(launcher);
        des.target = target_id;
        des.point_ecef = designated_point;
        des.kind = wd::designation::kTrack;

        wp::LaunchState ls;
        ls.ecef = site.at(7900.0);
        ls.attitude = site.attitude(site.ned.north);
        ls.velocity = site.ned.north * 300.0;
        ls.launcher = launcher_id;
        ls.target = target_id;
        munition = ecs.sim_id(
            wp::spawn_munition(world, library(), type_of(library(), "test_missile"), ls, nullptr));
    }

    [[nodiscard]] const wp::MunitionGuidance& guidance() const {
        return world.ecs().get<wp::MunitionGuidance>(world.ecs().find(munition));
    }
    template <typename T>
    T& launcher_of() {
        return world.ecs().get<T>(launcher);
    }
    void run(sim::Tick ticks) { world.run_until(world.tick() + ticks); }
};

bool has_aim(const wp::MunitionGuidance& g) {
    return sim::norm_squared(g.aim_point) > 0.0;
}

}  // namespace

VIPER_TEST("support: a supporting jet refreshes aim_point, aim_velocity and last_support_tick") {
    SupportWorld w;
    CHECK(!has_aim(w.guidance()));
    w.run(8);
    const wp::MunitionGuidance& g = w.guidance();
    // The designation's filtered point, not the true position; no velocity (a
    // scripted launcher has no radar track); the tick of the update (a Systems tick, so a multiple
    // of 4; the first is tick 0, which is also the unset value, hence the aim checks).
    CHECK(g.aim_point == w.designated_point);
    CHECK(g.aim_velocity == sim::Vec3{});
    CHECK(g.last_support_tick <= 8);
    CHECK(g.last_support_tick % 4 == 0);
}

VIPER_TEST("support: a launcher with a radar track carries the track's velocity estimate") {
    SupportWorld w;
    sim::register_tracks(w.world.ecs());
    sim::Track t;
    t.id = 1;
    t.platform = w.launcher_id;
    t.sensor = sim::SensorKind::Radar;
    t.state = sim::TrackState::Firm;
    t.has_velocity = true;
    t.velocity = w.site.ned.east * 123.0;  // not the target's true velocity
    t.truth = w.target_id;
    (void)sim::create_track(w.world.ecs(), t);
    w.run(8);
    CHECK(w.guidance().aim_velocity == t.velocity);

    // A track without a velocity estimate yet gives none.
    SupportWorld v;
    sim::register_tracks(v.world.ecs());
    t.platform = v.launcher_id;
    t.truth = v.target_id;
    t.has_velocity = false;
    (void)sim::create_track(v.world.ecs(), t);
    v.run(8);
    CHECK(has_aim(v.guidance()));
    CHECK(v.guidance().aim_velocity == sim::Vec3{});
}

VIPER_TEST("support: Illuminate supports as Track does") {
    SupportWorld w;
    w.launcher_of<wd::Designation>().kind = wd::designation::kIlluminate;
    w.run(8);
    CHECK(w.guidance().aim_point == w.designated_point);
}

VIPER_TEST("support: the refresh follows the support_interval cadence, not every tick") {
    SupportWorld w;
    std::vector<std::uint32_t> refreshes;
    std::uint32_t seen = 0xFFFFFFFFu;
    for (int i = 0; i < 1000; ++i) {
        w.run(1);
        if (w.guidance().last_support_tick != seen) {
            seen = w.guidance().last_support_tick;
            refreshes.push_back(seen);
        }
    }
    CHECK(refreshes.size() == 5);  // the first at once, then every 200 ticks
    for (std::size_t i = 1; i < refreshes.size(); ++i) {
        CHECK(refreshes[i] - refreshes[i - 1] == kInterval);
    }

    // A moved designation is picked up at the next refresh, not before.
    SupportWorld v;
    v.run(8);
    const sim::Vec3 first = v.guidance().aim_point;
    v.launcher_of<wd::Designation>().point_ecef = first + v.site.ned.east * 100.0;
    v.run(kInterval - 12);
    CHECK(v.guidance().aim_point == first);
    v.run(12);
    CHECK(v.guidance().aim_point == first + v.site.ned.east * 100.0);
}

namespace {

// Establishes support, breaks one condition, moves the designated point and
// runs two intervals: the aim point must still be the old one. The control
// (no break) pins that the point does move when support holds.
bool support_survives(const std::function<void(SupportWorld&)>& breakage) {
    SupportWorld w;
    w.run(8);
    const sim::Vec3 old_aim = w.guidance().aim_point;
    CHECK(has_aim(w.guidance()));
    breakage(w);
    const sim::Vec3 moved = old_aim + w.site.ned.east * 100.0;
    w.launcher_of<wd::Designation>().point_ecef = moved;
    w.run(2 * kInterval);
    const sim::Vec3 aim = w.guidance().aim_point;
    CHECK(aim == old_aim || aim == moved);
    return aim == moved;
}

}  // namespace

VIPER_TEST("support: each failing condition stops the refresh") {
    CHECK(support_survives([](SupportWorld&) {}));  // control: the refresh happens

    // 1. emitter on and a track radar
    CHECK(!support_survives([](SupportWorld& w) { w.launcher_of<wd::Emitter>().on = 0; }));
    CHECK(!support_survives(
        [](SupportWorld& w) { w.launcher_of<wd::Emitter>().kind = wd::emitter::kSearchRadar; }));
    // 2. the designation is the munition's target (and a support kind)
    CHECK(!support_survives(
        [](SupportWorld& w) { w.launcher_of<wd::Designation>().target = sim::SimId{12345}; }));
    CHECK(!support_survives(
        [](SupportWorld& w) { w.launcher_of<wd::Designation>().kind = wd::designation::kNone; }));
    CHECK(!support_survives([](SupportWorld& w) {
        w.launcher_of<wd::Designation>().kind = wd::designation::kLaserSpot;
    }));
    // 3. the target within the gimbal limit of the body axis
    CHECK(!support_survives([](SupportWorld& w) {
        w.launcher_of<wd::Kinematics>().attitude = w.site.attitude(w.site.ned.east);
    }));
    // 4. line of sight
    CHECK(!support_survives([](SupportWorld& w) { w.ground.blocked = true; }));
    // 5a. within radar range: far away, and small enough to be seen only close
    CHECK(!support_survives([](SupportWorld& w) {
        w.world.ecs().get<wd::Kinematics>(w.target).ecef =
            w.site.at(1000.0) + w.site.ned.north * 90000.0;
    }));
    CHECK(!support_survives([](SupportWorld& w) {
        w.world.ecs().get<wd::Signature>(w.target).rcs = {0.001, 0.001, 0.001};
    }));
    // 5b. not in the launcher's own notch: crossing, looking down at ground
    CHECK(!support_survives([](SupportWorld& w) {
        w.world.ecs().get<wd::Kinematics>(w.target).velocity = w.site.ned.east * 200.0;
    }));
}

VIPER_TEST(
    "support: a munition with no launcher, or a weapon with no support_interval, is not "
    "supported") {
    SupportWorld w;
    w.world.ecs().get<wp::MunitionBody>(w.world.ecs().find(w.munition)).launcher = sim::SimId{};
    w.run(8);
    CHECK(!has_aim(w.guidance()));

    const wp::WeaponLibrary& lib = library();
    CHECK(lib[type_of(lib, "test_missile")].guidance.support_interval > 0.0);
    CHECK(lib[type_of(lib, "kestrel")].guidance.support_interval == 0.0);
}

VIPER_TEST("support: the session registers weapons.support in the Systems group") {
    sim::World world(21);
    sim::register_engine_components(world.ecs());
    wd::register_components(world.ecs());
    const session::Session session(world, data_dir(), nullptr);
    bool registered = false;
    for (const sim::World::SystemEntry& s : world.systems(sim::RateGroup::Systems)) {
        registered = registered || s.name == "weapons.support";
    }
    CHECK(registered);
}

VIPER_TEST("support: a site_radar lookup overrides the jet radar params") {
    // A lookup reporting a notch band covering everything must stop the
    // refresh even though the jet params would allow it.
    sensors::RadarParams site_radar = wp::kJetLauncherRadar;
    site_radar.notch_speed = 1.0e9;
    site_radar.filter_without_clutter = true;
    SupportWorld w([&](const sim::Ecs&, sim::Entity) -> std::optional<sensors::RadarParams> {
        return site_radar;
    });
    w.run(8);
    CHECK(!has_aim(w.guidance()));
}
