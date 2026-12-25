// W15 P1: ground sites — search, pick, track, engage, reload, silent, dead.
#include "guidance_test_support.hpp"

#include <viper/sensors/radar.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/track.hpp>
#include <viper/sim/world.hpp>
#include <viper/sites/sites.hpp>
#include <viper/weapons/flyout.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/weapons/support.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <cmath>
#include <fstream>
#include <memory>
#include <stdexcept>

namespace sim = viper::sim;
namespace wd = viper::world;
namespace wp = viper::weapons;
namespace st = viper::sites;

namespace {

// Flat ground whose line of sight can be switched off (test_support's).
class SwitchGround final : public sim::Ground {
public:
    bool blocked = false;
    // Terrain rising behind the target only: a segment starting at
    // notch_target (the ground-behind probe in ground_hit) is
    // blocked, while site->target line of sight stays clear.
    bool notch_behind = false;
    sim::Vec3 notch_target{};
    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        return flat_.height_above(ecef, up);
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        if (notch_behind && sim::norm(a - notch_target) < 1e-6) {
            return false;
        }
        return !blocked && flat_.line_of_sight(a, b);
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3& ecef) const override {
        return flat_.surface_kind(ecef);
    }

private:
    sim::FlatGround flat_{0.0};
};

struct SitesWorld {
    std::unique_ptr<sim::World> world;
    SwitchGround ground;
    wd::Environment env;
    std::unique_ptr<st::SitesSystem> sites;
    std::unique_ptr<wp::MunitionSystem> munitions;
    const wp::WeaponLibrary& lib;
    Site site;
    sim::SimId site_id;
    sim::Entity site_entity;

    explicit SitesWorld(const wp::WeaponLibrary& l) : lib(l) {
        world = std::make_unique<sim::World>(31);
        sim::register_engine_components(world->ecs());
        wd::register_components(world->ecs());
        wp::register_components(world->ecs());
        env.set_ground(&ground);
        sites = std::make_unique<st::SitesSystem>(*world, env, data_dir() / "sites", lib);
        munitions = std::make_unique<wp::MunitionSystem>(*world, env, lib);
        st::SiteSpawn spawn;
        spawn.lat_deg = kLat;
        spawn.lon_deg = kLon;
        spawn.side = 0;
        spawn.site_type = sites->definitions().find("mamba_battery").value_or(0);
        site_entity = sites->spawn(*world, spawn);
        site_id = world->ecs().sim_id(site_entity);
    }

    sim::Entity add_target(const sim::Vec3& offset, const sim::Vec3& velocity,
                           std::uint8_t side = 1) {
        sim::Ecs& ecs = world->ecs();
        const sim::Entity e = ecs.create<wd::Kinematics, wd::Signature, wd::Health>();
        wd::Kinematics& kin = ecs.get<wd::Kinematics>(e);
        kin.ecef = site.at(0.0) + offset;
        kin.velocity = velocity;
        kin.attitude = site.attitude(site.ned.north);
        wd::Signature& sig = ecs.get<wd::Signature>(e);
        sig.category = wd::category::kAir;
        sig.side = side;
        sig.rcs = {5.0, 5.0, 5.0};
        sig.heat_aspect = {1.0, 1.0, 1.0};
        ecs.get<wd::Health>(e).value = 1.0;
        return e;
    }

    // After load_snapshot the stored handle may refer to a destroyed
    // entity; re-find the (single) site by component.
    void refresh_site_entity() {
        world->ecs().each<st::Site>([&](sim::Entity e, const st::Site&) {
            site_entity = e;  // exactly one site in these worlds
            site_id = world->ecs().sim_id(e);
        });
    }
    const st::Site& site_state() const { return world->ecs().get<st::Site>(site_entity); }
    template <typename T>
    T& site_of() {
        return world->ecs().get<T>(site_entity);
    }
    std::uint32_t munition_count() const {
        std::uint32_t n = 0;
        world->ecs().each<wp::MunitionBody>([&](sim::Entity, const wp::MunitionBody&) { ++n; });
        return n;
    }
    void run(double seconds) {
        world->run_until(world->tick() + static_cast<sim::Tick>(seconds * sim::kBaseRateHz));
    }
};

std::uint16_t type_index(const wp::WeaponLibrary& lib, const char* name) {
    const auto t = lib.find(name);
    CHECK(t.has_value());
    return t.value_or(0);
}

}  // namespace

VIPER_TEST("sites: definitions load, sorted, one named weapon per kind") {
    const st::SiteLibrary lib(data_dir() / "sites");
    CHECK(lib.size() == 3);
    CHECK(lib[0].name == "adder_vehicle" && lib[0].weapon == "adder");
    CHECK(lib[1].name == "mamba_battery" && lib[1].weapon == "mamba");
    CHECK(lib[2].name == "wasp_team" && lib[2].weapon == "wasp");
    CHECK(lib[1].muzzle_speed > 0.0 && lib[1].shots_at_track >= 1);
    CHECK(lib[2].visual_range > 0.0 && lib[2].search.reference_range == 0.0);
    CHECK(lib.find("nope") == std::nullopt);
}

VIPER_TEST("sites: spawn puts a fixed Ground site on the ground, unknown type refused") {
    SitesWorld w(library());
    const wd::Kinematics& kin = w.site_of<wd::Kinematics>();
    CHECK(sim::geo::to_geodetic(kin.ecef).height.si() >= 0.0 &&
          sim::geo::to_geodetic(kin.ecef).height.si() < 2.5);  // ground + small offset
    const wd::Signature& sig = w.site_of<wd::Signature>();
    CHECK(sig.category == wd::category::kGround);
    CHECK(sig.hardness == 1);
    CHECK(w.site_state().state == st::state::kSearching);
    CHECK(w.site_state().rounds_ready == 4 && w.site_state().rounds_stored == 4);
    st::SiteSpawn bad;
    bad.site_type = 99;
    CHECK(st::spawn_site(*w.world, w.env, w.sites->definitions(), w.lib, bad).is_null());
}

VIPER_TEST("sites: search picks, then tracks with emitter, designation and sim::Track") {
    SitesWorld w(library());
    sim::SimId target = w.world->ecs().sim_id(
        w.add_target(w.site.ned.north * 8000.0 + w.site.ned.down * -3000.0, {}));
    w.run(0.2);
    CHECK(w.site_state().state == st::state::kSearching);
    CHECK(w.site_state().track == target);
    w.run(1.5);
    CHECK(w.site_state().state == st::state::kTracking);
    const wd::Emitter& em = w.site_of<wd::Emitter>();
    CHECK(em.on == 1 && em.kind == wd::emitter::kTrackRadar);
    const wd::Designation& des = w.site_of<wd::Designation>();
    CHECK(des.kind == wd::designation::kTrack && des.target == target);
    CHECK(sim::find_track_entity(w.world->ecs(), w.site_id, sim::SensorKind::Radar, target)
              .is_null() == false);
    // Slew: body x points at the target.
    const wd::Kinematics& kin = w.site_of<wd::Kinematics>();
    const sim::Vec3 axis = sim::rotate(kin.attitude, {1.0, 0.0, 0.0});
    CHECK(sim::dot(axis, sim::normalized(
                             w.world->ecs().get<wd::Kinematics>(w.world->ecs().find(target)).ecef -
                             kin.ecef)) > 0.999);
}

VIPER_TEST("sites: no re-pick while tracking, and no pick when masked or out of range") {
    SitesWorld w(library());
    const sim::SimId first = w.world->ecs().sim_id(
        w.add_target(w.site.ned.north * 8000.0 + w.site.ned.down * -3000.0, {}));
    w.run(2.0);
    CHECK(w.site_state().state == st::state::kTracking);
    // A much closer candidate must not steal the pick.
    (void)w.add_target(w.site.ned.north * 2000.0 + w.site.ned.down * -3000.0, {});
    w.run(1.0);
    CHECK(w.site_state().track == first);

    SitesWorld far(library());
    (void)far.add_target(far.site.ned.north * 90000.0 + far.site.ned.down * -3000.0, {});
    far.run(1.0);
    CHECK(!far.site_state().track.valid());

    SitesWorld masked(library());
    masked.ground.blocked = true;
    (void)masked.add_target(masked.site.ned.north * 8000.0 + masked.site.ned.down * -3000.0, {});
    masked.run(1.0);
    CHECK(!masked.site_state().track.valid());
}

VIPER_TEST("sites: engage fires one round per interval with muzzle velocity, then reloads") {
    SitesWorld w(library());
    (void)w.add_target(w.site.ned.north * 5000.0 + w.site.ned.down * -3000.0, {});
    w.run(6.0);
    CHECK(w.munition_count() >= 1);
    CHECK(w.site_state().shots_at_track >= 1);
    CHECK(w.site_state().rounds_ready < 4);
    // The round left the ground: live velocity near muzzle speed, rising.
    std::uint32_t seen = 0;
    w.world->ecs().each<wp::MunitionBody>([&](sim::Entity, const wp::MunitionBody& b) {
        ++seen;
        CHECK(sim::norm(b.s.velocity) > 10.0);
        CHECK(sim::dot(b.s.velocity, w.site.ned.down) < 0.0);
    });
    CHECK(seen >= 1);

    // Empty the ready rack while tracking: reload waits until the
    // rounds already in flight are gone, then reloads from store.
    w.site_of<st::Site>().rounds_ready = 0;
    w.site_of<st::Site>().rounds_stored = 4;
    const std::uint32_t before = w.munition_count();
    std::vector<sim::Entity> flying;
    w.world->ecs().each<wp::MunitionBody>(
        [&](sim::Entity e, const wp::MunitionBody&) { flying.push_back(e); });
    for (const sim::Entity e : flying) {
        w.world->ecs().destroy(e);
    }
    w.run(0.5);
    CHECK(w.site_state().state == st::state::kReloading);
    w.run(2.0);
    CHECK(w.munition_count() <= before);
    w.run(9.0);
    CHECK(w.site_state().state != st::state::kReloading);
    CHECK(w.site_state().rounds_ready == 4 && w.site_state().rounds_stored == 0);
}

VIPER_TEST("sites: designation illuminates while a round is in flight, then reverts") {
    SitesWorld w(library());
    (void)w.add_target(w.site.ned.north * 5000.0 + w.site.ned.down * -3000.0, {});
    w.run(4.0);
    CHECK(w.munition_count() >= 1);
    w.run(0.5);  // a Systems tick after the launch
    CHECK(w.site_of<wd::Designation>().kind == wd::designation::kIlluminate);
    std::vector<sim::Entity> flying;
    w.world->ecs().each<wp::MunitionBody>(
        [&](sim::Entity e, const wp::MunitionBody&) { flying.push_back(e); });
    for (const sim::Entity e : flying) {
        w.world->ecs().destroy(e);
    }
    w.run(0.5);
    CHECK(w.site_of<wd::Designation>().kind == wd::designation::kTrack);
}

VIPER_TEST("sites: no shot with rounds_ready == 0 and no store") {
    SitesWorld w(library());
    (void)w.add_target(w.site.ned.north * 8000.0 + w.site.ned.down * -3000.0, {});
    w.run(3.0);
    CHECK(w.site_state().state == st::state::kTracking);
    w.site_of<st::Site>().rounds_ready = 0;
    w.site_of<st::Site>().rounds_stored = 0;
    w.run(4.0);
    CHECK(w.munition_count() == 0);
}

VIPER_TEST("sites: losing the track coasts, then returns to search") {
    SitesWorld w(library());
    sim::Entity target = w.add_target(w.site.ned.north * 8000.0 + w.site.ned.down * -3000.0, {});
    w.run(2.0);
    CHECK(w.site_state().state == st::state::kTracking);
    w.world->ecs().get<wd::Kinematics>(target).ecef =
        w.site.at(3000.0) + w.site.ned.north * 90000.0;
    w.run(0.5);
    CHECK(w.site_state().state == st::state::kTracking);  // coasting
    CHECK(w.site_of<wd::Emitter>().on == 0);
    w.run(3.0);
    CHECK(w.site_state().state == st::state::kSearching);
    CHECK(!w.site_state().track.valid());
    // Returning to Search restores the radiating search radar.
    CHECK(w.site_of<wd::Emitter>().on == 1);
    CHECK(w.site_of<wd::Emitter>().kind == wd::emitter::kSearchRadar);
}

VIPER_TEST("sites: silent stops emissions and decisions; dead stops supporting") {
    SitesWorld w(library());
    const sim::SimId target = w.world->ecs().sim_id(
        w.add_target(w.site.ned.north * 8000.0 + w.site.ned.down * -3000.0, {}));
    w.run(2.0);
    CHECK(w.site_state().state == st::state::kTracking);
    w.site_of<st::Site>().emission_order = 1;
    w.run(0.5);
    CHECK(w.site_state().state == st::state::kSilent);
    CHECK(w.site_of<wd::Emitter>().on == 0);
    CHECK(w.munition_count() == 0);
    // Silent retires the sim::Track estimate, not just the pick.
    const sim::Entity te =
        sim::find_track_entity(w.world->ecs(), w.site_id, sim::SensorKind::Radar, target);
    CHECK(te.is_null() || !w.world->ecs().get<sim::Track>(te).primary);
    w.site_of<st::Site>().emission_order = 0;
    // Wait for a fresh live track (not just leaving Silent), so the
    // Dead check below can fail: the estimate must be primary again
    // before the kill.
    for (int i = 0; i < 20; ++i) {
        const sim::Entity check_te =
            sim::find_track_entity(w.world->ecs(), w.site_id, sim::SensorKind::Radar, target);
        if (w.site_state().state == st::state::kTracking && !check_te.is_null() &&
            w.world->ecs().get<sim::Track>(check_te).primary) {
            break;
        }
        w.run(0.5);
    }
    CHECK(w.site_state().state == st::state::kTracking);
    const sim::Entity live_te =
        sim::find_track_entity(w.world->ecs(), w.site_id, sim::SensorKind::Radar, target);
    CHECK(!live_te.is_null() && w.world->ecs().get<sim::Track>(live_te).primary);
    CHECK(w.site_of<wd::Emitter>().on == 1);
    CHECK(w.site_of<wd::Emitter>().kind == wd::emitter::kTrackRadar);

    w.site_of<wd::Health>().dead = 1;
    w.run(0.5);
    CHECK(w.site_state().state == st::state::kDead);
    CHECK(w.site_of<wd::Emitter>().on == 0);
    CHECK(w.site_of<wd::Designation>().kind == wd::designation::kNone);
    const sim::Entity dead_te =
        sim::find_track_entity(w.world->ecs(), w.site_id, sim::SensorKind::Radar, target);
    CHECK(dead_te.is_null() || !w.world->ecs().get<sim::Track>(dead_te).primary);
}

VIPER_TEST("sites: a dead site no longer supports a munition") {
    std::unique_ptr<sim::World> world = std::make_unique<sim::World>(41);
    sim::register_engine_components(world->ecs());
    wd::register_components(world->ecs());
    wp::register_components(world->ecs());
    wd::Environment env;
    auto sites = std::make_unique<st::SitesSystem>(*world, env, data_dir() / "sites", library());
    auto support = std::make_unique<wp::LauncherSupportSystem>(*world, env, library());
    st::SiteSpawn spawn;
    spawn.lat_deg = kLat;
    spawn.lon_deg = kLon;
    spawn.side = 0;
    spawn.site_type = sites->definitions().find("mamba_battery").value_or(0);
    const sim::Entity site = sites->spawn(*world, spawn);
    const sim::SimId site_id = world->ecs().sim_id(site);
    sim::Ecs& ecs = world->ecs();
    const sim::Entity target = ecs.create<wd::Kinematics, wd::Signature, wd::Health>();
    wd::Kinematics& tk = ecs.get<wd::Kinematics>(target);
    tk.ecef = Site().at(3000.0) + Site().ned.north * 20000.0;
    tk.velocity = Site().ned.east * 100.0;  // moving: aim_point refreshes while supported
    tk.attitude = Site().attitude(Site().ned.north);
    ecs.get<wd::Signature>(target).category = wd::category::kAir;
    ecs.get<wd::Signature>(target).side = 1;
    ecs.get<wd::Signature>(target).rcs = {5.0, 5.0, 5.0};
    ecs.get<wd::Health>(target).value = 1.0;
    wp::LaunchState ls;
    ls.ecef = ecs.get<wd::Kinematics>(site).ecef + sim::Vec3{0.0, 0.0, -10.0};
    ls.attitude = ecs.get<wd::Kinematics>(site).attitude;
    ls.velocity = {100.0, 0.0, -10.0};
    ls.launcher = site_id;
    ls.target = ecs.sim_id(target);
    const sim::Entity mun =
        wp::spawn_munition(*world, library(), type_index(library(), "test_missile"), ls, nullptr);
    world->run_until(world->tick() + static_cast<sim::Tick>(3.0 * sim::kBaseRateHz));
    const sim::Vec3 aim1 = ecs.get<wp::MunitionGuidance>(mun).aim_point;
    CHECK(sim::norm_squared(aim1) > 0.0);
    tk.ecef += Site().ned.east * 500.0;  // test targets are not integrated
    world->run_until(world->tick() + static_cast<sim::Tick>(1.0 * sim::kBaseRateHz));
    const sim::Vec3 aim2 = ecs.get<wp::MunitionGuidance>(mun).aim_point;
    CHECK(aim2 != aim1);  // support is refreshing
    ecs.get<wd::Health>(site).dead = 1;
    tk.ecef += Site().ned.east * 500.0;
    world->run_until(world->tick() + static_cast<sim::Tick>(1.0 * sim::kBaseRateHz));
    CHECK(ecs.get<wp::MunitionGuidance>(mun).aim_point == aim2);  // frozen: no support
}

VIPER_TEST("sites: reload waits for in-flight rounds and then reloads") {
    std::unique_ptr<sim::World> world = std::make_unique<sim::World>(42);
    sim::register_engine_components(world->ecs());
    wd::register_components(world->ecs());
    wp::register_components(world->ecs());
    wd::Environment env;
    auto sites = std::make_unique<st::SitesSystem>(*world, env, data_dir() / "sites", library());
    auto support = std::make_unique<wp::LauncherSupportSystem>(*world, env, library());
    st::SiteSpawn spawn;
    spawn.lat_deg = kLat;
    spawn.lon_deg = kLon;
    spawn.side = 0;
    spawn.site_type = sites->definitions().find("mamba_battery").value_or(0);
    const sim::Entity site = sites->spawn(*world, spawn);
    const sim::SimId site_id = world->ecs().sim_id(site);
    sim::Ecs& ecs = world->ecs();
    const sim::Entity target = ecs.create<wd::Kinematics, wd::Signature, wd::Health>();
    ecs.get<wd::Kinematics>(target).ecef = Site().at(3000.0) + Site().ned.north * 20000.0;
    ecs.get<wd::Kinematics>(target).attitude = Site().attitude(Site().ned.north);
    ecs.get<wd::Signature>(target).category = wd::category::kAir;
    ecs.get<wd::Signature>(target).side = 1;
    ecs.get<wd::Signature>(target).rcs = {5.0, 5.0, 5.0};
    ecs.get<wd::Health>(target).value = 1.0;
    world->run_until(world->tick() + static_cast<sim::Tick>(2.0 * sim::kBaseRateHz));
    CHECK(ecs.get<st::Site>(site).state == st::state::kTracking);
    wp::LaunchState ls;
    ls.ecef = ecs.get<wd::Kinematics>(site).ecef + sim::Vec3{0.0, 0.0, -10.0};
    ls.attitude = ecs.get<wd::Kinematics>(site).attitude;
    ls.velocity = {100.0, 0.0, -10.0};
    ls.launcher = site_id;
    ls.target = ecs.sim_id(target);
    const sim::Entity mun =
        wp::spawn_munition(*world, library(), type_index(library(), "test_missile"), ls, nullptr);
    ecs.get<st::Site>(site).rounds_ready = 0;
    ecs.get<st::Site>(site).rounds_stored = 4;
    world->run_until(world->tick() + static_cast<sim::Tick>(0.5 * sim::kBaseRateHz));
    CHECK(ecs.get<st::Site>(site).state == st::state::kTracking);  // round still flying
    CHECK(sim::norm_squared(ecs.get<wp::MunitionGuidance>(mun).aim_point) > 0.0);
    ecs.destroy(mun);
    world->run_until(world->tick() + static_cast<sim::Tick>(0.5 * sim::kBaseRateHz));
    CHECK(ecs.get<st::Site>(site).state == st::state::kReloading);
    world->run_until(world->tick() + static_cast<sim::Tick>(11.0 * sim::kBaseRateHz));
    CHECK(ecs.get<st::Site>(site).state != st::state::kReloading);
    CHECK(ecs.get<st::Site>(site).rounds_ready == 4 && ecs.get<st::Site>(site).rounds_stored == 0);
}

VIPER_TEST("sites: WASP team detects visually, no emitter, and shoots") {
    std::unique_ptr<sim::World> world = std::make_unique<sim::World>(51);
    sim::register_engine_components(world->ecs());
    wd::register_components(world->ecs());
    wp::register_components(world->ecs());
    wd::Environment env;
    auto sites = std::make_unique<st::SitesSystem>(*world, env, data_dir() / "sites", library());
    auto munitions = std::make_unique<wp::MunitionSystem>(*world, env, library());
    Site site;
    st::SiteSpawn spawn;
    spawn.lat_deg = kLat;
    spawn.lon_deg = kLon;
    spawn.side = 0;
    spawn.site_type = sites->definitions().find("wasp_team").value_or(0);
    const sim::Entity e = sites->spawn(*world, spawn);
    sim::Ecs& ecs = world->ecs();
    const sim::Entity target = ecs.create<wd::Kinematics, wd::Signature, wd::Health>();
    wd::Kinematics& tk = ecs.get<wd::Kinematics>(target);
    tk.ecef = site.at(700.0) + site.ned.east * 1000.0;
    tk.velocity = {};  // static: the gate is range-only here
    tk.attitude = site.attitude(site.ned.east);
    wd::Signature& sig = ecs.get<wd::Signature>(target);
    sig.category = wd::category::kAir;
    sig.side = 1;
    sig.rcs = {5.0, 5.0, 5.0};
    ecs.get<wd::Health>(target).value = 1.0;
    world->run_until(world->tick() + static_cast<sim::Tick>(6.0 * sim::kBaseRateHz));
    const st::Site& s = ecs.get<st::Site>(e);
    CHECK(s.state == st::state::kEngaging || s.state == st::state::kTracking);
    CHECK(ecs.get<wd::Emitter>(e).kind == wd::emitter::kNone);
    CHECK(ecs.get<wd::Designation>(e).kind == wd::designation::kNone);
    std::uint32_t wasps = 0;
    ecs.each<wp::MunitionBody>([&](sim::Entity, const wp::MunitionBody& b) {
        if (b.type == type_index(library(), "wasp")) {
            ++wasps;
            CHECK(sim::norm(b.s.velocity) > 10.0);
        }
    });
    CHECK(wasps >= 1);
}

VIPER_TEST("sites: pick prefers inbound over a closer departing target") {
    SitesWorld w(library());
    (void)w.add_target(w.site.ned.east * 2000.0 + w.site.ned.down * -3000.0,
                       w.site.ned.east * 200.0);
    const sim::SimId inbound = w.world->ecs().sim_id(w.add_target(
        w.site.ned.north * 8000.0 + w.site.ned.down * -3000.0, w.site.ned.north * -200.0));
    w.run(0.3);
    CHECK(w.site_state().track == inbound);
}

VIPER_TEST("sites: a lost pick is held for pick_hold_time") {
    SitesWorld w(library());
    sim::Entity target = w.add_target(w.site.ned.north * 8000.0 + w.site.ned.down * -3000.0, {});
    w.run(0.2);
    CHECK(w.site_state().track.valid());
    w.world->ecs().get<wd::Kinematics>(target).ecef =
        w.site.at(3000.0) + w.site.ned.north * 90000.0;
    w.run(0.3);
    CHECK(w.site_state().track.valid());  // still inside the hold
    w.run(1.0);
    CHECK(!w.site_state().track.valid());
}

VIPER_TEST("sites: tracks a target to the east, slews, and radiates a boresighted emitter") {
    SitesWorld w(library());
    sim::SimId target = w.world->ecs().sim_id(
        w.add_target(w.site.ned.east * 8000.0 + w.site.ned.down * -3000.0, {}));
    w.run(2.0);
    CHECK(w.site_state().state == st::state::kTracking);
    CHECK(w.site_of<wd::Emitter>().on == 1);
    CHECK(w.site_of<wd::Emitter>().boresight_body.x == 1.0);
    const wd::Kinematics& kin = w.site_of<wd::Kinematics>();
    const sim::Vec3 axis = sim::rotate(kin.attitude, {1.0, 0.0, 0.0});
    const sim::Vec3 to =
        w.world->ecs().get<wd::Kinematics>(w.world->ecs().find(target)).ecef - kin.ecef;
    CHECK(sim::dot(axis, sim::normalized(to)) > 0.999);
    CHECK(viper::sensors::emitter_signal(
              w.site_of<wd::Emitter>(), kin,
              w.world->ecs().get<wd::Kinematics>(w.world->ecs().find(target)).ecef) > 0.0);
}

VIPER_TEST("sites: crossing target gets a lead shot and the site keeps tracking") {
    SitesWorld w(library());
    const sim::SimId target = w.world->ecs().sim_id(w.add_target(
        w.site.ned.east * 5000.0 + w.site.ned.down * -3000.0, w.site.ned.north * 100.0));
    for (int i = 0; i < 20 && w.munition_count() == 0; ++i) {
        w.run(0.5);
    }
    CHECK(w.munition_count() >= 1);
    // The launch direction must lead the target: it has a component
    // along the target's velocity that the bare line of sight does
    // not (the target is due east, moving north).
    const sim::Vec3 to_target =
        w.world->ecs().get<wd::Kinematics>(w.world->ecs().find(target)).ecef -
        w.site_of<wd::Kinematics>().ecef;
    const sim::Vec3 los = sim::normalized(to_target);
    const sim::Vec3 v_hat = sim::normalized(w.site.ned.north);
    bool checked = false;
    w.world->ecs().each<wp::MunitionBody>([&](sim::Entity, const wp::MunitionBody& b) {
        if (checked) {
            return;
        }
        checked = true;
        const sim::Vec3 launch_dir = sim::normalized(b.s.velocity);
        CHECK(sim::dot(launch_dir, v_hat) > sim::dot(los, v_hat) + 0.05);
    });
    CHECK(checked);
    w.run(0.2);
    CHECK(w.site_of<wd::Emitter>().on == 1);
    CHECK(w.site_state().state == st::state::kTracking ||
          w.site_state().state == st::state::kEngaging);
}

VIPER_TEST("sites: a coasted radar track is re-acquired on geometry") {
    SitesWorld w(library());
    sim::SimId target = w.world->ecs().sim_id(
        w.add_target(w.site.ned.north * 8000.0 + w.site.ned.down * -3000.0, {}));
    w.run(2.0);
    CHECK(w.site_state().state == st::state::kTracking);
    w.ground.blocked = true;
    w.run(0.5);
    CHECK(w.site_state().state == st::state::kTracking);  // coasting
    CHECK(w.site_of<wd::Emitter>().on == 0);
    w.ground.blocked = false;
    w.run(0.5);
    CHECK(w.site_state().state == st::state::kTracking);
    CHECK(w.site_of<wd::Emitter>().on == 1);
    CHECK(w.site_state().track == target);
    // Coast expiry demotes the sim::Track estimate.
    w.ground.blocked = true;
    w.run(3.0);
    CHECK(w.site_state().state == st::state::kSearching);
    const sim::Entity te =
        sim::find_track_entity(w.world->ecs(), w.site_id, sim::SensorKind::Radar, target);
    CHECK(te.is_null() || !w.world->ecs().get<sim::Track>(te).primary);
}

VIPER_TEST("sites: WASP coasts and re-acquires on visual geometry") {
    std::unique_ptr<sim::World> world = std::make_unique<sim::World>(53);
    sim::register_engine_components(world->ecs());
    wd::register_components(world->ecs());
    wp::register_components(world->ecs());
    wd::Environment env;
    auto sites = std::make_unique<st::SitesSystem>(*world, env, data_dir() / "sites", library());
    st::SiteSpawn spawn;
    spawn.lat_deg = kLat;
    spawn.lon_deg = kLon;
    spawn.side = 0;
    spawn.site_type = sites->definitions().find("wasp_team").value_or(0);
    const sim::Entity e = sites->spawn(*world, spawn);
    sim::Ecs& ecs = world->ecs();
    const sim::Entity target = ecs.create<wd::Kinematics, wd::Signature, wd::Health>();
    wd::Kinematics& tk = ecs.get<wd::Kinematics>(target);
    tk.ecef = Site().at(700.0) + Site().ned.east * 1000.0;
    tk.attitude = Site().attitude(Site().ned.east);
    wd::Signature& sig = ecs.get<wd::Signature>(target);
    sig.category = wd::category::kAir;
    sig.side = 1;
    sig.rcs = {5.0, 5.0, 5.0};
    ecs.get<wd::Health>(target).value = 1.0;
    world->run_until(world->tick() + static_cast<sim::Tick>(2.0 * sim::kBaseRateHz));
    CHECK(ecs.get<st::Site>(e).state == st::state::kTracking ||
          ecs.get<st::Site>(e).state == st::state::kEngaging);
    tk.ecef = Site().at(700.0) + Site().ned.east * 5000.0;  // out of visual range
    world->run_until(world->tick() + static_cast<sim::Tick>(0.3 * sim::kBaseRateHz));
    CHECK(ecs.get<st::Site>(e).state == st::state::kTracking ||
          ecs.get<st::Site>(e).state == st::state::kEngaging);
    tk.ecef = Site().at(700.0) + Site().ned.east * 1000.0;  // back in range
    world->run_until(world->tick() + static_cast<sim::Tick>(0.3 * sim::kBaseRateHz));
    CHECK(ecs.get<st::Site>(e).state == st::state::kTracking ||
          ecs.get<st::Site>(e).state == st::state::kEngaging);
    tk.ecef = Site().at(700.0) + Site().ned.east * 5000.0;
    world->run_until(world->tick() + static_cast<sim::Tick>(3.0 * sim::kBaseRateHz));
    CHECK(ecs.get<st::Site>(e).state == st::state::kSearching);
    CHECK(!ecs.get<st::Site>(e).track.valid());
}

VIPER_TEST("sites: engage gates on altitude, shots_at_track and shot interval") {
    // Positive control: same geometry with the gates open fires.
    SitesWorld open(library());
    (void)open.add_target(open.site.ned.north * 5000.0 + open.site.ned.down * -3000.0, {});
    open.run(4.0);
    CHECK(open.site_state().state == st::state::kTracking ||
          open.site_state().state == st::state::kEngaging);
    CHECK(open.munition_count() >= 1);

    // Altitude pair at the positive control's horizontal range:
    // just above altitude_min (100) fires, just below it does not.
    // (A just-below-altitude_max control cannot fire: the envelope
    // at 12 km altitude is inside the gate's range bound.)
    SitesWorld just_above(library());
    (void)just_above.add_target(
        just_above.site.ned.north * 5000.0 + just_above.site.ned.down * -150.0, {});
    just_above.run(4.0);
    CHECK(just_above.site_state().state == st::state::kTracking ||
          just_above.site_state().state == st::state::kEngaging);
    CHECK(just_above.munition_count() >= 1);

    SitesWorld low(library());
    (void)low.add_target(low.site.ned.north * 5000.0 + low.site.ned.down * -50.0, {});
    low.run(4.0);
    CHECK(low.site_state().state == st::state::kTracking);
    CHECK(low.munition_count() == 0);

    SitesWorld spent(library());
    (void)spent.add_target(spent.site.ned.north * 5000.0 + spent.site.ned.down * -3000.0, {});
    spent.run(1.5);
    CHECK(spent.site_state().state == st::state::kTracking);
    spent.site_of<st::Site>().shots_at_track = 2;
    spent.run(2.0);
    CHECK(spent.munition_count() == 0);

    SitesWorld interval(library());
    (void)interval.add_target(interval.site.ned.north * 5000.0 + interval.site.ned.down * -3000.0,
                              {});
    interval.run(1.5);
    interval.site_of<st::Site>().next_shot_tick =
        static_cast<std::uint32_t>(interval.world->tick()) + 100000;
    interval.run(2.0);
    CHECK(interval.munition_count() == 0);
}

VIPER_TEST("sites: loader rejects a missing key and an out-of-range hardness") {
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "viper-site-loader-test";
    fs::create_directories(dir);
    std::ofstream(dir / "site.csv")
        << "key,value,unit,page,status,basis\nweapon,0,mamba,,tuning,x\n";
    bool threw = false;
    try {
        (void)st::load_site_definition(dir);
    } catch (const std::runtime_error&) {
        threw = true;
    }
    CHECK(threw);
    std::ifstream in(data_dir() / "sites" / "mamba_battery" / "site.csv");
    std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const std::size_t at = text.find("hardness,1,");
    CHECK(at != std::string::npos);
    text.replace(at, std::string("hardness,1,").size(), "hardness,300,");
    std::ofstream(dir / "site.csv") << text;
    threw = false;
    try {
        (void)st::load_site_definition(dir);
    } catch (const std::runtime_error&) {
        threw = true;
    }
    CHECK(threw);
    fs::remove_all(dir);
}

VIPER_TEST("sites: a head-on inbound target gets a shot") {
    SitesWorld w(library());
    // Inbound at 250 m/s: launch_zone reports no finite r_max in
    // this geometry, which must not by itself refuse the shot.
    (void)w.add_target(w.site.ned.north * 8000.0 + w.site.ned.down * -3000.0,
                       w.site.ned.north * -250.0);
    for (int i = 0; i < 20 && w.munition_count() == 0; ++i) {
        w.run(0.5);
    }
    CHECK(w.munition_count() >= 1);
}

VIPER_TEST("sites: a NaN r_max for an out-of-reach target gets no shot") {
    SitesWorld w(library());
    // Fast crossing: launch_zone misses at its 1 km probe, so
    // r_max is NaN, yet the round cannot reach it at this range.
    // The gate must verify reachability instead of treating NaN
    // as unlimited range.
    const sim::Entity target = w.add_target(w.site.ned.east * 12000.0 + w.site.ned.down * -3000.0,
                                            w.site.ned.north * 700.0);
    w.run(3.0);
    CHECK(w.site_state().track.valid());
    CHECK(w.site_state().state == st::state::kTracking);
    CHECK(w.site_of<wd::Emitter>().on != 0);
    // Precondition: this geometry really does give a NaN r_max.
    const st::SiteDefinition& def = w.sites->definitions()[w.site_state().site_type];
    wd::Kinematics shooter = w.site_of<wd::Kinematics>();
    const wd::Kinematics tk = w.world->ecs().get<wd::Kinematics>(target);
    shooter.velocity = sim::normalized(tk.ecef - shooter.ecef) * def.muzzle_speed;
    const wp::LaunchZone zone =
        wp::launch_zone(w.lib[type_index(w.lib, "mamba")], w.env, shooter, tk);
    CHECK(!std::isfinite(zone.r_max));
    w.run(6.0);
    CHECK(w.munition_count() == 0);
}

VIPER_TEST("sites: empty rack with an empty store picks a new target") {
    SitesWorld w(library());
    sim::Entity target = w.add_target(w.site.ned.north * 5000.0 + w.site.ned.down * -3000.0, {});
    w.run(2.0);
    CHECK(w.site_state().state == st::state::kTracking);
    // Last round gone (kills its target), nothing in store: no
    // reload is possible, so the site must go back to Searching.
    w.site_of<st::Site>().rounds_ready = 0;
    w.site_of<st::Site>().rounds_stored = 0;
    w.world->ecs().destroy(target);
    w.run(3.0);  // coast expiry
    CHECK(w.site_state().state == st::state::kSearching);
    CHECK(!w.site_state().track.valid());
    const sim::SimId next = w.world->ecs().sim_id(
        w.add_target(w.site.ned.north * 5000.0 + w.site.ned.down * -3000.0, {}));
    w.run(0.3);
    CHECK(w.site_state().track == next);
}

VIPER_TEST("sites: empty rack with rounds in store reloads without a track, then picks") {
    SitesWorld w(library());
    sim::Entity target = w.add_target(w.site.ned.north * 5000.0 + w.site.ned.down * -3000.0, {});
    w.run(2.0);
    CHECK(w.site_state().state == st::state::kTracking);
    w.site_of<st::Site>().rounds_ready = 0;
    w.site_of<st::Site>().rounds_stored = 4;
    w.world->ecs().destroy(target);
    w.run(0.5);
    // Reloading must survive the lost track until reload_time ends;
    // resetting it re-entered with a fresh timer forever.
    CHECK(w.site_state().state == st::state::kReloading);
    w.run(11.0);
    CHECK(w.site_state().state == st::state::kSearching);
    CHECK(w.site_state().rounds_ready == 4 && w.site_state().rounds_stored == 0);
    const sim::SimId next = w.world->ecs().sim_id(
        w.add_target(w.site.ned.north * 5000.0 + w.site.ned.down * -3000.0, {}));
    w.run(0.3);
    CHECK(w.site_state().track == next);
}

VIPER_TEST("sites: terrain rising behind a slow target puts it in the notch") {
    SitesWorld w(library());
    const sim::Vec3 target_pos =
        w.site.at(0.0) + w.site.ned.north * 8000.0 + w.site.ned.down * -3000.0;
    (void)w.add_target(w.site.ned.north * 8000.0 + w.site.ned.down * -3000.0, {});
    w.run(2.0);
    CHECK(w.site_state().state == st::state::kTracking);
    // Raise terrain behind the (stationary, sub-notch-speed) target:
    // the track gate must reject it, coast, then drop the pick and
    // not re-pick it while the notch persists.
    w.ground.notch_behind = true;
    w.ground.notch_target = target_pos;
    w.run(0.5);
    CHECK(w.site_state().state == st::state::kTracking);  // coasting
    CHECK(w.site_of<wd::Emitter>().on == 0);
    w.run(3.0);
    CHECK(w.site_state().state == st::state::kSearching);
    CHECK(!w.site_state().track.valid());
    w.run(1.0);
    CHECK(!w.site_state().track.valid());  // search gate rejects it too
}

VIPER_TEST("sites: snapshots carry pick and coast timing") {
    SitesWorld a(library());
    a.run(1.0);  // no target yet: the pick must land on a non-zero tick
    (void)a.add_target(a.site.ned.north * 5000.0 + a.site.ned.down * -3000.0, {});
    a.run(1.2);  // picked, then promoted to Tracking (acquire_time)
    CHECK(a.site_state().state == st::state::kTracking);
    CHECK(a.site_state().track.valid());
    CHECK(a.site_state().pick_since_tick != 0);
    const std::vector<std::uint8_t> pick_bytes = sim::save_snapshot(*a.world);
    SitesWorld b(library());
    CHECK(sim::load_snapshot(*b.world, pick_bytes).ok);
    CHECK(b.world->state_hash() == a.world->state_hash());
    b.refresh_site_entity();
    CHECK(b.site_state().pick_since_tick == a.site_state().pick_since_tick);
    a.run(2.0);  // past reaction_time: both worlds fire their first shot
    b.run(2.0);
    CHECK(a.munition_count() >= 1);
    CHECK(b.munition_count() >= 1);
    CHECK(b.world->state_hash() == a.world->state_hash());
    CHECK(b.site_state().state == st::state::kTracking ||
          b.site_state().state == st::state::kEngaging);

    SitesWorld c(library());
    (void)c.add_target(c.site.ned.north * 8000.0 + c.site.ned.down * -3000.0, {});
    c.run(2.0);
    CHECK(c.site_state().state == st::state::kTracking);
    c.ground.blocked = true;
    c.run(0.5);  // mid-coast: coast_since_tick is set
    CHECK(c.site_state().state == st::state::kTracking);
    const std::vector<std::uint8_t> coast_bytes = sim::save_snapshot(*c.world);
    SitesWorld d(library());
    d.ground.blocked = true;  // the harness flag is not part of the snapshot
    CHECK(sim::load_snapshot(*d.world, coast_bytes).ok);
    CHECK(d.world->state_hash() == c.world->state_hash());
    c.run(3.0);
    d.run(3.0);
    d.refresh_site_entity();
    CHECK(d.world->state_hash() == c.world->state_hash());
    CHECK(d.site_state().state == st::state::kSearching);
}

VIPER_TEST("sites: collect_sites publishes kind 10") {
    SitesWorld w(library());
    std::vector<sim::EntityPose> poses;
    st::collect_sites(*w.world, poses);
    CHECK(poses.size() == 1);
    CHECK(poses[0].kind == wd::kind::kSite);
    CHECK(poses[0].id == w.site_id.value);
}
