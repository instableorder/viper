// W16 P2: ground objects, the imaging rail seeker and the TALON acceptance
// fly-outs, on the shipped TALON data.
#include "../weapons/reason_engine.hpp"
#include "guidance_test_support.hpp"

#include <viper/core/dmath.hpp>
#include <viper/flight/flight.hpp>
#include <viper/session/session.hpp>
#include <viper/targets/ground.hpp>
#include <viper/weapons/flyout.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/seeker.hpp>

#include <algorithm>
#include <array>
#include <cstdio>
#include <memory>
#include <optional>

using namespace viper;
namespace fl = viper::flight;
namespace tg = viper::targets;

namespace {

constexpr double kEarthRadius = 6371000.0;  // m, for placing by metres east
constexpr double kHeat = 20.0;
constexpr double kSize = 10.0;
constexpr std::uint8_t kHard = 2;
// The default shot: 1000 m up, level at 250 m/s due east, object 5 km out.
constexpr double kHeight = 1000.0;
constexpr double kSpeed = 250.0;
constexpr double kRange = 5000.0;

double epoch(int month, double hour) {
    return sim::days_since_j2000(2026, month, 15, hour);
}
const double kAfternoon = epoch(10, 16.5);

tg::GroundSpawn object_at(double east, double north = 0.0) {
    tg::GroundSpawn s;
    s.lat_deg = kLat + north / kEarthRadius / kDeg;
    s.lon_deg = kLon + east / (kEarthRadius * std::cos(kLat * kDeg)) / kDeg;
    s.size = kSize;
    s.heat = kHeat;
    s.side = 2;
    return s;
}

struct Shot {
    bool track_seen = false;
    sim::SimId tracked;
    double track_at = 0.0;  // s of flight at the first Track
    double time = 0.0;      // s of flight at the end
    double speed = 0.0;
    double best_closing = 0.0;
    sim::Vec3 end_point{};
    std::uint8_t end_reason = 0;
};

// Steps the world until the only munition is dead, watching its seeker.
Shot follow(sim::World& world, const sim::Vec3& aim) {
    Shot shot;
    sim::Entity round{};
    world.ecs().each<wp::MunitionBody>([&](sim::Entity e, wp::MunitionBody&) { round = e; });
    CHECK(!round.is_null());
    const sim::SimId id = world.ecs().sim_id(round);
    for (int i = 0; i < 90 * static_cast<int>(sim::kBaseRateHz); ++i) {
        world.step();
        const sim::Entity e = world.ecs().find(id);
        const wp::MunitionBody& b = world.ecs().get<wp::MunitionBody>(e);
        const wp::MunitionSeeker& sk = world.ecs().get<wp::MunitionSeeker>(e);
        if (!shot.track_seen && sk.state == wp::seeker_state::kTrack) {
            shot.track_seen = true;
            shot.tracked = sk.target;
            shot.track_at = b.s.age;
        }
        const sim::Vec3 rel = aim - b.s.ecef;
        shot.best_closing =
            std::max(shot.best_closing, sim::dot(b.s.velocity, rel) / sim::norm(rel));
        if (b.phase == wp::phase::kDead) {
            shot.time = b.s.age;
            shot.speed = b.s.speed;
            shot.end_point = b.s.ecef;
            shot.end_reason = b.end_reason;
            return shot;
        }
    }
    CHECK(false);  // never ended
    return shot;
}

// The weapon systems alone: a TALON released at a designated point without a
// lock, over a flat plane or `ground`.
struct TalonWorld {
    std::unique_ptr<sim::World> world = std::make_unique<sim::World>(21);
    wd::Environment env;
    std::unique_ptr<wp::SeekerSystem> seekers;
    std::unique_ptr<wp::GuidanceSystem> guidance;
    std::unique_ptr<wp::MunitionSystem> munitions;
    std::unique_ptr<wp::FuzeSystem> fuze;
    Site site;
    const wp::WeaponLibrary& lib = library();

    explicit TalonWorld(double epoch_days = kAfternoon, const sim::Ground* ground = nullptr,
                        bool dynamics = true) {
        sim::register_engine_components(world->ecs());
        wd::register_components(world->ecs());
        env.set_ground(ground);
        (void)wd::ensure_clock(world->ecs(), epoch_days);
        seekers = std::make_unique<wp::SeekerSystem>(*world, env, lib);
        if (dynamics) {
            guidance = std::make_unique<wp::GuidanceSystem>(*world, env, lib);
            munitions = std::make_unique<wp::MunitionSystem>(*world, env, lib);
            fuze = std::make_unique<wp::FuzeSystem>(*world, env, lib, *munitions);
        } else {
            wp::register_components(world->ecs());
        }
    }

    sim::Entity object(const tg::GroundSpawn& s) { return tg::spawn_ground_object(*world, env, s); }
    [[nodiscard]] sim::Vec3 position(sim::Entity e) const {
        return world->ecs().get<wd::Kinematics>(e).ecef;
    }
    [[nodiscard]] const wd::Health& health(sim::Entity e) const {
        return world->ecs().get<wd::Health>(e);
    }
    sim::SimId release(const sim::Vec3& aim, double height = kHeight, double speed = kSpeed) {
        wp::LaunchState ls;
        ls.ecef = site.at(height);
        ls.attitude = site.attitude(site.ned.east);
        ls.velocity = site.ned.east * speed;
        ls.launcher = sim::SimId{77};
        ls.side = 1;
        ls.aim_point = aim;
        ls.has_aim_point = true;
        return world->ecs().sim_id(wp::spawn_munition(*world, lib, type_of(lib, "talon"), ls));
    }
};

// The farthest slant range at which a TALON seeker 100 m up locks `object`
// (0: it does not lock even close in), by bisection on a frozen world.
double lock_range(const tg::GroundSpawn& object, double epoch_days = kAfternoon) {
    double slant = 0.0;
    const auto locks = [&](double east) {
        TalonWorld w(epoch_days, nullptr, false);
        tg::GroundSpawn s = object;
        s.lon_deg = object_at(east).lon_deg;
        const sim::Vec3 at = w.position(w.object(s));
        slant = sim::norm(at - w.site.at(100.0));
        const sim::SimId id = w.release(at, 100.0);
        w.world->ecs().get<wp::MunitionGuidance>(w.world->ecs().find(id)).aim_point = at;
        w.world->run_until(sim::kBaseRateHz);
        return w.world->ecs().get<wp::MunitionSeeker>(w.world->ecs().find(id)).state ==
               wp::seeker_state::kTrack;
    };
    double lo = 1500.0;
    double hi = 20000.0;
    if (!locks(lo)) {
        return 0.0;
    }
    CHECK(!locks(hi));
    for (int i = 0; i < 14; ++i) {
        const double mid = 0.5 * (lo + hi);
        (locks(mid) ? lo : hi) = mid;
    }
    (void)locks(lo);
    return slant;
}

// A jet carrying a TALON on the left tip (the merlin store), in a Session.
struct JetWorld {
    sim::World world{21};
    std::array<fl::StoreWeapon, 1> replace{{{fm::Store::kMerlin, "talon"}}};
    session::Session session;

    JetWorld() : session(world, data_dir(), nullptr, replace) {
        fl::Spawn spawn;
        spawn.lat_deg = kLat;
        spawn.lon_deg = kLon;
        spawn.heading_deg = 90.0;
        spawn.elevation = 0.0;
        spawn.altitude = kHeight;
        spawn.tas = kSpeed;
        spawn.epoch_days = kAfternoon;
        spawn.loadout[0] = fm::Store::kMerlin;
        session.flight.populate(world, spawn);
    }

    sim::Entity object(const tg::GroundSpawn& s) {
        return tg::spawn_ground_object(world, session.environment, s);
    }
    [[nodiscard]] sim::Vec3 position(sim::Entity e) const {
        return world.ecs().get<wd::Kinematics>(e).ecef;
    }
    void designate(const sim::Vec3& point) {
        world.ecs().each<fl::StoresControl, wd::Designation>(
            [&](sim::Entity, fl::StoresControl&, wd::Designation& d) {
                d.kind = wd::designation::kTrack;
                d.target = {};
                d.point_ecef = point;
            });
    }
    void arm() {
        CHECK(world.submit({world.tick(), fl::command::kMasterArm, 0, 1.0}));
        CHECK(world.submit({world.tick(), fl::command::kSelectStation, 0, 0.0}));
        world.run_until(world.tick() + sim::divisor(sim::RateGroup::Systems) + 1);
    }
    [[nodiscard]] fl::JetView view() const { return session.flight.view(world); }
    // True if a munition left.
    bool pickle() {
        CHECK(world.submit({world.tick(), fl::command::kRelease, 0, 1.0}));
        world.step();
        bool left = false;
        world.ecs().each<wp::MunitionBody>([&](sim::Entity, wp::MunitionBody&) { left = true; });
        return left;
    }
    [[nodiscard]] wp::MunitionSeeker seeker() const {
        wp::MunitionSeeker out{};
        world.ecs().each<wp::MunitionSeeker>(
            [&](sim::Entity, const wp::MunitionSeeker& sk) { out = sk; });
        return out;
    }
};

}  // namespace

// --- ground objects -------------------------------------------------------------

VIPER_TEST("talon: a ground object rests on the terrain with its signature and health") {
    const Site site;
    const CrestGround ridge(site, 4500, 120, 200, 500);
    TalonWorld w(kAfternoon, &ridge);
    // 4400 m is mid-slope on the windward face (4300-4500 m, 0-120 m up),
    // so a spawn that ignored the terrain height would stand 60 m off.
    tg::GroundSpawn s = object_at(4400.0);
    s.rcs = {3.0, 4.0, 5.0};
    s.hardness = kHard;
    const sim::Entity e = w.object(s);
    const wd::Kinematics& k = w.world->ecs().get<wd::Kinematics>(e);
    const wd::Signature& sig = w.world->ecs().get<wd::Signature>(e);
    CHECK(std::abs(w.env.height_above_ground(k.ecef) - 0.5) < 0.1);
    CHECK(sim::norm(k.velocity) == 0.0);
    CHECK(sim::norm(sim::rotate(k.attitude, {1.0, 0.0, 0.0}) - w.site.ned.north) < 1e-3);
    CHECK(sim::norm(sim::rotate(k.attitude, {0.0, 0.0, 1.0}) - w.env.down(k.ecef)) < 1e-9);
    CHECK(sig.category == wd::category::kGround);
    CHECK(sig.size == kSize);
    CHECK(sig.heat == kHeat);
    CHECK(sig.rcs == s.rcs);
    CHECK(sig.hardness == kHard);
    CHECK(sig.side == 2);
    CHECK(w.health(e).value == 100.0);
    CHECK(w.health(e).dead == 0);
}

// --- the rail path --------------------------------------------------------------

VIPER_TEST("talon: lock before launch in the open kills a soft object") {
    JetWorld j;
    const sim::Entity t = j.object(object_at(kRange));
    j.designate(j.position(t));
    j.arm();
    CHECK(j.view().seeker_locked);
    CHECK(j.view().shoot_cue);
    CHECK(j.pickle());
    CHECK(j.seeker().state == wp::seeker_state::kTrack);
    CHECK(j.seeker().target == j.world.ecs().sim_id(t));
    const Shot shot = follow(j.world, j.position(t));
    CHECK(shot.end_reason == wp::end_reason::kFuzed);
    CHECK(j.world.ecs().get<wd::Health>(t).dead != 0);
}

VIPER_TEST("talon: lock before launch damages a hard object without killing it") {
    JetWorld j;
    tg::GroundSpawn s = object_at(kRange);
    s.hardness = kHard;
    const sim::Entity t = j.object(s);
    j.designate(j.position(t));
    j.arm();
    CHECK(j.pickle());
    CHECK(j.seeker().state == wp::seeker_state::kTrack);
    (void)follow(j.world, j.position(t));
    const wd::Health& h = j.world.ecs().get<wd::Health>(t);
    CHECK(h.value < 100.0);
    CHECK(h.dead == 0);
}

VIPER_TEST("talon: of two objects 100 m apart the designated one is taken on the rail") {
    JetWorld j;
    tg::GroundSpawn other = object_at(kRange, 100.0);
    other.heat = 60.0;  // stronger, and created first
    const sim::Entity o = j.object(other);
    const sim::Entity t = j.object(object_at(kRange));
    j.designate(j.position(t));
    j.arm();
    CHECK(j.pickle());
    CHECK(j.seeker().target == j.world.ecs().sim_id(t));
    (void)follow(j.world, j.position(t));
    CHECK(j.world.ecs().get<wd::Health>(t).dead != 0);
    CHECK(j.world.ecs().get<wd::Health>(o).value == 100.0);
}

VIPER_TEST("talon: without a lock a designation releases and nothing else does") {
    JetWorld j;
    const Site site;
    j.arm();
    CHECK(!j.view().seeker_locked);
    CHECK(!j.view().shoot_cue);
    CHECK(!j.pickle());
    CHECK(j.view().refusal == fl::refusal::kNoLock);
    j.designate(site.at(0.0) + site.ned.east * kRange);
    j.world.run_until(j.world.tick() + sim::kBaseRateHz / 4);
    CHECK(!j.view().seeker_locked);
    CHECK(j.view().shoot_cue);
    CHECK(j.pickle());
    CHECK(j.seeker().state == wp::seeker_state::kSearch);
}

VIPER_TEST("talon: with lock_before_launch set the release needs the rail lock") {
    namespace fs = std::filesystem;
    const fs::path root = fs::temp_directory_path() / "viper_talon_lbl_test";
    fs::remove_all(root);
    fs::create_directories(root);
    for (const char* name : {"kestrel", "talon"}) {
        fs::copy(data_dir() / "weapons" / name, root / name, fs::copy_options::recursive);
    }
    std::stringstream text;
    text << std::ifstream(root / "talon" / "weapon.csv").rdbuf();
    std::string csv = text.str();
    const std::string from = "\nlock_before_launch,0,";
    const std::size_t at = csv.find(from);
    CHECK(at != std::string::npos);
    csv.replace(at, from.size(), "\nlock_before_launch,1,");
    std::ofstream(root / "talon" / "weapon.csv", std::ios::binary) << csv;

    JetWorld j;
    j.session.library = wp::WeaponLibrary(root);
    fs::remove_all(root);
    j.session.flight.arm(j.world, j.session.library, &j.session.events, j.replace);

    const Site site;
    j.designate(site.at(0.0) + site.ned.east * kRange);
    j.arm();
    CHECK(!j.view().shoot_cue);
    CHECK(!j.pickle());
    CHECK(j.view().refusal == fl::refusal::kNoLock);
    const sim::Entity t = j.object(object_at(kRange));
    j.world.run_until(j.world.tick() + sim::kBaseRateHz / 4);
    CHECK(j.view().shoot_cue);
    CHECK(j.pickle());
    CHECK(j.seeker().target == j.world.ecs().sim_id(t));
}

VIPER_TEST("talon: an object outside the rail cone does not lock before launch") {
    // 4000 m north of due east is about 0.7 rad off the jet's boresight,
    // beyond TALON's 0.3 rad max_off_boresight, though the object is
    // otherwise lockable (see the on-axis control below).
    JetWorld j;
    const sim::Entity t = j.object(object_at(5000.0, 4000.0));
    j.designate(j.position(t));
    j.arm();
    j.world.run_until(j.world.tick() + sim::kBaseRateHz / 4);
    CHECK(!j.view().seeker_locked);
    JetWorld control;
    const sim::Entity c = control.object(object_at(5100.0));
    control.designate(control.position(c));
    control.arm();
    control.world.run_until(control.world.tick() + sim::kBaseRateHz / 4);
    CHECK(control.view().seeker_locked);
}

// --- acceptance, after launch ---------------------------------------------------

VIPER_TEST("talon: an object behind a ridge is acquired late in flight and hit") {
    // The object sits on the valley floor behind the crest, so the line of
    // sight from the launch pose is masked. The designation is 200 m beyond
    // the object (inside the 500 m search radius), so the look-down angle
    // to the object keeps growing as the round closes and the mask clears
    // late, instead of the round settling onto the line that grazes the
    // crest. The acquisition fraction is crest-sensitive in this ground
    // model (102 m crest acquires at 0.54 of flight, 122 m never), so
    // the row is pinned at the searched 112 m crest; a crest-robust
    // geometry would need a second masking feature.
    const Site site;
    const CrestGround ridge(site, 4800, 112, 200, 150, 30, 300);
    TalonWorld w(kAfternoon, &ridge);
    const sim::Entity t = w.object(object_at(5100.0));
    sim::Vec3 aim = w.position(t) + w.site.ned.east * 200.0;
    sim::Vec3 up;
    aim -= up * ridge.height_above(aim, up);  // on the terrain, not 30 m under it
    CHECK(!w.env.line_of_sight(w.site.at(1500.0), w.position(t)));
    (void)w.release(aim, 1500.0, 197.0);
    const Shot shot = follow(*w.world, w.position(t));
    std::printf("  ridge: track at %.2f of %.2f s\n", shot.track_at, shot.time);
    CHECK(shot.track_seen);
    CHECK(shot.track_at >= shot.time * 2.0 / 3.0);
    CHECK(w.health(t).dead != 0);
}

VIPER_TEST("talon: with the object never visible the round hits the designated point") {
    TalonWorld w;
    tg::GroundSpawn s = object_at(kRange, 60.0);
    s.heat = library()[type_of(library(), "talon")]
                 .seeker.imaging.background[static_cast<std::size_t>(sim::SurfaceKind::Bare)];
    const sim::Entity t = w.object(s);
    const sim::Vec3 aim = w.site.at(0.0) + w.site.ned.east * kRange;
    (void)w.release(aim);
    const Shot shot = follow(*w.world, aim);
    std::printf("  designated point: miss %.2f m\n", sim::norm(shot.end_point - aim));
    CHECK(!shot.track_seen);
    CHECK(sim::norm(shot.end_point - aim) < 10.0);
    CHECK(w.health(t).value == 100.0);
}

VIPER_TEST("talon: after launch the designated one of two objects 100 m apart is taken") {
    TalonWorld w;
    tg::GroundSpawn other = object_at(kRange, 100.0);
    other.heat = 60.0;
    const sim::Entity o = w.object(other);
    const sim::Entity t = w.object(object_at(kRange));
    (void)w.release(w.position(t));
    const Shot shot = follow(*w.world, w.position(t));
    CHECK(shot.tracked == w.world->ecs().sim_id(t));
    CHECK(w.health(t).dead != 0);
    CHECK(w.health(o).value == 100.0);
}

// --- acceptance, lock ranges ----------------------------------------------------

VIPER_TEST("talon: a small object locks at a shorter range than a large one") {
    tg::GroundSpawn small = object_at(0.0);
    small.size = 3.0;
    tg::GroundSpawn large = object_at(0.0);
    large.size = 8.0;
    const double rs = lock_range(small);
    const double rl = lock_range(large);
    std::printf("  lock range: size 3 %.0f m, size 8 %.0f m\n", rs, rl);
    CHECK(std::abs(rs - 3000.0) < 10.0);
    CHECK(std::abs(rl - 8000.0) < 10.0);
}

VIPER_TEST("talon: a background of similar level never locks") {
    // TALON over bare ground: background 3, contrast needed 1. The binary
    // contrast gate means a similar background does not shorten the range,
    // it removes the lock: lock_range returns 0 when there is no lock even
    // at its 1500 m floor.
    tg::GroundSpawn similar = object_at(0.0);
    similar.heat = 3.2;
    const double cold = lock_range(object_at(5100.0));
    const double near = lock_range(similar);
    std::printf("  lock range: contrasting %.0f m, similar %.0f m\n", cold, near);
    CHECK(std::abs(cold - 10000.0) < 10.0);
    CHECK(near == 0.0);
}

VIPER_TEST("talon: lock range differs between the best and worst sun factor as the table says") {
    const auto& p = library()[type_of(library(), "talon")].seeker.imaging;
    TalonWorld w;
    const Site site;
    const sim::Vec3 up = w.env.down(site.at(0.0)) * -1.0;
    double best = 0.0;
    double worst = 0.0;
    double best_factor = -1.0;
    double worst_factor = 2.0;
    for (int minute = 0; minute < 24 * 60; ++minute) {
        const double days = epoch(6, minute / 60.0);
        sim::World clock{1};
        sim::register_engine_components(clock.ecs());
        wd::register_components(clock.ecs());
        (void)wd::ensure_clock(clock.ecs(), days);
        const double elevation =
            core::dm::asin(std::clamp(sim::dot(w.env.sun_direction(clock), up), -1.0, 1.0));
        const double factor = p.sun_factor(elevation);
        if (factor > best_factor) {
            best_factor = factor;
            best = days;
        }
        if (factor < worst_factor) {
            worst_factor = factor;
            worst = days;
        }
    }
    const double contrast = kHeat - p.background[static_cast<std::size_t>(sim::SurfaceKind::Bare)];
    CHECK(best_factor * contrast >= p.sensitivity);
    CHECK(worst_factor * contrast < p.sensitivity);
    const double at_best = lock_range(object_at(0.0), best);
    const double at_worst = lock_range(object_at(0.0), worst);
    std::printf("  lock range: factor %.3f %.0f m, factor %.3f %.0f m\n", best_factor, at_best,
                worst_factor, at_worst);
    CHECK(std::abs(at_best - kSize / p.min_angle) < 10.0);
    CHECK(at_worst == 0.0);
}

// --- acceptance, outside the launch zone ----------------------------------------

VIPER_TEST("talon: launched beyond the fly_out reach the round falls short") {
    // The reach is bisected from fly_out(...).reaches with the target on
    // the surface at each ground range: launch_zone cannot measure it for
    // a ground point, since its candidates ride the shooter-to-target line
    // and go underground past the surface crossing. Measured reach from
    // 300 m at 250 m/s: 7244 m, where the 2 g min_g_available floor binds
    // (the predictor arrives with less lift authority than the floor);
    // the live seeker homes further than the fixed-point predictor, so
    // the outside shot is 3000 m past the boundary, not 200.
    TalonWorld probe;
    const wp::WeaponDefinition& def = probe.lib[type_of(probe.lib, "talon")];
    wp::LaunchState ls;
    ls.ecef = probe.site.at(300.0);
    ls.velocity = probe.site.ned.east * kSpeed;
    ls.attitude = probe.site.attitude(probe.site.ned.east);
    const auto reaches_at = [&](double east) {
        wp::FlyoutTarget ft;
        ft.ecef = probe.site.at(0.0) + probe.site.ned.east * east;
        return wp::fly_out(def, probe.env, ls, ft).reaches;
    };
    CHECK(reaches_at(1500.0));
    CHECK(!reaches_at(20000.0));
    double lo = 1500.0;
    double hi = 20000.0;
    for (int i = 0; i < 16; ++i) {
        const double mid = 0.5 * (lo + hi);
        (reaches_at(mid) ? lo : hi) = mid;
    }
    const double reach = 0.5 * (lo + hi);
    std::printf("  fly_out reach %.0f m\n", reach);
    const double inside = reach - 200.0;
    const double outside = reach + 3000.0;
    CHECK(reaches_at(inside));
    CHECK(!reaches_at(outside));
    // Name the binding clause: just past the reach the predictor arrives
    // below the 2 g min_g_available floor, with a small miss.
    {
        wp::FlyoutTarget ft;
        ft.ecef = probe.site.at(0.0) + probe.site.ned.east * (reach + 200.0);
        const wp::FlyoutResult r = wp::fly_out(def, probe.env, ls, ft);
        std::printf("  past reach: g_available %.2f, miss %.1f m\n", r.g_available, r.miss);
        CHECK(r.g_available < def.limits.min_g_available);
    }
    {
        TalonWorld w;
        const sim::Entity t = w.object(object_at(inside));
        (void)w.release(w.position(t), 300.0);
        (void)follow(*w.world, w.position(t));
        CHECK(w.health(t).dead != 0);
    }
    TalonWorld w;
    const sim::Entity t = w.object(object_at(outside));
    (void)w.release(w.position(t), 300.0);
    const Shot shot = follow(*w.world, w.position(t));
    const double short_by = sim::norm(w.position(t) - shot.end_point);
    // The end is a ground burst, not an air burst: the end point stands on
    // the surface and the fuze ended as kFuzed (a GroundBurst, not a
    // proximity Burst in the air). That surface height, not the armed
    // flag, is what makes the derivation below name `ground`.
    const bool on_ground = std::abs(w.env.height_above_ground(shot.end_point)) < 5.0;
    std::printf("  end %u at %.1f s, %.0f m/s, short by %.0f m, on ground %d\n", shot.end_reason,
                shot.time, shot.speed, short_by, static_cast<int>(on_ground));
    CHECK(shot.end_reason == wp::end_reason::kFuzed);
    CHECK(on_ground);
    CHECK(short_by > 100.0);
    CHECK(w.health(t).value == 100.0);
    // The reason derivation names that `ground`, not `energy`: TALON's
    // 100 m/s min_speed equals the derivation's kTooSlowAtCaMs, so a round
    // coasting that slow ends as `slow`, which precedes `energy` — and
    // this round ends faster than that, on the ground.
    viper::scenario::reason::ReasonInput in;
    in.end_reason = shot.end_reason;
    in.best_closing = shot.best_closing;
    in.ca_speed = shot.speed;
    in.ground_impact = on_ground;
    CHECK(viper::scenario::reason::derive_reason(in) == "ground");
}
