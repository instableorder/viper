// W14 P1: GRAVEL (unguided gravity stores) and the release-cue maths.
#include "guidance_test_support.hpp"
#include "test_harness.hpp"

#include <viper/flight/f16_vehicle.hpp>
#include <viper/flight/flight.hpp>
#include <viper/fm/f16.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/weapons/release_cue.hpp>
#include <viper/world/environment.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <utility>
#include <vector>

using namespace viper;
namespace wp = viper::weapons;
namespace wd = viper::world;

// Sloping ground: geodetic height rises `rise_per_m` metres per metre east
// of the site origin.
class SlopeGround final : public sim::Ground {
public:
    explicit SlopeGround(const Site& site, double rise_per_m) : site_(site), rise_(rise_per_m) {}
    double height_above(const sim::Vec3& ecef, sim::Vec3& up_ecef) const override {
        const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
        up_ecef = -sim::geo::ned_frame(g.latitude, g.longitude).down;
        const double east_m = sim::dot(ecef - origin_, site_.ned.east);
        return g.height.si() - rise_ * east_m;
    }
    bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        sim::Vec3 up;
        if (height_above(a, up) < 0.0 || height_above(b, up) < 0.0) {
            return false;
        }
        for (int i = 1; i <= 16; ++i) {
            if (height_above(a + (b - a) * (static_cast<double>(i) / 17.0), up) < 0.0) {
                return false;
            }
        }
        return true;
    }
    sim::SurfaceKind surface_kind(const sim::Vec3& /*ecef*/) const override {
        return sim::SurfaceKind::Bare;
    }

private:
    Site site_;
    sim::Vec3 origin_ = site_.at(0.0);
    double rise_ = 0.0;
};

// A narrow ridge east of the site origin: ground rises `height` over
// `windward` metres, then drops back to flat over `lee` metres. A target
// just past the crest is masked: releases that hit the windward face land
// short of it and releases that clear the crest land well past it.
class RidgeGround final : public sim::Ground {
public:
    RidgeGround(const Site& site, double crest_east, double height, double windward, double lee)
        : site_(site), crest_(crest_east), height_(height), windward_(windward), lee_(lee) {}
    double height_above(const sim::Vec3& ecef, sim::Vec3& up_ecef) const override {
        const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
        up_ecef = -sim::geo::ned_frame(g.latitude, g.longitude).down;
        const double east_m = sim::dot(ecef - origin_, site_.ned.east);
        double elevation = 0.0;
        if (east_m > crest_ - windward_ && east_m < crest_) {
            elevation = height_ * (east_m - (crest_ - windward_)) / windward_;
        } else if (east_m >= crest_ && east_m < crest_ + lee_) {
            elevation = height_ * (1.0 - (east_m - crest_) / lee_);
        }
        return g.height.si() - elevation;
    }
    bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        sim::Vec3 up;
        if (height_above(a, up) < 0.0 || height_above(b, up) < 0.0) {
            return false;
        }
        for (int i = 1; i <= 16; ++i) {
            if (height_above(a + (b - a) * (static_cast<double>(i) / 17.0), up) < 0.0) {
                return false;
            }
        }
        return true;
    }
    sim::SurfaceKind surface_kind(const sim::Vec3& /*ecef*/) const override {
        return sim::SurfaceKind::Bare;
    }

private:
    Site site_;
    sim::Vec3 origin_ = site_.at(0.0);
    double crest_ = 0.0;
    double height_ = 0.0;
    double windward_ = 0.0;
    double lee_ = 0.0;
};

// A world with only the munition dynamics, over an arbitrary ground.
struct BombWorld {
    std::unique_ptr<sim::World> world;
    std::unique_ptr<sim::Ground> ground;
    wd::Environment env;
    std::unique_ptr<wp::MunitionSystem> munitions;
    Site site;

    explicit BombWorld(std::unique_ptr<sim::Ground> g = nullptr) {
        ground = std::move(g);
        env = ground ? wd::Environment(*ground, fm::Atmosphere{}) : wd::Environment{};
        world = std::make_unique<sim::World>(21);
        sim::register_engine_components(world->ecs());
        wd::register_components(world->ecs());
        wp::register_components(world->ecs());
        munitions = std::make_unique<wp::MunitionSystem>(*world, env, library());
    }
};

wp::LaunchState bomb_launch(const Site& site, double height, const sim::Vec3& forward,
                            double speed) {
    wp::LaunchState ls;
    ls.ecef = site.at(height);
    ls.attitude = site.attitude(forward);
    ls.velocity = sim::normalized(forward) * speed;
    ls.launcher = sim::SimId{77};
    ls.side = 1;
    return ls;
}

wd::Kinematics jet_of(const wp::LaunchState& ls) {
    wd::Kinematics k;
    k.ecef = ls.ecef;
    k.velocity = ls.velocity;
    k.attitude = ls.attitude;
    return k;
}

sim::Vec3 live_crossing(BombWorld& w, sim::SimId id, double max_s) {
    sim::Vec3 above{};
    sim::Vec3 below{};
    bool have_above = false;
    const sim::Tick end = w.world->tick() + static_cast<sim::Tick>(max_s * sim::kBaseRateHz);
    while (w.world->tick() < end) {
        w.world->step();
        const wp::MunitionBody& b = w.world->ecs().get<wp::MunitionBody>(w.world->ecs().find(id));
        if (b.phase == wp::phase::kDead) {
            below = b.s.ecef;
            break;
        }
        above = b.s.ecef;
        have_above = true;
    }
    CHECK(have_above);
    const double h0 = w.env.height_above_ground(above);
    const double h1 = w.env.height_above_ground(below);
    const double t = h0 - h1 > 0.0 ? h0 / (h0 - h1) : 0.0;
    return above + (below - above) * t;
}

VIPER_TEST("bombs: predict_impact vs live fall, three speed/altitude pairs (flat)") {
    for (const auto& [speed, height] :
         {std::pair{150.0, 1000.0}, {250.0, 2000.0}, {350.0, 4000.0}}) {
        BombWorld w;
        const auto& lib = library();
        const std::uint16_t type = type_of(lib, "gravel_medium");
        const wp::LaunchState ls = bomb_launch(w.site, height, w.site.ned.east, speed);
        const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(*w.world, lib, type, ls));
        const sim::Vec3 live = live_crossing(w, id, 120.0);
        const wp::ImpactPrediction p = wp::predict_impact(lib[type], w.env, jet_of(ls), ls.ecef);
        CHECK(p.valid);
        CHECK(p.time_of_fall > 0.0);
        CHECK(sim::norm(p.point_ecef - live) <= 5.0);
    }
}

VIPER_TEST("bombs: predict_impact vs live fall in a 20 kt crosswind") {
    BombWorld w;
    w.env.atmosphere().wind_ned = {-20.0 * (1852.0 / 3600.0), 0.0, 0.0};  // blowing south
    const auto& lib = library();
    const std::uint16_t type = type_of(lib, "gravel_medium");
    const wp::LaunchState ls = bomb_launch(w.site, 2000.0, w.site.ned.east, 250.0);
    const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(*w.world, lib, type, ls));
    const sim::Vec3 live = live_crossing(w, id, 120.0);
    const wp::ImpactPrediction p = wp::predict_impact(lib[type], w.env, jet_of(ls), ls.ecef);
    CHECK(p.valid);
    CHECK(sim::norm(p.point_ecef - live) <= 5.0);
}

VIPER_TEST("bombs: predict_impact vs live fall in a 30 degree dive") {
    BombWorld w;
    const auto& lib = library();
    const std::uint16_t type = type_of(lib, "gravel_medium");
    const double c = std::cos(30.0 * 3.141592653589793 / 180.0);
    const double s = std::sin(30.0 * 3.141592653589793 / 180.0);
    const sim::Vec3 forward = w.site.ned.east * c + w.site.ned.down * s;
    const wp::LaunchState ls = bomb_launch(w.site, 3000.0, forward, 300.0);
    const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(*w.world, lib, type, ls));
    const sim::Vec3 live = live_crossing(w, id, 120.0);
    const wp::ImpactPrediction p = wp::predict_impact(lib[type], w.env, jet_of(ls), ls.ecef);
    CHECK(p.valid);
    CHECK(sim::norm(p.point_ecef - live) <= 5.0);
}

VIPER_TEST("bombs: sloping terrain — cue on the surface, live within 10 m") {
    BombWorld w(std::make_unique<SlopeGround>(Site{}, 0.02));
    const auto& lib = library();
    const std::uint16_t type = type_of(lib, "gravel_medium");
    const wp::LaunchState ls = bomb_launch(w.site, 2000.0, w.site.ned.east, 250.0);
    const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(*w.world, lib, type, ls));
    const sim::Vec3 live = live_crossing(w, id, 120.0);
    const wp::ImpactPrediction p = wp::predict_impact(lib[type], w.env, jet_of(ls), ls.ecef);
    CHECK(p.valid);
    CHECK(std::abs(w.env.height_above_ground(p.point_ecef)) < 1.0);
    CHECK(sim::norm(p.point_ecef - live) <= 10.0);
}

VIPER_TEST("bombs: high-drag lands shorter with a larger jet-to-burst distance") {
    BombWorld w;
    const auto& lib = library();
    const wp::LaunchState ls = bomb_launch(w.site, 1500.0, w.site.ned.east, 250.0);
    double range[2];
    double jet_dist[2];
    for (int i = 0; i < 2; ++i) {
        const std::uint16_t type = type_of(lib, i == 0 ? "gravel_medium" : "gravel_high_drag");
        const sim::Tick start = w.world->tick();
        const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(*w.world, lib, type, ls));
        const sim::Vec3 live = live_crossing(w, id, 120.0);
        const double elapsed = static_cast<double>(w.world->tick() - start) / sim::kBaseRateHz;
        range[i] = sim::dot(live - ls.ecef, w.site.ned.east);
        jet_dist[i] = sim::norm(ls.ecef + ls.velocity * elapsed - live);
    }
    CHECK(range[1] < range[0]);
    CHECK(jet_dist[1] > jet_dist[0]);
}

namespace {

using fm::Store;
using Loadout = std::array<Store, fm::kStations>;
constexpr Loadout four(Store s) {
    return {s, s, Store::kNone, Store::kNone, Store::kNone, Store::kNone, Store::kNone, s, s};
}

// The test_stores Rig pattern: a jet in a Session, armed with the library
// and munition system, so releases go through F16Vehicle::release and the
// ripple through StoresControl.
struct Rig {
    sim::World world{0x57A6};
    std::vector<flight::StoreWeapon> replace{{Store::kMerlin, "gravel_medium"}};
    session::Session session;

    Rig(const Loadout& loadout,
        std::vector<flight::StoreWeapon> rep = {{Store::kMerlin, "gravel_medium"}},
        bool populate = true)
        : replace(std::move(rep)), session(world, data_dir(), nullptr, replace) {
        if (populate) {
            flight::Spawn spawn;
            spawn.loadout = loadout;
            spawn.lat_deg = 36.5;
            spawn.lon_deg = -115.5;
            spawn.altitude = 3000.0;
            spawn.tas = 200.0;
            session.flight.populate(world, spawn);
        }
    }
    void run(sim::Tick ticks) { world.run_until(world.tick() + ticks); }
    // The cue cache refreshes on Systems ticks with world.tick() % 20 == 0.
    void run_to_cue() {
        while (world.tick() % 20 != 0) {
            run(1);
        }
        run(1);  // step through the gated tick
    }
    void send(sim::CommandType type, std::uint32_t target, double value) {
        CHECK(world.submit({world.tick(), type, target, value}));
    }
    [[nodiscard]] flight::JetView view() const { return session.flight.view(world); }
    [[nodiscard]] std::size_t munition_count() const {
        std::size_t n = 0;
        world.ecs().each_chunk<wp::MunitionBody>(
            [&](std::uint32_t k, const sim::Entity*, const wp::MunitionBody*) { n += k; });
        return n;
    }
};

void arm_and_select(Rig& r, std::uint32_t station) {
    r.send(flight::command::kMasterArm, 0, 1.0);
    r.send(flight::command::kSelectStation, station, 0.0);
}

}  // namespace

VIPER_TEST("bombs: ripple of four through kRelease spaced by ground speed x 0.25 s") {
    Rig r(four(Store::kMerlin));
    arm_and_select(r, 0);
    r.run(10);
    const fm::F16& jet = r.session.flight.jet();
    const sim::Vec3 ground_velocity = jet.state().velocity;
    const double speed = sim::norm(ground_velocity);
    const sim::Vec3 forward = ground_velocity * (1.0 / speed);
    CHECK(speed > 0.0);
    r.send(flight::command::kRelease, 4, 1.0);  // four stores in this press
    for (std::uint32_t i = 0; i < 5 * flight::kRippleTicks && r.munition_count() < 4; ++i) {
        r.run(1);
    }
    CHECK(r.munition_count() == 4);
    // Fly all four to death together, interpolating each ground crossing
    // against the flat plane at the spawn elevation (570 m).
    wd::Environment env;
    env.set_flat_elevation(570.0);
    std::map<sim::SimId, sim::Vec3> previous;
    std::map<sim::SimId, sim::Vec3> impacts;
    for (sim::Tick t = 0; t < 120 * sim::kBaseRateHz && impacts.size() < 4; ++t) {
        r.run(1);
        r.world.ecs().each<wp::MunitionBody>([&](sim::Entity e, const wp::MunitionBody& b) {
            const sim::SimId id = r.world.ecs().sim_id(e);
            if (impacts.contains(id)) {
                return;
            }
            if (b.phase == wp::phase::kDead) {
                sim::Vec3 impact = b.s.ecef;
                const auto it = previous.find(id);
                if (it != previous.end()) {
                    const double h0 = env.height_above_ground(it->second);
                    const double h1 = env.height_above_ground(b.s.ecef);
                    if (h0 - h1 > 0.0) {
                        impact = it->second + (b.s.ecef - it->second) * (h0 / (h0 - h1));
                    }
                }
                impacts[id] = impact;
            } else {
                previous[id] = b.s.ecef;
            }
        });
    }
    CHECK(impacts.size() == 4);
    std::vector<sim::Vec3> sorted;
    for (const auto& [id, impact] : impacts) {
        sorted.push_back(impact);
    }
    std::sort(sorted.begin(), sorted.end(), [&](const sim::Vec3& a, const sim::Vec3& b) {
        return sim::dot(a, forward) < sim::dot(b, forward);
    });
    for (std::size_t i = 1; i < sorted.size(); ++i) {
        const double spacing = sim::dot(sorted[i] - sorted[i - 1], forward);
        CHECK(std::abs(spacing - speed * 0.25) <= 0.10 * speed * 0.25);
    }
}

VIPER_TEST("bombs: JetView impact_point is populated by Flight::view and moves with the jet") {
    Rig r(four(Store::kMerlin));
    arm_and_select(r, 0);
    // Roll for a second so the station's rotation term makes its velocity
    // differ materially from the CG's: restoring the CG velocity in the
    // cue would miss the station-velocity prediction below by far more
    // than the 10 m tolerance.
    for (int i = 0; i < 400; ++i) {
        r.send(flight::command::kAxis, flight::axis::kRoll, 1.0);
        r.run(1);
    }
    r.send(flight::command::kAxis, flight::axis::kRoll, 1.0);
    r.run_to_cue();
    const flight::JetView v = r.view();
    CHECK(v.impact_valid);
    // Near the cue for the selected station's state, not hand-filled.
    const fm::F16& jet = r.session.flight.jet();
    wd::Kinematics kin;
    r.world.ecs().each<wd::Kinematics>([&](sim::Entity, const wd::Kinematics& k) { kin = k; });
    const fm::F16::StationState at = jet.station_state(v.selected_station);
    wd::Kinematics station_kin = kin;
    station_kin.velocity = at.velocity;
    wd::Environment env;
    env.set_flat_elevation(570.0);
    const wp::ImpactPrediction want =
        wp::predict_impact(r.session.library[type_of(r.session.library, "gravel_medium")], env,
                           station_kin, at.position);
    CHECK(want.valid);
    CHECK(sim::norm(v.impact_point - want.point_ecef) <= 10.0);
    // Between cue ticks the cache is stale: Systems ticks pass but the
    // point does not move, so removing the 20 Hz gate would fail this.
    r.run(8);
    const flight::JetView stale = r.view();
    CHECK(stale.impact_valid);
    CHECK(stale.impact_point.x == v.impact_point.x);
    CHECK(stale.impact_point.y == v.impact_point.y);
    CHECK(stale.impact_point.z == v.impact_point.z);
    // Half a second on: the point has moved with the (now banked) jet.
    r.run(200);
    const flight::JetView moved = r.view();
    CHECK(moved.impact_valid);
    CHECK(sim::norm(moved.impact_point - v.impact_point) > 10.0);
    // No station selected: invalid.
    r.send(flight::command::kSelectStation, 2, 0.0);
    r.run_to_cue();
    CHECK(!r.view().impact_valid);
    // A guided store: invalid.
    Loadout one{};
    one[0] = Store::kMerlin;
    Rig g(one, {{Store::kMerlin, "kestrel"}});
    arm_and_select(g, 0);
    g.run_to_cue();
    CHECK(!g.view().impact_valid);
    // A snapshot restore refreshes the cache at once.
    Rig s(four(Store::kMerlin));
    arm_and_select(s, 0);
    s.run_to_cue();
    CHECK(s.view().impact_valid);
    const sim::Vec3 before = s.view().impact_point;
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(s.world);
    Rig restored(four(Store::kMerlin), {{Store::kMerlin, "gravel_medium"}}, false);
    CHECK(sim::load_snapshot(restored.world, bytes).ok);
    CHECK(restored.view().impact_valid);
    CHECK(sim::norm(restored.view().impact_point - before) <= 10.0);
}

VIPER_TEST("bombs: time_to_release lands within 10 m, and is negative when past") {
    BombWorld w;
    const auto& lib = library();
    const std::uint16_t type = type_of(lib, "gravel_medium");
    const wp::LaunchState ls = bomb_launch(w.site, 2000.0, w.site.ned.east, 250.0);
    const wd::Kinematics jet = jet_of(ls);
    const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 6000.0;
    const double t = wp::time_to_release(lib[type], w.env, jet, target);
    CHECK(t > 0.0 && t < 60.0);
    wp::LaunchState delayed = ls;
    delayed.ecef = ls.ecef + ls.velocity * t;
    const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(*w.world, lib, type, delayed));
    CHECK(sim::norm(live_crossing(w, id, 120.0) - target) <= 10.0);
    // A target already behind the release point: negative.
    const double past =
        wp::time_to_release(lib[type], w.env, jet, w.site.at(0.0) + w.site.ned.east * 500.0);
    CHECK(past < 0.0);
}

VIPER_TEST("bombs: time_to_release is NaN beyond the horizon, in a dive, and for guided") {
    BombWorld w;
    const auto& lib = library();
    const wp::LaunchState ls = bomb_launch(w.site, 2000.0, w.site.ned.east, 250.0);
    const wd::Kinematics jet = jet_of(ls);
    // 40 km ahead: no release within the 60 s horizon lands there.
    CHECK(std::isnan(wp::time_to_release(lib[type_of(lib, "gravel_medium")], w.env, jet,
                                         w.site.at(0.0) + w.site.ned.east * 40000.0)));
    // A 30 degree dive from 3000 m: future releases go below the ground
    // and must not be accepted as underground "impacts".
    const double c = std::cos(30.0 * 3.141592653589793 / 180.0);
    const double s = std::sin(30.0 * 3.141592653589793 / 180.0);
    const wp::LaunchState dive =
        bomb_launch(w.site, 3000.0, w.site.ned.east * c + w.site.ned.down * s, 300.0);
    CHECK(std::isnan(wp::time_to_release(lib[type_of(lib, "gravel_medium")], w.env, jet_of(dive),
                                         w.site.at(0.0) + w.site.ned.east * 8000.0)));
    // Guided definitions have no spot in the signature.
    CHECK(std::isnan(wp::time_to_release(lib[type_of(lib, "kestrel")], w.env, jet,
                                         w.site.at(0.0) + w.site.ned.east * 6000.0)));
}

VIPER_TEST("bombs: time_to_release is NaN for a target masked by a ridge") {
    // 100 m ridge, crest 3000 m east, steep 20 m lee face; the target 150 m
    // past the crest sits in the gap between releases hitting the ridge and
    // releases clearing it, so no release lands within 10 m of it. A sign
    // change across the jump must not be accepted as a root.
    BombWorld w(std::make_unique<RidgeGround>(Site{}, 3000.0, 100.0, 200.0, 20.0));
    const auto& lib = library();
    const wp::LaunchState ls = bomb_launch(w.site, 300.0, w.site.ned.east, 250.0);
    const double t = wp::time_to_release(lib[type_of(lib, "gravel_medium")], w.env, jet_of(ls),
                                         w.site.at(0.0) + w.site.ned.east * 3150.0);
    CHECK(std::isnan(t));
}

VIPER_TEST("bombs: predict_impact is invalid for a guided definition") {
    BombWorld w;
    const auto& lib = library();
    const wp::LaunchState ls = bomb_launch(w.site, 2000.0, w.site.ned.east, 250.0);
    CHECK(!wp::predict_impact(lib[type_of(lib, "kestrel")], w.env, jet_of(ls), ls.ecef).valid);
}

VIPER_TEST("bombs: JetView impact blends only when both ticks are valid") {
    flight::JetView a;
    flight::JetView b;
    a.impact_point = {0, 0, 0};
    b.impact_point = {100, 0, 0};
    a.impact_valid = true;
    b.impact_valid = true;
    CHECK(flight::JetView::lerp(a, b, 0.5).impact_point.x == 50.0);
    b.impact_valid = false;
    const flight::JetView v = flight::JetView::lerp(a, b, 0.5);
    CHECK(v.impact_point.x == 100.0);  // snapped to b
    CHECK(!v.impact_valid);
}
