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
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/weapons/release_cue.hpp>
#include <viper/weapons/seeker.hpp>
#include <viper/world/environment.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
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

constexpr std::uint32_t kRippleTicks = sim::kBaseRateHz / 4;  // every ripple_interval: 0.25 s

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
    for (std::uint32_t i = 0; i < 5 * kRippleTicks && r.munition_count() < 4; ++i) {
        r.run(1);
    }
    CHECK(r.munition_count() == 4);
    // Fly all four to death together, interpolating each ground crossing
    // against the flat plane at the spawn elevation (570 m).
    wd::Environment env;
    env.set_flat_elevation(570.0);
    std::map<sim::SimId, sim::Vec3> previous;
    std::map<sim::SimId, sim::Vec3> impacts;
    for (sim::Tick t = 0; t < static_cast<sim::Tick>(120) * sim::kBaseRateHz && impacts.size() < 4;
         ++t) {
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
    sorted.reserve(impacts.size());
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

// --- W14 P2: BEAM laser seeker ---
// A world with the full weapons chain (seekers before guidance before
// dynamics) over flat ground or a supplied ground.
struct BeamWorld {
    std::unique_ptr<sim::World> world;
    std::unique_ptr<sim::Ground> ground;
    wd::Environment env;
    std::unique_ptr<wp::SeekerSystem> seekers;
    std::unique_ptr<wp::GuidanceSystem> guidance;
    std::unique_ptr<wp::MunitionSystem> munitions;
    sim::EventBuffer events;
    Site site;
    sim::Tick last_flight_ticks = 0;
    // The ground point `east`/`north` metres from the site origin, projected
    // onto the actual ground (geodetic height = ground elevation there): a
    // tangent-plane point floats above the curved ground by d^2/2R, which
    // masquerades as overshoot in the basket measurement.
    sim::Vec3 surface(double east, double north = 0.0) const {
        sim::Vec3 p = site.at(0.0) + site.ned.east * east + site.ned.north * north;
        for (int i = 0; i < 4; ++i) {
            sim::Vec3 up;
            const double h = env.ground().height_above(p, up);
            if (std::abs(h) < 1e-9) {
                break;
            }
            p -= up * h;
        }
        return p;
    }

    explicit BeamWorld(std::unique_ptr<sim::Ground> g = nullptr) {
        ground = std::move(g);
        env = ground ? wd::Environment(*ground, fm::Atmosphere{}) : wd::Environment{};
        world = std::make_unique<sim::World>(21);
        sim::register_engine_components(world->ecs());
        wd::register_components(world->ecs());
        wp::register_components(world->ecs());
        seekers = std::make_unique<wp::SeekerSystem>(*world, env, library());
        guidance = std::make_unique<wp::GuidanceSystem>(*world, env, library());
        munitions = std::make_unique<wp::MunitionSystem>(*world, env, library());
        guidance->set_event_sink(&events);
        munitions->set_event_sink(&events);
    }
    // Scripted designation (tests only): an entity with Kinematics, Emitter
    // {kLaser, on} and Designation {kLaserSpot, point_ecef}. Returns the
    // entity; tests flip Emitter.on or move Designation.point_ecef.
    sim::Entity designator(const sim::Vec3& pos, const sim::Vec3& spot) {
        const sim::Entity e = world->ecs().create<wd::Kinematics, wd::Emitter, wd::Designation>();
        wd::Kinematics& k = world->ecs().get<wd::Kinematics>(e);
        k.ecef = pos;
        wd::Emitter& em = world->ecs().get<wd::Emitter>(e);
        em.kind = wd::emitter::kLaser;
        em.on = 1;
        wd::Designation& d = world->ecs().get<wd::Designation>(e);
        d.kind = wd::designation::kLaserSpot;
        d.point_ecef = spot;
        return e;
    }
    // Fly until dead (or max_s), calling script(ticks_elapsed) before each
    // step and recording whether the seeker ever entered Track. Returns the
    // ground-crossing-interpolated impact point.
    sim::Vec3 fly(sim::SimId id, double max_s, const std::function<void(sim::Tick)>& script) {
        sim::Vec3 above{};
        sim::Vec3 below{};
        bool have_above = false;
        bool dead = false;
        const sim::Tick start = world->tick();
        const sim::Tick end = start + static_cast<sim::Tick>(max_s * sim::kBaseRateHz);
        while (world->tick() < end) {
            script(world->tick() - start);
            world->step();
            const wp::MunitionBody& b = world->ecs().get<wp::MunitionBody>(world->ecs().find(id));
            if (b.phase == wp::phase::kDead) {
                below = b.s.ecef;
                dead = true;
                break;
            }
            above = b.s.ecef;
            have_above = true;
        }
        // A mid-air death (e.g. a self-destruct) is not an impact: the
        // round must have died on the ground, or the interpolated point
        // would masquerade as a ground impact.
        CHECK(dead);
        CHECK(have_above);
        last_flight_ticks = world->tick() - start;
        const double h0 = env.height_above_ground(above);
        const double h1 = env.height_above_ground(below);
        CHECK(h1 <= 1.0);
        return above + (below - above) * (h0 - h1 > 0.0 ? h0 / (h0 - h1) : 0.0);
    }
};

VIPER_TEST("bombs: BEAM held spot within 3 m, both weapons") {
    for (const char* name : {"beam_light", "beam_heavy"}) {
        BeamWorld w;
        const sim::Vec3 spot = w.surface(3000.0);
        w.designator(w.site.at(1500.0) - w.site.ned.east * 1000.0, spot);
        const sim::SimId id = w.world->ecs().sim_id(
            wp::spawn_munition(*w.world, library(), type_of(library(), name),
                               bomb_launch(w.site, 1500.0, w.site.ned.east, 250.0), &w.events));
        const sim::Vec3 impact = w.fly(id, 120.0, [](sim::Tick) {});
        CHECK(sim::norm(impact - spot) <= 3.0);
    }
}

VIPER_TEST("bombs: BEAM designator off 5 s before impact misses by ballistic error") {
    BeamWorld held;
    const sim::Vec3 spot = held.surface(3800.0);
    held.designator(held.site.at(1500.0) - held.site.ned.east * 1000.0, spot);
    const sim::SimId held_id = held.world->ecs().sim_id(wp::spawn_munition(
        *held.world, library(), type_of(library(), "beam_light"),
        bomb_launch(held.site, 1500.0, held.site.ned.east, 250.0), &held.events));
    const double held_err = sim::norm(held.fly(held_id, 120.0, [](sim::Tick) {}) - spot);
    CHECK(held_err <= 3.0);
    const sim::Tick off_at = held.last_flight_ticks - static_cast<sim::Tick>(5) * sim::kBaseRateHz;

    BeamWorld off;
    const sim::Entity des = off.designator(off.site.at(1500.0) - off.site.ned.east * 1000.0, spot);
    const sim::SimId id = off.world->ecs().sim_id(
        wp::spawn_munition(*off.world, library(), type_of(library(), "beam_light"),
                           bomb_launch(off.site, 1500.0, off.site.ned.east, 250.0), &off.events));
    bool switched = false;
    bool tracked_at_switch = false;
    const sim::Vec3 impact = off.fly(id, 120.0, [&](sim::Tick elapsed) {
        if (!switched && elapsed >= off_at) {
            tracked_at_switch =
                off.world->ecs().get<wp::MunitionSeeker>(off.world->ecs().find(id)).state ==
                wp::seeker_state::kTrack;
            off.world->ecs().get<wd::Emitter>(des).on = 0;
            switched = true;
        }
    });
    CHECK(switched);
    CHECK(tracked_at_switch);
    // The loss is recorded as masked (no spot exists), not kFov.
    CHECK(off.world->ecs().get<wp::MunitionSeeker>(off.world->ecs().find(id)).loss_cause ==
          wp::loss_cause::kMasked);
    const double off_err = sim::norm(impact - spot);
    CHECK(off_err > held_err + 10.0);
}

VIPER_TEST("bombs: BEAM designator off 8 s before impact still reaches the ground") {
    // Pins the self_destruct_after_loss fix: with the old 2 s value the
    // bomb would be deleted 3 s (memory_time) + 2 s = 5 s after switch-off,
    // about 3 s before impact; fly() asserts a ground death, so a mid-air
    // deletion fails here.
    BeamWorld held;
    const sim::Vec3 spot = held.surface(3800.0);
    held.designator(held.site.at(1500.0) - held.site.ned.east * 1000.0, spot);
    const sim::SimId held_id = held.world->ecs().sim_id(wp::spawn_munition(
        *held.world, library(), type_of(library(), "beam_light"),
        bomb_launch(held.site, 1500.0, held.site.ned.east, 250.0), &held.events));
    const double held_err = sim::norm(held.fly(held_id, 120.0, [](sim::Tick) {}) - spot);
    CHECK(held_err <= 3.0);
    const sim::Tick off_at = held.last_flight_ticks - static_cast<sim::Tick>(8) * sim::kBaseRateHz;

    BeamWorld off;
    const sim::Entity des = off.designator(off.site.at(1500.0) - off.site.ned.east * 1000.0, spot);
    const sim::SimId id = off.world->ecs().sim_id(
        wp::spawn_munition(*off.world, library(), type_of(library(), "beam_light"),
                           bomb_launch(off.site, 1500.0, off.site.ned.east, 250.0), &off.events));
    bool switched = false;
    bool tracked_at_switch = false;
    const sim::Vec3 impact = off.fly(id, 120.0, [&](sim::Tick elapsed) {
        if (!switched && elapsed >= off_at) {
            tracked_at_switch =
                off.world->ecs().get<wp::MunitionSeeker>(off.world->ecs().find(id)).state ==
                wp::seeker_state::kTrack;
            off.world->ecs().get<wd::Emitter>(des).on = 0;
            switched = true;
        }
    });
    CHECK(switched);
    CHECK(tracked_at_switch);
    CHECK(sim::norm(impact - spot) > held_err + 10.0);
}

VIPER_TEST("bombs: BEAM spot moved 200 m in the last 3 s misses") {
    BeamWorld held;
    const sim::Vec3 spot = held.surface(3800.0);
    held.designator(held.site.at(1500.0) - held.site.ned.east * 1000.0, spot);
    const sim::SimId held_id = held.world->ecs().sim_id(wp::spawn_munition(
        *held.world, library(), type_of(library(), "beam_light"),
        bomb_launch(held.site, 1500.0, held.site.ned.east, 250.0), &held.events));
    CHECK(sim::norm(held.fly(held_id, 120.0, [](sim::Tick) {}) - spot) <= 3.0);
    const sim::Tick move_at = held.last_flight_ticks - static_cast<sim::Tick>(3) * sim::kBaseRateHz;

    BeamWorld w;
    const sim::Vec3 moved_spot = w.surface(3800.0, 200.0);
    const sim::Entity des = w.designator(w.site.at(1500.0) - w.site.ned.east * 1000.0, spot);
    const sim::SimId id = w.world->ecs().sim_id(
        wp::spawn_munition(*w.world, library(), type_of(library(), "beam_light"),
                           bomb_launch(w.site, 1500.0, w.site.ned.east, 250.0), &w.events));
    bool moved = false;
    bool tracked_at_move = false;
    bool tracked_after_move = false;
    const sim::Vec3 impact = w.fly(id, 120.0, [&](sim::Tick elapsed) {
        if (!moved && elapsed >= move_at) {
            tracked_at_move =
                w.world->ecs().get<wp::MunitionSeeker>(w.world->ecs().find(id)).state ==
                wp::seeker_state::kTrack;
            w.world->ecs().get<wd::Designation>(des).point_ecef = moved_spot;
            moved = true;
        }
        // Half a second after the move the moved spot must still be in the
        // seeker's view: this is an energy miss (cannot turn far enough in
        // 3 s), not a field-of-view loss.
        if (moved && !tracked_after_move && elapsed >= move_at + sim::kBaseRateHz / 2) {
            tracked_after_move =
                w.world->ecs().get<wp::MunitionSeeker>(w.world->ecs().find(id)).state ==
                wp::seeker_state::kTrack;
        }
    });
    CHECK(moved);
    CHECK(tracked_at_move);
    CHECK(tracked_after_move);
    // The bomb stays in Track but cannot turn enough in 3 s to follow the
    // 200 m move, so the miss is well above the held case's ~0 m error.
    CHECK(sim::norm(impact - moved_spot) >= 100.0);
}

VIPER_TEST("bombs: BEAM ridge between designator and spot never tracks") {
    // Crest 300 m high at east 1000, lee side ending at east 1500, so the
    // spot at east 3800 sits on flat ground (asserted below). The low
    // designator (200 m, east -1000) to spot segment is at ~116 m at the
    // crest, blocked; an overhead designator on the same ridge sees it, and
    // the bomb (1500 m) sees the spot over the 300 m crest from release.
    BeamWorld control(std::make_unique<RidgeGround>(Site{}, 1000.0, 300.0, 1000.0, 500.0));
    const sim::Vec3 spot = control.surface(3800.0);
    CHECK(std::abs(control.env.height_above_ground(spot)) <= 1.0);
    control.designator(control.site.at(2000.0) + control.site.ned.east * 3800.0, spot);
    const sim::SimId control_id = control.world->ecs().sim_id(wp::spawn_munition(
        *control.world, library(), type_of(library(), "beam_light"),
        bomb_launch(control.site, 1500.0, control.site.ned.east, 250.0), &control.events));
    bool control_tracked = false;
    const sim::Vec3 control_impact = control.fly(control_id, 120.0, [&](sim::Tick) {
        if (control.world->ecs()
                .get<wp::MunitionSeeker>(control.world->ecs().find(control_id))
                .state == wp::seeker_state::kTrack) {
            control_tracked = true;
        }
    });
    CHECK(control_tracked);
    CHECK(sim::norm(control_impact - spot) <= 3.0);

    BeamWorld w(std::make_unique<RidgeGround>(Site{}, 1000.0, 300.0, 1000.0, 500.0));
    const sim::Vec3 ridge_spot = w.surface(3800.0);
    CHECK(std::abs(w.env.height_above_ground(ridge_spot)) <= 1.0);
    w.designator(w.site.at(200.0) - w.site.ned.east * 1000.0, ridge_spot);
    const sim::SimId id = w.world->ecs().sim_id(
        wp::spawn_munition(*w.world, library(), type_of(library(), "beam_light"),
                           bomb_launch(w.site, 1500.0, w.site.ned.east, 250.0), &w.events));
    bool ever_track = false;
    const sim::Vec3 impact = w.fly(id, 120.0, [&](sim::Tick) {
        if (w.world->ecs().get<wp::MunitionSeeker>(w.world->ecs().find(id)).state ==
            wp::seeker_state::kTrack) {
            ever_track = true;
        }
    });
    CHECK(!ever_track);
    CHECK(sim::norm(impact - ridge_spot) > 50.0);
}

VIPER_TEST("bombs: BEAM released 30% beyond basket falls short") {
    // Basket measured at 1500 m / 250 m/s (beam_light, cd0 0.25, spots on
    // the ground surface): 6300 m hits within 0.9 m and 6400 m already
    // falls short by 4.8 m, so 6300 m is the largest range that still hits
    // within 3 m. (The old 12 km "overshoot" was test geometry: a
    // tangent-plane spot floats ~11 m above the curved ground, and a bomb
    // passing 11 m up on a ~7 deg descent lands ~90 m beyond it.)
    // run_time is 0 (unlimited), so the seeker outlives the ~52 s flight
    // and the shortfall below is energy, not head expiry. 1.3x = 8190 m:
    // activation_range (20000 m) exceeds the slant range at release, the
    // bomb is still in Track 1 s before impact, and it falls short by
    // ~983 m.
    constexpr double reachable = 6300.0;
    constexpr double beyond = 1.3 * reachable;
    const auto& def = library()[type_of(library(), "beam_light")];
    CHECK(def.seeker.activation_range > std::sqrt(beyond * beyond + 1500.0 * 1500.0));

    BeamWorld reach;
    const sim::Vec3 reach_spot = reach.surface(reachable);
    reach.designator(reach.site.at(1500.0) - reach.site.ned.east * 1000.0, reach_spot);
    const sim::SimId reach_id = reach.world->ecs().sim_id(wp::spawn_munition(
        *reach.world, library(), type_of(library(), "beam_light"),
        bomb_launch(reach.site, 1500.0, reach.site.ned.east, 250.0), &reach.events));
    const sim::Vec3 reach_impact = reach.fly(reach_id, 120.0, [](sim::Tick) {});
    CHECK(sim::norm(reach_impact - reach_spot) <= 3.0);

    BeamWorld w;
    const sim::Vec3 spot = w.surface(beyond);
    w.designator(w.site.at(1500.0) - w.site.ned.east * 1000.0, spot);
    const sim::SimId id = w.world->ecs().sim_id(
        wp::spawn_munition(*w.world, library(), type_of(library(), "beam_light"),
                           bomb_launch(w.site, 1500.0, w.site.ned.east, 250.0), &w.events));
    std::vector<std::uint8_t> states;
    const sim::Vec3 impact = w.fly(id, 120.0, [&](sim::Tick elapsed) {
        if (elapsed == static_cast<sim::Tick>(states.size())) {
            states.push_back(w.world->ecs().get<wp::MunitionSeeker>(w.world->ecs().find(id)).state);
        }
    });
    // Still tracking 1 s before impact: the shortfall is not a spent head
    // or a lost spot, it is the bomb running out of energy.
    CHECK(states[w.last_flight_ticks - sim::kBaseRateHz] == wp::seeker_state::kTrack);
    // Measured shortfall ~983 m west of the spot: a band around it, so a
    // later drag change is noticed rather than passing on any shortfall.
    const double shortfall = -sim::dot(impact - spot, w.site.ned.east);
    CHECK(shortfall > 850.0 && shortfall < 1100.0);
}

VIPER_TEST("bombs: BEAM re-acquires the spot within memory_time") {
    BeamWorld w;
    const sim::Vec3 spot = w.surface(3800.0);
    const sim::Entity des = w.designator(w.site.at(1500.0) - w.site.ned.east * 1000.0, spot);
    const sim::SimId id = w.world->ecs().sim_id(
        wp::spawn_munition(*w.world, library(), type_of(library(), "beam_light"),
                           bomb_launch(w.site, 1500.0, w.site.ned.east, 250.0), &w.events));
    // Off for 0.2 s only: the spot returns before reacquire_time (0.5 s)
    // after Memory entry, so a check-free seeker would re-acquire at once
    // and this test's elapsed gate below would catch it. The gate must
    // hold Memory until 0.5 s has elapsed, then re-acquire (inside
    // memory_time 3 s) and still hit within 3 m.
    const sim::Tick off_at = static_cast<sim::Tick>(5) * sim::kBaseRateHz;
    const sim::Tick on_at = off_at + sim::kBaseRateHz / 5;
    bool saw_memory = false;
    bool reacquired = false;
    std::uint32_t memory_since = 0;
    sim::Tick reacquire_at = 0;
    const sim::Vec3 impact = w.fly(id, 120.0, [&](sim::Tick elapsed) {
        if (elapsed == off_at) {
            w.world->ecs().get<wd::Emitter>(des).on = 0;
        }
        if (elapsed == on_at) {
            w.world->ecs().get<wd::Emitter>(des).on = 1;
        }
        const auto& seeker = w.world->ecs().get<wp::MunitionSeeker>(w.world->ecs().find(id));
        if (seeker.state == wp::seeker_state::kMemory) {
            if (!saw_memory) {
                memory_since = seeker.state_since_tick;
            }
            saw_memory = true;
        }
        if (seeker.state == wp::seeker_state::kTrack && elapsed > on_at && !reacquired) {
            reacquired = true;
            reacquire_at = elapsed;
        }
    });
    CHECK(saw_memory);
    CHECK(reacquired);
    // Re-acquisition no earlier than reacquire_time after Memory entry
    // (one base tick of slack for the seeker-update grid).
    CHECK(static_cast<sim::Tick>(reacquire_at) >= memory_since + sim::kBaseRateHz / 2 - 1);
    CHECK(sim::norm(impact - spot) <= 3.0);
}

VIPER_TEST("bombs: laser store refuses release without a kLaserSpot designation") {
    Loadout one{};
    one[0] = Store::kMerlin;
    const auto set_des = [](Rig& r, std::uint8_t kind) {
        r.world.ecs().each<wd::Designation>(
            [&](sim::Entity, wd::Designation& d) { d.kind = kind; });
    };
    Rig refused_kTrack(one, {{Store::kMerlin, "beam_light"}});
    arm_and_select(refused_kTrack, 0);
    refused_kTrack.run(10);
    set_des(refused_kTrack, wd::designation::kTrack);
    refused_kTrack.run(10);
    CHECK(!refused_kTrack.view().shoot_cue);
    refused_kTrack.send(flight::command::kRelease, 1, 1.0);
    refused_kTrack.run(10);
    CHECK(refused_kTrack.view().refusal == flight::refusal::kNoLock);
    CHECK(refused_kTrack.munition_count() == 0);

    Rig refused_none(one, {{Store::kMerlin, "beam_light"}});
    arm_and_select(refused_none, 0);
    refused_none.run(10);
    set_des(refused_none, wd::designation::kNone);
    refused_none.run(10);
    CHECK(!refused_none.view().shoot_cue);
    refused_none.send(flight::command::kRelease, 1, 1.0);
    refused_none.run(10);
    CHECK(refused_none.view().refusal == flight::refusal::kNoLock);
    CHECK(refused_none.munition_count() == 0);

    Rig accepted(one, {{Store::kMerlin, "beam_light"}});
    arm_and_select(accepted, 0);
    accepted.run(10);
    set_des(accepted, wd::designation::kLaserSpot);
    accepted.run(10);
    CHECK(accepted.view().shoot_cue);
    accepted.send(flight::command::kRelease, 1, 1.0);
    accepted.run(10);
    CHECK(accepted.munition_count() == 1);
}

// --- W14 P3: DRIFT fixed-point glide ---
// Guidance + dynamics (and, for the damage acceptance, the fuze) over flat
// ground. The aim point is seeded through LaunchState, as release does.
struct DriftWorld {
    std::unique_ptr<sim::World> world;
    wd::Environment env;
    std::unique_ptr<wp::GuidanceSystem> guidance;
    std::unique_ptr<wp::MunitionSystem> munitions;
    std::unique_ptr<wp::FuzeSystem> fuze;
    sim::EventBuffer events;
    Site site;

    explicit DriftWorld(bool with_fuze = false) {
        world = std::make_unique<sim::World>(21);
        sim::register_engine_components(world->ecs());
        wd::register_components(world->ecs());
        wp::register_components(world->ecs());
        guidance = std::make_unique<wp::GuidanceSystem>(*world, env, library());
        munitions = std::make_unique<wp::MunitionSystem>(*world, env, library());
        if (with_fuze) {
            fuze = std::make_unique<wp::FuzeSystem>(*world, env, library(), *munitions);
            fuze->set_event_sink(&events);
        }
        munitions->set_event_sink(&events);
    }
    sim::Vec3 surface(double east, double north = 0.0) const {
        sim::Vec3 p = site.at(0.0) + site.ned.east * east + site.ned.north * north;
        for (int i = 0; i < 4; ++i) {
            sim::Vec3 up;
            const double h = env.ground().height_above(p, up);
            if (std::abs(h) < 1e-9) {
                break;
            }
            p -= up * h;
        }
        return p;
    }
    wp::LaunchState launch_at(const sim::Vec3& aim) const {
        wp::LaunchState ls = bomb_launch(site, 1500.0, site.ned.east, 250.0);
        ls.aim_point = aim;
        ls.has_aim_point = true;
        return ls;
    }
    sim::Vec3 fly(sim::SimId id, double max_s) {
        sim::Vec3 above{};
        sim::Vec3 below{};
        bool have_above = false;
        const sim::Tick end = world->tick() + static_cast<sim::Tick>(max_s * sim::kBaseRateHz);
        while (world->tick() < end) {
            world->step();
            const wp::MunitionBody& b = world->ecs().get<wp::MunitionBody>(world->ecs().find(id));
            if (b.phase == wp::phase::kDead) {
                below = b.s.ecef;
                break;
            }
            above = b.s.ecef;
            have_above = true;
        }
        CHECK(have_above);
        const double h0 = env.height_above_ground(above);
        const double h1 = env.height_above_ground(below);
        return above + (below - above) * (h0 - h1 > 0.0 ? h0 / (h0 - h1) : 0.0);
    }
    sim::SimId ground_target(const sim::Vec3& pos, std::uint8_t hardness, double health = 100.0) {
        const sim::Entity e = world->ecs().create<wd::Kinematics, wd::Signature, wd::Health>();
        world->ecs().get<wd::Kinematics>(e).ecef = pos;
        wd::Signature& sig = world->ecs().get<wd::Signature>(e);
        sig.category = wd::category::kGround;
        sig.hardness = hardness;
        world->ecs().get<wd::Health>(e).value = health;
        return world->ecs().sim_id(e);
    }
};

VIPER_TEST("bombs: DRIFT inside glide reach lands within 5 m, beyond an unguided fall") {
    // Aim off the release heading (4500 m east, 1500 m north: 4743 m out),
    // past the unguided range from 1500 m at 250 m/s (gravel_medium falls
    // 4002 m east, north 0), so only a gliding, steering round can hit it.
    DriftWorld w;
    const sim::Vec3 aim = w.surface(4500.0, 1500.0);
    const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(
        *w.world, library(), type_of(library(), "drift"), w.launch_at(aim), &w.events));
    CHECK(sim::norm(w.world->ecs().get<wp::MunitionGuidance>(w.world->ecs().find(id)).aim_point -
                    aim) == 0.0);
    const sim::Vec3 impact = w.fly(id, 120.0);
    CHECK(w.world->ecs().get<wp::MunitionBody>(w.world->ecs().find(id)).end_reason ==
          wp::end_reason::kGround);
    CHECK(sim::norm(impact - aim) <= 5.0);
    // The same release unguided (gravel_medium, no aim point) falls far short.
    DriftWorld unguided;
    const wp::LaunchState ls = bomb_launch(unguided.site, 1500.0, unguided.site.ned.east, 250.0);
    const sim::SimId gid = unguided.world->ecs().sim_id(wp::spawn_munition(
        *unguided.world, library(), type_of(library(), "gravel_medium"), ls, &unguided.events));
    CHECK(sim::norm(unguided.fly(gid, 120.0) - aim) > 1000.0);
}

VIPER_TEST("bombs: DRIFT outside glide reach lands short, on the line to the target") {
    // Aim 7000 m east, 1000 m north (7071 m out, off the release heading):
    // beyond glide reach, so the round runs out of energy short of it but
    // still downrange of the unguided fall (4002 m east).
    DriftWorld w;
    const sim::Vec3 aim = w.surface(7000.0, 1000.0);
    const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(
        *w.world, library(), type_of(library(), "drift"), w.launch_at(aim), &w.events));
    const sim::Vec3 impact = w.fly(id, 120.0);
    CHECK(w.world->ecs().get<wp::MunitionBody>(w.world->ecs().find(id)).end_reason ==
          wp::end_reason::kGround);
    const sim::Vec3 along = sim::normalized(aim - w.site.at(1500.0));
    const sim::Vec3 across = sim::cross(along, w.site.ned.down);
    const double travelled = sim::dot(impact - w.site.at(1500.0), along);
    CHECK(travelled > 4500.0);  // past the unguided fall's reach on this line
    const double shortfall = sim::dot(aim - impact, along);
    CHECK(shortfall > 1800.0 && shortfall < 2300.0);  // measured band, not just "short"
    CHECK(std::abs(sim::dot(impact - w.site.at(1500.0), across)) <= 200.0);
}

VIPER_TEST("bombs: DRIFT ignores a designation coordinate changed after release") {
    DriftWorld w;
    const sim::Vec3 aim = w.surface(3000.0);
    const sim::Entity des = w.world->ecs().create<wd::Designation>();
    w.world->ecs().get<wd::Designation>(des).point_ecef = aim;
    wp::LaunchState ls = w.launch_at(w.world->ecs().get<wd::Designation>(des).point_ecef);
    const sim::SimId id = w.world->ecs().sim_id(
        wp::spawn_munition(*w.world, library(), type_of(library(), "drift"), ls, &w.events));
    // The designation moves 2 km north after release; the round's aim
    // point was copied at spawn and support_interval=0 freezes it.
    w.world->ecs().get<wd::Designation>(des).point_ecef = w.surface(3000.0, 2000.0);
    CHECK(sim::norm(w.fly(id, 120.0) - aim) <= 5.0);
    const wp::MunitionGuidance& g =
        w.world->ecs().get<wp::MunitionGuidance>(w.world->ecs().find(id));
    CHECK(sim::norm(g.aim_point - aim) == 0.0);
}

VIPER_TEST(
    "bombs: DRIFT hit on a soft ground target kills it; a 50 m miss on a hard one does nothing") {
    {
        DriftWorld w(true);
        const sim::Vec3 aim = w.surface(3000.0);
        const sim::SimId target = w.ground_target(aim, 0);
        const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(
            *w.world, library(), type_of(library(), "drift"), w.launch_at(aim), &w.events));
        w.fly(id, 120.0);
        const wd::Health& h = w.world->ecs().get<wd::Health>(w.world->ecs().find(target));
        CHECK(h.dead != 0);
        CHECK(h.value <= 0.0);
    }
    {
        DriftWorld w(true);
        const sim::Vec3 aim = w.surface(3000.0);
        const sim::SimId target = w.ground_target(w.surface(3000.0, 50.0), 3);
        const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(
            *w.world, library(), type_of(library(), "drift"), w.launch_at(aim), &w.events));
        const sim::Vec3 impact = w.fly(id, 120.0);
        CHECK(sim::norm(impact - aim) <= 5.0);  // the miss is the target's offset, not the bomb's
        const wd::Health& h = w.world->ecs().get<wd::Health>(w.world->ecs().find(target));
        CHECK(h.dead == 0);
        CHECK(h.value == 100.0);
    }
    // Inside the 30 m damage radius, hardness decides: an 8 m near miss
    // (falloff ~0.73) kills a soft target (200 x 0.73 x 1.0 ground x 1.0)
    // but does no damage to a very hard one (hardness_factor_3 = 0).
    for (const std::uint8_t hardness : {std::uint8_t{0}, std::uint8_t{3}}) {
        DriftWorld w(true);
        const sim::Vec3 aim = w.surface(3000.0);
        const sim::SimId target = w.ground_target(w.surface(3000.0, 8.0), hardness);
        const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(
            *w.world, library(), type_of(library(), "drift"), w.launch_at(aim), &w.events));
        CHECK(sim::norm(w.fly(id, 120.0) - aim) <= 5.0);
        const wd::Health& h = w.world->ecs().get<wd::Health>(w.world->ecs().find(target));
        if (hardness == 0) {
            CHECK(h.dead != 0);
            CHECK(h.value <= 0.0);
        } else {
            CHECK(h.dead == 0);
            CHECK(h.value == 100.0);
        }
    }
}

// DRIFT through F16Vehicle::release (the Rig): the aim point is copied from
// the jet's Designation at release, frozen afterwards, and absent when no
// designation is set. This is the only place the release fill is exercised.
VIPER_TEST("bombs: DRIFT release takes the aim point from the designation and freezes it") {
    const auto& lib = library();
    const std::uint16_t drift = type_of(lib, "drift");
    CHECK(lib[drift].guidance.kind == wp::GuidanceKind::FixedPoint);
    CHECK(lib[drift].guidance.support_interval == 0.0);
    Loadout one{};
    one[0] = Store::kMerlin;
    Rig r(one, {{Store::kMerlin, "drift"}});
    arm_and_select(r, 0);
    r.run(10);
    // A ground point 4000 m east of the jet, in the local NED frame.
    const sim::geo::NedFrame ned =
        sim::geo::ned_frame(sim::radians(36.5 * 3.141592653589793 / 180.0),
                            sim::radians(-115.5 * 3.141592653589793 / 180.0));
    sim::Vec3 jet_pos{};
    sim::Vec3 jet_vel{};
    r.world.ecs().each<wd::Kinematics>([&](sim::Entity, const wd::Kinematics& k) {
        jet_pos = k.ecef;
        jet_vel = k.velocity;
    });
    // Ahead of the jet, on the ground: the glide cannot turn 90 degrees,
    // and a point at jet altitude would be flown past, not landed on.
    sim::Vec3 aim = jet_pos + jet_vel * (4000.0 / sim::norm(jet_vel));
    for (int i = 0; i < 4; ++i) {
        sim::Vec3 up;
        const double h = r.session.environment.ground().height_above(aim, up);
        if (std::abs(h) < 1e-9) {
            break;
        }
        aim -= up * h;
    }
    const auto set_des = [&](std::uint8_t kind, const sim::Vec3& point) {
        r.world.ecs().each<wd::Designation>([&](sim::Entity, wd::Designation& d) {
            d.kind = kind;
            d.point_ecef = point;
        });
    };
    set_des(wd::designation::kTrack, aim);
    r.run(10);
    r.send(flight::command::kRelease, 1, 1.0);
    r.run(10);
    CHECK(r.munition_count() == 1);
    sim::Vec3 spawned{};
    bool have_guidance = false;
    r.world.ecs().each<wp::MunitionGuidance>([&](sim::Entity, const wp::MunitionGuidance& g) {
        spawned = g.aim_point;
        have_guidance = true;
    });
    CHECK(have_guidance);
    CHECK(sim::norm(spawned - aim) == 0.0);
    // Moving the (linked) designation after release must not move the round:
    // the aim point stays, and the bomb still lands on the original point.
    const sim::Vec3 moved = aim + ned.north * 2000.0;
    set_des(wd::designation::kTrack, moved);
    r.run(10);
    r.world.ecs().each<wp::MunitionGuidance>(
        [&](sim::Entity, const wp::MunitionGuidance& g) { spawned = g.aim_point; });
    CHECK(sim::norm(spawned - aim) == 0.0);
    sim::Vec3 last{};
    for (sim::Tick t = 0;
         t < static_cast<sim::Tick>(120) * sim::kBaseRateHz && r.munition_count() > 0; ++t) {
        r.run(1);
        r.world.ecs().each<wp::MunitionBody>(
            [&](sim::Entity, const wp::MunitionBody& b) { last = b.s.ecef; });
    }
    CHECK(r.munition_count() == 0);
    CHECK(sim::norm(last - aim) < 100.0);
    CHECK(sim::norm(last - moved) > 1000.0);

    // No designation: the round still releases, with no aim point.
    Rig bare(one, {{Store::kMerlin, "drift"}});
    arm_and_select(bare, 0);
    bare.run(10);
    bare.world.ecs().each<wd::Designation>(
        [&](sim::Entity, wd::Designation& d) { d.kind = wd::designation::kNone; });
    bare.run(10);
    bare.send(flight::command::kRelease, 1, 1.0);
    bare.run(10);
    CHECK(bare.munition_count() == 1);
    bare.world.ecs().each<wp::MunitionGuidance>(
        [&](sim::Entity, const wp::MunitionGuidance& g) { CHECK(sim::norm(g.aim_point) == 0.0); });
}

VIPER_TEST("bombs: DRIFT cl_max binds at 2.5, not at cl_alpha x alpha_max below it") {
    const auto& lib = library();
    const wp::WeaponDefinition& d = lib[type_of(lib, "drift")];
    // step_body caps lift at min(cl_max, cl_alpha * alpha_max): the alpha
    // limit must reach the table value or cl_max is dead data.
    CHECK(d.airframe.cl_max(0.0) == 2.5);
    CHECK(d.airframe.cl_alpha * d.airframe.alpha_max >= d.airframe.cl_max(0.0));
    CHECK(d.airframe.cl_alpha * d.airframe.alpha_max_burning >= d.airframe.cl_max(0.0));
}
