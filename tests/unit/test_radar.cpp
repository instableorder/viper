// The S11a search radar (game/avionics) and the track table (engine/sim),
// against straight-flying test vehicles.
#include "test_harness.hpp"

#include <viper/avionics/radar.hpp>
#include <viper/core/dmath.hpp>
#include <viper/flight/acmi.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/track.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace sim = viper::sim;
namespace av = viper::avionics;
namespace dm = viper::core::dm;
namespace world = viper::world;

namespace {

constexpr double kNm = 1852.0;
constexpr double kDeg = 0.017453292519943295;
constexpr double kLat = 36.6;
constexpr double kLon = -115.5;

// A vehicle flying a straight line at constant velocity and attitude.
struct Glider {
    static constexpr sim::ComponentId kComponentId = 41;
    static constexpr std::string_view kComponentName = "test.Glider";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    sim::Vec3 ecef{};
    sim::Vec3 velocity{};
    sim::Quat attitude{};
    std::uint32_t kind = 0;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("ecef", s.ecef);
        v("velocity", s.velocity);
        v("attitude", s.attitude);
        v("kind", s.kind);
    }
};

class GliderType final : public sim::VehicleType {
public:
    explicit GliderType(sim::World& world) { world.ecs().register_component<Glider>(); }
    [[nodiscard]] std::string_view name() const noexcept override { return "glider"; }
    void step(sim::World& world) override {
        world.ecs().each<Glider>([&world](sim::Entity e, Glider& g) {
            g.ecef += g.velocity * sim::kTickSeconds;
            // The radar sources its platform from the ECS (world::Kinematics,
            // published like the flight system does): mirror the glide state
            // into it whenever the entity carries one.
            if (world.ecs().has<world::Kinematics>(e)) {
                world::Kinematics& k = world.ecs().get<world::Kinematics>(e);
                k.ecef = g.ecef;
                k.velocity = g.velocity;
                k.attitude = g.attitude;
            }
        });
    }
    void collect(const sim::World& world, std::vector<sim::VehicleState>& out) const override {
        const sim::Ecs& ecs = world.ecs();
        ecs.each_chunk<Glider>([&](std::uint32_t n, const sim::Entity* es, const Glider* rows) {
            for (std::uint32_t i = 0; i < n; ++i) {
                out.push_back({ecs.sim_id(es[i]), rows[i].kind, rows[i].ecef, rows[i].velocity,
                               rows[i].attitude});
            }
        });
    }
};

// Rotation with these body axes (ECEF unit vectors) as a quaternion.
sim::Quat from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) {
    const double m00 = x.x, m10 = x.y, m20 = x.z;
    const double m01 = y.x, m11 = y.y, m21 = y.z;
    const double m02 = z.x, m12 = z.y, m22 = z.z;
    const double tr = m00 + m11 + m22;
    sim::Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s};
    } else if (m00 > m11 && m00 > m22) {
        const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
        q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
    } else if (m11 > m22) {
        const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
        q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
    } else {
        const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
        q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
    }
    return sim::normalized(q);
}

struct Place {
    double north = 0.0;    // m from the reference point
    double east = 0.0;     // m
    double alt = 6000.0;   // m above the ellipsoid
    double heading = 0.0;  // deg
    double pitch = 0.0;    // deg, nose up
    double speed = 250.0;  // m/s along the nose
    std::uint32_t kind = 0;
};

sim::geo::NedFrame ref_frame() {
    return sim::geo::ned_frame(sim::radians(kLat * kDeg), sim::radians(kLon * kDeg));
}

Glider make_glider(const Place& p) {
    const sim::geo::NedFrame n = ref_frame();
    const sim::Vec3 origin =
        sim::geo::to_ecef({sim::radians(kLat * kDeg), sim::radians(kLon * kDeg), sim::metres(0.0)});
    // Position: offsets along the reference frame, then lifted to the altitude.
    sim::Vec3 ground = origin + n.north * p.north + n.east * p.east;
    sim::geo::Geodetic g = sim::geo::to_geodetic(ground);
    g.height = sim::metres(p.alt);
    const sim::Vec3 pos = sim::geo::to_ecef(g);
    const sim::geo::NedFrame local = sim::geo::ned_frame(g.latitude, g.longitude);
    const double h = p.heading * kDeg;
    const double th = p.pitch * kDeg;
    const sim::Vec3 level = local.north * dm::cos(h) + local.east * dm::sin(h);
    const sim::Vec3 x = level * dm::cos(th) - local.down * dm::sin(th);
    const sim::Vec3 y = local.north * -dm::sin(h) + local.east * dm::cos(h);
    const sim::Vec3 z = sim::cross(x, y);
    return {pos, x * p.speed, from_axes(x, y, z), p.kind};
}

// A glider entity carrying the shared world::Kinematics the radar reads its
// platform from (radar.cpp sources the platform from the ECS, not the roster).
sim::Entity add_glider(sim::World& world, const Glider& g) {
    const sim::Entity e = world.ecs().create<Glider, world::Kinematics>();
    world.ecs().get<Glider>(e) = g;
    world::Kinematics& k = world.ecs().get<world::Kinematics>(e);
    k.ecef = g.ecef;
    k.velocity = g.velocity;
    k.attitude = g.attitude;
    return e;
}

struct RadarWorld {
    std::unique_ptr<sim::World> world;
    std::unique_ptr<sim::Vehicles> vehicles;
    GliderType* gliders = nullptr;
    std::unique_ptr<av::Radar> radar;

    explicit RadarWorld(std::uint64_t seed = 7) {
        world = std::make_unique<sim::World>(seed);
        world->ecs().register_component<world::Kinematics>();
        vehicles = std::make_unique<sim::Vehicles>(*world);
        gliders = &vehicles->add(std::make_unique<GliderType>(*world));
        radar = std::make_unique<av::Radar>(*world, *vehicles);
    }

    sim::SimId add(const Place& p) {
        return world->ecs().sim_id(add_glider(*world, make_glider(p)));
    }

    void set(std::uint32_t setting, double value) {
        CHECK(world->submit({world->tick(), av::command::kRadar, setting, value}));
    }

    [[nodiscard]] std::vector<sim::Track> tracks(sim::SimId platform) const {
        return sim::tracks_of(*world, platform);
    }

    // Run until the platform has a track (true) or `seconds` pass.
    bool run_until_track(sim::SimId platform, double seconds) {
        const auto end = world->tick() + static_cast<sim::Tick>(seconds * sim::kBaseRateHz);
        while (world->tick() < end) {
            world->step();
            if (!tracks(platform).empty()) {
                return true;
            }
        }
        return false;
    }
};

double distance(const sim::Vec3& a, const sim::Vec3& b) {
    return sim::norm(a - b);
}

sim::Vec3 position_of(const RadarWorld& r, sim::SimId id) {
    for (const sim::VehicleState& v : r.vehicles->states(*r.world)) {
        if (v.id == id) {
            return v.ecef;
        }
    }
    return {};
}

}  // namespace

VIPER_TEST("radar: Swerling 1 detection law and the 35 nm anchor") {
    CHECK(std::abs(av::radar::kSnr50 - 18.9316) < 1e-3);
    CHECK(std::abs(av::radar::pd_swerling1(av::radar::kSnr50) - 0.5) < 1e-12);
    const double ref = 35.0 * kNm;
    // The single-look table of the design doc (fighter stand-in).
    const auto pd = [&](double nm, double rcs) {
        return av::radar::pd_swerling1(av::radar::snr(nm * kNm, rcs, ref));
    };
    CHECK(std::abs(pd(20, 1) - 0.68) < 0.01);
    CHECK(std::abs(pd(30, 3) - 0.53) < 0.01);
    CHECK(std::abs(pd(40, 10) - 0.55) < 0.01);
    CHECK(std::abs(pd(35, 5) - 0.5) < 1e-12);
    CHECK(pd(80, 1) < 1e-5);
    CHECK(av::radar::pd_swerling1(0.0) < 1e-5);  // Pfa 1e-6 with no signal

    const av::radar::RcsTable t{};
    CHECK(std::abs(av::radar::rcs(t, 0.0) - 1.0) < 1e-12);
    CHECK(std::abs(av::radar::rcs(t, 90.0) - 10.0) < 1e-9);
    CHECK(std::abs(av::radar::rcs(t, 180.0) - 3.0) < 1e-9);
    CHECK(std::abs(av::radar::rcs(t, 45.0) - std::sqrt(10.0)) < 1e-9);  // halfway in dB
}

VIPER_TEST("radar: a +-60 deg, 4-bar frame takes 8 s and the scan stays level in a bank") {
    CHECK(std::abs(av::radar::frame_seconds(60, 4, 60.0) - 8.0) < 1e-12);
    CHECK(std::abs(av::radar::frame_seconds(30, 2, 60.0) - 2.0) < 1e-12);
    RadarWorld r;
    const sim::SimId jet = r.add({});
    const sim::Entity re = r.radar->install(*r.world, jet);
    r.set(av::radar_setting::kPower, 1.0);
    r.world->run_until(static_cast<sim::Tick>(7.9 * sim::kBaseRateHz));
    CHECK(r.world->ecs().get<av::RadarState>(re).frames == 0);
    r.world->run_until(static_cast<sim::Tick>(8.1 * sim::kBaseRateHz));
    CHECK(r.world->ecs().get<av::RadarState>(re).frames == 1);
    r.set(av::radar_setting::kAzWidth, 30.0);
    r.set(av::radar_setting::kBars, 2.0);
    const std::uint32_t before = r.world->ecs().get<av::RadarState>(re).frames;
    r.world->run_until(r.world->tick() + static_cast<sim::Tick>(20.05 * sim::kBaseRateHz));
    const std::uint32_t frames = r.world->ecs().get<av::RadarState>(re).frames - before;
    CHECK(frames == 10 || frames == 9);  // the first frame may start mid-sweep

    // A target level ahead is found by the same scan whether the jet's wings
    // are level or banked 60 deg: the pattern is horizon-stabilised.
    for (const double bank : {0.0, 60.0}) {
        RadarWorld b;
        Glider g = make_glider({});
        const sim::Vec3 x = sim::rotate(g.attitude, {1, 0, 0});
        const sim::Vec3 y = sim::rotate(g.attitude, {0, 1, 0});
        const sim::Vec3 z = sim::rotate(g.attitude, {0, 0, 1});
        const double c = dm::cos(bank * kDeg);
        const double s = dm::sin(bank * kDeg);
        g.attitude = from_axes(x, y * c + z * s, z * c - y * s);
        g.velocity = {};
        const sim::Entity je = add_glider(*b.world, g);
        const sim::SimId j = b.world->ecs().sim_id(je);
        (void)b.add({.north = 8.0 * kNm, .alt = 6000.0, .heading = 180.0});
        (void)b.radar->install(*b.world, j);
        b.set(av::radar_setting::kPower, 1.0);
        CHECK(b.run_until_track(j, 2.0 * 8.0));
    }
}

VIPER_TEST("radar: a close target becomes a search track near its true position") {
    RadarWorld r;
    const sim::SimId jet = r.add({});
    const sim::SimId bandit = r.add({.north = 10.0 * kNm, .heading = 180.0});
    (void)r.radar->install(*r.world, jet);
    CHECK(r.tracks(jet).empty());
    r.set(av::radar_setting::kPower, 1.0);
    CHECK(r.run_until_track(jet, 8.1));
    const std::vector<sim::Track> t = r.tracks(jet);
    CHECK(t.size() == 1);
    CHECK(t[0].id == 1);
    CHECK(t[0].truth == bandit);
    CHECK(t[0].state == sim::TrackState::Search);
    CHECK(!t[0].has_velocity);
    CHECK(distance(t[0].ecef, position_of(r, bandit)) < 600.0);
    // The bandit has no radar: its own table stays empty.
    CHECK(r.tracks(bandit).empty());
    CHECK(sim::find_track(*r.world, jet, 1).has_value());
    CHECK(!sim::find_track(*r.world, jet, 2).has_value());

    // Switching off clears the radar's tracks; on again, the number is new.
    r.set(av::radar_setting::kPower, 0.0);
    r.world->step();
    CHECK(r.tracks(jet).empty());
    r.set(av::radar_setting::kPower, 1.0);
    CHECK(r.run_until_track(jet, 8.1));
    CHECK(r.tracks(jet)[0].id == 2);
}

VIPER_TEST("radar: looking down, a beaming target hides in the notch; looking up it does not") {
    for (const double dz : {-3000.0, 3000.0}) {
        RadarWorld r;
        const sim::SimId jet = r.add({.alt = 6000.0, .speed = 0.0});
        // 10 nm north, flying east: no speed along the line of sight.
        (void)r.add({.north = 10.0 * kNm, .alt = 6000.0 + dz, .heading = 90.0, .kind = 3});
        r.radar->set_rcs(3, {10.0, 10.0, 10.0});  // big from every side
        (void)r.radar->install(*r.world, jet);
        r.set(av::radar_setting::kPower, 1.0);
        r.set(av::radar_setting::kBars, 1.0);
        r.set(av::radar_setting::kAzWidth, 10.0);
        const double el = dm::atan2(dz, 10.0 * kNm) / kDeg;
        r.set(av::radar_setting::kElevation, el);
        // 4 s (12 looks): the beaming target drifts only 3 deg off the line
        // of sight, so its closure stays under 15 m/s.
        const bool seen = r.run_until_track(jet, 4.0);
        CHECK(seen == (dz > 0.0));
    }
}

VIPER_TEST("radar: the gimbal limits looks to 60 deg off the nose") {
    for (const double pitch : {50.0, 70.0}) {
        RadarWorld r;
        const sim::SimId jet = r.add({.pitch = pitch, .speed = 0.0});
        (void)r.add({.north = 8.0 * kNm, .heading = 180.0});
        (void)r.radar->install(*r.world, jet);
        r.set(av::radar_setting::kPower, 1.0);
        r.set(av::radar_setting::kBars, 1.0);
        const bool seen = r.run_until_track(jet, 4.0 * 2.0);
        CHECK(seen == (pitch < 60.0));
    }
}

namespace {

// Level ground at sea level with a 5,000 m wall halfway between the two
// aircraft of the terrain test (5 nm north of the reference point).
class RidgeGround final : public sim::Ground {
public:
    [[nodiscard]] double height_above(const sim::Vec3& p, sim::Vec3& up) const override {
        const sim::geo::Geodetic g = sim::geo::to_geodetic(p);
        up = -sim::geo::ned_frame(g.latitude, g.longitude).down;
        const double north = sim::dot(p - origin_, ref_frame().north);
        const bool wall = std::abs(north - 5.0 * kNm) < 500.0;
        return g.height.si() - (wall ? 5000.0 : 0.0);
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        const double len = sim::norm(b - a);
        const int n = static_cast<int>(len / 100.0) + 1;
        sim::Vec3 up;
        for (int i = 0; i <= n; ++i) {
            if (height_above(a + (b - a) * (static_cast<double>(i) / n), up) < 0.0) {
                return false;
            }
        }
        return true;
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3&) const override {
        return sim::SurfaceKind::Bare;
    }

private:
    sim::Vec3 origin_ =
        sim::geo::to_ecef({sim::radians(kLat * kDeg), sim::radians(kLon * kDeg), sim::metres(0.0)});
};

}  // namespace

VIPER_TEST("radar: terrain between radar and target masks it") {
    const RidgeGround ridge;
    for (const bool use_ridge : {false, true}) {
        RadarWorld r;
        if (use_ridge) {
            r.radar->use_ground(&ridge);
        }
        const sim::SimId jet = r.add({.alt = 3000.0, .speed = 0.0});
        (void)r.add({.north = 10.0 * kNm, .alt = 3000.0, .heading = 180.0});
        (void)r.radar->install(*r.world, jet);
        r.set(av::radar_setting::kPower, 1.0);
        CHECK(r.run_until_track(jet, 3.0 * 8.0) == !use_ridge);
    }
}

VIPER_TEST("radar: a nose-on fighter closing at 1,000 kt is first seen at about 27 nm") {
    // The design doc's Monte Carlo: +-60 deg, 4 bars, 1 m^2 nose-on.
    std::vector<double> first;
    constexpr int kRuns = 60;
    for (int run = 0; run < kRuns; ++run) {
        RadarWorld r{1000 + static_cast<std::uint64_t>(run)};
        const sim::SimId jet = r.add({.speed = 257.2});
        const sim::SimId bandit = r.add({.north = 45.0 * kNm, .heading = 180.0, .speed = 257.2});
        (void)r.radar->install(*r.world, jet);
        r.set(av::radar_setting::kPower, 1.0);
        if (r.run_until_track(jet, 150.0)) {
            first.push_back(distance(position_of(r, jet), position_of(r, bandit)) / kNm);
        } else {
            first.push_back(0.0);
        }
    }
    std::sort(first.begin(), first.end());
    const double median = first[kRuns / 2];
    std::printf("radar: median first detection %.1f nm (10%% %.1f, 90%% %.1f)\n", median,
                first[kRuns / 10], first[kRuns * 9 / 10]);
    CHECK(median > 23.0 && median < 32.0);
    CHECK(first[0] > 5.0);  // always found well before the merge
}

VIPER_TEST("radar: search tracks age out after two frames unseen") {
    RadarWorld r;
    const sim::SimId jet = r.add({.speed = 0.0});
    // Parked 500 m above the jet: above the horizon, so no notch.
    (void)r.add({.north = 10.0 * kNm, .alt = 6500.0, .heading = 180.0, .speed = 0.0});
    (void)r.radar->install(*r.world, jet);
    r.set(av::radar_setting::kPower, 1.0);
    CHECK(r.run_until_track(jet, 8.1));
    // Point the bars far above the target: it is never looked at again.
    r.set(av::radar_setting::kElevation, 40.0);
    r.world->run_until(r.world->tick() + static_cast<sim::Tick>(16.0 * sim::kBaseRateHz));
    CHECK(!r.tracks(jet).empty());
    r.world->run_until(r.world->tick() + static_cast<sim::Tick>(10.0 * sim::kBaseRateHz));
    CHECK(r.tracks(jet).empty());
}

VIPER_TEST("radar: snapshots carry the scan, streams and tracks; runs stay identical") {
    const auto setup = [](RadarWorld& r) {
        const sim::SimId jet = r.add({});
        (void)r.add({.north = 30.0 * kNm, .heading = 180.0});
        (void)r.add({.north = 20.0 * kNm, .east = 5.0 * kNm, .alt = 4000.0, .heading = 270.0});
        (void)r.radar->install(*r.world, jet);
        return jet;
    };
    RadarWorld a;
    const sim::SimId jet = setup(a);
    a.set(av::radar_setting::kPower, 1.0);
    a.set(av::radar_setting::kAzWidth, 30.0);
    a.world->run_until(sim::Tick{20} * sim::kBaseRateHz);
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(*a.world);

    RadarWorld b;  // set up the same way, then loaded
    CHECK(sim::load_snapshot(*b.world, bytes).ok);
    CHECK(b.world->state_hash() == a.world->state_hash());
    a.world->run_until(sim::Tick{60} * sim::kBaseRateHz);
    b.world->run_until(sim::Tick{60} * sim::kBaseRateHz);
    CHECK(b.world->state_hash() == a.world->state_hash());
    const std::vector<sim::Track> ta = a.tracks(jet);
    const std::vector<sim::Track> tb = b.tracks(jet);
    CHECK(ta.size() == tb.size());
    for (std::size_t i = 0; i < std::min(ta.size(), tb.size()); ++i) {
        CHECK(ta[i].ecef == tb[i].ecef && ta[i].last_seen == tb[i].last_seen);
    }

    // A world with the same seed and commands from the start ends the same.
    RadarWorld c;
    (void)setup(c);
    c.set(av::radar_setting::kPower, 1.0);
    c.set(av::radar_setting::kAzWidth, 30.0);
    c.world->run_until(sim::Tick{60} * sim::kBaseRateHz);
    CHECK(c.world->state_hash() == a.world->state_hash());
}

VIPER_TEST("tracks: a world without sensors has no track table") {
    sim::World w{3};
    CHECK(!w.ecs().is_registered(sim::Track::kComponentId));
    CHECK(sim::tracks_of(w, sim::SimId{1}).empty());
    CHECK(!sim::find_track(w, sim::SimId{1}, 1).has_value());
    CHECK(sim::find_track_entity(w.ecs(), sim::SimId{1}, sim::SensorKind::Radar, sim::SimId{2})
              .is_null());
}

// --- S11b: lock --------------------------------------------------------------

namespace {

// Search until the platform has a contact, then TMS up on it.
bool designate_first(RadarWorld& r, sim::SimId jet) {
    if (!r.run_until_track(jet, 9.0)) {
        return false;
    }
    const av::RadarView v = r.radar->view(*r.world, jet);
    if (v.contacts.empty()) {
        return false;
    }
    r.set(av::radar_setting::kDesignate,
          av::radar::pack_cursor(v.contacts[0].range, v.contacts[0].az));
    return true;
}

av::RadarMode mode_of(const RadarWorld& r, sim::SimId jet) {
    return r.radar->view(*r.world, jet).mode;
}

// The designate cursor value of the contact with this truth, or false when
// the platform has no such contact.
bool cursor_of(const RadarWorld& r, sim::SimId jet, sim::SimId truth, double& cursor) {
    for (const sim::Track& t : r.tracks(jet)) {
        if (t.truth != truth) {
            continue;
        }
        for (const av::RadarView::Contact& c : r.radar->view(*r.world, jet).contacts) {
            if (c.track == t.id) {
                cursor = av::radar::pack_cursor(c.range, c.az);
                return true;
            }
        }
    }
    return false;
}

void run_seconds(RadarWorld& r, double s) {
    r.world->run_until(r.world->tick() + static_cast<sim::Tick>(s * sim::kBaseRateHz));
}

}  // namespace

VIPER_TEST("radar: the designate cursor packs range and azimuth exactly") {
    double range = 0.0;
    double az = 0.0;
    av::radar::unpack_cursor(av::radar::pack_cursor(37040.0, -23.45), range, az);
    CHECK(range == 37040.0);
    CHECK(std::abs(az + 23.45) < 1e-9);
    av::radar::unpack_cursor(av::radar::pack_cursor(148160.4, 180.0), range, az);
    CHECK(range == 148160.0);
    CHECK(std::abs(az - 180.0) < 1e-9);
}

VIPER_TEST("radar: TMS up on a contact locks it within 0.5 s and the track converges") {
    RadarWorld r;
    const sim::SimId jet = r.add({.speed = 250.0});
    const sim::SimId bandit = r.add({.north = 12.0 * kNm, .alt = 6500.0, .heading = 180.0});
    (void)r.radar->install(*r.world, jet);
    r.set(av::radar_setting::kPower, 1.0);
    CHECK(designate_first(r, jet));
    run_seconds(r, 0.6);
    CHECK(mode_of(r, jet) == av::RadarMode::Track);
    const std::vector<sim::Track> t = r.tracks(jet);
    CHECK(t.size() == 1 && t[0].primary && t[0].state == sim::TrackState::Firm);
    CHECK(t[0].has_velocity);
    // Closure 500 m/s comes from the Doppler at once.
    const av::RadarView v0 = r.radar->view(*r.world, jet);
    CHECK(v0.lock.has_value());
    CHECK(std::abs(v0.lock.value_or(av::RadarView::Lock{}).closure - 500.0) < 5.0);

    run_seconds(r, 10.0);
    const av::RadarView v = r.radar->view(*r.world, jet);
    CHECK(v.mode == av::RadarMode::Track && v.lock.has_value());
    const av::RadarView::Lock lock = v.lock.value_or(av::RadarView::Lock{});
    const sim::Track tr = r.tracks(jet)[0];
    CHECK(distance(tr.ecef, position_of(r, bandit)) < 150.0);
    const Glider& g = r.world->ecs().get<Glider>(r.world->ecs().find(bandit));
    CHECK(sim::norm(tr.velocity - g.velocity) < 40.0);
    CHECK(std::abs(lock.closure - 500.0) < 3.0);
    CHECK(lock.aspect > 165.0);  // nose-on
    CHECK(std::abs(lock.heading - 180.0) < 10.0);
    CHECK(std::abs(lock.ground_speed - 250.0) < 40.0);
    CHECK(std::abs(lock.altitude - 6500.0) < 150.0);
    CHECK(std::abs(v.antenna_az - lock.az) < 1.0);
}

VIPER_TEST("radar: TMS up away from any contact does nothing; TMS down breaks the lock") {
    RadarWorld r;
    const sim::SimId jet = r.add({});
    (void)r.add({.north = 10.0 * kNm, .alt = 6500.0, .heading = 180.0});
    (void)r.radar->install(*r.world, jet);
    r.set(av::radar_setting::kPower, 1.0);
    CHECK(r.run_until_track(jet, 9.0));
    const av::RadarView v = r.radar->view(*r.world, jet);
    r.set(av::radar_setting::kDesignate,
          av::radar::pack_cursor(v.contacts[0].range + 5.0 * kNm, v.contacts[0].az));
    run_seconds(r, 0.6);
    CHECK(mode_of(r, jet) == av::RadarMode::Search);
    r.set(av::radar_setting::kDesignate,
          av::radar::pack_cursor(v.contacts[0].range, v.contacts[0].az + 4.0));
    run_seconds(r, 0.6);
    CHECK(mode_of(r, jet) == av::RadarMode::Track);
    r.set(av::radar_setting::kBreakLock, 0.0);
    r.world->step();
    CHECK(mode_of(r, jet) == av::RadarMode::Search);
    const std::vector<sim::Track> t = r.tracks(jet);
    CHECK(t.size() == 1 && !t[0].primary && t[0].state == sim::TrackState::Search);
}

VIPER_TEST("radar: the lock is lost at once when the target leaves the gimbal") {
    RadarWorld r;
    const sim::SimId jet = r.add({.speed = 0.0});
    (void)r.add({.north = 10.0 * kNm, .alt = 6500.0, .heading = 180.0, .speed = 0.0});
    (void)r.radar->install(*r.world, jet);
    r.set(av::radar_setting::kPower, 1.0);
    CHECK(designate_first(r, jet));
    run_seconds(r, 0.6);
    CHECK(mode_of(r, jet) == av::RadarMode::Track);
    // Turn the jet 70 deg right: the target is now 70 deg off the nose.
    r.world->ecs().get<Glider>(r.world->ecs().find(jet)).attitude =
        make_glider({.heading = 70.0}).attitude;
    r.world->run_until(r.world->tick() + 8);
    CHECK(mode_of(r, jet) == av::RadarMode::Search);
    CHECK(!r.radar->view(*r.world, jet).lock.has_value());
    // The lock seam goes with it: the emitter is off, the designation gone.
    const sim::Entity je = r.world->ecs().find(jet);
    CHECK(r.world->ecs().get<world::Emitter>(je).on == 0);
    CHECK(r.world->ecs().get<world::Designation>(je).kind == world::designation::kNone);
    CHECK(!r.world->ecs().get<world::Designation>(je).target.valid());
}

VIPER_TEST("radar: a lock writes the jet's Emitter and Designation; breaking it clears them") {
    RadarWorld r;
    const sim::SimId jet = r.add({});
    const sim::SimId bandit = r.add({.north = 10.0 * kNm, .alt = 6500.0, .heading = 180.0});
    (void)r.radar->install(*r.world, jet);
    const sim::Entity je = r.world->ecs().find(jet);
    r.set(av::radar_setting::kPower, 1.0);
    // No lock yet: nothing radiates, nothing is designated.
    CHECK(!r.world->ecs().has<world::Emitter>(je));
    CHECK(!r.world->ecs().has<world::Designation>(je));
    CHECK(designate_first(r, jet));
    // Acquiring is not a lock: no designation, so nothing can support on it.
    run_seconds(r, 0.1);
    CHECK(mode_of(r, jet) == av::RadarMode::Acquire);
    CHECK(!r.world->ecs().has<world::Designation>(je) ||
          r.world->ecs().get<world::Designation>(je).kind == world::designation::kNone);
    // ...and nothing radiates while acquiring (S4 option 1), so a change to
    // "radiate in Acquire" has to be deliberate.
    CHECK(!r.world->ecs().has<world::Emitter>(je) || !r.world->ecs().get<world::Emitter>(je).on);
    run_seconds(r, 0.5);
    CHECK(mode_of(r, jet) == av::RadarMode::Track);

    const world::Emitter& em = r.world->ecs().get<world::Emitter>(je);
    CHECK(em.kind == world::emitter::kTrackRadar);
    CHECK(em.on == 1);
    CHECK(em.power == 1.0);
    CHECK(std::abs(em.gimbal_limit - av::radar::kGimbalDeg * kDeg) < 1e-15);
    CHECK(std::abs(em.beam_half_angle - 0.5 * av::radar::kAzBeamwidthDeg * kDeg) < 1e-15);
    const world::Designation& de = r.world->ecs().get<world::Designation>(je);
    CHECK(de.kind == world::designation::kTrack);
    CHECK(de.target == bandit);
    CHECK(distance(de.point_ecef, position_of(r, bandit)) < 500.0);
    // The beam points at the bandit: rotating the boresight by the jet's
    // attitude must give the line of sight to it.
    const Glider& g = r.world->ecs().get<Glider>(je);
    const sim::Vec3 beam = sim::rotate(g.attitude, em.boresight_body);
    const sim::Vec3 to_bandit = sim::normalized(position_of(r, bandit) - position_of(r, jet));
    CHECK(sim::dot(beam, to_bandit) > 0.999);

    // TMS down: the emitter stops radiating, the designation is cleared.
    r.set(av::radar_setting::kBreakLock, 0.0);
    r.world->step();
    CHECK(mode_of(r, jet) == av::RadarMode::Search);
    CHECK(r.world->ecs().get<world::Emitter>(je).on == 0);
    CHECK(r.world->ecs().get<world::Designation>(je).kind == world::designation::kNone);
    CHECK(!r.world->ecs().get<world::Designation>(je).target.valid());

    // Lock again: the seam is written anew.
    CHECK(designate_first(r, jet));
    run_seconds(r, 0.6);
    CHECK(mode_of(r, jet) == av::RadarMode::Track);
    CHECK(r.world->ecs().get<world::Emitter>(je).on == 1);
    CHECK(r.world->ecs().get<world::Designation>(je).target == bandit);

    // Bank the jet 60 deg about its nose: the boresight lives in the body
    // axes, so rotating it back by the attitude still gives the line of
    // sight — a horizon-frame boresight would not survive the bank.
    Glider b = r.world->ecs().get<Glider>(je);
    const sim::Vec3 x = sim::rotate(b.attitude, {1, 0, 0});
    const sim::Vec3 y = sim::rotate(b.attitude, {0, 1, 0});
    const sim::Vec3 z = sim::rotate(b.attitude, {0, 0, 1});
    const double c = dm::cos(60.0 * kDeg);
    const double s = dm::sin(60.0 * kDeg);
    b.attitude = from_axes(x, y * c + z * s, z * c - y * s);
    r.world->ecs().get<Glider>(je) = b;
    run_seconds(r, 0.1);
    CHECK(mode_of(r, jet) == av::RadarMode::Track);
    const world::Emitter& banked = r.world->ecs().get<world::Emitter>(je);
    CHECK(banked.on == 1);
    const sim::Vec3 beam_banked = sim::rotate(b.attitude, banked.boresight_body);
    const sim::Vec3 to_bandit2 = sim::normalized(position_of(r, bandit) - position_of(r, jet));
    CHECK(sim::dot(beam_banked, to_bandit2) > 0.999);
}

VIPER_TEST("radar: designating a second contact moves the Designation to it") {
    RadarWorld r;
    const sim::SimId jet = r.add({.speed = 0.0});
    const sim::SimId near_bandit =
        r.add({.north = 10.0 * kNm, .alt = 6500.0, .heading = 180.0, .speed = 0.0});
    const sim::SimId far_bandit =
        r.add({.north = 15.0 * kNm, .alt = 6500.0, .heading = 180.0, .speed = 0.0});
    (void)r.radar->install(*r.world, jet);
    r.set(av::radar_setting::kPower, 1.0);
    // One frame of the scan sees both; the tracks age out only after two
    // frames unseen, so both are still there well inside it.
    const auto end = r.world->tick() + static_cast<sim::Tick>(9.0 * sim::kBaseRateHz);
    while (r.world->tick() < end && r.tracks(jet).size() < 2) {
        r.world->step();
    }
    CHECK(r.tracks(jet).size() == 2);
    const sim::Entity je = r.world->ecs().find(jet);

    // Lock the near one, break the lock...
    double cursor = 0.0;
    CHECK(cursor_of(r, jet, near_bandit, cursor));
    r.set(av::radar_setting::kDesignate, cursor);
    run_seconds(r, 0.6);
    CHECK(mode_of(r, jet) == av::RadarMode::Track);
    CHECK(r.world->ecs().get<world::Designation>(je).target == near_bandit);
    r.set(av::radar_setting::kBreakLock, 0.0);
    r.world->step();
    // ...and designate the far one: the Designation moves to it.
    CHECK(cursor_of(r, jet, far_bandit, cursor));
    r.set(av::radar_setting::kDesignate, cursor);
    run_seconds(r, 0.6);
    CHECK(mode_of(r, jet) == av::RadarMode::Track);
    CHECK(r.world->ecs().get<world::Designation>(je).target == far_bandit);
    CHECK(r.world->ecs().get<world::Designation>(je).kind == world::designation::kTrack);
    CHECK(r.world->ecs().get<world::Emitter>(je).on == 1);
    CHECK(r.world->ecs().get<world::Emitter>(je).kind == world::emitter::kTrackRadar);
}

VIPER_TEST("radar: behind terrain the lock coasts after 1 s and drops after 3 s") {
    const RidgeGround ridge;
    RadarWorld r;
    const sim::SimId jet = r.add({.alt = 3000.0, .speed = 0.0});
    // Parked 300 m above the jet, so it is above the horizon and out of the notch.
    (void)r.add({.north = 10.0 * kNm, .alt = 3300.0, .heading = 180.0, .speed = 0.0});
    (void)r.radar->install(*r.world, jet);
    r.set(av::radar_setting::kPower, 1.0);
    CHECK(designate_first(r, jet));
    run_seconds(r, 0.6);
    if (mode_of(r, jet) != av::RadarMode::Track) {
        CHECK(false);
        return;
    }
    r.radar->use_ground(&ridge);
    run_seconds(r, 0.8);
    CHECK(!r.radar->view(*r.world, jet).lock.value_or(av::RadarView::Lock{}).coasting);
    run_seconds(r, 0.6);  // 1.4 s unseen
    CHECK(r.radar->view(*r.world, jet).lock.value_or(av::RadarView::Lock{}).coasting);
    CHECK(r.tracks(jet)[0].state == sim::TrackState::Coast);
    run_seconds(r, 1.4);  // 2.8 s
    CHECK(mode_of(r, jet) == av::RadarMode::Track);
    run_seconds(r, 0.4);  // 3.2 s
    CHECK(mode_of(r, jet) == av::RadarMode::Search);
}

VIPER_TEST("radar: a run with a lock replays from a snapshot with equal hashes") {
    const auto setup = [](RadarWorld& r) {
        const sim::SimId jet = r.add({});
        (void)r.add({.north = 15.0 * kNm, .alt = 6500.0, .heading = 200.0});
        (void)r.radar->install(*r.world, jet);
        return jet;
    };
    RadarWorld a;
    const sim::SimId jet = setup(a);
    a.set(av::radar_setting::kPower, 1.0);
    CHECK(designate_first(a, jet));
    run_seconds(a, 2.0);
    CHECK(mode_of(a, jet) == av::RadarMode::Track);
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(*a.world);
    RadarWorld b;
    CHECK(sim::load_snapshot(*b.world, bytes).ok);
    CHECK(b.world->state_hash() == a.world->state_hash());
    a.set(av::radar_setting::kBreakLock, 0.0);
    CHECK(b.world->submit(
        {b.world->tick(), av::command::kRadar, av::radar_setting::kBreakLock, 0.0}));
    run_seconds(a, 10.0);
    run_seconds(b, 10.0);
    CHECK(b.world->state_hash() == a.world->state_hash());
}

VIPER_TEST("tracks: only scoring, ACMI, sensors and tests read Track::truth") {
    // The honesty rule of track.hpp: avionics, HUD, AI and missiles use the
    // estimates. A new reader of .truth must be added here on purpose.
    const std::filesystem::path root{VIPER_SOURCE_DIR};
    const std::vector<std::string> allowed{"engine/sim/include/viper/sim/track.hpp",
                                           "engine/sim/src/track.cpp",
                                           "game/avionics/src/radar.cpp", "game/ai/src/senses.cpp"};
    try {
        for (const char* top : {"engine", "game", "apps"}) {
            for (const auto& entry : std::filesystem::recursive_directory_iterator(root / top)) {
                const std::string ext = entry.path().extension().string();
                if (!entry.is_regular_file() || (ext != ".cpp" && ext != ".hpp")) {
                    continue;
                }
                const std::string rel = entry.path().lexically_relative(root).generic_string();
                if (std::find(allowed.begin(), allowed.end(), rel) != allowed.end()) {
                    continue;
                }
                std::ifstream in(entry.path());
                std::stringstream text;
                text << in.rdbuf();
                const bool reads_truth = text.str().find(".truth") != std::string::npos ||
                                         text.str().find("->truth") != std::string::npos;
                if (reads_truth) {
                    std::printf("reads Track::truth: %s\n", rel.c_str());
                }
                CHECK(!reads_truth);
            }
        }
    } catch (const std::exception& e) {
        std::printf("source walk failed: %s\n", e.what());
        CHECK(false);
    }
}

VIPER_TEST("acmi: the radar's scan and lock are written as Tacview radar properties") {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "viper_test_radar.acmi";
    {
        viper::flight::AcmiWriter w{path, "radar", "2026-12-17T21:00:00Z"};
        CHECK(w.ok());
        viper::flight::AcmiRadar radar;
        radar.mode = 3;
        radar.azimuth = -12.5;
        radar.elevation = 2.0;
        radar.range = 74080.0;
        radar.horizontal_beamwidth = 2.9;
        radar.vertical_beamwidth = 4.4;
        radar.locked = true;
        radar.locked_azimuth = -12.5;
        radar.locked_elevation = 2.0;
        radar.locked_range = 18520.0;
        w.frame(0.0, viper::flight::JetView{}, -1.0, &radar);
        w.frame(0.1, viper::flight::JetView{}, -1.0);
    }
    std::string s;
    {
        std::ifstream in(path);
        std::stringstream text;
        text << in.rdbuf();
        s = text.str();
    }  // closed before the remove below: Windows cannot delete an open file
    CHECK(s.find(",RadarMode=3,RadarAzimuth=-12.50,RadarElevation=2.00,RadarRange=74080,"
                 "RadarHorizontalBeamwidth=2.90,RadarVerticalBeamwidth=4.40") != std::string::npos);
    CHECK(s.find(",LockedTargetMode=1,LockedTargetAzimuth=-12.50,LockedTargetElevation=2.00,"
                 "LockedTargetRange=18520\n") != std::string::npos);
    std::error_code ec;
    std::filesystem::remove(path, ec);
}

// The radar's own component keeps a literal id (the avionics block of the
// allocation table); this pins it to world/ids.hpp.
VIPER_TEST("radar: RadarState id matches world/ids.hpp") {
    CHECK(av::RadarState::kComponentId == viper::world::component::kRadarState);
}
