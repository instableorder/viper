// W17: the threat feed, the launch ring, JetView's copy and the
// drone triggers on it. Hand-built
// emitters stand in for sites (W15 is not on this branch).
#include "guidance_test_support.hpp"

#include <viper/session/session.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/targets/drone.hpp>
#include <viper/threats/threat_feed.hpp>
#include <viper/weapons/seeker.hpp>

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace {

namespace th = viper::threats;
using th::ThreatKind;
namespace fl = viper::flight;
namespace tg = viper::targets;

class RidgeGround final : public sim::Ground {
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

// An aircraft with a receiver: air Signature, hot and large enough for every seeker.
sim::Entity make_aircraft(sim::Ecs& ecs, const Site& site, const sim::Vec3& ecef) {
    const sim::Entity e = ecs.create<wd::Kinematics, wd::Signature>();
    wd::Kinematics& k = ecs.get<wd::Kinematics>(e);
    k.ecef = ecef;
    k.attitude = site.attitude(site.ned.north);
    wd::Signature& s = ecs.get<wd::Signature>(e);
    s.rcs = {5.0, 5.0, 5.0};
    s.heat = 100.0;
    s.heat_aspect = {1.0, 1.0, 1.0};
    s.category = wd::category::kAir;
    s.side = 1;
    return e;
}

// An emitter at `ecef` with its boresight (body x) on `at`.
sim::Entity make_emitter(sim::Ecs& ecs, const Site& site, std::uint8_t kind, const sim::Vec3& ecef,
                         const sim::Vec3& at) {
    const sim::Entity e = ecs.create<wd::Kinematics, wd::Emitter, wd::Designation>();
    wd::Kinematics& k = ecs.get<wd::Kinematics>(e);
    k.ecef = ecef;
    k.attitude = site.attitude(at - ecef);
    wd::Emitter& em = ecs.get<wd::Emitter>(e);
    em.kind = kind;
    em.on = 1;
    em.power = 1.0;
    em.boresight_body = {1.0, 0.0, 0.0};
    em.beam_half_angle = 0.1;
    em.gimbal_limit = 1.0;
    return e;
}

void designate(sim::Ecs& ecs, sim::Entity emitter, sim::Entity target, std::uint8_t kind) {
    wd::Designation& d = ecs.get<wd::Designation>(emitter);
    d.target = ecs.sim_id(target);
    d.point_ecef = ecs.get<wd::Kinematics>(target).ecef;
    d.kind = kind;
}

struct FeedWorld {
    RidgeGround ground;
    sim::World world{21};
    wd::Environment env;
    Site site;
    std::optional<th::ThreatFeed> feed;
    sim::Entity me;
    sim::SimId my_id;

    FeedWorld() {
        sim::register_engine_components(world.ecs());
        wd::register_components(world.ecs());
        wp::register_components(world.ecs());
        env.set_ground(&ground);
        feed.emplace(world, env, library(), data_dir() / "world");
        me = make_aircraft(world.ecs(), site, site.at(8000.0));
        my_id = world.ecs().sim_id(me);
    }

    // One Systems period.
    void run() { world.run_until(world.tick() + 4); }
    [[nodiscard]] std::span<const th::Threat> threats() const { return feed.value().threats(my_id); }
};

const th::Threat* find(std::span<const th::Threat> list, ThreatKind kind) {
    const auto it = std::ranges::find(list, kind, &th::Threat::kind);
    return it == list.end() ? nullptr : &*it;
}

struct SessionWorld {
    sim::World world{5};
    viper::session::Session session{world, data_dir(), nullptr};
    Site site;

    sim::SimId spawn(const char* weapon, sim::SimId launcher, sim::SimId target,
                     const sim::Vec3& ecef, const sim::Vec3& towards) {
        wp::LaunchState ls;
        ls.ecef = ecef;
        ls.attitude = site.attitude(towards - ecef);
        ls.velocity = sim::normalized(towards - ecef) * 300.0;
        ls.launcher = launcher;
        ls.target = target;
        const sim::Entity m = wp::spawn_munition(world, session.library,
                                                 type_of(session.library, weapon), ls, nullptr);
        return world.ecs().sim_id(m);
    }
    void run(sim::Tick ticks) { world.run_until(world.tick() + ticks); }
};

// A session with scripted drones, flying south from `kDroneAlt`.
struct DroneSession : SessionWorld {
    static constexpr double kDroneAlt = 8000.0;
    sim::Vehicles vehicles{world};
    tg::DroneType& drones = vehicles.add(std::make_unique<tg::DroneType>(
        world, session.environment, session.library, tg::DroneData::load(data_dir() / "world")));

    sim::Entity drone(std::vector<tg::Leg> legs) {
        tg::DroneSpawn s;
        s.lat_deg = kLat;
        s.lon_deg = kLon;
        s.altitude = kDroneAlt;
        s.heading_deg = 180.0;
        s.side = 1;
        s.legs = std::move(legs);
        return drones.spawn(world, s);
    }
    [[nodiscard]] const tg::Drone& script(sim::Entity e) const {
        return world.ecs().get<tg::Drone>(e);
    }
    [[nodiscard]] sim::Vec3 position(sim::Entity e) const {
        return world.ecs().get<wd::Kinematics>(e).ecef;
    }
};

tg::Leg beam_on(std::uint8_t trigger, std::uint32_t ticks = 4000) {
    return {.until_tick = ticks, .n = 6.0F, .bank = 1.4F, .trigger = trigger};
}

}  // namespace

VIPER_TEST("threats: a search site shows only while its beam covers the jet with line of sight") {
    FeedWorld w;
    sim::Ecs& ecs = w.world.ecs();
    const sim::Vec3 mine = ecs.get<wd::Kinematics>(w.me).ecef;
    const sim::Vec3 at = w.site.at(100.0) + w.site.ned.north * 30000.0;
    const sim::Entity radar = make_emitter(ecs, w.site, wd::emitter::kSearchRadar, at, mine);

    w.run();
    CHECK(w.threats().size() == 1);
    const th::Threat* t = find(w.threats(), ThreatKind::SearchRadar);
    CHECK(t != nullptr && t->source == ecs.sim_id(radar) && t->new_this_update == 1);
    w.run();
    t = find(w.threats(), ThreatKind::SearchRadar);
    CHECK(t != nullptr && t->new_this_update == 0);

    ecs.get<wd::Kinematics>(radar).attitude = w.site.attitude(w.site.ned.east);
    w.run();
    CHECK(w.threats().empty());

    ecs.get<wd::Kinematics>(radar).attitude = w.site.attitude(mine - at);
    w.run();
    CHECK(w.threats().size() == 1);
    w.ground.blocked = true;
    w.run();
    CHECK(w.threats().empty());
}

VIPER_TEST("threats: track then illuminate appear in order with the geometric bearing") {
    FeedWorld w;
    sim::Ecs& ecs = w.world.ecs();
    const sim::Vec3 mine = ecs.get<wd::Kinematics>(w.me).ecef;
    // 10 km north and 10 km east, 7 km below: azimuth 45 deg in NED,
    // elevation about -26 deg. The receiver faces east, so the body-frame
    // azimuth is 45 - 90 = -45 deg: a NED-frame bearing would fail here.
    const sim::Vec3 at = w.site.at(1000.0) + w.site.ned.north * 10000.0 + w.site.ned.east * 10000.0;
    ecs.get<wd::Kinematics>(w.me).attitude = w.site.attitude(w.site.ned.east);
    const sim::Entity radar = make_emitter(ecs, w.site, wd::emitter::kTrackRadar, at, mine);
    w.run();
    CHECK(w.threats().empty());

    const sim::Vec3 d = at - mine;
    const double north = sim::dot(d, w.site.ned.north);
    const double east = sim::dot(d, w.site.ned.east);
    const double down = sim::dot(d, w.site.ned.down);
    const double az = std::atan2(east, north);
    const double el = std::atan2(-down, std::hypot(north, east));
    CHECK(std::abs(az - 45.0 * kDeg) < 1.0 * kDeg);

    for (const auto [designation, kind] :
         {std::pair{wd::designation::kTrack, ThreatKind::TrackRadar},
          std::pair{wd::designation::kIlluminate, ThreatKind::Illumination}}) {
        designate(ecs, radar, w.me, designation);
        w.run();
        CHECK(w.threats().size() == 1);
        const th::Threat* t = find(w.threats(), kind);
        CHECK(t != nullptr && t->new_this_update == 1);
        if (t != nullptr) {
            CHECK(std::abs(t->bearing_body[0] - (az - 90.0 * kDeg)) < 1.0 * kDeg);
            CHECK(std::abs(t->bearing_body[1] - el) < 1.0 * kDeg);
        }
    }
}

VIPER_TEST("threats: an emitter below the receiver threshold does not show") {
    FeedWorld w;
    sim::Ecs& ecs = w.world.ecs();
    const sim::Vec3 mine = ecs.get<wd::Kinematics>(w.me).ecef;
    const sim::Entity radar = make_emitter(ecs, w.site, wd::emitter::kSearchRadar,
                                           w.site.at(100.0) + w.site.ned.north * 30000.0, mine);
    // Power 1.0 at 30 km gives 1.1e-9, above the 1e-10 threshold.
    w.run();
    CHECK(w.threats().size() == 1);
    // Power 1e-4 drops the signal to 1.1e-13, below the threshold.
    ecs.get<wd::Emitter>(radar).power = 1e-4;
    w.run();
    CHECK(w.threats().empty());
}

VIPER_TEST(
    "threats: an active seeker shows only when its beam covers the receiver with line of sight") {
    FeedWorld w;
    sim::Ecs& ecs = w.world.ecs();
    const sim::Vec3 mine = ecs.get<wd::Kinematics>(w.me).ecef;
    const sim::Vec3 from = mine - w.site.ned.north * 20000.0;
    const sim::Entity round = ecs.create<wp::MunitionBody, wp::MunitionSeeker>();
    wp::MunitionBody& b = ecs.get<wp::MunitionBody>(round);
    b.type = type_of(library(), "merlin");
    b.phase = wp::phase::kBoost;
    b.s.ecef = from;
    wp::MunitionSeeker& sk = ecs.get<wp::MunitionSeeker>(round);
    sk.state = wp::seeker_state::kTrack;
    sk.axis = sim::normalized(mine - from);  // beam on the receiver
    w.run();
    CHECK(find(w.threats(), ThreatKind::ActiveSeeker) != nullptr);
    sk.axis = sim::normalized(-(mine - from));  // beam away from the receiver
    w.run();
    CHECK(find(w.threats(), ThreatKind::ActiveSeeker) == nullptr);
    sk.axis = sim::normalized(mine - from);
    w.ground.blocked = true;  // a ridge between seeker and receiver
    w.run();
    CHECK(find(w.threats(), ThreatKind::ActiveSeeker) == nullptr);
}

VIPER_TEST("threats: a laser spot needs a laser and its designation on the jet") {
    FeedWorld w;
    sim::Ecs& ecs = w.world.ecs();
    const sim::Vec3 mine = ecs.get<wd::Kinematics>(w.me).ecef;
    const sim::Entity laser = make_emitter(ecs, w.site, wd::emitter::kLaser,
                                           w.site.at(100.0) + w.site.ned.north * 5000.0, mine);
    w.run();
    CHECK(w.threats().empty());
    designate(ecs, laser, w.me, wd::designation::kLaserSpot);
    w.run();
    CHECK(w.threats().size() == 1);
    CHECK(find(w.threats(), ThreatKind::LaserSpot) != nullptr);
}

VIPER_TEST("threats: a merlin is silent until its seeker activates") {
    SessionWorld w;
    sim::Ecs& ecs = w.world.ecs();
    const sim::Entity target = make_aircraft(ecs, w.site, w.site.at(8000.0));
    const sim::Vec3 there = ecs.get<wd::Kinematics>(target).ecef;
    const sim::Vec3 from = w.site.at(8000.0) - w.site.ned.north * 30000.0;
    const sim::Entity shooter = make_emitter(ecs, w.site, wd::emitter::kTrackRadar, from, there);
    designate(ecs, shooter, target, wd::designation::kTrack);
    const sim::SimId round =
        w.spawn("merlin", ecs.sim_id(shooter), ecs.sim_id(target), from, there);
    const double activation =
        w.session.library[type_of(w.session.library, "merlin")].seeker.activation_range;

    double first_heard = -1.0;
    for (int i = 0; i < 6000 && first_heard < 0.0; ++i) {
        w.run(4);
        const sim::Entity m = ecs.find(round);
        if (m.is_null()) {
            break;
        }
        const double range = sim::norm(ecs.get<wp::MunitionBody>(m).s.ecef - there);
        const th::Threat* t =
            find(w.session.threat_feed.threats(ecs.sim_id(target)), ThreatKind::ActiveSeeker);
        if (t != nullptr) {
            CHECK(t->source == round);
            first_heard = range;
        }
    }
    CHECK(first_heard > 0.0);
    CHECK(first_heard > activation - 200.0);
    CHECK(first_heard < activation + 50.0);
}

VIPER_TEST("threats: kestrel and eel shots never show") {
    for (const char* weapon : {"kestrel", "eel"}) {
        SessionWorld w;
        sim::Ecs& ecs = w.world.ecs();
        const sim::Entity target = make_aircraft(ecs, w.site, w.site.at(8000.0));
        const sim::Vec3 there = ecs.get<wd::Kinematics>(target).ecef;
        const sim::Vec3 from = there - w.site.ned.north * 4000.0;
        // The target radiates, so the eel has something to home on.
        wd::Emitter em;
        em.kind = wd::emitter::kSearchRadar;
        em.on = 1;
        em.power = 1.0;
        em.boresight_body = {-1.0, 0.0, 0.0};
        em.beam_half_angle = 0.5;
        ecs.add<wd::Emitter>(target, em);
        const sim::SimId target_id = ecs.sim_id(target);
        const sim::SimId round = w.spawn(weapon, {}, target_id, from, there);

        bool tracked = false;
        for (int i = 0; i < 2000; ++i) {
            w.run(4);
            CHECK(w.session.threat_feed.threats(target_id).empty());
            const sim::Entity m = ecs.find(round);
            if (m.is_null()) {
                break;
            }
            tracked = tracked || ecs.get<wp::MunitionSeeker>(m).state == wp::seeker_state::kTrack;
        }
        CHECK(tracked);
    }
}

VIPER_TEST("threats: the launch ring records launcher, type and tick, capped at 32") {
    SessionWorld w;
    w.run(10);
    const sim::Vec3 from = w.site.at(8000.0);
    const sim::Vec3 to = from + w.site.ned.north * 1000.0;
    const sim::SimId launcher{77};
    (void)w.spawn("merlin", launcher, {}, from, to);
    w.run(8);
    const std::span<const th::Launch> ring = w.session.threat_feed.launches();
    CHECK(ring.size() == 1);
    if (ring.size() == 1) {
        CHECK(ring[0].launcher == launcher);
        CHECK(ring[0].type == type_of(w.session.library, "merlin"));
        CHECK(ring[0].tick == 10);
    }
    for (int i = 0; i < 40; ++i) {
        (void)w.spawn("kestrel", launcher, {}, from + w.site.ned.east * (100.0 * i), to);
    }
    w.run(8);
    const std::span<const th::Launch> capped = w.session.threat_feed.launches();
    CHECK(capped.size() == th::kLaunchRingSize);
    CHECK(capped.back().type == type_of(w.session.library, "kestrel"));
    CHECK(capped.back().launcher == launcher);
    CHECK(std::ranges::none_of(
        capped, [](const th::Launch& l) { return l.type == type_of(library(), "merlin"); }));
}

VIPER_TEST("threats: JetView carries the jet's threats, capped at 16") {
    SessionWorld w;
    fl::Spawn spawn;
    spawn.elevation = 0.0;
    spawn.altitude = 6000.0;
    spawn.tas = 200.0;
    w.session.flight.populate(w.world, spawn);
    w.run(4);
    CHECK(w.session.published(w.world).player.threat_count == 0);

    sim::Ecs& ecs = w.world.ecs();
    sim::SimId jet;
    ecs.each<fl::StoresControl>(
        [&](sim::Entity e, const fl::StoresControl&) { jet = ecs.sim_id(e); });
    const sim::Entity me = ecs.find(jet);
    const sim::Vec3 mine = ecs.get<wd::Kinematics>(me).ecef;
    // Farthest first: the strongest (nearest) emitter is created last, so
    // a feed that kept creation order would put the weakest first.
    for (int i = 19; i >= 0; --i) {
        const sim::Entity radar =
            make_emitter(ecs, w.site, wd::emitter::kTrackRadar,
                         mine + w.site.ned.north * (10000.0 + 1000.0 * i), mine);
        designate(ecs, radar, ecs.find(jet), wd::designation::kTrack);
    }
    w.run(4);
    const fl::JetView v = w.session.published(w.world).player;
    CHECK(w.session.threat_feed.threats(jet).size() == 20);
    CHECK(v.threat_count == 16);
    CHECK(v.threats[0].signal >= v.threats[15].signal);
    CHECK(v.threats[0].source == w.session.threat_feed.threats(jet)[0].source);
}

VIPER_TEST("threats: the feed after a snapshot load equals the uninterrupted run") {
    SessionWorld a;
    sim::Ecs& ecs = a.world.ecs();
    const sim::Entity target = make_aircraft(ecs, a.site, a.site.at(8000.0));
    const sim::SimId target_id = ecs.sim_id(target);
    const sim::Vec3 there = ecs.get<wd::Kinematics>(target).ecef;
    const sim::Vec3 from = there - a.site.ned.north * 15000.0;
    const sim::Entity shooter = make_emitter(ecs, a.site, wd::emitter::kTrackRadar, from, there);
    designate(ecs, shooter, target, wd::designation::kIlluminate);
    (void)a.spawn("merlin", ecs.sim_id(shooter), target_id, from, there);

    // Until the seeker is heard, then to a Systems tick boundary.
    for (int i = 0; i < 2000; ++i) {
        a.run(4);
        if (find(a.session.threat_feed.threats(target_id), ThreatKind::ActiveSeeker) != nullptr) {
            break;
        }
    }
    a.run(4);
    CHECK(a.session.threat_feed.threats(target_id).size() == 2);

    SessionWorld b;
    const sim::LoadResult r = b.session.load_snapshot(b.world, sim::save_snapshot(a.world));
    CHECK(r.ok);

    const auto same_set = [&] {
        const auto x = a.session.threat_feed.threats(target_id);
        const auto y = b.session.threat_feed.threats(target_id);
        return std::ranges::equal(x, y, [](const th::Threat& p, const th::Threat& q) {
            return p.kind == q.kind && p.source == q.source && p.type == q.type;
        });
    };
    CHECK(same_set());
    for (const th::Threat& t : b.session.threat_feed.threats(target_id)) {
        CHECK(t.new_this_update == 0);
    }
    CHECK(b.session.threat_feed.launches().size() == 1);
    CHECK(b.session.threat_feed.launches()[0].tick == a.session.threat_feed.launches()[0].tick);

    a.run(4);
    b.run(4);
    CHECK(same_set());
    const auto x = a.session.threat_feed.threats(target_id);
    const auto y = b.session.threat_feed.threats(target_id);
    for (std::size_t i = 0; i < std::min(x.size(), y.size()); ++i) {
        CHECK(x[i].signal == y[i].signal);
        CHECK(x[i].bearing_body[0] == y[i].bearing_body[0]);
        CHECK(x[i].bearing_body[1] == y[i].bearing_body[1]);
    }
}

VIPER_TEST("threats: a drone turns on seeker activation, not before") {
    DroneSession w;
    sim::Ecs& ecs = w.world.ecs();
    const sim::Entity target = w.drone({beam_on(tg::trigger::kOnSeekerActive)});
    const sim::Vec3 there = w.position(target);
    const sim::Vec3 from = there - w.site.ned.north * 30000.0;
    const sim::Entity shooter = make_emitter(ecs, w.site, wd::emitter::kTrackRadar, from, there);
    designate(ecs, shooter, target, wd::designation::kTrack);
    const sim::SimId round =
        w.spawn("merlin", ecs.sim_id(shooter), ecs.sim_id(target), from, there);
    const wp::WeaponDefinition& def = w.session.library[type_of(w.session.library, "merlin")];

    sim::Tick radiating_at = 0;
    sim::Tick armed_at = 0;
    for (int i = 0; i < 24000 && armed_at == 0; ++i) {
        w.run(1);
        const sim::Entity m = ecs.find(round);
        if (m.is_null()) {
            break;
        }
        if (radiating_at == 0 &&
            wp::seeker_radiating(ecs, m, ecs.get<wp::MunitionBody>(m),
                                 ecs.get<wp::MunitionSeeker>(m), def, w.world.tick())) {
            radiating_at = w.world.tick();
        }
        if (w.script(target).armed != 0) {
            armed_at = w.world.tick();
        }
    }
    CHECK(radiating_at > 0);
    CHECK(armed_at >= radiating_at);
    CHECK(armed_at <= radiating_at + 4);
    w.run(4);
    CHECK(w.script(target).load > 3.0);
}

VIPER_TEST("threats: a drone launch trigger fires on a new active seeker") {
    DroneSession w;
    sim::Ecs& ecs = w.world.ecs();
    const sim::Entity target = w.drone({beam_on(tg::trigger::kOnLaunchDetected)});
    const sim::Vec3 there = w.position(target);
    const sim::Vec3 from = there - w.site.ned.north * 30000.0;
    const sim::Entity shooter = make_emitter(ecs, w.site, wd::emitter::kTrackRadar, from, there);
    designate(ecs, shooter, target, wd::designation::kTrack);
    const sim::SimId round =
        w.spawn("merlin", ecs.sim_id(shooter), ecs.sim_id(target), from, there);
    const wp::WeaponDefinition& def = w.session.library[type_of(w.session.library, "merlin")];

    sim::Tick radiating_at = 0;
    sim::Tick armed_at = 0;
    for (int i = 0; i < 24000 && armed_at == 0; ++i) {
        w.run(1);
        const sim::Entity m = ecs.find(round);
        if (m.is_null()) {
            break;
        }
        if (radiating_at == 0 &&
            wp::seeker_radiating(ecs, m, ecs.get<wp::MunitionBody>(m),
                                 ecs.get<wp::MunitionSeeker>(m), def, w.world.tick())) {
            radiating_at = w.world.tick();
        }
        if (w.script(target).armed != 0) {
            armed_at = w.world.tick();
        }
    }
    CHECK(radiating_at > 0);
    CHECK(armed_at >= radiating_at);
    CHECK(armed_at <= radiating_at + 4);
}

VIPER_TEST("threats: a seeker trigger stays quiet under illumination alone") {
    DroneSession w;
    sim::Ecs& ecs = w.world.ecs();
    const sim::Entity target = w.drone({beam_on(tg::trigger::kOnSeekerActive)});
    const sim::Vec3 there = w.position(target);
    const sim::Vec3 from = there - w.site.ned.north * 20000.0;
    const sim::Entity illuminator =
        make_emitter(ecs, w.site, wd::emitter::kTrackRadar, from, there);
    designate(ecs, illuminator, target, wd::designation::kIlluminate);
    w.run(400);
    CHECK(w.script(target).leg == 0 && w.script(target).armed == 0);
}

VIPER_TEST("threats: a drone launch trigger fires on new illumination and re-arms") {
    DroneSession w;
    sim::Ecs& ecs = w.world.ecs();
    // Unmanoeuvring legs keep the drone inside the narrow radar beams.
    const tg::Leg leg{.until_tick = 40, .trigger = tg::trigger::kOnLaunchDetected};
    sim::Entity target = w.drone({leg, leg, leg});
    const sim::Vec3 there = w.position(target);
    const sim::Vec3 from = there - w.site.ned.north * 20000.0;
    sim::Entity first = make_emitter(ecs, w.site, wd::emitter::kTrackRadar, from, there);
    designate(ecs, first, target, wd::designation::kTrack);
    w.run(100);
    CHECK(w.script(target).leg == 0 && w.script(target).armed == 0);

    designate(ecs, first, target, wd::designation::kIlluminate);
    w.run(200);
    // Still illuminated: the second leg waits.
    CHECK(w.script(target).leg == 1 && w.script(target).armed == 0);

    const sim::SimId target_id = ecs.sim_id(target);
    const sim::SimId first_id = ecs.sim_id(first);
    const std::vector<std::uint8_t> saved = sim::save_snapshot(w.world);
    w.run(100);
    const std::uint64_t hash = w.world.state_hash();
    CHECK(w.session.load_snapshot(w.world, saved).ok);
    w.run(100);
    CHECK(w.world.state_hash() == hash);
    target = ecs.find(target_id);
    first = ecs.find(first_id);
    CHECK(w.script(target).leg == 1 && w.script(target).armed == 0);

    designate(ecs, first, target, wd::designation::kTrack);
    w.run(8);
    designate(ecs, first, target, wd::designation::kIlluminate);
    w.run(200);
    CHECK(w.script(target).leg == 2 && w.script(target).armed == 0);

    // A second illuminator is new while the first is still on.
    const sim::Entity second = make_emitter(ecs, w.site, wd::emitter::kTrackRadar,
                                            from + w.site.ned.east * 5000.0, w.position(target));
    designate(ecs, second, target, wd::designation::kIlluminate);
    w.run(200);
    CHECK(w.script(target).leg == 3);
}

VIPER_TEST("threats: kestrel and eel shots fire neither drone trigger") {
    for (const char* weapon : {"kestrel", "eel"}) {
        for (const std::uint8_t trigger :
             {tg::trigger::kOnLaunchDetected, tg::trigger::kOnSeekerActive}) {
            DroneSession w;
            sim::Ecs& ecs = w.world.ecs();
            const sim::Entity target = w.drone({beam_on(trigger)});
            const sim::Vec3 there = w.position(target);
            // The drone flies south: the kestrel chases its hot tail, the eel
            // meets it head on.
            const double north = std::string_view{weapon} == "kestrel" ? 1500.0 : -4000.0;
            const sim::Vec3 from = there + w.site.ned.north * north;
            // The drone radiates, so the eel has something to home on.
            wd::Emitter& em = ecs.get<wd::Emitter>(target);
            em.kind = wd::emitter::kSearchRadar;
            em.on = 1;
            em.power = 1.0;
            em.boresight_body = {1.0, 0.0, 0.0};
            em.beam_half_angle = 0.5;
            const sim::SimId round = w.spawn(weapon, {}, ecs.sim_id(target), from, there);

            bool tracked = false;
            for (int i = 0; i < 2000; ++i) {
                w.run(4);
                CHECK(w.script(target).armed == 0);
                const sim::Entity m = ecs.find(round);
                if (m.is_null()) {
                    break;
                }
                tracked =
                    tracked || ecs.get<wp::MunitionSeeker>(m).state == wp::seeker_state::kTrack;
            }
            CHECK(tracked);
        }
    }
}
