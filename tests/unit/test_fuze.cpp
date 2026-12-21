// W11 P1: the fuze and the damage model (docs/plans/W11-fuze-and-damage.md):
// closest approach on a segment, arming, the proximity delay, the impact
// triggers, the falloff and the factors, and the snapshot of a round in its
// delay. The world is the munition dynamics and the fuze over a flat plane,
// with a mover for the targets (the flight and the drones do that in the
// game); the round is a scratch copy of test_round (no motor, almost no
// drag), so its path is a plain ballistic arc and the geometry below can be
// read by hand.
#include "guidance_test_support.hpp"

#include <viper/session/session.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace {

using Edits = std::vector<std::pair<std::string, std::string>>;

// A proximity round that arms at once, with no delay and a 2 m trigger radius
// (smaller than a tick's travel at 1500 m/s) and no drag to speak of.
Edits proximity(const Edits& more = {}) {
    Edits e = {{"@fuze", "proximity"},     {"arm_time", "0"},         {"arm_distance", "0"},
               {"trigger_radius", "2"},    {"delay_gain", "0"},       {"damage_radius", "12"},
               {"damage_at_centre", "10"}, {"reference_area", "1e-6"}};
    for (const auto& m : more) {
        bool found = false;
        for (auto& x : e) {
            if (x.first == m.first) {
                x.second = m.second;
                found = true;
            }
        }
        if (!found) {
            e.push_back(m);
        }
    }
    return e;
}

struct FuzeWorld {
    std::unique_ptr<sim::World> world;
    wd::Environment env;
    std::unique_ptr<wp::MunitionSystem> munitions;
    std::unique_ptr<wp::FuzeSystem> fuze;
    const wp::WeaponLibrary& lib;
    sim::EventBuffer events;
    Site site;

    explicit FuzeWorld(const wp::WeaponLibrary& l, bool with_fuze = true, std::uint64_t seed = 21)
        : lib(l) {
        world = std::make_unique<sim::World>(seed);
        sim::register_engine_components(world->ecs());
        wd::register_components(world->ecs());
        wp::register_components(world->ecs());
        // The mover first: it runs ahead of the dynamics and the fuze, as the
        // flight does in the session.
        world->add_system(sim::RateGroup::Physics, "test.mover", [](sim::World& w) {
            w.ecs().each<wd::Kinematics, wd::Health>(
                [](sim::Entity, wd::Kinematics& k, wd::Health&) {
                    k.ecef += k.velocity * sim::kTickSeconds;
                });
        });
        munitions = std::make_unique<wp::MunitionSystem>(*world, env, lib);
        munitions->set_event_sink(&events);
        if (with_fuze) {
            fuze = std::make_unique<wp::FuzeSystem>(*world, env, lib, *munitions);
            fuze->set_event_sink(&events);
        }
    }

    [[nodiscard]] sim::Vec3 origin() const { return site.at(3000.0); }
    [[nodiscard]] sim::Vec3 north() const { return site.ned.north; }
    [[nodiscard]] sim::Vec3 east() const { return site.ned.east; }
    [[nodiscard]] sim::Vec3 up() const { return site.ned.down * -1.0; }

    sim::SimId spawn(std::uint16_t type, const sim::Vec3& pos, const sim::Vec3& vel,
                     sim::SimId launcher = {}) {
        wp::LaunchState ls;
        ls.ecef = pos;
        ls.velocity = vel;
        ls.attitude = site.attitude(sim::norm(vel) > 1.0 ? vel : north());
        ls.launcher = launcher;
        ls.side = 1;
        return world->ecs().sim_id(wp::spawn_munition(*world, lib, type, ls, &events));
    }

    sim::SimId target(const sim::Vec3& pos, const sim::Vec3& vel = {}, double size = 0.0,
                      std::uint8_t category = wd::category::kAir, std::uint8_t hardness = 0,
                      double health = 100.0) {
        const sim::Entity e = world->ecs().create<wd::Kinematics, wd::Signature, wd::Health>();
        world->ecs().get<wd::Kinematics>(e).ecef = pos;
        world->ecs().get<wd::Kinematics>(e).velocity = vel;
        wd::Signature& sig = world->ecs().get<wd::Signature>(e);
        sig.size = size;
        sig.category = category;
        sig.hardness = hardness;
        world->ecs().get<wd::Health>(e).value = health;
        return world->ecs().sim_id(e);
    }

    template <typename T>
    [[nodiscard]] const T& get(sim::SimId id) const {
        return world->ecs().get<T>(world->ecs().find(id));
    }
    [[nodiscard]] const wp::MunitionBody& body(sim::SimId id) const {
        return get<wp::MunitionBody>(id);
    }
    [[nodiscard]] const wp::MunitionFuze& fuze_of(sim::SimId id) const {
        return get<wp::MunitionFuze>(id);
    }
    [[nodiscard]] double health(sim::SimId id) const { return get<wd::Health>(id).value; }
    [[nodiscard]] bool dead(sim::SimId id) const { return get<wd::Health>(id).dead != 0; }
    [[nodiscard]] sim::Vec3 pos(sim::SimId id) const { return get<wd::Kinematics>(id).ecef; }

    // Steps until the round is Dead; the number of ticks stepped, or -1.
    int run_to_death(sim::SimId id, int max_ticks) {
        for (int i = 1; i <= max_ticks; ++i) {
            world->step();
            if (body(id).phase == wp::phase::kDead) {
                return i;
            }
        }
        return -1;
    }

    [[nodiscard]] std::vector<sim::PresentationEvent> drain() {
        std::vector<sim::PresentationEvent> out;
        events.drain(world->tick(), out);
        return out;
    }
};

int count_kind(const std::vector<sim::PresentationEvent>& ev, sim::EventKind k) {
    int n = 0;
    for (const sim::PresentationEvent& e : ev) {
        n += e.kind == k ? 1 : 0;
    }
    return n;
}

const wp::DamageRecord* record_for(const std::vector<wp::DamageRecord>& r, sim::SimId target) {
    for (const wp::DamageRecord& x : r) {
        if (x.event.target == target) {
            return &x;
        }
    }
    return nullptr;
}

std::vector<wp::DamageRecord> records(const FuzeWorld& w) {
    std::vector<wp::DamageRecord> out;
    const wp::DamageLog* log = wp::damage_log(*w.world);
    if (log != nullptr) {
        for (std::size_t i = 0; i < log->size(); ++i) {
            out.push_back(log->at(i));
        }
    }
    return out;
}

// The round's path with no fuze and no target, one position per tick: the
// ground truth the tests place a target against.
std::vector<sim::Vec3> probe_path(const wp::WeaponLibrary& lib, const sim::Vec3& pos_in_site_up,
                                  double speed, int ticks) {
    FuzeWorld w(lib, false);
    const sim::SimId id = w.spawn(0, w.origin() + pos_in_site_up, w.north() * speed);
    std::vector<sim::Vec3> path;
    for (int i = 0; i < ticks; ++i) {
        w.world->step();
        path.push_back(w.get<wd::Kinematics>(id).ecef);
    }
    return path;
}

}  // namespace

// --- closest approach on a segment -------------------------------------------

VIPER_TEST("fuze: closest approach of a segment against hand geometry") {
    // Passes the origin 3 m abeam, halfway along.
    wp::Approach a = wp::closest_approach({-10.0, 3.0, 0.0}, {10.0, 3.0, 0.0});
    CHECK(std::abs(a.distance - 3.0) < 1e-12);
    CHECK(std::abs(a.t - 0.5) < 1e-12);
    // Closing the whole way: the end is the closest point.
    a = wp::closest_approach({10.0, 0.0, 0.0}, {4.0, 0.0, 0.0});
    CHECK(a.distance == 4.0 && a.t == 1.0);
    // Opening the whole way: the start is.
    a = wp::closest_approach({5.0, 0.0, 0.0}, {8.0, 0.0, 0.0});
    CHECK(a.distance == 5.0 && a.t == 0.0);
    // No relative motion.
    a = wp::closest_approach({0.0, 3.0, 4.0}, {0.0, 3.0, 4.0});
    CHECK(a.distance == 5.0 && a.t == 0.0);
    // Oblique, in three dimensions: the line (1,1,0) + s(1,-1,1) passes the
    // origin at s = 0 .. its foot is where dot(p, d) = 0: s = 0 -> p = (1,1,0),
    // dot = 0, so the foot is the start at distance sqrt(2) (t = 0 clamps).
    a = wp::closest_approach({1.0, 1.0, 0.0}, {2.0, 0.0, 1.0});
    CHECK(std::abs(a.distance - std::sqrt(2.0)) < 1e-12);
    CHECK(a.t == 0.0);
}

VIPER_TEST("fuze: a pass entirely inside one tick at 1500 m/s closing is not missed") {
    // One tick of 1500 m/s closing is 3.75 m. A 1 m abeam pass between two
    // samples 1.875 m either side is 2.125 m from both ends and 1 m at best.
    const double step = 1500.0 * sim::kTickSeconds;
    CHECK(std::abs(step - 3.75) < 1e-12);
    const wp::Approach a = wp::closest_approach({step / 2.0, 1.0, 0.0}, {-step / 2.0, 1.0, 0.0});
    CHECK(std::abs(a.distance - 1.0) < 1e-12);
    CHECK(std::abs(a.t - 0.5) < 1e-12);
    CHECK(std::hypot(step / 2.0, 1.0) > 2.0);  // a point check at 2 m sees neither end
}

VIPER_TEST("fuze: the system triggers on a pass between two ticks (trigger radius 2 m)") {
    Fixture f("fz", proximity());
    const std::vector<sim::Vec3> path = probe_path(*f.lib, {}, 1500.0, 30);
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 1500.0);
    // Between the 20th and 21st tick positions, 1 m abeam.
    const sim::Vec3 mid = (path[19] + path[20]) * 0.5 + w.east() * 1.0;
    const sim::SimId t = w.target(mid);
    CHECK(sim::norm(path[19] - mid) > 2.0);
    CHECK(sim::norm(path[20] - mid) > 2.0);
    CHECK(w.run_to_death(id, 40) > 0);
    CHECK(w.body(id).end_reason == wp::end_reason::kFuzed);
    CHECK(std::abs(w.fuze_of(id).min_miss - 1.0) < 0.01);
    // The burst is at the closest point of the tick: 1 m from the target.
    CHECK(std::abs(sim::norm(w.pos(id) - mid) - 1.0) < 0.01);
    CHECK(w.get<wd::Kinematics>(id).acceleration == sim::Vec3{});
    CHECK(w.health(t) < 100.0);
}

// --- arming -----------------------------------------------------------------

VIPER_TEST("fuze: arming needs the time and the distance, both") {
    wp::Fuze f;
    f.arm_time = 1.0;
    f.arm_distance = 100.0;
    CHECK(!wp::fuze_arms(f, 0.5, 50.0));
    CHECK(!wp::fuze_arms(f, 2.0, 50.0));   // time alone
    CHECK(!wp::fuze_arms(f, 0.5, 500.0));  // distance alone
    CHECK(wp::fuze_arms(f, 1.0, 100.0));   // both, at the limit
    f.arm_time = 0.0;
    f.arm_distance = 0.0;
    CHECK(wp::fuze_arms(f, 0.0, 0.0));
}

namespace {

// A round flies 1500 m/s north into a target of size 6 (direct hit inside 3 m)
// 60 m ahead, on its line. Returns the world's result for the edits.
struct HitResult {
    std::uint8_t reason;
    std::uint8_t armed;
    double health;
    int bursts;
    int destroyed;
    bool dead;
};
HitResult fly_into(const Edits& edits) {
    Fixture f("fz", edits);
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 1500.0);
    const sim::SimId t = w.target(w.origin() + w.north() * 60.0, {}, 6.0);
    const int ticks = w.run_to_death(id, 60);
    CHECK(ticks > 0);
    const std::vector<sim::PresentationEvent> ev = w.drain();
    return {w.body(id).end_reason,
            w.fuze_of(id).armed,
            w.health(t),
            count_kind(ev, sim::EventKind::Burst),
            count_kind(ev, sim::EventKind::Destroyed),
            w.dead(t)};
}

}  // namespace

VIPER_TEST("fuze: a hit before the arming time is a dud; after it, a burst") {
    // 60 m at 1500 m/s is 0.04 s.
    const HitResult dud = fly_into(proximity({{"arm_time", "0.2"}}));
    CHECK(dud.reason == wp::end_reason::kDud);
    CHECK(dud.armed == 0);
    CHECK(dud.health == 100.0);
    CHECK(dud.bursts == 0);
    CHECK(dud.destroyed == 1);
    const HitResult hit = fly_into(proximity({{"arm_time", "0.02"}}));
    CHECK(hit.reason == wp::end_reason::kFuzed);
    CHECK(hit.armed == 1);
    CHECK(hit.health < 100.0);
    CHECK(hit.bursts == 1);
    CHECK(hit.destroyed == 1);
}

VIPER_TEST("fuze: a hit before the arming distance is a dud; after it, a burst") {
    const HitResult dud = fly_into(proximity({{"arm_distance", "100"}}));
    CHECK(dud.reason == wp::end_reason::kDud);
    CHECK(dud.health == 100.0);
    CHECK(dud.bursts == 0);
    const HitResult hit = fly_into(proximity({{"arm_distance", "40"}}));
    CHECK(hit.reason == wp::end_reason::kFuzed);
    CHECK(hit.health < 100.0);
    CHECK(hit.bursts == 1);
}

VIPER_TEST("fuze: an unarmed round passing a target inside its trigger radius flies on") {
    Fixture f("fz", proximity({{"arm_time", "0.2"}, {"trigger_radius", "8"}}));
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 1500.0);
    const sim::SimId t = w.target(w.origin() + w.north() * 60.0 + w.east() * 4.0);
    w.run_to_death(id, 120);  // 0.3 s: past the arming time, far past the target
    CHECK(w.fuze_of(id).triggered == 0);
    CHECK(w.health(t) == 100.0);
}

VIPER_TEST("fuze: arming is latched in the component") {
    Fixture f("fz", proximity({{"arm_time", "0.01"}, {"trigger_radius", "0"}}));
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 100.0);
    CHECK(w.fuze_of(id).armed == 0);
    CHECK(w.fuze_of(id).launch_point == w.origin());
    CHECK(w.fuze_of(id).min_miss == wp::kNoMiss);
    for (int i = 0; i < 3; ++i) {
        w.world->step();
    }
    CHECK(w.fuze_of(id).armed == 0);  // 7.5 ms
    for (int i = 0; i < 3; ++i) {
        w.world->step();
    }
    CHECK(w.fuze_of(id).armed == 1);  // 15 ms
}

VIPER_TEST("fuze: an armed round stays armed when the condition no longer holds") {
    // Arms by distance (40 m). Once armed, the launch point is moved to the
    // round's own position, so the distance from it is 0 again: an unlatched
    // fuze would be unarmed once more and the hit below a dud.
    Fixture f("fz", proximity({{"arm_distance", "40"}}));
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
    const sim::SimId t = w.target(w.origin() + w.north() * 120.0, {}, 6.0);
    int guard = 0;
    while (w.fuze_of(id).armed == 0 && guard++ < 100) {
        w.world->step();
    }
    CHECK(w.fuze_of(id).armed == 1);
    wp::MunitionFuze& st = w.world->ecs().get<wp::MunitionFuze>(w.world->ecs().find(id));
    st.launch_point = w.pos(id);
    CHECK(!wp::fuze_arms((*f.lib)[0].fuze, w.body(id).s.age,
                         sim::norm(w.body(id).s.ecef - st.launch_point)));
    w.world->step();
    CHECK(w.fuze_of(id).armed == 1);
    CHECK(w.run_to_death(id, 400) > 0);
    CHECK(w.body(id).end_reason == wp::end_reason::kFuzed);  // a burst, not a dud
    CHECK(w.health(t) < 100.0);
}

// --- the proximity delay -----------------------------------------------------

VIPER_TEST("fuze: the delay shortens as the closing speed rises, and is capped") {
    wp::Fuze f;
    f.delay_gain = 4.0;
    CHECK(wp::fuze_delay(f, 200.0) == 0.02);
    CHECK(wp::fuze_delay(f, 1000.0) == 0.004);
    CHECK(wp::fuze_delay(f, 1000.0) < wp::fuze_delay(f, 200.0));
    CHECK(wp::fuze_delay(f, 1.0) == wp::kMaxFuzeDelay);    // slow: the cap
    CHECK(wp::fuze_delay(f, -50.0) == wp::kMaxFuzeDelay);  // opening: the cap
    f.delay_gain = 0.0;
    CHECK(wp::fuze_delay(f, 500.0) == 0.0);
}

namespace {

struct Pass {
    int ticks_to_burst = -1;   // from the tick the delay started to the end of the flight
    double trigger_gap = 0.0;  // m: range to the target when the delay started
    double burst_gap = 0.0;    // m: the burst's distance to the target (the damage event's)
    bool between = false;      // the burst lies between the trigger point and the target
    bool dead = false;
    int delay_ticks = -1;  // what the component scheduled
};

// A round at 600 m/s north, the target 20 m ahead going the same way at
// 400 m/s (a tail chase, 200 m/s closing) or 40 m ahead coming at it at
// 400 m/s (head-on, 1000 m/s closing).
Pass fly_pass(bool head_on) {
    Fixture f("fz", proximity({{"trigger_radius", "8"}, {"delay_gain", "4"}}));
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
    const sim::SimId t = w.target(w.origin() + w.north() * (head_on ? 40.0 : 20.0),
                                  w.north() * (head_on ? -400.0 : 400.0));
    Pass p;
    bool seen = false;
    sim::Tick seen_at = 0;
    sim::Vec3 trigger_point{};
    for (int i = 0; i < 400; ++i) {
        w.world->step();
        if (!seen && w.fuze_of(id).triggered != 0) {
            seen = true;
            seen_at = w.world->tick();
            trigger_point = w.pos(id);
            p.trigger_gap = sim::norm(w.pos(t) - w.pos(id));
            p.delay_ticks = static_cast<int>(w.fuze_of(id).trigger_tick -
                                             static_cast<std::uint32_t>(seen_at - 1));
        }
        if (w.body(id).phase == wp::phase::kDead) {
            p.dead = true;
            break;
        }
    }
    if (!p.dead || !seen) {
        return p;
    }
    p.ticks_to_burst = static_cast<int>(w.world->tick() - seen_at);
    const std::vector<wp::DamageRecord> r = records(w);
    const wp::DamageRecord* rec = record_for(r, t);
    CHECK(rec != nullptr);
    if (rec != nullptr) {
        p.burst_gap = rec->event.distance;
    }
    const sim::Vec3 burst = w.pos(id);
    const sim::Vec3 to_target = w.pos(t) - trigger_point;
    p.between = sim::dot(burst - trigger_point, to_target) > 0.0 &&
                sim::norm(burst - trigger_point) < sim::norm(to_target);
    return p;
}

}  // namespace

VIPER_TEST("fuze: the burst lies between trigger and target in a tail chase, near it head-on") {
    const Pass tail = fly_pass(false);
    const Pass head = fly_pass(true);
    CHECK(tail.dead && head.dead);
    // The delay is delay_gain / closing: 0.02 s (8 ticks) against 0.004 s (2).
    CHECK(tail.delay_ticks >= 8 && tail.delay_ticks <= 9);
    CHECK(head.delay_ticks == 2);
    CHECK(head.ticks_to_burst < tail.ticks_to_burst);
    // Tail chase: the round keeps closing at 0.5 m a tick while it waits, so it
    // bursts some 4 m short of where it started the delay, between there and
    // the target, not at it.
    CHECK(tail.trigger_gap < 8.0 && tail.trigger_gap > 7.4);
    CHECK(tail.between);
    CHECK(tail.burst_gap < tail.trigger_gap);
    CHECK(tail.burst_gap > 2.9 && tail.burst_gap < 4.6);
    // Head-on: two ticks at 2.5 m each from at most 8 m: within 3 m of it.
    CHECK(head.trigger_gap < 8.0 && head.trigger_gap > 5.4);
    CHECK(head.burst_gap < 3.1);
    CHECK(head.burst_gap < tail.burst_gap);
}

VIPER_TEST("fuze: the burst does not wait for the delay once the range starts to open") {
    // A 5 m abeam pass at 1000 m/s with a delay that would run to the cap
    // (0.25 s): the burst is at the closest point, not 250 m later.
    Fixture f("fz", proximity({{"trigger_radius", "8"}, {"delay_gain", "100"}}));
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
    const sim::SimId t =
        w.target(w.origin() + w.north() * 40.0 + w.east() * 5.0, w.north() * -400.0);
    const int ticks = w.run_to_death(id, 400);
    CHECK(ticks > 0 && ticks < 60);
    CHECK(w.body(id).end_reason == wp::end_reason::kFuzed);
    CHECK(w.fuze_of(id).trigger_target == t);
    CHECK(w.fuze_of(id).trigger_tick > static_cast<std::uint32_t>(w.world->tick()));  // not run out
    const std::vector<wp::DamageRecord> r = records(w);
    CHECK(record_for(r, t) != nullptr);
    CHECK(std::abs(w.fuze_of(id).min_miss - 5.0) < 0.05);
    if (record_for(r, t) != nullptr) {
        CHECK(std::abs(record_for(r, t)->event.distance - 5.0) < 0.05);
    }
}

VIPER_TEST("fuze: a target behind the round does not start the delay") {
    Fixture f("fz", proximity({{"trigger_radius", "8"}}));
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
    // Starts 5 m behind and stays there: inside the radius all along, never ahead.
    const sim::SimId t = w.target(w.origin() - w.north() * 5.0, w.north() * 600.0);
    w.run_to_death(id, 80);
    CHECK(w.fuze_of(id).triggered == 0);
    CHECK(w.health(t) == 100.0);
    CHECK(w.body(id).phase != wp::phase::kDead);
}

VIPER_TEST("fuze: a round never triggers on its launcher, but the burst can hurt it") {
    Fixture f("fz", proximity({{"trigger_radius", "8"}, {"damage_radius", "30"}}));
    FuzeWorld w(*f.lib);
    // The launcher is well inside the trigger radius, AHEAD of the round and
    // abeam of it (4 m on, 3 m east: 5 m away, clear of the dot ~ 0 boundary
    // the spawn point sits on), so only the exclusion keeps it from being the
    // first thing the round triggers on.
    const sim::SimId launcher = w.target(w.origin() + w.north() * 4.0 + w.east() * 3.0);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0, launcher);
    // Another target 20 m on, 2 m abeam of the other side of the line.
    const sim::SimId other = w.target(w.origin() + w.north() * 20.0 - w.east() * 2.0);
    CHECK(w.run_to_death(id, 80) > 0);
    CHECK(w.fuze_of(id).trigger_target == other);
    // Nor does it count as a miss: min_miss is the other's (at least 6 m,
    // where the 8 m radius first caught it), the launcher passed within 3.1 m.
    CHECK(w.fuze_of(id).min_miss > 5.0);
    const std::vector<wp::DamageRecord> r = records(w);
    const wp::DamageRecord* own = record_for(r, launcher);
    CHECK(own != nullptr);  // own weapons are dangerous
    CHECK(record_for(r, other) != nullptr);
    if (own != nullptr) {
        CHECK(own->event.source == launcher);
        CHECK(own->amount > 0.0);
        CHECK(w.health(launcher) < 100.0);
    }
}

VIPER_TEST(
    "fuze: a tracked target that dies or vanishes mid-delay ends the delay at the tick's end") {
    for (int how = 0; how < 2; ++how) {
        // The delay would run to the cap (0.25 s, 100 ticks); the target is
        // 5 m abeam and static, so the range is still closing a tick after the
        // trigger.
        Fixture f("fz", proximity({{"trigger_radius", "8"}, {"delay_gain", "100"}}));
        const std::vector<sim::Vec3> path = probe_path(*f.lib, {}, 600.0, 40);
        FuzeWorld w(*f.lib);
        const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
        const sim::SimId t = w.target(w.origin() + w.north() * 20.0 + w.east() * 5.0);
        int steps = 0;
        while (w.fuze_of(id).triggered == 0 && steps < 39) {
            w.world->step();
            ++steps;
        }
        CHECK(w.fuze_of(id).triggered == 1 && w.fuze_of(id).trigger_target == t);
        CHECK(w.body(id).phase != wp::phase::kDead);
        CHECK(w.fuze_of(id).trigger_tick > static_cast<std::uint32_t>(w.world->tick()) + 50);
        if (how == 0) {
            w.world->ecs().get<wd::Health>(w.world->ecs().find(t)).dead = 1;  // a wreck
        } else {
            w.world->ecs().destroy(w.world->ecs().find(t));  // gone altogether
        }
        w.world->step();
        ++steps;
        CHECK(w.body(id).phase == wp::phase::kDead);
        CHECK(w.body(id).end_reason == wp::end_reason::kFuzed);
        // At the tick's end (the point the round had reached), not at an
        // interpolated earlier point, and with the Burst event.
        CHECK(sim::norm(w.pos(id) - path[static_cast<std::size_t>(steps) - 1]) < 1e-6);
        CHECK(count_kind(w.drain(), sim::EventKind::Burst) == 1);
    }
}

VIPER_TEST("fuze: of several candidates in one tick the closest proximity pass triggers") {
    // Both inside the 8 m radius on the same tick, 1 m and 2 m abeam of the
    // line; each way round for the creation (SimId) order, so neither "first"
    // nor "last" can pass for "closest".
    for (int first_is_closer = 0; first_is_closer < 2; ++first_is_closer) {
        Fixture f("fz", proximity({{"trigger_radius", "8"}}));
        FuzeWorld w(*f.lib);
        const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
        const sim::Vec3 ahead = w.origin() + w.north() * 20.0;
        const sim::SimId a = w.target(ahead + w.east() * (first_is_closer != 0 ? 1.0 : 2.0));
        const sim::SimId b = w.target(ahead - w.east() * (first_is_closer != 0 ? 2.0 : 1.0));
        CHECK(w.run_to_death(id, 80) > 0);
        CHECK(w.fuze_of(id).trigger_target == (first_is_closer != 0 ? a : b));
    }
}

VIPER_TEST("fuze: of several direct hits in one tick the earliest along the path is the hit") {
    Fixture f("fz", proximity({{"trigger_radius", "0"}}));
    const std::vector<sim::Vec3> path = probe_path(*f.lib, {}, 600.0, 40);
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
    // One tick's segment (path[19] to path[20]), a target at 0.7 of it (made
    // first, so first in SimId order) and one at 0.3: radius 0.1 m, 0.45 m
    // from the segment's start, so no earlier tick touches either.
    const sim::Vec3 late = path[19] + (path[20] - path[19]) * 0.7;
    const sim::Vec3 early = path[19] + (path[20] - path[19]) * 0.3;
    const sim::SimId y = w.target(late, {}, 0.2);
    const sim::SimId x = w.target(early, {}, 0.2);
    CHECK(w.run_to_death(id, 40) == 21);
    CHECK(w.body(id).end_reason == wp::end_reason::kFuzed);
    CHECK(sim::norm(w.pos(id) - early) < 0.02);
    const std::vector<wp::DamageRecord> r = records(w);
    const wp::DamageRecord* rx = record_for(r, x);
    const wp::DamageRecord* ry = record_for(r, y);
    CHECK(rx != nullptr && ry != nullptr);
    if (rx != nullptr && ry != nullptr) {
        CHECK(rx->event.direct);
        CHECK(!ry->event.direct);
        CHECK(std::abs(ry->event.distance - 0.4 * sim::norm(path[20] - path[19])) < 0.02);
    }
}

// --- the damage model ---------------------------------------------------------

VIPER_TEST("fuze: falloff is 1 at the centre, a half at half the radius, 0 at the radius") {
    CHECK(wp::damage_falloff(0.0, 1.0) == 1.0);
    CHECK(wp::damage_falloff(0.5, 1.0) == 0.5);
    CHECK(wp::damage_falloff(1.0, 1.0) == 0.0);
    CHECK(wp::damage_falloff(1.5, 1.0) == 0.0);
    CHECK(wp::damage_falloff(-0.1, 1.0) == 1.0);
    // The shape exponent: (1 - x)^2 is a quarter at half the radius.
    CHECK(wp::damage_falloff(0.0, 2.0) == 1.0);
    CHECK(std::abs(wp::damage_falloff(0.5, 2.0) - 0.25) < 1e-12);
    CHECK(wp::damage_falloff(1.0, 2.0) == 0.0);
    CHECK(wp::damage_falloff(0.5, 0.5) > 0.5);  // below 1 it is gentler
}

VIPER_TEST(
    "fuze: damage_amount applies falloff, category and hardness; a direct hit has no falloff") {
    wp::Fuze f;
    f.damage_radius = 10.0;
    f.damage_at_centre = 8.0;
    f.falloff_shape = 1.0;
    f.category_factor = {1.0, 0.5, 0.25, 2.0};
    f.hardness_factor = {1.0, 0.5, 0.25, 0.125};
    CHECK(wp::damage_amount(f, 0.0, false, 0, 0) == 8.0);
    CHECK(wp::damage_amount(f, 5.0, false, 0, 0) == 4.0);
    CHECK(wp::damage_amount(f, 10.0, false, 0, 0) == 0.0);
    CHECK(wp::damage_amount(f, 5.0, false, 1, 0) == 2.0);  // ground: half
    CHECK(wp::damage_amount(f, 5.0, false, 3, 0) == 8.0);  // munition: double
    CHECK(wp::damage_amount(f, 5.0, false, 0, 2) == 1.0);  // hard: a quarter
    CHECK(wp::damage_amount(f, 5.0, false, 1, 2) == 0.5);  // both
    CHECK(wp::damage_amount(f, 5.0, false, 0, 3) == 0.5);  // very hard: an eighth
    // Direct: no falloff, the factors still apply.
    CHECK(wp::damage_amount(f, 7.0, true, 0, 0) == 8.0);
    CHECK(wp::damage_amount(f, 7.0, true, 1, 2) == 1.0);
    CHECK(wp::damage_amount(f, 99.0, true, 0, 0) == 8.0);
}

VIPER_TEST("fuze: Health falls by the event's damage, the closer target by more, and dies at 0") {
    Fixture f("fz", proximity({{"trigger_radius", "8"}, {"damage_at_centre", "100"}}));
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
    const sim::SimId a = w.target(w.origin() + w.north() * 20.0 + w.east() * 2.0, {}, 0.0,
                                  wd::category::kAir, 0, 100.0);
    const sim::SimId b = w.target(w.origin() + w.north() * 20.0 + w.east() * 6.0, {}, 0.0,
                                  wd::category::kAir, 0, 1000.0);
    const sim::SimId c = w.target(w.origin() + w.north() * 20.0 + w.east() * 14.0, {}, 0.0,
                                  wd::category::kAir, 0, 1000.0);  // outside the 12 m radius
    CHECK(w.run_to_death(id, 80) > 0);
    const std::vector<wp::DamageRecord> r = records(w);
    const wp::DamageRecord* ra = record_for(r, a);
    const wp::DamageRecord* rb = record_for(r, b);
    CHECK(ra != nullptr && rb != nullptr);
    CHECK(record_for(r, c) == nullptr);
    CHECK(w.health(c) == 1000.0);
    if (ra != nullptr && rb != nullptr) {
        CHECK(ra->event.distance < rb->event.distance);
        CHECK(ra->event.weapon_type == 0);
        CHECK(!ra->event.direct);
        const wp::Fuze& fz = (*f.lib)[0].fuze;
        const double want_a = wp::damage_amount(fz, ra->event.distance, false, 0, 0);
        const double want_b = wp::damage_amount(fz, rb->event.distance, false, 0, 0);
        CHECK(ra->amount == want_a);
        CHECK(rb->amount == want_b);
        CHECK(ra->amount > rb->amount);
        CHECK(w.health(b) == 1000.0 - want_b);
        // 100 at the centre, 2 m of a 12 m radius: about 83; it leaves a alive, 17 left.
        CHECK(w.health(a) == 100.0 - want_a);
        CHECK(!w.dead(a));
        CHECK(std::abs(ra->event.direction_body.x * ra->event.direction_body.x +
                       ra->event.direction_body.y * ra->event.direction_body.y +
                       ra->event.direction_body.z * ra->event.direction_body.z - 1.0) < 1e-9);
    }
}

VIPER_TEST("fuze: a target whose Health reaches 0 is dead, once") {
    Fixture f("fz", proximity({{"damage_at_centre", "100"}}));
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
    const sim::SimId t = w.target(w.origin() + w.north() * 20.0 + w.east() * 1.0, {}, 0.0,
                                  wd::category::kAir, 0, 5.0);
    CHECK(w.run_to_death(id, 80) > 0);
    CHECK(w.health(t) == 0.0);
    CHECK(w.dead(t));
    // A dead target is not a candidate: a second round flies past it unmoved.
    const sim::SimId second = w.spawn(0, w.origin() - w.north() * 1.0, w.north() * 600.0);
    w.run_to_death(second, 200);
    CHECK(w.fuze_of(second).triggered == 0);
}

VIPER_TEST("fuze: category and hardness factors reach the target through the system") {
    Fixture f("fz", proximity({{"trigger_radius", "8"},
                               {"damage_at_centre", "100"},
                               {"category_factor_1", "0.5"},
                               {"hardness_factor_2", "0.25"}}));
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
    const sim::Vec3 at = w.origin() + w.north() * 20.0;
    const sim::SimId soft = w.target(at + w.east() * 3.0, {}, 0.0, wd::category::kAir, 0, 1000.0);
    const sim::SimId ground =
        w.target(at + w.east() * 3.0 + w.up() * 0.0, {}, 0.0, wd::category::kGround, 0, 1000.0);
    const sim::SimId hard = w.target(at + w.east() * 3.0, {}, 0.0, wd::category::kAir, 2, 1000.0);
    CHECK(w.run_to_death(id, 80) > 0);
    const std::vector<wp::DamageRecord> r = records(w);
    const double d_soft = 1000.0 - w.health(soft);
    const double d_ground = 1000.0 - w.health(ground);
    const double d_hard = 1000.0 - w.health(hard);
    CHECK(d_soft > 0.0);
    CHECK(std::abs(d_ground - 0.5 * d_soft) < 1e-9);
    CHECK(std::abs(d_hard - 0.25 * d_soft) < 1e-9);
    CHECK(r.size() == 3);
}

VIPER_TEST("fuze: scatter draws from the round's stream and only when set") {
    // Zero scatter: the stream is untouched by the burst.
    {
        Fixture f("fz", proximity({{"trigger_radius", "8"}, {"damage_at_centre", "100"}}));
        FuzeWorld w(*f.lib);
        const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
        const std::uint64_t before = w.body(id).rng.state();
        w.target(w.origin() + w.north() * 20.0 + w.east() * 3.0);
        CHECK(w.run_to_death(id, 80) > 0);
        CHECK(w.body(id).rng.state() == before);
    }
    // Scatter 0.5: the damage is the nominal one times a factor in [0.5, 1.5], the same
    // in two worlds of one seed, and not the same in a world of another.
    double ratio[3] = {0.0, 0.0, 0.0};
    const std::uint64_t seeds[3] = {21, 21, 22};
    for (int k = 0; k < 3; ++k) {
        Fixture f("fz", proximity({{"trigger_radius", "8"},
                                   {"damage_at_centre", "100"},
                                   {"damage_scatter", "0.5"}}));
        FuzeWorld w(*f.lib, true, seeds[k]);
        const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
        const sim::SimId t = w.target(w.origin() + w.north() * 20.0 + w.east() * 3.0, {}, 0.0,
                                      wd::category::kAir, 0, 1000.0);
        const std::uint64_t before = w.body(id).rng.state();
        CHECK(w.run_to_death(id, 80) > 0);
        CHECK(w.body(id).rng.state() != before);
        const std::vector<wp::DamageRecord> r = records(w);
        const wp::DamageRecord* rec = record_for(r, t);
        CHECK(rec != nullptr);
        if (rec != nullptr) {
            const double nominal =
                wp::damage_amount((*f.lib)[0].fuze, rec->event.distance, false, 0, 0);
            ratio[k] = rec->amount / nominal;
            CHECK(ratio[k] >= 0.5 && ratio[k] <= 1.5);
            CHECK(w.health(t) == 1000.0 - rec->amount);
        }
    }
    CHECK(ratio[0] == ratio[1]);
    CHECK(ratio[0] != ratio[2]);
}

// --- impact ------------------------------------------------------------------

namespace {

// A bomb: an impact fuze with a 10 m blast, steep on hard targets.
Edits bomb(const Edits& more = {}) {
    Edits e = {{"@fuze", "impact"},        {"arm_time", "0"},          {"arm_distance", "0"},
               {"trigger_radius", "0"},    {"damage_radius", "10"},    {"damage_at_centre", "100"},
               {"hardness_factor_0", "1"}, {"hardness_factor_3", "0"}, {"reference_area", "1e-6"}};
    for (const auto& m : more) {
        e.push_back(m);
    }
    return e;
}

}  // namespace

VIPER_TEST("fuze: an impact bomb near a hard target does nothing, near a soft one it kills") {
    Fixture f("fz", bomb());
    // Where the bomb lands, found with the fuze out of the way.
    sim::Vec3 landing;
    {
        FuzeWorld p(*f.lib, false);
        const sim::SimId id = p.spawn(0, p.site.at(100.0), p.north() * 50.0);
        CHECK(p.run_to_death(id, 4000) > 0);
        landing = p.pos(id);
    }
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.site.at(100.0), w.north() * 50.0);
    const sim::SimId soft =
        w.target(landing + w.east() * 3.0, {}, 0.0, wd::category::kGround, 0, 5.0);
    const sim::SimId hard =
        w.target(landing - w.east() * 3.0, {}, 0.0, wd::category::kGround, 3, 5.0);
    CHECK(w.run_to_death(id, 4000) > 0);
    CHECK(w.body(id).end_reason == wp::end_reason::kFuzed);
    CHECK(w.dead(soft));
    CHECK(w.health(soft) == 0.0);
    CHECK(!w.dead(hard));
    CHECK(w.health(hard) == 5.0);
    // The hard one was in range but nothing was taken: an event of 0 is not
    // recorded (it would only spend a ring slot); the soft one is.
    const std::vector<wp::DamageRecord> r = records(w);
    CHECK(record_for(r, hard) == nullptr);
    CHECK(record_for(r, soft) != nullptr);
}

namespace {

// Where a bomb dropped as in the tests below lands, found with no fuze system.
sim::Vec3 bomb_landing(const wp::WeaponLibrary& lib) {
    FuzeWorld p(lib, false);
    const sim::SimId id = p.spawn(0, p.site.at(100.0), p.north() * 50.0);
    CHECK(p.run_to_death(id, 4000) > 0);
    return p.pos(id);
}

}  // namespace

VIPER_TEST("fuze: an event of 0 is not recorded and does not kill, nor create the ring") {
    // Hardness 0 takes nothing (factor 0). The target sits at Health 0 with
    // dead == 0 (a state nothing should produce, but tolerated): a zero event
    // must not "kill" it, and a burst that took nothing leaves no log.
    Fixture f("fz", bomb({{"hardness_factor_0", "0"}}));
    const sim::Vec3 landing = bomb_landing(*f.lib);
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.site.at(100.0), w.north() * 50.0);
    const sim::SimId t = w.target(landing + w.east() * 3.0, {}, 0.0, wd::category::kGround, 0, 0.0);
    CHECK(w.run_to_death(id, 4000) > 0);
    CHECK(w.body(id).end_reason == wp::end_reason::kFuzed);
    CHECK(count_kind(w.drain(), sim::EventKind::Burst) == 1);
    CHECK(!w.dead(t));
    CHECK(w.health(t) == 0.0);
    CHECK(wp::damage_log(*w.world) == nullptr);
}

VIPER_TEST("fuze: a ground burst is at the crossing, above the surface, with its events") {
    Fixture f("fz", bomb());
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.site.at(100.0), w.north() * 50.0);
    CHECK(w.run_to_death(id, 4000) > 0);
    CHECK(w.body(id).end_reason == wp::end_reason::kFuzed);
    const sim::Vec3 at = w.pos(id);
    const double h = w.env.height_above_ground(at);
    CHECK(h >= 0.0);
    CHECK(h < 1e-3);  // the crossing, not the 0.1 m below it the step left
    CHECK(w.body(id).s.ecef == at);
    CHECK(w.get<wd::Kinematics>(id).acceleration == sim::Vec3{});
    const std::vector<sim::PresentationEvent> ev = w.drain();
    CHECK(count_kind(ev, sim::EventKind::GroundImpact) == 1);
    CHECK(count_kind(ev, sim::EventKind::Burst) == 1);
    CHECK(count_kind(ev, sim::EventKind::Destroyed) == 1);
    for (const sim::PresentationEvent& e : ev) {
        if (e.kind == sim::EventKind::GroundImpact || e.kind == sim::EventKind::Burst ||
            e.kind == sim::EventKind::Destroyed) {
            CHECK(e.ecef == at);
        }
        if (e.kind == sim::EventKind::Burst) {
            CHECK(e.size == 10.0);  // the damage radius
        }
    }
}

namespace {

// The last step of an unfuzed bomb's fall: where it started and ended (below
// the surface), and the fraction of it at which the surface is crossed.
struct Crossing {
    sim::Vec3 prev, end;
    double t = 0.0;
    int ticks = 0;
};
Crossing bomb_crossing(const wp::WeaponLibrary& lib) {
    FuzeWorld p(lib, false);
    const sim::SimId id = p.spawn(0, p.site.at(100.0), p.north() * 50.0);
    Crossing c;
    c.prev = p.pos(id);
    for (int i = 1; i <= 4000; ++i) {
        p.world->step();
        if (p.body(id).phase == wp::phase::kDead) {
            c.end = p.pos(id);
            c.ticks = i;
            break;
        }
        c.prev = p.pos(id);
    }
    const double h0 = p.env.height_above_ground(c.prev);
    const double h1 = p.env.height_above_ground(c.end);
    CHECK(h0 >= 0.0 && h1 < 0.0);
    c.t = h0 / (h0 - h1);
    return c;
}

}  // namespace

VIPER_TEST("fuze: a direct hit before the ground crossing is the hit, one after it is not") {
    Fixture f("fz", bomb());
    const Crossing c = bomb_crossing(*f.lib);
    CHECK(c.t > 0.2 && c.t < 0.8);
    for (int ground_first = 0; ground_first < 2; ++ground_first) {
        // A tiny target (radius 1 cm) on the last segment: above the surface
        // at half the way to the crossing, or below it, half way on from it.
        const double at = ground_first != 0 ? c.t + 0.5 * (1.0 - c.t) : 0.5 * c.t;
        FuzeWorld w(*f.lib);
        const sim::SimId id = w.spawn(0, w.site.at(100.0), w.north() * 50.0);
        const sim::Vec3 where = c.prev + (c.end - c.prev) * at;
        CHECK(sim::norm(where - c.prev) > 0.02);  // no earlier tick is within its radius
        const sim::SimId t = w.target(where, {}, 0.02, wd::category::kGround, 0, 1000.0);
        CHECK(w.run_to_death(id, 4000) == c.ticks);
        CHECK(w.body(id).end_reason == wp::end_reason::kFuzed);
        const std::vector<sim::PresentationEvent> ev = w.drain();
        CHECK(count_kind(ev, sim::EventKind::Burst) == 1);
        const std::vector<wp::DamageRecord> r = records(w);
        const wp::DamageRecord* rec = record_for(r, t);
        CHECK(rec != nullptr);
        if (rec != nullptr) {
            // Ground first: a ground burst (GroundImpact), the target merely
            // in the blast. Direct first: no GroundImpact, the target is the hit.
            CHECK(rec->event.direct == (ground_first == 0));
            CHECK(count_kind(ev, sim::EventKind::GroundImpact) == (ground_first != 0 ? 1 : 0));
            if (ground_first == 0) {
                CHECK(rec->event.distance < 0.02);
            }
        }
    }
}

VIPER_TEST("fuze: a round deferred to the fuze still times out below the surface") {
    // The deferral leaves a below-ground armed round to the fuze system. If
    // that system never steps it (here: there is none), the flight-time limit
    // must still end it, or it would be immortal.
    Fixture probe_f("fz", bomb());
    const int n = bomb_crossing(*probe_f.lib).ticks;
    const double limit = (static_cast<double>(n) - 0.5) * sim::kTickSeconds;
    Fixture f("fz", bomb({{"max_flight_time", std::to_string(limit)}}));
    FuzeWorld w(*f.lib, false);
    w.munitions->defer_ground_to_fuze();
    const sim::SimId id = w.spawn(0, w.site.at(100.0), w.north() * 50.0);
    CHECK(w.run_to_death(id, 4000) == n);  // ended on the step that crossed it
    CHECK(w.body(id).end_reason == wp::end_reason::kTimeout);
}

VIPER_TEST("fuze: a round that is not armed at the ground is a dud there") {
    Fixture f("fz", bomb({{"arm_distance", "1e6"}}));
    FuzeWorld w(*f.lib);
    const sim::SimId id = w.spawn(0, w.site.at(100.0), w.north() * 50.0);
    const sim::SimId t =
        w.target(w.site.at(0.0) + w.north() * 225.0, {}, 0.0, wd::category::kGround, 0, 5.0);
    CHECK(w.run_to_death(id, 4000) > 0);
    CHECK(w.body(id).end_reason == wp::end_reason::kGround);
    CHECK(w.health(t) == 5.0);
    const std::vector<sim::PresentationEvent> ev = w.drain();
    CHECK(count_kind(ev, sim::EventKind::Burst) == 0);
    CHECK(count_kind(ev, sim::EventKind::GroundImpact) == 1);
    CHECK(wp::damage_log(*w.world) == nullptr);
    // Who ended it: the dynamics system, which leaves the round where its
    // step put it, BELOW the surface (the fuze would have walked back to the
    // crossing, above it). Deferring an unarmed round to the fuze fails here.
    CHECK(w.env.height_above_ground(w.pos(id)) < 0.0);
    CHECK(w.env.height_above_ground(w.body(id).s.ecef) < 0.0);
    for (const sim::PresentationEvent& e : ev) {
        if (e.kind == sim::EventKind::GroundImpact || e.kind == sim::EventKind::Destroyed) {
            CHECK(w.env.height_above_ground(e.ecef) < 0.0);
        }
    }
}

VIPER_TEST("fuze: without a fuze system the dynamics ends an armed round on the ground as before") {
    Fixture f("fz", bomb());
    FuzeWorld w(*f.lib, false);
    const sim::SimId id = w.spawn(0, w.site.at(100.0), w.north() * 50.0);
    CHECK(w.run_to_death(id, 4000) > 0);
    CHECK(w.body(id).end_reason == wp::end_reason::kGround);
}

// --- two rounds, one tick, two targets ----------------------------------------

namespace {

// Two rounds side by side that trigger and burst in the same tick, and two
// targets both inside both blasts. SimIds: r1 < r2 < ta < tb. With `skew`, r1
// and ta (the lower id of each pair) carry one more component, so their
// archetype sorts AFTER the other's: the storage (iteration) order is then
// r2, r1 and tb, ta, the reverse of the SimId order. Nothing else differs, so
// whatever the ring holds must not depend on `skew`.
struct Duo {
    sim::SimId r1, r2, ta, tb;
};
Duo build_duo(FuzeWorld& w, bool skew, double health_a = 1000.0) {
    Duo d;
    d.r1 = w.spawn(0, w.origin(), w.north() * 600.0);
    d.r2 = w.spawn(0, w.origin() + w.east() * 1.0, w.north() * 600.0);
    d.ta = w.target(w.origin() + w.north() * 20.0 + w.east() * 4.0, {}, 0.0, wd::category::kAir, 0,
                    health_a);
    d.tb = w.target(w.origin() + w.north() * 20.0 - w.east() * 2.0, {}, 0.0, wd::category::kAir, 0,
                    1000.0);
    if (skew) {
        w.world->ecs().add(w.world->ecs().find(d.r1), wd::Designation{});
        w.world->ecs().add(w.world->ecs().find(d.ta), wd::Designation{});
    }
    return d;
}

// Steps until both rounds are dead; true if they died in the same tick.
bool run_duo(FuzeWorld& w, const Duo& d) {
    int died1 = -1;
    int died2 = -1;
    for (int i = 1; i <= 80 && (died1 < 0 || died2 < 0); ++i) {
        w.world->step();
        if (died1 < 0 && w.body(d.r1).phase == wp::phase::kDead) {
            died1 = i;
        }
        if (died2 < 0 && w.body(d.r2).phase == wp::phase::kDead) {
            died2 = i;
        }
    }
    return died1 > 0 && died1 == died2;
}

bool same_record(const wp::DamageRecord& a, const wp::DamageRecord& b) {
    return a.tick == b.tick && a.event.target == b.event.target &&
           a.event.source == b.event.source && a.event.munition == b.event.munition &&
           a.event.weapon_type == b.event.weapon_type && a.event.distance == b.event.distance &&
           a.event.direction_body == b.event.direction_body && a.event.direct == b.event.direct &&
           a.amount == b.amount;
}

Edits duo_edits() {
    return proximity(
        {{"trigger_radius", "8"}, {"damage_at_centre", "100"}, {"damage_scatter", "0.5"}});
}

}  // namespace

VIPER_TEST(
    "fuze: damage is applied in SimId order, whatever the storage order, also after a reload") {
    Fixture f("fz", duo_edits());
    // The reference: storage order is SimId order.
    FuzeWorld ref(*f.lib);
    const Duo dr = build_duo(ref, false);
    CHECK(run_duo(ref, dr));
    const std::vector<wp::DamageRecord> want = records(ref);
    CHECK(want.size() == 4);

    // The skewed world: iteration order is the reverse of SimId order.
    FuzeWorld a(*f.lib);
    const Duo d = build_duo(a, true);
    CHECK(d.r1 == dr.r1 && d.ta == dr.ta);  // the same ids in both worlds
    // The skew precondition itself (report 123, Notes (a)): the archetype
    // iteration really runs in reverse to the SimId order in this world, so
    // a future ECS iteration-order change fails here instead of making the
    // test pass vacuously. The fuze iterates the same way (MunitionBody +
    // MunitionFuze for the rounds, Health + Kinematics + Signature for the
    // candidates); r1 and ta carry one extra component (Designation), so
    // their archetype sorts after the other's, and within it the lower SimId
    // first (row order).
    {
        std::vector<sim::SimId> order;
        a.world->ecs().each<wp::MunitionBody, wp::MunitionFuze>(
            [&](sim::Entity e, wp::MunitionBody&, wp::MunitionFuze&) {
                order.push_back(a.world->ecs().sim_id(e));
            });
        CHECK(order.size() == 2);
        if (order.size() == 2) {
            CHECK(order[0] == d.r2 && order[1] == d.r1);  // reverse of SimId order
        }
        std::vector<sim::SimId> corder;
        a.world->ecs().each<wd::Health, wd::Kinematics, wd::Signature>(
            [&](sim::Entity e, wd::Health&, wd::Kinematics&, wd::Signature&) {
                corder.push_back(a.world->ecs().sim_id(e));
            });
        CHECK(corder.size() == 2);
        if (corder.size() == 2) {
            CHECK(corder[0] == d.tb && corder[1] == d.ta);  // reverse of SimId order
        }
    }
    for (int i = 0; i < 5; ++i) {
        a.world->step();  // flying, not yet triggered
    }
    CHECK(a.fuze_of(d.r1).triggered == 0 && a.fuze_of(d.r2).triggered == 0);
    const std::vector<std::uint8_t> snap = sim::save_snapshot(*a.world);
    const std::uint64_t hash_at_snapshot = a.world->state_hash();
    FuzeWorld b(*f.lib);
    CHECK(sim::load_snapshot(*b.world, snap).ok);
    CHECK(b.world->state_hash() == hash_at_snapshot);

    CHECK(run_duo(a, d));
    CHECK(run_duo(b, d));
    CHECK(a.world->state_hash() == b.world->state_hash());
    const std::vector<wp::DamageRecord> got_a = records(a);
    const std::vector<wp::DamageRecord> got_b = records(b);
    CHECK(got_a.size() == 4 && got_b.size() == 4);
    if (got_a.size() != 4 || got_b.size() != 4 || want.size() != 4) {
        return;
    }
    // The ring: round by round (SimId order), and within a round target by
    // target (SimId order), though the storage order is the reverse of both.
    CHECK(got_a[0].event.munition == d.r1 && got_a[0].event.target == d.ta);
    CHECK(got_a[1].event.munition == d.r1 && got_a[1].event.target == d.tb);
    CHECK(got_a[2].event.munition == d.r2 && got_a[2].event.target == d.ta);
    CHECK(got_a[3].event.munition == d.r2 && got_a[3].event.target == d.tb);
    for (std::size_t i = 0; i < 4; ++i) {
        CHECK(same_record(got_a[i], got_b[i]));  // a reload changes nothing
        CHECK(same_record(got_a[i], want[i]));   // nor does the storage order: the scatter
                                                 // draws went to the same targets
        CHECK(got_a[i].amount > 0.0);
    }
}

VIPER_TEST("fuze: an entity a burst of the tick already killed takes nothing and is not logged") {
    // ta has 5 Health: r1's event (first in order) kills it, r2's reaches a wreck.
    Fixture f("fz", duo_edits());
    FuzeWorld w(*f.lib);
    const Duo d = build_duo(w, false, 5.0);
    CHECK(run_duo(w, d));
    CHECK(w.dead(d.ta) && w.health(d.ta) == 0.0);
    const std::vector<wp::DamageRecord> r = records(w);
    int on_ta = 0;
    for (const wp::DamageRecord& x : r) {
        on_ta += x.event.target == d.ta ? 1 : 0;
    }
    CHECK(on_ta == 1);
    CHECK(r.size() == 3);  // r1->ta, r1->tb, r2->tb
    if (!r.empty()) {
        CHECK(r[0].event.munition == d.r1 && r[0].event.target == d.ta);
    }
}

// --- snapshot ----------------------------------------------------------------

VIPER_TEST("fuze: a round in its delay reloads to the same hash and the same burst") {
    // A slow closing speed makes a long delay (the 0.25 s cap would outlast the
    // pass, so the target is a chase ahead of the round at nearly its speed).
    Fixture f("fz",
              proximity({{"trigger_radius", "8"}, {"delay_gain", "4"}, {"damage_scatter", "0.3"}}));
    auto build = [&](FuzeWorld& w) {
        const sim::SimId id = w.spawn(0, w.origin(), w.north() * 600.0);
        w.target(w.origin() + w.north() * 20.0, w.north() * 400.0);
        return id;
    };
    FuzeWorld a(*f.lib);
    const sim::SimId id = build(a);
    int guard = 0;
    while (a.fuze_of(id).triggered == 0 && guard++ < 400) {
        a.world->step();
    }
    a.world->step();  // one more: mid-delay
    CHECK(a.fuze_of(id).triggered == 1);
    CHECK(a.body(id).phase != wp::phase::kDead);
    const wp::MunitionFuze saved = a.fuze_of(id);
    const std::vector<std::uint8_t> snap = sim::save_snapshot(*a.world);
    const std::uint64_t hash_at_snapshot = a.world->state_hash();

    FuzeWorld b(*f.lib);
    CHECK(sim::load_snapshot(*b.world, snap).ok);
    CHECK(b.world->state_hash() == hash_at_snapshot);
    CHECK(b.fuze_of(id).armed == saved.armed);
    CHECK(b.fuze_of(id).triggered == saved.triggered);
    CHECK(b.fuze_of(id).launch_point == saved.launch_point);
    CHECK(b.fuze_of(id).min_miss == saved.min_miss);
    CHECK(b.fuze_of(id).trigger_tick == saved.trigger_tick);
    CHECK(b.fuze_of(id).trigger_target == saved.trigger_target);

    CHECK(a.run_to_death(id, 400) > 0);
    CHECK(b.run_to_death(id, 400) > 0);
    CHECK(b.body(id).end_reason == wp::end_reason::kFuzed);
    CHECK(a.world->state_hash() == b.world->state_hash());
    CHECK(a.world->tick() == b.world->tick());
    // The ring made by the burst is part of the state: it reloads too.
    CHECK(wp::damage_log(*a.world) != nullptr);
    const std::vector<std::uint8_t> snap2 = sim::save_snapshot(*a.world);
    FuzeWorld c(*f.lib);
    CHECK(sim::load_snapshot(*c.world, snap2).ok);
    CHECK(c.world->state_hash() == a.world->state_hash());
    CHECK(records(c).size() == records(a).size());
}

VIPER_TEST("fuze: the damage ring keeps the newest events and reads them oldest first") {
    wp::DamageLog log;
    CHECK(log.size() == 0);
    for (std::uint64_t i = 1; i <= wp::kDamageRingSize + 5; ++i) {
        wp::DamageRecord r;
        r.tick = i;
        r.event.target = sim::SimId{i};
        r.event.munition = sim::SimId{i + 100};
        r.amount = static_cast<double>(i);
        log.push(r);
    }
    CHECK(log.size() == wp::kDamageRingSize);
    CHECK(log.at(0).tick == 6);
    CHECK(log.at(wp::kDamageRingSize - 1).tick == wp::kDamageRingSize + 5);
    CHECK(log.at(3).event.target.value == 9);
    CHECK(log.at(3).event.munition.value == 109);
}

// --- the session ---------------------------------------------------------------

// The fuze recovers start-of-tick positions from end-of-tick ones, so it must
// step after everything that moves the entities it tests, and after the
// dynamics it takes the ground contact from. World::step runs a rate group's
// systems in registration order and the Session's member order is the
// registration order: a reordered member would cost a tick of lag silently
// (the same guard as test_guidance's for weapons.guidance).
VIPER_TEST("fuze: session — weapons.fuze runs after weapons.dynamics and vehicles.step") {
    sim::World world(11);
    session::Session session(world, data_dir(), nullptr);
    const auto& systems = world.systems(sim::RateGroup::Physics);
    std::size_t fuze_at = systems.size();
    std::size_t dynamics_at = systems.size();
    std::size_t vehicles_at = systems.size();
    std::size_t flight_at = systems.size();
    for (std::size_t i = 0; i < systems.size(); ++i) {
        if (systems[i].name == "weapons.fuze") {
            fuze_at = i;
        } else if (systems[i].name == "weapons.dynamics") {
            dynamics_at = i;
        } else if (systems[i].name == "vehicles.step") {
            vehicles_at = i;
        } else if (systems[i].name == "flight.environment") {
            flight_at = i;
        }
    }
    CHECK(fuze_at != systems.size());
    CHECK(dynamics_at != systems.size());
    CHECK(vehicles_at != systems.size());
    CHECK(flight_at != systems.size());
    CHECK(dynamics_at < fuze_at);
    CHECK(vehicles_at < fuze_at);
    CHECK(flight_at < fuze_at);
    // Exactly once, and nothing registered after it moves entities: it is last.
    CHECK(fuze_at + 1 == systems.size());
}
