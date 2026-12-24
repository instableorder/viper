// Presentation history (R3): sampling between published ticks, entity
// matching by id, history limits and the display-lead filter.
#include "test_harness.hpp"

#include <viper/sim/presentation.hpp>

#include <cmath>

using namespace viper::sim;

namespace {

struct Value {
    double x = 0.0;
    static Value lerp(const Value& a, const Value& b, double t) { return {a.x + (b.x - a.x) * t}; }
};

bool near(double a, double b) {
    return std::abs(a - b) < 1e-9;
}

EntityPose pose(std::uint64_t id, double x) {
    return {id, 0, Vec3{x, 0.0, 0.0}, Vec3{}, Quat{}};
}

}  // namespace

VIPER_TEST("presentation: samples between ticks and clamps to the history") {
    PresentationBuffer<Value> buf;
    CHECK(buf.empty());
    CHECK(near(buf.sample(5.0).x, 0.0));
    buf.reset(10, {100.0});
    CHECK(near(buf.interpolated(0.5).x, 100.0));  // one state: nothing to blend
    buf.publish(11, {110.0});
    buf.publish(12, {120.0});
    CHECK(buf.oldest_tick() == 10 && buf.newest_tick() == 12);
    CHECK(near(buf.interpolated(0.0).x, 110.0));
    CHECK(near(buf.interpolated(0.25).x, 112.5));
    CHECK(near(buf.interpolated(1.0).x, 120.0));
    CHECK(near(buf.sample(10.5).x, 105.0));
    CHECK(near(buf.sample(3.0).x, 100.0));   // before the history: the oldest
    CHECK(near(buf.sample(20.0).x, 120.0));  // after it: the newest, no extrapolation
}

VIPER_TEST("presentation: history is bounded and a jump starts over") {
    PresentationBuffer<Value> buf;
    for (Tick t = 0; t < 200; ++t) {
        buf.publish(t, {static_cast<double>(t)});
    }
    CHECK(buf.newest_tick() == 199);
    CHECK(buf.oldest_tick() == 200 - PresentationBuffer<Value>::kHistory);
    buf.publish(50, {-1.0});  // a load back in time
    CHECK(buf.oldest_tick() == 50 && buf.newest_tick() == 50);
    CHECK(near(buf.sample(60.0).x, -1.0));
}

VIPER_TEST("presentation: entities blend by id, new ones appear where they are") {
    Published<Value> a;
    a.entities = {pose(1, 0.0), pose(3, 10.0), pose(5, 20.0)};
    Published<Value> b;
    b.entities = {pose(1, 2.0), pose(4, 50.0), pose(5, 30.0)};
    const Published<Value> m = Published<Value>::lerp(a, b, 0.5);
    CHECK(m.entities.size() == 3);  // 3 is gone
    CHECK(m.entities[0].id == 1 && near(m.entities[0].ecef.x, 1.0));
    CHECK(m.entities[1].id == 4 && near(m.entities[1].ecef.x, 50.0));
    CHECK(m.entities[2].id == 5 && near(m.entities[2].ecef.x, 25.0));
}

VIPER_TEST("presentation: visual state blends continuous fields, a new entity shows its own") {
    EntityPose ea = pose(1, 0.0);
    ea.visual = {1.0, 100.0};
    EntityPose eb = pose(1, 2.0);
    eb.visual = {0.0, 300.0};
    EntityPose en = pose(2, 5.0);  // appears in b: nothing to blend with
    en.visual = {1.0, 50.0};
    Published<Value> a;
    a.entities = {ea};
    Published<Value> b;
    b.entities = {eb, en};
    const Published<Value> m = Published<Value>::lerp(a, b, 0.25);
    // burning is an intensity, so the motor going out is a one-tick ramp.
    CHECK(near(m.entities[0].visual.burning, 0.75));
    CHECK(near(m.entities[0].visual.speed, 150.0));
    CHECK(near(m.entities[1].visual.burning, 1.0) && near(m.entities[1].visual.speed, 50.0));
    // At the ends the blend is exactly the ticks.
    CHECK(Published<Value>::lerp(a, b, 0.0).entities[0].visual.speed == 100.0);
    CHECK(Published<Value>::lerp(a, b, 1.0).entities[0].visual.burning == 0.0);
    // A pose built without a visual state has none: unused fields are zero.
    CHECK(pose(7, 0.0).visual.burning == 0.0 && pose(7, 0.0).visual.speed == 0.0);
}

namespace {

PresentationEvent event(Tick tick, EventKind kind, std::uint64_t entity) {
    PresentationEvent e;
    e.tick = tick;
    e.kind = kind;
    e.entity = entity;
    return e;
}

}  // namespace

VIPER_TEST("presentation: event buffer drains in tick, entity, kind order and keeps later ticks") {
    EventBuffer buf;
    buf.push(event(5, EventKind::Destroyed, 9));
    buf.push(event(5, EventKind::GroundImpact, 3));
    buf.push(event(4, EventKind::Burnout, 8));
    buf.push(event(5, EventKind::Launch, 3));
    buf.push(event(6, EventKind::Launch, 1));  // not published yet
    std::vector<PresentationEvent> out;
    buf.drain(5, out);
    CHECK(out.size() == 4);
    CHECK(out[0].tick == 4 && out[0].entity == 8);
    CHECK(out[1].entity == 3 && out[1].kind == EventKind::Launch);
    CHECK(out[2].entity == 3 && out[2].kind == EventKind::GroundImpact);
    CHECK(out[3].entity == 9);
    CHECK(buf.size() == 1);
    out.clear();
    buf.drain(5, out);  // published once: nothing again
    CHECK(out.empty());
    buf.drain(6, out);
    CHECK(out.size() == 1 && out[0].tick == 6);
    CHECK(buf.size() == 0);
    buf.push(event(7, EventKind::Launch, 1));
    buf.clear();
    CHECK(buf.size() == 0);
}

VIPER_TEST("presentation: event buffer is bounded and counts what it dropped") {
    EventBuffer buf;
    for (std::size_t i = 0; i < EventBuffer::kMaxPending + 10; ++i) {
        buf.push(event(i, EventKind::Launch, i));
    }
    CHECK(buf.size() == EventBuffer::kMaxPending && buf.dropped() == 10);
    std::vector<PresentationEvent> out;
    buf.drain(~Tick{0}, out);
    CHECK(out.front().entity == 10);  // the oldest went
}

VIPER_TEST("presentation: events ride the tick they happened in, once, for any sampling") {
    PresentationBuffer<Published<Value>> buf;
    Published<Value> p;
    buf.reset(10, p);
    p.events = {event(11, EventKind::Launch, 1)};
    buf.publish(11, p);
    p.events = {};
    buf.publish(12, p);
    p.events = {event(13, EventKind::Burnout, 1), event(13, EventKind::Burnout, 2)};
    buf.publish(13, p);
    // A sampled state carries no events: they would replay every frame.
    CHECK(buf.sample(10.5).events.empty());
    CHECK(buf.sample(12.5).events.empty());
    CHECK(buf.sample(13.0).events.size() == 2);  // the newest entry, whole
    // A consumer that remembers the newest tick it handled sees each once,
    // also when it skipped ticks.
    CHECK(buf.events_since(10).size() == 3);
    CHECK(buf.events_since(11).size() == 2);
    CHECK(buf.events_since(13).empty());
    CHECK(buf.events_since(10)[0].kind == EventKind::Launch);
    CHECK(!buf.events_lost(10) && !buf.events_lost(12));
}

VIPER_TEST("presentation: events_lost shows a gap when the history no longer reaches back") {
    PresentationBuffer<Published<Value>> buf;
    Published<Value> p;
    buf.reset(0, p);
    const Tick last = 2 * PresentationBuffer<Published<Value>>::kHistory + 6;
    for (Tick t = 1; t <= last; ++t) {
        p.events = {event(t, EventKind::Launch, t)};
        buf.publish(t, p);
    }
    CHECK(buf.events_lost(0));  // the oldest ticks are gone
    CHECK(buf.events_since(0).size() < last);
    const Tick oldest = buf.oldest_tick();
    CHECK(buf.events_lost(oldest - 2));
    CHECK(!buf.events_lost(oldest - 1));  // everything from the oldest on is here
    CHECK(!buf.events_lost(buf.newest_tick()));
}

VIPER_TEST("presentation: attitude blend takes the short way and stays unit") {
    const Quat a{1.0, 0.0, 0.0, 0.0};
    const Quat b{-1.0, 0.0, 0.0, 0.0};  // the same rotation, other hemisphere
    const Quat m = lerp_attitude(a, b, 0.5);
    CHECK(near(m.w, 1.0));
    const double s = std::sqrt(0.5);
    const Quat c = lerp_attitude(a, Quat{s, 0.0, 0.0, s}, 0.5);
    CHECK(near(c.w * c.w + c.x * c.x + c.y * c.y + c.z * c.z, 1.0));
}

VIPER_TEST("presentation: display lead filter smooths jitter, restarts on a jump") {
    LeadFilter f;
    CHECK(near(f.update(25e6, 13.33e6), 25e6));
    const double v = f.update(27e6, 13.33e6);
    CHECK(v > 25e6 && v < 26e6);
    CHECK(near(f.update(80e6, 13.33e6), 80e6));  // > 20 ms away: restart
}

VIPER_TEST("presentation: display lead filter follows a whole-period step at once") {
    LeadFilter f;
    CHECK(near(f.update(25e6, 13.33e6), 25e6));
    // One period later (plus jitter): the step is followed, not smoothed
    // over ~33 frames, so the sampled time does not lag a whole tick.
    const double stepped = f.update(25e6 + 13.33e6 + 0.4e6, 13.33e6);
    CHECK(stepped > 38e6 && stepped < 39e6);
    // Half a period away is jitter, not a step: smoothed as before.
    const double half = f.update(stepped + 6.6e6, 13.33e6);
    CHECK(half > stepped && half < stepped + 1e6);
}
