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
    CHECK(near(f.update(25e6), 25e6));
    const double v = f.update(27e6);
    CHECK(v > 25e6 && v < 26e6);
    CHECK(near(f.update(80e6), 80e6));  // > 20 ms away: restart
}
