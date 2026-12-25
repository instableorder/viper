// W10 P1: the basic infrared seeker system (weapons.seekers) — the plan's six
// steps per munition in flight, the state machine, the loss causes, the timer
// contract, the boresight-at-launch spawn state, the C2 track-noise
// convention and the Session-level wiring (seekers write at 100 Hz, guidance
// reads in the same tick). The scaffolding (the fixture, the site, the target
// helpers) follows the W09 test patterns in guidance_test_support.hpp. The
// file ends with the W10 P2 acceptance scenarios (the plan's Acceptance
// table) and the snapshot/reload check.
#include "../weapons/reason_engine.hpp"
#include "guidance_test_support.hpp"

#include <viper/core/dmath.hpp>
#include <viper/flight/flight.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/sensors/infrared.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/weapons/seeker.hpp>
#include <viper/world/aspect.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace viper;
namespace wp = viper::weapons;
namespace wd = viper::world;
namespace fl = viper::flight;

namespace {

// A test ground with a single ridge: a wall of `ridge_height` metres
// (geodetic) standing on the plane through `base` with normal `normal`. Line
// of sight is blocked when the segment crosses that plane below the top;
// everywhere else the ground is the flat plane at height 0. The W10 seeker
// reads line_of_sight only, so the ridge needs no other behaviour.
class RidgeGround final : public sim::Ground {
public:
    sim::Vec3 base{};
    sim::Vec3 normal{1.0, 0.0, 0.0};
    double ridge_height = 800.0;

    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
        up = -sim::geo::ned_frame(g.latitude, g.longitude).down;
        return g.height.si();
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        const double da = sim::dot(a - base, normal);
        const double db = sim::dot(b - base, normal);
        if (da * db >= 0.0) {
            return true;  // same side of the ridge plane (or on it)
        }
        const double t = da / (da - db);
        const sim::Vec3 p = a + (b - a) * t;
        return sim::geo::to_geodetic(p).height.si() >= ridge_height;
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3&) const override {
        return sim::SurfaceKind::Bare;
    }
};

// The standard seeker fixture: test_round with an infrared seeker, guidance on
// (so a MunitionGuidance exists for the integration tests), a wide field of
// view, a low sensitivity and an Air-only category mask — the tests tighten
// what they test through `extra`. eject_speed 0 keeps the launch velocity
// exactly the given speed (the body axis is then the velocity direction, for
// the gimbal tests). Values are decimal, not scientific: the CSV parser uses
// std::from_chars, which does not take exponents.
std::vector<std::pair<std::string, std::string>> seeker_edits(
    const std::vector<std::pair<std::string, std::string>>& extra = {}) {
    std::vector<std::pair<std::string, std::string>> e = {
        {"@guidance", "pronav"},    {"@seeker", "infrared"},     {"field_of_view", "0.5"},
        {"gimbal_limit", "0.5"},    {"track_rate_limit", "2.0"}, {"ir_sensitivity", "0.000000001"},
        {"target_categories", "1"}, {"eject_speed", "0"},        {"nav_gain", "4"},
    };
    for (const auto& [key, value] : extra) {
        bool found = false;
        for (auto& kv : e) {
            if (kv.first == key) {
                kv.second = value;
                found = true;
            }
        }
        if (!found) {
            e.emplace_back(key, value);
        }
    }
    return e;
}

// The scenario drone's Health (docs/plans/W11-fuze-and-damage.md: "scenario
// targets are drones"). At the shipped scale a kestrel proximity burst takes
// at least 1/3 of it but never all of it (Ruling 5, report 122), so the hit
// criterion is the damage taken, not Health.dead; see the scenarios below.
constexpr double kDroneHealth = 1.0;

// A world with the seeker system over a flat plane at height 0. The seeker
// system is built first (the Session's order: seekers before guidance). The
// guidance and munition dynamics are optional: most tests freeze the world
// (no dynamics) so the geometry is exact, the integration tests switch them
// on. `fuze_system` adds the live weapons.fuze after the dynamics (the W11
// acceptance scenarios use it; the Session builds it in the same order).
// `ground` overrides the flat plane (the ridge tests); it must outlive the
// world.
struct SeekWorld {
    std::unique_ptr<sim::World> world;
    wd::Environment env;
    std::unique_ptr<wp::SeekerSystem> seekers;
    std::unique_ptr<wp::GuidanceSystem> guidance;
    std::unique_ptr<wp::MunitionSystem> munitions;
    std::unique_ptr<wp::FuzeSystem> fuze;
    sim::EventBuffer events;
    Site site;
    const wp::WeaponLibrary& lib;

    explicit SeekWorld(const wp::WeaponLibrary& l, bool dynamics = false, std::uint64_t seed = 21,
                       const sim::Ground* ground = nullptr, bool fuze_system = false)
        : lib(l) {
        world = std::make_unique<sim::World>(seed);
        sim::register_engine_components(world->ecs());
        wd::register_components(world->ecs());
        if (ground != nullptr) {
            env.set_ground(ground);
        }
        seekers = std::make_unique<wp::SeekerSystem>(*world, env, lib);
        if (dynamics) {
            guidance = std::make_unique<wp::GuidanceSystem>(*world, env, lib);
            munitions = std::make_unique<wp::MunitionSystem>(*world, env, lib);
            guidance->set_event_sink(&events);
            munitions->set_event_sink(&events);
            if (fuze_system) {
                // The Session's order: the fuze after the dynamics, and after
                // whatever moves the candidates. Here the target is teleported
                // to its analytic place before every step, so it is where the
                // step leaves it; the fuze recovers its start from the
                // velocity, a tick behind the round (see fuze.hpp).
                fuze = std::make_unique<wp::FuzeSystem>(*world, env, lib, *munitions);
                fuze->set_event_sink(&events);
            }
        }
    }

    // `rail_locked` carries the rail seeker's lock (W10b P4): the round
    // launches in Track on `target` with the slaved axis, signal and
    // threshold, exactly as spawn_munition does at a real release. The
    // defaults are no inheritance, the Search/boresight init.
    sim::SimId spawn(std::uint16_t type, double height, const sim::Vec3& forward, double speed,
                     sim::SimId target = {}, sim::SimId launcher = sim::SimId{77},
                     bool rail_locked = false, const sim::Vec3& rail_axis = {},
                     double rail_signal = 0.0, double rail_threshold = 0.0,
                     const sim::Vec3& velocity_dir = {}) {
        wp::LaunchState ls;
        ls.ecef = site.at(height);
        ls.attitude = site.attitude(forward);
        // A zero `velocity_dir` launches along the nose (no angle of attack);
        // a set one offsets the velocity axis from the body axis.
        ls.velocity =
            sim::normalized(sim::norm(velocity_dir) > 0.0 ? velocity_dir : forward) * speed;
        ls.launcher = launcher;
        ls.side = 1;
        ls.target = target;
        ls.seeker_locked = rail_locked;
        ls.seeker_axis = rail_axis;
        ls.seeker_signal = rail_signal;
        ls.seeker_threshold = rail_threshold;
        return world->ecs().sim_id(wp::spawn_munition(*world, lib, type, ls, &events));
    }

    // A target: Kinematics + Signature + Health, the drone of the W10/W11
    // scenarios (Health 1: the plan's "scenario targets are drones"). `nose`
    // is the direction the target's body x points (which side the seeker sees:
    // nose along the look direction shows the tail, nose at the seeker shows
    // the nose). The drone's heat aspect (nose 0.2, beam 0.6, tail 1.0) by
    // default. The Health makes the target a fuze candidate in the worlds
    // that run the fuze system; the frozen tests never read it.
    sim::Entity target(const sim::Vec3& ecef, const sim::Vec3& nose, double heat = 25.0,
                       std::uint8_t category = wd::category::kAir) {
        const sim::Entity e = world->ecs().create<wd::Kinematics, wd::Signature, wd::Health>();
        wd::Kinematics& k = world->ecs().get<wd::Kinematics>(e);
        wd::Signature& s = world->ecs().get<wd::Signature>(e);
        k.ecef = ecef;
        k.attitude = site.attitude(nose);
        s.heat = heat;
        s.heat_aspect = {0.2, 0.6, 1.0};
        s.category = category;
        s.side = 2;
        world->ecs().get<wd::Health>(e).value = kDroneHealth;
        return e;
    }

    [[nodiscard]] sim::Entity entity(sim::SimId id) const { return world->ecs().find(id); }
    template <typename T>
    [[nodiscard]] const T& get(sim::SimId id) const {
        return world->ecs().get<T>(world->ecs().find(id));
    }
    [[nodiscard]] const wp::MunitionSeeker& seeker(sim::SimId id) const {
        return get<wp::MunitionSeeker>(id);
    }
    [[nodiscard]] const wp::MunitionBody& body(sim::SimId id) const {
        return get<wp::MunitionBody>(id);
    }
    void run(double seconds) {
        world->run_until(world->tick() + static_cast<sim::Tick>(seconds * sim::kBaseRateHz));
    }
    // Step until the predicate holds (bounded); false if it never does. The
    // tick passed to `pred` is the tick the systems of that step ran on.
    template <typename Pred>
    bool step_until(Pred pred) {
        for (int i = 0; i < 400; ++i) {
            const sim::Tick t = world->tick();
            world->step();
            if (pred(t)) {
                return true;
            }
        }
        return false;
    }
};

// The angle between two vectors, radians.
double angle_between(const sim::Vec3& a, const sim::Vec3& b) {
    double c = sim::dot(sim::normalized(a), sim::normalized(b));
    c = c < -1.0 ? -1.0 : (c > 1.0 ? 1.0 : c);
    return std::acos(c);
}

}  // namespace
// 1. The spawn state: Search, the timer contract, and the axis on boresight
// (the launch attitude's body x — the jet's nose), set by spawn_munition so
// the component is well defined from the spawn tick. And the Search head
// rides the body axis (owner decision, W10 P1): it follows the velocity
// direction on every update, it does not hold the launch direction.
VIPER_TEST("seekers: spawn puts the seeker in Search at boresight with the timer started") {
    const Fixture f("sk_spawn", seeker_edits());
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_spawn");

    // At tick 0.
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    const wp::MunitionSeeker& sk = w.seeker(id);
    CHECK(sk.state == wp::seeker_state::kSearch);
    CHECK(sk.state_since_tick == 0);
    CHECK(!sk.target.valid());
    CHECK(!sk.intended.valid());
    // Boresight: the launch attitude's body x, the jet's nose.
    CHECK(sim::norm(sk.axis - w.site.ned.east) < 1e-12);
    CHECK(std::abs(sim::norm(sk.axis) - 1.0) < 1e-12);
    CHECK(sk.range == 0.0);
    // closing is 0.0 here, not the struct's -1.0 default: Ecs::create
    // zero-initialises components, so the in-class default does not apply at
    // spawn. Nothing reads closing while the seeker is in Search (guidance
    // runs the law only on a Track); the seeker system writes -1.0 at its
    // first update (the acquisition test pins it).
    CHECK(sk.closing == 0.0);

    // At a later tick: the spawn stamps the tick it happened on.
    w.run(0.02);  // 8 ticks
    const sim::Tick at = w.world->tick();
    const sim::SimId id2 = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    CHECK(w.seeker(id2).state == wp::seeker_state::kSearch);
    CHECK(w.seeker(id2).state_since_tick == static_cast<std::uint32_t>(at));
    // id's head has ridden the body axis through the two Search updates: the
    // same direction as the spawn boresight (the body axis and the launch
    // attitude's body x are the launch velocity direction and the nose — the
    // same direction at launch, computed differently, so compare directions,
    // not bits). Re-fetched by id: the spawn above may have moved storage.
    CHECK(angle_between(w.seeker(id2).axis, w.seeker(id).axis) < 1e-12);

    // The Search head follows the body axis (owner decision, W10 P1): turn
    // the velocity — the body axis, frozen world, eject_speed 0 — and the
    // head follows on the next update instead of holding the launch direction.
    wp::MunitionBody& mb = w.world->ecs().get<wp::MunitionBody>(w.entity(id));
    mb.s.velocity = w.site.ned.north * 300.0;
    w.world->step();  // the Systems group is due (tick 8)
    CHECK(angle_between(w.seeker(id).axis, w.site.ned.north) < 1e-12);
    CHECK(angle_between(w.seeker(id).los, w.site.ned.north) < 1e-12);
}

// 2. Acquisition: a target in view is locked immediately (Search -> Track),
// the timer contract holds, and the output is the plan's: los = axis,
// range and closing unknown (a passive IR seeker does not range), the signal
// and the threshold stored. The signal is checked against the plan's formula
// from first principles: heat x aspect blend / range^2, tail aspect (weight
// 1.0) at 1000 m with heat 25 is 2.5e-5.
VIPER_TEST("seekers: a target in view is acquired immediately, range and closing unknown") {
    const Fixture f("sk_acquire", seeker_edits());
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_acquire");

    // Spawn with nothing in view and let the world advance first: the spawn
    // stamped the Search entry at tick 0, so a transition now lands on a
    // later tick and the timer check below cannot pass on the spawn's stamp
    // (the review's W1: a tick-0 transition proved nothing).
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.run(0.02);  // 8 ticks, two seeker updates: still Search
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);

    // The seeker at 1000 m, the target 1000 m further east, showing its tail
    // (nose away from the seeker): the strongest aspect.
    const sim::Vec3 mun_ecef = w.site.at(1000.0);
    const sim::Vec3 tgt_ecef = mun_ecef + w.site.ned.east * 1000.0;
    const sim::Vec3 look = sim::normalized(tgt_ecef - mun_ecef);
    const sim::Entity t = w.target(tgt_ecef, look, 25.0);
    const sim::SimId tid = w.world->ecs().sim_id(t);

    // One step: the Systems group is due at tick 8 and runs before Physics.
    const sim::Tick t0 = w.world->tick();
    CHECK(t0 != 0);  // the transition is not on the spawn tick
    w.world->step();
    const wp::MunitionSeeker& sk = w.seeker(id);
    CHECK(sk.state == wp::seeker_state::kTrack);
    // The timer contract: the seeker stamped the tick of the change, not the
    // spawn's (a missing stamp would leave the spawn's tick-0 behind).
    CHECK(sk.state_since_tick == static_cast<std::uint32_t>(t0));
    CHECK(sk.state_since_tick != 0);
    CHECK(sk.target == tid);
    CHECK(sk.loss_cause == wp::loss_cause::kNone);
    // los = axis, on the target.
    CHECK(sim::norm(sk.los - look) < 1e-9);
    CHECK(sim::norm(sk.axis - sk.los) < 1e-12);
    // The passive seeker's unknowns (C2: range-blind, so range 0 and
    // track_noise_range 0 — the noise scaler stays at 1x, see the noise test).
    CHECK(sk.range == 0.0);
    CHECK(sk.closing == -1.0);
    // The signal: 25 x 1.0 (tail) / 1000^2 = 2.5e-5, and the threshold is the
    // definition's sensitivity.
    CHECK(std::abs(sk.signal - 25.0 / 1000.0 / 1000.0) < 2.5e-5 * 1e-6);
    CHECK(std::abs(sk.threshold - 0.000000001) < 1e-18);
    // The head is already on the target (it started there): no rotation.
    CHECK(sim::norm(sk.los_rate) < 1e-12);
}

// 3. The category mask: KESTREL tracks Air only. A ground target and a decoy,
// both stronger (closer, hotter) than the air target, are not candidates.
VIPER_TEST("seekers: the category mask filters candidates (Air only)") {
    const Fixture f("sk_mask", seeker_edits());
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_mask");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);
    const sim::Vec3 look = w.site.ned.east;

    // Stronger than the air target on every count: closer and hotter.
    const sim::Entity ground =
        w.target(mun_ecef + look * 300.0, look, 1000000.0, wd::category::kGround);
    const sim::Entity decoy = w.target(mun_ecef + look * 400.0 + w.site.ned.north * 20.0, look,
                                       1000000.0, wd::category::kDecoy);
    const sim::Entity air = w.target(mun_ecef + look * 1000.0, look, 25.0);
    const sim::SimId air_id = w.world->ecs().sim_id(air);
    (void)ground;
    (void)decoy;

    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    const wp::MunitionSeeker& sk = w.seeker(id);
    CHECK(sk.state == wp::seeker_state::kTrack);
    CHECK(sk.target == air_id);  // the Air target, not the stronger Ground/Decoy ones
}

// 4. The launcher and the munition itself are never candidates. With a mask
// that admits munitions (15 = all four categories), a second munition is a
// valid target and the round tracks it — but never itself, and never the
// launcher entity even when it is by far the strongest source.
VIPER_TEST("seekers: the launcher and the munition itself are never candidates") {
    const Fixture f("sk_self", seeker_edits({{"target_categories", "15"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_self");

    // The launcher entity: Air, blazing, 500 m out on the boresight. If it
    // were a candidate it would win every time.
    const sim::Vec3 mun_ecef = w.site.at(1000.0);
    const sim::Entity launcher_e =
        w.target(mun_ecef + w.site.ned.east * 500.0, w.site.ned.east, 1000000.0);
    const sim::SimId launcher_id = w.world->ecs().sim_id(launcher_e);

    // A second munition: a valid candidate under the all-category mask (its
    // own seeker runs too; it finds nothing — the first round is cold,
    // test_round has no motor). Spawn parks both rounds at the same point;
    // move it 1000 m down the boresight (the seeker reads the point mass and
    // the Kinematics, so both move) and light it like a Boost round.
    const sim::SimId other = w.spawn(type, 1000.0, w.site.ned.east, 300.0, {}, launcher_id);
    const sim::Entity other_e = w.entity(other);
    wp::MunitionBody& ob = w.world->ecs().get<wp::MunitionBody>(other_e);
    ob.s.ecef = mun_ecef + w.site.ned.east * 1000.0;
    w.world->ecs().get<wd::Kinematics>(other_e).ecef = ob.s.ecef;
    w.world->ecs().get<wd::Signature>(other_e).heat = 40.0;

    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0, {}, launcher_id);
    w.world->step();
    const wp::MunitionSeeker& sk = w.seeker(id);
    CHECK(sk.state == wp::seeker_state::kTrack);
    CHECK(sk.target == other);  // the other munition, not the launcher
    CHECK(sk.target != id);     // and never itself
    CHECK(sk.target != launcher_id);
}

// 5. The field of view gates Search: a target outside the cone is not
// acquired; moved inside it, it is.
VIPER_TEST("seekers: the field of view gates acquisition") {
    const Fixture f("sk_fov", seeker_edits({{"field_of_view", "0.1"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_fov");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // 0.197 rad off the boresight, outside the 0.1 rad cone.
    const sim::Entity t =
        w.target(mun_ecef + w.site.ned.east * 1000.0 + w.site.ned.north * 200.0, w.site.ned.east);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.run(0.1);  // 40 ticks, ten seeker updates: never acquired
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    CHECK(!w.seeker(id).target.valid());
    // The held track says so: los = the (unmoved) axis, no signal.
    CHECK(sim::norm(w.seeker(id).los - w.site.ned.east) < 1e-12);
    CHECK(w.seeker(id).signal == 0.0);

    // Move it onto the boresight: acquired at the next update.
    wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(t);
    tk.ecef = mun_ecef + w.site.ned.east * 1000.0;
    w.world->step();
    w.world->step();
    w.world->step();
    w.world->step();  // the Systems group is due again
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(w.seeker(id).target == w.world->ecs().sim_id(t));
}

// 6. The aspect blend: rear (tail) hot, front (nose) weak — the same
// world::aspect_weights x world::blend ir_signal uses. At the same range and
// heat, the tail aspect gives five times the nose aspect's signal (the
// drone's 1.0 vs 0.2 multipliers), so a sensitivity between the two locks
// the tail source only: the tail aspect locks further than the nose aspect.
VIPER_TEST("seekers: the tail aspect locks further than the nose aspect") {
    // Sensitivity between the two signals at 1000 m with heat 25:
    // nose 25*0.2/1e6 = 5e-6, tail 25*1.0/1e6 = 2.5e-5; 1.25e-5 splits them.
    const Fixture f("sk_aspect", seeker_edits({{"ir_sensitivity", "0.0000125"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_aspect");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // Both at 1000 m, one showing its tail (nose away), one its nose (nose
    // at the seeker), both inside the field of view.
    const sim::Vec3 tail_e = mun_ecef + w.site.ned.east * 1000.0 + w.site.ned.north * 50.0;
    const sim::Vec3 nose_e = mun_ecef + w.site.ned.east * 1000.0 - w.site.ned.north * 50.0;
    const sim::Vec3 tail_dir = sim::normalized(tail_e - mun_ecef);
    const sim::Vec3 nose_dir = sim::normalized(nose_e - mun_ecef);
    const sim::Entity tail_t = w.target(tail_e, tail_dir, 25.0);   // nose away: tail seen
    const sim::Entity nose_t = w.target(nose_e, -nose_dir, 25.0);  // nose at the seeker
    const sim::SimId tail_id = w.world->ecs().sim_id(tail_t);
    (void)nose_t;

    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    const wp::MunitionSeeker& sk = w.seeker(id);
    CHECK(sk.state == wp::seeker_state::kTrack);
    CHECK(sk.target == tail_id);  // the lockable one; the nose source is below sensitivity
    // The signal at the tail target's real range (1000 m out AND 50 m across:
    // norm(east*1000 + north*50), not 1000), tail aspect weight 1.0.
    const double range = sim::norm(tail_e - mun_ecef);
    CHECK(std::abs(sk.signal - 25.0 / (range * range)) < (25.0 / (range * range)) * 1e-6);
}

// 7. Search takes the strongest lockable candidate, whichever side it is on;
// Track's target then follows the strongest contributor to the centroid.
VIPER_TEST("seekers: Search takes the strongest, Track follows the strongest contributor") {
    const Fixture f("sk_strongest", seeker_edits());
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_strongest");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // A: 1000 m out, heat 25 (signal 2.5e-5). B: 500 m out, heat 25
    // (signal ~9.6e-5): stronger, and on the other side of the boresight.
    const sim::Entity a = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::Entity b = w.target(mun_ecef + w.site.ned.east * 500.0 + w.site.ned.north * 100.0,
                                   w.site.ned.east, 25.0);
    const sim::SimId a_id = w.world->ecs().sim_id(a);
    const sim::SimId b_id = w.world->ecs().sim_id(b);

    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(w.seeker(id).target == b_id);  // the stronger source, whichever side

    // A becomes by far the strongest: Track no longer holds one target, it
    // follows the strongest contributor to the centroid (W10b P2), and stays
    // locked while both are in view.
    wd::Signature& asig = w.world->ecs().get<wd::Signature>(a);
    asig.heat = 1000000.0;
    w.run(0.05);  // 20 ticks, five seeker updates
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(w.seeker(id).target == a_id);
}

// 7b. The Track head points at the signal-weighted centroid of every lockable
// source in view (W10b P2): a dominant source pulls the head onto itself, two
// equal sources hold it between them.
VIPER_TEST("seekers: Track aims at the signal-weighted centroid of the sources in view") {
    const Fixture f("sk_centroid", seeker_edits({{"track_rate_limit", "20.0"}}));
    const std::uint16_t type = type_of(*f.lib, "sk_centroid");
    const auto settle = [&](double heat_left, double heat_right, sim::Vec3& left, sim::Vec3& right,
                            sim::Vec3& axis) {
        SeekWorld w(*f.lib);
        const sim::Vec3 mun_ecef = w.site.at(1000.0);
        left = mun_ecef + w.site.ned.east * 1000.0 - w.site.ned.north * 200.0;
        right = mun_ecef + w.site.ned.east * 1000.0 + w.site.ned.north * 200.0;
        const sim::Entity l = w.target(left, w.site.ned.east, heat_left);
        w.target(right, w.site.ned.east, heat_right);
        const sim::SimId first = w.world->ecs().sim_id(l);
        const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
        w.run(0.1);
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        axis = w.seeker(id).axis;
        if (heat_left > 10.0 * heat_right) {
            CHECK(w.seeker(id).target == first);  // unambiguous: the strongest source
        }
        left = left - mun_ecef;
        right = right - mun_ecef;
    };
    sim::Vec3 left{}, right{}, axis{};

    // Equal sources: the axis settles on the bisector.
    settle(25.0, 25.0, left, right, axis);
    CHECK(angle_between(axis, left) > 0.1);
    CHECK(std::fabs(angle_between(axis, left) - angle_between(axis, right)) < 1e-6);

    // A hundredfold stronger left source: the axis sits almost on it.
    sim::Vec3 axis2{};
    settle(2500.0, 25.0, left, right, axis2);
    CHECK(angle_between(axis2, left) < 0.01);
}

// 8. The head turns toward the target at no more than track_rate_limit and
// converges; los_rate is the axis's actual change per update (no filter).
VIPER_TEST("seekers: the head turns at no more than track_rate_limit and converges") {
    const Fixture f("sk_rate",
                    seeker_edits({{"track_rate_limit", "0.5"}, {"field_of_view", "0.5"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_rate");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // 0.04 rad off the boresight: inside the 0.5 rad field of view.
    const sim::Vec3 tgt = mun_ecef + w.site.ned.east * 1000.0 + w.site.ned.north * 40.0;
    const sim::Vec3 want = sim::normalized(tgt - mun_ecef);
    w.target(tgt, want, 25.0);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);

    // One update: the axis turns at most 0.5 * 0.01 = 0.005 rad, toward the
    // target, and los_rate is that turn per second: 0.005 / 0.01 = 0.5 rad/s.
    const sim::Vec3 axis0 = w.seeker(id).axis;
    w.world->step();
    const wp::MunitionSeeker& sk = w.seeker(id);
    CHECK(sk.state == wp::seeker_state::kTrack);
    const double turned = angle_between(axis0, sk.axis);
    CHECK(turned <= 0.5 * 0.01 + 1e-12);
    CHECK(std::abs(turned - 0.005) < 1e-9);  // the full step: 0.005 < 0.04 to go
    CHECK(std::abs(sim::norm(sk.los_rate) - 0.5) < 1e-6);
    // los_rate is perpendicular to los (a rotation rate).
    CHECK(std::abs(sim::dot(sk.los_rate, sk.los)) < 1e-12);
    // The sign (the review's W2): rotating los by los_rate moves it toward
    // the target — the direction guidance's ProNav steers on (los_rate x los).
    // A flipped sign would steer every round away from its target.
    CHECK(sim::dot(sim::cross(sk.los_rate, sk.los), want - sk.los) > 0.0);
    // Still short of the target: the head is en route.
    CHECK(angle_between(sk.los, want) > 0.03);

    // Convergence: eight updates (0.04 rad at 0.005 per update) put the axis
    // on the target; after that los_rate is zero (the head holds).
    for (int i = 0; i < 8; ++i) {
        w.world->step();
        w.world->step();
        w.world->step();
        w.world->step();
    }
    CHECK(angle_between(w.seeker(id).los, want) < 1e-9);
    CHECK(sim::norm(w.seeker(id).los_rate) < 1e-12);
}

// 9. The gimbal limit: the head stops at gimbal_limit from the body axis
// (body_axis, W05). With a 0.01 rad limit and a 0.02 rad step toward a target
// 0.5 rad off the body axis, the axis lands on the cone edge — and los_rate
// reflects the clamped turn (1.0 rad/s), not the commanded one (2.0).
VIPER_TEST("seekers: the head stops at gimbal_limit from the body axis") {
    const Fixture f("sk_gimbal", seeker_edits({{"gimbal_limit", "0.01"},
                                               {"track_rate_limit", "2.0"},
                                               {"field_of_view", "0.6"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_gimbal");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // The body axis is the launch velocity (east, eject_speed 0). The target
    // is 0.5 rad off it, up and out; the spawn axis (boresight) is east.
    const sim::Vec3 body = sim::normalized(w.site.ned.east);
    const sim::Vec3 up = w.site.ned.down * -1.0;
    const sim::Vec3 want = sim::normalized(body * std::cos(0.5) + up * std::sin(0.5));
    const sim::Vec3 tgt = mun_ecef + want * 1000.0;
    w.target(tgt, want, 25.0);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);

    w.world->step();
    const wp::MunitionSeeker& sk = w.seeker(id);
    CHECK(sk.state == wp::seeker_state::kTrack);
    // The clamped turn: 0.01 rad from the body axis, not the 0.02 commanded.
    CHECK(std::abs(angle_between(sk.axis, body) - 0.01) < 1e-9);
    CHECK(std::abs(sim::norm(sk.los_rate) - 1.0) < 1e-6);
    // And the target is still well off the axis (the head cannot reach it).
    CHECK(angle_between(sk.los, want) > 0.4);

    // The clamp is measured from the body axis, not from the head's previous
    // direction (the review's W6): further updates keep the axis on the cone
    // edge, 0.01 rad from the body. A head-referenced clamp would creep
    // 0.01 rad per update (0.02, 0.03 ... rad from the body). Four ticks per
    // check: one seeker update per block.
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 4; ++j) {
            w.world->step();
        }
        CHECK(std::abs(angle_between(w.seeker(id).axis, body) - 0.01) < 1e-9);
    }
    (void)mun_ecef;
}

// 10. Loss, kFov: the tracked target leaving the field of view ends the
// seeker Off for good — the cause recorded, the timer contract honoured, the
// target cleared — and Off stays terminal even when the target comes back.
VIPER_TEST("seekers: a target leaving the field of view loses it Off (kFov), for good") {
    const Fixture f("sk_lossfov", seeker_edits());
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_lossfov");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    const sim::Entity t = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);

    // Break it hard across the nose: 0.61 rad off the boresight, outside the
    // 0.5 rad cone — and cool it below the sensitivity at the same time, so
    // the cause pins the recorded gate order (masked -> fov -> signal, worker
    // report 112): the fov gate is checked before the signal gate. A
    // signal-first seeker would lose it kSignal instead of kFov.
    wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(t);
    tk.ecef = mun_ecef + w.site.ned.east * 1000.0 + w.site.ned.north * 700.0;
    wd::Signature& tsig = w.world->ecs().get<wd::Signature>(t);
    tsig.heat = 0.0005;  // signal ~1e-10 at 1220 m, below the 1e-9 sensitivity
    const bool lost = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kOff &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(lost);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kFov);
    CHECK(!w.seeker(id).target.valid());  // the seeker tracks nothing now

    // Terminal: the target back inside the field of view, 40 ticks on — the
    // seeker does not re-acquire (no Memory, no re-acquisition in W10).
    tk.ecef = mun_ecef + w.site.ned.east * 1000.0;
    const std::uint32_t since = w.seeker(id).state_since_tick;
    w.run(0.1);
    CHECK(w.seeker(id).state == wp::seeker_state::kOff);
    CHECK(w.seeker(id).state_since_tick == since);  // the Off entry is never re-stamped
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kFov);
    CHECK(!w.seeker(id).target.valid());
}

// 10b. Loss, kSun (W10b P2): the sun inside the head's sun cone is a
// pseudo-source that pulls the centroid. A target 0.06 rad off the sun, with
// a field of view of 0.04, is dragged out of the view and the loss reads
// kSun; the sun is never the target, also while it pulls. The attribution:
// kMasked outranks kSun, kSun explains a kFov only when the sun is at least
// as strong as the held signal, and the sun counts only when it is visible
// (above the horizon, not behind terrain). kSignal keeps its cause for a
// target still in view: the gate order is terrain, FOV, signal, so a target
// both out of view and cold reads kFov, hence kSun, not kSignal.
VIPER_TEST("seekers: the sun drags the head off the target (kSun), attribution and visibility") {
    const double noon = sim::days_since_j2000(2026, 6, 21, 20.0);     // sun high at the site
    const double midnight = sim::days_since_j2000(2026, 6, 21, 8.0);  // sun below the horizon
    struct Result {
        std::uint8_t state;
        std::uint8_t cause;
        bool pulled;    // the head moved toward the sun while the target was held
        double sun_up;  // sin of the sun's elevation at the site
    };
    using PlaceRidge = std::function<void(RidgeGround&, const Site&, const sim::Vec3& sun)>;
    using Disturb = std::function<void(SeekWorld&, sim::Entity target, const sim::Vec3& mun,
                                       const sim::Vec3& sun, const sim::Vec3& side)>;
    // A target 0.06 rad off the sun at `range`, the round's boresight on it.
    // Two updates of drag (checked: Track, target still the target, head
    // moved toward the sun), then `disturb`, then 0.2 s.
    const auto run_case = [&](const char* name, const char* sun_strength, double epoch,
                              double range, const PlaceRidge& place_ridge, const Disturb& disturb) {
        const Fixture f(name, seeker_edits({{"field_of_view", "0.04"},
                                            {"track_rate_limit", "0.5"},
                                            {"ir_sun_strength", sun_strength},
                                            {"ir_sun_half_angle", "0.1"}}));
        RidgeGround ridge;
        SeekWorld w(*f.lib, false, 21, place_ridge ? &ridge : nullptr);
        wd::ensure_clock(w.world->ecs(), epoch);
        const std::uint16_t type = type_of(*f.lib, name);
        const sim::Vec3 mun_ecef = w.site.at(3000.0);
        const sim::Vec3 sun = w.env.sun_direction(*w.world);
        const sim::Vec3 side = sim::normalized(sim::cross(sun, w.site.ned.east));
        if (place_ridge) {
            place_ridge(ridge, w.site, sun);
        }
        const sim::Vec3 dir = sun * std::cos(0.06) + side * std::sin(0.06);
        const sim::Entity t = w.target(mun_ecef + dir * range, w.site.ned.east, 25.0);
        const sim::SimId id = w.spawn(type, 3000.0, dir, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        CHECK(w.seeker(id).target == w.world->ecs().sim_id(t));
        w.run(0.02);
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        CHECK(w.seeker(id).target == w.world->ecs().sim_id(t));  // never the sun, while it pulls
        const bool pulled = angle_between(w.seeker(id).axis, sun) < 0.055;
        disturb(w, t, mun_ecef, sun, side);
        w.run(0.2);
        return Result{w.seeker(id).state, w.seeker(id).loss_cause, pulled,
                      sim::dot(sun, -w.site.ned.down)};
    };
    const auto none = [](SeekWorld&, sim::Entity, const sim::Vec3&, const sim::Vec3&,
                         const sim::Vec3&) {};
    // The target 0.3 rad from where the head points, on the far side of the sun.
    const auto leave_view = [](SeekWorld& w, sim::Entity t, const sim::Vec3& mun,
                               const sim::Vec3& sun, const sim::Vec3& side) {
        w.world->ecs().get<wd::Kinematics>(t).ecef =
            mun + (sun * std::cos(-0.24) + side * std::sin(-0.24)) * 1000.0;
    };
    const PlaceRidge no_ridge;

    // Bright sun, hot target: the head slews to the sun, the target leaves the view.
    Result r = run_case("sk_sun", "1.0", noon, 1000.0, no_ridge, none);
    CHECK(r.sun_up > 0.5);
    CHECK(r.pulled);
    CHECK(r.state == wp::seeker_state::kOff);
    CHECK(r.cause == wp::loss_cause::kSun);
    // No sun: the same geometry holds the track.
    r = run_case("sk_nosun", "0.0", noon, 1000.0, no_ridge, none);
    CHECK(!r.pulled);
    CHECK(r.state == wp::seeker_state::kTrack);
    CHECK(r.cause == wp::loss_cause::kNone);
    // A sun far weaker than the target does not move the head off it.
    r = run_case("sk_weaksun", "0.0000001", noon, 1000.0, no_ridge, none);
    CHECK(r.state == wp::seeker_state::kTrack);
    // The target cooled below the sensitivity while still in view: kSignal.
    r = run_case("sk_sunsig", "1.0", noon, 1000.0, no_ridge,
                 [](SeekWorld& w, sim::Entity t, const sim::Vec3&, const sim::Vec3&,
                    const sim::Vec3&) { w.world->ecs().get<wd::Signature>(t).heat = 0.0; });
    CHECK(r.state == wp::seeker_state::kOff);
    CHECK(r.cause == wp::loss_cause::kSignal);

    // The discriminator: a sun in the cone but far weaker than the held signal
    // (1e-7 against about 1e-5) is no explanation for a target that left the view.
    r = run_case("sk_sunfov", "0.0000001", noon, 1000.0, no_ridge, leave_view);
    CHECK(r.state == wp::seeker_state::kOff);
    CHECK(r.cause == wp::loss_cause::kFov);
    // The same loss with the bright sun reads kSun, so the rule above is the
    // only difference.
    r = run_case("sk_sunfov2", "1.0", noon, 1000.0, no_ridge, leave_view);
    CHECK(r.state == wp::seeker_state::kOff);
    CHECK(r.cause == wp::loss_cause::kSun);

    // Precedence: a target behind terrain is kMasked although the bright sun
    // pulls (the ridge stands east of the site; the sun is not behind it).
    r = run_case(
        "sk_sunmask", "1.0", noon, 1000.0,
        [](RidgeGround& ridge, const Site& site, const sim::Vec3&) {
            ridge.base = site.at(0.0) + site.ned.east * 2000.0;
            ridge.normal = site.ned.east;
            ridge.ridge_height = 2000.0;
        },
        [](SeekWorld& w, sim::Entity t, const sim::Vec3&, const sim::Vec3&, const sim::Vec3&) {
            w.world->ecs().get<wd::Kinematics>(t).ecef =
                w.site.at(200.0) + w.site.ned.east * 3000.0;
        });
    CHECK(r.pulled);
    CHECK(r.state == wp::seeker_state::kOff);
    CHECK(r.cause == wp::loss_cause::kMasked);

    // Visibility: the sun below the local horizon, the head inside its cone,
    // pulls nothing — the track is held.
    r = run_case("sk_sunbelow", "1.0", midnight, 1000.0, no_ridge, none);
    CHECK(r.sun_up < -0.1);
    CHECK(!r.pulled);
    CHECK(r.state == wp::seeker_state::kTrack);
    CHECK(r.cause == wp::loss_cause::kNone);
    // The sun above the horizon but behind a ridge (a plane across the sun's
    // horizontal direction, 200 m out, the target 300 m out, in front of it).
    r = run_case(
        "sk_sunridge", "1.0", noon, 300.0,
        [](RidgeGround& ridge, const Site& site, const sim::Vec3& sun) {
            const sim::Vec3 h = sim::normalized(sun - site.ned.down * sim::dot(sun, site.ned.down));
            ridge.base = site.at(0.0) + h * 200.0;
            ridge.normal = h;
            ridge.ridge_height = 9000.0;
        },
        none);
    CHECK(r.sun_up > 0.5);
    CHECK(!r.pulled);
    CHECK(r.state == wp::seeker_state::kTrack);
    CHECK(r.cause == wp::loss_cause::kNone);
}

// 11. Loss, kSignal: the target cooling below the sensitivity, and the target
// entity being gone, both end the seeker Off with kSignal.
VIPER_TEST("seekers: a cold or a gone target loses the lock Off (kSignal)") {
    const Fixture f("sk_losssig", seeker_edits());
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_losssig");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // A: the target goes cold (heat 0: signal 0, below the sensitivity).
    const sim::Entity a = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId id_a = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    CHECK(w.seeker(id_a).state == wp::seeker_state::kTrack);
    wd::Signature& asig = w.world->ecs().get<wd::Signature>(a);
    asig.heat = 0.0;
    const bool lost_a = w.step_until([&](sim::Tick tick) {
        return w.seeker(id_a).state == wp::seeker_state::kOff &&
               w.seeker(id_a).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(lost_a);
    CHECK(w.seeker(id_a).loss_cause == wp::loss_cause::kSignal);

    // B: the target entity is destroyed mid-flight. No signal to hold: kSignal
    // is the closest of the three causes (the plan lists fov/signal/masked;
    // a destroyed entity is none of the three but "no signal").
    const sim::Entity b = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId id_b = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    // Step to the next Systems tick (part A ended just after one): the
    // seekers run only when the tick is due.
    const bool acquired_b =
        w.step_until([&](sim::Tick) { return w.seeker(id_b).state == wp::seeker_state::kTrack; });
    CHECK(acquired_b);
    w.world->ecs().destroy(b);
    const bool lost_b = w.step_until([&](sim::Tick tick) {
        return w.seeker(id_b).state == wp::seeker_state::kOff &&
               w.seeker(id_b).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(lost_b);
    CHECK(w.seeker(id_b).loss_cause == wp::loss_cause::kSignal);
    (void)mun_ecef;
}

// 12. Loss, kMasked: terrain between the round and the target breaks the
// lock. A target that starts behind the ridge is never acquired at all (the
// candidate gate drops it: line of sight), while an identical target on the
// seeker's side of the ridge is.
VIPER_TEST("seekers: terrain masking loses the lock Off (kMasked), and blocks acquisition") {
    RidgeGround ridge;
    // The ridge stands 2000 m east of the site, on the plane through the
    // surface point there with the east normal, 800 m high.
    {
        const Site site;
        ridge.base = site.at(0.0) + site.ned.east * 2000.0;
        ridge.normal = site.ned.east;
        ridge.ridge_height = 800.0;
    }
    const Fixture f("sk_masked", seeker_edits());
    SeekWorld w(*f.lib, false, 21, &ridge);
    const std::uint16_t type = type_of(*f.lib, "sk_masked");

    // The round at 1000 m on the near (west) side; the target starts 1000 m
    // east of it — same side of the ridge, on the boresight: acquired.
    const sim::Vec3 mun_ecef = w.site.at(1000.0);
    const sim::Entity t = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);

    // Drop the target to 200 m and move it past the ridge (3000 m east): the
    // segment munition -> target crosses the ridge plane at about 467 m,
    // below the 800 m top — masked.
    wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(t);
    tk.ecef = w.site.at(200.0) + w.site.ned.east * 3000.0;
    const bool lost = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kOff &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(lost);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kMasked);

    // A second round with the same target geometry from the start: the target
    // is inside the field of view (0.26 rad off the boresight) but masked, so
    // it is never a candidate — the seeker stays in Search.
    const sim::SimId id2 = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.run(0.1);
    CHECK(w.seeker(id2).state == wp::seeker_state::kSearch);
    CHECK(!w.seeker(id2).target.valid());
    (void)mun_ecef;
}

// 12b. Ground behind the source (W10b P1): the threshold is the sensitivity
// times the clutter of the surface the look ray meets past the target
// (sensors::ir_threshold). The same source, the same signal: with open sky
// behind it the head locks at the plain sensitivity; with a wall of bare
// ground behind it, the clutter multiplier raises the threshold above the
// signal (no lock) or, at a mild multiplier, just reports the raised value.
VIPER_TEST("seekers: the ground behind the source raises the threshold (ir_threshold)") {
    const Site site;
    // The wall stands 2000 m east, 3000 m high: it is behind a target 1000 m
    // east of the round (the munition -> target segment never crosses it) and
    // the look ray extended past the target meets it. A low "ridge" never
    // blocks anything: open sky behind the source.
    RidgeGround wall;
    wall.base = site.at(0.0) + site.ned.east * 2000.0;
    wall.normal = site.ned.east;
    wall.ridge_height = 3000.0;
    RidgeGround open = wall;
    open.ridge_height = 0.0;

    // Heat 25 at 1000 m, tail aspect: signal 2.5e-5, above the 1e-6 sensitivity.
    const auto run = [&](const sim::Ground& ground, const char* name, const char* clutter,
                         bool& tracked, double& threshold, double& sensitivity) {
        const Fixture f(name, seeker_edits({{"ir_sensitivity", "0.000001"},
                                            {"ir_ground_clutter_bare", clutter}}));
        SeekWorld w(*f.lib, false, 21, &ground);
        const std::uint16_t type = type_of(*f.lib, name);
        w.target(w.site.at(1000.0) + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
        const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
        w.run(0.05);
        tracked = w.seeker(id).state == wp::seeker_state::kTrack;
        threshold = w.seeker(id).threshold;
        sensitivity = (*f.lib)[type].seeker.ir.sensitivity;
    };

    bool tracked = false;
    double threshold = 0.0;
    double sensitivity = 0.0;
    run(open, "sk_clutter_open", "100", tracked, threshold, sensitivity);
    CHECK(tracked);  // no ground behind: the multiplier is not applied
    CHECK(threshold == sensitivity);

    run(wall, "sk_clutter_high", "100", tracked, threshold, sensitivity);
    CHECK(!tracked);                  // threshold 1e-4 > signal 2.5e-5
    CHECK(threshold == sensitivity);  // hold_search reports the plain sensitivity

    run(wall, "sk_clutter_mild", "2", tracked, threshold, sensitivity);
    CHECK(tracked);  // threshold 2e-6 < signal
    CHECK(threshold == sensitivity * 2.0);
}

// 12c. The full signal model (W10b P1): atmospheric loss and skin heating
// reach the seeker. Mutation-sensitive against the old basic signal (heat x
// aspect blend / range^2, no loss, no skin heat): with ir_atmosphere_loss 0
// and skin_heat 0 the two models agree, so these runs set one of them and a
// sensitivity the basic signal would clear (loss) or miss (skin heat).
VIPER_TEST("seekers: atmospheric loss and skin heat enter the seeker's signal") {
    // Heat 25 at 1000 m, tail aspect: basic signal 2.5e-5. Sensitivity 1e-6.
    const auto run = [&](const char* name, const char* loss, double heat, double skin,
                         bool& tracked, double& signal) {
        const Fixture f(
            name, seeker_edits({{"ir_sensitivity", "0.000001"}, {"ir_atmosphere_loss", loss}}));
        SeekWorld w(*f.lib);
        const std::uint16_t type = type_of(*f.lib, name);
        const sim::Entity t =
            w.target(w.site.at(1000.0) + w.site.ned.east * 1000.0, w.site.ned.east, heat);
        w.world->ecs().get<wd::Signature>(t).skin_heat = skin;
        const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
        w.run(0.05);
        tracked = w.seeker(id).state == wp::seeker_state::kTrack;
        signal = w.seeker(id).signal;
    };

    // Loss: 0 locks at the basic 2.5e-5; 5 /km over ~0.9 km of air (exp of
    // about -4.4) drops it to ~3e-7, below the 1e-6 sensitivity: no lock. The
    // basic signal ignores the loss and would lock in both runs.
    bool tracked = false;
    double signal = 0.0;
    run("sk_loss_none", "0", 25.0, 0.0, tracked, signal);
    CHECK(tracked);
    CHECK(std::fabs(signal - 2.5e-5) < 1e-12);
    run("sk_loss_high", "5", 25.0, 0.0, tracked, signal);
    CHECK(!tracked);
    // A mild loss still locks, and the held signal is below the basic one.
    run("sk_loss_mild", "0.5", 25.0, 0.0, tracked, signal);
    CHECK(tracked);
    CHECK(signal > 0.0);
    CHECK(signal < 2.5e-5 * 0.9);

    // Skin heat: a cold engine (heat 0) with skin heat 25 is visible, signal
    // 2.5e-5 (the skin term has no aspect blend). The basic signal saw 0 and
    // never locked it.
    run("sk_skin", "0", 0.0, 25.0, tracked, signal);
    CHECK(tracked);
    CHECK(std::fabs(signal - 2.5e-5) < 1e-12);
}

// 12d. A held track loses kSignal when the clutter behind it rises (W10b
// P1): locked with open sky behind the target (threshold = sensitivity), then
// a wall of bare ground behind it raises the threshold (x100) above the
// signal, and the next Track update ends Off with kSignal, not kMasked (the
// segment to the target never crosses the wall) and not kFov.
VIPER_TEST("seekers: a held track loses the lock (kSignal) when ground clutter rises") {
    const Site site;
    RidgeGround wall;
    wall.base = site.at(0.0) + site.ned.east * 2000.0;
    wall.normal = site.ned.east;
    wall.ridge_height = 0.0;  // open sky behind the target at first

    const Fixture f("sk_clutter_loss", seeker_edits({{"ir_sensitivity", "0.000001"},
                                                     {"ir_ground_clutter_bare", "100"}}));
    SeekWorld w(*f.lib, false, 21, &wall);
    const std::uint16_t type = type_of(*f.lib, "sk_clutter_loss");
    w.target(w.site.at(1000.0) + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(w.seeker(id).threshold == (*f.lib)[type].seeker.ir.sensitivity);

    wall.ridge_height = 3000.0;  // the wall now stands behind the target
    const bool lost = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kOff &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(lost);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSignal);
}

// 13. Loss-cause precedence, the W-A `want_cause` split (review 117): Track
// records the cause in the order masked -> fov -> signal — the physical block
// is the strongest statement about a lost target (worker report 112, review
// 113 M6) — while Search runs the cheap gates first and the terrain raycast
// last (review 115 W-A). The two orders differ only when a target fails
// several gates at once, and no other test builds that state: test 10 pins
// fov -> signal but does not mask, and test 12's masked target is still
// in-FOV and lockable, so it reports kMasked under either order. Here the
// tracked target fails two gates at once, twice: masked AND out of FOV, then
// masked AND cold. The recorded cause must be kMasked both times; a Track
// path run in the Search order (fov/signal before the raycast) would report
// kFov / kSignal instead.
VIPER_TEST("seekers: a masked target that also fails fov or signal still loses Off (kMasked)") {
    RidgeGround ridge;
    // The same ridge as test 12: 800 m high, standing 2000 m east of the site.
    {
        const Site site;
        ridge.base = site.at(0.0) + site.ned.east * 2000.0;
        ridge.normal = site.ned.east;
        ridge.ridge_height = 800.0;
    }
    const Fixture f("sk_maskorder", seeker_edits());
    SeekWorld w(*f.lib, false, 21, &ridge);
    const std::uint16_t type = type_of(*f.lib, "sk_maskorder");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // A: masked AND out of FOV, still hot. The target starts on the boresight
    // west of the ridge: acquired. Then it moves past the ridge with test 12's
    // crossing geometry (the segment crosses the ridge plane at ~467 m, below
    // the 800 m top — masked) plus 4000 m north: ~0.94 rad off the boresight,
    // outside the 0.5 rad cone, at signal ~1e-6 (tail aspect, 5 km) — well
    // above the 1e-9 sensitivity, so the signal gate passes and FOV is the
    // only other gate it fails. Track checks LOS first: kMasked. The Search
    // order would check FOV first and report kFov.
    const sim::Entity a = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId id_a = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    CHECK(w.seeker(id_a).state == wp::seeker_state::kTrack);

    wd::Kinematics& ak = w.world->ecs().get<wd::Kinematics>(a);
    ak.ecef = w.site.at(200.0) + w.site.ned.east * 3000.0 + w.site.ned.north * 4000.0;
    const bool lost_a = w.step_until([&](sim::Tick tick) {
        return w.seeker(id_a).state == wp::seeker_state::kOff &&
               w.seeker(id_a).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(lost_a);
    CHECK(w.seeker(id_a).loss_cause == wp::loss_cause::kMasked);

    // B: masked AND cold, still inside the cone. The same target comes back
    // on the boresight (clear line, hot, lockable) and a second round
    // acquires it; then it drops to test 12's masked spot — 0.26 rad off the
    // boresight, inside the cone — and cools to heat 0.0005: signal ~5e-11 at
    // 3.1 km, below the 1e-9 sensitivity. Track checks LOS first: kMasked.
    // The Search order would pass FOV and fail the signal gate first,
    // reporting kSignal.
    ak.ecef = mun_ecef + w.site.ned.east * 1000.0;
    const sim::SimId id_b = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    const bool acquired_b =
        w.step_until([&](sim::Tick) { return w.seeker(id_b).state == wp::seeker_state::kTrack; });
    CHECK(acquired_b);

    ak.ecef = w.site.at(200.0) + w.site.ned.east * 3000.0;
    wd::Signature& asig = w.world->ecs().get<wd::Signature>(a);
    asig.heat = 0.0005;
    const bool lost_b = w.step_until([&](sim::Tick tick) {
        return w.seeker(id_b).state == wp::seeker_state::kOff &&
               w.seeker(id_b).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(lost_b);
    CHECK(w.seeker(id_b).loss_cause == wp::loss_cause::kMasked);
}

// 14. The wiring: the seekers write at 100 Hz (Systems) and guidance reads
// in the same tick (Physics runs after Systems). The target comes in view
// after the world has advanced: at the acquisition step the seeker is in
// Track and the guidance phase is already Terminal, commanding on the track
// the seekers wrote this tick. Also pins the registration: the system is in
// the Systems group under the plan's name.
VIPER_TEST("seekers: the track reaches guidance in the same tick (Systems before Physics)") {
    const Fixture f("sk_wire", seeker_edits());
    SeekWorld w(*f.lib, /*dynamics=*/true);
    bool registered = false;
    for (const sim::World::SystemEntry& s : w.world->systems(sim::RateGroup::Systems)) {
        registered = registered || s.name == "weapons.seekers";
    }
    CHECK(registered);

    const std::uint16_t type = type_of(*f.lib, "sk_wire");

    // Spawn with nothing in view and advance first (as the acquisition test):
    // the transition lands off the spawn tick, so the stamp below is the
    // seeker's, not the spawn's (the review's W1).
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.run(0.02);  // 8 ticks: the seekers hold Search, guidance holds
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);

    // Off the boresight, so the command is non-zero once the law runs.
    const sim::Vec3 mun_ecef = w.site.at(1000.0);
    const sim::Vec3 tgt = mun_ecef + w.site.ned.east * 1000.0 + w.site.ned.north * 40.0;
    w.target(tgt, sim::normalized(tgt - mun_ecef), 25.0);

    const sim::Tick t0 = w.world->tick();
    CHECK(t0 != 0);  // the transition is not on the spawn tick
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(w.seeker(id).state_since_tick == static_cast<std::uint32_t>(t0));
    CHECK(w.seeker(id).state_since_tick != 0);
    const wp::MunitionGuidance& g = w.get<wp::MunitionGuidance>(id);
    CHECK(g.phase == wp::guidance_phase::kTerminal);
    CHECK(sim::norm(g.accel_command) > 0.0);  // ProNav on the fresh track
    // The sign, end to end (the review's W2): the target is north of the
    // boresight, so the command points north. A flipped los_rate sign would
    // steer the round away from it and put the command south.
    CHECK(sim::dot(g.accel_command, w.site.ned.north) > 0.0);
}

// 15. The C1 resolution, end to end: a real seeker that loses goes Off and
// stays Off (the seeker owns its state — no ballistic latch anywhere); the
// round's KESTREL guidance is pronav with no aim point, so guidance's
// existing ballistic entry takes it: Ballistic, then LostTarget after
// self_destruct_after_loss.
VIPER_TEST("seekers: Off hands the round to guidance's ballistic entry (no latch)") {
    const Fixture f("sk_ballistic", seeker_edits({{"self_destruct_after_loss", "0.5"}}));
    SeekWorld w(*f.lib, /*dynamics=*/true);
    const std::uint16_t type = type_of(*f.lib, "sk_ballistic");
    const sim::Vec3 mun_ecef = w.site.at(3000.0);
    const sim::Entity t = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId id = w.spawn(type, 3000.0, w.site.ned.east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kTerminal);

    // Cool the target: the seekers write Off at the next Systems tick, and
    // guidance — same tick, Systems runs before Physics — goes Ballistic.
    wd::Signature& sig = w.world->ecs().get<wd::Signature>(t);
    sig.heat = 0.0;
    const bool off =
        w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kOff; });
    CHECK(off);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSignal);
    CHECK(w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kBallistic);
    CHECK(sim::norm(w.get<wp::MunitionGuidance>(id).accel_command) == 0.0);
    CHECK(w.body(id).phase != wp::phase::kDead);  // the 0.5 s limit is running

    // 0.6 s later: LostTarget, from the Off entry (the timer contract).
    const std::uint32_t off_tick = w.seeker(id).state_since_tick;
    w.run(0.6);
    CHECK(w.body(id).phase == wp::phase::kDead);
    CHECK(w.body(id).end_reason == wp::end_reason::kLostTarget);
    CHECK(w.body(id).dead_tick >= static_cast<std::uint64_t>(off_tick) + 200);
}

// 16. Fired with nothing in view, the round stays in Search (the launch
// grace) and flies on: no ballistic entry, no command, alive and moving.
VIPER_TEST("seekers: a round with nothing in view stays in Search and flies straight") {
    const Fixture f("sk_straight", seeker_edits());
    SeekWorld w(*f.lib, /*dynamics=*/true);
    const std::uint16_t type = type_of(*f.lib, "sk_straight");
    const sim::Vec3 start = w.site.at(3000.0);
    const sim::SimId id = w.spawn(type, 3000.0, w.site.ned.east, 300.0);

    w.run(3.0);
    CHECK(w.body(id).phase != wp::phase::kDead);
    CHECK(sim::norm(w.get<wp::MunitionBody>(id).s.ecef - start) > 100.0);  // it moved
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);                // never acquired
    CHECK(w.seeker(id).range == 0.0);
    CHECK(w.seeker(id).closing == -1.0);
    const wp::MunitionGuidance& g = w.get<wp::MunitionGuidance>(id);
    CHECK(g.phase == wp::guidance_phase::kUnlock);  // ProNav with no track holds
    CHECK(sim::norm(g.accel_command) == 0.0);
}

// 17. The gating: SeekerKind::None munitions keep their MunitionSeeker for
// the test-side truth seeker — the weapons.seekers system must not touch
// them (its step leaves the component exactly as spawn set it).
VIPER_TEST("seekers: the system writes only infrared rounds (truth-seeker gating)") {
    const Fixture f("sk_gate", seeker_edits({{"@seeker", "none"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_gate");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);
    w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);  // in view, hot

    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.run(0.1);  // ten seeker updates over a hot target in view
    const wp::MunitionSeeker& sk = w.seeker(id);
    CHECK(sk.state == wp::seeker_state::kSearch);
    CHECK(!sk.target.valid());
    // Untouched: the spawn's boresight axis, and no los written (the system
    // skipped the round entirely — hold_search would have written los = axis).
    CHECK(sim::norm(sk.axis - w.site.ned.east) < 1e-12);
    CHECK(sk.los == sim::Vec3{});
    CHECK(sk.signal == 0.0);
}

// 18. Track noise (W09 C2): the basic seeker calls the shared helper at every
// track update. With track_noise 0.002 and track_noise_range 0 (the C2
// convention for a range-blind seeker — KESTREL carries 0, pinned below),
// the error is bounded by track_noise (the 1/r scaler stays at 1x, never the
// 16x cap), perpendicular to the los, and deterministic: two worlds with the
// same seed draw the same noise. With track_noise 0 the helper does not draw
// and los_rate stays exact.
VIPER_TEST("seekers: track noise is bounded, perpendicular and deterministic (C2)") {
    // The C2 data convention, pinned on the shipped data: a range-blind
    // seeker must leave track_noise_range at 0, or the 1/r scaler pins the
    // error at its 16x cap on a seeker with no range idea.
    const auto kestrel_type = library().find("kestrel");
    CHECK(kestrel_type.has_value());
    const wp::WeaponDefinition& kestrel = library()[kestrel_type.value_or(0)];
    CHECK(kestrel.guidance.track_noise_range == 0.0);
    CHECK(kestrel.guidance.track_noise > 0.0);  // the helper is live for KESTREL

    const Fixture f("sk_noise", seeker_edits({{"track_noise", "0.002"}}));
    const std::uint16_t type = type_of(*f.lib, "sk_noise");

    // Two identical worlds: same seed, same fixture, same setup. The target
    // sits on the boresight, so no head rotation — any los_rate is the noise.
    SeekWorld w1(*f.lib, false, 21);
    SeekWorld w2(*f.lib, false, 21);
    sim::SimId id1{};
    sim::SimId id2{};
    for (SeekWorld* pw : {&w1, &w2}) {
        const sim::Vec3 mun_ecef = pw->site.at(1000.0);
        pw->target(mun_ecef + pw->site.ned.east * 1000.0, pw->site.ned.east, 25.0);
        const sim::SimId pid = pw->spawn(type, 1000.0, pw->site.ned.east, 300.0);
        if (pw == &w1) {
            id1 = pid;
        } else {
            id2 = pid;
        }
    }

    // Acquire in both (tick 0), then run ten updates and watch the noise.
    w1.world->step();
    w2.world->step();
    CHECK(w1.seeker(id1).state == wp::seeker_state::kTrack);
    CHECK(w2.seeker(id2).state == wp::seeker_state::kTrack);
    double max_mag = 0.0;
    for (int i = 0; i < 10; ++i) {
        // Four ticks per block: exactly one seeker update (Systems runs at
        // 100 Hz). The draw is the munition's own saved stream (DR-02, the
        // review's W4): the stream state advances on the update. A fresh
        // generator per update would leave it untouched.
        const std::uint64_t rng_before = w1.body(id1).rng.state();
        for (int j = 0; j < 4; ++j) {
            w1.world->step();
            w2.world->step();
        }
        CHECK(w1.body(id1).rng.state() != rng_before);
        const wp::MunitionSeeker& sk = w1.seeker(id1);
        CHECK(sk.state == wp::seeker_state::kTrack);
        // Bounded by track_noise (scale 1x: track_noise_range is 0) and
        // perpendicular to the los.
        CHECK(sim::norm(sk.los_rate) <= 0.002 * (1.0 + 1e-9));
        CHECK(std::abs(sim::dot(sk.los_rate, sk.los)) < 1e-15);
        max_mag = std::max(max_mag, sim::norm(sk.los_rate));
        // Deterministic: the two worlds draw the same noise, tick for tick.
        CHECK(w1.seeker(id1).los_rate == w2.seeker(id2).los_rate);
        CHECK(w1.seeker(id1).axis == w2.seeker(id2).axis);
    }
    // Ten draws: at least one is non-zero (the magnitude is uniform on
    // [-0.002, 0.002]; all ten landing on exact zero is not a thing).
    CHECK(max_mag > 0.0);

    // No noise: the helper does not draw, and the los_rate stays exact —
    // zero on a target that needs no head rotation.
    const Fixture f2("sk_quiet", seeker_edits());  // test_round: track_noise 0
    SeekWorld w3(*f2.lib, false, 21);
    const std::uint16_t type2 = type_of(*f2.lib, "sk_quiet");
    const sim::Vec3 mun_ecef = w3.site.at(1000.0);
    w3.target(mun_ecef + w3.site.ned.east * 1000.0, w3.site.ned.east, 25.0);
    const sim::SimId id3 = w3.spawn(type2, 1000.0, w3.site.ned.east, 300.0);
    w3.world->step();
    CHECK(w3.seeker(id3).state == wp::seeker_state::kTrack);
    for (int i = 0; i < 5; ++i) {
        // Noise off: the helper does not draw — the saved stream does not
        // advance either (a draw-anyway mutant would advance it).
        const std::uint64_t rng_before = w3.body(id3).rng.state();
        w3.world->step();
        CHECK(w3.seeker(id3).los_rate == sim::Vec3{});  // exact: no draw, no noise
        CHECK(w3.body(id3).rng.state() == rng_before);
    }
}

// 19. The robustness guards: a MunitionSeeker built by hand in Track with no
// valid target demotes to Search at the next update (guidance must not run
// ProNav on a track that does not exist), and a zero axis (never set) resolves
// to the body axis — the launch boresight — and acquires as usual.
VIPER_TEST("seekers: a stale Track demotes to Search; a zero axis resolves to boresight") {
    const Fixture f("sk_guard", seeker_edits());
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_guard");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // A: hand-built Track, no target, nothing in view: demoted to Search.
    const sim::SimId id_a = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    // Advance first: the spawn stamped the Search entry at tick 0, so the
    // demotion stamps its own, later tick and the check below cannot pass on
    // the spawn's (the review's W1).
    w.run(0.02);  // 8 ticks
    wp::MunitionSeeker& ska = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id_a));
    ska.state = wp::seeker_state::kTrack;
    ska.target = sim::SimId{};
    const bool demoted = w.step_until([&](sim::Tick tick) {
        return w.seeker(id_a).state == wp::seeker_state::kSearch &&
               w.seeker(id_a).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(demoted);
    CHECK(w.seeker(id_a).state_since_tick != 0);                     // the demotion's stamp
    CHECK(sim::norm(w.seeker(id_a).los - w.site.ned.east) < 1e-12);  // the head holds

    // B: the axis zeroed (a MunitionSeeker built by hand): it resolves to the
    // body axis — east here — and a target on it is acquired.
    w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId id_b = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    wp::MunitionSeeker& skb = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id_b));
    skb.axis = sim::Vec3{};
    // Step to the next Systems tick (part A ended just after one).
    const bool acquired =
        w.step_until([&](sim::Tick) { return w.seeker(id_b).state == wp::seeker_state::kTrack; });
    CHECK(acquired);
    CHECK(sim::norm(w.seeker(id_b).axis - w.site.ned.east) < 1e-12);
    CHECK(sim::norm(w.seeker(id_b).los - w.site.ned.east) < 1e-9);
}

// 20. The Search lockability threshold (the review's W3): a candidate below
// ir_sensitivity is not lockable in Search — in view, unmasked, the only
// candidate, and still not locked ("never locks; flies straight") — until
// its heat rises above the threshold. And the boundary: a signal exactly
// equal to the sensitivity does not lock; the gate is strict. One ulp below
// does lock, which pins the seeker's signal to the test's copy of the
// expression on every run (review 115 m1).
VIPER_TEST("seekers: Search does not lock a source at or below ir_sensitivity") {
    // Sensitivity between the two signals at 1000 m with heat 25 (as the
    // aspect test): tail 2.5e-5 locks, nose 5e-6 does not; heat 5 tail gives
    // 5e-6, below the 1.25e-5 threshold.
    const Fixture f("sk_sens", seeker_edits({{"ir_sensitivity", "0.0000125"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_sens");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // One target on the boresight, tail aspect, heat 5: signal 5e-6, below
    // the sensitivity. In view, unmasked, the only candidate — and the
    // seeker does not lock it: with nothing lockable the round stays in
    // Search (the plan's "never locks; flies straight"). The aspect test's
    // sub-threshold source loses to the tail source on strength alone; this
    // one has no competitor, so only the threshold can hold it out.
    const sim::Entity t = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 5.0);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.run(0.05);  // 20 ticks, five seeker updates: never acquired
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    CHECK(!w.seeker(id).target.valid());
    CHECK(w.seeker(id).signal == 0.0);  // hold_search says so

    // Raise the heat: signal 2.5e-5, above the sensitivity — locked at the
    // next update, the same target.
    wd::Signature& sig = w.world->ecs().get<wd::Signature>(t);
    sig.heat = 25.0;
    const bool locked = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kTrack &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(locked);
    CHECK(w.seeker(id).target == w.world->ecs().sim_id(t));

    // The boundary: a signal exactly equal to the sensitivity does not lock
    // — the gate is strict. Make the sensitivity the signal itself, computed
    // by the seeker's own function (sensors::ir_signal) on the same inputs,
    // so the two are bit-equal; the read-back CHECK proves the
    // CSV round trip landed on exactly that value, so the boundary is real
    // and not near it.
    const Site edge_site;
    const sim::Vec3 edge_mun = edge_site.at(1000.0);
    const sim::Vec3 edge_tgt = edge_mun + edge_site.ned.east * 1000.0;
    const sim::Vec3 edge_rel = edge_tgt - edge_mun;
    // The seeker's sensor (position only is read) and the target's pose and
    // signature, as SeekWorld::target builds them. The IrParams are the
    // fixture's (the signal does not depend on the sensitivity).
    wd::Kinematics edge_sensor{};
    edge_sensor.ecef = edge_mun;
    wd::Kinematics edge_source{};
    edge_source.ecef = edge_tgt;
    edge_source.attitude = edge_site.attitude(sim::normalized(edge_rel));
    wd::Signature edge_sig{};
    edge_sig.heat = 25.0;
    edge_sig.heat_aspect = {0.2, 0.6, 1.0};
    const double edge_signal =
        sensors::ir_signal(w.env, (*f.lib)[type].seeker.ir, edge_sensor, edge_source, edge_sig);
    CHECK(edge_signal > 0.0);
    std::ostringstream edge_os;
    edge_os << std::fixed << std::setprecision(24) << edge_signal;
    const std::string edge_sensitivity = edge_os.str();

    const Fixture f2("sk_sens_edge", seeker_edits({{"ir_sensitivity", edge_sensitivity}}));
    SeekWorld w2(*f2.lib);
    const std::uint16_t type2 = type_of(*f2.lib, "sk_sens_edge");
    const auto et = f2.lib->find("sk_sens_edge");
    CHECK(et.has_value());
    CHECK((*f2.lib)[et.value_or(0)].seeker.ir.sensitivity == edge_signal);

    w2.target(edge_tgt, sim::normalized(edge_rel), 25.0);
    const sim::SimId id2 = w2.spawn(type2, 1000.0, w2.site.ned.east, 300.0);
    w2.run(0.05);  // five seeker updates: signal == sensitivity, not above
    CHECK(w2.seeker(id2).state == wp::seeker_state::kSearch);
    CHECK(!w2.seeker(id2).target.valid());

    // The bracket (review 115 m1): a sensitivity one ulp below the computed
    // signal must lock. The equal fixture above proves the gate is strict,
    // but on its own it pins the seeker's signal from one side only: a
    // future edit to the seeker's signal that dropped the seeker's value below
    // the test's copy of the expression would still pass it. Locking one ulp
    // below forces the seeker's signal >= edge_signal, so together with the
    // checks above the two pin the equality on every run, at any
    // optimisation level.
    const double edge_lo = std::nextafter(edge_signal, 0.0);
    std::ostringstream edge_lo_os;
    edge_lo_os << std::fixed << std::setprecision(30) << edge_lo;
    const Fixture f3("sk_sens_edge_lo", seeker_edits({{"ir_sensitivity", edge_lo_os.str()}}));
    SeekWorld w3(*f3.lib);
    const std::uint16_t type3 = type_of(*f3.lib, "sk_sens_edge_lo");
    const auto et3 = f3.lib->find("sk_sens_edge_lo");
    CHECK(et3.has_value());
    CHECK((*f3.lib)[et3.value_or(0)].seeker.ir.sensitivity == edge_lo);

    const sim::Entity t3 = w3.target(edge_tgt, sim::normalized(edge_rel), 25.0);
    const sim::SimId id3 = w3.spawn(type3, 1000.0, w3.site.ned.east, 300.0);
    w3.run(0.05);  // five seeker updates: one ulp above the sensitivity
    CHECK(w3.seeker(id3).state == wp::seeker_state::kTrack);
    CHECK(w3.seeker(id3).target == w3.world->ecs().sim_id(t3));
}

// 21. The Session wiring (the review's W5): the Session constructs the
// seeker system against the world it runs, and a round launched through a
// real Session actually acquires. The SeekWorld tests register seekers in
// their own world, so they pass with or without the Session wiring; this
// test fails if the Session stops wiring the seekers into its world.
VIPER_TEST("seekers: a Session-launched round acquires (the Session wires the seekers)") {
    sim::World world{0x5E55};
    // KESTREL on the left tip, from the data's own store -> weapon mapping
    // (the app's configuration): rail launch, infrared seeker, Air-only mask,
    // and the P2-tuned ir_sensitivity (0.000001): the lock range at drone
    // heat is kilometres, so the target the test places 3 m ahead is well
    // inside it.
    session::Session session{world, data_dir(), nullptr};
    fl::Spawn spawn;
    spawn.loadout = {fm::Store::kKestrel};  // the left tip; the rest empty
    spawn.lat_deg = 36.5;
    spawn.lon_deg = -115.5;
    spawn.altitude = 3000.0;
    spawn.tas = 200.0;
    session.flight.populate(world, spawn);

    // The registration: the Session's world carries the system, under the
    // plan's name, in the Systems group.
    bool registered = false;
    for (const sim::World::SystemEntry& s : world.systems(sim::RateGroup::Systems)) {
        registered = registered || s.name == "weapons.seekers";
    }
    CHECK(registered);

    // The jet's entity — the one carrying the stores control and the
    // designation — and the designation itself: a seeker weapon that must
    // see its target before it leaves needs the rail seeker in Track (the
    // stores' kNoLock gate, W10b P4). Designate on the jet, as the radar or
    // the pre-launch seeker would.
    sim::Entity jet{};
    world::Designation* des = nullptr;
    world.ecs().each<fl::StoresControl, world::Designation>(
        [&](sim::Entity e, fl::StoresControl&, world::Designation& d) {
            jet = e;
            des = &d;
        });
    CHECK(!jet.is_null());
    CHECK(des != nullptr);
    if (jet.is_null() || des == nullptr) {
        return;
    }

    // The target: on the jet's boresight 1.5 km ahead, inside the rail
    // seeker's lock (the release gate needs Track, W10b P4) and out of the
    // round's first view anyway — the test moves it 3 m ahead of the round
    // after the launch step, before any seeker update runs (below). The
    // component references are scoped to the writes before the launch step
    // and re-fetched after it (review 115 m5): the launch creates entities of
    // other archetypes and a step may move chunk storage, so no reference is
    // held across it (test 1 re-fetches for the same reason). The designation
    // is written before the step and never read after it, so its pointer
    // needs no re-fetch.
    const sim::Entity t = world.ecs().create<wd::Kinematics, wd::Signature>();
    {
        wd::Kinematics& tk = world.ecs().get<wd::Kinematics>(t);
        wd::Signature& ts = world.ecs().get<wd::Signature>(t);
        const wd::Kinematics& jk = world.ecs().get<wd::Kinematics>(jet);
        const sim::Vec3 forward = sim::rotate(jk.attitude, {1.0, 0.0, 0.0});
        tk.ecef = jk.ecef + forward * 1500.0;
        tk.attitude = jk.attitude;  // parallel: the jet sees the tail (the hot aspect)
        ts.heat = 25.0;
        ts.heat_aspect = {0.2, 0.6, 1.0};
        ts.category = wd::category::kAir;  // the KESTREL mask admits Air
        ts.side = 2;
    }
    des->kind = world::designation::kTrack;
    des->target = world.ecs().sim_id(t);

    // Arm, select the left tip, press and step once (as the Session tests do
    // it): one kestrel away, spawned and stepped in this tick.
    CHECK(world.submit({world.tick(), fl::command::kMasterArm, 0, 1.0}));
    CHECK(world.submit({world.tick(), fl::command::kSelectStation, 0, 0.0}));
    CHECK(world.submit({world.tick(), fl::command::kRelease, 0, 1.0}));
    world.step();

    // The round: move the designated target 3 m ahead on the inherited head
    // axis — the seeker's own axis, slaved to the designation at release
    // (review 160 nit 2) — so the target sits where the seeker is already
    // pointing rather than along the velocity axis a few hundredths of a
    // radian from it. W10b P4: the round leaves the rail in Track (the rail
    // seeker was locked at release), so the placement is for the in-flight
    // seeker to hold the track: the target stays collinear with the seeker's
    // head as the round closes, well inside KESTREL's 0.05 rad field of view.
    // The margin figures (review 115 m4, measured): the launch step plus the
    // ticks until the Systems group is due leave the round ~1.5 m from the
    // target at that update — tail aspect at heat 25, signal ~11, orders of
    // magnitude above the definition's sensitivity, so the lock does not
    // depend on the placement being exact.
    sim::Entity round{};
    world.ecs().each<wp::MunitionBody, wp::MunitionSeeker>(
        [&](sim::Entity e, wp::MunitionBody&, wp::MunitionSeeker&) { round = e; });
    CHECK(!round.is_null());
    if (round.is_null()) {
        return;
    }
    const wp::MunitionBody& rb = world.ecs().get<wp::MunitionBody>(round);
    const sim::Vec3 axis = sim::normalized(world.ecs().get<wp::MunitionSeeker>(round).axis);
    wd::Kinematics& tk = world.ecs().get<wd::Kinematics>(t);  // re-fetched after the step
    tk.ecef = rb.s.ecef + axis * 3.0;
    tk.attitude = Site{}.attitude(axis);  // nose away from the round: tail aspect

    // The hand-over (review 160 nit 1): the round leaves the rail in Track
    // (the rail seeker was locked at release — the gate admitted it), so the
    // state is Track from the spawn and there is no acquisition to wait for;
    // what this pins is the hand-over — the in-flight seeker's first update,
    // which rewrites the track at the close range. The in-flight seeker's
    // track at the ~1.5-3 m range carries signal ~4-25 (the placement comment
    // above: ~11 at 1.5 m, tail aspect), orders of magnitude above the ~1e-5
    // the round inherited from 1.5 km — a signal above 1.0 can only be the
    // in-flight seeker's, so this waits for the hand-over, not for the spawn.
    // The Systems group is due within four ticks, well before the round
    // reaches the target (~6 ticks at 0.5 m per tick), so the track is still
    // held when it lands.
    bool handed_over = false;
    for (int i = 0; i < 20 && !handed_over; ++i) {
        world.step();
        handed_over = world.ecs().get<wp::MunitionSeeker>(round).signal > 1.0;
    }
    CHECK(handed_over);
    const wp::MunitionSeeker& sk = world.ecs().get<wp::MunitionSeeker>(round);
    CHECK(sk.state == wp::seeker_state::kTrack);
    CHECK(sk.target == world.ecs().sim_id(t));
}

// 22. State-machine hygiene pins from review 115 (m7-M4, m2): hold_search
// zeroes the track fields even when they were dirty — every other Search test
// starts from spawn-zeroed fields, so a mutant that drops the resets survives
// them (S13) — and entering Track clears a stale loss cause (mutant H4: the
// system itself never leaves a cause on a Search seeker, so nothing pinned
// the clear).
VIPER_TEST("seekers: hold_search zeroes the track fields; Track entry clears the cause") {
    const Fixture f("sk_reset", seeker_edits());
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_reset");
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);

    // A: dirty the Search state by hand. Nothing is in view, so the next
    // update runs hold_search, which must zero what it owns and write the
    // Search head (the body axis — east here, eject_speed 0).
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
    sk.axis = w.site.ned.north;  // not the body axis
    sk.los = w.site.ned.north;
    sk.los_rate = {0.5, -0.25, 0.125};
    sk.range = 1234.5;
    sk.closing = -42.0;
    sk.signal = 7.5;
    sk.threshold = 3.25;
    const bool reset =
        w.step_until([&](sim::Tick) { return w.seeker(id).los_rate == sim::Vec3{}; });
    CHECK(reset);
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    CHECK(angle_between(w.seeker(id).axis, w.site.ned.east) < 1e-12);
    CHECK(angle_between(w.seeker(id).los, w.site.ned.east) < 1e-12);
    CHECK(w.seeker(id).los_rate == sim::Vec3{});
    CHECK(w.seeker(id).range == 0.0);
    CHECK(w.seeker(id).closing == -1.0);
    CHECK(w.seeker(id).signal == 0.0);
    CHECK(w.seeker(id).threshold == 1e-9);  // the fixture's sensitivity

    // B: a stale loss cause on a Search seeker (hand-built: only Off records
    // a cause, and Off is terminal in W10) clears when the seeker acquires.
    wp::MunitionSeeker& sk2 = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
    sk2.loss_cause = wp::loss_cause::kMasked;
    w.target(w.site.at(1000.0) + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const bool acquired =
        w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kTrack; });
    CHECK(acquired);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kNone);
}

// 23. The remaining review-113 test gaps (m7-M3, mutants S10-S12): the
// Dead/Attached phase gate, the Memory handling and the signal formula's 1 m
// range floor. Each was untested and each mutant survived review 113. Part B
// inverted in W10b P3: Memory munitions are processed now, not skipped.
VIPER_TEST("seekers: Dead/Attached rounds are skipped, Memory is processed, the 1 m floor holds") {
    // A: the phase gate and its control. One target in view, three rounds:
    // one Dead, one Attached, one live. The live round acquires; the other
    // two never see it — the seeker system skips them before the snapshot.
    const Fixture f("sk_phase", seeker_edits());
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_phase");
    const sim::Entity t =
        w.target(w.site.at(1000.0) + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId id_dead = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    const sim::SimId id_attached = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->ecs().get<wp::MunitionBody>(w.entity(id_dead)).phase = wp::phase::kDead;
    w.world->ecs().get<wp::MunitionBody>(w.entity(id_attached)).phase = wp::phase::kAttached;
    const sim::SimId id_live = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.run(0.05);  // five seeker updates
    CHECK(w.seeker(id_dead).state == wp::seeker_state::kSearch);
    CHECK(!w.seeker(id_dead).target.valid());
    CHECK(w.seeker(id_attached).state == wp::seeker_state::kSearch);
    CHECK(!w.seeker(id_attached).target.valid());
    CHECK(w.seeker(id_live).state == wp::seeker_state::kTrack);
    CHECK(w.seeker(id_live).target == w.world->ecs().sim_id(t));

    // B: the Memory handling, inverted in W10b P3 (the W10 skip is gone).
    // A round carrying a hand-built Memory with its held target lockable in
    // view re-acquires at the next update: the state returns to Track, the
    // timer contract stamped, and the held fields are replaced by the fresh
    // track. The dirty values prove the write (W10 pinned the opposite: no
    // touch). Its own fixture carries memory_time > 0 (review m1): a live
    // Memory always has one — memory_time 0 goes straight to Off — and the
    // re-acquisition gate is bounded by the Memory expiry, so a memory_time 0
    // weapon would pin a re-acquisition window the live system never
    // produces. reacquire_time 0: the gate open at once.
    const Fixture f_mem("sk_phase_mem", seeker_edits({{"memory_time", "0.4"}}));
    SeekWorld w_mem(*f_mem.lib);
    const std::uint16_t type_mem = type_of(*f_mem.lib, "sk_phase_mem");
    const sim::Vec3 mun_mem = w_mem.site.at(1000.0);
    const sim::Entity t_mem =
        w_mem.target(mun_mem + w_mem.site.ned.east * 1000.0, w_mem.site.ned.east, 25.0);
    const sim::SimId id_memory = w_mem.spawn(type_mem, 1000.0, w_mem.site.ned.east, 300.0);
    wp::MunitionSeeker& skm = w_mem.world->ecs().get<wp::MunitionSeeker>(w_mem.entity(id_memory));
    const sim::Vec3 dirty_rate{1.0, 2.0, 3.0};
    skm.state = wp::seeker_state::kMemory;
    skm.target = w_mem.world->ecs().sim_id(t_mem);
    skm.signal = 42.0;  // dirty: the re-acquired track replaces these
    skm.los_rate = dirty_rate;
    skm.axis = w_mem.site.ned.east;  // the coast head, on the target (due east)
    const bool reacquired = w_mem.step_until([&](sim::Tick tick) {
        return w_mem.seeker(id_memory).state == wp::seeker_state::kTrack &&
               w_mem.seeker(id_memory).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(reacquired);
    CHECK(w_mem.seeker(id_memory).target == w_mem.world->ecs().sim_id(t_mem));
    CHECK(w_mem.seeker(id_memory).signal != 42.0);
    CHECK(w_mem.seeker(id_memory).los_rate != dirty_rate);

    // C: the signal's 1 m floor (S12). A target at 0.5 m uses the floored
    // range in the signal formula: heat 25, tail aspect, signal 25 — not
    // the 100 an unfloored 1/r^2 would give. At the sensitivity of 50 it
    // does not lock (25 < 50); at 24 it does (25 > 24), which also proves
    // the geometry and the other gates pass at that range.
    const Fixture f_no("sk_floor_no", seeker_edits({{"ir_sensitivity", "50"}}));
    SeekWorld w_no(*f_no.lib);
    const std::uint16_t type_no = type_of(*f_no.lib, "sk_floor_no");
    w_no.target(w_no.site.at(1000.0) + w_no.site.ned.east * 0.5, w_no.site.ned.east, 25.0);
    const sim::SimId id_no = w_no.spawn(type_no, 1000.0, w_no.site.ned.east, 300.0);
    w_no.run(0.05);
    CHECK(w_no.seeker(id_no).state == wp::seeker_state::kSearch);
    CHECK(!w_no.seeker(id_no).target.valid());

    const Fixture f_yes("sk_floor_yes", seeker_edits({{"ir_sensitivity", "24"}}));
    SeekWorld w_yes(*f_yes.lib);
    const std::uint16_t type_yes = type_of(*f_yes.lib, "sk_floor_yes");
    w_yes.target(w_yes.site.at(1000.0) + w_yes.site.ned.east * 0.5, w_yes.site.ned.east, 25.0);
    const sim::SimId id_yes = w_yes.spawn(type_yes, 1000.0, w_yes.site.ned.east, 300.0);
    w_yes.run(0.05);
    CHECK(w_yes.seeker(id_yes).state == wp::seeker_state::kTrack);
}

// 24. Review 115 m3 (mutant H3): los_rate at acquisition is measured from
// this update's body axis, not from the previously written axis — the caged
// head's body motion is not line-of-sight motion. Turn the body and acquire
// in the same update: the stored axis (east, from the launch body) and this
// update's body axis (north) differ, and so does H3's los_rate.
VIPER_TEST("seekers: los_rate at acquisition is measured from this update's body axis") {
    const Fixture f("sk_acquire_rate", seeker_edits());
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_acquire_rate");
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);

    // Search updates with the body on east: the stored axis is east.
    w.run(0.02);
    CHECK(angle_between(w.seeker(id).axis, w.site.ned.east) < 1e-12);

    // Turn the body (frozen world, eject_speed 0: the velocity IS the body
    // axis) and put the target on the new axis — the next update acquires
    // with the head on north. The head is already on the target, so the axis
    // does not turn and los_rate is zero; H3, measuring from the stored east
    // axis, would see a quarter turn and report a large rate.
    wp::MunitionBody& mb = w.world->ecs().get<wp::MunitionBody>(w.entity(id));
    mb.s.velocity = w.site.ned.north * 300.0;
    w.target(w.site.at(1000.0) + w.site.ned.north * 1000.0, w.site.ned.north, 25.0);
    const bool acquired =
        w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kTrack; });
    CHECK(acquired);
    CHECK(w.seeker(id).los_rate == sim::Vec3{});
    CHECK(angle_between(w.seeker(id).axis, w.site.ned.north) < 1e-12);
}

// --- W10b P3: the temporal state (docs/plans/W10b-infrared-seeker-full.md,
// model steps 5-7) -----------------------------------------------------------
//
// The Memory clock (step 6): a lost Track coasts on the last track for
// memory_time — the axis keeps turning at the constant last rate, the held
// los_rate keeping the entry rate (guidance decays it statelessly on the
// read, review M1(a)) — and re-acquires the held target when it is lockable
// again after reacquire_time, or expires to Off. The tracking filter (step 5)
// and the head run time (step 7) with it. The fixtures carry memory_time,
// reacquire_time, track_tau and run_time through seeker_edits: test_round
// ships them at 0 (the W10 doors), so everything above this line runs with
// the doors shut.

// 34. W10b P3, plan step 6: a lost Track enters Memory instead of Off. The
// cause is recorded at the entry and held, the target is held for the
// re-acquisition check, and the head coasts on the last track: the axis keeps
// turning at the CONSTANT last rate — sk.los_rate keeps the entry rate,
// untouched (the plan's "guidance keeps the last los_rate decaying to zero
// over that time" is guidance's read, applied statelessly in guidance.cpp;
// review M1(a)). When memory_time elapses with no re-acquisition the seeker
// goes Off — terminal, cause and all — exactly as a W10 loss was. Test 35
// covers the re-acquisition side. (Test 15 does NOT cover the guidance
// coordination here: it runs memory_time 0, so its loss goes straight to Off
// and never passes through Memory — test 39 is the end-to-end Memory-with-
// guidance case.)
VIPER_TEST("seekers: a lost track enters Memory, coasts and expires Off with its cause") {
    const Fixture f("sk_memory", seeker_edits({{"memory_time", "0.4"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_memory");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // The target 0.1 rad off the boresight (inside the 0.5 cone): acquired,
    // and the head is still slewing toward it when the lock breaks — the
    // coast has a real rate to carry. The coast turns the axis at the
    // constant rate0 (2.0 rad/s at the limit); the 20-block window below
    // (0.2 s) turns it another 0.4 rad, from ~0.06 rad off the boresight to
    // ~0.46 — the 0.5 rad gimbal must not clip it inside the window (the
    // expiry leg after it may clamp; nothing there reads the axis angle).
    const sim::Vec3 up = w.site.ned.down * -1.0;
    const sim::Vec3 want = sim::normalized(w.site.ned.east * std::cos(0.1) + up * std::sin(0.1));
    const sim::Entity t = w.target(mun_ecef + want * 1000.0, want, 25.0);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    // Two updates of slew: mid-turn at the rate limit when the lock breaks,
    // so the held rate is the full track_rate_limit.
    w.run(0.02);
    const sim::Vec3 rate_entry = w.seeker(id).los_rate;
    const double rate0 = sim::norm(rate_entry);
    CHECK(rate0 > 0.0);

    // Break the lock: the target goes cold. The next update enters Memory —
    // not Off — with the cause recorded at the entry and the target held.
    wd::Signature& sig = w.world->ecs().get<wd::Signature>(t);
    sig.heat = 0.0;
    const bool memory = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kMemory &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(memory);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSignal);
    CHECK(w.seeker(id).target == w.world->ecs().sim_id(t));  // held for re-acquisition
    CHECK(w.seeker(id).los_rate == rate_entry);              // the entry update did not touch it
    const sim::Vec3 axis_entry = w.seeker(id).axis;

    // The coast (review M1(a), the plan-literal fix): the rate does NOT
    // decay in the component — sk.los_rate keeps the entry rate, bit for bit
    // — and the axis turns by rate * dt each update: the constant-rate coast.
    // The decay of guidance's authority over the coast lives in guidance's
    // read (guidance.cpp), covered by the end-to-end guidance case. Four
    // ticks per block: one seeker update per block. The cold target is in
    // view the whole time — it is not lockable, so it never re-acquires.
    const double dt =
        static_cast<double>(sim::divisor(sim::RateGroup::Systems)) * sim::kTickSeconds;
    double turned = 0.0;
    sim::Vec3 prev_axis = axis_entry;
    // The coast's direction (review m2): the axis keeps turning the way the
    // slew had it going — away from the boresight, toward `want` and past it
    // (0.06 -> 0.46 rad inside the window, under the 0.5 rad gimbal). A
    // reversed cross would turn it back toward the boresight: the angle would
    // fall on the first block.
    double prev_boresight = angle_between(axis_entry, w.site.ned.east);
    for (int i = 0; i < 20; ++i) {
        for (int j = 0; j < 4; ++j) {
            w.world->step();
        }
        const wp::MunitionSeeker& sk = w.seeker(id);
        CHECK(sk.state == wp::seeker_state::kMemory);
        CHECK(sk.los_rate == rate_entry);  // the entry rate, untouched (M1(a))
        const double turn = angle_between(prev_axis, sk.axis);
        CHECK(std::abs(turn - rate0 * dt) < 1e-9);  // the constant-rate coast
        const double from_boresight = angle_between(sk.axis, w.site.ned.east);
        CHECK(from_boresight > prev_boresight);  // the turn's direction holds
        turned += turn;
        prev_axis = sk.axis;
        prev_boresight = from_boresight;
    }
    CHECK(turned > 0.1);  // the axis kept turning (a hold-in-place mutant: 0)

    // Expiry: memory_time (0.4 s = 160 ticks) elapsed with no re-acquisition
    // — Off, terminal, the cause the entry recorded, the target cleared.
    const bool off =
        w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kOff; });
    CHECK(off);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSignal);  // held to the Off
    CHECK(!w.seeker(id).target.valid());
    CHECK(sim::norm(w.seeker(id).los - w.seeker(id).axis) < 1e-12);
    // The saved rate survives to the Off untouched: nothing decays the saved
    // value under M1(a) — the decay is guidance's read, not the component's.
    CHECK(w.seeker(id).los_rate == rate_entry);

    // Terminal: the target warms up again, still in view of the coasting
    // head — the Off seeker does not re-acquire (the W10 terminality holds
    // past the Memory expiry).
    sig.heat = 25.0;
    w.run(0.1);
    CHECK(w.seeker(id).state == wp::seeker_state::kOff);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSignal);

    // The gimbal clamp on the coast (review m2): a small-gimbal world — the
    // 0.1 rad cone around the body axis (east) stops the coast exactly on the
    // target direction (0.1 rad up), where the axis stays. The clamped axis
    // is the cone edge in the slew's plane, so it lands on `want` itself;
    // a reversed cross (the head coasting back below the boresight) or a
    // deleted clamp (the axis running past 0.1 rad from it) both miss it —
    // before this the golden was the only thing that would catch them.
    const Fixture f_g("sk_memory_gimbal",
                      seeker_edits({{"memory_time", "0.4"}, {"gimbal_limit", "0.1"}}));
    SeekWorld wg(*f_g.lib);
    const std::uint16_t type_g = type_of(*f_g.lib, "sk_memory_gimbal");
    const sim::Vec3 mun_g = wg.site.at(1000.0);
    const sim::Vec3 up_g = wg.site.ned.down * -1.0;
    const sim::Vec3 want_g =
        sim::normalized(wg.site.ned.east * std::cos(0.1) + up_g * std::sin(0.1));
    const sim::Entity t_g = wg.target(mun_g + want_g * 1000.0, want_g, 25.0);
    const sim::SimId id_g = wg.spawn(type_g, 1000.0, wg.site.ned.east, 300.0);
    wg.world->step();
    CHECK(wg.seeker(id_g).state == wp::seeker_state::kTrack);
    wg.run(0.02);  // two updates of slew: 0.06 rad up, mid-turn at the limit
    wd::Signature& sig_g = wg.world->ecs().get<wd::Signature>(t_g);
    sig_g.heat = 0.0;
    const bool memory_g = wg.step_until(
        [&](sim::Tick) { return wg.seeker(id_g).state == wp::seeker_state::kMemory; });
    CHECK(memory_g);
    // The coast turns up until the clamp bites (0.02 s in: 0.06 + 2.0 * 0.02
    // = 0.1 rad); 0.1 s later — well inside the 0.4 s memory — the axis sits
    // on the gimbal edge, on the `want` side, and stays there.
    wg.run(0.1);
    CHECK(wg.seeker(id_g).state == wp::seeker_state::kMemory);
    CHECK(angle_between(wg.seeker(id_g).axis, wg.site.ned.east) <= 0.1 + 1e-9);
    CHECK(angle_between(wg.seeker(id_g).axis, want_g) < 1e-12);  // the cone edge
    CHECK(sim::dot(wg.seeker(id_g).axis, up_g) > 0.0);           // up, not below the boresight
}

// 35. W10b P3, plan step 6: the re-acquisition. The held target lockable
// again in view returns the seeker to Track — but only inside the window
// from reacquire_time after the Memory entry to the Memory expiry (the
// plan's "Track again after reacquire_time", read as the head's recovery
// delay from the loss: a dwell from re-entry would need a re-entry
// timestamp the component does not carry, and adding one is a new
// MunitionSeeker field / kVersion bump, which this phase excludes). Only
// the held target re-acquires — Memory is a coast on the last track, not a
// search — and a reacquire_time longer than the memory_time means the Memory
// always expires first.
VIPER_TEST("seekers: the held target re-acquires after reacquire_time; another source does not") {
    const Fixture f("sk_reacq", seeker_edits({{"memory_time", "0.4"}, {"reacquire_time", "0.2"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_reacq");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);
    const sim::Vec3 up = w.site.ned.down * -1.0;

    // Acquire the target 0.1 rad off the boresight, then cool it while the
    // head is still slewing toward it: the coast carries the rate past the
    // target direction, so the re-acquisition has a real re-slew to make.
    const sim::Vec3 want = sim::normalized(w.site.ned.east * std::cos(0.1) + up * std::sin(0.1));
    const sim::Entity t = w.target(mun_ecef + want * 1000.0, want, 25.0);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    w.run(0.02);  // two updates of slew: mid-turn at the limit when it breaks
    wd::Signature& sig = w.world->ecs().get<wd::Signature>(t);
    sig.heat = 0.0;
    const bool memory = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kMemory &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(memory);

    // The target warms up again at once: inside the 0.2 s recovery delay the
    // seeker does not re-acquire — still Memory 0.1 s in, the target lockable
    // in view, and the coast has carried the head past the target direction.
    sig.heat = 25.0;
    w.run(0.1);
    CHECK(w.seeker(id).state == wp::seeker_state::kMemory);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSignal);  // still the loss's
    CHECK(angle_between(w.seeker(id).axis, want) > 0.05);       // the coast moved the head off

    // The gate opens at 0.2 s: the next update re-acquires — Track, the cause
    // cleared, the target the held one, the timer contract stamped — and the
    // head re-slews from where the coast left it back onto the target (the
    // re-acquired update falls through to the ordinary Track path).
    const bool back = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kTrack &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(back);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kNone);
    CHECK(w.seeker(id).target == w.world->ecs().sim_id(t));
    CHECK(angle_between(w.seeker(id).axis, want) > 0.05);  // still off at the re-acquisition
    // The constant-rate coast (M1(a)) carries the head further past the
    // target than the old decaying rate did — ~0.32 rad off at the re-
    // acquisition, so the re-slew at the 2.0 rad/s limit needs ~0.17 s;
    // 0.2 s leaves the head on the target with updates to spare (the window
    // adapts to the corrected model; the < 1e-9 assertion is unchanged).
    w.run(0.2);
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(angle_between(w.seeker(id).axis, want) < 1e-9);  // re-slewed onto the target

    // A different source does not re-acquire. Cool the held target again
    // (Memory), but first put a second target 0.7 rad off the boresight —
    // well outside the 0.5 rad cone around the head (0.1 rad up), so it is no
    // candidate at the loss. Then move it into view during the Memory and run
    // past the gate opening: the seeker coasts on the held track and expires
    // Off with the loss's cause, never taking the second source.
    const sim::Vec3 wide = sim::normalized(w.site.ned.east * std::cos(0.7) + up * std::sin(0.7));
    const sim::Entity t2 = w.target(mun_ecef + wide * 1000.0, wide, 25.0);
    // Re-fetched, not the reference from above: creating t2 may have moved
    // the ECS chunk storage (the Candidate comment: chunks move).
    wd::Signature& sig_cold = w.world->ecs().get<wd::Signature>(t);
    sig_cold.heat = 0.0;
    const bool memory2 = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kMemory &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(memory2);
    // Into view: on the head (the held target's direction), inside the cone.
    w.world->ecs().get<wd::Kinematics>(t2).ecef = mun_ecef + want * 1000.0;
    // 0.25 s: past the 0.2 s gate opening (0.2 s = 80 ticks) — a seeker that
    // re-acquired on any candidate would take t2 here; before the 0.4 s
    // expiry (160 ticks) it is still Memory.
    w.run(0.25);
    CHECK(w.seeker(id).state == wp::seeker_state::kMemory);
    CHECK(w.seeker(id).target == w.world->ecs().sim_id(t));  // still the held one
    const bool off2 =
        w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kOff; });
    CHECK(off2);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSignal);
    CHECK(!w.seeker(id).target.valid());  // cleared — not the second source

    // A reacquire_time longer than the memory_time: the gate never opens
    // before the expiry — a warm target in view is never re-acquired.
    const Fixture f2("sk_reacq_late",
                     seeker_edits({{"memory_time", "0.4"}, {"reacquire_time", "0.6"}}));
    SeekWorld w2(*f2.lib);
    const std::uint16_t type2 = type_of(*f2.lib, "sk_reacq_late");
    const sim::Vec3 mun2 = w2.site.at(1000.0);
    const sim::Entity t3 = w2.target(mun2 + w2.site.ned.east * 1000.0, w2.site.ned.east, 25.0);
    const sim::SimId id2 = w2.spawn(type2, 1000.0, w2.site.ned.east, 300.0);
    w2.world->step();
    CHECK(w2.seeker(id2).state == wp::seeker_state::kTrack);
    wd::Signature& sig2 = w2.world->ecs().get<wd::Signature>(t3);
    sig2.heat = 0.0;
    const bool memory3 = w2.step_until([&](sim::Tick tick) {
        return w2.seeker(id2).state == wp::seeker_state::kMemory &&
               w2.seeker(id2).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(memory3);
    sig2.heat = 25.0;  // warm and in view — the gate opens at 0.6 s, past the expiry
    const bool off3 =
        w2.step_until([&](sim::Tick) { return w2.seeker(id2).state == wp::seeker_state::kOff; });
    CHECK(off3);
    CHECK(w2.seeker(id2).loss_cause == wp::loss_cause::kSignal);
    CHECK(!w2.seeker(id2).target.valid());

    // The boundary: a target re-entering on the expiry tick beats the expiry
    // — the re-acquisition check runs first, the timer contract's sanctioned
    // winner (guidance.hpp), and what the plan's "target passes behind a ridge
    // for 1 s, re-acquires" acceptance row needs at memory_time 1. Warm the
    // target one update before the expiry: the update at the expiry tick
    // (0.4 s = 160 ticks) re-acquires instead of going Off.
    const Fixture f3("sk_reacq_edge",
                     seeker_edits({{"memory_time", "0.4"}, {"reacquire_time", "0"}}));
    SeekWorld w3(*f3.lib);
    const std::uint16_t type3 = type_of(*f3.lib, "sk_reacq_edge");
    const sim::Vec3 mun3 = w3.site.at(1000.0);
    const sim::Entity t4 = w3.target(mun3 + w3.site.ned.east * 1000.0, w3.site.ned.east, 25.0);
    const sim::SimId id3 = w3.spawn(type3, 1000.0, w3.site.ned.east, 300.0);
    w3.world->step();
    CHECK(w3.seeker(id3).state == wp::seeker_state::kTrack);
    wd::Signature& sig3 = w3.world->ecs().get<wd::Signature>(t4);
    sig3.heat = 0.0;
    const bool memory4 = w3.step_until([&](sim::Tick tick) {
        return w3.seeker(id3).state == wp::seeker_state::kMemory &&
               w3.seeker(id3).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(memory4);
    // 0.39 s in (156 ticks): still Memory, the target cold. Warm it — the
    // next update is the expiry tick itself.
    w3.run(0.39);
    CHECK(w3.seeker(id3).state == wp::seeker_state::kMemory);
    sig3.heat = 25.0;
    const bool edge = w3.step_until([&](sim::Tick tick) {
        return w3.seeker(id3).state == wp::seeker_state::kTrack &&
               w3.seeker(id3).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(edge);  // an expiry-first order would sit at Off here
    CHECK(w3.seeker(id3).loss_cause == wp::loss_cause::kNone);
}

// 36. W10b P3, plan step 5: the los_rate first-order filter. With track_tau
// the reported rate lags the axis's actual change: the exact discrete lag
// y += (x - y) * (1 - exp(-dt / tau)), the filter state the previously
// written los_rate (zero at the Search -> Track entry — hold_search writes
// it). A step of raw rate (the head slewing at the limit toward a target
// 0.3 rad off): the first update reports alpha of the step, the rate rises
// geometrically toward it and stays below it. track_tau 0 is passthrough —
// the raw change (tests 8 and 9 run the raw behaviour on test_round's tau 0).
VIPER_TEST("seekers: track_tau filters the los_rate with a first-order lag") {
    const Fixture f("sk_tau", seeker_edits({{"track_tau", "0.5"}, {"track_rate_limit", "1.0"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_tau");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // The target 0.3 rad off the boresight: the head slews at the 1.0 rad/s
    // limit — the raw rate is the full step, 1.0 rad/s, for the 30 updates
    // the slew takes.
    const sim::Vec3 up = w.site.ned.down * -1.0;
    const sim::Vec3 want = sim::normalized(w.site.ned.east * std::cos(0.3) + up * std::sin(0.3));
    w.target(mun_ecef + want * 1000.0, want, 25.0);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);

    const double dt =
        static_cast<double>(sim::divisor(sim::RateGroup::Systems)) * sim::kTickSeconds;
    const double alpha = 1.0 - core::dm::exp(-dt / 0.5);

    // The first update: Search -> Track, the filter ramping from the last
    // Search value (zero): the reported rate is alpha of the raw step, not
    // the step.
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(std::abs(sim::norm(w.seeker(id).los_rate) - alpha) < 1e-9);

    // The convergence: each update closes alpha of the remaining gap, so the
    // rate rises geometrically toward the raw step and stays below it. The
    // 29 updates run while the raw step holds (the slew has 0.01 rad left).
    double predicted = alpha;
    for (int i = 0; i < 29; ++i) {
        for (int j = 0; j < 4; ++j) {
            w.world->step();
        }
        predicted += (1.0 - predicted) * alpha;
        const double rate = sim::norm(w.seeker(id).los_rate);
        CHECK(std::abs(rate - predicted) < 1e-9);
        CHECK(rate < 1.0);  // the lag never overshoots the step
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    }
    CHECK(sim::norm(w.seeker(id).los_rate) > 0.4);  // 1 - exp(-0.58) ≈ 0.44 after 0.3 s

    // track_tau 0: passthrough (the W10 door) — the reported rate is the raw
    // geometric change, BIT for bit (review nit). Checked on the second
    // update, where the filter state (prev = the first update's output) is
    // nonzero: a filter actually applied at tau 0 would blend that value in
    // (prev + (raw - prev) * alpha), and with prev ~= raw ~= 1.0 here the
    // magnitude would stay ~1.0 — only bit equality against the raw rate
    // catches it. The raw rate is recomputed with the seeker's own output
    // expression (step_one, plan step 5), same operations, same order.
    const Fixture f0("sk_tau0", seeker_edits({{"track_rate_limit", "1.0"}}));
    SeekWorld w0(*f0.lib);
    const std::uint16_t type0 = type_of(*f0.lib, "sk_tau0");
    const sim::Vec3 mun0 = w0.site.at(1000.0);
    const sim::Vec3 want0 =
        sim::normalized(w0.site.ned.east * std::cos(0.3) + (-w0.site.ned.down) * std::sin(0.3));
    w0.target(mun0 + want0 * 1000.0, want0, 25.0);
    const sim::SimId id0 = w0.spawn(type0, 1000.0, w0.site.ned.east, 300.0);
    const double dt0 =
        static_cast<double>(sim::divisor(sim::RateGroup::Systems)) * sim::kTickSeconds;
    w0.world->step();  // update 1: Search -> Track
    CHECK(w0.seeker(id0).state == wp::seeker_state::kTrack);
    const sim::Vec3 axis1 = w0.seeker(id0).axis;
    for (int j = 0; j < 4; ++j) {
        w0.world->step();  // update 2
    }
    // The seeker's head for update 2: the held axis, renormalised the way
    // step_one does when it is not exactly unit.
    sim::Vec3 head0 = axis1;
    const double hn0 = sim::norm(head0);
    if (hn0 != 1.0) {
        head0 = head0 * (1.0 / hn0);
    }
    const sim::Vec3 axis2 = w0.seeker(id0).axis;
    double ac0 = sim::dot(head0, axis2);
    ac0 = ac0 < -1.0 ? -1.0 : (ac0 > 1.0 ? 1.0 : ac0);
    const double angle0 = core::dm::acos(ac0);
    const sim::Vec3 n0 = sim::cross(head0, axis2);
    const double nn0 = sim::norm(n0);
    const sim::Vec3 raw0 = n0 * (angle0 / (dt0 * nn0));
    CHECK(w0.seeker(id0).los_rate == raw0);  // bit equality: passthrough
    CHECK(std::abs(sim::norm(w0.seeker(id0).los_rate) - 1.0) < 1e-12);
}

// 37. W10b P3, plan step 7: the head run time. After run_time seconds of
// flight the seeker head is spent — Off, terminal, however it got there, the
// loss cause untouched (spend is not a loss: the target may still be right
// there). run_time 0 is unlimited (the W10 door — every test above runs on
// it). The age is the dynamics'; a frozen world never advances it, so the
// test sets it by hand (the live path is the dynamics' step_body).
VIPER_TEST("seekers: the head is spent Off after run_time, the cause untouched") {
    const Fixture f("sk_run", seeker_edits({{"run_time", "0.5"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_run");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);

    // A: a round in Track, the age past the run time: spent Off at the next
    // update — the timer contract stamped, the target cleared, the cause
    // kNone (it never lost the track), and terminal.
    const sim::Entity t = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    wp::MunitionBody& mb = w.world->ecs().get<wp::MunitionBody>(w.entity(id));
    mb.s.age = 0.6;  // past the 0.5 s run time
    const bool spent = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kOff &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(spent);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kNone);  // spend is not a loss
    CHECK(!w.seeker(id).target.valid());
    w.run(0.1);  // terminal: the hot target in view does not re-acquire
    CHECK(w.seeker(id).state == wp::seeker_state::kOff);

    // B: the spend from a Memory keeps the loss cause the entry recorded —
    // the round lost the track AND the head ran out; the last cause is the
    // true one for the end of the flight.
    const sim::SimId id2 = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    wp::MunitionSeeker& sk2 = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id2));
    sk2.state = wp::seeker_state::kMemory;
    sk2.target = w.world->ecs().sim_id(t);
    sk2.loss_cause = wp::loss_cause::kMasked;  // the loss the Memory carries
    sk2.state_since_tick = static_cast<std::uint32_t>(w.world->tick());
    wp::MunitionBody& mb2 = w.world->ecs().get<wp::MunitionBody>(w.entity(id2));
    mb2.s.age = 0.6;
    const bool spent2 =
        w.step_until([&](sim::Tick) { return w.seeker(id2).state == wp::seeker_state::kOff; });
    CHECK(spent2);
    CHECK(w.seeker(id2).loss_cause == wp::loss_cause::kMasked);  // kept, not cleared
    CHECK(!w.seeker(id2).target.valid());

    // C: the spend from a Search mid-dwell clears the dwell with the state.
    const sim::SimId id3 = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    wp::MunitionSeeker& sk3 = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id3));
    sk3.dwell_target = w.world->ecs().sim_id(t);
    sk3.dwell_since_tick = static_cast<std::uint32_t>(w.world->tick());
    w.world->ecs().get<wp::MunitionBody>(w.entity(id3)).s.age = 0.6;
    const bool spent3 =
        w.step_until([&](sim::Tick) { return w.seeker(id3).state == wp::seeker_state::kOff; });
    CHECK(spent3);
    CHECK(!w.seeker(id3).dwell_target.valid());
    CHECK(w.seeker(id3).dwell_since_tick == 0);
}

// 38. W10b P3 review M2: the track noise rides on the track_tau filter's
// INPUT, so the filter attenuates the noise instead of amplifying it. No test
// before this one ran both parameters non-zero. Two same-seed worlds, the
// target on the boresight (no head rotation — whatever is reported is the
// noise): world B runs track_tau 0 and reports the filter's input x (the raw
// change, zero here, plus this update's draw); world A runs track_tau 0.5 and
// must report exactly the attenuating filter y_n = y_{n-1} + alpha * (x_n -
// y_{n-1}) on that input, alpha = 1 - exp(-dt / tau). The P3 draft had the
// noise AFTER the filter — an AR(1) driven by the full noise, stationary std
// sigma / sqrt(alpha * (2 - alpha)) ≈ 5 sigma for this alpha, i.e. more
// filtering meant more noise; that mutant fails the recursion on the first
// update (it reports x_0 where the filter reports alpha * x_0). The tail RMS
// pins the attenuation itself: the filtered noise settles at ≈ 0.058 sigma
// here (sigma * sqrt(alpha / (3 * (2 - alpha))), the 2-D noise's E[|n|^2] =
// sigma^2 / 3), the amplified process would sit at ≈ 2.9 sigma — the bounds
// 0.01 sigma .. 0.5 sigma separate them by an order of magnitude each way.
// The draw count and stream order are unchanged (one helper call per update,
// two draws while track_noise > 0): world B's stream proves it — its x is the
// same draw sequence world A's filter consumes.
VIPER_TEST("seekers: the track noise rides on the track_tau filter's input (M2)") {
    const Fixture f("sk_tau_noise", seeker_edits({{"track_tau", "0.5"}, {"track_noise", "0.002"}}));
    const std::uint16_t type = type_of(*f.lib, "sk_tau_noise");
    // The passthrough reference: same world, track_tau 0 — the W10 door.
    const Fixture f0("sk_tau_noise0", seeker_edits({{"track_noise", "0.002"}}));
    const std::uint16_t type0 = type_of(*f0.lib, "sk_tau_noise0");

    SeekWorld wa(*f.lib, false, 21);
    SeekWorld wb(*f0.lib, false, 21);
    const sim::Vec3 mun_a = wa.site.at(1000.0);
    wa.target(mun_a + wa.site.ned.east * 1000.0, wa.site.ned.east, 25.0);
    const sim::Vec3 mun_b = wb.site.at(1000.0);
    wb.target(mun_b + wb.site.ned.east * 1000.0, wb.site.ned.east, 25.0);
    const sim::SimId ida = wa.spawn(type, 1000.0, wa.site.ned.east, 300.0);
    const sim::SimId idb = wb.spawn(type0, 1000.0, wb.site.ned.east, 300.0);

    // Acquire in both (the target is on the boresight: no head rotation, the
    // raw change is zero, and the reported rate is the noise alone).
    wa.world->step();
    wb.world->step();
    CHECK(wa.seeker(ida).state == wp::seeker_state::kTrack);
    CHECK(wb.seeker(idb).state == wp::seeker_state::kTrack);

    const double dt =
        static_cast<double>(sim::divisor(sim::RateGroup::Systems)) * sim::kTickSeconds;
    const double alpha = 1.0 - core::dm::exp(-dt / 0.5);
    const double sigma = 0.002;

    // The acquisition update ran the filter once, from the zero Search state:
    // y = alpha * x. It is the first sample of the recursion, pinned here so
    // the loop below starts from the real filter state.
    const sim::Vec3 x_acq = wb.seeker(idb).los_rate;
    const sim::Vec3 y_acq = wa.seeker(ida).los_rate;
    CHECK(sim::norm(y_acq - x_acq * alpha) < 1e-15);
    sim::Vec3 y_prev = y_acq;
    double sum_sq = 0.0;
    int tail = 0;
    for (int i = 0; i < 600; ++i) {
        // Four ticks per block: exactly one seeker update per world.
        for (int j = 0; j < 4; ++j) {
            wa.world->step();
            wb.world->step();
        }
        CHECK(wa.seeker(ida).state == wp::seeker_state::kTrack);
        CHECK(wb.seeker(idb).state == wp::seeker_state::kTrack);
        // World B (tau 0, passthrough): the filter's input — the raw change
        // (zero) plus this update's draw.
        const sim::Vec3 x = wb.seeker(idb).los_rate;
        CHECK(sim::norm(x) <= sigma * (1.0 + 1e-9));  // bounded, scale 1x
        // World A (tau 0.5): the attenuating filter on that input. Bitwise
        // in practice — the same operations on the same operands (the draws
        // are the same stream sequence); the 1e-15 only absorbs the test's
        // own re-association, and every structural mutant (noise after the
        // filter, no filter, no noise, a different alpha) misses it by many
        // orders of magnitude.
        const sim::Vec3 y = wa.seeker(ida).los_rate;
        const sim::Vec3 y_test = y_prev + (x - y_prev) * alpha;
        CHECK(sim::norm(y - y_test) < 1e-15);
        y_prev = y;
        // The tail RMS: past the variance settling (≈ 1/alpha updates), the
        // filtered noise sits at ≈ 0.058 sigma; the bounds separate the
        // attenuated (0.058 sigma) from the amplified (2.9 sigma) process.
        if (i >= 300) {
            sum_sq += sim::norm(y) * sim::norm(y);
            ++tail;
        }
    }
    const double rms = std::sqrt(sum_sq / static_cast<double>(tail));
    CHECK(rms > 0.01 * sigma);
    CHECK(rms < 0.5 * sigma);
}

// 39. W10b P3 review m3: the seeker Memory and the guidance coordination end
// to end — the case test 15 does not cover (test 15 runs memory_time 0: its
// loss goes straight to Off and never passes through Memory). dynamics=true:
// guidance stays Terminal while the seeker coasts in Memory — the law runs on
// the held track with the M1(a) decay on the read, so the command magnitude
// falls update by update (the seeker holds the rate constant; without the
// decay in the read the command would sit at the entry value) — turns
// Ballistic on the seeker's expiry tick, and counts the self-destruct from
// there (the Off entry, the same tick).
VIPER_TEST("seekers: the Memory coast holds guidance Terminal, ballistic on the expiry tick") {
    const Fixture f("sk_mem_guid",
                    seeker_edits({{"memory_time", "0.4"}, {"self_destruct_after_loss", "0.5"}}));
    SeekWorld w(*f.lib, /*dynamics=*/true);
    const std::uint16_t type = type_of(*f.lib, "sk_mem_guid");
    const sim::Vec3 mun_ecef = w.site.at(1000.0);
    const sim::Vec3 up = w.site.ned.down * -1.0;
    const sim::Vec3 want = sim::normalized(w.site.ned.east * std::cos(0.1) + up * std::sin(0.1));
    const sim::Entity t = w.target(mun_ecef + want * 1000.0, want, 25.0);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kTerminal);
    w.run(0.02);  // mid-turn at the rate limit when the lock breaks

    // Cool the target: the seeker enters Memory; guidance keeps the round
    // Terminal on the held track (the law runs on a Memory track).
    wd::Signature& sig = w.world->ecs().get<wd::Signature>(t);
    sig.heat = 0.0;
    sim::Tick entry_tick = 0;
    const bool memory = w.step_until([&](sim::Tick tick) {
        const bool m = w.seeker(id).state == wp::seeker_state::kMemory;
        if (m) {
            entry_tick = tick;
        }
        return m;
    });
    CHECK(memory);
    CHECK(w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kTerminal);

    // Through the coast: Terminal throughout, and the command magnitude
    // strictly falling update by update — the M1(a) decay on guidance's read
    // (e^-3 over the memory: ~7 % per 0.01 s update here, far above the
    // drag's drift on the own speed the command is proportional to). One
    // seeker update per block; 38 blocks stop 8 ticks short of the expiry.
    double prev_cmd = sim::norm(w.get<wp::MunitionGuidance>(id).accel_command);
    CHECK(prev_cmd > 0.0);
    for (int i = 0; i < 38; ++i) {
        for (int j = 0; j < 4; ++j) {
            w.world->step();
        }
        CHECK(w.seeker(id).state == wp::seeker_state::kMemory);
        CHECK(w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kTerminal);
        const double cmd = sim::norm(w.get<wp::MunitionGuidance>(id).accel_command);
        CHECK(cmd < prev_cmd);
        prev_cmd = cmd;
    }

    // The expiry tick (0.4 s = 160 ticks): the seeker goes Off and guidance
    // turns Ballistic on the same tick (Systems before Physics — the two
    // agree on the expiry tick), the command zero, and the self-destruct
    // counts from there.
    sim::Tick ballistic_tick = 0;
    const bool ballistic = w.step_until([&](sim::Tick tick) {
        const bool b = w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kBallistic;
        if (b) {
            ballistic_tick = tick;
        }
        return b;
    });
    CHECK(ballistic);
    CHECK(ballistic_tick == entry_tick + static_cast<sim::Tick>(160));
    CHECK(sim::norm(w.get<wp::MunitionGuidance>(id).accel_command) == 0.0);

    // LostTarget 0.5 s (200 ticks) from the Off entry — the same tick as the
    // ballistic entry, not the original loss.
    w.run(0.55);
    CHECK(w.body(id).phase == wp::phase::kDead);
    CHECK(w.body(id).end_reason == wp::end_reason::kLostTarget);
    const std::uint32_t off_tick = w.seeker(id).state_since_tick;
    CHECK(off_tick == static_cast<std::uint32_t>(entry_tick + static_cast<sim::Tick>(160)));
    CHECK(w.body(id).dead_tick >= static_cast<std::uint64_t>(off_tick) + 200);
}

// --- W10b P5: the Search dwell (docs/plans/W10b-infrared-seeker-full.md,
// seeker-update step 2: "In `Search`: the strongest candidate above threshold;
// it must stay strongest for `lock_time` to enter `Track`") -----------------
//
// The dwell holds on the candidate's identity in MunitionSeeker's dwell fields
// (W10b P5): the streak starts when a candidate first becomes the strongest,
// restarts when a different source takes the slot, and breaks when no
// candidate is lockable at all. lock_time 0 is the W10 door — test 2 above
// (the immediate acquisition, on the default lock_time 0) pins that the dwell
// changes nothing when the data says so.

// 40. W10b P5: the candidate that holds. lock_time 0.2 s (80 base ticks, 20
// seeker updates): the first update that sees the candidate starts the streak
// and stays in Search; 0.15 s in it is still Search; the streak completes at
// 0.2 s and the seeker enters Track with the timer contract stamped.
VIPER_TEST("seekers: the strongest candidate dwells for lock_time before entering Track") {
    const Fixture f("sk_dwell", seeker_edits({{"lock_time", "0.2"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_dwell");

    // Spawn with nothing in view and advance past the spawn tick, as the
    // acquisition test does: the transition cannot pass on the spawn's stamp.
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.run(0.02);  // 8 ticks, two seeker updates: still Search
    const sim::Vec3 mun_ecef = w.site.at(1000.0);
    const sim::Entity t = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId tid = w.world->ecs().sim_id(t);

    // The first update that sees the candidate (tick 8) starts the streak:
    // Search, not Track — the W10 immediate lock would have locked here. The
    // streak holds the candidate (the dwell fields are the mechanism; the
    // observable contract is the state and the timer below).
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    CHECK(w.seeker(id).dwell_target == tid);
    CHECK(!w.seeker(id).target.valid());  // nothing is a track yet

    // 0.15 s in (60 of the 80 ticks the dwell needs): still Search.
    w.run(0.15);
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);

    // The streak holds to 0.2 s from its start: Track, the timer contract
    // stamped on the transition tick, the target the held candidate.
    const bool tracked = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kTrack &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(tracked);
    CHECK(w.seeker(id).state_since_tick == 88U);  // streak from tick 8, plus 80
    CHECK(w.seeker(id).target == tid);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kNone);
}

// 41. W10b P5: the reset. A second, stronger source takes the strongest slot:
// the first source's streak is gone, and the new source's own 0.2 s starts
// from when it took over. The check lands in the window where a seeker without
// the reset would have entered Track on the first source's ageing streak (tick
// 88) while the reset streak cannot complete before tick 92.
VIPER_TEST("seekers: a different strongest source resets the dwell") {
    const Fixture f("sk_dwell_reset", seeker_edits({{"lock_time", "0.2"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_dwell_reset");

    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.run(0.02);  // past the spawn tick
    const sim::Vec3 mun_ecef = w.site.at(1000.0);
    // A: 1000 m dead ahead, tail aspect. The step at tick 8 starts its streak.
    const sim::Entity a = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    CHECK(w.seeker(id).dwell_target == w.world->ecs().sim_id(a));  // the streak holds A

    // B: 400 m dead ahead at heat 200 — fifty times A's signal, the strongest
    // source from the update at tick 12 on. The streak restarts on B there;
    // A's streak (from tick 8) is gone.
    const sim::Entity b = w.target(mun_ecef + w.site.ned.east * 400.0, w.site.ned.east, 200.0);
    w.run(0.02);                                                   // the updates at 12 and 16
    CHECK(w.seeker(id).dwell_target == w.world->ecs().sim_id(b));  // the reset landed
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);

    // A's streak would have completed at tick 88; B's (from tick 12) at tick
    // 92. At tick 89 the seeker must still be in Search: without the reset it
    // would have locked at 88, on the streak A built before B arrived.
    w.run(0.18);  // updates at 20..88
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);

    // The reset streak completes at tick 92: Track on B — the strongest — with
    // the timer contract stamped.
    const bool tracked = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kTrack &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(tracked);
    CHECK(w.seeker(id).state_since_tick == 92U);  // B's streak from tick 12, plus 80
    CHECK(w.seeker(id).target == w.world->ecs().sim_id(b));
}

// 42. W10b P5: the streak breaks when no candidate is lockable. A cools away
// mid-dwell (the !found Search update clears the dwell fields), warms up
// again: the streak restarts from the warm-up, not from the first sighting.
// The check lands well past where the first sighting's streak would have
// completed (tick 88) — a seeker that kept the broken streak would have
// locked there instead.
VIPER_TEST("seekers: a candidate that leaves view breaks the dwell; it restarts on return") {
    const Fixture f("sk_dwell_break", seeker_edits({{"lock_time", "0.2"}}));
    SeekWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "sk_dwell_break");

    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.run(0.02);  // past the spawn tick
    const sim::Vec3 mun_ecef = w.site.at(1000.0);
    const sim::Entity t = w.target(mun_ecef + w.site.ned.east * 1000.0, w.site.ned.east, 25.0);
    const sim::SimId tid = w.world->ecs().sim_id(t);
    w.world->step();  // tick 8: the streak on the target starts
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);

    // 0.15 s in: still Search (the streak would complete at tick 88).
    w.run(0.15);
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);

    // The target cools away: two updates see no candidate, the dwell breaks.
    wd::Signature& sig = w.world->ecs().get<wd::Signature>(t);
    sig.heat = 0.0;
    w.run(0.02);  // updates at 72 and 76: no candidate
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    CHECK(!w.seeker(id).dwell_target.valid());  // the streak broke

    // It warms up again: the streak restarts at the first update that sees it
    // (tick 80). 0.15 s later the new streak is only 0.14 s old — still
    // Search; a seeker on the old streak would have locked at tick 88.
    sig.heat = 25.0;
    w.run(0.15);
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);

    // The restarted streak completes 0.2 s from the restart: Track.
    const bool tracked = w.step_until([&](sim::Tick tick) {
        return w.seeker(id).state == wp::seeker_state::kTrack &&
               w.seeker(id).state_since_tick == static_cast<std::uint32_t>(tick);
    });
    CHECK(tracked);
    CHECK(w.seeker(id).state_since_tick == 160U);  // restart at tick 80, plus 80
    CHECK(w.seeker(id).target == tid);
}

// --- W10 P2: the acceptance scenarios (docs/plans/W10-infrared-seeker.md,
// "Acceptance") -------------------------------------------------------------
//
// Each case flies the tuned KESTREL — the shipped data through the loader
// into the real seeker system, guidance and the munition dynamics — against
// an analytic target, the same shape as the W09 scenario file: the harness
// plays the target (the systems see only the entities). Since W11 the live
// weapons.fuze plays the fuze: SeekWorld builds it after the dynamics, as the
// Session does, and the outcome must AGREE across 16 world seeds (the track
// noise perturbs the trajectory but must not decide a marginal outcome).
//
// "Hit" is the plan's W11 criterion — "`Health.dead` or a stated minimum
// damage": the target took damage, its Health fell. The stated minimum is
// any positive amount. At the shipped scale that is all a proximity hit can
// be: a kestrel burst goes off inside the 8 m trigger radius with falloff
// 1 - d/12 m, so it takes at least 1/3 of the drone's Health 1, and with
// damage_at_centre 1 never all of it (report 122's Ruling 5 — a W18 tuning
// matter, not to be balanced here). Health.dead is therefore recorded but
// not the criterion; a miss is both no damage and a closest approach above
// the trigger radius — the round never came close enough for the fuze to act
// (the old distance stand-in's margin, kept as the geometry it measured).

namespace {

// The scenario target: a Kinematics entity the scenario steps analytically —
// straight at v0, optionally a coordinated level turn (exact circular motion,
// Rodrigues about the local vertical), optionally a descent to a floor. The
// turn axis is the local vertical in NED-component space, (0, 0, ±1): the W09
// scenario harness rotates about site.ned.down, an ECEF vector mixed into
// NED-component arithmetic (report 116 notes it); this file does not inherit
// that. Positions/velocities are NED components (east, north, up) relative
// to the site at launch height.
struct ScenarioTarget {
    Site site;
    double height = 3000.0;
    sim::Vec3 p0{};
    sim::Vec3 v0{};
    double turn_at = -1.0;
    double turn_g = 0.0;
    double turn_for = -1.0;
    int turn_dir = 1;
    double descend_at = -1.0;
    double descend_v = 0.0;
    double descend_floor = -1e18;  // NED-up floor for the descent

    void state_at(double t, sim::Vec3& pos, sim::Vec3& vel) const {
        if (turn_at < 0.0 || t <= turn_at) {
            pos = p0 + v0 * t;
            vel = v0;
        } else {
            const double speed = sim::norm(v0);
            const sim::Vec3 d1 = v0 * (1.0 / speed);
            const sim::Vec3 p1 = p0 + v0 * turn_at;
            const double omega = turn_g * fm::kG0 / speed;
            const sim::Vec3 axis{0.0, 0.0, static_cast<double>(turn_dir)};
            const double radius = speed / omega;
            const sim::Vec3 r0 = sim::cross(d1, axis) * radius;
            const sim::Vec3 c = p1 - r0;
            const auto rot = [&](const sim::Vec3& u, double th) {
                const double ct = core::dm::cos(th);
                const double st = core::dm::sin(th);
                return u * ct + sim::cross(axis, u) * st + axis * (sim::dot(axis, u) * (1.0 - ct));
            };
            if (turn_for < 0.0 || t <= turn_at + turn_for) {
                const double th = omega * (t - turn_at);
                pos = c + rot(r0, th);
                vel = rot(d1, th) * speed;
            } else {
                const double th_end = omega * turn_for;
                const sim::Vec3 p_end = c + rot(r0, th_end);
                const sim::Vec3 d_end = rot(d1, th_end);
                pos = p_end + d_end * speed * (t - turn_at - turn_for);
                vel = d_end * speed;
            }
        }
        if (descend_at >= 0.0 && t > descend_at) {
            // Down in NED-component space is -z; the drop stops at the floor,
            // and the target is parked there with no vertical velocity.
            const double room = std::max(p0.z - descend_floor, 0.0);
            const double drop = std::min(descend_v * (t - descend_at), room);
            pos = pos + sim::Vec3{0.0, 0.0, -drop};
            if (drop < room) {
                vel = vel + sim::Vec3{0.0, 0.0, -descend_v};
            }
        }
    }

    void ecef_at(double t, sim::Vec3& ecef, sim::Vec3& velocity) const {
        sim::Vec3 p, v;
        state_at(t, p, v);
        const sim::Vec3 up = site.ned.down * -1.0;
        ecef = site.at(height) + site.ned.east * p.x + site.ned.north * p.y + up * p.z;
        velocity = site.ned.east * v.x + site.ned.north * v.y + up * v.z;
    }
};

struct ScenarioConfig {
    double range = 1500.0;          // m, launch point to the intended drone, due east
    double launch_height = 3000.0;  // m
    double launch_speed = 275.0;    // m/s, the jet's speed (rail launch, eject 0)
    double target_speed = 0.0;      // m/s along +east (negative: head-on)
    double target_heat = 25.0;      // W/m2sr, the intended drone's signature
    bool nose_aspect = false;       // false: the drone shows its tail
    bool rail_locked = false;       // launch in Track on the drone (the rail
                                    // seeker's inherited lock, W10b P4), the
                                    // slaved axis on it at the launch signal
    double turn_at = -1.0;          // s: the break turn starts (-1: never)
    double turn_g = 0.0;
    double turn_for = -1.0;  // s: the turn's duration (-1: sustained)
    int turn_dir = 1;
    double descend_at = -1.0;      // s: the descent starts (-1: never)
    double descend_v = 0.0;        // m/s down
    double descend_floor = -1e18;  // m, NED-up floor for the descent
    bool ridge = false;            // the 800 m ridge 2000 m east (case 7)
    double drone_north = 0.0;      // m, the intended drone's north offset
    double drone2_range = -1.0;    // m: a second drone (> 0: place it)
    double drone2_north = 0.0;     // m
    double drone2_heat = 0.0;      // W/m2sr of the second drone
    double launch_aoa = 0.0;       // rad: the velocity axis points this far south of the
                                   // nose (the body axis stays east), the trimmed
                                   // launch angle of attack
    double max_s = 60.0;
    std::uint64_t seed = 21;
};

struct ScenarioResult {
    bool hit = false;     // the target took damage: its Health fell (the W11 criterion)
    bool dead = false;    // the target's Health is dead (not the criterion at this scale; Ruling 5)
    double damage = 0.0;  // Health taken from the intended drone, m HP (>= 0)
    double damage2 = 0.0;              // Health taken from the second drone (case 8)
    double closest = 1e18;             // m, the minimum round-target distance (diagnostic)
    double closest_at = -1.0;          // s, when it happened
    std::uint8_t end_reason = 0;       // MunitionBody::end_reason at death
    bool ended = false;                // the flight ended within the cap
    double end_time = -1.0;            // s, the death time
    std::uint8_t end_loss_cause = 0;   // MunitionSeeker::loss_cause at death
    int lock_tick = -1;                // first tick in Track (-1: never)
    double lock_range = -1.0;          // m, the range at the lock
    double min_signal_tracked = 1e18;  // the weakest signal while tracking
    bool tracked_second = false;       // the seeker tracked the second drone
    // The reason-engine inputs (tests/weapons/reason_engine.hpp): the most
    // positive closing rate over the flight, the round's speed at the closest
    // approach, the munition's saturated-g count and whether a GroundImpact
    // event names this round. The unit acceptance rows derive their accepted
    // reason through the same engine the verdicts use.
    double best_closing = 0.0;  // m/s, <= 0: never closed
    double ca_speed = 0.0;      // m/s, the round's speed at the closest approach
    std::uint32_t saturated_g_ticks = 0;
    bool ground_impact = false;
    bool saw_memory = false;   // the seeker entered Memory at some tick (it lost
                               // the lock and held it coasting — the re-acquire
                               // rows read this to tell a held lock from a lost
                               // one that came back)
    bool was_track = false;    // the seeker has been in Track at some tick
    int first_loss_tick = -1;  // the first tick it left a held Track for Memory
                               // or Off (-1: the lock was never lost). The
                               // cone-edge shot reads it to pin that an
                               // inherited lock is not broken on the first
                               // in-flight updates.
};

// Fly one scenario. The target is driven analytically (the harness plays the
// target; the systems see only the entities) and the live fuze plays the fuze
// (SeekWorld builds it). The round is
// launched from the site at `launch_height` on the jet's velocity — the body
// axis is the velocity direction from the first update (rail launch,
// eject_speed 0), the W-B flight-path boresight.
ScenarioResult fly_scenario(const wp::WeaponLibrary& lib, std::uint16_t type,
                            const ScenarioConfig& c) {
    RidgeGround ridge;
    SeekWorld w(lib, true, c.seed, c.ridge ? &ridge : nullptr, true);
    if (c.ridge) {
        ridge.base = w.site.at(0.0) + w.site.ned.east * 2000.0;
        ridge.normal = w.site.ned.east;
        ridge.ridge_height = 800.0;
    }
    ScenarioTarget tgt;
    tgt.height = c.launch_height;
    tgt.p0 = {c.range, c.drone_north, 0.0};
    tgt.v0 = {c.target_speed, 0.0, 0.0};
    tgt.turn_at = c.turn_at;
    tgt.turn_g = c.turn_g;
    tgt.turn_for = c.turn_for;
    tgt.turn_dir = c.turn_dir;
    tgt.descend_at = c.descend_at;
    tgt.descend_v = c.descend_v;
    tgt.descend_floor = c.descend_floor;

    // The aspect: nose_aspect puts the drone's nose at the seeker (the weak
    // 0.2 blend), the default shows the tail (the strong 1.0 blend).
    const sim::Vec3 nose = c.nose_aspect ? w.site.ned.east * -1.0 : w.site.ned.east;
    sim::Vec3 te, tv;
    tgt.ecef_at(0.0, te, tv);
    const sim::Entity t1 = w.target(te, nose, c.target_heat);
    const sim::SimId t1_id = w.world->ecs().sim_id(t1);
    sim::SimId t2_id{};
    if (c.drone2_heat > 0.0) {
        const sim::Vec3 e2 = w.site.at(c.launch_height) + w.site.ned.east * c.drone2_range +
                             w.site.ned.north * c.drone2_north;
        const sim::Entity t2 = w.target(e2, nose, c.drone2_heat);
        t2_id = w.world->ecs().sim_id(t2);
    }

    // The rail-inherited lock (W10b P4): the round launches in Track on the
    // drone with the slaved axis on it and the launch signal, exactly as
    // spawn_munition does at a real release. The axis is the launch point to
    // the drone; the signal is the drone's at that geometry; the threshold the
    // rail's seeker held is the plain sensitivity (open sky behind the drone
    // in these rows).
    bool rail_locked = c.rail_locked;
    sim::Vec3 rail_axis{};
    double rail_signal = 0.0;
    double rail_threshold = 0.0;
    if (rail_locked) {
        const sim::Vec3 mun_e = w.site.at(c.launch_height);
        rail_axis = sim::normalized(te - mun_e);
        wd::Kinematics sensor_kin{};
        sensor_kin.ecef = mun_e;
        const wd::Kinematics& tk0 = w.world->ecs().get<wd::Kinematics>(t1);
        const wd::Signature& sg0 = w.world->ecs().get<wd::Signature>(t1);
        rail_signal = sensors::ir_signal(w.env, lib[type].seeker.ir, sensor_kin, tk0, sg0);
        rail_threshold = lib[type].seeker.ir.sensitivity;
    }
    const sim::SimId id = w.spawn(
        type, c.launch_height, w.site.ned.east, c.launch_speed, t1_id, sim::SimId{77}, rail_locked,
        rail_axis, rail_signal, rail_threshold,
        w.site.ned.east * std::cos(c.launch_aoa) - w.site.ned.north * std::sin(c.launch_aoa));
    ScenarioResult out;
    const sim::Tick end = static_cast<sim::Tick>(c.max_s * sim::kBaseRateHz);
    // The closing figure the reason engine reads (the runner's Track walk,
    // per-tick here): the most positive closing rate and the round's speed at
    // the closest approach.
    while (w.world->tick() < end) {
        const double tcur = static_cast<double>(w.world->tick()) * sim::kTickSeconds;
        tgt.ecef_at(tcur, te, tv);
        wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(w.entity(t1_id));
        tk.ecef = te;
        tk.velocity = tv;
        w.world->step();
        const double tn = static_cast<double>(w.world->tick()) * sim::kTickSeconds;
        tgt.ecef_at(tn, te, tv);
        const wp::MunitionBody& b = w.body(id);
        const wp::MunitionSeeker& sk = w.seeker(id);
        const double d = sim::norm(b.s.ecef - te);
        {
            const sim::Vec3 rel = te - b.s.ecef;
            const double range = sim::norm(rel);
            if (range > 1e-9) {
                const double closing = -sim::dot(rel * (1.0 / range), tv - b.s.velocity);
                out.best_closing = std::max(out.best_closing, closing);
            }
        }
        if (d < out.closest) {
            out.closest = d;
            out.closest_at = tn;
            out.ca_speed = b.s.speed;
        }
        if (out.lock_tick < 0 && sk.state == wp::seeker_state::kTrack) {
            out.lock_tick = static_cast<int>(w.world->tick());
            out.lock_range = d;
        }
        if (sk.state == wp::seeker_state::kTrack) {
            out.min_signal_tracked = std::min(out.min_signal_tracked, sk.signal);
            if (t2_id.valid() && sk.target == t2_id) {
                out.tracked_second = true;
            }
        }
        if (sk.state == wp::seeker_state::kMemory) {
            out.saw_memory = true;
        }
        if (sk.state == wp::seeker_state::kTrack) {
            out.was_track = true;
        } else if (out.was_track && out.first_loss_tick < 0 &&
                   (sk.state == wp::seeker_state::kMemory || sk.state == wp::seeker_state::kOff)) {
            out.first_loss_tick = static_cast<int>(w.world->tick());
        }
        if (b.phase == wp::phase::kDead) {
            out.ended = true;
            out.end_reason = b.end_reason;
            out.end_time = tn;
            out.end_loss_cause = sk.loss_cause;
            break;
        }
    }
    // The W11 hit criterion: the fuze burst and the damage reached the
    // target, its Health fell. Read off Health (the ring would do too).
    const wd::Health& h1 = w.get<wd::Health>(t1_id);
    out.damage = std::max(0.0, kDroneHealth - h1.value);
    out.dead = h1.dead != 0;
    out.hit = out.damage > 0.0;
    if (t2_id.valid()) {
        out.damage2 = std::max(0.0, kDroneHealth - w.get<wd::Health>(t2_id).value);
    }
    // The reason-engine inputs the loop does not read off the body.
    out.saturated_g_ticks = w.world->ecs().get<wp::MunitionDebug>(w.entity(id)).saturated_g_ticks;
    std::vector<sim::PresentationEvent> drained;
    w.events.drain(static_cast<sim::Tick>(c.max_s * sim::kBaseRateHz), drained);
    for (const sim::PresentationEvent& e : drained) {
        if (e.kind == sim::EventKind::GroundImpact && e.entity == id.value) {
            out.ground_impact = true;
        }
    }
    return out;
}

// The 16-seed outcome check (the W09 pattern): fly `cfg` over seeds 0..15 and
// require the outcome predicate to agree on every seed.
template <typename Pred>
bool all_seeds_agree(const wp::WeaponLibrary& lib, std::uint16_t type, ScenarioConfig cfg,
                     Pred outcome) {
    for (std::uint64_t seed = 0; seed < 16; ++seed) {
        cfg.seed = seed;
        if (!outcome(fly_scenario(lib, type, cfg))) {
            return false;
        }
    }
    return true;
}

// The miss reason of a flown scenario, through the same engine the scenario
// runner's verdicts use (tests/weapons/reason_engine.hpp): the outcome, the
// munition's end, the closing figures and the debug counters the harness now
// records. The acceptance rows derive their accepted reason this way, so a
// row's reason is the runner's reason, not a second opinion.
scenario::reason::ReasonInput reason_input(const ScenarioResult& r) {
    scenario::reason::ReasonInput in;
    in.outcome_hit = r.hit;
    in.end_reason = r.end_reason;
    in.best_closing = r.best_closing;
    in.ca_speed = r.ca_speed;
    in.ground_impact = r.ground_impact;
    in.debug.present = true;
    in.debug.saturated_g_ticks = r.saturated_g_ticks;
    in.debug.lock_loss_cause = r.end_loss_cause;
    return in;
}

std::string derive_reason(const ScenarioResult& r) {
    return scenario::reason::derive_reason(reason_input(r));
}

// One leg of the snapshot test: fly `w` up to `until`, driving the target
// analytically and tracking the closest approach (a diagnostic: the hit
// criterion is the target's Health, read after both legs fly).
void scenario_leg(SeekWorld& w, const ScenarioTarget& tgt, sim::SimId target_id,
                  sim::SimId round_id, sim::Tick until, double& closest) {
    while (w.world->tick() < until) {
        const double tcur = static_cast<double>(w.world->tick()) * sim::kTickSeconds;
        sim::Vec3 te, tv;
        tgt.ecef_at(tcur, te, tv);
        wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(w.entity(target_id));
        tk.ecef = te;
        tk.velocity = tv;
        w.world->step();
        const double tn = static_cast<double>(w.world->tick()) * sim::kTickSeconds;
        tgt.ecef_at(tn, te, tv);
        const double d = sim::norm(w.body(round_id).s.ecef - te);
        if (d < closest) {
            closest = d;
        }
        if (w.body(round_id).phase == wp::phase::kDead) {
            return;
        }
    }
}

}  // namespace

// 25. Acceptance case 1: tail shot, short range, target straight — hit.
VIPER_TEST("seekers: acceptance 1 — tail shot, short range, target straight: hit") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.range = 1500.0;
    c.target_heat = 25.0;  // mil heat, tail aspect: signal 1.1e-5 at 1500 m
    const ScenarioResult r = fly_scenario(lib, type, c);
    CHECK(r.hit);  // the burst reached the drone: its Health fell (W11 criterion)
    CHECK(r.damage > 0.0);
    CHECK(r.lock_tick >= 0);  // acquired, not a lucky straight flight
    CHECK(r.min_signal_tracked > lib[type].seeker.ir.sensitivity);
    CHECK(all_seeds_agree(lib, type, c, [](const ScenarioResult& x) { return x.hit; }));
}

// 26. Acceptance case 2: tail shot from far, the target runs at full power —
// miss on energy. There is still no end reason dedicated to energy, so the
// miss ends on kSlow — below min_speed after burnout, the reason
// test_missile's basis text documents. The live fuze does not touch it: the
// round never comes within the trigger radius, so it never bursts. The round
// must have chased the whole way: it is not a no-lock miss.
VIPER_TEST(
    "seekers: acceptance 2 — tail shot from far, target runs at full power: miss on energy") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.range = 6000.0;
    c.target_speed = 250.0;  // full power run, away from the round
    c.target_heat = 80.0;    // AB heat, tail aspect: 2.2e-6 at launch, 2.2x the
                             // sensitivity — the lock holds all the way
    const ScenarioResult r = fly_scenario(lib, type, c);
    const double fuze = lib[type].fuze.trigger_radius;
    CHECK(!r.hit);
    CHECK(r.closest > fuze);
    CHECK(r.ended);
    CHECK(r.end_reason == wp::end_reason::kSlow);
    CHECK(r.lock_tick >= 0);
    CHECK(r.min_signal_tracked > lib[type].seeker.ir.sensitivity);
    CHECK(r.end_loss_cause == wp::loss_cause::kNone);  // still tracking at death
    CHECK(all_seeds_agree(lib, type, c, [](const ScenarioResult& x) {
        return !x.hit && x.ended && x.end_reason == wp::end_reason::kSlow;
    }));
}

// 27. Acceptance case 3: head-on, target straight — hit. The nose aspect is
// the weak blend (0.2): signal 4e-6 at 2000 m, 4x the sensitivity.
VIPER_TEST("seekers: acceptance 3 — head-on, target straight: hit") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.range = 2000.0;
    c.target_speed = -250.0;
    c.target_heat = 80.0;
    c.nose_aspect = true;
    const ScenarioResult r = fly_scenario(lib, type, c);
    CHECK(r.hit);  // the burst reached the drone: its Health fell (W11 criterion)
    CHECK(r.damage > 0.0);
    CHECK(r.lock_tick >= 0);
    CHECK(r.min_signal_tracked > lib[type].seeker.ir.sensitivity);
    CHECK(all_seeds_agree(lib, type, c, [](const ScenarioResult& x) { return x.hit; }));
}

// 28. Acceptance case 4: head-on, the target breaks hard in the last 2 s —
// miss, the seeker loses it Off on fov. The 9 g break outruns the head's
// 0.2 rad/s slew and the 0.45 rad gimbal: the target leaves the cone and the
// round flies on ballistically.
VIPER_TEST("seekers: acceptance 4 — head-on, break hard in the last 2 s: miss on fov") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.range = 3000.0;
    c.target_speed = -250.0;
    c.target_heat = 80.0;
    c.nose_aspect = true;
    c.turn_g = 9.0;
    c.turn_for = 1.0;
    c.turn_at = 2.5;  // the intercept is ~4.1 s: the break is the last 2 s
    const ScenarioResult r = fly_scenario(lib, type, c);
    const double fuze = lib[type].fuze.trigger_radius;
    CHECK(!r.hit);
    CHECK(r.closest > fuze);
    CHECK(r.end_loss_cause == wp::loss_cause::kFov);
    CHECK(all_seeds_agree(lib, type, c, [](const ScenarioResult& x) {
        return !x.hit && x.end_loss_cause == wp::loss_cause::kFov;
    }));
}

// 29. Acceptance case 5: head-on, the target breaks hard early — hit. The
// same shot as case 4 with the break 1.5 s earlier: the round re-converges
// on the straight-after-turn path and intercepts. Cases 4 and 5 differ only
// in the break time, so the pair pins the convergence-time boundary the
// plan's table implies.
VIPER_TEST("seekers: acceptance 5 — head-on, break hard early: hit") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.range = 3000.0;
    c.target_speed = -250.0;
    c.target_heat = 80.0;
    c.nose_aspect = true;
    c.turn_g = 9.0;
    c.turn_for = 1.0;
    c.turn_at = 1.0;  // ~3.1 s to go at the break
    const ScenarioResult r = fly_scenario(lib, type, c);
    CHECK(r.hit);  // the burst reached the drone: its Health fell (W11 criterion)
    CHECK(r.damage > 0.0);
    CHECK(all_seeds_agree(lib, type, c, [](const ScenarioResult& x) { return x.hit; }));
}

// 30. Acceptance case 6: target idle, nose aspect, long range — never locks;
// flies straight. The reason is the signal, with margin: at the closest
// approach the signal is 6 x aspect / range^2 — even at the most favourable
// aspect (tail, 1.0) it is below the sensitivity, so no aspect or seed
// changes the outcome. The round never enters Track and never fuzes.
VIPER_TEST("seekers: acceptance 6 — idle nose aspect, long range: never locks, flies straight") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.range = 13000.0;
    c.target_heat = 6.0;  // idle heat
    c.nose_aspect = true;
    const ScenarioResult r = fly_scenario(lib, type, c);
    const double fuze = lib[type].fuze.trigger_radius;
    CHECK(r.lock_tick < 0);  // never locks
    CHECK(!r.hit);
    CHECK(r.closest > 100.0 * fuze);  // flies straight past
    CHECK(r.ended);
    // The armed round that flies into the ground ends as the fuze's ground
    // burst (W11: the dynamics defers an armed round's ground contact to the
    // fuze), kFuzed — not the old kGround of the fuze-less harness.
    CHECK(r.end_reason == wp::end_reason::kFuzed);
    // The signal at the closest approach, at the most favourable aspect:
    // below the sensitivity by a wide margin.
    const double best_case_signal = 6.0 / (r.closest * r.closest);
    CHECK(best_case_signal < lib[type].seeker.ir.sensitivity);
    CHECK(all_seeds_agree(lib, type, c,
                          [](const ScenarioResult& x) { return x.lock_tick < 0 && !x.hit; }));
}

// 31. Acceptance case 7: the target passes behind a ridge — miss on masked.
// Launched at 1000 m with the target level with it 2600 m out (visible over
// the 800 m ridge at 2000 m), the target descends behind it; the terrain
// breaks the line of sight before the head's slew can hold the target in the
// cone, and the round loses the lock Off on masked.
VIPER_TEST("seekers: acceptance 7 — target passes behind a ridge: miss on masked") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.ridge = true;
    c.launch_height = 1000.0;
    c.range = 2600.0;
    c.target_heat = 25.0;
    c.descend_at = 0.5;
    c.descend_v = 200.0;
    c.descend_floor = -800.0;  // 200 m: takes cover, holds there
    c.max_s = 30.0;
    const ScenarioResult r = fly_scenario(lib, type, c);
    const double fuze = lib[type].fuze.trigger_radius;
    CHECK(!r.hit);
    CHECK(r.closest > fuze);
    CHECK(r.end_loss_cause == wp::loss_cause::kMasked);
    CHECK(all_seeds_agree(lib, type, c, [](const ScenarioResult& x) {
        return !x.hit && x.end_loss_cause == wp::loss_cause::kMasked;
    }));
}

// 32. Acceptance case 8: a second drone nearer the boresight than the
// intended one — the seeker takes the stronger source, whichever side it is
// on. The intended drone (heat 80) sits 35 m north of the boresight at
// 1000 m (0.035 rad, inside the 0.05 cone); the second (heat 25) sits 14.4 m
// south at 1800 m (0.008 rad — nearer the boresight, a quarter the signal).
// The seeker must track and hit the intended drone, never the second.
VIPER_TEST("seekers: acceptance 8 — second drone nearer the boresight: takes the stronger source") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.range = 1000.0;
    c.target_heat = 80.0;
    c.drone_north = 35.0;
    c.drone2_heat = 25.0;
    c.drone2_range = 1800.0;
    c.drone2_north = -14.4;
    const ScenarioResult r = fly_scenario(lib, type, c);
    CHECK(r.hit);  // the hit is on the intended (stronger) drone: Health fell
    CHECK(r.damage > 0.0);
    CHECK(r.damage2 == 0.0);  // the second drone was never near the burst
    CHECK(r.lock_tick >= 0);
    CHECK(!r.tracked_second);  // never took the nearer, weaker source
    CHECK(all_seeds_agree(lib, type, c,
                          [](const ScenarioResult& x) { return x.hit && !x.tracked_second; }));
}

// 33. The plan's "Plus": snapshot mid-flight, reload, same outcome and hash.
// Case 3's geometry, flown continuously in world A; at 1 s — mid-flight,
// before the ~2.9 s intercept — the world is saved and the flight continued
// to death. World B reloads the snapshot (same seed) and flies on. The two
// must reach the same hit, the same closest approach and the same world hash
// at death: the seeker state, the round's rng stream and the guidance state
// all cross the snapshot, and the noise draws that follow must be the same
// (DR-02 across the snapshot boundary).
VIPER_TEST("seekers: a scenario snapshot mid-flight reloads to the same outcome and hash") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.range = 2000.0;
    c.target_speed = -250.0;
    c.target_heat = 80.0;
    c.nose_aspect = true;
    c.max_s = 20.0;

    const Site site;
    ScenarioTarget tgt;
    tgt.height = c.launch_height;
    tgt.p0 = {c.range, 0.0, 0.0};
    tgt.v0 = {c.target_speed, 0.0, 0.0};
    const sim::Vec3 nose = site.ned.east * -1.0;  // head-on: nose at the seeker

    // World A: fly to the snapshot tick, save, fly on to death.
    SeekWorld a(lib, true, c.seed, nullptr, true);
    sim::Vec3 te, tv;
    tgt.ecef_at(0.0, te, tv);
    const sim::Entity t1 = a.target(te, nose, c.target_heat);
    const sim::SimId t1_id = a.world->ecs().sim_id(t1);
    const sim::SimId id = a.spawn(type, c.launch_height, a.site.ned.east, c.launch_speed);
    const sim::Tick snap_at = static_cast<sim::Tick>(1.0 * sim::kBaseRateHz);
    double closest_a = 1e18;
    scenario_leg(a, tgt, t1_id, id, snap_at, closest_a);
    // The seeker holds a track at the snapshot (the lock lands at the first
    // update): the snapshot must carry it, field for field.
    CHECK(a.seeker(id).state == wp::seeker_state::kTrack);
    const std::vector<std::uint8_t> snap = sim::save_snapshot(*a.world);
    const wp::MunitionBody saved = a.body(id);
    const wp::MunitionSeeker saved_sk = a.seeker(id);
    scenario_leg(a, tgt, t1_id, id, static_cast<sim::Tick>(c.max_s * sim::kBaseRateHz), closest_a);
    CHECK(a.body(id).phase == wp::phase::kDead);
    const std::uint64_t hash_a = a.world->state_hash();
    const std::uint8_t reason_a = a.body(id).end_reason;

    // World B: reload and fly on.
    SeekWorld b(lib, true, c.seed, nullptr, true);
    CHECK(sim::load_snapshot(*b.world, snap).ok);
    CHECK(b.body(id).type == saved.type);
    CHECK(b.body(id).phase == saved.phase);
    CHECK(b.body(id).s.ecef == saved.s.ecef);
    CHECK(b.body(id).s.velocity == saved.s.velocity);
    CHECK(b.body(id).s.age == saved.s.age);
    CHECK(b.body(id).s.mass == saved.s.mass);
    CHECK(b.body(id).rng.state() == saved.rng.state());
    CHECK(b.body(id).rng.increment() == saved.rng.increment());
    const wp::MunitionSeeker& rb_sk = b.seeker(id);
    CHECK(rb_sk.state == saved_sk.state);
    CHECK(rb_sk.target == saved_sk.target);
    CHECK(rb_sk.axis == saved_sk.axis);
    CHECK(rb_sk.los == saved_sk.los);
    CHECK(rb_sk.los_rate == saved_sk.los_rate);
    CHECK(rb_sk.signal == saved_sk.signal);
    CHECK(rb_sk.threshold == saved_sk.threshold);
    CHECK(rb_sk.loss_cause == saved_sk.loss_cause);
    double closest_b = 1e18;
    scenario_leg(b, tgt, t1_id, id, static_cast<sim::Tick>(c.max_s * sim::kBaseRateHz), closest_b);
    CHECK(b.body(id).phase == wp::phase::kDead);
    // The hit in both worlds is the W11 criterion: the burst reached the
    // drone, its Health fell.
    const bool hit_a = a.get<wd::Health>(t1_id).value < kDroneHealth;
    const bool hit_b = b.get<wd::Health>(t1_id).value < kDroneHealth;
    CHECK(hit_a && hit_b);
    CHECK(std::abs(closest_a - closest_b) < 1e-12);
    CHECK(b.body(id).end_reason == reason_a);
    CHECK(b.world->state_hash() == hash_a);
}

// Acceptance row 2 (the plan's table): a tail shot at 0.95 × r_max — 4400 m
// against the 4638 m tail reach at 3000 m — with the target dive-turning at
// high speed. The round chases the dive, asks for more g than it has, and
// misses on the energy family: the saturated-g counter runs past the
// one-second threshold, so the derived reason is overload (the row accepts
// energy or overload). The seeker also loses the lock (kFov) as the dive takes
// the target out of the head's view, but the reason is pinned by the g
// counter, not the lock state — the loss cause at the end is kFov, so the
// test cannot show the saturation accrued before the lock went.
VIPER_TEST(
    "seekers: acceptance row 2 — tail shot at 0.95 × r_max, target dive-turns: miss on overload") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.range = 4400.0;  // ≈ 0.95 × r_max (tail, 3000 m: 4638 m)
    c.target_speed = 250.0;
    c.target_heat = 80.0;  // AB heat, tail aspect: locks at this range
    c.turn_g = 9.0;
    c.turn_at = 2.5;
    c.turn_for = 1.0;
    c.descend_at = 1.0;
    c.descend_v = 150.0;
    c.descend_floor = 300.0 - c.launch_height;  // the dive bottoms at 300 m
    c.max_s = 60.0;
    const ScenarioResult r = fly_scenario(lib, type, c);
    CHECK(!r.hit);
    CHECK(r.closest > lib[type].fuze.trigger_radius);
    const std::string why = derive_reason(r);
    CHECK(why == "overload" || why == "energy");
    CHECK(r.saturated_g_ticks >= scenario::reason::kOverloadSaturatedTicks);
    // The flight ends on the fuze at the ground (a burst on the dive's
    // floor, the target far off), not on a lost-target end that would read
    // "fov": which timer wins decides the row's label.
    CHECK(r.end_reason == wp::end_reason::kFuzed);
    CHECK(r.ground_impact);
    {
        // The control: the same shot at a straight target hits, so the
        // manoeuvre — not the launch speed against r_max — causes the miss.
        ScenarioConfig straight = c;
        straight.turn_at = -1.0;
        straight.descend_at = -1.0;
        CHECK(all_seeds_agree(lib, type, straight, [](const ScenarioResult& x) { return x.hit; }));
    }
    CHECK(all_seeds_agree(lib, type, c, [](const ScenarioResult& x) {
        const std::string w = derive_reason(x);
        return !x.hit && (w == "overload" || w == "energy");
    }));
}

// Acceptance row 6 (the plan's table): a tail shot whose target goes idle at
// launch. The round leaves the rail already tracking (the W10b P4 inherited
// lock), and the idle target's signal — 6 W/m²sr tail at 1500 m, 2.4× the
// sensitivity — stays above the threshold, so the lock is held for the whole
// flight (the seeker never enters Memory) and the round hits. "Lock held
// (already tracking)": the assertion is the held lock, not a fresh acquisition.
VIPER_TEST(
    "seekers: acceptance row 6 — tail shot, target idle at launch: the inherited lock is held") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.range = 1500.0;
    c.target_heat = 6.0;  // idle heat, tail aspect: 2.4× the sensitivity here
    c.rail_locked = true;
    c.max_s = 20.0;
    const ScenarioResult r = fly_scenario(lib, type, c);
    CHECK(r.lock_tick >= 0);       // tracking from the launch (inherited)
    CHECK(r.lock_tick <= 8);       // ... immediately, not a fresh acquisition
    CHECK(r.first_loss_tick < 0);  // the lock is never lost
    CHECK(r.hit);                  // and the round still hits
    CHECK(r.damage > 0.0);
    CHECK(all_seeds_agree(lib, type, c, [](const ScenarioResult& x) {
        return x.lock_tick >= 0 && x.lock_tick <= 8 && x.first_loss_tick < 0 && x.hit;
    }));
}

// Acceptance row 8 (the plan's table): the target flies up-sun with the sun
// in the seeker's view. The round launches at a winter sun (~30° up); the
// target starts 5° below the sun and climbs 8° steeper than it on the same
// azimuth, so its line of sight sweeps across the sun's direction. The sun is
// a pseudo-source five times the target's held signal inside the 0.05 rad sun
// cone: it drags the head off the target (kSun), the lock enters Memory and
// expires Off, and the round — which never recovers guidance — self-destructs
// lost (kLostTarget) five seconds after it goes ballistic. The derived reason
// is sun (the kLostTarget end refined by the kSun cause).
VIPER_TEST("seekers: acceptance row 8 — target flies up-sun, sun in the view: miss on sun") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    constexpr double kRadPerDeg = 3.141592653589793 / 180.0;
    struct Outcome {
        bool hit;
        std::uint8_t end_reason;
        std::uint8_t loss;
    };
    const auto fly = [&](std::uint64_t seed) -> Outcome {
        const double epoch = sim::days_since_j2000(2026, 12, 21, 20.0);
        SeekWorld w(lib, true, seed, nullptr, true);
        wd::ensure_clock(w.world->ecs(), epoch);
        const sim::Vec3 sun = w.env.sun_direction(*w.world);
        const sim::Vec3 up = w.site.ned.down * -1.0;
        const double sun_elev = std::asin(sim::dot(sun, up));
        const sim::Vec3 sun_horiz = sim::normalized(sun - up * sim::dot(sun, up));
        const double launch_alt = 1000.0;
        const double start_elev = sun_elev - 5.0 * kRadPerDeg;
        const sim::Vec3 start_dir = sun_horiz * std::cos(start_elev) + up * std::sin(start_elev);
        const sim::Vec3 tgt_e0 = w.site.at(launch_alt) + start_dir * 2500.0;
        const double vel_elev = sun_elev + 8.0 * kRadPerDeg;
        const sim::Vec3 tgt_v = (sun_horiz * std::cos(vel_elev) + up * std::sin(vel_elev)) * 250.0;
        const sim::Entity t = w.target(tgt_e0, sim::normalized(tgt_v), 25.0);
        const sim::SimId t_id = w.world->ecs().sim_id(t);
        const sim::SimId id = w.spawn(type, launch_alt, start_dir, 275.0);
        for (int i = 0; i < 30 * 400; ++i) {
            const double tcur = static_cast<double>(w.world->tick()) * sim::kTickSeconds;
            const sim::Vec3 p = tgt_e0 + tgt_v * tcur;
            w.world->ecs().get<wd::Kinematics>(w.entity(t_id)).ecef = p;
            w.world->ecs().get<wd::Kinematics>(w.entity(t_id)).velocity = tgt_v;
            w.world->step();
            if (w.body(id).phase == wp::phase::kDead) {
                const wd::Health& h = w.get<wd::Health>(t_id);
                return Outcome{std::max(0.0, kDroneHealth - h.value) > 0.0, w.body(id).end_reason,
                               w.seeker(id).loss_cause};
            }
        }
        const wd::Health& h = w.get<wd::Health>(t_id);
        return Outcome{std::max(0.0, kDroneHealth - h.value) > 0.0, 0, 0};
    };
    // The sun above the local horizon is what makes the pull legitimate; pin
    // it once rather than per seed (the epoch is fixed).
    CHECK(fly(0).loss == wp::loss_cause::kSun);
    for (std::uint64_t seed = 0; seed < 16; ++seed) {
        const Outcome o = fly(seed);
        CHECK(!o.hit);
        CHECK(o.end_reason == wp::end_reason::kLostTarget);
        CHECK(o.loss == wp::loss_cause::kSun);
        scenario::reason::ReasonInput in;
        in.outcome_hit = false;
        in.end_reason = o.end_reason;
        in.debug.present = true;
        in.debug.lock_loss_cause = o.loss;
        CHECK(scenario::reason::derive_reason(in) == "sun");
    }
}

// Acceptance row 11 (the plan's table): the target passes behind the ridge and
// stays there — well past the 1 s memory_time — so the lock is lost on masked,
// the Memory expires Off, and the round, which never recovers guidance,
// self-destructs lost while still airborne. The derived reason is masked (the
// kLostTarget end refined by the kMasked cause). The dip is shallow (250 m, to
// 750 m) on purpose: a deeper one has the round chase the target into the
// ground, and a ground end would report ground/overload rather than masked.
// The target is masked from ~1.8 s to the round's ~8 s verdict — over the 6 s
// the row names.
VIPER_TEST("seekers: acceptance row 11 — target behind a ridge for 6 s: miss on masked") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    ScenarioConfig c;
    c.ridge = true;
    c.launch_height = 1000.0;
    c.range = 2600.0;
    c.target_heat = 25.0;
    c.descend_at = 0.5;
    c.descend_v = 200.0;
    c.descend_floor = -250.0;  // the target takes cover at 750 m and holds
    c.max_s = 30.0;
    const ScenarioResult r = fly_scenario(lib, type, c);
    CHECK(!r.hit);
    CHECK(r.closest > lib[type].fuze.trigger_radius);
    CHECK(r.end_loss_cause == wp::loss_cause::kMasked);
    CHECK(r.end_reason == wp::end_reason::kLostTarget);  // self-destructed, airborne
    CHECK(!r.ground_impact);
    CHECK(derive_reason(r) == "masked");
    CHECK(all_seeds_agree(lib, type, c, [](const ScenarioResult& x) {
        return !x.hit && x.end_loss_cause == wp::loss_cause::kMasked &&
               x.end_reason == wp::end_reason::kLostTarget && derive_reason(x) == "masked";
    }));
}

// Deferred review item 3 (report 160 m3): the cone-edge acceptance shot. The
// rail slaving cone is measured from the jet's nose and the in-flight gimbal
// clamp from the round's velocity axis, so a target at the max_off_boresight
// edge on the far side of the velocity vector sits at max_off_boresight + the
// launch angle of attack from the velocity axis. The recorded constraint is
// max_off_boresight + AoA < gimbal_limit. Geometry: the nose points east, the
// velocity axis 0.134 rad south of it (the trimmed AoA at 200 KTAS, the W-B
// figure), the target 0.3 rad north of the nose, i.e. 0.434 rad from the
// velocity against the 0.45 rad gimbal. The first in-flight update must not
// clamp the head off the target (kFov), and the lock must be the inherited
// one, not a Memory re-acquire after reacquire_time (hence the upper bound on
// lock_tick). The round later loses the lock at close range as the target
// sweeps past the head's slew — a track-rate limit, not the cone-edge
// constraint — so the assertion is the lock's integrity over the initial
// flight, not a hit.
VIPER_TEST("seekers: a cone-edge lock at max_off_boresight survives the first in-flight updates") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");
    constexpr double kLaunchAoa = 0.134;
    const double cone_edge = lib[type].limits.max_off_boresight;
    CHECK(cone_edge + kLaunchAoa < lib[type].seeker.gimbal_limit);
    ScenarioConfig c;
    c.range = 1500.0;
    c.drone_north = 1500.0 * std::tan(cone_edge);  // the target at the cone edge off the nose
    c.launch_aoa = kLaunchAoa;
    c.target_heat = 25.0;
    c.rail_locked = true;  // the rail's lock, inherited at launch
    c.max_s = 12.0;
    const ScenarioResult r = fly_scenario(lib, type, c);
    CHECK(r.lock_tick >= 0);
    CHECK(r.lock_tick <= 8);  // the inherited Track, not a re-acquire
    CHECK(r.first_loss_tick < 0 || r.first_loss_tick > 200);
    CHECK(all_seeds_agree(lib, type, c, [](const ScenarioResult& x) {
        return x.lock_tick >= 0 && x.lock_tick <= 8 &&
               (x.first_loss_tick < 0 || x.first_loss_tick > 200);
    }));
}

// Acceptance row 9 (the plan's table): a target low over desert, seen from
// above, has a shorter lock range than the mirror case looking up. The desert
// is the FlatGround's bare surface, and the kestrel's ir_ground_clutter_bare
// is 1.2: the look ray past a low target meets the ground and the threshold
// is raised by the clutter factor, while the mirrored shot looking up has open
// sky behind the target and keeps the plain sensitivity. The frozen world makes
// the geometry exact; the instrument is the SeekWorld unit harness (the brief
// allows a scenario file here, but the threshold geometry is the harness's
// natural ground — the sensors ir_threshold test uses the same one).
//
// Margin: at 3700 m of separation both shots lock and the down shot holds the
// raised threshold (1.2e-6 = 1.2 x the 1e-6 sensitivity); at 4000 m the signal
// (about 1.10e-6) that still locks looking up is 8 % below the desert-raised
// threshold, so only the up shot locks. The lock-range ratio the clutter
// implies is 1/sqrt(1.2) ~ 0.913, i.e. the down lock range is ~8.7 % shorter.
VIPER_TEST(
    "seekers: acceptance row 9 — target low over desert: shorter lock range looking down than up") {
    sim::FlatGround desert(0.0);  // bare desert: the kestrel's clutter_bare 1.2 applies
    const Fixture f("sk_row9", seeker_edits({{"ir_sensitivity", "0.000001"},
                                             {"ir_ground_clutter_bare", "1.2"}}));
    const std::uint16_t type = type_of(*f.lib, "sk_row9");
    const double sensitivity = 1e-6;
    // The mirror geometry: the round 2000 m above (the down shot, looking down
    // at the desert) or below (the up shot, open sky behind the target) the
    // target, D metres out horizontally. Returns whether the seeker locked and
    // the threshold it holds.
    const auto shot = [&](std::uint64_t seed, double D, bool down) {
        SeekWorld w(*f.lib, false, seed, &desert);
        const double h_round = down ? 3000.0 : 1000.0;
        const double h_target = down ? 1000.0 : 3000.0;
        w.target(w.site.at(h_target) + w.site.ned.east * D, w.site.ned.east, 25.0);
        const sim::SimId id = w.spawn(type, h_round, w.site.ned.east, 300.0);
        w.run(0.05);
        return std::pair<bool, double>{w.seeker(id).state == wp::seeker_state::kTrack,
                                       w.seeker(id).threshold};
    };
    // The desert raises the threshold: at 3700 m both shots lock, the down shot
    // holding the clutter-raised threshold, the up shot the plain sensitivity.
    const std::pair<bool, double> up37 = shot(21, 3700.0, false);
    const std::pair<bool, double> down37 = shot(21, 3700.0, true);
    CHECK(up37.first);
    CHECK(up37.second == sensitivity);
    CHECK(down37.first);
    CHECK(down37.second == sensitivity * 1.2);
    // The shorter lock range looking down: at 4000 m the signal that still
    // locks looking up is below the desert-raised threshold, so only the up
    // shot locks. Across the 16 acceptance seeds — the frozen geometry is
    // deterministic, the loop confirms it — that holds for every seed.
    bool all_agree = true;
    for (std::uint64_t seed = 0; seed < 16; ++seed) {
        all_agree = all_agree && shot(seed, 4000.0, false).first && !shot(seed, 4000.0, true).first;
    }
    CHECK(all_agree);
}

// ---------------------------------------------------------------------------
// W13 P6: the active radar seeker (SeekerKind::RadarActive). The fixture is the
// IR one with the radar kind and a radar: reference range 10 km at 1 m^2, the
// scenario target's rcs {nose 1, beam 4, tail 16} m^2, so the nose aspect is
// seen out to 10 km, the beam to ~14.1 km and the tail to 20 km. With no
// support_interval (the default) the seeker has no datalink to wait for and
// radiates at once; the activation tests give it one.
// ---------------------------------------------------------------------------
namespace {

std::vector<std::pair<std::string, std::string>> radar_edits(
    const std::vector<std::pair<std::string, std::string>>& extra = {}) {
    std::vector<std::pair<std::string, std::string>> e = {
        {"@guidance", "pronav"},
        {"@seeker", "radar_active"},
        {"field_of_view", "0.5"},
        {"gimbal_limit", "0.5"},
        {"track_rate_limit", "2.0"},
        {"target_categories", "1"},
        {"eject_speed", "0"},
        {"nav_gain", "4"},
        {"radar_reference_range", "10000"},
        {"radar_reference_rcs", "1"},
        {"search_half_angle", "0.3"},
        {"search_time", "0.5"},
        {"memory_time", "0.5"},
        {"reacquire_time", "0.1"},
    };
    for (const auto& [key, value] : extra) {
        bool found = false;
        for (auto& kv : e) {
            if (kv.first == key) {
                kv.second = value;
                found = true;
            }
        }
        if (!found) {
            e.emplace_back(key, value);
        }
    }
    return e;
}

// A radar target: the drone with the {1, 4, 16} m^2 aspect rcs and a velocity.
// `nose` along the look direction (east, from the round) shows the tail.
sim::Entity radar_target(SeekWorld& w, const sim::Vec3& ecef, const sim::Vec3& nose,
                         const sim::Vec3& velocity = {}) {
    const sim::Entity t = w.target(ecef, nose, 0.0);
    w.world->ecs().get<wd::Signature>(t).rcs = {1.0, 4.0, 16.0};
    w.world->ecs().get<wd::Kinematics>(t).velocity = velocity;
    return t;
}

}  // namespace

// Detection: a target inside radar_range(aspect rcs) is found, one beyond it is
// not, and the aspect matters — the tail is seen further than the nose.
VIPER_TEST("radar seeker: detection is range-gated by the aspect rcs (tail further than nose)") {
    const Fixture f("rk_detect", radar_edits());
    const std::uint16_t type = type_of(*f.lib, "rk_detect");
    const auto locks = [&](double range, bool tail) {
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        radar_target(w, w.site.at(1000.0) + east * range, tail ? east : east * -1.0);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        return w.seeker(id).state == wp::seeker_state::kTrack;
    };
    CHECK(locks(9500.0, false));    // nose aspect, inside 10 km
    CHECK(!locks(10500.0, false));  // nose aspect, beyond 10 km
    CHECK(locks(19000.0, true));    // tail aspect, inside 20 km
    CHECK(!locks(21000.0, true));   // tail aspect, beyond 20 km
    CHECK(locks(10500.0, true));    // the same range the nose aspect could not see
}

// Track measures: a real range and a signed closing rate (the IR placeholders
// are 0 and -1), and the strength is rcs / range^4.
VIPER_TEST("radar seeker: Track writes the measured range and a signed closing rate") {
    const Fixture f("rk_track", radar_edits());
    const std::uint16_t type = type_of(*f.lib, "rk_track");
    struct Shot {
        double range;
        double closing;
        double signal;
        double later_range;
        double later_closing;
    };
    const auto shoot = [&](double target_speed_east) {
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        radar_target(w, w.site.at(1000.0) + east * 6000.0, east, east * target_speed_east);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        const wp::MunitionSeeker& sk = w.seeker(id);
        CHECK(sk.state == wp::seeker_state::kTrack);
        CHECK(sk.target.valid());
        const Shot first{sk.range, sk.closing, sk.signal, 0.0, 0.0};
        w.run(0.05);  // several held-Track updates
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        return Shot{first.range, first.closing, first.signal, w.seeker(id).range,
                    w.seeker(id).closing};
    };
    const Shot closing = shoot(-100.0);  // flying toward the round: 300 + 100
    const Shot still = shoot(0.0);       // 300
    const Shot receding = shoot(500.0);  // 300 - 500
    // The held-Track updates measure too (not just the lock-on update).
    CHECK(std::abs(closing.later_closing - 400.0) < 1e-6);
    CHECK(std::abs(receding.later_closing + 200.0) < 1e-6);
    CHECK(std::abs(closing.later_range - 6000.0) < 1.0);
    CHECK(std::abs(closing.range - 6000.0) < 1.0);
    CHECK(std::abs(closing.closing - 400.0) < 1e-6);
    CHECK(std::abs(still.closing - 300.0) < 1e-6);
    CHECK(std::abs(receding.closing + 200.0) < 1e-6);  // negative: the range grows
    // Tail aspect: rcs 16 at 6 km.
    CHECK(std::abs(still.signal - 16.0 / (6000.0 * 6000.0 * 6000.0 * 6000.0)) < 1e-18);
}

// Activation: the radar is dark until the range to the aim point falls below
// activation_range, and until then the round is held in Search (the standby);
// support lost for 3 support intervals opens the gate too.
VIPER_TEST("radar seeker: dark before activation_range, active inside it and after support loss") {
    const Fixture f("rk_act",
                    radar_edits({{"activation_range", "5000"}, {"support_interval", "0.5"}}));
    const std::uint16_t type = type_of(*f.lib, "rk_act");
    // One round, one detectable target 4 km ahead; the aim point at `aim_range`.
    const auto fly = [&](double aim_range, double seconds, std::uint32_t last_support) {
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        radar_target(w, w.site.at(1000.0) + east * 4000.0, east);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        wp::MunitionGuidance& g = w.world->ecs().get<wp::MunitionGuidance>(w.entity(id));
        g.aim_point = w.site.at(1000.0) + east * aim_range;
        g.last_support_tick = last_support;
        w.run(seconds);
        return w.seeker(id);
    };
    // Aim 8 km out: dark. In Search (never Off: guidance would go ballistic
    // on an Off round with no support), nothing detected, the scan clock held
    // at the current tick, and the return strength zero.
    const wp::MunitionSeeker dark = fly(8000.0, 0.5, 0);
    CHECK(dark.state == wp::seeker_state::kSearch);
    CHECK(dark.loss_cause == wp::loss_cause::kNone);
    CHECK(!dark.target.valid());
    CHECK(dark.signal == 0.0);
    CHECK(dark.state_since_tick >= 190);  // restamped while dark
    // Aim 4 km out: inside activation_range, the target 4 km ahead is found.
    const wp::MunitionSeeker active = fly(4000.0, 0.1, 0);
    CHECK(active.state == wp::seeker_state::kTrack);
    CHECK(active.target.valid());
    // Aim 8 km out but the support last spoke at tick 0 and 1.0 s have passed
    // (< 3 x 0.5 s): still dark; at 1.6 s: support lost, active.
    CHECK(fly(8000.0, 1.0, 0).state == wp::seeker_state::kSearch);
    const wp::MunitionSeeker lost = fly(8000.0, 1.6, 0);
    CHECK(lost.state == wp::seeker_state::kTrack);
}

// The timed sweep: a narrow field_of_view beam sweeps +-search_half_angle
// about the aim point over search_time, so a target inside the cone is found
// only when the sweep passes it, and one beyond cone + beam never is.
VIPER_TEST("radar seeker: Search sweeps the cone; inside is found, beyond cone+beam is not") {
    const Fixture f("rk_cone", radar_edits({{"activation_range", "9000"},
                                            {"support_interval", "0.5"},
                                            {"gimbal_limit", "1.0"},
                                            {"field_of_view", "0.1"}}));
    const std::uint16_t type = type_of(*f.lib, "rk_cone");
    const auto locks = [&](double off_aim, double seconds) {
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        const sim::Vec3 north = w.site.ned.north;
        const sim::Vec3 dir = sim::normalized(east * std::cos(off_aim) + north * std::sin(off_aim));
        radar_target(w, w.site.at(1000.0) + dir * 4000.0, east);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        wp::MunitionGuidance& g = w.world->ecs().get<wp::MunitionGuidance>(w.entity(id));
        g.aim_point = w.site.at(1000.0) + east * 4000.0;  // aim straight ahead
        w.run(seconds);
        return w.seeker(id).state == wp::seeker_state::kTrack;
    };
    CHECK(!locks(0.2, 0.01));  // sweep still on the centre: beam 0.1 misses 0.2
    CHECK(locks(0.2, 0.2));    // the sweep has passed 0.2 within its 0.5 s scan
    CHECK(!locks(0.45, 0.4));  // beyond search_half_angle + field_of_view (0.4)
}

// The raster covers the cone, not a horizontal strip: a target offset in
// the vertical plane by 0.2 rad (outside the 0.1 rad beam about the centre)
// is found when its bar is swept, inside one scan.
VIPER_TEST("radar seeker: Search raster covers the cone vertically, not only horizontally") {
    const Fixture f("rk_cone_v", radar_edits({{"activation_range", "9000"},
                                              {"support_interval", "0.5"},
                                              {"gimbal_limit", "1.0"},
                                              {"field_of_view", "0.1"}}));
    const std::uint16_t type = type_of(*f.lib, "rk_cone_v");
    SeekWorld w(*f.lib);
    const sim::Vec3 east = w.site.ned.east;
    const sim::Vec3 up = w.site.ned.down * -1.0;
    const sim::Vec3 dir = sim::normalized(east * std::cos(0.2) + up * std::sin(0.2));
    radar_target(w, w.site.at(1000.0) + dir * 4000.0, east);
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    wp::MunitionGuidance& g = w.world->ecs().get<wp::MunitionGuidance>(w.entity(id));
    g.aim_point = w.site.at(1000.0) + east * 4000.0;
    w.run(0.01);
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);  // centre bar: beam misses 0.2 up
    const bool locked =
        w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kTrack; });
    CHECK(locked);
}

// A dwell holds the sweep still: with lock_time 0.2 s longer than the
// beam's crossing time (0.1 * 0.5 / (2 * 0.3) ~ 0.083 s), an off-centre
// target still locks once the sweep first sees it.
VIPER_TEST("radar seeker: a dwell freezes the sweep so a long lock_time still locks") {
    const Fixture f("rk_dwell_sweep", radar_edits({{"activation_range", "9000"},
                                                   {"support_interval", "0.5"},
                                                   {"gimbal_limit", "1.0"},
                                                   {"field_of_view", "0.1"},
                                                   {"lock_time", "0.2"}}));
    const std::uint16_t type = type_of(*f.lib, "rk_dwell_sweep");
    SeekWorld w(*f.lib);
    const sim::Vec3 east = w.site.ned.east;
    const sim::Vec3 north = w.site.ned.north;
    const sim::Vec3 dir = sim::normalized(east * std::cos(0.2) + north * std::sin(0.2));
    radar_target(w, w.site.at(1000.0) + dir * 4000.0, east);
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    wp::MunitionGuidance& g = w.world->ecs().get<wp::MunitionGuidance>(w.entity(id));
    g.aim_point = w.site.at(1000.0) + east * 4000.0;
    const bool locked =
        w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kTrack; });
    CHECK(locked);
}

// radar.gimbal_limit gates evaluate_radar independently of the seeker
// gimbal: a target at 0.3 rad off boresight (inside the 0.5 seeker gimbal
// and beam, outside a 0.2 radar gimbal) is never detected; with the radar
// limit off (0) the same geometry locks.
VIPER_TEST("radar seeker: radar.gimbal_limit gates detection when the seeker gimbal does not") {
    const auto attempt = [](const char* name, const char* radar_gimbal) {
        const Fixture f(name, radar_edits({{"radar_gimbal_limit", radar_gimbal}}));
        const std::uint16_t type = type_of(*f.lib, name);
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        const sim::Vec3 north = w.site.ned.north;
        const sim::Vec3 dir = sim::normalized(east * std::cos(0.3) + north * std::sin(0.3));
        radar_target(w, w.site.at(1000.0) + dir * 4000.0, east);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.run(0.2);
        return w.seeker(id);
    };
    const wp::MunitionSeeker gated = attempt("rk_radar_gimbal", "0.2");
    CHECK(gated.state == wp::seeker_state::kSearch);
    CHECK(!gated.target.valid());
    const wp::MunitionSeeker ungated = attempt("rk_radar_gimbal_off", "0");
    CHECK(ungated.state == wp::seeker_state::kTrack);
}

// Multipath (Track only): a target 100 m up (mp = 1 - 100/500 = 0.8)
// displaces the written los by mp * field_of_view in the vertical plane,
// toward down in the first half-period and away after the 1.0 s flip; a
// target at 1000 m (above the height) is unperturbed.
VIPER_TEST("radar seeker: multipath perturbs the Track los vertically below its height only") {
    const Fixture f("rk_multipath", radar_edits({{"radar_multipath_height", "500"},
                                                 {"field_of_view", "0.1"},
                                                 {"track_rate_limit", "20.0"}}));
    const std::uint16_t type = type_of(*f.lib, "rk_multipath");
    {
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        const sim::Vec3 down = w.site.ned.down;
        const sim::Vec3 target_ecef = w.site.at(100.0) + east * 4000.0;
        const sim::Vec3 dir = sim::normalized(target_ecef - w.site.at(1000.0));
        radar_target(w, target_ecef, east);
        const sim::SimId id = w.spawn(type, 1000.0, dir, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        w.run(0.01);  // a held-Track update: multipath perturbs the measured direction
        // First half-period (tick 0): toward down.
        CHECK(sim::dot(w.seeker(id).los, down) > sim::dot(dir, down) + 0.01);
        CHECK(angle_between(w.seeker(id).los, dir) > 0.01);
        w.run(1.0);  // past the 1.0 s flip
        w.run(0.01);
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        CHECK(sim::dot(w.seeker(id).los, down) < sim::dot(dir, down) - 0.01);
    }
    {
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        radar_target(w, w.site.at(1000.0) + east * 4000.0, east);
        const sim::Vec3 dir = east;
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        w.run(0.01);  // a Track update, not the Search-to-Track entry
        CHECK(angle_between(w.seeker(id).los, dir) < 1e-9);
    }
}

// Notch: a beaming target (radial speed under notch_speed) is not detectable;
// never detected within one scan the seeker ends Off with kRange (the W09 C1
// terminal); the same target with radial speed is held.
VIPER_TEST("radar seeker: a notching target is not found, an unfound scan ends Off (kRange)") {
    const Fixture f("rk_notch", radar_edits({{"radar_notch_speed", "50"},
                                             {"radar_filter_without_clutter", "1"}}));
    const std::uint16_t type = type_of(*f.lib, "rk_notch");
    SeekWorld w(*f.lib);
    const sim::Vec3 east = w.site.ned.east;
    radar_target(w, w.site.at(1000.0) + east * 5000.0, east, w.site.ned.north * 200.0);  // beam
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    w.run(0.3);
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    CHECK(!w.seeker(id).target.valid());
    // search_time 0.5 s: the scan completes with nothing found.
    const bool off =
        w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kOff; });
    CHECK(off);
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kRange);
    w.run(0.2);
    CHECK(w.seeker(id).state == wp::seeker_state::kOff);  // terminal
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kRange);

    SeekWorld w2(*f.lib);
    radar_target(w2, w2.site.at(1000.0) + east * 5000.0, east, east * 200.0);  // radial
    const sim::SimId id2 = w2.spawn(type, 1000.0, east, 300.0);
    w2.world->step();
    CHECK(w2.seeker(id2).state == wp::seeker_state::kTrack);
}

// Loss causes of a held Track, each into Memory: notch, range, fov, masked.
VIPER_TEST("radar seeker: a lost Track enters Memory with the recorded cause") {
    RidgeGround ridge;
    {
        const Site site;
        ridge.base = site.at(0.0) + site.ned.east * 2000.0;
        ridge.normal = site.ned.east;
        ridge.ridge_height = 800.0;
    }
    const Fixture f("rk_cause", radar_edits({{"radar_notch_speed", "50"},
                                             {"radar_filter_without_clutter", "1"}}));
    const std::uint16_t type = type_of(*f.lib, "rk_cause");
    enum class Break : std::uint8_t { Notch, Range, Fov, Masked, NotchBeyondRange };
    const auto lose = [&](Break how) {
        SeekWorld w(*f.lib, false, 21, &ridge);
        const sim::Vec3 east = w.site.ned.east;
        const sim::Entity t =
            radar_target(w, w.site.at(1000.0) + east * 1000.0, east, east * 200.0);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(t);
        switch (how) {
            case Break::Notch: tk.velocity = w.site.ned.north * 200.0; break;
            case Break::Range: tk.ecef = w.site.at(1000.0) + east * 1000.0 + east * 30000.0; break;
            case Break::Fov:
                tk.ecef = w.site.at(1000.0) + w.site.ned.north * 1000.0;  // 90 deg off the axis
                break;
            case Break::Masked: tk.ecef = w.site.at(200.0) + east * 3000.0; break;
            case Break::NotchBeyondRange:
                tk.ecef = w.site.at(1000.0) + east * 31000.0;
                tk.velocity = w.site.ned.north * 200.0;
                break;
        }
        CHECK(w.step_until(
            [&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
        CHECK(w.seeker(id).target.valid());  // held for the re-acquisition
        return w.seeker(id).loss_cause;
    };
    CHECK(lose(Break::Notch) == wp::loss_cause::kNotch);
    CHECK(lose(Break::Range) == wp::loss_cause::kRange);
    CHECK(lose(Break::Fov) == wp::loss_cause::kFov);
    CHECK(lose(Break::Masked) == wp::loss_cause::kMasked);
    // Both notched and out of range: the recorded order puts the notch first.
    CHECK(lose(Break::NotchBeyondRange) == wp::loss_cause::kNotch);
}

// Memory coast and re-acquisition through a brief notch, then expiry back to
// Search around the prediction and the terminal Off (cause held).
VIPER_TEST("radar seeker: Memory re-acquires after a brief notch; expiry searches, then Off") {
    const Fixture f("rk_mem", radar_edits({{"radar_notch_speed", "50"},
                                           {"radar_filter_without_clutter", "1"}}));
    const std::uint16_t type = type_of(*f.lib, "rk_mem");
    const auto setup = [&](SeekWorld& w, sim::Entity& t) {
        const sim::Vec3 east = w.site.ned.east;
        t = radar_target(w, w.site.at(1000.0) + east * 4000.0, east, east * 200.0);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        w.world->ecs().get<wd::Kinematics>(t).velocity = w.site.ned.north * 200.0;  // notch
        CHECK(w.step_until(
            [&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
        CHECK(w.seeker(id).loss_cause == wp::loss_cause::kNotch);
        return id;
    };
    {
        SeekWorld w(*f.lib);
        sim::Entity t{};
        const sim::SimId id = setup(w, t);
        // Notched for 0.2 s (memory_time 0.5, reacquire_time 0.1), then free.
        w.run(0.2);
        CHECK(w.seeker(id).state == wp::seeker_state::kMemory);
        w.world->ecs().get<wd::Kinematics>(t).velocity = w.site.ned.east * 200.0;
        const bool back =
            w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kTrack; });
        CHECK(back);
        CHECK(w.seeker(id).loss_cause == wp::loss_cause::kNone);
        CHECK(w.seeker(id).target == w.world->ecs().sim_id(t));
        CHECK(w.seeker(id).range > 0.0);
    }
    {
        // Held notch: re-acquisition never comes. Memory expires into Search
        // (the cause kept, no Off yet), a full scan finds nothing: Off, kNotch.
        SeekWorld w(*f.lib);
        sim::Entity t{};
        const sim::SimId id = setup(w, t);
        const bool searching = w.step_until(
            [&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kSearch; });
        CHECK(searching);
        CHECK(w.seeker(id).loss_cause == wp::loss_cause::kNotch);
        CHECK(!w.seeker(id).target.valid());
        const bool off =
            w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kOff; });
        CHECK(off);
        CHECK(w.seeker(id).loss_cause == wp::loss_cause::kNotch);
    }
}

// Re-acquisition gates on the coasted (predicted) axis: a target that
// re-appears on-axis re-acquires, one off-axis does not.
VIPER_TEST("radar seeker: re-acquisition needs the target on the coasted axis") {
    const Fixture f("rk_reacq", radar_edits({{"radar_notch_speed", "50"},
                                             {"radar_filter_without_clutter", "1"}}));
    const std::uint16_t type = type_of(*f.lib, "rk_reacq");
    SeekWorld w(*f.lib);
    const sim::Vec3 east = w.site.ned.east;
    const sim::Vec3 north = w.site.ned.north;
    const sim::Entity t = radar_target(w, w.site.at(1000.0) + east * 4000.0, east, east * 200.0);
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(t);
    tk.velocity = north * 200.0;  // notch -> Memory (coast stays on east)
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
    w.run(0.2);  // past reacquire_time, inside memory_time
    tk.velocity = east * 200.0;
    tk.ecef =
        w.site.at(1000.0) + sim::normalized(east * std::cos(0.8) + north * std::sin(0.8)) * 4000.0;
    w.run(0.1);
    CHECK(w.seeker(id).state == wp::seeker_state::kMemory);  // 0.8 rad off the coast
    tk.ecef = w.site.at(1000.0) + east * 4000.0;
    const bool back =
        w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kTrack; });
    CHECK(back);
}

// Chaff (kDecoy) is admitted by target_categories 5 (Air + Decoy) through the
// same evaluate_radar + rcs/range^4 ranking: a stronger chaff return wins,
// losing it records kDecoy, and chaff off-axis in straight flight is ignored.
VIPER_TEST("radar seeker: chaff outranks aircraft, its loss records kDecoy, off-axis ignored") {
    const Fixture f("rk_chaff", radar_edits({{"target_categories", "5"}}));
    const std::uint16_t type = type_of(*f.lib, "rk_chaff");
    const auto chaff = [&](SeekWorld& w, const sim::Vec3& ecef, const sim::Vec3& nose,
                           double rcs = 100.0) {
        const sim::Entity c = w.target(ecef, nose, 0.0, wd::category::kDecoy);
        w.world->ecs().get<wd::Signature>(c).rcs = {rcs, rcs, rcs};
        return c;
    };
    {  // Chaff at 3 km (rcs 100) beats the aircraft at 6 km (tail rcs 16).
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        radar_target(w, w.site.at(1000.0) + east * 6000.0, east);
        const sim::Entity c = chaff(w, w.site.at(1000.0) + east * 3000.0, east);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        CHECK(w.seeker(id).target == w.world->ecs().sim_id(c));
    }
    {  // Locked on chaff, then it leaves the beam: Memory with kDecoy.
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        const sim::Entity c = chaff(w, w.site.at(1000.0) + east * 3000.0, east);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        w.world->ecs().get<wd::Kinematics>(c).ecef = w.site.at(1000.0) + w.site.ned.north * 3000.0;
        CHECK(w.step_until(
            [&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
        CHECK(w.seeker(id).loss_cause == wp::loss_cause::kDecoy);
    }
    {  // Held chaff destroyed (its lifetime): held == nullptr, still kDecoy.
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        const sim::Entity c = chaff(w, w.site.at(1000.0) + east * 3000.0, east);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        w.world->ecs().destroy(c);
        CHECK(w.step_until(
            [&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
        CHECK(w.seeker(id).loss_cause == wp::loss_cause::kDecoy);
    }
    {  // Straight flight: chaff 1.0 rad off-axis never enters the beam.
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        const sim::Vec3 north = w.site.ned.north;
        const sim::Entity t = radar_target(w, w.site.at(1000.0) + east * 4000.0, east);
        chaff(w,
              w.site.at(1000.0) +
                  sim::normalized(east * std::cos(1.0) + north * std::sin(1.0)) * 4000.0,
              east);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        CHECK(w.seeker(id).target == w.world->ecs().sim_id(t));
    }
}

// The guidance timer pitfall (guidance.hpp): a radar round before activation,
// with no aim point yet, must not start the self-destruct clock — the standby
// is a Search, not an Off.
VIPER_TEST("radar seeker: a dark round with no support yet does not go ballistic") {
    const Fixture f("rk_ballistic", radar_edits({{"@guidance", "midcourse_pronav"},
                                                 {"activation_range", "5000"},
                                                 {"support_interval", "0.5"},
                                                 {"self_destruct_after_loss", "0.2"}}));
    const std::uint16_t type = type_of(*f.lib, "rk_ballistic");
    SeekWorld w(*f.lib, true);
    const sim::Vec3 east = w.site.ned.east;
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    w.run(1.0);  // well past self_destruct_after_loss; support lost only after 1.5 s
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    CHECK(w.body(id).phase != wp::phase::kDead);
    CHECK(w.get<wp::MunitionGuidance>(id).phase != wp::guidance_phase::kBallistic);
}

// ---- W12 P2: decoy rejection ---------------------------------------------------

namespace {

std::vector<std::pair<std::string, std::string>> decoy_edits(const char* resistance,
                                                             const char* rise,
                                                             const char* separation,
                                                             const char* fov_factor = "1.0") {
    return seeker_edits({{"target_categories", "5"},
                         {"track_rate_limit", "50.0"},
                         // As the test weapons: unfiltered, the head's own step
                         // onto a new source reads as a line-of-sight rate.
                         {"track_tau", "0.1"},
                         {"decoy_resistance", resistance},
                         {"rise_gate", rise},
                         {"separation_gate", separation},
                         {"track_fov_factor", fov_factor}});
}

// A round at 1000 m looking east, with targets and flares placed 1000 m out at
// an angle above the boresight. Heat 25 is the unit of brightness.
struct DecoyRig {
    const char* codename;
    Fixture f;
    SeekWorld w;
    sim::SimId round{};

    DecoyRig(const char* name, const std::vector<std::pair<std::string, std::string>>& edits)
        : codename(name), f(name, edits), w(*f.lib) {}

    [[nodiscard]] sim::Vec3 dir(double angle) const {
        return w.site.ned.east * std::cos(angle) - w.site.ned.down * std::sin(angle);
    }
    [[nodiscard]] sim::Vec3 at(double angle) const {
        return w.site.at(1000.0) + dir(angle) * 1000.0;
    }
    sim::Entity source(double angle, double brightness,
                       std::uint8_t category = wd::category::kDecoy) {
        return w.target(at(angle), dir(angle), 25.0 * brightness, category);
    }
    void move(sim::Entity e, double angle) {
        wd::Kinematics& kin = w.world->ecs().get<wd::Kinematics>(e);
        kin.ecef = at(angle);
        kin.attitude = w.site.attitude(dir(angle));
    }
    void light(sim::Entity e, double brightness) {
        w.world->ecs().get<wd::Signature>(e).heat = 25.0 * brightness;
    }
    // How far the head sits off the boresight, towards the flares.
    [[nodiscard]] double pull() const {
        return std::atan2(-sim::dot(seeker().los, w.site.ned.down),
                          sim::dot(seeker().los, w.site.ned.east));
    }
    void launch() { round = w.spawn(type_of(*f.lib, codename), 1000.0, w.site.ned.east, 300.0); }
    void update() { w.run(0.01); }
    [[nodiscard]] const wp::MunitionSeeker& seeker() const { return w.seeker(round); }
    [[nodiscard]] sim::SimId id(sim::Entity e) const { return w.world->ecs().sim_id(e); }
    // Signal of a unit-brightness source: tail aspect, 1000 m.
    [[nodiscard]] double unit() const { return seeker().signal; }
};

struct Seen {
    bool flare_held = false;
    double ratio = 0.0;  // the strongest contribution over the target's own signal
};

// Lock a target on the boresight, show a faint flare next to `angle`, then in
// one update light it to `brightness` and move it by `step` onto `angle`.
Seen light_flare(const std::vector<std::pair<std::string, std::string>>& edits, double brightness,
                 double angle, double step = 0.0, std::uint8_t category = wd::category::kDecoy) {
    DecoyRig r("sk_decoy", edits);
    r.source(0.0, 1.0, wd::category::kAir);
    r.launch();
    r.update();
    r.update();
    const double unit = r.unit();
    const sim::Entity flare = r.source(angle - step, 0.1 * brightness, category);
    r.update();
    r.light(flare, brightness);
    r.move(flare, angle);
    r.update();
    return {r.seeker().target == r.id(flare), r.seeker().signal / unit};
}

bool near(double a, double b) {
    return std::fabs(a - b) < 1e-3;
}

// The centroid angle of the target on the boresight and one source of relative
// weight `weight` at `angle`.
double pulled(double weight, double angle) {
    return std::atan2(weight * std::sin(angle), 1.0 + weight * std::cos(angle));
}

bool same_angle(double a, double b) {
    return std::fabs(a - b) < 1e-5;
}

}  // namespace

VIPER_TEST("seekers: the rise gate discounts a brighter decoy by the resistance") {
    // Same line of sight, so only the rise can give the flare away.
    const Seen none = light_flare(decoy_edits("0.8", "0", "0"), 10.0, 0.0);
    CHECK(none.flare_held && near(none.ratio, 10.0));
    const Seen high = light_flare(decoy_edits("0.8", "1.0", "0"), 10.0, 0.0);
    CHECK(high.flare_held && near(high.ratio, 2.0));
    const Seen mid = light_flare(decoy_edits("0.5", "1.0", "0"), 10.0, 0.0);
    CHECK(mid.flare_held && near(mid.ratio, 5.0));
    const Seen zero = light_flare(decoy_edits("0", "1.0", "0"), 10.0, 0.0);
    CHECK(zero.flare_held && near(zero.ratio, 10.0));
    const Seen beaten = light_flare(decoy_edits("0.8", "1.0", "0"), 2.0, 0.0);
    CHECK(!beaten.flare_held && near(beaten.ratio, 1.0));
    // Not a decoy: never discounted.
    const Seen air =
        light_flare(decoy_edits("0.8", "1.0", "0.05"), 2.0, 0.1, 0.01, wd::category::kAir);
    CHECK(air.flare_held && near(air.ratio, 2.0));
}

VIPER_TEST("seekers: a dim decoy that ignites stays discounted while the track lasts") {
    DecoyRig r("sk_latch", decoy_edits("0.8", "2.0", "0"));
    r.source(0.0, 1.0, wd::category::kAir);
    r.launch();
    r.update();
    const sim::Entity flare = r.source(0.1, 0.1);
    r.update();
    CHECK(same_angle(r.pull(), pulled(0.1, 0.1)));  // first sight: no history
    r.light(flare, 0.5);
    for (int i = 0; i < 5; ++i) {  // the rise, then a steady burn
        r.update();
        CHECK(same_angle(r.pull(), pulled(0.1, 0.1)));
    }
    r.move(flare, 1.5);
    r.update();
    r.move(flare, 0.1);
    r.update();
    CHECK(same_angle(r.pull(), pulled(0.5, 0.1)));  // it left: forgotten
}

VIPER_TEST("seekers: each decoy rises against its own signal") {
    DecoyRig r("sk_own", decoy_edits("1.0", "2.0", "0"));
    r.source(0.0, 1.0, wd::category::kAir);
    r.launch();
    r.update();
    r.source(0.1, 2.0);
    const sim::Entity dim = r.source(-0.1, 0.1);
    r.update();
    r.light(dim, 0.5);  // still dimmer than the target and the other flare
    for (int i = 0; i < 5; ++i) {
        r.update();
        // Only the steady bright flare pulls.
        CHECK(same_angle(r.pull(), pulled(2.0, 0.1)));
    }
}

VIPER_TEST("seekers: the rise gate trips at its size, not at any brightening") {
    // rise_gate 2.0/s over one 0.01 s update is a factor of 1.02: a flare
    // brightening by 1.01 keeps full weight, by 1.03 it is discounted.
    for (const double factor : {1.01, 1.03}) {
        DecoyRig r("sk_rise_size", decoy_edits("0.8", "2.0", "0"));
        r.source(0.0, 1.0, wd::category::kAir);
        r.launch();
        r.update();
        const sim::Entity flare = r.source(0.1, 1.0);
        r.update();  // history: the flare's signal at brightness 1.0
        r.light(flare, factor);
        r.update();
        const double weight = factor < 1.02 ? factor : factor * (1.0 - 0.8);
        CHECK(same_angle(r.pull(), pulled(weight, 0.1)));
    }
}

VIPER_TEST("seekers: the separation gate compares line-of-sight rates, not offsets") {
    DecoyRig r("sk_rate", decoy_edits("0.8", "0", "0.05"));
    r.source(0.0, 1.0, wd::category::kAir);
    r.launch();
    r.update();
    double angle = 0.005;  // 5 m from the target at 1000 m
    const sim::Entity flare = r.source(angle, 1.0);
    for (int i = 0; i < 5; ++i) {
        r.update();
        CHECK(same_angle(r.pull(), pulled(1.0, angle)));
    }
    for (int i = 0; i < 5; ++i) {
        angle += 0.001;  // 0.1 rad/s away from the track
        r.move(flare, angle);
        r.update();
        CHECK(same_angle(r.pull(), pulled(0.2, angle)));
    }
    r.w.run(1.0);  // at rest again: the separation result is not latched
    CHECK(same_angle(r.pull(), pulled(1.0, angle)));
}

VIPER_TEST("seekers: a decoy moving with the track is not separated") {
    DecoyRig r("sk_together", decoy_edits("0.8", "0", "0.05"));
    const sim::Entity t = r.source(0.0, 1.0, wd::category::kAir);
    r.launch();
    r.update();
    const sim::Entity flare = r.source(0.005, 1.0);
    r.update();
    r.w.run(0.5);
    double angle = 0.0;
    double rate = 0.0;
    for (int i = 0; i < 50; ++i) {
        rate += 0.002;  // both speed up to 0.1 rad/s, gently enough to stay matched
        angle += rate * 0.01;
        r.move(t, angle);
        r.move(flare, angle + 0.005);
        r.update();
        CHECK(same_angle(r.pull(), angle + pulled(1.0, 0.005)));
    }
}

VIPER_TEST("seekers: both gates tripping discount once") {
    const Seen both = light_flare(decoy_edits("0.8", "1.0", "0.05"), 10.0, 0.1, 0.01);
    CHECK(both.flare_held && near(both.ratio, 2.0));
    const Seen moved = light_flare(decoy_edits("0.8", "0", "0.05"), 2.0, 0.1, 0.01);
    CHECK(!moved.flare_held && near(moved.ratio, 1.0));
}

VIPER_TEST("seekers: a steady bright decoy is not discounted by the rise gate") {
    DecoyRig r("sk_steady", decoy_edits("0.8", "2.0", "0"));
    r.source(0.0, 1.0, wd::category::kAir);
    r.launch();
    r.update();
    r.source(0.1, 2.0);
    for (int i = 0; i < 5; ++i) {
        r.update();
        CHECK(same_angle(r.pull(), pulled(2.0, 0.1)));
    }
}

VIPER_TEST("seekers: the field of view shrinks in Track only") {
    for (const char* factor : {"1.0", "0.5"}) {
        DecoyRig r("sk_shrink", decoy_edits("0", "0", "0", factor));
        const sim::Entity t = r.source(0.4, 1.0, wd::category::kAir);
        r.launch();
        r.update();
        CHECK(r.seeker().state == wp::seeker_state::kTrack);  // Search: the full 0.5 rad
        r.update();
        r.move(t, 0.8);  // 0.4 rad off the head
        r.update();
        const bool shrunk = std::string(factor) == "0.5";
        CHECK(r.seeker().state == (shrunk ? wp::seeker_state::kOff : wp::seeker_state::kTrack));
        CHECK(r.seeker().loss_cause == (shrunk ? wp::loss_cause::kFov : wp::loss_cause::kNone));
    }
}

VIPER_TEST("seekers: a Memory re-acquisition needs the target inside the Track view") {
    auto edits = decoy_edits("0", "0", "0", "0.5");
    edits.emplace_back("memory_time", "0.4");
    edits.emplace_back("reacquire_time", "0.1");
    DecoyRig r("sk_reacq_view", edits);
    const sim::Entity t = r.source(0.0, 1.0, wd::category::kAir);
    r.launch();
    r.update();
    r.move(t, 0.4);  // inside the Search view, outside the Track view
    r.update();
    CHECK(r.seeker().state == wp::seeker_state::kMemory);
    r.w.run(0.2);
    CHECK(r.seeker().state == wp::seeker_state::kMemory);
    r.move(t, 0.2);
    r.update();
    CHECK(r.seeker().state == wp::seeker_state::kTrack);
}

VIPER_TEST("seekers: Search applies no gates, a flare in view before lock is locked") {
    DecoyRig r("sk_prelock", decoy_edits("0.8", "1.0", "0.05"));
    r.source(0.0, 1.0, wd::category::kAir);
    const sim::Entity flare = r.source(0.1, 2.0);
    r.launch();
    r.update();
    CHECK(r.seeker().state == wp::seeker_state::kTrack);
    CHECK(r.seeker().target == r.id(flare));
}

VIPER_TEST("seekers: losing the track while a decoy holds the head records kDecoy") {
    enum class End : std::uint8_t { LeavesView, BurnsOut };
    for (const End end : {End::LeavesView, End::BurnsOut}) {
        auto edits = decoy_edits("0", "0", "0");
        edits.emplace_back("memory_time", "0.2");
        DecoyRig r("sk_cause", edits);
        const sim::Entity t = r.source(0.0, 1.0, wd::category::kAir);
        r.launch();
        r.update();
        const sim::Entity flare = r.source(0.0, 10.0);
        r.update();
        CHECK(r.seeker().decoy_contributor == r.id(flare));
        r.move(t, 1.5);
        if (end == End::LeavesView) {
            r.move(flare, 1.5);
        } else {
            r.w.world->ecs().destroy(flare);
        }
        r.update();
        CHECK(r.seeker().state == wp::seeker_state::kMemory);
        CHECK(r.seeker().loss_cause == wp::loss_cause::kDecoy);
        CHECK(!r.seeker().decoy_contributor.valid());
        CHECK(!r.seeker().decoys.id[0].valid());
        r.w.run(0.3);
        CHECK(r.seeker().state == wp::seeker_state::kOff);
        CHECK(r.seeker().loss_cause == wp::loss_cause::kDecoy);
    }
}

// W13 P2: semi-active and anti-radiation seekers.
namespace {
std::vector<std::pair<std::string, std::string>> semi_edits(
    const std::vector<std::pair<std::string, std::string>>& extra = {}) {
    std::vector<std::pair<std::string, std::string>> e = {
        {"@guidance", "midcourse_pronav"},
        {"@seeker", "radar_semi_active"},
        {"field_of_view", "0.5"},
        {"gimbal_limit", "0.5"},
        {"track_rate_limit", "2.0"},
        {"target_categories", "1"},
        {"eject_speed", "0"},
        {"nav_gain", "4"},
        {"radar_reference_range", "10000"},
        {"radar_reference_rcs", "1"},
        {"search_half_angle", "0.3"},
        {"search_time", "0.5"},
        {"memory_time", "0.5"},
        {"reacquire_time", "0.1"},
        {"support_interval", "0.5"},
        {"activation_range", "9000"},
    };
    for (const auto& [key, value] : extra) {
        bool found = false;
        for (auto& kv : e) {
            if (kv.first == key) {
                kv.second = value;
                found = true;
            }
        }
        if (!found) {
            e.emplace_back(key, value);
        }
    }
    return e;
}
std::vector<std::pair<std::string, std::string>> ar_edits(
    const std::vector<std::pair<std::string, std::string>>& extra = {}) {
    std::vector<std::pair<std::string, std::string>> e = {
        {"@guidance", "fixed_point"},
        {"@seeker", "anti_radiation"},
        {"field_of_view", "0.5"},
        {"gimbal_limit", "0.5"},
        {"track_rate_limit", "2.0"},
        {"target_categories", "1"},
        {"eject_speed", "0"},
        {"nav_gain", "4"},
        {"radar_reference_range", "10000"},
        {"radar_reference_rcs", "1"},
        {"search_half_angle", "0.3"},
        {"search_time", "0.5"},
        {"memory_time", "0.5"},
        {"reacquire_time", "0.1"},
        {"support_interval", "0"},
        {"inertial_drift", "10"},
    };
    for (const auto& [key, value] : extra) {
        bool found = false;
        for (auto& kv : e) {
            if (kv.first == key) {
                kv.second = value;
                found = true;
            }
        }
        if (!found) {
            e.emplace_back(key, value);
        }
    }
    return e;
}
// An illuminator / emitter entity: Kinematics + Emitter + Designation.
sim::Entity emitter_entity(SeekWorld& w, const sim::Vec3& ecef, const sim::Vec3& nose,
                           std::uint8_t kind = wd::emitter::kTrackRadar, bool on = true,
                           double power = 1.0) {
    const sim::Entity e = w.world->ecs().create<wd::Kinematics, wd::Emitter, wd::Designation>();
    wd::Kinematics& k = w.world->ecs().get<wd::Kinematics>(e);
    k.ecef = ecef;
    k.attitude = w.site.attitude(nose);
    wd::Emitter& em = w.world->ecs().get<wd::Emitter>(e);
    em.kind = kind;
    em.on = on ? 1 : 0;
    em.power = power;
    em.boresight_body = {1.0, 0.0, 0.0};
    em.beam_half_angle = 0.5;
    em.gimbal_limit = 0.5;
    return e;
}
}  // namespace

VIPER_TEST("semi-active seeker: locks only under illumination, passive range") {
    const Fixture f("sa_illum", semi_edits());
    const std::uint16_t type = type_of(*f.lib, "sa_illum");
    SeekWorld w(*f.lib);
    const sim::Vec3 east = w.site.ned.east;
    const sim::Entity t = radar_target(w, w.site.at(1000.0) + east * 4000.0, east);
    const sim::Entity illum =
        emitter_entity(w, w.site.at(1000.0) + w.site.ned.north * 1000.0, east);
    wd::Designation& des = w.world->ecs().get<wd::Designation>(illum);
    des.target = w.world->ecs().sim_id(t);
    des.kind = wd::designation::kIlluminate;
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    w.world->ecs().get<wp::MunitionGuidance>(w.entity(id)).aim_point =
        w.world->ecs().get<wd::Kinematics>(t).ecef;
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(w.seeker(id).range == 0.0);
    CHECK(w.seeker(id).closing == -1.0);
    // Illumination off: Memory with kSupportLost, then Off with it.
    des.kind = wd::designation::kNone;
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSupportLost);
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kOff; }));
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSupportLost);
    // No illumination from the start: never locks.
    SeekWorld w2(*f.lib);
    radar_target(w2, w2.site.at(1000.0) + east * 4000.0, east);
    const sim::SimId id2 = w2.spawn(type, 1000.0, east, 300.0);
    w2.run(0.1);
    CHECK(w2.seeker(id2).state == wp::seeker_state::kSearch);
}

VIPER_TEST("semi-active seeker: bistatic geometry gates detection") {
    const Fixture f("sa_bistatic", semi_edits());
    const std::uint16_t type = type_of(*f.lib, "sa_bistatic");
    const auto attempt = [&](double illum_east) {
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        const sim::Entity t = radar_target(w, w.site.at(1000.0) + east * 4000.0, east);
        const sim::Entity illum = emitter_entity(w, w.site.at(1000.0) + east * illum_east, east);
        wd::Designation& des = w.world->ecs().get<wd::Designation>(illum);
        des.target = w.world->ecs().sim_id(t);
        des.kind = wd::designation::kIlluminate;
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->ecs().get<wp::MunitionGuidance>(w.entity(id)).aim_point =
            w.world->ecs().get<wd::Kinematics>(t).ecef;
        w.world->step();
        return w.seeker(id).state;
    };
    CHECK(attempt(0.0) == wp::seeker_state::kTrack);        // legs 4 km + 4 km
    CHECK(attempt(200000.0) == wp::seeker_state::kSearch);  // one leg ~200 km
}

VIPER_TEST("anti-radiation seeker: main beam locks, sidelobe and off do not") {
    const Fixture f("ar_beam", ar_edits());
    const std::uint16_t type = type_of(*f.lib, "ar_beam");
    const auto attempt = [&](bool on, const sim::Vec3& nose) {
        SeekWorld w(*f.lib);
        const sim::Vec3 east = w.site.ned.east;
        emitter_entity(w, w.site.at(1000.0) + east * 6000.0, nose, wd::emitter::kTrackRadar, on);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        return w.seeker(id);
    };
    const sim::Vec3 east = Site{}.ned.east;
    CHECK(attempt(true, east * -1.0).state == wp::seeker_state::kTrack);    // main beam on receiver
    CHECK(attempt(true, east).state == wp::seeker_state::kSearch);          // sidelobe only
    CHECK(attempt(false, east * -1.0).state == wp::seeker_state::kSearch);  // off
}

VIPER_TEST("anti-radiation seeker: Track writes aim_point; quiet enters Memory (kSignal)") {
    const Fixture f("ar_memory", ar_edits());
    const std::uint16_t type = type_of(*f.lib, "ar_memory");
    SeekWorld w(*f.lib);
    const sim::Vec3 east = w.site.ned.east;
    const sim::Vec3 emitter_pos = w.site.at(1000.0) + east * 6000.0;
    const sim::Entity em = emitter_entity(w, emitter_pos, east * -1.0);
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(w.seeker(id).range == 0.0);
    CHECK(w.seeker(id).closing == -1.0);
    CHECK(sim::norm(w.get<wp::MunitionGuidance>(id).aim_point - emitter_pos) < 1e-9);
    w.world->ecs().get<wd::Emitter>(em).on = 0;
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSignal);
    // Memory never expires to Off.
    w.run(1.0);
    CHECK(w.seeker(id).state == wp::seeker_state::kMemory);
    // Back on: re-acquires.
    w.world->ecs().get<wd::Emitter>(em).on = 1;
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kTrack; }));
}

VIPER_TEST("semi-active seeker: emitter off alone (designation kept) loses support") {
    const Fixture f("sa_illum_off", semi_edits());
    const std::uint16_t type = type_of(*f.lib, "sa_illum_off");
    SeekWorld w(*f.lib);
    const sim::Vec3 east = w.site.ned.east;
    const sim::Entity t = radar_target(w, w.site.at(1000.0) + east * 4000.0, east);
    const sim::Entity illum =
        emitter_entity(w, w.site.at(1000.0) + w.site.ned.north * 1000.0, east);
    wd::Designation& des = w.world->ecs().get<wd::Designation>(illum);
    des.target = w.world->ecs().sim_id(t);
    des.kind = wd::designation::kIlluminate;
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    w.world->ecs().get<wp::MunitionGuidance>(w.entity(id)).aim_point =
        w.world->ecs().get<wd::Kinematics>(t).ecef;
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    // Only the emitter goes off: the designation is still present.
    w.world->ecs().get<wd::Emitter>(illum).on = 0;
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSupportLost);
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kOff; }));
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kSupportLost);
}

VIPER_TEST("anti-radiation Memory holds the head and re-acquires when the emitter returns") {
    const Fixture f("ar_memory_hold", ar_edits());
    const std::uint16_t type = type_of(*f.lib, "ar_memory_hold");
    SeekWorld w(*f.lib);
    const sim::Vec3 east = w.site.ned.east;
    const sim::Entity em = emitter_entity(w, w.site.at(1000.0) + east * 6000.0, east * -1.0);
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    // A large held rate would drift the axis out of the beam if Memory coasted.
    const sim::Vec3 held_axis = w.seeker(id).axis;
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
    sk.los_rate = w.site.ned.north * 0.5;
    w.world->ecs().get<wd::Emitter>(em).on = 0;
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
    w.run(0.5);
    CHECK(w.seeker(id).state == wp::seeker_state::kMemory);
    CHECK(sim::norm(w.seeker(id).axis - held_axis) < 1e-9);
    w.world->ecs().get<wd::Emitter>(em).on = 1;
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kTrack; }));
}

VIPER_TEST("semi-active seeker: Memory expiry keeps the entry cause") {
    const Fixture f("sa_expiry_cause", semi_edits({{"radar_notch_speed", "50"},
                                                   {"radar_filter_without_clutter", "1"}}));
    const std::uint16_t type = type_of(*f.lib, "sa_expiry_cause");
    SeekWorld w(*f.lib);
    const sim::Vec3 east = w.site.ned.east;
    const sim::Entity t = radar_target(w, w.site.at(1000.0) + east * 4000.0, east, east * 200.0);
    const sim::Entity illum =
        emitter_entity(w, w.site.at(1000.0) + w.site.ned.north * 1000.0, east);
    wd::Designation& des = w.world->ecs().get<wd::Designation>(illum);
    des.target = w.world->ecs().sim_id(t);
    des.kind = wd::designation::kIlluminate;
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    w.world->ecs().get<wp::MunitionGuidance>(w.entity(id)).aim_point =
        w.world->ecs().get<wd::Kinematics>(t).ecef;
    w.world->step();
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    // Beam: radial speed under the notch, so the Track breaks on the notch.
    w.world->ecs().get<wd::Kinematics>(t).velocity = w.site.ned.north * 200.0;
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kNotch);
    // Expiry goes Off with the entry cause, not kSupportLost.
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kOff; }));
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kNotch);
}

VIPER_TEST("anti-radiation seeker: loss cause is kFov or kMasked, not kSignal") {
    RidgeGround ridge;
    {
        const Site site;
        ridge.base = site.at(0.0) + site.ned.east * 2000.0;
        ridge.normal = site.ned.east;
        ridge.ridge_height = 800.0;
    }
    const Fixture f("ar_causes", ar_edits());
    const std::uint16_t type = type_of(*f.lib, "ar_causes");
    const sim::Vec3 east = Site{}.ned.east;
    {
        SeekWorld w(*f.lib, false, 21, &ridge);
        const sim::Entity em = emitter_entity(w, w.site.at(1000.0) + east * 6000.0, east * -1.0);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        w.world->ecs().get<wd::Kinematics>(em).ecef =
            w.site.at(1000.0) + w.site.ned.north * 1000.0;  // 90 deg off the axis
        CHECK(w.step_until(
            [&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
        CHECK(w.seeker(id).loss_cause == wp::loss_cause::kFov);
    }
    {
        SeekWorld w(*f.lib, false, 21, &ridge);
        const sim::Entity em = emitter_entity(w, w.site.at(1000.0) + east * 1000.0, east * -1.0);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        // Move the emitter low behind the ridge: line of sight breaks.
        w.world->ecs().get<wd::Kinematics>(em).ecef = w.site.at(200.0) + east * 3000.0;
        CHECK(w.step_until(
            [&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
        CHECK(w.seeker(id).loss_cause == wp::loss_cause::kMasked);
    }
}

VIPER_TEST("anti-radiation: laser kind, launcher, and intended-in-Track") {
    const Fixture f("ar_prefs", ar_edits());
    const std::uint16_t type = type_of(*f.lib, "ar_prefs");
    const sim::Vec3 east = Site{}.ned.east;
    // kLaser is not a radar emitter.
    {
        SeekWorld w(*f.lib);
        emitter_entity(w, w.site.at(1000.0) + east * 6000.0, east * -1.0, wd::emitter::kLaser);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    }
    // The launcher is excluded even when it is the strongest emitter.
    {
        SeekWorld w(*f.lib);
        const sim::Entity launcher_em =
            emitter_entity(w, w.site.at(1000.0) + east * 2000.0, east * -1.0);
        const sim::SimId id =
            w.spawn(type, 1000.0, east, 300.0, {}, w.world->ecs().sim_id(launcher_em));
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    }
    // In Track, an intended emitter above threshold is preferred over the held one.
    {
        SeekWorld w(*f.lib);
        const sim::Entity near_em =
            emitter_entity(w, w.site.at(1000.0) + east * 6000.0, east * -1.0);
        const sim::Entity far_em =
            emitter_entity(w, w.site.at(1000.0) + east * 8000.0, east * -1.0);
        const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
        w.world->step();
        CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
        CHECK(w.seeker(id).target == w.world->ecs().sim_id(near_em));
        wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
        sk.intended = w.world->ecs().sim_id(far_em);
        CHECK(w.step_until(
            [&](sim::Tick) { return w.seeker(id).target == w.world->ecs().sim_id(far_em); }));
    }
}

VIPER_TEST(
    "anti-radiation guidance: ProNav in Track, drifted fixed point in Memory, no ballistic") {
    const Fixture f("ar_guidance", ar_edits());
    const std::uint16_t type = type_of(*f.lib, "ar_guidance");
    SeekWorld w(*f.lib, true);
    w.run(1.1);  // advance the tick so a 1 s Memory entry can be in the past
    const sim::Vec3 east = w.site.ned.east;
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    const sim::Vec3 aim = w.site.at(1000.0) + east * 6000.0;
    auto& g = w.world->ecs().get<wp::MunitionGuidance>(w.entity(id));
    g.aim_point = aim;
    g.drift_direction = w.site.ned.north;
    const wp::Guidance& gd = (*f.lib)[type].guidance;
    const sim::Vec3 down = w.env.down(w.body(id).s.ecef);

    // Track: ProNav on the held track.
    {
        wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
        sk.state = wp::seeker_state::kTrack;
        sk.los = east;
        sk.los_rate = w.site.ned.north * 0.1;
        sk.range = 0.0;
        sk.closing = -1.0;
        sk.state_since_tick = static_cast<std::uint32_t>(w.world->tick());
        const sim::Vec3 expected = wp::pronav_accel(gd, sk, w.body(id).s.velocity, down);
        w.guidance->step(*w.world);
        CHECK(w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kTerminal);
        CHECK(sim::norm(w.get<wp::MunitionGuidance>(id).accel_command - expected) < 1e-9);
    }
    // Memory (past memory_time): drifted fixed point, not ballistic.
    {
        wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
        sk.state = wp::seeker_state::kMemory;
        sk.state_since_tick =
            static_cast<std::uint32_t>(w.world->tick()) - sim::kBaseRateHz;  // 1 s ago
        w.guidance->step(*w.world);
        const wp::MunitionGuidance& out = w.get<wp::MunitionGuidance>(id);
        CHECK(out.phase == wp::guidance_phase::kTerminal);
        CHECK(std::abs(out.drift - gd.inertial_drift * 1.0) < 1e-9);
        const sim::Vec3 expected =
            wp::fixed_point_accel(gd, aim + w.site.ned.north * (gd.inertial_drift * 1.0),
                                  w.body(id).s.ecef, w.body(id).s.velocity, down);
        CHECK(sim::norm(out.accel_command - expected) < 1e-6);
    }
    // Off with a loss cause still goes ballistic.
    {
        wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
        sk.state = wp::seeker_state::kOff;
        sk.loss_cause = wp::loss_cause::kSignal;
        sk.state_since_tick = static_cast<std::uint32_t>(w.world->tick());
        w.guidance->step(*w.world);
        CHECK(w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kBallistic);
    }
}

VIPER_TEST("spawn draws drift_direction for FixedPoint anti-radiation only") {
    const Fixture f("ar_spawn", ar_edits());
    const std::uint16_t type = type_of(*f.lib, "ar_spawn");
    SeekWorld w(*f.lib);
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    CHECK(std::abs(sim::norm(w.get<wp::MunitionGuidance>(id).drift_direction) - 1.0) < 1e-9);
    const Fixture f2("pn_spawn", seeker_edits());
    const std::uint16_t type2 = type_of(*f2.lib, "pn_spawn");
    SeekWorld w2(*f2.lib);
    const sim::SimId id2 = w2.spawn(type2, 1000.0, w2.site.ned.east, 300.0);
    CHECK(sim::norm(w2.get<wp::MunitionGuidance>(id2).drift_direction) == 0.0);
}

// ---- W16 P1: imaging seeker -------------------------------------------------
std::vector<std::pair<std::string, std::string>> imaging_edits(
    const std::vector<std::pair<std::string, std::string>>& extra = {}) {
    std::vector<std::pair<std::string, std::string>> e = {
        {"@guidance", "fixed_point"},     {"@seeker", "imaging_infrared"},
        {"field_of_view", "0.5"},         {"gimbal_limit", "0.5"},
        {"track_rate_limit", "2.0"},      {"memory_time", "0.5"},
        {"reacquire_time", "0.2"},        {"lock_time", "0"},
        {"target_categories", "3"},       {"eject_speed", "0"},
        {"imaging_sensitivity", "1"},     {"imaging_min_angle", "0.001"},
        {"imaging_background_bare", "0"}, {"imaging_search_radius", "500"},
        {"imaging_parked_speed", "5"},
    };
    for (const auto& [key, value] : extra) {
        bool found = false;
        for (auto& kv : e) {
            if (kv.first == key) {
                kv.second = value;
                found = true;
            }
        }
        if (!found) {
            e.emplace_back(key, value);
        }
    }
    return e;
}

sim::Entity ground_target(SeekWorld& w, const sim::Vec3& ecef, double size, double heat) {
    const sim::Entity e = w.world->ecs().create<wd::Kinematics, wd::Signature>();
    w.world->ecs().get<wd::Kinematics>(e).ecef = ecef;
    wd::Signature& s = w.world->ecs().get<wd::Signature>(e);
    s.size = size;
    s.heat = heat;
    s.category = wd::category::kGround;
    return e;
}

sim::SimId spawn_imaging(SeekWorld& w, std::uint16_t type, const sim::Vec3& aim) {
    const sim::SimId id = w.spawn(type, 1000.0, w.site.ned.east, 300.0);
    w.world->ecs().get<wp::MunitionGuidance>(w.entity(id)).aim_point = aim;
    return id;
}

bool locks(SeekWorld& w, sim::SimId id) {
    return w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kTrack; });
}

VIPER_TEST("imaging: a large object locks farther than a small one (min_angle)") {
    const auto tables = std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>{
        {"imaging_sun", {{-1.0, 1.0}, {1.0, 1.0}}}};
    const Fixture f("img_size", imaging_edits(), tables);
    const std::uint16_t type = type_of(*f.lib, "img_size");
    {
        SeekWorld w(*f.lib);
        const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
        ground_target(w, target, 10.0, 5.0);
        const sim::SimId id = spawn_imaging(w, type, target);
        CHECK(locks(w, id));
        CHECK(std::abs(w.seeker(id).range - sim::norm(target - w.body(id).s.ecef)) <
              0.01 * sim::norm(target - w.body(id).s.ecef));
    }
    {
        SeekWorld w(*f.lib);
        const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
        ground_target(w, target, 2.0, 5.0);
        const sim::SimId id = spawn_imaging(w, type, target);
        CHECK(!locks(w, id));
        CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    }
}

VIPER_TEST("imaging: an object on a similar-background surface locks worse than on a cold one") {
    const auto tables = std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>{
        {"imaging_sun", {{-1.0, 1.0}, {1.0, 1.0}}}};
    const Fixture cold("img_cold", imaging_edits(), tables);
    const std::uint16_t type_cold = type_of(*cold.lib, "img_cold");
    {
        SeekWorld w(*cold.lib);
        const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
        ground_target(w, target, 10.0, 5.0);
        CHECK(locks(w, spawn_imaging(w, type_cold, target)));
    }
    const Fixture similar("img_similar", imaging_edits({{"imaging_background_bare", "5"}}), tables);
    const std::uint16_t type_sim = type_of(*similar.lib, "img_similar");
    {
        SeekWorld w(*similar.lib);
        const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
        ground_target(w, target, 10.0, 5.0);
        const sim::SimId id = spawn_imaging(w, type_sim, target);
        CHECK(!locks(w, id));
        CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    }
}

VIPER_TEST("imaging: the sun-factor table scales contrast and lock range") {
    // Asymmetric, varying table: factor rises only for high positive sun
    // elevation. Two Clock epochs put the sun at +0.43 rad (16:30 UTC, factor
    // ~0.86) and -0.81 rad (10:30 UTC, factor 0.1) at the site; with heat 5
    // against background 0 and sensitivity 3 the first locks and the second
    // does not. Flipping the local-up sign in imaging_evaluate swaps the two
    // elevations and fails this test.
    const auto tables = std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>{
        {"imaging_sun", {{-1.0, 0.1}, {-0.5, 0.1}, {0.0, 0.1}, {0.5, 1.0}, {1.0, 1.0}}}};
    const Fixture f("img_sun", imaging_edits({{"imaging_sensitivity", "3"}}), tables);
    const std::uint16_t type = type_of(*f.lib, "img_sun");
    {
        SeekWorld w(*f.lib);
        wd::ensure_clock(w.world->ecs(), sim::days_since_j2000(2026, 10, 15, 16.5));
        const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
        ground_target(w, target, 10.0, 5.0);
        CHECK(locks(w, spawn_imaging(w, type, target)));
    }
    {
        SeekWorld w(*f.lib);
        wd::ensure_clock(w.world->ecs(), sim::days_since_j2000(2026, 10, 15, 10.5));
        const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
        ground_target(w, target, 10.0, 5.0);
        const sim::SimId id = spawn_imaging(w, type, target);
        CHECK(!locks(w, id));
        CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    }
}

VIPER_TEST("imaging: Search takes the candidate nearest the aim point, not the strongest") {
    const auto tables = std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>{
        {"imaging_sun", {{-1.0, 1.0}, {1.0, 1.0}}}};
    const Fixture f("img_nearest", imaging_edits(), tables);
    const std::uint16_t type = type_of(*f.lib, "img_nearest");
    SeekWorld w(*f.lib);
    const sim::Vec3 near_aim = w.site.at(0.0) + w.site.ned.east * 5000.0;
    ground_target(w, near_aim + w.site.ned.east * 200.0, 10.0, 50.0);  // far, strong, first
    const sim::Entity a = ground_target(w, near_aim, 10.0, 5.0);
    const sim::SimId id = spawn_imaging(w, type, near_aim);
    CHECK(locks(w, id));
    CHECK(w.seeker(id).target == w.world->ecs().sim_id(a));
}

VIPER_TEST("imaging: Search gates candidates by distance to the aim point") {
    const auto tables = std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>{
        {"imaging_sun", {{-1.0, 1.0}, {1.0, 1.0}}}};
    const Fixture f("img_gate", imaging_edits(), tables);
    const std::uint16_t type = type_of(*f.lib, "img_gate");
    SeekWorld w(*f.lib);
    const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
    ground_target(w, target, 10.0, 5.0);
    const sim::SimId id = spawn_imaging(w, type, target - w.site.ned.east * 600.0);
    CHECK(!locks(w, id));
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
}

VIPER_TEST("imaging: Track loss enters Memory and expires to Off") {
    const auto tables = std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>{
        {"imaging_sun", {{-1.0, 1.0}, {1.0, 1.0}}}};
    const Fixture f("img_loss", imaging_edits(), tables);
    const std::uint16_t type = type_of(*f.lib, "img_loss");
    SeekWorld w(*f.lib);
    const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
    const sim::Entity t = ground_target(w, target, 10.0, 5.0);
    const sim::SimId id = spawn_imaging(w, type, target);
    CHECK(locks(w, id));
    w.world->ecs().get<wd::Kinematics>(t).ecef = target + w.site.ned.north * 20000.0;
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kFov);
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kOff; }));
}

VIPER_TEST("imaging: Memory re-acquires the held target after reacquire_time") {
    const auto tables = std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>{
        {"imaging_sun", {{-1.0, 1.0}, {1.0, 1.0}}}};
    const Fixture f("img_reacq", imaging_edits(), tables);
    const std::uint16_t type = type_of(*f.lib, "img_reacq");
    SeekWorld w(*f.lib);
    const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
    const sim::Entity t = ground_target(w, target, 10.0, 5.0);
    const sim::SimId id = spawn_imaging(w, type, target);
    CHECK(locks(w, id));
    w.world->ecs().get<wd::Kinematics>(t).ecef = target + w.site.ned.north * 20000.0;
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kMemory; }));
    // Back in view well inside memory_time (0.5 s) and past reacquire_time
    // (0.2 s) on the next updates: the held target re-acquires to Track.
    w.world->ecs().get<wd::Kinematics>(t).ecef = target;
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kTrack; }));
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kNone);
}

VIPER_TEST("imaging: a parked Air target locks, a moving one does not") {
    const auto tables = std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>{
        {"imaging_sun", {{-1.0, 1.0}, {1.0, 1.0}}}};
    const Fixture f("img_parked", imaging_edits(), tables);
    const std::uint16_t type = type_of(*f.lib, "img_parked");
    const auto air_target = [&](SeekWorld& w, const sim::Vec3& ecef, double speed) {
        const sim::Entity e = w.world->ecs().create<wd::Kinematics, wd::Signature>();
        wd::Kinematics& k = w.world->ecs().get<wd::Kinematics>(e);
        k.ecef = ecef;
        k.velocity = w.site.ned.east * speed;
        wd::Signature& s = w.world->ecs().get<wd::Signature>(e);
        s.size = 10.0;
        s.heat = 5.0;
        s.category = wd::category::kAir;
        return e;
    };
    {
        SeekWorld w(*f.lib);
        const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
        air_target(w, target, 0.0);
        CHECK(locks(w, spawn_imaging(w, type, target)));
    }
    {
        SeekWorld w(*f.lib);
        const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
        air_target(w, target, 100.0);
        const sim::SimId id = spawn_imaging(w, type, target);
        CHECK(!locks(w, id));
        CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    }
}

VIPER_TEST("imaging guidance: ProNav on Track/Memory, fixed point otherwise") {
    const auto tables = std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>{
        {"imaging_sun", {{-1.0, 1.0}, {1.0, 1.0}}}};
    const Fixture f(
        "img_handover",
        imaging_edits(
            {{"nav_gain", "4"}, {"memory_time", "0.5"}, {"self_destruct_after_loss", "5"}}),
        tables);
    const std::uint16_t type = type_of(*f.lib, "img_handover");
    SeekWorld w(*f.lib, /*dynamics=*/true);
    w.run(1.1);  // advance the tick so a Memory entry can be in the past
    const sim::Vec3 east = w.site.ned.east;
    const sim::SimId id = w.spawn(type, 1000.0, east, 300.0);
    const sim::Vec3 aim = w.site.at(1000.0) + east * 6000.0;
    auto& g = w.world->ecs().get<wp::MunitionGuidance>(w.entity(id));
    g.aim_point = aim;
    const wp::Guidance& gd = (*f.lib)[type].guidance;
    const sim::Vec3 down = w.env.down(w.body(id).s.ecef);
    auto& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));

    // Search: fixed point on the designated point.
    sk.state = wp::seeker_state::kSearch;
    sk.state_since_tick = static_cast<std::uint32_t>(w.world->tick());
    w.guidance->step(*w.world);
    CHECK(w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kTerminal);
    CHECK(sim::norm(w.get<wp::MunitionGuidance>(id).accel_command -
                    wp::fixed_point_accel(gd, aim, w.body(id).s.ecef, w.body(id).s.velocity,
                                          down)) < 1e-9);

    // Track: ProNav on the held track.
    sk.state = wp::seeker_state::kTrack;
    sk.los = east;
    sk.los_rate = w.site.ned.north * 0.1;
    sk.closing = -1.0;
    sk.state_since_tick = static_cast<std::uint32_t>(w.world->tick());
    const sim::Vec3 track_expected = wp::pronav_accel(gd, sk, w.body(id).s.velocity, down);
    w.guidance->step(*w.world);
    CHECK(sim::norm(w.get<wp::MunitionGuidance>(id).accel_command - track_expected) < 1e-9);

    // Memory: ProNav on the decayed track (elapsed 0.25 s of memory_time 0.5 s).
    sk.state = wp::seeker_state::kMemory;
    sk.state_since_tick = static_cast<std::uint32_t>(w.world->tick()) - sim::kBaseRateHz / 4;
    wp::MunitionSeeker decayed = sk;
    decayed.los_rate = sk.los_rate * core::dm::exp(-3.0 * 0.25 / 0.5);
    const sim::Vec3 memory_expected = wp::pronav_accel(gd, decayed, w.body(id).s.velocity, down);
    w.guidance->step(*w.world);
    CHECK(w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kTerminal);
    CHECK(sim::norm(w.get<wp::MunitionGuidance>(id).accel_command - memory_expected) < 1e-9);
    CHECK(sim::norm(w.get<wp::MunitionGuidance>(id).accel_command - track_expected) > 1e-6);

    // Off with a loss cause: fixed point on the designated point, not ballistic.
    sk.state = wp::seeker_state::kOff;
    sk.loss_cause = wp::loss_cause::kFov;
    sk.state_since_tick = static_cast<std::uint32_t>(w.world->tick());
    w.guidance->step(*w.world);
    CHECK(w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kTerminal);
    CHECK(sim::norm(w.get<wp::MunitionGuidance>(id).accel_command -
                    wp::fixed_point_accel(gd, aim, w.body(id).s.ecef, w.body(id).s.velocity,
                                          down)) < 1e-9);
}

VIPER_TEST("imaging: a lost track reaching Off still flies to the designated point") {
    const auto tables = std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>{
        {"imaging_sun", {{-1.0, 1.0}, {1.0, 1.0}}}};
    const Fixture f("img_off_fixed",
                    imaging_edits({{"nav_gain", "4"}, {"self_destruct_after_loss", "5"}}), tables);
    const std::uint16_t type = type_of(*f.lib, "img_off_fixed");
    SeekWorld w(*f.lib, /*dynamics=*/true);
    const sim::Vec3 target = w.site.at(0.0) + w.site.ned.east * 5000.0;
    const sim::Entity t = ground_target(w, target, 10.0, 5.0);
    const sim::SimId id = spawn_imaging(w, type, target);
    CHECK(locks(w, id));
    w.world->ecs().get<wd::Kinematics>(t).ecef = target + w.site.ned.north * 20000.0;
    CHECK(w.step_until([&](sim::Tick) { return w.seeker(id).state == wp::seeker_state::kOff; }));
    CHECK(w.seeker(id).loss_cause == wp::loss_cause::kFov);
    // Guidance on the seeker-driven Off: fixed point, not ballistic.
    w.guidance->step(*w.world);
    const wp::Guidance& gd = (*f.lib)[type].guidance;
    const sim::Vec3 down = w.env.down(w.body(id).s.ecef);
    CHECK(w.get<wp::MunitionGuidance>(id).phase == wp::guidance_phase::kTerminal);
    CHECK(sim::norm(w.get<wp::MunitionGuidance>(id).accel_command -
                    wp::fixed_point_accel(gd, target, w.body(id).s.ecef, w.body(id).s.velocity,
                                          down)) < 1e-9);
}
