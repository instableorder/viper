// W07 P1: the fly-out predictor's acceptance (docs/plans/W07-flyout-and-launch-zone.md).
//
// The plan's acceptance for P1, and how each test meets it:
//   * trajectory reproduction — fly_out at dt = 0.0025 reproduces the LIVE
//     trajectory of an unguided test_round to within 1 mm at impact; at
//     dt = 0.02 within 5 m over a 10 km fall. "Live" is the real weapons
//     dynamics stack (spawn_munition + MunitionSystem over a flat
//     Environment, the weapons_regression / munition-test harness pattern):
//     the round is spawned, flown to ground impact, and the death position
//     compared with fly_out's impact_ecef. The predictor starts from the
//     same state (the launch-kind rule), steps with the same step_body,
//     reads the same Environment and ends on the same conditions, so at
//     the live step the two are the same arithmetic;
//   * determinism — identical inputs, bit-identical outputs (each path
//     flown twice and compared field by field);
//   * impact_point — the unguided ground crossing;
//   * the guided kinds — ProNav, MidcourseThenProNav (the loft), FixedPoint
//     and LaserHome against straight targets: sane miss and reaches, the
//     g-limit ramp wired from the definition's timing (compared against the
//     live guided stack over the ramp window), and the reaches clauses
//     (fuze trigger_radius AND min_speed AND the min_g_available floor —
//     the P1 pair plus the P2a column, each pinned by its own test).
//
// The guided fixtures are scratch copies of test_round (the Fixture pattern:
// a temp directory, weapon.csv keys edited and tables rewritten, the shipped
// data never touched — P1 must not change the data fingerprint). The live
// guided comparisons stand in a seeker with the plan's truth seeker
// (guidance_test_support.hpp): the predictor is the ideal-seeker limit, so
// the only live-vs-predictor difference is the seeker's 100 Hz zero-order
// hold — bounded and small over the short windows compared.
#include "guidance_test_support.hpp"
#include "test_harness.hpp"

#include <viper/sim/vec.hpp>
#include <viper/weapons/flyout.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>

#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

using namespace viper;
namespace wp = viper::weapons;
namespace wd = viper::world;

namespace {

// The shared guided-fixture edits: test_round's zero-lift airframe given
// lift authority and a ProNav-shaped guidance block. The numbers are the W09
// test fixtures' (invented; scratch copies): n_max 20 g, cl_alpha 8,
// alpha_max 0.5, tau 0.1 s, rate cap 800 m/s^3, gain 3, unlock 0.2 s, ramp
// 0.3 s, gravity compensation on, and a generous trigger radius for the
// predictor's ideal miss. cl_max gets lift in it (test_round's is zero).
std::vector<std::pair<std::string, std::string>> guided_edits(double unlock, double ramp,
                                                              const char* guidance_word) {
    return {
        {"@guidance", guidance_word},
        {"nav_gain", "3"},
        {"unlock_time", std::to_string(unlock)},
        {"g_ramp_time", std::to_string(ramp)},
        {"gravity_compensation", "1"},
        {"n_max", "20"},
        {"alpha_max", "0.5"},
        {"cl_alpha", "8"},
        {"autopilot_tau", "0.1"},
        {"accel_rate_limit", "800"},
        {"trigger_radius", "5"},
    };
}

const std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>> kLiftTables = {
    {"cl_max", {{0.0, 2.0}, {3.0, 1.4}}},
};

// The launch state the munition-test harness's spawn takes, built here once
// so the spawn and the predictor get the identical state (the launch-kind
// kick is part of it: fly_out applies the same rule as spawn_munition).
wp::LaunchState launch_at(const Site& site, double height, const sim::Vec3& forward, double speed) {
    wp::LaunchState ls;
    ls.ecef = site.at(height);
    ls.attitude = site.attitude(forward);
    ls.velocity = sim::normalized(forward) * speed;
    ls.launcher = sim::SimId{77};
    ls.side = 1;
    return ls;
}

// The live reference's interpolated ground crossing (owner ruling W3). Fly
// the round to death, keeping the last two samples: the one before the death
// tick (above the surface — the round dies the first tick it goes below) and
// the death state (below it, by up to one step's travel). Interpolate the
// crossing the same way fly_out does — linear between the two samples
// straddling height zero — so the acceptance compares crossing to crossing,
// not the predictor's interpolated crossing against the live raw end state
// (which sits below the surface and would make the comparison a draw from
// [0, one step's travel] — the W3 review's step-phase luck).
sim::Vec3 live_ground_crossing(GuideWorld& w, sim::SimId id, double max_s) {
    sim::Vec3 last_above{};
    sim::Vec3 last_below{};
    bool have_above = false;
    const sim::Tick end = w.world->tick() + static_cast<sim::Tick>(max_s * sim::kBaseRateHz);
    while (w.world->tick() < end) {
        w.world->step();
        const sim::Vec3 p = w.body(id).s.ecef;
        if (w.body(id).phase == wp::phase::kDead) {
            last_below = p;
            break;
        }
        last_above = p;
        have_above = true;
    }
    CHECK(have_above);  // the round died within max_s
    CHECK(w.body(id).end_reason == wp::end_reason::kGround);
    const double h0 = w.env.height_above_ground(last_above);
    const double h1 = w.env.height_above_ground(last_below);
    const double denom = h0 - h1;  // strictly positive: h0 >= 0 > h1
    const double t = denom > 0.0 ? h0 / denom : 0.0;
    return last_above + (last_below - last_above) * t;
}

}  // namespace

// --- the plan's acceptance: trajectory reproduction ---------------------------

VIPER_TEST(
    "fly-out: an unguided test_round reproduces the live trajectory to 1 mm at the live step") {
    // The live stack flies the round to ground impact (the munition-system
    // harness: spawn_munition + MunitionSystem over the flat plane, no fuze
    // system behind it, so the dynamics system owns the ground end). The
    // reference is the live trajectory's INTERPOLATED crossing (owner ruling
    // W3): at the live step fly_out and the live stack are the same
    // arithmetic, so their last two samples straddling the ground are
    // bit-identical and the interpolated crossings coincide exactly.
    GuideWorld w(library());
    const std::uint16_t type = type_of(library(), "test_round");
    const wp::LaunchState ls = launch_at(w.site, 2000.0, w.site.ned.east, 300.0);
    const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(*w.world, library(), type, ls));
    const sim::Vec3 live = live_ground_crossing(w, id, 120.0);

    // The predictor at the live step: the same dynamics, the same inputs,
    // the same end conditions — the same arithmetic, step for step.
    const wp::FlyoutResult fine =
        wp::fly_out(library()[type], w.env, ls, wp::FlyoutTarget{}, sim::kTickSeconds, 40000);
    CHECK(sim::norm(fine.impact_ecef - live) <= 1e-3);  // the plan's 1 mm at impact
    CHECK(std::abs(w.env.height_above_ground(fine.impact_ecef)) < 1.0);  // at the surface
    CHECK(fine.end == wp::end_reason::kGround);  // it ended on the ground (S5)
    // GuidanceKind::None: no engagement — the flight state is the end state.
    CHECK(!fine.reaches);
    CHECK(std::isnan(fine.miss) && std::isnan(fine.closing));
    CHECK(fine.time > 0.0 && fine.time < 60.0);
    CHECK(fine.speed > 100.0);  // it arrived fast: a ~22 s fall from 2 km
}

VIPER_TEST("fly-out: dt 0.02 reproduces a 10 km fall to within 5 m") {
    // The plan's coarse-step acceptance: a 10 km fall (the regression's
    // round 2: ~53.6 s to impact), predicted at the cue step of 0.02 s.
    // Crossing to crossing (owner ruling W3): the residual is the
    // integration error of the 0.02 s step against the live 0.0025 s step —
    // a ballistic trajectory integrated at two step sizes (test_round flies
    // no commands, so this is pure integration error, not a guidance-lag
    // effect) — not where the 0.02 s grid happens to straddle the ground;
    // that draw is interpolated away on both sides.
    GuideWorld w(library());
    const std::uint16_t type = type_of(library(), "test_round");
    const wp::LaunchState ls = launch_at(w.site, 10000.0, w.site.ned.east, 300.0);
    const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(*w.world, library(), type, ls));
    const sim::Vec3 live = live_ground_crossing(w, id, 120.0);

    const wp::FlyoutResult coarse =
        wp::fly_out(library()[type], w.env, ls, wp::FlyoutTarget{}, 0.02, 8000);
    const double err = sim::norm(coarse.impact_ecef - live);
    CHECK(err <= 5.0);  // the plan's 5 m over the 10 km fall
    CHECK(coarse.time > 30.0 && coarse.time < 80.0);
}

VIPER_TEST("fly-out: dt 0.02 reproduces a 2 km fall to within 5 m") {
    // The coarse-step counterpart of the 2 km fine reproduction above: the
    // same release, predicted at the cue step of 0.02 s. Crossing to crossing
    // (owner ruling W3), the residual is the 0.02 s step's integration error
    // against the live 0.0025 s step — measured 3.57 m, against the 10 km
    // fall's 3.74 m: the residual is set by the step size, not by the fall
    // length (a ~22 s ballistic fall from 2 km).
    GuideWorld w(library());
    const std::uint16_t type = type_of(library(), "test_round");
    const wp::LaunchState ls = launch_at(w.site, 2000.0, w.site.ned.east, 300.0);
    const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(*w.world, library(), type, ls));
    const sim::Vec3 live = live_ground_crossing(w, id, 120.0);

    const wp::FlyoutResult coarse =
        wp::fly_out(library()[type], w.env, ls, wp::FlyoutTarget{}, 0.02, 8000);
    const double err = sim::norm(coarse.impact_ecef - live);
    CHECK(err <= 5.0);  // the plan's 5 m bound; measured 3.57 m
    CHECK(coarse.time > 15.0 && coarse.time < 30.0);
}

VIPER_TEST(
    "fly-out: the unguided time of fall is the crossing's time, not the end-state age "
    "(review N6)") {
    // Review N6: for a GuidanceKind::None round the impact point is the
    // INTERPOLATED ground crossing (owner ruling W3), but `time` was the
    // END-STATE age — the age at the sample below the surface, up to one step
    // (0.02 s at the cue step) later than the crossing. W14's release cue
    // reads that time, so the time of fall was late by up to one step. The
    // fix interpolates `time` with the same crossing fraction as the impact
    // point, so the time and the impact point agree.
    //
    // This pins the interpolation directly, with no live reference. Let N be
    // the step the round crosses the ground on. A flight cut at N steps ends
    // (kSteps) at the last ABOVE-ground sample, age N*dt; the full flight's
    // time must lie inside [N*dt, (N+1)*dt) — at the crossing, a fraction
    // into step N. Without the interpolation the full flight's time would be
    // exactly (N+1)*dt, the end-state age, and the upper bound would fail (the
    // cut flight would also end on the ground, not kSteps).
    //
    // The geometry is the plan's coarse case: a 10 km fall predicted at the
    // 0.02 s cue step (the "dt 0.02 reproduces a 10 km fall" test above, which
    // pins impact_ecef to the live crossing to <= 5 m). With the impact point
    // pinned there and the time pinned here, the time of fall and the impact
    // point are the same event.
    const std::uint16_t type = type_of(library(), "test_round");
    const wp::WeaponDefinition& def = library()[type];
    Site site;
    const wd::Environment env;
    const wp::LaunchState ls = launch_at(site, 10000.0, site.ned.east, 300.0);

    const wp::FlyoutResult full = wp::fly_out(def, env, ls, wp::FlyoutTarget{}, 0.02, 8000);
    CHECK(full.end == wp::end_reason::kGround);
    const int steps = static_cast<int>(std::floor(full.time / 0.02));  // the crossing step N
    // Cut the flight at N steps: it ends above ground (kSteps) at the last
    // above-ground sample, age N * 0.02.
    const wp::FlyoutResult cut = wp::fly_out(def, env, ls, wp::FlyoutTarget{}, 0.02, steps);
    CHECK(cut.end == wp::end_reason::kSteps);
    const double t_above = cut.time;  // N * 0.02, the last above-ground age
    // The full flight's time is the crossing's time: inside the final step, at
    // the interpolated crossing — never the end-state age (N+1)*0.02.
    CHECK(full.time >= t_above);
    CHECK(full.time < t_above + 0.02);            // measured: ~0.24 of a step into it
    CHECK(full.time > 50.0 && full.time < 60.0);  // the ~53.6 s fall
}

// --- determinism ----------------------------------------------------------------

VIPER_TEST("fly-out: identical inputs give bit-identical outputs") {
    // The guided path exercises the guidance, the ramp and the
    // closest-approach tracking; the unguided one the ballistic path. Each
    // is flown twice and compared field by field: doubles with == (bit-for-
    // bit; the NaN fields with isnan on both sides), the vector with ==.
    const Fixture f("w07_det", guided_edits(0.2, 0.3, "pronav"), kLiftTables);
    const std::uint16_t type = type_of(*f.lib, "w07_det");
    const wp::WeaponDefinition& def = (*f.lib)[type];
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 300.0);
    wp::FlyoutTarget tgt;
    tgt.ecef = site.at(2000.0) + site.ned.east * 3000.0;

    const wp::FlyoutResult a = wp::fly_out(def, wd::Environment{}, ls, tgt, 0.02, 6000);
    const wp::FlyoutResult b = wp::fly_out(def, wd::Environment{}, ls, tgt, 0.02, 6000);
    CHECK(a.reaches == b.reaches);
    CHECK(a.time == b.time);
    CHECK(a.speed == b.speed);
    CHECK(a.mach == b.mach);
    CHECK(a.g_available == b.g_available);
    CHECK(a.closing == b.closing);
    CHECK(a.miss == b.miss);
    CHECK(a.impact_ecef == b.impact_ecef);
    CHECK(a.end == b.end);
    CHECK(a.reaches);  // the shared fixture: it reaches (checked in detail below)

    const wp::FlyoutResult c = wp::fly_out(library()[type_of(library(), "test_round")],
                                           wd::Environment{}, ls, wp::FlyoutTarget{}, 0.02, 6000);
    const wp::FlyoutResult d = wp::fly_out(library()[type_of(library(), "test_round")],
                                           wd::Environment{}, ls, wp::FlyoutTarget{}, 0.02, 6000);
    CHECK(c.reaches == d.reaches);
    CHECK(c.time == d.time);
    CHECK(c.speed == d.speed);
    CHECK(c.mach == d.mach);
    CHECK(c.g_available == d.g_available);
    CHECK(c.impact_ecef == d.impact_ecef);
    CHECK(c.end == d.end);
    CHECK(std::isnan(c.miss) && std::isnan(d.miss));
    CHECK(std::isnan(c.closing) && std::isnan(d.closing));
}

VIPER_TEST("fly-out: the end field reports why the flight ended") {
    // Review S5: a flight cut by max_steps was indistinguishable from one that
    // ran to its natural end (the default max_steps at a coarse dt silently
    // stops a long flight). The end field names the reason. The dynamics'
    // three ends are pinned elsewhere — ground by the reproduction test, slow
    // by the energy test — so this pins the cut-short case (kSteps), the
    // timeout, and the degenerate-input kNone.
    Site site;
    const std::uint16_t type = type_of(library(), "test_round");
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 300.0);

    // Cut short: 10 steps at the live step is 0.025 s of a ~22 s fall.
    const wp::FlyoutResult steps = wp::fly_out(library()[type], wd::Environment{}, ls,
                                               wp::FlyoutTarget{}, sim::kTickSeconds, 10);
    CHECK(steps.end == wp::end_reason::kSteps);
    CHECK(steps.time < 1.0);  // it never got going, time-wise

    // Timed out: a 1 s flight-time limit on a ~22 s fall.
    const Fixture f("w07_end_to", {{"max_flight_time", "1"}}, {}, "test_round");
    const std::uint16_t to_type = type_of(*f.lib, "w07_end_to");
    const wp::FlyoutResult timeout = wp::fly_out((*f.lib)[to_type], wd::Environment{}, ls,
                                                 wp::FlyoutTarget{}, sim::kTickSeconds, 40000);
    CHECK(timeout.end == wp::end_reason::kTimeout);
    CHECK(timeout.time > 0.9 && timeout.time < 1.1);  // ended at the limit

    // Degenerate input: no flight advanced, so no end reason.
    const wp::FlyoutResult none =
        wp::fly_out(library()[type], wd::Environment{}, ls, wp::FlyoutTarget{}, 0.0, 100);
    CHECK(none.end == wp::end_reason::kNone);
}

// --- impact_point ----------------------------------------------------------------

VIPER_TEST("fly-out: impact_point fills the ground crossing for an unguided round") {
    GuideWorld w(library());
    const std::uint16_t type = type_of(library(), "test_round");
    const wp::LaunchState ls = launch_at(w.site, 2000.0, w.site.ned.east, 300.0);
    const sim::Vec3 p = wp::impact_point(library()[type], w.env, ls);
    const wp::FlyoutResult r = wp::fly_out(library()[type], w.env, ls, wp::FlyoutTarget{});
    CHECK(p == r.impact_ecef);  // it IS fly_out with no target
    // The interpolated crossing (owner ruling W3): at the surface, not the
    // end state below it.
    CHECK(std::abs(w.env.height_above_ground(p)) < 1.0);
    CHECK(sim::dot(p - ls.ecef, w.site.ned.east) > 0.0);  // downrange of the release
    CHECK(!r.reaches);
    CHECK(std::isnan(r.miss) && std::isnan(r.closing));  // no engagement: not applicable
    CHECK(r.time > 0.0 && r.time < 60.0);
}

VIPER_TEST("fly-out: impact_point is NaN for a guided definition (it needs a target)") {
    // Review S4 / axis G: impact_point with no target is the unguided store's
    // cue. A guided definition would steer at the default target (the ECEF
    // origin, below the surface everywhere) and return a plausible-looking but
    // meaningless point; it returns NaN instead — loud, not plausible. A
    // guided round's impact point needs its target (fly_out with the real
    // target). The unguided case above still fills the crossing.
    const Fixture f("w07_ip_nan", guided_edits(0.2, 0.3, "pronav"), kLiftTables);
    const std::uint16_t type = type_of(*f.lib, "w07_ip_nan");
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 300.0);
    const sim::Vec3 p = wp::impact_point((*f.lib)[type], wd::Environment{}, ls);
    CHECK(std::isnan(p.x) && std::isnan(p.y) && std::isnan(p.z));
}

// --- the launch rule ----------------------------------------------------------------

VIPER_TEST("fly-out: the GroundTube launch kick is body-forward eject_speed (the shared rule)") {
    // Review S3: the launch-velocity rule moved into weapons_internal.hpp,
    // shared by spawn_munition and fly_out. The reproduction tests cover
    // Eject (test_round) and Rail (test_missile); this exercises fly_out's
    // GroundTube branch and checks the kick independently of the shared
    // function: a GroundTube round's fly_out must land exactly where a Rail
    // round with the kick (body forward * eject_speed) pre-added to its launch
    // velocity lands. If the GroundTube branch kicked along the wrong body
    // axis — Eject's body down, say — the two would diverge. Measured:
    // bit-identical, and the 10 m/s kick is worth 123 m of impact point.
    const Fixture gt("w07_gt", {{"@launch", "ground_tube"}, {"eject_speed", "10"}}, {},
                     "test_round");
    const Fixture rail("w07_gt_rail", {{"@launch", "rail"}, {"eject_speed", "10"}}, {},
                       "test_round");
    const std::uint16_t gt_type = type_of(*gt.lib, "w07_gt");
    const std::uint16_t rail_type = type_of(*rail.lib, "w07_gt_rail");
    Site site;
    const sim::Vec3 forward = site.ned.east;
    wp::LaunchState ls_gt;
    ls_gt.ecef = site.at(2000.0);
    ls_gt.attitude = site.attitude(forward);
    ls_gt.velocity = forward * 300.0;
    ls_gt.launcher = sim::SimId{77};
    ls_gt.side = 1;
    // The Rail reference: the same flight with the GroundTube kick pre-added.
    const double eject = (*gt.lib)[gt_type].limits.eject_speed;
    const sim::Vec3 kick = sim::rotate(ls_gt.attitude, {1.0, 0.0, 0.0}) * eject;
    wp::LaunchState ls_rail = ls_gt;
    ls_rail.velocity = ls_gt.velocity + kick;

    const wp::FlyoutResult a =
        wp::fly_out((*gt.lib)[gt_type], wd::Environment{}, ls_gt, wp::FlyoutTarget{});
    const wp::FlyoutResult b =
        wp::fly_out((*rail.lib)[rail_type], wd::Environment{}, ls_rail, wp::FlyoutTarget{});
    CHECK(a.impact_ecef == b.impact_ecef);  // the kick IS body-forward eject_speed

    // The kick is load-bearing: a Rail round without the pre-add lands short.
    const wp::FlyoutResult c =
        wp::fly_out((*rail.lib)[rail_type], wd::Environment{}, ls_gt, wp::FlyoutTarget{});
    CHECK(sim::norm(c.impact_ecef - a.impact_ecef) > 10.0);  // measured: 123 m
}

// --- the guided kinds -------------------------------------------------------------

VIPER_TEST("fly-out: ProNav on a straight target reaches with a sane miss, at both steps") {
    // A stationary target 3 km due east at the release height; the round is
    // launched level at 300 m/s with gravity compensation (the W09 fixture
    // pattern). Ideal ProNav converges: the miss is the convergence residue,
    // and reaches holds at both the live step and the predictor's cue step.
    const Fixture f("w07_pn", guided_edits(0.2, 0.3, "pronav"), kLiftTables);
    const std::uint16_t type = type_of(*f.lib, "w07_pn");
    const wp::WeaponDefinition& def = (*f.lib)[type];
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 300.0);
    wp::FlyoutTarget tgt;
    tgt.ecef = site.at(2000.0) + site.ned.east * 3000.0;

    const wp::FlyoutResult fine =
        wp::fly_out(def, wd::Environment{}, ls, tgt, sim::kTickSeconds, 20000);
    CHECK(fine.reaches);  // miss <= trigger radius (5 m) AND speed >= min_speed
    CHECK(fine.miss <= def.fuze.trigger_radius);
    CHECK(fine.miss < 1.0);         // the ideal-guidance residue is metres at most
    CHECK(fine.g_available > 0.0);  // the ramped lift limit, read from step_body
    CHECK(fine.time > 0.0 && fine.time < 60.0);
    CHECK(fine.speed > 50.0);  // it arrived with speed to spare
    // The closing at the recorded closest approach: the range rate at the
    // segment minimum (C1) — ~0 at a true minimum, and what must hold is that
    // the field is a finite number, never a NaN or an infinity.
    CHECK(std::isfinite(fine.closing));

    // The cue step: the same outcome (the ~1 % discrete-lag difference of a
    // coarser step does not change a converged pursuit).
    const wp::FlyoutResult coarse = wp::fly_out(def, wd::Environment{}, ls, tgt, 0.02, 6000);
    CHECK(coarse.reaches);
    CHECK(coarse.miss <= def.fuze.trigger_radius);
}

VIPER_TEST("fly-out: the g-limit ramp is wired from the definition's timing (vs the live sim)") {
    // body.hpp's hard constraint: without g_ramp the predicted fly-out
    // diverges from the live sim over the first unlock + g_ramp_time seconds.
    // A steep dive lands in ~1.3 s, a second or so past the ramp window
    // (unlock 0.4 s + ramp 0.6 s), so the impact point reflects the ramp's
    // shaping of the first second of flight: the predictor at the live step
    // must land where the live stack lands it, and a no-ramp variant must NOT
    // (the test has teeth). The unlock and ramp times are DISTINCT (0.4 !=
    // 0.6, review S1): with them equal, swapping the two arguments of
    // g_ramp_factor at the call site is invisible and the teeth would not bite
    // on that mutation. Measured: the predictor and the live stack agree to
    // 0.000000 m (the stationary target's seeker track is exact, so the 100 Hz
    // hold leaves no residue), the no-ramp variant lands 10.1 m away.
    const Fixture f("w07_ramp", guided_edits(0.4, 0.6, "pronav"), kLiftTables);
    const std::uint16_t type = type_of(*f.lib, "w07_ramp");
    const wp::WeaponDefinition& def = (*f.lib)[type];

    GuideWorld w(*f.lib);
    // The target: 80 m east at the release height, stationary. The truth
    // seeker stands in for the real one (the predictor's ideal lock).
    const sim::Entity target = w.world->ecs().create<wd::Kinematics>();
    wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(target);
    tk.ecef = w.site.at(400.0) + w.site.ned.east * 80.0;
    tk.velocity = {};
    TruthSeeker ts(*w.world, *f.lib);

    // A steep dive (mostly down, slightly east) at 300 m/s from 400 m: the
    // los swings fast, the command saturates the ramped limit, and the ramp
    // is what separates the predictor from a no-ramp flight.
    const sim::Vec3 forward = sim::normalized(w.site.ned.east * 0.3 + w.site.ned.down * 0.954);
    wp::LaunchState ls = launch_at(w.site, 400.0, forward, 300.0);
    ls.target = w.world->ecs().sim_id(target);
    const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(*w.world, *f.lib, type, ls));
    // Crossing to crossing (owner ruling W3): the predictor's interpolated
    // crossing against the live trajectory's interpolated crossing.
    const sim::Vec3 live = live_ground_crossing(w, id, 30.0);

    wp::FlyoutTarget tgt;
    tgt.ecef = tk.ecef;
    const wp::FlyoutResult fine =
        wp::fly_out(def, w.env, ls, tgt, sim::kTickSeconds, 800);  // 2 s: past the ground
    const double err = sim::norm(fine.impact_ecef - live);
    CHECK(err < 1.0);  // measured 0.000000 m: the stationary track is exact

    // The teeth: the same flight with the ramp time zeroed (full limit at
    // once — the same unlock gate) lands elsewhere. Without this the test
    // would pass with g_ramp never fed.
    wp::WeaponDefinition no_ramp = def;
    no_ramp.guidance.g_ramp_time = 0.0;
    const wp::FlyoutResult flat = wp::fly_out(no_ramp, w.env, ls, tgt, sim::kTickSeconds, 800);
    CHECK(sim::norm(flat.impact_ecef - fine.impact_ecef) > 1.0);  // measured 10.1 m
}

VIPER_TEST(
    "fly-out: the g-limit ramp's unsaturated regime reproduces the live sim (800 m target)") {
    // Review S2's stronger check. The 80 m ramp flight above saturates the
    // ramped limit, so it mostly tests that the predictor and the live stack
    // clamp identically. This 800 m variant keeps the command below the full
    // limit throughout: the flight is then shaped by the guidance law itself,
    // so agreement with the live stack is a reproduction check on the law, not
    // on the clamp. Measured: 0.094 m (the 100 Hz seeker hold on the rotating
    // los — the stationary 80 m case left none). The ramp does not bind here
    // (the command never approaches the limit): the no-ramp variant lands
    // within 0.03 m of the ramped one, the complement of the 80 m case's 10 m.
    const Fixture f("w07_ramp800", guided_edits(0.4, 0.6, "pronav"), kLiftTables);
    const std::uint16_t type = type_of(*f.lib, "w07_ramp800");
    const wp::WeaponDefinition& def = (*f.lib)[type];

    GuideWorld w(*f.lib);
    const sim::Entity target = w.world->ecs().create<wd::Kinematics>();
    wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(target);
    tk.ecef = w.site.at(400.0) + w.site.ned.east * 800.0;
    tk.velocity = {};
    TruthSeeker ts(*w.world, *f.lib);

    // The same steep dive as the 80 m case: it lands ~1.3 s out, far short of
    // the 800 m target, so this is an impact-point reproduction check, not a
    // closest-approach one.
    const sim::Vec3 forward = sim::normalized(w.site.ned.east * 0.3 + w.site.ned.down * 0.954);
    wp::LaunchState ls = launch_at(w.site, 400.0, forward, 300.0);
    ls.target = w.world->ecs().sim_id(target);
    const sim::SimId id = w.world->ecs().sim_id(wp::spawn_munition(*w.world, *f.lib, type, ls));
    const sim::Vec3 live = live_ground_crossing(w, id, 30.0);

    wp::FlyoutTarget tgt;
    tgt.ecef = tk.ecef;
    const wp::FlyoutResult fine =
        wp::fly_out(def, w.env, ls, tgt, sim::kTickSeconds, 800);  // 2 s: past the ground
    const double err = sim::norm(fine.impact_ecef - live);
    CHECK(err < 1.0);  // measured 0.094 m: the guidance law reproduces

    // The ramp does not bind unsaturated: zeroing the ramp time leaves the
    // flight where it was (the complement of the 80 m case's teeth).
    wp::WeaponDefinition no_ramp = def;
    no_ramp.guidance.g_ramp_time = 0.0;
    const wp::FlyoutResult flat = wp::fly_out(no_ramp, w.env, ls, tgt, sim::kTickSeconds, 800);
    CHECK(sim::norm(flat.impact_ecef - fine.impact_ecef) < 1.0);  // measured 0.03 m
}

VIPER_TEST("fly-out: MidcourseThenProNav lofts to the target and arrives faster than direct") {
    // The shipped test_missile (midcourse_pronav, loft table 0 -> 0.05 ->
    // 0.2 rad over 0 -> 4000 -> 12000 m) against a stationary target 5 km
    // east. The predictor feeds the live midcourse law the true target state
    // (the perfect-datalink limit), so the loft term is the law's own: it
    // steers at the climb angle while the range to the intercept exceeds the
    // first loft entry. The W07 P1 handover (owner ruling W1) gates the
    // midcourse->ProNav switch at the loft onset — the first POSITIVE climb
    // entry, 4000 m here (the shipped table starts at 0 rad, so the literal
    // first entry would never fire the gate): above it the lofted round flies
    // midcourse+loft, below it terminal ProNav. The target sits at 5 km —
    // outside the gate — so the loft actually engages; at exactly 4 km both
    // variants would fly the same ProNav and the contrast would be vacuous.
    // The loft-zeroed copy has no positive climb: no loft profile, ProNav
    // from unlock. Both must reach, and the lofted one must arrive first
    // (scenario 4, ideal guidance instead of the noisy live flight): measured
    // 20.35 s against 20.47 s.
    const Fixture direct("w07_loft_direct", {},
                         {{"loft", {{0.0, 0.0}, {4000.0, 0.0}, {12000.0, 0.0}}}}, "test_missile");
    const std::uint16_t lofted_type = type_of(library(), "test_missile");
    const std::uint16_t direct_type = type_of(*direct.lib, "w07_loft_direct");
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 50.0);  // rail launch
    wp::FlyoutTarget tgt;
    tgt.ecef = site.at(2000.0) + site.ned.east * 5000.0;

    const wp::FlyoutResult a =
        wp::fly_out(library()[lofted_type], wd::Environment{}, ls, tgt, sim::kTickSeconds, 40000);
    const wp::FlyoutResult b = wp::fly_out((*direct.lib)[direct_type], wd::Environment{}, ls, tgt,
                                           sim::kTickSeconds, 40000);
    CHECK(a.reaches);  // inside the fuze radius (2 m) with speed to spare
    CHECK(a.miss <= 2.0);
    CHECK(b.reaches);
    CHECK(b.miss <= 2.0);
    CHECK(a.time < b.time);  // the lofted one arrives faster (scenario 4)
    CHECK(a.g_available > 0.0);
}

VIPER_TEST(
    "fly-out: at 10 km the loft is what lets test_missile reach — the direct "
    "guide cannot (inverted-gate kill)") {
    // Review 129 asked for a longer-range loft contrast: the 5 km test above
    // reaches under both laws with a 0.6% timing margin. This is that contrast
    // at 10 km — well above the 4000 m loft gate — where the outcome itself
    // changes: the shipped midcourse+loft round reaches a stationary target and
    // the loft-zeroed copy (no positive climb, ProNav from unlock) cannot.
    //
    // Latch-aware (N1): the handover latches at the gate. A round launched
    // above the gate flies midcourse+loft until it crosses the gate, then
    // ProNav for the rest of the flight. Under an INVERTED gate — the
    // greater-than to less-or-equal mutation this test exists to kill — the
    // handover condition `range > onset` becomes `range <= onset`, false at the
    // launch range (10 km > the 4 km gate), so the round hands over immediately
    // and flies ProNav from launch: bit-identical to the loft-zeroed copy, and
    // the contrast collapses. The assertions below hold only under the correct
    // gate, which is what makes this the inverted-gate kill.
    //
    // Geometry: a 208 m/s rail launch at 2000 m against a stationary target at
    // 10 km. Measured: the lofted round reaches (miss 0.63 m, inside the 2 m
    // fuze radius with speed to spare); the direct copy misses by ~85 m. 208 m/s
    // sits mid-window — the lofted round reaches from ~205 m/s, the direct copy
    // only from ~211 m/s — so both the reaches and the miss contrast are far
    // from their edges.
    const Fixture direct("w07_loft10k_direct", {},
                         {{"loft", {{0.0, 0.0}, {4000.0, 0.0}, {12000.0, 0.0}}}}, "test_missile");
    const std::uint16_t lofted_type = type_of(library(), "test_missile");
    const std::uint16_t direct_type = type_of(*direct.lib, "w07_loft10k_direct");
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 208.0);
    wp::FlyoutTarget tgt;
    tgt.ecef = site.at(2000.0) + site.ned.east * 10000.0;  // stationary, 10 km east

    const wp::FlyoutResult a =
        wp::fly_out(library()[lofted_type], wd::Environment{}, ls, tgt, sim::kTickSeconds, 40000);
    const wp::FlyoutResult b = wp::fly_out((*direct.lib)[direct_type], wd::Environment{}, ls, tgt,
                                           sim::kTickSeconds, 40000);
    CHECK(a.reaches);        // the lofted round reaches the 10 km target
    CHECK(!b.reaches);       // ProNav-from-unlock cannot reach it
    CHECK(a.miss < b.miss);  // and it is far closer (0.6 m vs ~85 m)
}

VIPER_TEST(
    "fly-out: test_missile reaches at the cue step, stationary and head-on (segment minimum)") {
    // The C1 review: with closest approach sampled at step ends only, a
    // converged pursuit's sampled miss lands anywhere in [0, v_rel*dt/2] —
    // up to ~3 m against a stationary target (5-6 m steps at 250-300 m/s) and
    // ~5 m head-on (~10 m steps against a 250 m/s target) against test_missile's
    // 2 m trigger radius: a direct hit reports reaches == false on step phase
    // alone (measured with the old sampling: head-on at dt=0.02 misses by
    // 5.35 m and does not reach). The per-step SEGMENT minimum (the live
    // fuze's own closest_approach, fuze.hpp) sees the pass within the step:
    // both geometries reach at dt = 0.02 with a metre-level miss, and the
    // closing at the recorded minimum is the range rate at the closest point
    // — ~0 at a true minimum, never the full closure of a pass-through
    // sample (the old code recorded 232 m/s and -536 m/s there).
    const std::uint16_t type = type_of(library(), "test_missile");
    const wp::WeaponDefinition& def = library()[type];
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 50.0);  // rail launch

    // Stationary: 4 km east at the release height.
    wp::FlyoutTarget still;
    still.ecef = site.at(2000.0) + site.ned.east * 4000.0;
    const wp::FlyoutResult rs = wp::fly_out(def, wd::Environment{}, ls, still, 0.02, 4000);
    CHECK(rs.reaches);                  // miss <= 2 m trigger radius AND speed >= 200
    CHECK(rs.miss < 0.01);              // the segment minimum: measured ~1e-5 m
    CHECK(std::abs(rs.closing) < 1.0);  // ~0 at the true minimum

    // Head-on: 4 km east, flying west at 250 m/s — ~550 m/s of closure,
    // ~11 m of relative travel per step at dt=0.02: the pass happens inside a
    // step, and only the segment minimum sees it.
    wp::FlyoutTarget head_on;
    head_on.ecef = site.at(2000.0) + site.ned.east * 4000.0;
    head_on.velocity = site.ned.east * -250.0;
    const wp::FlyoutResult rh = wp::fly_out(def, wd::Environment{}, ls, head_on, 0.02, 4000);
    CHECK(rh.reaches);
    CHECK(rh.miss < 0.01);
    CHECK(std::abs(rh.closing) < 1.0);
    CHECK(rh.time > 0.0 && rh.time < 30.0);  // the head-on intercept is the sooner one
}

VIPER_TEST("fly-out: a ground-ending flight's miss is clipped at the crossing (review N4)") {
    // Review N4: the per-step closest approach is the segment minimum over
    // the WHOLE final relative segment — including the part below the
    // surface. For a round that ends on ground contact the sub-ground part
    // can hold the minimum (the round is still closing on the target at
    // impact), so the unclipped minimum would report a miss better than the
    // geometry the round achieved before impact — up to a step's travel. The
    // fix clips the segment at the ground crossing (the same interpolated
    // crossing the impact point uses, owner ruling W3), so the recorded
    // miss and time correspond to the crossing, not the sub-ground end state.
    // Air-target flights never end on the ground and are unchanged.
    //
    // The geometry: a guided round whose guidance never unlocks (unlock_time
    // far past the flight) flies ballistically — a guided kind records the
    // closest approach, but with no command it is a pure trajectory. Launched
    // from 1000 m at 300 m/s at a stationary target ON THE GROUND 4000 m out
    // — beyond the round's ballistic reach — it falls short and ends on ground
    // contact still closing on the target, so its closest approach above
    // ground is the crossing itself. Measured: the round lands 482.64 m from
    // the target; the sub-ground sliver of the final step would report
    // 481.64 m — 1.0 m better, about a step's travel at the cue step. The
    // clip reports the crossing distance, 482.64 m.
    //
    // The assertion pins the recorded miss is not better than the crossing
    // distance (the pre-crossing geometry's closest point for this
    // closing-at-impact geometry). Drop the clip and the recorded miss is
    // 481.64 m — below the crossing distance — and this fails. The recorded
    // time is the crossing time too (the clip scales it with the segment),
    // so the miss, the time and the impact point stay consistent.
    const Fixture f("w07_n4", {{"@guidance", "pronav"}, {"unlock_time", "100000"}}, {},
                    "test_round");
    const std::uint16_t type = type_of(*f.lib, "w07_n4");
    const wp::WeaponDefinition& def = (*f.lib)[type];
    Site site;
    const wd::Environment env;
    const wp::LaunchState ls = launch_at(site, 1000.0, site.ned.east, 300.0);
    wp::FlyoutTarget tgt;
    tgt.ecef = site.at(0.0) + site.ned.east * 4000.0;  // stationary, on the ground

    const wp::FlyoutResult r = wp::fly_out(def, env, ls, tgt, 0.02, 8000);
    CHECK(r.end == wp::end_reason::kGround);  // it ended on ground contact
    const double crossing = sim::norm(r.impact_ecef - tgt.ecef);
    // The recorded miss is the closest approach over the ABOVE-GROUND path:
    // for this closing-at-impact geometry that is the crossing itself, so the
    // miss is the crossing distance — never better than it (the N4 clip).
    CHECK(r.miss >= crossing - 1e-6);  // measured: miss == crossing (482.64 m)
    CHECK(r.miss > 100.0);             // it fell well short: not a near-hit
    CHECK(!r.reaches);                 // far outside the fuze radius
    // The crossing is at the surface (W3), and the recorded time is the
    // crossing time — the ballistic flight time, identical whatever the
    // target's range (the round is at impact_ecef at r.time).
    CHECK(std::abs(env.height_above_ground(r.impact_ecef)) < 1.0);
    CHECK(r.time > 14.0 && r.time < 16.0);
}

VIPER_TEST("fly-out: a turning target's course is dt-independent (the rotation turn model)") {
    // Owner ruling W2 / review W2: the target turn is a ROTATION of the
    // velocity vector (step_target), so the target's speed is preserved
    // exactly and its course cannot depend on dt. The semi-implicit Euler
    // turn this replaces grew the speed by (a*dt/v)^2/2 per step — a 9 g
    // turn at 250 m/s gains ~8 % over 60 s at dt = 0.02, 8x less at
    // 0.0025 — so the target's energy, and the predicted miss, depended on
    // the step. Measured on this geometry: the Euler model's miss differed
    // by ~16 m between the two steps (the energy gain is a property of the
    // target model, independent of the guidance law); the rotation model's
    // differs by 1.4 m — the residual is the missile's own ~1 % discrete lag
    // (W05) acting over the ~0.01 s the two steps put their closest
    // approaches apart (a straight-target control differs by 0.2 m), not the
    // target model. The turn term is also load-bearing: the same target
    // flying straight misses by 1633 m, the turning target by 371 m.
    const std::uint16_t type = type_of(library(), "test_missile");
    const wp::WeaponDefinition& def = library()[type];
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 150.0);  // rail launch

    // The r_no_escape geometry: a target 3 km east receding at 250 m/s,
    // turning at 9 g about local up (a horizontal circle of radius v^2/9g).
    wp::FlyoutTarget tgt;
    tgt.ecef = site.at(2000.0) + site.ned.east * 3000.0;
    tgt.velocity = site.ned.east * 250.0;
    tgt.turn_g = 9.0;
    tgt.turn_axis = site.ned.down * -1.0;

    const wp::FlyoutResult fine =
        wp::fly_out(def, wd::Environment{}, ls, tgt, sim::kTickSeconds, 40000);
    const wp::FlyoutResult coarse = wp::fly_out(def, wd::Environment{}, ls, tgt, 0.02, 4000);
    CHECK(std::isfinite(fine.miss) && std::isfinite(coarse.miss));
    CHECK(std::abs(fine.miss - coarse.miss) < 5.0);  // measured: 1.4 m (Euler: ~16 m)

    // The teeth against a deleted turn term: the same target flying straight
    // is a different flight entirely (measured: 1633 m vs 371 m).
    wp::FlyoutTarget straight = tgt;
    straight.turn_g = 0.0;
    const wp::FlyoutResult rs =
        wp::fly_out(def, wd::Environment{}, ls, straight, sim::kTickSeconds, 40000);
    CHECK(std::abs(fine.miss - rs.miss) > 100.0);
}

VIPER_TEST(
    "fly-out: an inclined turn axis turns slower laterally than a perpendicular "
    "one (the sine scaling, review N5)") {
    // flyout.hpp (review N5): the turn rate is about the AXIS, not about the
    // velocity-perpendicular component — the lateral acceleration is
    // turn_g * g0 * sin(angle between axis and velocity), so the model does not
    // normalise by the perpendicular speed and an inclined axis simply turns
    // slower laterally. This pins that: at the same turn_g, an axis inclined to
    // the velocity bends the target's course less than a perpendicular one.
    //
    // The turn itself (step_target) is file-local, so — as the rotation-turn
    // test above does — the effect is observed through the round's predicted
    // miss; indirect, but adequate. The axis is inclined while keeping the
    // deflection direction fixed: k(a) = cos(a)*vhat + sin(a)*up has k x v
    // pointing along up x v for every a (the component of k along v does not
    // contribute to the cross product), with magnitude proportional to sin(a).
    // a = 90 deg is the perpendicular (up) axis; a = 45 is inclined; a = 0 is
    // parallel (no lateral turn).
    //
    // Measured on this geometry (target 3 km east receding at 250 m/s, 9 g):
    // perpendicular misses by 372 m, inclined (45 deg) by 1446 m, the straight
    // control by 1633 m, and a parallel axis reproduces the straight miss. The
    // inclined axis bends the course less, so its miss sits between the no-turn
    // and perpendicular-turn misses — nearer no-turn, the sine scaling's
    // consequence.
    const std::uint16_t type = type_of(library(), "test_missile");
    const wp::WeaponDefinition& def = library()[type];
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 150.0);  // rail launch

    const sim::Vec3 vhat = site.ned.east;
    const sim::Vec3 up = site.ned.down * -1.0;
    const auto target_with = [&](const sim::Vec3& axis, double turn_g) {
        wp::FlyoutTarget t;
        t.ecef = site.at(2000.0) + site.ned.east * 3000.0;
        t.velocity = site.ned.east * 250.0;
        t.turn_g = turn_g;
        t.turn_axis = axis;
        t.turn_until = 0.0;
        return t;
    };

    const wp::FlyoutResult straight =
        wp::fly_out(def, wd::Environment{}, ls, target_with(up, 0.0), sim::kTickSeconds, 40000);
    const wp::FlyoutResult perp =
        wp::fly_out(def, wd::Environment{}, ls, target_with(up, 9.0), sim::kTickSeconds, 40000);
    // 45 deg between the velocity (east) and the perpendicular axis (up).
    const double c45 = 1.0 / std::sqrt(2.0);
    const wp::FlyoutResult inclined =
        wp::fly_out(def, wd::Environment{}, ls, target_with(vhat * c45 + up * c45, 9.0),
                    sim::kTickSeconds, 40000);
    // A parallel axis: sin 0 = 0, no lateral turn — the straight miss again.
    const wp::FlyoutResult parallel =
        wp::fly_out(def, wd::Environment{}, ls, target_with(vhat, 9.0), sim::kTickSeconds, 40000);

    CHECK(std::isfinite(straight.miss) && std::isfinite(perp.miss) &&
          std::isfinite(inclined.miss) && std::isfinite(parallel.miss));
    // The perpendicular turn is a big effect on its own (the rotation test uses
    // the same > 100 m bound).
    CHECK(std::abs(perp.miss - straight.miss) > 100.0);  // measured: 1262 m
    // The inclined axis turns slower laterally: its miss is intermediate and
    // nearer the no-turn control than the perpendicular axis's is.
    CHECK(perp.miss < inclined.miss && inclined.miss < straight.miss);  // 372 < 1446 < 1633
    // The parallel axis is no turn at all: the straight miss again.
    CHECK(std::abs(parallel.miss - straight.miss) < 0.5);  // measured: the same to rounding
}

VIPER_TEST("fly-out: turn_until ends the turn — the target turns then runs") {
    // Owner ruling W2: turn_until is the flight time after which the target
    // stops turning and runs straight — the plan's r_no_escape "turns away
    // then runs" in one field. Same geometry, two targets: one turning for
    // the whole flight (turn_until 0, the pre-field behaviour), one turning
    // for 5 s then running straight along its tangent. The two courses
    // diverge by hundreds of metres (the circler keeps coming around, the
    // runner leaves), so the predicted misses differ far beyond the fuze
    // radius — the field is read, not ignored (measured: 694 m apart) — and
    // both are finite, sane predictions.
    const std::uint16_t type = type_of(library(), "test_missile");
    const wp::WeaponDefinition& def = library()[type];
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 150.0);  // rail launch

    wp::FlyoutTarget tgt;
    tgt.ecef = site.at(2000.0) + site.ned.east * 3000.0;
    tgt.velocity = site.ned.east * 250.0;
    tgt.turn_g = 9.0;
    tgt.turn_axis = site.ned.down * -1.0;

    wp::FlyoutTarget runner = tgt;
    runner.turn_until = 5.0;

    const wp::FlyoutResult rc = wp::fly_out(def, wd::Environment{}, ls, tgt, 0.02, 4000);
    const wp::FlyoutResult rr = wp::fly_out(def, wd::Environment{}, ls, runner, 0.02, 4000);
    CHECK(std::isfinite(rc.miss) && std::isfinite(rr.miss));
    CHECK(rc.miss > 0.0 && rr.miss > 0.0);
    CHECK(std::abs(rr.miss - rc.miss) > def.fuze.trigger_radius);  // measured: ~694 m
}

VIPER_TEST(
    "fly-out: the midcourse->ProNav handover gives a sensible r_no_escape answer and is "
    "load-bearing") {
    // Owner ruling W1 / review W1: MidcourseThenProNav must hand over from
    // midcourse_accel to pronav_accel (ideal_track) — the missile's real
    // two-phase flight (datalink loft, then terminal homing). Without it the
    // predictor chases a stale intercept point (the constant-velocity
    // extrapolation of a manoeuvring target) instead of the true los rate —
    // exactly P2's r_no_escape case. The handover gate is the loft onset: the
    // first loft table entry whose climb is positive (4000 m for test_missile;
    // the shipped table starts at 0 rad, so the literal first entry would
    // never fire it). Above the gate the midcourse law flies the loft; at or
    // below it the predictor flies ProNav on the true geometry.
    //
    // The no-handover contrast is the same table with the first climb bumped
    // to 0.001 rad: onset 0, the handover never fires, midcourse to the end —
    // the pre-W1 behaviour, with a loft profile ~identical to the shipped one.
    const Fixture nohand("w07_nohand", {},
                         {{"loft", {{0.0, 0.001}, {4000.0, 0.05}, {12000.0, 0.2}}}},
                         "test_missile");
    const std::uint16_t hand_type = type_of(library(), "test_missile");
    const std::uint16_t nohand_type = type_of(*nohand.lib, "w07_nohand");
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 150.0);  // rail launch

    // Phase A — the r_no_escape geometry OUTSIDE the gate: the target turns
    // away at 5 g for 8 s then runs (turn_until), 5 km east — 1 km outside
    // the 4 km gate, so the round flies the loft phase above the gate and
    // hands over to ProNav as it closes inside (the intercept is at range
    // ~0, so the gate is necessarily crossed). It must reach with a sane
    // miss (measured 0.34 m against the 2 m radius). The midcourse-only copy
    // gives 0.39 m: with a perfect datalink the midcourse law is a good
    // predictor inside the weapon's envelope — the review's "divergence in
    // kind rather than a gross error" — so the handover's teeth are phase B.
    wp::FlyoutTarget turn_then_run;
    turn_then_run.ecef = site.at(2000.0) + site.ned.east * 5000.0;
    turn_then_run.velocity = site.ned.east * 150.0;
    turn_then_run.turn_g = 5.0;
    turn_then_run.turn_axis = site.ned.down * -1.0;  // local up: a horizontal circle
    turn_then_run.turn_until = 8.0;
    const wp::FlyoutResult a =
        wp::fly_out(library()[hand_type], wd::Environment{}, ls, turn_then_run, 0.02, 4000);
    CHECK(a.reaches);
    CHECK(a.miss < 1.0);  // measured 0.34 m
    CHECK(a.time > 0.0 && a.time < 60.0);

    // Phase B — INSIDE the gate: the handover side of the criterion. At 3 km
    // the round is below the 4000 m gate from the start: the handover version
    // flies ProNav on the true geometry from unlock; the no-handover copy
    // flies midcourse+loft to the end. Against this 9 g turning-then-running
    // target the two predictions diverge by ~239 m (measured 495 m vs 735 m):
    // the handover is load-bearing, not a no-op. Delete it (or invert the
    // criterion) and the two flights collapse onto each other (the loft
    // profiles differ by 0.001 rad at most — a sub-metre effect).
    wp::FlyoutTarget hard_turn;
    hard_turn.ecef = site.at(2000.0) + site.ned.east * 3000.0;
    hard_turn.velocity = site.ned.east * 250.0;
    hard_turn.turn_g = 9.0;
    hard_turn.turn_axis = site.ned.down * -1.0;
    hard_turn.turn_until = 8.0;
    const wp::FlyoutResult bh =
        wp::fly_out(library()[hand_type], wd::Environment{}, ls, hard_turn, 0.02, 4000);
    const wp::FlyoutResult bn =
        wp::fly_out((*nohand.lib)[nohand_type], wd::Environment{}, ls, hard_turn, 0.02, 4000);
    CHECK(std::isfinite(bh.miss) && std::isfinite(bn.miss));
    CHECK(std::abs(bh.miss - bn.miss) > 50.0);  // measured ~239 m
}

VIPER_TEST("fly-out: an energy miss does not reach (the min_speed clause bites)") {
    // A ProNav-guided test_round with min_speed raised to 290 (the munition
    // test's slow fixture): launched at 300 m/s over 9 km, drag takes it
    // under 290 in a few seconds and the flight ends Slow — the round never
    // gets near the target 3 km east. reaches must be false: the recorded
    // closest-approach speed is below min_speed (the P1 clause that bites
    // here; this fixture's min_g_available is 0, so the g clause is a
    // no-op) and the round died far short of the fuze radius.
    auto edits = guided_edits(0.2, 0.3, "pronav");
    edits.push_back({"min_speed", "290"});
    const Fixture f("w07_energy", edits, kLiftTables);
    const std::uint16_t type = type_of(*f.lib, "w07_energy");
    const wp::WeaponDefinition& def = (*f.lib)[type];
    Site site;
    const wp::LaunchState ls = launch_at(site, 9000.0, site.ned.east, 300.0);
    wp::FlyoutTarget tgt;
    tgt.ecef = site.at(9000.0) + site.ned.east * 3000.0;

    const wp::FlyoutResult r = wp::fly_out(def, wd::Environment{}, ls, tgt, 0.02, 6000);
    CHECK(!r.reaches);
    CHECK(r.speed < 290.0);  // the speed at the closest approach is below min_speed
    CHECK(r.miss > def.fuze.trigger_radius);  // and it died far short of the target
    CHECK(r.time > 0.0 && r.time < 25.0);     // the flight ends Slow, early
    CHECK(r.end == wp::end_reason::kSlow);    // ... and the end field says so (S5)
}

VIPER_TEST(
    "fly-out: inside the fuze radius but below min_speed, the round does not reach "
    "(the speed clause alone)") {
    // The energy test's round misses by distance AND speed, so dropping the
    // speed clause from reaches changes nothing there (review 129 mutation
    // 10 survived the suite; carryover 9 asks for the isolating case). Here
    // the round gets INSIDE the trigger radius — the miss is at the 1e-4 m
    // level against the 2 m radius, so the distance clause HOLDS — while its
    // speed at the closest approach is below min_speed (too slow to fuze),
    // so reaches must be false on the speed clause alone. This is the speed
    // clause's only teeth: no other suite case separates the two clauses.
    //
    // The geometry: test_missile (rocket, 4 s burn, gravity-compensated
    // midcourse->ProNav) launched at 150 m/s at a stationary target 600 m
    // east at the release height — inside the 4000 m loft gate from the
    // first step, so the round flies ProNav on the true geometry and
    // converges. min_speed is raised to 400 (the energy test's fixture-edit
    // pattern; a scratch copy, the shipped data untouched): the burn takes
    // the round through the target at ~321 m/s in ~2.5 s — inside the burn
    // (coasting_on_entry is false, so the kSlow end cannot fire before the
    // closest approach is recorded) and ~79 m/s under min_speed.
    //
    // The margins are the point (a brittle pin would be worse than none):
    // ~79 m/s of speed margin, ~1.5 s of burn-time margin, a ~20000x miss
    // margin, and both steps agree (320.9 / 321.6 m/s at the cue / live
    // step). A perturbation sweep (launch 140-160 m/s, target 550-650 m)
    // keeps every case false with 64-94 m/s of margin. Drop the speed
    // clause and this flight reports reaches == true (its miss is inside
    // the radius) — the flip the rest of the suite cannot see.
    const Fixture f("w07_slowfuze", {{"min_speed", "400"}}, {}, "test_missile");
    const std::uint16_t type = type_of(*f.lib, "w07_slowfuze");
    const wp::WeaponDefinition& def = (*f.lib)[type];
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 150.0);  // rail launch
    wp::FlyoutTarget tgt;
    tgt.ecef = site.at(2000.0) + site.ned.east * 600.0;

    const wp::FlyoutResult coarse = wp::fly_out(def, wd::Environment{}, ls, tgt, 0.02, 4000);
    const wp::FlyoutResult fine =
        wp::fly_out(def, wd::Environment{}, ls, tgt, sim::kTickSeconds, 40000);
    CHECK(!coarse.reaches);  // too slow to fuze: the speed clause denies it
    CHECK(!fine.reaches);
    CHECK(coarse.miss <= def.fuze.trigger_radius);  // inside the radius ...
    CHECK(fine.miss <= def.fuze.trigger_radius);
    CHECK(coarse.speed < def.limits.min_speed);  // ... but too slow: measured ~321 of 400
    CHECK(fine.speed < def.limits.min_speed);
}

VIPER_TEST(
    "fly-out: inside the fuze radius at speed but below the g floor, the round "
    "does not reach (the g clause alone)") {
    // The g clause's only teeth (review 134 W-1). Every other fixture in the
    // suite ships min_g_available = 0, so `g_available >= 0` always holds and a
    // mutant that DROPS the clause from reaches survives the suite whole (only
    // the >= -> <= inversion is caught, by every flight with g_available > 0).
    // This is the gap mutation round 131 closed for the speed clause (M-I,
    // commit 1e5404a); this test closes it here. The clause is load-bearing on
    // the shipped kestrel: its stationary r_max is 8214.7 m with the 2 g floor
    // and 11501.8 m without it, the boundary sitting at g_available 2.006.
    //
    // The geometry mirrors the speed-clause test's: the same converging 600 m
    // intercept on a scratch test_missile copy, but with min_speed left at its
    // shipped 200 (the speed clause HOLDS — the round crosses at ~321 m/s,
    // inside the 4 s burn) and min_g_available raised to 12 (the g clause
    // FAILS: the closest approach records g_available 5.37, the ramped lift
    // limit of a straight gravity-compensated pass). The distance clause holds
    // too (miss ~1e-4 m against the 2 m radius), so reaches must be false on
    // the g clause alone — no other suite case separates it.
    //
    // The margins are the point (a brittle pin would be worse than none):
    // ~6.6 g below the floor (5.368 / 5.378 of 12, 2.2x, both steps agreeing),
    // inside the radius by ~2 m at both steps (miss 0.0001 / 0.0004 m, 5000x+),
    // ~121 m/s of speed margin (321 of 200, 60%). The floor of 12 g is 2.2x
    // this pass's recorded g and far above the ~0.9 g of the long-coast loft
    // intercept test_missile's CSV names as its floor boundary ("any floor
    // above ~0.9 g would break it" — the reason the shipped data keeps 0, so
    // that loft intercept still counts as a reach).
    //
    // The positive control is the isolation proof: the SAME geometry on the
    // shipped test_missile (min_g_available = 0) reaches, and the two flights
    // are bit-identical (the floor is read only by the reaches clause, never
    // by the dynamics), so the verdict flip is the g clause's alone. Drop the
    // clause from fly_out and this flight reports reaches == true — the flip
    // the rest of the suite cannot see.
    const Fixture f("w07_gfloor", {{"min_g_available", "12"}}, {}, "test_missile");
    const std::uint16_t type = type_of(*f.lib, "w07_gfloor");
    const wp::WeaponDefinition& def = (*f.lib)[type];
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 150.0);  // rail launch
    wp::FlyoutTarget tgt;
    tgt.ecef = site.at(2000.0) + site.ned.east * 600.0;

    const wp::FlyoutResult coarse = wp::fly_out(def, wd::Environment{}, ls, tgt, 0.02, 40000);
    const wp::FlyoutResult fine =
        wp::fly_out(def, wd::Environment{}, ls, tgt, sim::kTickSeconds, 40000);
    CHECK(!coarse.reaches);  // below the g floor: the g clause denies it
    CHECK(!fine.reaches);
    CHECK(coarse.miss <= def.fuze.trigger_radius);  // inside the radius ...
    CHECK(fine.miss <= def.fuze.trigger_radius);
    CHECK(coarse.speed >= def.limits.min_speed);  // ... at fuze-able speed ...
    CHECK(fine.speed >= def.limits.min_speed);
    CHECK(coarse.g_available < def.limits.min_g_available);  // ... but spent: measured ~5.4 of 12
    CHECK(fine.g_available < def.limits.min_g_available);

    // The positive control: the shipped floor (0) reaches on the same geometry,
    // with the identical flight — only the verdict differs.
    const std::uint16_t shipped = type_of(library(), "test_missile");
    const wp::FlyoutResult ref =
        wp::fly_out(library()[shipped], wd::Environment{}, ls, tgt, 0.02, 40000);
    CHECK(ref.reaches);
    CHECK(coarse.miss == ref.miss);
    CHECK(coarse.speed == ref.speed);
    CHECK(coarse.g_available == ref.g_available);
}

VIPER_TEST("fly-out: FixedPoint flies to the launch-time coordinate, not to a moving target") {
    // The aim point is the target's position at launch, held fixed (the
    // designator's coordinate). Against a STATIONARY target that is the same
    // point ProNav flies to: it reaches. Against a CROSSING target the
    // coordinate is empty by the time the round gets there — the target has
    // flown hundreds of metres clear of it — while ProNav on the same
    // geometry converges and reaches (the contrast that shows the mapping is
    // not silently ProNav-on-a-moving-target).
    //
    // The airframe is test_missile, the motorised guided round. test_round's
    // drag-heavy dummy airframe bleeds 300 -> 108 m/s in a dozen seconds and
    // cannot intercept a perpendicular target at all, so on it the ProNav leg
    // of the contrast would fail for the wrong reason (energy, not the aim
    // point). test_missile holds speed (motor, min_speed 200), leaving the
    // contrast to be purely FixedPoint's stale coordinate vs ProNav's live
    // track.
    const Fixture fp("w07_fp", {{"@guidance", "fixed_point"}}, kLiftTables, "test_missile");
    const std::uint16_t fp_type = type_of(*fp.lib, "w07_fp");
    const Fixture pn("w07_fp_pn", {{"@guidance", "pronav"}}, kLiftTables, "test_missile");
    const std::uint16_t pn_type = type_of(*pn.lib, "w07_fp_pn");
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 300.0);

    // The stationary target: the aim point IS the target, so FixedPoint
    // reaches it like ProNav does (measured: miss 0.000 m).
    wp::FlyoutTarget still;
    still.ecef = site.at(2000.0) + site.ned.east * 3000.0;
    const wp::FlyoutResult rs =
        wp::fly_out((*fp.lib)[fp_type], wd::Environment{}, ls, still, sim::kTickSeconds, 20000);
    CHECK(rs.reaches);
    CHECK(rs.miss < 1.0);

    // The crossing target: 2.5 km east, flying north at 150 m/s. ProNav tracks
    // the moving target and converges (measured: miss 0.006 m, reaches).
    // FixedPoint flies to the launch-time coordinate, which the target has
    // left by ~791 m north by the time the round arrives (150 m/s over the
    // ~5 s of flight) — far outside the fuze radius, so it does not reach. The
    // margin is the target's own motion across the aim point, ~400x the
    // trigger radius: a tuning change to unlock, ramp or gain cannot collapse
    // it. (The review W4's head-on geometry missed by only ~13 m — the round
    // and the target pass through each other, so that offset was the round's
    // incidental uncorrected sag, not a geometric one, and the "chord/tangent
    // offset" explanation for it was wrong.)
    wp::FlyoutTarget cross;
    cross.ecef = site.at(2000.0) + site.ned.east * 2500.0;
    cross.velocity = site.ned.north * 150.0;
    const wp::FlyoutResult rc =
        wp::fly_out((*fp.lib)[fp_type], wd::Environment{}, ls, cross, sim::kTickSeconds, 20000);
    const wp::FlyoutResult rp =
        wp::fly_out((*pn.lib)[pn_type], wd::Environment{}, ls, cross, sim::kTickSeconds, 20000);
    CHECK(rp.reaches);  // ProNav converges on the moving target
    CHECK(rp.miss < 1.0);
    CHECK(!rc.reaches);                                       // FixedPoint does not chase it ...
    CHECK(rc.miss > (*fp.lib)[fp_type].fuze.trigger_radius);  // ... it misses by the crossing
    CHECK(rc.miss > 100.0);  // the target's motion across the aim point (measured ~791 m)
    CHECK(rc.g_available >= 0.0);
}

VIPER_TEST("fly-out: LaserHome homes on the spot; the proportional variant reaches") {
    // The spot is the target (the designator marks it). The proportional
    // variant (!bang_bang) is ProNav on the spot: it reaches the stationary
    // target like ProNav does. The bang-bang variant weaves (full command
    // inside... outside the dead band): the outcome is bounded, never a
    // plausible-looking zero.
    const Fixture lh("w07_lh", guided_edits(0.2, 0.3, "laser_home"), kLiftTables);
    const std::uint16_t lh_type = type_of(*lh.lib, "w07_lh");
    const Fixture bb(
        "w07_lh_bb",
        [] {
            auto e = guided_edits(0.2, 0.3, "laser_home");
            e.push_back({"bang_bang", "1"});
            e.push_back({"laser_dead_band", "0.08"});
            return e;
        }(),
        kLiftTables);
    const std::uint16_t bb_type = type_of(*bb.lib, "w07_lh_bb");
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 300.0);
    wp::FlyoutTarget tgt;
    tgt.ecef = site.at(2000.0) + site.ned.east * 3000.0;

    const wp::FlyoutResult r =
        wp::fly_out((*lh.lib)[lh_type], wd::Environment{}, ls, tgt, sim::kTickSeconds, 20000);
    CHECK(r.reaches);
    CHECK(r.miss < 1.0);

    const wp::FlyoutResult rb =
        wp::fly_out((*bb.lib)[bb_type], wd::Environment{}, ls, tgt, sim::kTickSeconds, 20000);
    CHECK(!std::isnan(rb.miss));
    CHECK(rb.miss < 100.0);  // the weave stays bounded; it does not "hit" by luck alone
}

// --- bounds and degenerate inputs -------------------------------------------------

VIPER_TEST("fly-out: the step bound and degenerate inputs stay bounded and honest") {
    const std::uint16_t type = type_of(library(), "test_round");
    const wp::WeaponDefinition& def = library()[type];
    Site site;
    const wp::LaunchState ls = launch_at(site, 2000.0, site.ned.east, 300.0);
    const wd::Environment env;

    // A step bound that runs out mid-flight: the result reports where the
    // prediction stopped (still airborne), not a made-up impact.
    const wp::FlyoutResult capped = wp::fly_out(def, env, ls, wp::FlyoutTarget{}, 0.02, 5);
    CHECK(std::abs(capped.time - 0.1) < 1e-9);  // 5 steps of 0.02 s
    CHECK(env.height_above_ground(capped.impact_ecef) > 0.0);
    CHECK(!capped.reaches);

    // A non-positive step or step count cannot advance a flight: the launch
    // point and nothing else, deterministically.
    const wp::FlyoutResult zero = wp::fly_out(def, env, ls, wp::FlyoutTarget{}, 0.0, 100);
    CHECK(zero.impact_ecef == ls.ecef);
    CHECK(std::isnan(zero.miss) && std::isnan(zero.closing));
    CHECK(!zero.reaches);
    const wp::FlyoutResult none = wp::fly_out(def, env, ls, wp::FlyoutTarget{}, 0.02, 0);
    CHECK(none.impact_ecef == ls.ecef);
    CHECK(std::isnan(none.miss));
    CHECK(!none.reaches);
}

// --- W07 P2a: the launch zone's acceptance ------------------------------------
//
// launch_zone (the plan's P2a) turns the predictor into the three boundaries a
// cue reads — r_max (the straight-target reach), r_no_escape (the reach against
// a target that turns away at no_escape_g and then runs) and r_min (the fuze
// arming floor) — each a fixed-iteration bisection over fly_out, so the whole
// zone is a deterministic function of its inputs. The plan's acceptance, and
// how each test meets it:
//   * determinism — identical inputs give the three boundaries bit for bit;
//   * the r_max boundary — 0.95 x r_max reaches, 1.05 x r_max does not;
//   * monotonicity — r_max grows with launch altitude and with shooter speed,
//     and is larger for a closing (head-on) target than a receding (tail-on)
//     one; r_no_escape stays below r_max;
//   * r_min — below it the round arrives ahead of its arming, above it armed.
//
// The weapon is the shipped test_missile (a scratch copy): it carries a motor —
// a 4 s burn then a coast — so the reach is set by coast energy, the drag-limited
// regime the plan's altitude monotonicity assumes, rather than the ballistic sag
// of a motorless round. It rail-launches at the carrier's velocity and already
// ships no_escape_g 9 and min_g_available 0, and its fuze arms at 0.5 s / 50 m so
// r_min is a real boundary. Only the trigger radius is widened, to keep r_max on
// the energy limit instead of on the miss clause.

namespace {

// The launch-zone fixture's edits: a copy of the shipped test_missile with two
// changes. The guidance becomes plain ProNav: test_missile's shipped
// midcourse_pronav flies a scenario loft that only converges on targets near the
// line of sight, but the launch-zone acceptance needs a round that homes on a
// beam (perpendicular) target so r_no_escape is a real boundary under r_max.
// ProNav homes on any aspect, and test_missile already carries the gravity
// compensation, g ceiling and autopilot ProNav needs. The trigger radius widens
// to 20 m: the predictor's ideal seeker leaves a metre-scale residual, and the
// shipped 2 m would park r_max on the miss clause before the coast energy runs
// out. Motor, rail launch, no_escape_g 9, min_g_available 0 and the 0.5 s / 50 m
// fuze are test_missile's own.
std::vector<std::pair<std::string, std::string>> zone_edits() {
    return {{"@guidance", "pronav"}, {"trigger_radius", "20"}};
}

// The shooter and target for a launch_zone call: the shooter at `height` over
// the site flying east at `shooter_speed`; the target `range` east of it (so the
// line of sight is east and the same for every case) moving `target_speed` along
// the unit vector `vel_dir`.
void zone_kinematics(const Site& site, double height, double shooter_speed, double range,
                     const sim::Vec3& vel_dir, double target_speed, wd::Kinematics& shooter,
                     wd::Kinematics& target) {
    shooter.ecef = site.at(height);
    shooter.velocity = site.ned.east * shooter_speed;
    shooter.attitude = site.attitude(site.ned.east);
    target.ecef = shooter.ecef + site.ned.east * range;
    target.velocity = vel_dir * target_speed;
    target.attitude = site.attitude(vel_dir);
}

// The launch state launch_zone builds internally from the shooter (rail: the
// shooter's velocity, no eject kick), so a fly_out here flies the same shot.
wp::LaunchState zone_launch(const wd::Kinematics& shooter) {
    wp::LaunchState ls;
    ls.ecef = shooter.ecef;
    ls.velocity = shooter.velocity;
    ls.attitude = shooter.attitude;
    return ls;
}

}  // namespace

VIPER_TEST("launch-zone: identical inputs give bit-identical boundaries") {
    const Fixture f("w07_zone_det", zone_edits(), {}, "test_missile");
    const wp::WeaponDefinition& def = (*f.lib)[type_of(*f.lib, "w07_zone_det")];
    Site site;
    wd::Kinematics shooter, target;
    // A beam target (north, perpendicular to the east LOS) at 50 m/s. The escape
    // turn has an axis to work with, so r_no_escape is strictly below r_max; and
    // 50 m/s is slow enough that the round converges on it at every range the
    // bisection probes. A faster beam target is missed at close range — the reach
    // predicate then stops being monotonic in range (false near, true farther
    // out, false beyond r_max) and the bracket no longer straddles, so the
    // bisection returns a boundary that is not one.
    zone_kinematics(site, 3000.0, 300.0, 8000.0, site.ned.north, 50.0, shooter, target);
    const wd::Environment env;
    const wp::LaunchZone a = wp::launch_zone(def, env, shooter, target);
    const wp::LaunchZone b = wp::launch_zone(def, env, shooter, target);
    CHECK(a.r_min == b.r_min);
    CHECK(a.r_no_escape == b.r_no_escape);
    CHECK(a.r_max == b.r_max);
    // A real zone: the arming floor under the evading ceiling under the reach.
    CHECK(a.r_min < a.r_no_escape);
    CHECK(a.r_no_escape < a.r_max);
    CHECK(a.r_max > 0.0);
}

VIPER_TEST("launch-zone: r_max is the reach boundary at 0.95 and 1.05 times") {
    const Fixture f("w07_zone_rm", zone_edits(), {}, "test_missile");
    const wp::WeaponDefinition& def = (*f.lib)[type_of(*f.lib, "w07_zone_rm")];
    Site site;
    wd::Kinematics shooter, target;
    zone_kinematics(site, 3000.0, 300.0, 8000.0, site.ned.north, 50.0, shooter, target);
    const wd::Environment env;
    const wp::LaunchZone zone = wp::launch_zone(def, env, shooter, target);
    const wp::LaunchState ls = zone_launch(shooter);

    // Just inside r_max the round reaches the beam target; just outside it does
    // not — the same fly_out the bisection asked, at the plan's 5% margins.
    wp::FlyoutTarget near_tgt;
    near_tgt.ecef = shooter.ecef + site.ned.east * (0.95 * zone.r_max);
    near_tgt.velocity = target.velocity;
    CHECK(wp::fly_out(def, env, ls, near_tgt).reaches);

    wp::FlyoutTarget far_tgt;
    far_tgt.ecef = shooter.ecef + site.ned.east * (1.05 * zone.r_max);
    far_tgt.velocity = target.velocity;
    CHECK(!wp::fly_out(def, env, ls, far_tgt).reaches);
}

VIPER_TEST("launch-zone: r_max grows with launch altitude") {
    const Fixture f("w07_zone_alt", zone_edits(), {}, "test_missile");
    const wp::WeaponDefinition& def = (*f.lib)[type_of(*f.lib, "w07_zone_alt")];
    Site site;
    const wd::Environment env;
    // A stationary target: the range limiter is the round's energy through the
    // air, so the thinner air at altitude shows up as more range without the
    // lift-versus-drag competition a manoeuvring target would add.
    const auto rmax_at = [&](double height) {
        wd::Kinematics shooter, target;
        zone_kinematics(site, height, 300.0, 8000.0, site.ned.east, 0.0, shooter, target);
        return wp::launch_zone(def, env, shooter, target).r_max;
    };
    const double low = rmax_at(2000.0);
    const double high = rmax_at(8000.0);
    CHECK(high > low);
}

VIPER_TEST("launch-zone: r_max grows with shooter speed") {
    const Fixture f("w07_zone_spd", zone_edits(), {}, "test_missile");
    const wp::WeaponDefinition& def = (*f.lib)[type_of(*f.lib, "w07_zone_spd")];
    Site site;
    const wd::Environment env;
    const auto rmax_at = [&](double speed) {
        wd::Kinematics shooter, target;
        zone_kinematics(site, 3000.0, speed, 8000.0, site.ned.east, 0.0, shooter, target);
        return wp::launch_zone(def, env, shooter, target).r_max;
    };
    CHECK(rmax_at(400.0) > rmax_at(250.0));
}

VIPER_TEST("launch-zone: r_max is larger for a closing target than a receding one") {
    const Fixture f("w07_zone_aspect", zone_edits(), {}, "test_missile");
    const wp::WeaponDefinition& def = (*f.lib)[type_of(*f.lib, "w07_zone_aspect")];
    Site site;
    const wd::Environment env;
    const auto rmax_for = [&](const sim::Vec3& vel_dir) {
        wd::Kinematics shooter, target;
        zone_kinematics(site, 3000.0, 300.0, 8000.0, vel_dir, 250.0, shooter, target);
        return wp::launch_zone(def, env, shooter, target).r_max;
    };
    // Head-on (the target flies west, toward the shooter) over tail-on (east,
    // away): the closing target is engageable at the longer range.
    CHECK(rmax_for(site.ned.east * -1.0) > rmax_for(site.ned.east));
}

VIPER_TEST("launch-zone: r_min is the fuze-arming floor") {
    const Fixture f("w07_zone_rmin", zone_edits(), {}, "test_missile");
    const wp::WeaponDefinition& def = (*f.lib)[type_of(*f.lib, "w07_zone_rmin")];
    Site site;
    wd::Kinematics shooter, target;
    zone_kinematics(site, 3000.0, 300.0, 8000.0, site.ned.north, 50.0, shooter, target);
    const wd::Environment env;
    const wp::LaunchZone zone = wp::launch_zone(def, env, shooter, target);
    CHECK(zone.r_min > 0.0);

    // reaches ignores arming (S6), so launch_zone checks it itself: at half the
    // floor the round is at its closest before the fuze has armed (a dud on
    // arrival), at double the floor it is armed. Both ranges are inside r_max,
    // so the round reaches in both cases and only the arming differs.
    const wp::LaunchState ls = zone_launch(shooter);
    const auto armed_at = [&](double range) {
        wp::FlyoutTarget t;
        t.ecef = shooter.ecef + site.ned.east * range;
        t.velocity = target.velocity;
        const wp::FlyoutResult out = wp::fly_out(def, env, ls, t);
        return wp::fuze_arms(def.fuze, out.time, range);
    };
    CHECK(!armed_at(0.5 * zone.r_min));
    CHECK(armed_at(2.0 * zone.r_min));
}

VIPER_TEST("launch-zone: an unguided definition's boundaries are NaN, not a fabricated edge") {
    // Review (straddle guard): test_round is the unguided dummy — guidance
    // none, so fly_out's reaches is never satisfied, and its impact fuze arms
    // at 0 s / 0 m, so it is armed at every range. Neither search bracket
    // straddles: reaches is false at every range of the reach bracket, and
    // "not armed" is false at every range of the arming bracket. The guard
    // reports NaN ("no boundary within the search range") rather than letting
    // the bisection converge to a bracket edge that is not a boundary. Before
    // the guard the reach boundaries came back at the reach-bracket floor
    // (~1 km) — a fabricated "the round reaches at 1 km" for a round that
    // reaches nowhere — and r_min at the arming-bracket floor (~10 m).
    const wp::WeaponDefinition& def = library()[type_of(library(), "test_round")];
    Site site;
    wd::Kinematics shooter, target;
    zone_kinematics(site, 3000.0, 300.0, 8000.0, site.ned.north, 50.0, shooter, target);
    const wd::Environment env;
    const wp::LaunchZone zone = wp::launch_zone(def, env, shooter, target);
    CHECK(std::isnan(zone.r_max));
    CHECK(std::isnan(zone.r_no_escape));
    CHECK(std::isnan(zone.r_min));
}
