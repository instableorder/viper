// The scenario runner (W08 P1): run one engagement from a text file and get
// a verdict with reasons.
//
//   viper_wpn_scenario <file.scn> [--verbose] [--trace <file>] [--acmi <file>]
//   viper_wpn_scenario --summary <out.csv> --dir <dir> [--verbose]
//
// --trace <file> (W08 P3a, the plan's Telemetry bullet: "CSV of every
// munition every 10 ticks") writes the flyout dump: one CSV row per (tick,
// live munition) every tr::kTraceEveryTicks ticks, the tuning data W18
// consumes. The columns and their units are in tests/weapons/trace_engine.hpp
// — the header-only engine the runner and the acceptance test (tests/unit/
// test_trace.cpp) both drive. The trace covers the first seed's run (the run
// the report shows) and says so on stderr when a scenario runs more seeds.
// --acmi <file> (W08 P3c, the plan's Telemetry bullet): writes the engagement
// as a Tacview ACMI file — one jet-less sample every kBaseRateHz/kRateHz ticks
// (10 Hz: the writer's kRateHz, the cadence the viper app samples at), one
// object per entity of the published list (flight::acmi_entities: type/name by
// kind, coalition/colour by side, and for the munitions speed, Mach, g and —
// for a round with a seeker — seeker state and target id as object
// properties). ACMI has no discrete-event format, so the plan's events are
// implicit in the object lifecycle: a munition's first object line is its
// launch; its removal line (-id) is its fuzing/destruction (the runner removes
// an object that was in the previous sample but is gone from the published
// list now — the seen-set pattern the viper app's acmi_objects uses; a
// munition that died in the tick the run ended in is still listed for one
// second — the corpse window — so the runner writes its removal in a final
// sample when the dump ends); and lock/lock-lost reads off the SeekerState
// property changing across samples (an unguided round has no seeker, so it
// carries neither property — honestly absent). The jet path (frame()) is NOT
// called from the runner: the runner is not the live app and has no player
// JetView pipeline, so a jet shooter scenario's jet is written as an ordinary
// object of the published list, once (never twice — frame() is not in this
// path). The file covers the first seed's run (like --trace, and it says so
// when a scenario runs more seeds); the reference time is the scenario's date,
// or the world's default epoch — the instant the headless app hardcodes — when
// the scenario names none. A failed open is a named error (exit 2), like the
// trace/summary paths. Deterministic (DR-02): fixed cadence, the published
// list sorted by id, no wall clock or RNG — two runs of a scenario produce
// byte-identical files.
//
// It builds a session::Session (the composition root the headless app uses),
// populates the shooter and the target drones (or bandits) from the scenario, fires each
// shot through the real weapons path (spawn_munition with a LaunchState built
// from the shooter's state, aimed at the target — see "Aim" below), runs the
// world headless to the end of the engagement and reports per shot: outcome
// (hit/miss), miss_distance (the closest approach of the segment geometry,
// weapons' closest_approach), reason, speed_at_end and g_available_at_end
// (the munition's state at the closest approach), lock_time and
// target_speed_loss. The `expect` lines state what the scenario asserts; the
// runner fails (exit 1) naming the scenario line when an outcome, a reason or
// a margin does not hold, or when the seeds disagree. Exit 2 is a parse or
// setup error. --summary writes one CSV row per (scenario, seed, shot) for
// the golden comparison (tools/ci/scenario_summary_check.py).
//
// The scenario format (tests/weapons/scenarios/README.md):
//
//   seed N                     the world seed of a single run (default 1)
//   seeds N                    run seeds 1..N; all verdicts must agree
//   ground flat <m>            flat ground at this height above the ellipsoid
//   ground theatre <name>      fly over data/terrain/<name>
//   date <YYYY-MM-DDTHH:MM>Z   the sim date at tick 0, UTC
//   shooter jet|drone at <lat> <lon> <alt> hdg <deg> <speed> side <blue|red>
//   target drone at bearing <deg> from shooter <dist> <alt> hdg <deg> <speed> side <blue|red>
//   target drone at <lat> <lon> <alt> hdg <deg> <speed> side <blue|red>
//                              either drone form may end with `health <x>`
//                              (the drone data's health otherwise)
//   target bandit at bearing <deg> from shooter <dist> <alt> hdg <deg> <speed> side red [weave]
//   target bandit at <lat> <lon> <alt> hdg <deg> <speed> side red [weave]
//                              the bandit's side is data-driven (its signature
//                              is always hostile); it flies straight, or weaves
//                              (add `weave`, or `weave <period_s>` for a
//                              specific period): its heading oscillates ±30°
//                              around the spawn heading, switching every half
//                              period
//   target emitter at bearing <deg> from shooter <dist> <alt> side <blue|red>
//                              a stationary ground radar (switch it with
//                              `emitter`)
//   target jet at <lat> <lon> <alt> hdg <deg> <speed> side <blue|red>
//                              the real jet as defender (W15, flat ground
//                              only); `health <x>` as for drones. Its script
//                              is the jet pilot's (jet_pilot.hpp)
//   target script <leg> ; <leg> ; ...     the legs of the last target
//   shooter script <leg> ; <leg> ; ...    the legs of a drone shooter
//   shoot <weapon> at t=<s> from shooter at target
//   shoot <weapon> at edge <frac> from shooter at target
//   expect <hit|miss> [memory] [reason <a>|<b>] [margin
//   miss><N>|closure<<N>|drift><N>|silence><N>[,...]]
//
// SI units unless a suffix says otherwise: lengths bare = m (m, km, ft, nm),
// speeds bare = m/s (kt), durations bare = s ("30s" or "for 30s"). Angles are
// always degrees — a heading in radians would be unreadable in a scenario
// file, which is the one place the plan's "SI unless a suffix" rule yields to
// its own example ("hdg 090"). `seeds N` supersedes `seed N`. `shoot ... at
// target` aims at the most recently declared target; `expect` lines pair with
// `shoot` lines in order (an expect with no shoot is a parse error; a shoot
// with no expect is reported but not asserted). `site` shooters are W15: a
// parse error here, named.
//
// Reasons come from state the sim already logs, plus the munition's
// MunitionDebug counters (W08 P4 — the plan's per-tick debug component:
// saturated-g ticks, minimum closing speed, lock-loss cause; the runner
// reads them for `overload` and for the lost-target refinement). The
// derivation is one implementation in tests/weapons/reason_engine.hpp — the
// header-only engine the runner and the acceptance test (tests/unit/
// test_reason.cpp) both drive — and the ordering is documented there; in
// brief:
//
//   hit      the target's Health is dead and the damage log holds a burst of
//            this shot on this target (a drone that crashed on its own is a
//            miss, not a hit)
//   none     a hit: no miss to explain
//   slow     the munition ended by kSlow (below its min_speed)
//   lost_target  the kLostTarget end. W08 P4 refines it with the debug
//            component's lock-loss cause when the component is present: the
//            seeker's recorded kFov reads as fov (the target left the
//            seeker's view), its kMasked as masked (terrain broke the line
//            of sight), its kSun as sun (W10b P6: the sun's pull dragged the
//            head off). kSignal refines nothing — it does not say which
//            weakness lost the lock. W13 P3 adds kNotch as notch,
//            kSupportLost as support_lost and kRange as range. kNone, or
//            an absent component, leaves the raw name.
//   dud, steps   the kDud and kSteps ends, under their raw names
//   overload  W08 P4: the debug component's saturated-g ticks at or above
//            the threshold (kOverloadSaturatedTicks, one second at 400 Hz)
//            — the round wanted more g than the airframe had for longer
//            than that. Before the energy heuristic: the counters are the
//            sharper diagnosis of an energy-family miss. Not for an in-air
//            fuze: a kFuzed end without a ground impact reports fuze, not
//            overload (it burst; g was not what failed).
//   energy   it never closed (the range never fell: the best closing rate
//            over the flight was not positive) or it was too slow at the
//            closest approach (under 100 m/s — kTooSlowAtCaMs)
//   ground   it hit the ground (a GroundImpact event, or the dynamics'
//            kGround end)
//   timeout  the dynamics' kTimeout end (max_flight_time)
//   fuze     it burst in the air (kFuzed without a ground impact) and the
//            target survived the burst — even if g saturated: an in-air
//            fuze reports fuze, never overload
//   unfinished  a round still flying at the tick cap
//
// The raw ends come before the heuristics (P1 review W4: a lost-target or
// dud round that never closed is reported as itself, not folded into
// energy). An `expect` naming a reason the runner cannot derive at all
// is reported as such — the runner prints the
// closest derivable reason it has and fails the reason check; it never fakes
// one. A munition without the debug component (an older save) derives
// exactly as it did before the component existed.
//
// lock_time counts the ticks the munition's MunitionSeeker sat in Track
// (the component holds no accumulated track time, and state_since_tick
// resets on every change, so the runner counts; a round with no seeker
// reports 0). target_speed_loss is the target's spawn speed minus its speed
// at the tick the munition's flight ended — what the defence cost the
// defender, including a crash (a crashed drone is stopped, so the loss is
// the whole speed; read it with the outcome in mind).
//
// Aim: the scenario says the shot is "at target", so the release is aimed at
// the target — launch attitude body x on the line of sight, roll as level as
// it goes. That is what a designated release does (the F16 release path
// refuses a seeker round with no designated target until W10b); the runner
// builds the LaunchState itself because the scenario format carries no
// stations, loadouts or designations. launch.target records the intended
// target (MunitionSeeker::intended).
//
// Ordering note: the drone mover is a sim::Vehicles the runner adds after the
// session, so in the Physics group the drones step after the fuze (and after
// the munitions). A bandit target joins the same container and steps with
// them, on the same footing; its AI decision runs on the Tactical tick ahead
// of the Physics group, as anywhere. The fuze recovers a candidate's
// start-of-tick position from its end-of-tick one, so a drone or bandit it
// tests is a tick behind — under one tick of travel, deterministic, and the
// reason the targets belong inside the session before the fuze member (a
// later phase wires that; see the report). Everything the runner reads is
// end-of-tick state, which is consistent.
//
// No wall clock: the runner runs the sim as fast as it goes and reports sim
// time only (DR-02; the sim itself is deterministic per build and platform).
#include "jet_pilot.hpp"
#include "reason_engine.hpp"
#include "scenario_seeds.hpp"
#include "trace_engine.hpp"

#include <viper/avionics/radar.hpp>
#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>
#include <viper/flight/acmi.hpp>
#include <viper/flight/bandit.hpp>
#include <viper/flight/flight.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/units.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/sim/world.hpp>
#include <viper/sites/sites.hpp>
#include <viper/targets/drone.hpp>
#include <viper/terrain/service.hpp>
#include <viper/terrain/theatre.hpp>
#include <viper/weapons/flyout.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <format>
#include <fstream>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace {

namespace sim = viper::sim;
namespace av = viper::avionics;
namespace session = viper::session;
namespace tg = viper::targets;
namespace wp = viper::weapons;
namespace wd = viper::world;
namespace dm = viper::core::dm;
namespace flt = viper::flight;
namespace ter = viper::terrain;
namespace scen = viper::scenario;
namespace tr = viper::trace;
namespace st = viper::sites;
namespace jp = viper::jet_pilot;

// The runner's tick cap: an engagement ends when every munition is dead, but
// a round that never ends (and a shot whose edge range is never reached) must
// not run forever. 400 s covers every shipped weapon's max_flight_time with
// room; a scenario that hits it is reported, not hidden.
constexpr sim::Tick kTickCap = static_cast<sim::Tick>(400) * sim::kBaseRateHz;

// Rad per degree (the codebase's fixed literal, as in radar.cpp).
constexpr double kRadToDeg = 57.29577951308232;

// The ACMI sample cadence (W08 P3c): every kBaseRateHz/kRateHz base ticks —
// 10 Hz, the writer's kRateHz and the cadence the viper app samples at (its
// main loop samples on the same modulus).
constexpr std::uint64_t kAcmiEveryTicks = sim::kBaseRateHz / flt::AcmiWriter::kRateHz;

// Days since J2000 (2000-01-01 12:00 UTC) as ISO 8601 UTC, to the second —
// the same civil_from_days (H. Hinnant) algorithm as the viper app's iso_utc
// (apps/viper/main.cpp). The apps are not linkable from tests and must not be
// modified for this, so the algorithm lives here: the ACMI reference time is
// the scenario's date (or the world's default epoch), and the writer wants an
// ISO string.
std::string iso_utc(double j2000_days) {
    const auto secs = static_cast<long long>(std::llround(j2000_days * 86400.0)) + 43200;
    long long days = secs / 86400;
    long long sod = secs % 86400;
    if (sod < 0) {
        sod += 86400;
        --days;
    }
    // civil_from_days (H. Hinnant): z counts days from 0000-03-01.
    const long long z = days + 730425;
    const long long era = (z >= 0 ? z : z - 146096) / 146097;
    const long long doe = z - era * 146097;
    const long long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const long long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const long long mp = (5 * doy + 2) / 153;
    const long long d = doy - (153 * mp + 2) / 5 + 1;
    const long long m = mp < 10 ? mp + 3 : mp - 9;
    const long long y = yoe + era * 400 + (m <= 2 ? 1 : 0);
    return std::format("{:04}-{:02}-{:02}T{:02}:{:02}:{:02}Z", y, m, d, sod / 3600, sod / 60 % 60,
                       sod % 60);
}

// Rotation with these body axes (ECEF unit vectors) as a quaternion: body x
// forward, z down, y = cross(z, x) (the weapons_regression convention).
sim::Quat quat_from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) {
    const double tr = x.x + y.y + z.z;
    sim::Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {0.25 * s, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s};
    } else if (x.x > y.y && x.x > z.z) {
        const double s = std::sqrt(1.0 + x.x - y.y - z.z) * 2.0;
        q = {(y.z - z.y) / s, 0.25 * s, (y.x + x.y) / s, (z.x + x.z) / s};
    } else if (y.y > z.z) {
        const double s = std::sqrt(1.0 + y.y - x.x - z.z) * 2.0;
        q = {(z.x - x.z) / s, (y.x + x.y) / s, 0.25 * s, (z.y + y.z) / s};
    } else {
        const double s = std::sqrt(1.0 + z.z - x.x - y.y) * 2.0;
        q = {(x.y - y.x) / s, (z.x + x.z) / s, (z.y + y.z) / s, 0.25 * s};
    }
    return sim::normalized(q);
}

// The attitude that points body x from `from` at `to`, roll as level as it
// goes (z as near local down as it can be square to x).
sim::Quat aim_attitude(const sim::Vec3& from, const sim::Vec3& to) {
    const sim::Vec3 x = sim::normalized(to - from);
    const sim::geo::Geodetic g = sim::geo::to_geodetic(from);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    sim::Vec3 z = n.down - x * sim::dot(n.down, x);
    if (sim::norm(z) < 1e-6) {  // pointing straight up or down: any square axis
        z = n.north - x * sim::dot(n.north, x);
    }
    z = sim::normalized(z);
    return quat_from_axes(x, sim::cross(z, x), z);
}

// --- value parsing ----------------------------------------------------------

bool parse_u64(std::string_view s, std::uint64_t& out) {
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), out);
    return ec == std::errc{} && ptr == s.data() + s.size();
}

bool parse_double(std::string_view s, double& out) {
    const auto [ptr, ec] = std::from_chars(s.data(), s.data() + s.size(), out);
    return ec == std::errc{} && ptr == s.data() + s.size();
}

// A length: bare = m, or with an m, km, ft or nm suffix.
bool parse_length(std::string_view s, double& metres) {
    double v = 0.0;
    if (s.ends_with("km") && s.size() > 2) {
        return parse_double(s.substr(0, s.size() - 2), v) ? (metres = v * 1000.0, true) : false;
    }
    if (s.ends_with("nm") && s.size() > 2) {
        return parse_double(s.substr(0, s.size() - 2), v)
                   ? (metres = v * sim::kMetresPerNauticalMile, true)
                   : false;
    }
    if (s.ends_with("ft") && s.size() > 2) {
        return parse_double(s.substr(0, s.size() - 2), v) ? (metres = v * sim::kMetresPerFoot, true)
                                                          : false;
    }
    if (s.ends_with('m') && s.size() > 1) {
        return parse_double(s.substr(0, s.size() - 1), v) ? (metres = v, true) : false;
    }
    return parse_double(s, v) ? (metres = v, true) : false;
}

// A speed: bare = m/s, or kt.
bool parse_speed(std::string_view s, double& ms) {
    double v = 0.0;
    if (s.ends_with("kt") && s.size() > 2) {
        return parse_double(s.substr(0, s.size() - 2), v)
                   ? (ms = v * sim::kMetresPerSecondPerKnot, true)
                   : false;
    }
    return parse_double(s, v) ? (ms = v, true) : false;
}

// An angle: always degrees (the scenario file's convention), with an optional
// "deg" suffix.
bool parse_angle_deg(std::string_view s, double& deg) {
    double v = 0.0;
    if (s.ends_with("deg") && s.size() > 3) {
        return parse_double(s.substr(0, s.size() - 3), v) ? (deg = v, true) : false;
    }
    return parse_double(s, v) ? (deg = v, true) : false;
}

// A duration: bare = s, or an "s" suffix.
bool parse_seconds(std::string_view s, double& seconds) {
    double v = 0.0;
    if (s.ends_with('s') && s.size() > 1) {
        return parse_double(s.substr(0, s.size() - 1), v) ? (seconds = v, true) : false;
    }
    return parse_double(s, v) ? (seconds = v, true) : false;
}

// blue = 0, red = 1. The sim has no side enum (Signature::side is a byte);
// these are the scenario file's two names for it.
bool parse_side(std::string_view s, std::uint8_t& side) {
    if (s == "blue") {
        side = 0;
        return true;
    }
    if (s == "red") {
        side = 1;
        return true;
    }
    return false;
}

// --- the scenario model -------------------------------------------------------

enum class ShooterKind : std::uint8_t { Jet, Drone };

struct ShooterSpec {
    int line = 0;
    ShooterKind kind = ShooterKind::Drone;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double alt_m = 0.0;
    double hdg_deg = 0.0;
    double speed_ms = 0.0;
    std::uint8_t side = 0;
    std::vector<tg::Leg> legs;  // `shooter script`, drone shooters only
};

struct TargetSpec {
    int line = 0;
    // A bandit (flight::BanditType) rather than a drone: the same placement
    // syntax, the mover is not, and the bandit's side is data-driven (red).
    bool is_bandit = false;
    // A stationary ground radar, for an anti-radiation shot: placed by bearing,
    // no heading or speed.
    bool is_emitter = false;
    // The real jet (flight::Flight), flown by the runner's jet pilot.
    bool is_jet = false;
    std::vector<jp::Leg> jet_legs;
    double health = 0.0;  // drones and the jet; 0 keeps the data's health
    // Weave: a bandit oscillates its heading around the spawn heading
    // (flight::BanditBehaviour::Weave) instead of holding straight. The
    // period is in seconds; 0 keeps the bandit's default. Bandits only.
    bool weave = false;
    double weave_period_s = 0.0;
    // Bearing placement relative to the shooter, or absolute coordinates.
    bool by_bearing = false;
    double bearing_deg = 0.0;  // true from the shooter
    double dist_m = 0.0;       // true from the shooter
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double alt_m = 0.0;
    double hdg_deg = 0.0;
    double speed_ms = 0.0;
    std::uint8_t side = 0;
    std::vector<tg::Leg> legs;  // the script line, empty until one lands
    bool has_script = false;
};

struct ShotSpec {
    int line = 0;
    std::string weapon;
    bool by_edge = false;
    double t_s = 0.0;        // when !by_edge: the fire time
    double edge_frac = 0.0;  // when by_edge: the fraction of r_max
    std::size_t target = 0;  // the most recently declared target
};

struct MarginSpec {
    bool closure = false;      // the launcher's closure fraction (midcourse window)
    bool drift_ratio = false;  // miss / projected inertial-drift miss (EEL Memory)
    bool silence = false;      // longest support silence before the seeker leaves Search
    bool greater = true;       // '>' (bigger than the bound) vs '<'
    double value = 0.0;
};

struct ExpectSpec {
    int line = 0;
    bool outcome_hit = false;
    bool require_memory = false;       // the seeker entered Memory and re-acquired Track
    std::vector<std::string> reasons;  // empty: any reason
    std::vector<MarginSpec> margins;
};

// Scripted emitter / designation (W13 P2): written directly on a named
// entity before the world.step() that processes the directive's tick, so
// that same step sees it. A designation keeps point_ecef following its
// target while active.
struct Directive {
    int line = 0;
    bool is_designate = false;  // else an emitter on/off
    double t_s = 0.0;
    std::size_t target = 0;  // the most recently declared target
    // Designate: 1 = track, 2 = illuminate, 0 = off. Emitter: 1 = on, 0 = off.
    std::uint8_t value = 0;
};

// A ground site (W15): it fires itself; the runner tracks the
// munitions it launches and evaluates the defender's fate. No
// shooter / shoot lines in a site scenario.
struct SiteSpec {
    int line = 0;
    std::string type;  // site definition name (data/sites/<name>)
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double alt_m = 0.0;  // parsed, unused: spawn_site puts it on the ground
    std::uint8_t side = 0;
    bool silent = false;  // emission silent at spawn
};

// Script hooks on the first site (W15): kill sets Health to 0 and
// dead, silent/normal set emission_order, deplete empties ready
// rounds (stored rounds stay for the reload).
struct SiteHook {
    int line = 0;
    double t_s = 0.0;
    enum class Kind : std::uint8_t { Silent, Normal, Kill, Deplete };
    Kind kind = Kind::Silent;
};

struct Scenario {
    std::filesystem::path path;
    std::uint64_t seed = 1;
    std::uint32_t seeds = 1;  // run seeds 1..seeds
    bool seeds_set = false;   // a "seeds" statement was present (it supersedes "seed")
    bool flat = true;
    bool ridge = false;  // synthetic ridge ground (W15 descend row)
    double ground_m = 0.0;
    std::string theatre;  // when !flat && !ridge: data/terrain/<theatre>
    std::optional<double> epoch_days;
    ShooterSpec shooter;
    bool have_shooter = false;
    std::vector<SiteSpec> sites;
    std::vector<SiteHook> site_hooks;
    double duration_s = 0.0;  // site scenarios only; 0: default bound
    std::vector<TargetSpec> targets;
    std::vector<ShotSpec> shots;
    std::vector<ExpectSpec> expects;
    std::vector<Directive> directives;
    [[nodiscard]] bool is_site_scenario() const { return !sites.empty(); }
};

// A parse failure: the message names the scenario line.
struct ScenarioError {
    int line = 0;
    std::string message;
};

// Split on whitespace. `#` starts a comment (the scenario format's only
// comment form) and is stripped before splitting.
std::vector<std::string_view> tokenize(std::string_view line) {
    std::vector<std::string_view> out;
    const auto hash = line.find('#');
    if (hash != std::string_view::npos) {
        line = line.substr(0, hash);
    }
    std::size_t i = 0;
    while (i < line.size()) {
        while (i < line.size() && (line[i] == ' ' || line[i] == '\t')) {
            ++i;
        }
        const std::size_t start = i;
        while (i < line.size() && line[i] != ' ' && line[i] != '\t') {
            ++i;
        }
        if (i > start) {
            out.push_back(line.substr(start, i - start));
        }
    }
    return out;
}

std::string_view trim(std::string_view s) {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t')) {
        s.remove_prefix(1);
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t')) {
        s.remove_suffix(1);
    }
    return s;
}

// One leg of a target script. The forms (the plan's example is
// "straight ; on range<4km turn 7g left 180 ; straight"):
//
//   straight [for Ns | Ns] [at idle|mil|ab]
//   turn <n>g <left|right> [until bearing <deg> | until range <dist>] [for Ns | Ns | <deg>]
//                            [at idle|mil|ab]
//   descend <alt> [for Ns | Ns] [at idle|mil|ab]
//   on range<<dist> <leg>        the kOnRangeBelow trigger, then a leg
//
// A bare number after a turn command is the until-bearing angle in degrees —
// the plan's shorthand ("turn 7g left 180"); a duration needs the "s" suffix
// or the "for" keyword. Scenario legs fly at the hold throttle (the
// kThrottleHold sentinel) unless `at idle|mil|ab` names a fixed one (the
// drone model's leg throttle: 0, 1, 2); a fixed throttle becomes the hold
// when the leg ends, so `straight at idle` sets the drone's throttle and
// leaves the following legs to fly at it.
std::optional<tg::Leg> parse_leg(std::string_view text, ScenarioError& err) {
    // Glue-break: "<" and ">" only appear in "range<4km"-style clauses.
    std::string spaced;
    spaced.reserve(text.size() + 8);
    for (char c : text) {
        if (c == '<' || c == '>') {
            spaced += ' ';
            spaced += c;
            spaced += ' ';
        } else {
            spaced += c;
        }
    }
    std::vector<std::string_view> tok = tokenize(spaced);
    // The tokens are views into `spaced`, which must outlive the parse.
    tg::Leg leg;
    leg.throttle = tg::Leg::kThrottleHold;
    std::size_t i = 0;
    if (i < tok.size() && tok[i] == "on") {
        ++i;
        if (i + 2 >= tok.size() || tok[i] != "range" || tok[i + 1] != "<") {
            err.message =
                "leg: only \"on range <dist>\" triggers exist in P1 (the threat "
                "feed is W17)";
            return std::nullopt;
        }
        double dist = 0.0;
        if (!parse_length(tok[i + 2], dist) || dist <= 0.0) {
            err.message = "leg: bad range \"" + std::string(tok[i + 2]) + "\"";
            return std::nullopt;
        }
        leg.trigger = tg::trigger::kOnRangeBelow;
        leg.trigger_value = static_cast<float>(dist);
        i += 3;
    }
    if (i >= tok.size()) {
        err.message = "leg: expected straight, turn or descend";
        return std::nullopt;
    }
    if (tok[i] == "straight") {
        leg.n = 1.0F;
        leg.bank = 0.0F;
        ++i;
    } else if (tok[i] == "descend") {
        double altitude = 0.0;
        if (i + 1 >= tok.size() || !parse_length(tok[i + 1], altitude) || altitude < 0.0) {
            err.message = "leg: descend needs an altitude";
            return std::nullopt;
        }
        leg.target_altitude = static_cast<float>(altitude);
        i += 2;
    } else if (tok[i] == "turn") {
        ++i;
        if (i >= tok.size() || !tok[i].ends_with('g')) {
            err.message = "leg: turn needs a load factor like \"7g\"";
            return std::nullopt;
        }
        double n = 0.0;
        if (!parse_double(tok[i].substr(0, tok[i].size() - 1), n) || n < 1.0) {
            err.message = "leg: bad load factor \"" + std::string(tok[i]) + "\"";
            return std::nullopt;
        }
        ++i;
        if (i >= tok.size() || (tok[i] != "left" && tok[i] != "right")) {
            err.message = "leg: turn needs left or right";
            return std::nullopt;
        }
        const bool left = tok[i] == "left";
        ++i;
        leg.n = static_cast<float>(n);
        // The coordinated bank for the load factor: acos(1/n), negative left.
        leg.bank = static_cast<float>(left ? -dm::acos(1.0 / n) : dm::acos(1.0 / n));
    } else {
        err.message =
            "leg: expected straight, turn or descend, got \"" + std::string(tok[i]) + "\"";
        return std::nullopt;
    }
    // The clauses, in any order: "for Ns" (a duration), "until bearing" /
    // "until range" (a runtime end), a bare "Ns" (a duration) and a bare
    // number (the plan's until-bearing shorthand). The s suffix is what
    // tells a duration from the shorthand. A leg takes at most ONE end
    // clause: a drone leg with an until_kind ignores its until_tick, so a
    // second clause would silently overwrite the first — it is refused
    // instead (review 137). A duration over the runner's tick cap is also
    // refused: such a leg can never end, and llround would wrap the uint32
    // until_tick.
    bool have_duration = false;
    bool have_until = false;
    bool have_throttle = false;
    while (i < tok.size()) {
        if (tok[i] == "at") {
            // The W12 clause: a fixed throttle for the leg (and, when the leg
            // ends, the new hold). The drone model carries it; the scenario
            // format names the powers, not the numbers.
            if (i + 1 >= tok.size() ||
                (tok[i + 1] != "idle" && tok[i + 1] != "mil" && tok[i + 1] != "ab")) {
                err.message = "leg: \"at\" needs idle, mil or ab";
                return std::nullopt;
            }
            if (have_throttle) {
                err.message = "leg: two throttles";
                return std::nullopt;
            }
            leg.throttle = tok[i + 1] == "idle" ? 0.0F : tok[i + 1] == "mil" ? 1.0F : 2.0F;
            have_throttle = true;
            i += 2;
        } else if (tok[i] == "dispense") {
            if (i + 1 >= tok.size() || (tok[i + 1] != "flare" && tok[i + 1] != "chaff")) {
                err.message = "leg: \"dispense\" needs flare or chaff";
                return std::nullopt;
            }
            if (leg.dispense != tg::dispense::kNone) {
                err.message = "leg: two dispense clauses";
                return std::nullopt;
            }
            leg.dispense = tok[i + 1] == "flare" ? tg::dispense::kFlare : tg::dispense::kChaff;
            i += 2;
        } else if (tok[i] == "for") {
            if (i + 1 >= tok.size()) {
                err.message = "leg: \"for\" needs a duration";
                return std::nullopt;
            }
            double secs = 0.0;
            if (!parse_seconds(tok[i + 1], secs) || secs <= 0.0) {
                err.message = "leg: bad duration \"" + std::string(tok[i + 1]) + "\"";
                return std::nullopt;
            }
            if (have_duration) {
                err.message = "leg: two durations";
                return std::nullopt;
            }
            if (have_until) {
                err.message = "leg: two end clauses (for, until or a bare angle)";
                return std::nullopt;
            }
            if (secs * static_cast<double>(sim::kBaseRateHz) > static_cast<double>(kTickCap)) {
                err.message = "leg: duration over the tick cap (" +
                              std::to_string(kTickCap / sim::kBaseRateHz) + " s)";
                return std::nullopt;
            }
            leg.until_tick = static_cast<std::uint32_t>(std::llround(secs * sim::kBaseRateHz));
            have_duration = true;
            i += 2;
        } else if (tok[i] == "until") {
            if (have_duration || have_until) {
                err.message = "leg: two end clauses (for, until or a bare angle)";
                return std::nullopt;
            }
            if (i + 2 >= tok.size()) {
                err.message = "leg: \"until\" needs bearing or range and a value";
                return std::nullopt;
            }
            if (tok[i + 1] == "bearing") {
                double deg = 0.0;
                if (!parse_angle_deg(tok[i + 2], deg) || deg < 0.0 || deg > 180.0) {
                    err.message = "leg: bad bearing \"" + std::string(tok[i + 2]) + "\"";
                    return std::nullopt;
                }
                leg.until_kind = tg::until::kThreatBearing;
                leg.until_value = static_cast<float>(deg);
            } else if (tok[i + 1] == "range") {
                double dist = 0.0;
                if (!parse_length(tok[i + 2], dist) || dist <= 0.0) {
                    err.message = "leg: bad range \"" + std::string(tok[i + 2]) + "\"";
                    return std::nullopt;
                }
                leg.until_kind = tg::until::kThreatRange;
                leg.until_value = static_cast<float>(dist);
            } else {
                err.message = "leg: \"until\" needs bearing or range";
                return std::nullopt;
            }
            have_until = true;
            i += 3;
        } else if (tok[i].ends_with('s') && tok[i].size() > 1) {
            double secs = 0.0;
            if (!parse_seconds(tok[i], secs) || secs <= 0.0) {
                err.message = "leg: bad duration \"" + std::string(tok[i]) + "\"";
                return std::nullopt;
            }
            if (have_duration) {
                err.message = "leg: two durations";
                return std::nullopt;
            }
            if (have_until) {
                err.message = "leg: two end clauses (for, until or a bare angle)";
                return std::nullopt;
            }
            if (secs * static_cast<double>(sim::kBaseRateHz) > static_cast<double>(kTickCap)) {
                err.message = "leg: duration over the tick cap (" +
                              std::to_string(kTickCap / sim::kBaseRateHz) + " s)";
                return std::nullopt;
            }
            leg.until_tick = static_cast<std::uint32_t>(std::llround(secs * sim::kBaseRateHz));
            have_duration = true;
            ++i;
        } else {
            if (have_duration || have_until) {
                err.message = "leg: two end clauses (for, until or a bare angle)";
                return std::nullopt;
            }
            double deg = 0.0;
            if (!parse_angle_deg(tok[i], deg) || deg < 0.0 || deg > 180.0) {
                err.message = "leg: unexpected \"" + std::string(tok[i]) + "\"";
                return std::nullopt;
            }
            leg.until_kind = tg::until::kThreatBearing;
            leg.until_value = static_cast<float>(deg);
            have_until = true;
            ++i;
        }
    }
    return leg;
}

// The `;`-separated legs after the word "script" (a trailing comment ignored).
bool parse_script(std::string_view line, int no, std::vector<tg::Leg>& legs, ScenarioError& err) {
    std::string_view rest = line.substr(0, line.find('#'));
    rest = rest.substr(rest.find("script") + 6);
    std::size_t pos = 0;
    while (pos <= rest.size()) {
        const std::size_t semi = rest.find(';', pos);
        const std::string_view leg_text = trim(
            rest.substr(pos, semi == std::string_view::npos ? std::string_view::npos : semi - pos));
        if (!leg_text.empty()) {
            ScenarioError leg_err{no, ""};
            const std::optional<tg::Leg> leg = parse_leg(leg_text, leg_err);
            if (!leg.has_value()) {
                err.message = leg_err.message;
                return false;
            }
            if (legs.size() >= tg::kMaxLegs) {
                err.message = "script longer than the drone's legs";
                return false;
            }
            legs.push_back(*leg);
        }
        if (semi == std::string_view::npos) {
            break;
        }
        pos = semi + 1;
    }
    if (legs.empty()) {
        err.message = "empty script";
        return false;
    }
    return true;
}

// One leg of a jet script:
//   [on range<<dist>] hold | heading <deg> | bearing <deg>
//       [altitude <alt>] [dispense flare|chaff [every <s>]] [for <Ns>]
std::optional<jp::Leg> parse_jet_leg(std::string_view text, ScenarioError& err) {
    std::string spaced;
    for (char c : text) {
        if (c == '<') {
            spaced += " < ";
        } else {
            spaced += c;
        }
    }
    const std::vector<std::string_view> tok = tokenize(spaced);
    jp::Leg leg;
    std::size_t i = 0;
    const auto bad = [&](std::string message) -> std::optional<jp::Leg> {
        err.message = "jet leg: " + std::move(message);
        return std::nullopt;
    };
    if (i < tok.size() && tok[i] == "on") {
        double dist = 0.0;
        if (i + 3 >= tok.size() || tok[i + 1] != "range" || tok[i + 2] != "<" ||
            !parse_length(tok[i + 3], dist) || dist <= 0.0) {
            return bad("\"on range<<dist>\" is the only trigger");
        }
        leg.on_range_m = dist;
        i += 4;
    }
    if (i < tok.size() && tok[i] == "hold") {
        ++i;
    } else if (i + 1 < tok.size() && (tok[i] == "heading" || tok[i] == "bearing")) {
        const bool heading = tok[i] == "heading";
        leg.steer = heading ? jp::Leg::Steer::Heading : jp::Leg::Steer::Bearing;
        if (!parse_angle_deg(tok[i + 1], leg.angle_deg) ||
            (!heading && (leg.angle_deg < 0.0 || leg.angle_deg > 180.0))) {
            return bad("bad angle \"" + std::string(tok[i + 1]) + "\"");
        }
        i += 2;
    } else {
        return bad("expected hold, heading <deg> or bearing <deg>");
    }
    while (i < tok.size()) {
        if (tok[i] == "altitude" && i + 1 < tok.size()) {
            double altitude = 0.0;
            if (!parse_length(tok[i + 1], altitude) || altitude <= 0.0) {
                return bad("bad altitude \"" + std::string(tok[i + 1]) + "\"");
            }
            leg.altitude_m = altitude;
            i += 2;
        } else if (tok[i] == "dispense" && i + 1 < tok.size() &&
                   (tok[i + 1] == "flare" || tok[i + 1] == "chaff")) {
            leg.dispense = tok[i + 1] == "flare" ? wd::decoy::kFlare : wd::decoy::kChaff;
            i += 2;
            if (i < tok.size() && tok[i] == "every") {
                if (i + 1 >= tok.size() || !parse_seconds(tok[i + 1], leg.dispense_every_s) ||
                    leg.dispense_every_s <= 0.0) {
                    return bad("\"every\" needs an interval");
                }
                i += 2;
            }
        } else if (tok[i] == "for" && i + 1 < tok.size()) {
            if (!parse_seconds(tok[i + 1], leg.duration_s) || leg.duration_s <= 0.0) {
                return bad("bad duration \"" + std::string(tok[i + 1]) + "\"");
            }
            i += 2;
        } else {
            return bad("unexpected \"" + std::string(tok[i]) + "\"");
        }
    }
    return leg;
}

bool parse_jet_script(std::string_view line, int no, std::vector<jp::Leg>& legs,
                      ScenarioError& err) {
    std::string_view rest = line.substr(0, line.find('#'));
    rest = rest.substr(rest.find("script") + 6);
    std::size_t pos = 0;
    while (pos <= rest.size()) {
        const std::size_t semi = rest.find(';', pos);
        const std::string_view leg_text = trim(
            rest.substr(pos, semi == std::string_view::npos ? std::string_view::npos : semi - pos));
        if (!leg_text.empty()) {
            ScenarioError leg_err{no, ""};
            const std::optional<jp::Leg> leg = parse_jet_leg(leg_text, leg_err);
            if (!leg.has_value()) {
                err.message = leg_err.message;
                return false;
            }
            if (!legs.empty() && !leg->on_range_m.has_value() && legs.back().duration_s <= 0.0) {
                err.message = "jet leg: needs \"on range\" or a \"for\" on the leg before";
                return false;
            }
            legs.push_back(*leg);
        }
        if (semi == std::string_view::npos) {
            break;
        }
        pos = semi + 1;
    }
    if (legs.empty()) {
        err.message = "empty script";
        return false;
    }
    return true;
}

// The whole-file parser. The first error wins: the message names the line.
std::optional<Scenario> parse_scenario(const std::filesystem::path& path) {
    std::ifstream in(path);
    if (!in) {
        return std::nullopt;
    }
    Scenario sc;
    sc.path = path;
    std::string line;
    int no = 0;
    while (std::getline(in, line)) {
        ++no;
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        std::vector<std::string_view> tok = tokenize(line);
        if (tok.empty()) {
            continue;
        }
        ScenarioError err{no, ""};
        const std::string_view head = tok[0];
        bool ok = true;
        if (head == "seed" || head == "seeds") {
            const bool multi = head == "seeds";
            if (tok.size() != 2) {
                err.message = multi ? "seeds needs a count" : "seed needs a number";
                ok = false;
            } else {
                std::uint64_t v = 0;
                if (!parse_u64(tok[1], v) || v == 0 || v > 10000) {
                    err.message = "bad number \"" + std::string(tok[1]) + "\" (1 to 10000)";
                    ok = false;
                } else if (multi) {
                    sc.seeds = static_cast<std::uint32_t>(v);
                    sc.seeds_set = true;
                } else {
                    sc.seed = v;
                }
            }
        } else if (head == "ground") {
            if (tok.size() >= 2 && tok[1] == "flat") {
                if (tok.size() != 3) {
                    err.message = "ground flat needs a height";
                    ok = false;
                } else {
                    double m = 0.0;
                    if (!parse_length(tok[2], m) || m < 0.0) {
                        err.message = "bad height \"" + std::string(tok[2]) + "\"";
                        ok = false;
                    } else {
                        sc.flat = true;
                        sc.ground_m = m;
                    }
                }
            } else if (tok.size() == 3 && tok[1] == "ridge") {
                double m = 0.0;
                if (!parse_length(tok[2], m) || m < 0.0) {
                    err.message = "bad height \"" + std::string(tok[2]) + "\"";
                    ok = false;
                } else {
                    sc.flat = false;
                    sc.ridge = true;
                    sc.ground_m = m;
                }
            } else if (tok.size() == 3 && tok[1] == "theatre") {
                sc.flat = false;
                sc.theatre = tok[2];
            } else {
                err.message =
                    "ground is \"flat <height>\", \"ridge <height>\" or \"theatre <name>\"";
                ok = false;
            }
        } else if (head == "date") {
            if (tok.size() != 2) {
                err.message = "date needs YYYY-MM-DDTHH:MM";
                ok = false;
            } else {
                std::string_view d = tok[1];
                if (d.ends_with('Z')) {
                    d.remove_suffix(1);
                }
                const std::optional<double> days = sim::parse_utc_days(d);
                if (!days.has_value()) {
                    err.message = "bad date \"" + std::string(tok[1]) + "\"";
                    ok = false;
                } else {
                    sc.epoch_days = days;
                }
            }
        } else if (head == "duration") {
            // Site scenarios: run this long (the quiet break can end
            // it sooner); 0/unset means the default bound.
            double v = 0.0;
            ok = tok.size() == 2 && parse_seconds(tok[1], v) && v > 0.0;
            if (!ok) {
                err.message = "duration needs a positive time";
            } else {
                sc.duration_s = v;
            }
        } else if (head == "site_hook") {
            // site_hook at t=<s> <silent|normal|kill|deplete>
            SiteHook h;
            h.line = no;
            ok = tok.size() == 4 && tok[1] == "at" && tok[2].starts_with("t=");
            if (!ok) {
                err.message = "site_hook at t=<s> <silent|normal|kill|deplete>";
            } else {
                ok = parse_double(tok[2].substr(2), h.t_s) && h.t_s >= 0.0;
                if (!ok) {
                    err.message = "site_hook: bad time";
                } else if (tok[3] == "silent") {
                    h.kind = SiteHook::Kind::Silent;
                } else if (tok[3] == "normal") {
                    h.kind = SiteHook::Kind::Normal;
                } else if (tok[3] == "kill") {
                    h.kind = SiteHook::Kind::Kill;
                } else if (tok[3] == "deplete") {
                    h.kind = SiteHook::Kind::Deplete;
                } else {
                    err.message = "site_hook: silent, normal, kill or deplete";
                    ok = false;
                }
            }
            if (ok) {
                sc.site_hooks.push_back(h);
            }
        } else if (head == "site") {
            // site <type> at <lat> <lon> <alt> side <blue|red>
            //     [emission <normal|silent>]
            SiteSpec s;
            s.line = no;
            const bool with_emission = tok.size() == 10 && tok[8] == "emission";
            ok = (tok.size() == 8 || with_emission) && tok[2] == "at" && tok[6] == "side";
            if (ok) {
                ok = parse_double(tok[3], s.lat_deg) && parse_double(tok[4], s.lon_deg) &&
                     parse_length(tok[5], s.alt_m) && parse_side(tok[7], s.side);
                if (ok && with_emission) {
                    if (tok[9] == "silent") {
                        s.silent = true;
                    } else if (tok[9] == "normal") {
                        s.silent = false;
                    } else {
                        err.message = "site emission is normal or silent";
                        ok = false;
                    }
                }
            }
            if (!ok || s.lat_deg < -90.0 || s.lat_deg > 90.0 || s.lon_deg < -180.0 ||
                s.lon_deg > 180.0) {
                err.message =
                    "site <type> at <lat> <lon> <alt> side <blue|red> "
                    "[emission <normal|silent>]";
                ok = false;
            } else {
                s.type = tok[1];
                sc.sites.push_back(s);
            }
        } else if (head == "shooter" && tok.size() >= 2 && tok[1] == "script") {
            if (!sc.have_shooter || sc.shooter.kind != ShooterKind::Drone) {
                err.message = "shooter script needs a drone shooter declared first";
                ok = false;
            } else if (!sc.shooter.legs.empty()) {
                err.message = "the shooter already has a script";
                ok = false;
            } else {
                ok = parse_script(line, no, sc.shooter.legs, err);
            }
        } else if (head == "shooter") {
            if (sc.have_shooter) {
                err.message = "a second shooter (one per scenario)";
                ok = false;
            } else if (tok.size() < 4) {
                err.message = "shooter needs jet or drone, at, a position, hdg, speed, side";
                ok = false;
            } else {
                ShooterSpec s;
                s.line = no;
                if (tok[1] == "jet") {
                    s.kind = ShooterKind::Jet;
                } else if (tok[1] == "drone") {
                    s.kind = ShooterKind::Drone;
                } else if (tok[1] == "site") {
                    err.message = "site shooters are W15; not supported by this runner";
                    ok = false;
                } else {
                    err.message = "shooter is jet, drone or site";
                    ok = false;
                }
                if (ok) {
                    // at <lat> <lon> <alt> hdg <deg> <speed> side <name>: eleven.
                    if (tok.size() != 11 || tok[2] != "at" || tok[6] != "hdg" || tok[9] != "side") {
                        err.message =
                            "shooter: at <lat> <lon> <alt> hdg <deg> <speed> side <blue|red>";
                        ok = false;
                    } else {
                        double lat = 0.0, lon = 0.0, alt = 0.0, hdg = 0.0, spd = 0.0;
                        std::uint8_t side = 0;
                        ok = parse_double(tok[3], lat) && parse_double(tok[4], lon) &&
                             parse_length(tok[5], alt) && parse_angle_deg(tok[7], hdg) &&
                             parse_speed(tok[8], spd) && parse_side(tok[10], side);
                        if (!ok || lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0 ||
                            spd <= 0.0) {
                            err.message = "shooter: bad position, heading, speed or side";
                            ok = false;
                        } else {
                            s.lat_deg = lat;
                            s.lon_deg = lon;
                            s.alt_m = alt;
                            s.hdg_deg = hdg;
                            s.speed_ms = spd;
                            s.side = side;
                            sc.shooter = s;
                            sc.have_shooter = true;
                        }
                    }
                }
            }
        } else if (head == "target") {
            if (tok.size() >= 2 && tok[1] == "script") {
                if (sc.targets.empty()) {
                    err.message = "target script before any target drone or jet";
                    ok = false;
                } else if (sc.targets.back().is_bandit || sc.targets.back().is_emitter) {
                    err.message =
                        "target script needs a drone or jet target; a bandit flies its "
                        "behaviour";
                    ok = false;
                } else {
                    TargetSpec& t = sc.targets.back();
                    if (t.has_script) {
                        err.message = "this target already has a script";
                        ok = false;
                    } else {
                        ok = t.is_jet ? parse_jet_script(line, no, t.jet_legs, err)
                                      : parse_script(line, no, t.legs, err);
                        t.has_script = ok;
                    }
                }
            } else if (tok.size() >= 3 && tok[1] == "emitter") {
                TargetSpec t;
                t.line = no;
                t.is_emitter = true;
                t.by_bearing = true;
                ok = tok.size() == 11 && tok[2] == "at" && tok[3] == "bearing" &&
                     parse_angle_deg(tok[4], t.bearing_deg) && tok[5] == "from" &&
                     tok[6] == "shooter" && parse_length(tok[7], t.dist_m) && t.dist_m > 0.0 &&
                     parse_length(tok[8], t.alt_m) && tok[9] == "side" &&
                     parse_side(tok[10], t.side);
                if (ok) {
                    sc.targets.push_back(t);
                } else {
                    err.message =
                        "target emitter at bearing <deg> from shooter <dist> <alt> side <blue|red>";
                }
            } else if (tok.size() >= 3 &&
                       (tok[1] == "drone" || tok[1] == "bandit" || tok[1] == "jet") &&
                       tok[2] == "at") {
                // Two shapes, both ending <alt> hdg <deg> <speed> side <name>:
                //   target drone at bearing <deg> from shooter <dist> ...
                //   target drone at <lat> <lon> <alt> ...
                // A bandit may end with "weave" or "weave <period_s>"; strip
                // it here so the exact-count placement parse below is unchanged.
                bool weave = false;
                double weave_period_s = 0.0;
                double health = 0.0;
                if (tok[1] != "bandit" && tok.size() >= 2 && tok[tok.size() - 2] == "health" &&
                    parse_double(tok.back(), health) && health > 0.0) {
                    tok.pop_back();
                    tok.pop_back();
                }
                if (tok[1] == "bandit") {
                    if (tok.back() == "weave") {
                        weave = true;
                        tok.pop_back();
                    } else if (tok.size() >= 2 && tok[tok.size() - 2] == "weave") {
                        double period = 0.0;
                        if (parse_double(tok.back(), period) && period > 0.0) {
                            weave = true;
                            weave_period_s = period;
                            tok.pop_back();
                            tok.pop_back();
                        }
                    }
                }
                TargetSpec t;
                t.line = no;
                t.is_bandit = tok[1] == "bandit";
                t.is_jet = tok[1] == "jet";
                t.weave = weave;
                t.weave_period_s = weave_period_s;
                t.health = health;
                std::size_t i = 3;
                if (!t.is_jet && i < tok.size() && tok[i] == "bearing") {
                    // bearing <deg> from shooter <dist>, then the tail.
                    double bearing = 0.0, dist = 0.0;
                    ok = tok.size() >= i + 5 && parse_angle_deg(tok[i + 1], bearing) &&
                         tok[i + 2] == "from" && tok[i + 3] == "shooter" &&
                         parse_length(tok[i + 4], dist) && dist > 0.0;
                    if (!ok) {
                        err.message = "target: bearing <deg> from shooter <dist>";
                    } else {
                        t.by_bearing = true;
                        t.bearing_deg = bearing;
                        t.dist_m = dist;
                        i += 5;  // now at <alt>
                    }
                }
                if (ok) {
                    double lat = 0.0, lon = 0.0, alt = 0.0, hdg = 0.0, spd = 0.0;
                    std::uint8_t side = 0;
                    if (t.by_bearing) {
                        // <alt> hdg <deg> <speed> side <name>: six tokens.
                        ok = tok.size() == i + 6 && tok[i + 1] == "hdg" && tok[i + 4] == "side";
                        ok = ok && parse_length(tok[i], alt) && parse_angle_deg(tok[i + 2], hdg) &&
                             parse_speed(tok[i + 3], spd) && parse_side(tok[i + 5], side);
                    } else {
                        // <lat> <lon> <alt> hdg <deg> <speed> side <name>: eight.
                        ok = tok.size() == i + 8 && tok[i + 3] == "hdg" && tok[i + 6] == "side";
                        ok = ok && parse_double(tok[i], lat) && parse_double(tok[i + 1], lon) &&
                             parse_length(tok[i + 2], alt) && parse_angle_deg(tok[i + 4], hdg) &&
                             parse_speed(tok[i + 5], spd) && parse_side(tok[i + 7], side);
                    }
                    if (!ok || lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0 ||
                        spd <= 0.0) {
                        err.message = "target: bad position, heading, speed or side";
                        ok = false;
                    } else if (t.is_bandit) {
                        // The bandit's side is data-driven (its signature is
                        // always hostile, flight/bandit.cpp), so a blue
                        // statement is refused rather than silently ignored.
                        if (side != 1) {
                            err.message =
                                "target bandit: its signature is side red; the "
                                "scenario says side blue";
                            ok = false;
                        }
                    }
                    if (ok) {
                        t.lat_deg = lat;
                        t.lon_deg = lon;
                        t.alt_m = alt;
                        t.hdg_deg = hdg;
                        t.speed_ms = spd;
                        t.side = side;
                        sc.targets.push_back(t);
                    }
                }
            } else {
                err.message =
                    "target is \"drone at ...\", \"bandit at ...\", \"jet at ...\" or "
                    "\"script ...\"";
                ok = false;
            }
        } else if (head == "shoot") {
            // shoot <weapon> at t=<s> from shooter at target
            // shoot <weapon> at edge <frac> from shooter at target
            if (tok.size() < 5) {
                err.message = "shoot needs a weapon and \"at t=... / at edge ...\"";
                ok = false;
            } else if (sc.targets.empty()) {
                err.message = "shoot before any target (at target needs one)";
                ok = false;
            } else {
                ShotSpec s;
                s.line = no;
                s.weapon = tok[1];
                s.target = sc.targets.size() - 1;
                if (tok[2] == "at" && tok[3].starts_with("t=")) {
                    double t = 0.0;
                    ok = parse_double(tok[3].substr(2), t) && t >= 0.0;
                    if (!ok) {
                        err.message = "shoot: bad time \"" + std::string(tok[3]) + "\"";
                    } else {
                        s.t_s = t;
                    }
                } else if (tok[2] == "at" && tok[3] == "edge") {
                    if (tok.size() < 5) {
                        err.message = "shoot: \"at edge\" needs a fraction";
                        ok = false;
                    } else {
                        double frac = 0.0;
                        ok = parse_double(tok[4], frac) && frac > 0.0 && frac <= 1.0;
                        if (!ok) {
                            err.message =
                                "shoot: bad edge fraction \"" + std::string(tok[4]) + "\"";
                        } else {
                            s.by_edge = true;
                            s.edge_frac = frac;
                        }
                    }
                } else {
                    err.message = "shoot: \"at t=<s>\" or \"at edge <frac>\"";
                    ok = false;
                }
                if (ok) {
                    // from shooter at target
                    const std::size_t tail = s.by_edge ? 5 : 4;
                    ok = tok.size() == tail + 4 && tok[tail] == "from" &&
                         tok[tail + 1] == "shooter" && tok[tail + 2] == "at" &&
                         tok[tail + 3] == "target";
                    if (!ok) {
                        err.message = "shoot: \"from shooter at target\"";
                    }
                }
                if (ok) {
                    sc.shots.push_back(s);
                }
            }
        } else if (head == "expect") {
            if (sc.shots.empty() && !sc.is_site_scenario()) {
                err.message = "expect before any shoot";
                ok = false;
            } else if (sc.is_site_scenario() && !sc.expects.empty()) {
                err.message = "a site scenario has one aggregate expect";
                ok = false;
            } else if (!sc.is_site_scenario() && sc.expects.size() >= sc.shots.size()) {
                err.message = "more expects than shoots (they pair in order)";
                ok = false;
            } else if (tok.size() < 2 || (tok[1] != "hit" && tok[1] != "miss")) {
                err.message = "expect is \"hit\" or \"miss\"";
                ok = false;
            } else {
                ExpectSpec e;
                e.line = no;
                e.outcome_hit = tok[1] == "hit";
                // The "reason" and "margin" lists are '|'/","-separated;
                // spaces around a separator are allowed ("reason energy |
                // ground" is "reason energy|ground", review 137), so each
                // list runs to the next clause keyword or the end of the
                // line, and a token may glue words to separators. A
                // separator must have a word on each side.
                std::size_t i = 2;
                while (ok && i < tok.size()) {
                    if (tok[i] == "memory") {
                        e.require_memory = true;
                        ++i;
                        continue;
                    }
                    if (tok[i] == "reason" || tok[i] == "margin") {
                        const bool is_reason = tok[i] == "reason";
                        std::vector<std::string_view> pieces;
                        std::size_t j = i + 1;
                        while (j < tok.size() && tok[j] != "reason" && tok[j] != "margin") {
                            pieces.push_back(tok[j++]);
                        }
                        if (pieces.empty()) {
                            err.message = is_reason ? "expect: \"reason\" needs a list"
                                                    : "expect: \"margin\" needs clauses";
                            ok = false;
                            break;
                        }
                        // expecting_separator: the last thing seen was a
                        // word, so a second word without a separator is a
                        // missing '|' or ','.
                        bool expecting_separator = false;
                        for (const std::string_view piece : pieces) {
                            std::size_t p = 0;
                            while (true) {
                                if (p < piece.size() && (piece[p] == '|' || piece[p] == ',')) {
                                    if (!expecting_separator) {
                                        err.message = is_reason ? "expect: empty reason in the list"
                                                                : "expect: empty margin clause";
                                        ok = false;
                                        break;
                                    }
                                    expecting_separator = false;
                                    ++p;
                                    continue;
                                }
                                if (p >= piece.size()) {
                                    break;  // the piece ended (maybe on a separator)
                                }
                                if (expecting_separator) {
                                    err.message = is_reason
                                                      ? "expect: reasons are '|'-separated"
                                                      : "expect: margin clauses are ','-separated";
                                    ok = false;
                                    break;
                                }
                                const std::size_t sep =
                                    is_reason ? piece.find('|', p) : piece.find(',', p);
                                if (is_reason) {
                                    e.reasons.emplace_back(piece.substr(
                                        p, sep == std::string_view::npos ? std::string_view::npos
                                                                         : sep - p));
                                } else {
                                    // miss<op><value>: op is >, >=, < or <=.
                                    MarginSpec m;
                                    std::string_view body = piece.substr(
                                        p, sep == std::string_view::npos ? std::string_view::npos
                                                                         : sep - p);
                                    m.closure = body.starts_with("closure");
                                    m.drift_ratio = body.starts_with("drift");
                                    m.silence = body.starts_with("silence");
                                    if (!m.closure && !m.drift_ratio && !m.silence &&
                                        !body.starts_with("miss")) {
                                        err.message =
                                            "expect: margin clauses are miss<...>, closure<...>, "
                                            "drift<...> or silence<...> or silence>...";
                                        ok = false;
                                        break;
                                    }
                                    body.remove_prefix(
                                        m.silence ? 7 : (m.drift_ratio ? 5 : (m.closure ? 7 : 4)));
                                    if (body.starts_with(">=")) {
                                        m.greater = true;
                                        body.remove_prefix(2);
                                    } else if (body.starts_with("<=")) {
                                        m.greater = false;
                                        body.remove_prefix(2);
                                    } else if (body.starts_with('>')) {
                                        m.greater = true;
                                        body.remove_prefix(1);
                                    } else if (body.starts_with('<')) {
                                        m.greater = false;
                                        body.remove_prefix(1);
                                    } else {
                                        err.message = "expect: margin needs > or <";
                                        ok = false;
                                        break;
                                    }
                                    double v = 0.0;
                                    if (!((m.closure || m.drift_ratio || m.silence)
                                              ? parse_double(body, v)
                                              : parse_length(body, v)) ||
                                        v < 0.0) {
                                        err.message = "expect: bad margin value";
                                        ok = false;
                                        break;
                                    }
                                    m.value = v;
                                    e.margins.push_back(m);
                                }
                                expecting_separator = true;
                                p = sep == std::string_view::npos ? piece.size() : sep;
                            }
                            if (!ok) {
                                break;
                            }
                        }
                        if (ok && !expecting_separator) {
                            // The list ended on a separator: nothing after it.
                            err.message = is_reason ? "expect: empty reason in the list"
                                                    : "expect: empty margin clause";
                            ok = false;
                        }
                        i = j;
                    } else {
                        err.message = "expect: \"reason\" or \"margin\" clauses only";
                        ok = false;
                        break;
                    }
                }
                if (ok) {
                    sc.expects.push_back(e);
                }
            }
        } else if (head == "designate" || head == "emitter") {
            // designate at t=<s> shooter target <track|illuminate|off>
            // emitter   at t=<s> target <on|off>
            const bool designate = head == "designate";
            if (sc.targets.empty()) {
                err.message = std::string(head) + " before any target";
                ok = false;
            } else if (tok.size() != (designate ? 6u : 5u) || tok[1] != "at" ||
                       !tok[2].starts_with("t=") ||
                       (designate ? tok[3] != "shooter" : tok[3] != "target") ||
                       (designate && tok[4] != "target")) {
                err.message = designate ? "designate at t=<s> shooter target <track|illuminate|off>"
                                        : "emitter at t=<s> target <on|off>";
                ok = false;
            } else {
                Directive d;
                d.line = no;
                d.is_designate = designate;
                d.target = sc.targets.size() - 1;
                double t = 0.0;
                ok = parse_double(tok[2].substr(2), t) && t >= 0.0;
                if (!ok) {
                    err.message = std::string(head) + ": bad time \"" + std::string(tok[2]) + "\"";
                } else {
                    d.t_s = t;
                    const std::string_view word = designate ? tok[5] : tok[4];
                    if (designate) {
                        if (word == "track") {
                            d.value = wd::designation::kTrack;
                        } else if (word == "illuminate") {
                            d.value = wd::designation::kIlluminate;
                        } else if (word == "off") {
                            d.value = wd::designation::kNone;
                        } else {
                            err.message = "designate: track, illuminate or off";
                            ok = false;
                        }
                    } else if (word == "on") {
                        d.value = 1;
                    } else if (word == "off") {
                        d.value = 0;
                    } else {
                        err.message = "emitter: on or off";
                        ok = false;
                    }
                }
                if (ok) {
                    sc.directives.push_back(d);
                }
            }
        } else {
            err.message = "unknown statement \"" + std::string(head) + "\"";
            ok = false;
        }
        if (!ok) {
            ScenarioError e{no, err.message};
            std::fprintf(stderr, "%s:%d: %s\n", path.string().c_str(), no, e.message.c_str());
            return std::nullopt;
        }
    }
    const auto jets = std::ranges::count_if(sc.targets, &TargetSpec::is_jet);
    if (jets > 0 && (jets > 1 || (sc.have_shooter && sc.shooter.kind == ShooterKind::Jet))) {
        std::fprintf(stderr, "%s: one jet per scenario\n", path.string().c_str());
        return std::nullopt;
    }
    if (jets > 0 && !sc.flat) {
        std::fprintf(stderr, "%s: target jet needs flat ground\n", path.string().c_str());
        return std::nullopt;
    }
    if (sc.is_site_scenario()) {
        if (sc.have_shooter || !sc.shots.empty()) {
            std::fprintf(stderr, "%s: a site scenario has no shooter or shoot lines\n",
                         path.string().c_str());
            return std::nullopt;
        }
        if (!sc.site_hooks.empty() && sc.sites.empty()) {
            std::fprintf(stderr, "%s: site_hook without a site\n", path.string().c_str());
            return std::nullopt;
        }
    } else {
        if (!sc.have_shooter) {
            std::fprintf(stderr, "%s: no shooter line\n", path.string().c_str());
            return std::nullopt;
        }
        if (sc.shots.empty()) {
            std::fprintf(stderr, "%s: no shoot line\n", path.string().c_str());
            return std::nullopt;
        }
        if (!sc.site_hooks.empty()) {
            std::fprintf(stderr, "%s: site_hook without a site\n", path.string().c_str());
            return std::nullopt;
        }
    }
    if (sc.expects.empty()) {
        std::fprintf(stderr, "%s: no expect line\n", path.string().c_str());
        return std::nullopt;
    }
    return sc;
}

// --- the run ------------------------------------------------------------------

// A setup failure (bad theatre, unknown weapon, refused spawn): not a verdict,
// an error — main turns it into exit 2.
struct SetupError {
    std::string message;
};

// One shot's flight, tracked tick by tick.
struct Track {
    std::size_t shot = 0;
    sim::Entity mun{};
    sim::SimId mun_id{};
    std::size_t target = 0;
    sim::SimId target_id{};
    double launch_range = 0.0;
    double min_closure_window = 1.0;  // ShotResult::launcher_closure: Search phase only
    // Longest support silence (tick - last_support_tick) while the seeker
    // was in Search, measured from the first observed refresh so the
    // pre-launch last_support_tick of 0 does not count.
    double max_support_silence_s = 0.0;
    double ca_drift = 0.0;  // MunitionGuidance::drift at the closest approach
    // The closest-approach segment walk: the previous tick's positions, the
    // running minimum and the closing rates.
    double min_ca = 0.0;        // initialised to the launch range
    double best_closing = 0.0;  // the most positive closing seen: <= 0 never closed
    double ca_speed = 0.0;      // the munition's speed at the closest approach
    double ca_g = 0.0;          // its g_available there
    double ca_closing = 0.0;    // the closing rate at that tick
    sim::Tick end_tick = 0;
    sim::Vec3 mun_prev{};
    sim::Vec3 tgt_prev{};
    sim::Vec3 ca_velocity{};  // munition velocity at the closest approach
    sim::Vec3 ca_drift_direction{};
    sim::Vec3 tgt_vel_end{};
    std::uint32_t lock_ticks = 0;  // ticks the seeker sat in Track
    std::uint32_t saturated_g_ticks = 0;
    bool have_prev = false;
    bool window_closed = false;  // seeker first left Search: the window closes
    bool saw_memory = false;
    bool reacquired = false;
    bool seen_support = false;
    bool silence_closed = false;
    bool ca_has_drift = false;
    bool has_guidance = false;  // the munition has a MunitionGuidance
    bool has_seeker = false;
    // The end.
    bool done = false;
    bool ground_impact = false;
    std::uint8_t end_reason = 0;
    // W08 P4: the debug component's counters, snapshotted at the munition's
    // end (the component is destroyed with the munition). has_debug is false
    // for a munition of an older save (no component): the reason derivation
    // then behaves exactly as it did before the component existed.
    bool has_debug = false;
    std::uint8_t lock_loss_cause = 0;  // loss_cause::*; 0 is kNone: no loss recorded
};

struct ShotResult {
    std::string outcome = "unfired";  // hit | miss | unfired | unfinished
    bool outcome_hit = false;
    std::string reason = "unfired";
    double miss_distance_m = -1.0;
    double speed_at_ca = 0.0;
    double g_at_ca = 0.0;
    double lock_time_s = 0.0;
    double target_speed_loss_ms = 0.0;
    // The launcher's lowest closure while the seeker was in Search: its
    // velocity along its line to the target over its speed.
    // 1 straight at it, 0.5 at 60 degrees off (the jet radar's gimbal edge),
    // negative flying away. Once the seeker leaves Search the launcher's
    // the window has closed, so later ticks do not lower it.
    double launcher_closure = 0.0;
    double drift_expected_m = 0.0;  // perpendicular component of drift_direction * drift at CA
    double drift_ratio = 0.0;       // miss_distance_m / drift_expected_m
    bool memory_seen = false;
    bool reacquired = false;
    double support_silence_s = 0.0;  // longest gap between support refreshes, while in Search
    bool ground_impact = false;
    std::uint8_t end_reason = 0;
    sim::Tick end_tick = 0;
    bool fired = false;
    bool done = false;
};

struct RunResult {
    std::vector<ShotResult> shots;
    bool cap_reached = false;
    std::uint64_t hash = 0;
};

// The reason vocabulary the runner derives (the header lists what each
// means; the engine header documents the ordering). W08 P4 adds overload,
// fov and masked — the MunitionDebug component's counters derive them. W10b
// P6 adds sun — the lost-target end refined by the seeker's kSun cause.
// W12 P2 adds decoy — the lost-target end refined by the seeker's kDecoy
// cause. A reason outside this set is never derived by the runner — an expect naming one gets the
// "cannot derive" note and the closest derivable reason.
bool derivable_reason(std::string_view word) {
    return word == "none" || word == "fuze" || word == "ground" || word == "timeout" ||
           word == "slow" || word == "energy" ||
           // W08 P4: the debug component's counters derive these.
           word == "overload" || word == "fov" || word == "masked" ||
           // W10b P6: the lost-target end refined by the kSun loss cause.
           word == "sun" ||
           // W12 P2: the lost-target end refined by the kDecoy loss cause.
           word == "decoy" ||
           // W13 P3: the lost-target end refined by the radar seekers' causes.
           word == "notch" || word == "support_lost" || word == "range" ||
           // W08 final review: the engine derives the raw end names too; an
           // expect naming one was getting a false "cannot derive" note.
           word == "lost_target" || word == "dud" || word == "steps" || word == "unfinished" ||
           // A site engagement with no round fired (W15).
           word == "unfired";
}

// The miss reason, from state the sim already logs (the engine header's
// table and ordering note). W08 P4: the debug component's counters feed the
// overload reason and the lost-target refinement; a munition without the
// component (an older save) carries no counters and derives exactly as it
// did in P1.
std::string derive_reason(const ShotResult& r, const Track& t) {
    scen::reason::ReasonInput in;
    in.outcome_hit = r.outcome_hit;
    in.end_reason = t.end_reason;
    in.best_closing = t.best_closing;  // initialised to 0.0: "never closed"
    in.ca_speed = t.ca_speed;
    in.ground_impact = t.ground_impact;
    in.debug.present = t.has_debug;
    in.debug.saturated_g_ticks = t.saturated_g_ticks;
    in.debug.lock_loss_cause = t.lock_loss_cause;
    return scen::reason::derive_reason(in);
}

// Where a target sits: absolute coordinates, or a bearing and a range from
// the shooter on the local tangent plane (the scenario's scales are tens of
// kilometres; the plane is exact enough for a spawn), at its own altitude.
sim::Vec3 target_position(const TargetSpec& t, const sim::Vec3& shooter_ecef) {
    if (!t.by_bearing) {
        return sim::geo::to_ecef(
            {sim::degrees(t.lat_deg), sim::degrees(t.lon_deg), sim::metres(t.alt_m)});
    }
    const sim::geo::Geodetic g = sim::geo::to_geodetic(shooter_ecef);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    const double h = sim::degrees(t.bearing_deg).si();
    sim::Vec3 pos =
        shooter_ecef + n.north * (t.dist_m * dm::cos(h)) + n.east * (t.dist_m * dm::sin(h));
    // Lift or sink it to the scenario's altitude (the offset kept the
    // shooter's geodetic height).
    const sim::geo::Geodetic off = sim::geo::to_geodetic(pos);
    const sim::geo::NedFrame on = sim::geo::ned_frame(off.latitude, off.longitude);
    pos = pos - on.down * (t.alt_m - off.height.si());
    return pos;
}

// A stationary ground radar: what a `target emitter` is. Level with its nose
// toward the shooter, so the main beam of a switched-on emitter faces the
// launch. Health is low enough for one near burst against a ground category.
sim::Entity spawn_emitter(sim::World& world, const sim::Vec3& pos, const sim::Vec3& shooter,
                          std::uint8_t side) {
    sim::Ecs& ecs = world.ecs();
    const sim::Entity e = ecs.create<wd::Kinematics, wd::Signature, wd::Health>();
    wd::Kinematics& kin = ecs.get<wd::Kinematics>(e);
    kin.ecef = pos;
    kin.attitude = aim_attitude(pos, shooter);
    wd::Signature& sig = ecs.get<wd::Signature>(e);
    sig.rcs = {10.0, 10.0, 10.0};
    sig.size = 10.0;
    sig.category = wd::category::kGround;
    sig.side = side;
    ecs.get<wd::Health>(e).value = 0.25;
    return e;
}

// The published list for one ACMI sample: the Session's entities (the
// flight's vehicles — the jet — and the munitions, kind 100 + type) plus the
// drones and any bandit, which the runner moves in its own sim::Vehicles (the
// header's ordering note: they step after the fuze), so Session::entities
// does not see them. The same merge the P3b engagement test makes ("the
// Session::entities shape"): the live app needs no merge because its drones
// and bandits are registered in the flight's vehicles (fight.cpp adds the
// bandits there); the runner cannot, without changing the step order and
// with it the verdicts. Sorted by id, the published list's order.
std::vector<sim::EntityPose> acmi_poses(session::Session& session, sim::Vehicles& vehicles,
                                        const sim::World& world) {
    std::vector<sim::EntityPose> poses = session.entities(world);
    for (const sim::VehicleState& v : vehicles.states(world)) {
        poses.push_back({v.id.value, v.kind, v.ecef, v.velocity, v.attitude});
    }
    std::ranges::sort(poses, {}, &sim::EntityPose::id);
    return poses;
}

// `trace` (null: no trace) receives one row per (tick, live munition) every
// tr::kTraceEveryTicks ticks — the W08 P3a --trace dump (trace_engine.hpp).
// Rows are written as the run goes: ticks ascending, munition ids ascending
// within a tick.
// `acmi` (null: no ACMI) receives the engagement as Tacview objects (W08
// P3c): a jet-less sample every kAcmiEveryTicks ticks, one object per
// published entity, removals for the objects gone since the previous sample.
// The ACMI covers this one run — the caller passes the writer for the first
// seed only, like the trace.
// Synthetic ridge ground (W15 descend row, matching the unit-test
// pattern): flat at the scenario height except an east-west ridge
// 1200 m high on north offsets [3000, 7000] m from the first site
// (1000 m ramps). The site sits at offset 0, on flat ground.
class RidgeGround final : public sim::Ground {
public:
    void place(double lat_deg, double lon_deg, double base_m) {
        const sim::geo::Geodetic g{sim::degrees(lat_deg), sim::degrees(lon_deg),
                                   sim::metres(base_m)};
        site_ecef_ = sim::geo::to_ecef(g);
        ned_ = sim::geo::ned_frame(g.latitude, g.longitude);
        base_m_ = base_m;
    }
    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        up = -ned_.down;
        const double north = sim::dot(ecef - site_ecef_, ned_.north);
        double elev = base_m_;
        if (north > 2000.0 && north < 8000.0) {
            const double rise = (north - 2000.0) / 1000.0;
            const double fall = (8000.0 - north) / 1000.0;
            elev += 1200.0 * std::min({1.0, rise, fall});
        }
        const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
        return g.height.si() - elev;
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        sim::Vec3 up;
        if (height_above(a, up) < 0.0 || height_above(b, up) < 0.0) {
            return false;
        }
        constexpr int kSamples = 32;
        for (int i = 1; i <= kSamples; ++i) {
            if (height_above(a + (b - a) * (static_cast<double>(i) / (kSamples + 1)), up) < 0.0) {
                return false;
            }
        }
        return true;
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3& /*ecef*/) const override {
        return sim::SurfaceKind::Bare;
    }

private:
    sim::Vec3 site_ecef_{};
    sim::geo::NedFrame ned_{};
    double base_m_ = 0.0;
};

RunResult run_once(const Scenario& sc, std::uint64_t seed, const tg::DroneData& drone_data,
                   const flt::BanditData& bandit_data, bool verbose, tr::Writer* trace,
                   flt::AcmiWriter* acmi) {
    RunResult out;
    sim::World world(seed);
    sim::Ecs& ecs = world.ecs();

    // The ground: a baked theatre, or the flat plane at the scenario's height.
    std::unique_ptr<ter::Theatre> theatre;
    std::unique_ptr<ter::EnvironmentService> env_service;
    const sim::Ground* ground = nullptr;
    RidgeGround ridge;
    if (sc.ridge) {
        if (sc.sites.empty()) {
            throw SetupError{"ground ridge needs a site to place the ridge on"};
        }
        ridge.place(sc.sites.front().lat_deg, sc.sites.front().lon_deg, sc.ground_m);
        ground = &ridge;
    } else if (!sc.flat) {
        theatre = std::make_unique<ter::Theatre>();
        std::string error;
        if (!theatre->open(std::filesystem::path{VIPER_DATA_DIR} / "terrain" / sc.theatre, error)) {
            throw SetupError{"cannot open theatre " + sc.theatre + ": " + error};
        }
        env_service = std::make_unique<ter::EnvironmentService>(*theatre);
        ground = env_service.get();
    }

    session::Session session(world, VIPER_DATA_DIR, ground);
    // The drone mover after the session: in the Physics group the drones step
    // after the fuze (see the header's ordering note). The type goes through
    // Vehicles::add, which is what registers its step.
    sim::Vehicles vehicles(world);
    tg::DroneType& drone_type =
        vehicles.add(std::make_unique<tg::DroneType>(world, session.environment, drone_data));
    // The bandit mover, only for scenarios with a bandit target: the bandit
    // type is added only by scenarios that want bandits (the bandit.hpp
    // header — a world without one registers nothing and hashes as before).
    // It joins the same Vehicles container as the drones, so it steps with
    // them — after the session's Physics systems, the fuze included (the
    // header's ordering note).
    flt::BanditType* bandit_type = nullptr;
    for (const TargetSpec& t : sc.targets) {
        if (t.is_bandit) {
            // Through Vehicles::add, like the drone: that is what registers the
            // type's step, so the bandit's motion integrates with the world.
            bandit_type = &vehicles.add(std::make_unique<flt::BanditType>(
                world, vehicles, session.environment, bandit_data));
            break;
        }
    }

    const bool site_mode = sc.is_site_scenario();
    // The sites (W15): spawned through the session's SitesSystem; they
    // fire themselves, so the runner only tracks their munitions.
    std::vector<sim::Entity> site_ents;
    std::vector<sim::SimId> site_ids;
    if (site_mode) {
        if (sc.flat) {
            session.environment.set_flat_elevation(sc.ground_m);
        }
        if (sc.epoch_days.has_value()) {
            (void)wd::ensure_clock(ecs, *sc.epoch_days);
        }
        for (const SiteSpec& s : sc.sites) {
            const auto type = session.sites.definitions().find(s.type);
            if (!type.has_value()) {
                throw SetupError{
                    std::format("site line {}: type \"{}\" is not in data/sites", s.line, s.type)};
            }
            st::SiteSpawn spawn;
            spawn.lat_deg = s.lat_deg;
            spawn.lon_deg = s.lon_deg;
            spawn.side = s.side;
            spawn.site_type = *type;
            const sim::Entity e = session.sites.spawn(world, spawn);
            if (e.is_null()) {
                throw SetupError{std::format("site line {}: spawn refused", s.line)};
            }
            if (s.silent) {
                ecs.get<st::Site>(e).emission_order = 1;
            }
            site_ents.push_back(e);
            site_ids.push_back(ecs.sim_id(e));
        }
    }

    // The jet, as shooter or as defender (one per world).
    const auto spawn_jet = [&](double lat_deg, double lon_deg, double alt_m, double hdg_deg,
                               double speed_ms, std::uint8_t side) {
        flt::Spawn sp;
        sp.lat_deg = lat_deg;
        sp.lon_deg = lon_deg;
        sp.heading_deg = hdg_deg;
        sp.elevation = sc.ground_m;
        sp.altitude = alt_m;
        sp.tas = speed_ms;
        if (sc.epoch_days.has_value()) {
            sp.epoch_days = *sc.epoch_days;
        }
        if (env_service != nullptr) {
            session.flight.use_ground(ground, env_service->geoid_undulation(sim::degrees(lat_deg),
                                                                            sim::degrees(lon_deg)));
        }
        session.flight.populate(world, sp);
        // The one F-16 in the world, by kind.
        sim::Entity jet{};
        for (const sim::EntityPose& pose : session.flight.entities(world)) {
            if (pose.kind == flt::kind::kF16) {
                jet = ecs.find(sim::SimId{pose.id});
            }
        }
        if (jet.is_null()) {
            throw SetupError{"the jet did not spawn"};
        }
        // The jet's side is data-driven (the signature data); the scenario's
        // side statement must agree, or the LaunchState would lie.
        const std::uint8_t jet_side = ecs.get<wd::Signature>(jet).side;
        if (jet_side != side) {
            throw SetupError{
                std::format("the jet's side is {} (its signature data); the "
                            "scenario says side {}",
                            jet_side == 0 ? "blue" : "red", side == 0 ? "blue" : "red")};
        }
        return jet;
    };

    // The shooter.
    sim::Entity shooter{};
    sim::SimId shooter_id{};
    if (!site_mode && sc.shooter.kind == ShooterKind::Jet) {
        shooter = spawn_jet(sc.shooter.lat_deg, sc.shooter.lon_deg, sc.shooter.alt_m,
                            sc.shooter.hdg_deg, sc.shooter.speed_ms, sc.shooter.side);
        shooter_id = ecs.sim_id(shooter);
    } else if (!site_mode) {
        if (sc.flat) {
            // No jet to set the flat plane through populate(): the drones'
            // ground test reads the environment directly.
            session.environment.set_flat_elevation(sc.ground_m);
        }
        if (sc.epoch_days.has_value()) {
            (void)wd::ensure_clock(ecs, *sc.epoch_days);
        }
        tg::DroneSpawn ds;
        ds.lat_deg = sc.shooter.lat_deg;
        ds.lon_deg = sc.shooter.lon_deg;
        ds.altitude = sc.shooter.alt_m;
        ds.heading_deg = sc.shooter.hdg_deg;
        ds.speed = sc.shooter.speed_ms;
        ds.side = sc.shooter.side;
        ds.legs = sc.shooter.legs;
        shooter = drone_type.spawn(world, ds);
        if (shooter.is_null()) {
            throw SetupError{"the drone shooter was refused"};
        }
        shooter_id = ecs.sim_id(shooter);
    }

    // The targets.
    if (site_mode) {
        for (const TargetSpec& t : sc.targets) {
            if (t.by_bearing || t.is_emitter || t.is_bandit) {
                throw SetupError{"site scenarios place drone targets by absolute coordinates"};
            }
        }
    }
    const sim::Vec3 shooter_ecef = site_mode ? ecs.get<wd::Kinematics>(site_ents.front()).ecef
                                             : ecs.get<wd::Kinematics>(shooter).ecef;
    std::vector<sim::Entity> target_ents;
    std::vector<sim::SimId> target_ids;
    std::vector<double> target_spawn_speed;
    std::optional<jp::Pilot> pilot;  // flies the jet target
    for (const TargetSpec& t : sc.targets) {
        const sim::Vec3 pos = target_position(t, shooter_ecef);
        const sim::geo::Geodetic g = sim::geo::to_geodetic(pos);
        sim::Entity e;
        if (t.is_jet) {
            e = spawn_jet(t.lat_deg, t.lon_deg, t.alt_m, t.hdg_deg, t.speed_ms, t.side);
            if (t.health > 0.0) {
                ecs.get<wd::Health>(e).value = t.health;
            }
            pilot.emplace(t.jet_legs, t.hdg_deg, t.alt_m);
        } else if (t.is_emitter) {
            e = spawn_emitter(world, pos, shooter_ecef, t.side);
        } else if (t.is_bandit) {
            flt::BanditSpawn bs;
            bs.lat_deg = sim::to_degrees(g.latitude);
            bs.lon_deg = sim::to_degrees(g.longitude);
            bs.altitude = g.height.si();
            bs.heading_deg = t.hdg_deg;
            bs.speed = t.speed_ms;
            bs.behaviour = t.weave ? flt::BanditBehaviour::Weave : flt::BanditBehaviour::Straight;
            bs.target = shooter_id;
            e = bandit_type->spawn(world, bs);
            if (t.weave && t.weave_period_s > 0.0) {
                // The period is a scenario tuning knob and BanditSpawn has no
                // field for it; set it on the component before the first step
                // rather than widen the flight module's spawn API for the harness.
                ecs.get<flt::BanditAi>(e).weave_period = t.weave_period_s;
            }
        } else {
            tg::DroneSpawn ds;
            ds.lat_deg = sim::to_degrees(g.latitude);
            ds.lon_deg = sim::to_degrees(g.longitude);
            ds.altitude = g.height.si();
            ds.heading_deg = t.hdg_deg;
            ds.speed = t.speed_ms;
            ds.side = t.side;
            ds.legs = t.legs;
            e = drone_type.spawn(world, ds);
            if (!e.is_null() && t.health > 0.0) {
                ecs.get<wd::Health>(e).value = t.health;
            }
        }
        if (e.is_null()) {
            throw SetupError{std::format("target {} was refused ({})", t.line,
                                         t.is_bandit ? "bandit spawn" : "script?")};
        }
        target_ents.push_back(e);
        target_ids.push_back(ecs.sim_id(e));
        target_spawn_speed.push_back(t.speed_ms);
    }

    // The weapon types, and the edge shots' r_max (the launch zone of the
    // geometry at tick 0 — the envelope, not a prediction for this target).
    // Site scenarios have no shoot lines: the site picks its own weapon.
    std::vector<std::uint16_t> shot_types;
    std::vector<double> edge_ranges;
    std::vector<bool> radar_shot;
    std::size_t radar_shot_index = 0;
    if (!site_mode) {
        shot_types.assign(sc.shots.size(), 0);
        edge_ranges.assign(sc.shots.size(), 0.0);
        radar_shot.assign(sc.shots.size(), false);
        for (std::size_t i = 0; i < sc.shots.size(); ++i) {
            const ShotSpec& s = sc.shots[i];
            const std::optional<std::uint16_t> type = session.library.find(s.weapon);
            if (!type.has_value()) {
                throw SetupError{std::format("shoot line {}: weapon \"{}\" is not in the library",
                                             s.line, s.weapon)};
            }
            shot_types[i] = *type;
            if (s.by_edge) {
                const wp::LaunchZone zone = wp::launch_zone(
                    session.library[*type], session.environment, ecs.get<wd::Kinematics>(shooter),
                    ecs.get<wd::Kinematics>(target_ents[s.target]));
                if (!std::isfinite(zone.r_max)) {
                    throw SetupError{std::format(
                        "shoot line {}: \"at edge\" needs a finite r_max; \"{}\" has none "
                        "(an unguided weapon has no launch zone)",
                        s.line, s.weapon)};
                }
                edge_ranges[i] = s.edge_frac * zone.r_max;
            }
        }

    }  // !site_mode weapon types
    bool need_radar = false;
    if (!site_mode) {
        // The FCR (P8): a shot whose weapon carries an active radar seeker needs
        // the launcher's real radar to hold a lock — the midcourse fix rides the
        // radar's designation (weapons/support.cpp) and the seeker stays dark
        // until the support gate opens. The jet's pose comes from its
        // world::Kinematics (the flight system publishes it every tick) and the
        // radar reads the platform from the ECS (avionics/radar.cpp), so the jet
        // does not have to be in the runner's vehicles roster; the targets stay
        // roster-sourced.
        bool any_radar_shot = false;
        for (std::size_t i = 0; i < sc.shots.size(); ++i) {
            if (session.library[shot_types[i]].seeker.kind == wp::SeekerKind::RadarActive) {
                radar_shot[i] = true;
                if (!any_radar_shot) {
                    radar_shot_index = i;
                }
                any_radar_shot = true;
            }
        }
        // Only a jet carries the FCR (a drone shooter has no radar to drive).
        need_radar = any_radar_shot && sc.shooter.kind == ShooterKind::Jet;
        // A scripted designation writes the shooter's Emitter/Designation
        // directly; the real radar's write_lock writes the same components and
        // would overwrite a scripted illuminate. Reject the combination rather
        // than silently losing the script.
        if (need_radar && std::any_of(sc.directives.begin(), sc.directives.end(),
                                      [](const Directive& d) { return d.is_designate; })) {
            throw SetupError{
                "designate directives conflict with a jet radar shot: the real "
                "radar overwrites the scripted designation"};
        }

        // The jet's radar, when a shot needs it: created after the world and the
        // vehicles roster (it reads the targets from the roster) and declared
        // here so it outlives the run loop; the destruction order then tears it
        // down before the world — safe, its scan lambda only runs inside
        // world.step() in the loop below. Power on: Search, the scan starts.
    }  // !site_mode FCR
    std::unique_ptr<av::Radar> radar;
    sim::Entity radar_e{};
    if (!site_mode && need_radar) {
        radar = std::make_unique<av::Radar>(world, vehicles);
        radar_e = radar->install(world, shooter_id);
        if (!world.submit({world.tick(), av::command::kRadar, av::radar_setting::kPower, 1.0})) {
            throw SetupError{"the radar power-on command was refused"};
        }
    }

    // The run.
    std::vector<Track> tracks;
    std::vector<bool> fired(sc.shots.size(), false);
    std::vector<sim::Tick> fire_ticks(sc.shots.size(), 0);
    for (std::size_t i = 0; i < sc.shots.size(); ++i) {
        if (!sc.shots[i].by_edge) {
            fire_ticks[i] = static_cast<sim::Tick>(
                std::llround(sc.shots[i].t_s * static_cast<double>(sim::kBaseRateHz)));
        }
    }
    std::vector<sim::PresentationEvent> events;
    std::vector<tr::Row> trace_rows;  // this tick's rows, id-sorted before writing
    const auto fire = [&](std::size_t i) {
        const ShotSpec& s = sc.shots[i];
        wp::LaunchState ls;
        const wd::Kinematics& sk = ecs.get<wd::Kinematics>(shooter);
        const wd::Kinematics& tk = ecs.get<wd::Kinematics>(target_ents[s.target]);
        ls.ecef = sk.ecef;
        ls.velocity = sk.velocity;
        ls.attitude = aim_attitude(sk.ecef, tk.ecef);
        ls.launcher = shooter_id;
        ls.side = ecs.get<wd::Signature>(shooter).side;
        ls.target = target_ids[s.target];
        const sim::Entity m =
            wp::spawn_munition(world, session.library, shot_types[i], ls, &session.events);
        // spawn_munition cannot return null today (the type is pre-validated
        // via library.find and ecs.create always succeeds), but a future
        // spawn path could grow a failure mode: refuse it as a setup error
        // rather than track a null entity (review 137).
        if (m.is_null()) {
            throw SetupError{
                std::format("shoot line {}: the weapon \"{}\" was refused by "
                            "spawn_munition",
                            s.line, s.weapon)};
        }
        Track t;
        t.shot = i;
        t.mun = m;
        t.mun_id = ecs.sim_id(m);
        t.target = s.target;
        t.target_id = target_ids[s.target];
        t.have_prev = true;
        t.mun_prev = ls.ecef;
        t.tgt_prev = tk.ecef;
        t.launch_range = sim::norm(tk.ecef - sk.ecef);
        t.min_ca = t.launch_range;
        t.has_guidance = ecs.has<wp::MunitionGuidance>(m);
        t.has_seeker = ecs.has<wp::MunitionSeeker>(m);
        tracks.push_back(t);
        fired[i] = true;
        if (verbose) {
            std::printf("tick %llu: shot %zu (%s) fired at target %zu\n",
                        static_cast<unsigned long long>(world.tick()), i + 1, s.weapon.c_str(),
                        s.target + 1);
        }
    };

    // Scripted emitter / designation directives (W13 P2): applied before
    // world.step() when due, so the step processing that tick sees them.
    // An active designation's point_ecef follows its target every tick
    // until turned off.
    std::vector<sim::Tick> directive_ticks(sc.directives.size(), 0);
    for (std::size_t i = 0; i < sc.directives.size(); ++i) {
        directive_ticks[i] = static_cast<sim::Tick>(
            std::llround(sc.directives[i].t_s * static_cast<double>(sim::kBaseRateHz)));
    }
    std::vector<bool> directive_applied(sc.directives.size(), false);
    std::optional<std::size_t> active_designate;
    const auto ensure_emitter = [&](sim::Entity e) -> wd::Emitter& {
        if (!ecs.has<wd::Emitter>(e)) {
            ecs.add<wd::Emitter>(e, wd::Emitter{});
        }
        wd::Emitter& em = ecs.get<wd::Emitter>(e);
        em.kind = wd::emitter::kTrackRadar;
        em.power = 1.0;
        em.boresight_body = {1.0, 0.0, 0.0};
        em.beam_half_angle = 0.5;
        em.gimbal_limit = 0.5;
        return em;
    };
    const auto apply_directive = [&](std::size_t i) {
        const Directive& d = sc.directives[i];
        if (d.is_designate) {
            // A scripted launcher radar gimbals like the jet's.
            ensure_emitter(shooter).gimbal_limit = av::radar::kGimbalDeg / kRadToDeg;
            if (!ecs.has<wd::Designation>(shooter)) {
                ecs.add<wd::Designation>(shooter, wd::Designation{});
            }
            wd::Emitter& em = ecs.get<wd::Emitter>(shooter);
            wd::Designation& de = ecs.get<wd::Designation>(shooter);
            if (d.value == wd::designation::kNone) {
                em.on = 0;
                de.kind = wd::designation::kNone;
                active_designate.reset();
            } else {
                em.on = 1;
                de.target = target_ids[d.target];
                de.kind = d.value;
                de.point_ecef = ecs.get<wd::Kinematics>(target_ents[d.target]).ecef;
                active_designate = i;
            }
        } else {
            wd::Emitter& em = ensure_emitter(target_ents[d.target]);
            em.on = d.value;
        }
    };

    // Site hooks (W15): applied before the step that processes their
    // tick, on the first site.
    std::vector<sim::Tick> site_hook_ticks(sc.site_hooks.size(), 0);
    for (std::size_t i = 0; i < sc.site_hooks.size(); ++i) {
        site_hook_ticks[i] = static_cast<sim::Tick>(
            std::llround(sc.site_hooks[i].t_s * static_cast<double>(sim::kBaseRateHz)));
    }
    std::vector<bool> site_hook_applied(sc.site_hooks.size(), false);
    std::set<std::uint64_t> seen_site_muns;  // SimIds already tracked
    sim::Tick site_quiet_since = 0;          // last tick a site munition was live
    const sim::Tick site_end_tick =
        site_mode
            ? static_cast<sim::Tick>(std::llround((sc.duration_s > 0.0 ? sc.duration_s : 120.0) *
                                                  static_cast<double>(sim::kBaseRateHz)))
            : kTickCap;

    bool cap_reached = true;
    std::set<std::uint64_t> acmi_seen;  // the ACMI objects of the last sample
    sim::Tick acmi_last_tick = 0;       // the last tick the loop processed
    while (world.tick() < (site_mode ? site_end_tick : kTickCap)) {
        const sim::Tick tick = world.tick();
        acmi_last_tick = tick;
        // Site hooks due this tick.
        for (std::size_t i = 0; i < sc.site_hooks.size(); ++i) {
            if (!site_hook_applied[i] && tick >= site_hook_ticks[i]) {
                site_hook_applied[i] = true;
                const SiteHook& h = sc.site_hooks[i];
                st::Site& s = ecs.get<st::Site>(site_ents.front());
                switch (h.kind) {
                    case SiteHook::Kind::Silent: s.emission_order = 1; break;
                    case SiteHook::Kind::Normal: s.emission_order = 0; break;
                    case SiteHook::Kind::Kill:
                        ecs.get<wd::Health>(site_ents.front()).value = 0.0;
                        ecs.get<wd::Health>(site_ents.front()).dead = 1;
                        break;
                    case SiteHook::Kind::Deplete: s.rounds_ready = 0; break;
                }
            }
        }
        // The FCR's TMS up (P8): while the radar is searching, point it at
        // the target the radar shot rides — the cursor is the target's range
        // and its bearing from the jet's nose, positive right (the convention
        // Radar::geometry uses; the jet's pose from its Kinematics, the
        // target's from its own). kDesignate is a no-op outside Search, so
        // submitting every tick is safe; a lock lost in flight is re-made.
        // The cursor rides the first radar shot's target: correct when all
        // radar shots engage the same target (the common case); a scenario
        // firing radar shots at different targets is not supported and would
        // end honestly as "unfinished".
        if (radar != nullptr && ecs.get<av::RadarState>(radar_e).mode == av::RadarMode::Search) {
            const wd::Kinematics& jk = ecs.get<wd::Kinematics>(shooter);
            const wd::Kinematics& tk =
                ecs.get<wd::Kinematics>(target_ents[sc.shots[radar_shot_index].target]);
            const av::Radar::Frame f = av::Radar::frame_of(jk.ecef, jk.velocity, jk.attitude);
            const sim::Vec3 rel = tk.ecef - jk.ecef;
            const double az_deg = dm::atan2(sim::dot(rel, f.y), sim::dot(rel, f.x)) * kRadToDeg;
            world.submit({tick, av::command::kRadar, av::radar_setting::kDesignate,
                          av::radar::pack_cursor(sim::norm(rel), az_deg)});
        }
        // Scripted emitter / designation directives due this tick, then
        // refresh an active designation's point on the target.
        for (std::size_t i = 0; i < sc.directives.size(); ++i) {
            if (!directive_applied[i] && tick >= directive_ticks[i]) {
                apply_directive(i);
                directive_applied[i] = true;
            }
        }
        if (active_designate.has_value()) {
            const Directive& d = sc.directives[*active_designate];
            if (ecs.has<wd::Designation>(shooter)) {
                ecs.get<wd::Designation>(shooter).point_ecef =
                    ecs.get<wd::Kinematics>(target_ents[d.target]).ecef;
            }
        }
        // Fire the shots due this tick, in scenario order.
        for (std::size_t i = 0; i < sc.shots.size(); ++i) {
            if (fired[i]) {
                continue;
            }
            if (!sc.shots[i].by_edge) {
                if (tick >= fire_ticks[i]) {
                    // A radar-seeker shot is held until the launcher's radar
                    // holds a lock (P8): fired into no lock it would ride no
                    // support fix and its seeker would stay dark — a silent
                    // miss. The scenario's t= is then the earliest, not the
                    // exact, fire tick. (With no radar created — a drone
                    // shooter — nothing is held.)
                    if (radar != nullptr && radar_shot[i] &&
                        ecs.get<av::RadarState>(radar_e).mode != av::RadarMode::Track) {
                        continue;
                    }
                    fire(i);
                }
            } else {
                const sim::Vec3 m = ecs.get<wd::Kinematics>(shooter).ecef;
                const sim::Vec3 p = ecs.get<wd::Kinematics>(target_ents[sc.shots[i].target]).ecef;
                if (sim::norm(p - m) <= edge_ranges[i]) {
                    fire(i);
                }
            }
        }
        if (pilot.has_value()) {
            jp::Threat threat{shooter_ecef, std::nullopt};
            const sim::Vec3 jet_ecef = session.flight.view(world).ecef;
            for (const Track& t : tracks) {
                if (t.done) {
                    continue;
                }
                const double range = sim::norm(t.mun_prev - jet_ecef);
                if (!threat.munition_range.has_value() || range < *threat.munition_range) {
                    threat = {t.mun_prev, range};
                }
            }
            pilot->fly(world, session.flight, threat, verbose);
        }
        world.step();
        if (site_mode) {
            // Discover munitions the site just launched and start
            // tracking them (target from the seeker's intended, else
            // the first target).
            std::vector<sim::Entity> fresh;
            ecs.each<wp::MunitionBody>([&](sim::Entity e, const wp::MunitionBody& b) {
                if (std::find(site_ids.begin(), site_ids.end(), b.launcher) != site_ids.end() &&
                    !seen_site_muns.contains(ecs.sim_id(e).value)) {
                    seen_site_muns.insert(ecs.sim_id(e).value);
                    fresh.push_back(e);
                }
            });
            for (const sim::Entity e : fresh) {
                Track t;
                t.shot = 0;
                t.mun = e;
                t.mun_id = ecs.sim_id(e);
                t.target = 0;
                if (ecs.has<wp::MunitionSeeker>(e)) {
                    const sim::SimId intended = ecs.get<wp::MunitionSeeker>(e).intended;
                    for (std::size_t k = 0; k < target_ids.size(); ++k) {
                        if (target_ids[k] == intended) {
                            t.target = k;
                        }
                    }
                }
                t.target_id = target_ids[t.target];
                const wd::Kinematics& tk = ecs.get<wd::Kinematics>(target_ents[t.target]);
                t.have_prev = true;
                t.mun_prev = ecs.get<wp::MunitionBody>(e).s.ecef;
                t.tgt_prev = tk.ecef;
                t.launch_range = sim::norm(tk.ecef - t.mun_prev);
                t.min_ca = t.launch_range;
                t.has_guidance = ecs.has<wp::MunitionGuidance>(e);
                t.has_seeker = ecs.has<wp::MunitionSeeker>(e);
                tracks.push_back(t);
            }
        }
        session.drain_events(world, events);
        if (verbose) {
            for (const sim::PresentationEvent& e : events) {
                std::printf("tick %llu: event %u entity %llu\n",
                            static_cast<unsigned long long>(e.tick),
                            static_cast<unsigned>(static_cast<std::uint8_t>(e.kind)),
                            static_cast<unsigned long long>(e.entity));
            }
        }
        for (const sim::PresentationEvent& e : events) {
            if (e.kind == sim::EventKind::GroundImpact) {
                for (Track& t : tracks) {
                    if (t.mun_id.value == e.entity) {
                        t.ground_impact = true;
                    }
                }
            }
        }
        // The tracked flights.
        bool all_done = !tracks.empty();
        for (Track& t : tracks) {
            if (t.done) {
                continue;
            }
            const wp::MunitionBody& b = ecs.get<wp::MunitionBody>(t.mun);
            if (b.phase == wp::phase::kDead) {
                t.done = true;
                site_quiet_since = tick;  // quiet period runs from the last live round
                t.end_reason = b.end_reason;
                t.end_tick = tick;
                t.tgt_vel_end = ecs.get<wd::Kinematics>(target_ents[t.target]).velocity;
                // W08 P4: snapshot the debug counters at the end — the
                // component is destroyed with the munition (kDeathDelay),
                // and the entity is alive here (the snapshot happens the
                // tick the munition ends). A munition of an older save has
                // no component: has_debug stays false and the reason
                // derivation skips the counters.
                t.has_debug = ecs.has<wp::MunitionDebug>(t.mun);
                if (t.has_debug) {
                    const wp::MunitionDebug& d = ecs.get<wp::MunitionDebug>(t.mun);
                    t.saturated_g_ticks = d.saturated_g_ticks;
                    t.lock_loss_cause = d.lock_loss_cause;
                }
                continue;
            }
            all_done = false;
            if (trace != nullptr && tick % tr::kTraceEveryTicks == 0) {
                // One trace row per live munition every kTraceEveryTicks
                // ticks (W08 P3a, the plan's "every 10 ticks"): the
                // end-of-tick state of the tick that just ran. A dead
                // munition had no row (the check above); a munition fired at
                // a tick that is not a multiple of the cadence has no row at
                // its fire tick — its first row is at the next multiple.
                // The guidance pointer is null for a munition with no
                // MunitionGuidance and the seeker pointer null for one with
                // no seeker; the row's command_g and seeker columns are nan
                // then, honestly (test_round has neither at all).
                trace_rows.push_back(
                    tr::make_row(tick, t.mun_id.value, b,
                                 t.has_guidance ? &ecs.get<wp::MunitionGuidance>(t.mun) : nullptr,
                                 t.has_seeker ? &ecs.get<wp::MunitionSeeker>(t.mun) : nullptr));
            }
            const sim::Vec3 mpos = b.s.ecef;
            const wd::Kinematics& tk = ecs.get<wd::Kinematics>(target_ents[t.target]);
            const wd::Kinematics& sk =
                ecs.get<wd::Kinematics>(site_mode ? site_ents.front() : shooter);
            const sim::Vec3 line = tk.ecef - sk.ecef;
            const double denom = sim::norm(line) * sim::norm(sk.velocity);
            if (denom > 0.0) {
                const double closure = sim::dot(line, sk.velocity) / denom;
                // Midcourse window: only while the seeker is in Search.
                // Leaving Search closes the window
                // for good, so a later Memory/Search return does not reopen it.
                if (!t.window_closed) {
                    if (t.has_seeker &&
                        ecs.get<wp::MunitionSeeker>(t.mun).state != wp::seeker_state::kSearch) {
                        t.window_closed = true;
                    } else {
                        t.min_closure_window = std::min(t.min_closure_window, closure);
                    }
                }
            }
            if (t.has_seeker) {
                const std::uint8_t state = ecs.get<wp::MunitionSeeker>(t.mun).state;
                if (!t.silence_closed && t.has_guidance) {
                    const std::uint32_t last =
                        ecs.get<wp::MunitionGuidance>(t.mun).last_support_tick;
                    if (last > 0) {
                        t.seen_support = true;
                    }
                    if (t.seen_support) {
                        const double silence =
                            static_cast<double>(tick - static_cast<sim::Tick>(last)) /
                            static_cast<double>(sim::kBaseRateHz);
                        t.max_support_silence_s = std::max(t.max_support_silence_s, silence);
                    }
                    if (state != wp::seeker_state::kSearch) {
                        t.silence_closed = true;
                    }
                }
                if (state == wp::seeker_state::kMemory) {
                    t.saw_memory = true;
                } else if (state == wp::seeker_state::kTrack && t.saw_memory) {
                    t.reacquired = true;
                }
            }
            if (t.have_prev) {
                const wp::Approach a =
                    wp::closest_approach(t.tgt_prev - t.mun_prev, tk.ecef - mpos);
                const sim::Vec3 rel = tk.ecef - mpos;
                const double range = sim::norm(rel);
                double closing = 0.0;
                if (range > 1e-9) {
                    closing = -sim::dot(rel / range, tk.velocity - b.s.velocity);
                }
                t.best_closing = std::max(t.best_closing, closing);
                if (a.distance < t.min_ca) {
                    t.min_ca = a.distance;
                    t.ca_speed = b.s.speed;
                    t.ca_g = b.s.g_available;
                    t.ca_closing = closing;
                    t.ca_velocity = b.s.velocity;
                    if (t.has_guidance) {
                        const wp::MunitionGuidance& g = ecs.get<wp::MunitionGuidance>(t.mun);
                        t.ca_drift_direction = g.drift_direction;
                        t.ca_drift = g.drift;
                        t.ca_has_drift = sim::norm(g.drift_direction) > 0.5;
                    }
                }
            }
            t.mun_prev = mpos;
            t.tgt_prev = tk.ecef;
            if (t.has_seeker &&
                ecs.get<wp::MunitionSeeker>(t.mun).state == wp::seeker_state::kTrack) {
                ++t.lock_ticks;
            }
        }
        if (trace != nullptr && !trace_rows.empty()) {
            // DR-02: a tick's rows go out in munition-id order. The tracks are
            // in fire order, which is id order today, but the sort makes the
            // guarantee unconditional. A failed write is recorded in the
            // writer; the caller reports it by name after the run.
            std::ranges::sort(trace_rows, [](const tr::Row& a, const tr::Row& b) {
                return a.munition < b.munition;
            });
            for (const tr::Row& row : trace_rows) {
                trace->write_row(row);
            }
            trace_rows.clear();
        }
        // The ACMI sample (W08 P3c): a jet-less sample every kAcmiEveryTicks
        // ticks, holding the end-of-tick state of the tick that just ran —
        // the same tick the trace rows describe. One object per published
        // entity via acmi_entities (the published list is sorted by id; the
        // poses are written in that order), then the seen-set removal: an
        // object of the previous sample that is gone from the published list
        // now gets its removal line — the pattern the viper app's acmi_objects
        // uses. ACMI has no discrete event lines, so the plan's events are
        // implicit: launch is a munition's first object line, fuzed/destroyed
        // its removal, and lock/lock-lost reads off the SeekerState property
        // changing across samples (an unguided round has no seeker, so it
        // carries neither property — honestly absent). The jet path (frame())
        // is deliberately NOT called here: the runner has no player JetView
        // pipeline; a jet shooter's jet is written as an ordinary object of
        // the published list, once.
        if (acmi != nullptr && tick % kAcmiEveryTicks == 0) {
            const std::vector<sim::EntityPose> poses = acmi_poses(session, vehicles, world);
            acmi->sample(static_cast<double>(tick) * sim::kTickSeconds);
            flt::acmi_entities(*acmi, world, session.environment, poses,
                               session.environment.atmosphere().geoid_undulation);
            std::set<std::uint64_t> now;
            for (const sim::EntityPose& p : poses) {
                now.insert(p.id);
            }
            for (const std::uint64_t id : acmi_seen) {
                if (!now.contains(id)) {
                    acmi->remove(id);
                }
            }
            acmi_seen = std::move(now);
        }
        events.clear();
        bool pending = false;
        for (std::size_t i = 0; i < sc.shots.size(); ++i) {
            pending = pending || !fired[i];
        }
        // Site scenarios have no shoot lines, so `pending` is always
        // false: the quiet-period rule below is the only early end.
        if (!site_mode && !pending && all_done) {
            cap_reached = false;
            break;
        }
        if (site_mode && !tracks.empty() && all_done &&
            tick - site_quiet_since >= static_cast<sim::Tick>(10.0 * sim::kBaseRateHz)) {
            // Every site round is done and none has appeared for 10 s:
            // the site has spent its shots at this track (or its track
            // dropped) and the engagement is over.
            cap_reached = false;
            break;
        }
        if (site_mode && tracks.empty() && tick >= site_end_tick) {
            cap_reached = false;
            break;
        }
    }

    if (site_mode && world.tick() >= site_end_tick) {
        cap_reached = false;  // ran to the scenario's duration, not the tick cap
    }
    // The per-shot results.
    out.cap_reached = cap_reached;
    out.hash = world.state_hash();
    const wp::DamageLog* dmg = wp::damage_log(world);
    if (site_mode) {
        // One aggregate result for the engagement: a hit if any site
        // round killed its target; the reason (for a miss) from the
        // first finished round, so a single-round miss reports its
        // own reason. No round at all is a miss with reason unfired.
        out.shots.resize(1);
        ShotResult& r = out.shots[0];
        const Track* first_done = nullptr;
        for (const Track& c : tracks) {
            if (c.done && first_done == nullptr) {
                first_done = &c;
            }
            if (!c.done) {
                continue;
            }
            bool damaged = false;
            if (dmg != nullptr) {
                for (std::size_t k = 0; k < dmg->size(); ++k) {
                    const wp::DamageRecord rec = dmg->at(k);
                    if (rec.event.target == c.target_id && rec.event.munition == c.mun_id) {
                        damaged = true;
                    }
                }
            }
            if (damaged && ecs.get<wd::Health>(target_ents[c.target]).dead != 0) {
                r.outcome_hit = true;
                r.fired = true;
                r.miss_distance_m = c.min_ca;
                r.lock_time_s =
                    static_cast<double>(c.lock_ticks) / static_cast<double>(sim::kBaseRateHz);
                r.target_speed_loss_ms = target_spawn_speed[c.target] - sim::norm(c.tgt_vel_end);
            }
        }
        if (r.outcome_hit) {
            r.done = true;
            r.outcome = "hit";
            r.reason = "none";
        } else if (first_done != nullptr) {
            r.done = true;
            r.fired = true;
            r.miss_distance_m = first_done->min_ca;
            r.lock_time_s =
                static_cast<double>(first_done->lock_ticks) / static_cast<double>(sim::kBaseRateHz);
            r.target_speed_loss_ms =
                target_spawn_speed[first_done->target] - sim::norm(first_done->tgt_vel_end);
            r.support_silence_s = first_done->max_support_silence_s;
            ShotResult probe;
            probe.outcome_hit = false;
            r.reason = derive_reason(probe, *first_done);
            r.outcome = "miss";
        } else if (tracks.empty()) {
            r.outcome = "miss";
            r.reason = "unfired";
            r.miss_distance_m = -1.0;
            r.done = true;
        } else {
            // A round was launched but is still flying: fired, not done.
            r.fired = true;
            r.outcome = "unfinished";
            r.reason = "unfinished";
            r.miss_distance_m = -1.0;
        }
        return out;
    }
    out.shots.resize(sc.shots.size());
    for (std::size_t i = 0; i < sc.shots.size(); ++i) {
        ShotResult& r = out.shots[i];
        const Track* t = nullptr;
        for (const Track& c : tracks) {
            if (c.shot == i) {
                t = &c;
            }
        }
        if (t == nullptr) {
            r.outcome = "unfired";
            r.reason = "unfired";
            continue;
        }
        r.fired = true;
        r.done = t->done;
        if (!t->done) {
            r.outcome = "unfinished";
            r.reason = "unfinished";
            continue;
        }
        // A hit: the target's Health is dead and this shot's burst is in the
        // damage log. A drone that crashed on its own is a miss.
        bool damaged = false;
        if (dmg != nullptr) {
            for (std::size_t k = 0; k < dmg->size(); ++k) {
                const wp::DamageRecord rec = dmg->at(k);
                if (rec.event.target == t->target_id && rec.event.munition == t->mun_id) {
                    damaged = true;
                }
            }
        }
        const wd::Health& health = ecs.get<wd::Health>(target_ents[t->target]);
        r.outcome_hit = health.dead != 0 && damaged;
        r.outcome = r.outcome_hit ? "hit" : "miss";
        r.miss_distance_m = t->min_ca;
        r.speed_at_ca = t->ca_speed;
        r.g_at_ca = t->ca_g;
        r.lock_time_s = static_cast<double>(t->lock_ticks) / static_cast<double>(sim::kBaseRateHz);
        r.target_speed_loss_ms = target_spawn_speed[t->target] - sim::norm(t->tgt_vel_end);
        r.launcher_closure = t->min_closure_window;
        r.memory_seen = t->saw_memory;
        r.reacquired = t->reacquired;
        r.support_silence_s = t->max_support_silence_s;
        if (t->ca_has_drift && sim::norm(t->ca_velocity) > 1e-9) {
            const sim::Vec3 dir = t->ca_velocity / sim::norm(t->ca_velocity);
            const sim::Vec3 drift_vec = t->ca_drift_direction * t->ca_drift;
            r.drift_expected_m = sim::norm(drift_vec - dir * sim::dot(drift_vec, dir));
            if (r.drift_expected_m > 1e-9) {
                r.drift_ratio = t->min_ca / r.drift_expected_m;
            }
        }
        r.ground_impact = t->ground_impact;
        r.end_reason = t->end_reason;
        r.end_tick = t->end_tick;
        r.reason = derive_reason(r, *t);
    }
    // The ACMI dump ends with the engagement. A munition that died in the
    // tick the run ended in is still in the published list — the dynamics
    // keep a dead round for one full second so presentation and the runner
    // see the end state, then destroy it (munition_system.cpp) — and the run
    // stops at the death tick, so the in-sample removal that carries the
    // fuzed/destroyed event when the run outlives the corpse would never be
    // written. Write it here, in a final sample at the last tick the loop
    // processed: the object's last sample is its last one, and the removal
    // line ends it. A munition already removed in-sample (its corpse was
    // destroyed while the run went on) is no longer in acmi_seen and is
    // skipped; a round still flying at the tick cap is not done and stays.
    if (acmi != nullptr) {
        bool any_left = false;
        for (const Track& t : tracks) {
            if (t.done && acmi_seen.contains(t.mun_id.value)) {
                any_left = true;
            }
        }
        if (any_left) {
            // W08 final review: if the loop's last processed tick was already
            // an ACMI sample tick, the in-loop sample above opened it and wrote
            // the corpse object; skip the extra sample() so the file does not
            // carry a duplicate #T marker. The removals apply from the current
            // file position either way.
            if (acmi_last_tick % kAcmiEveryTicks != 0) {
                acmi->sample(static_cast<double>(acmi_last_tick) * sim::kTickSeconds);
            }
            for (const Track& t : tracks) {
                if (t.done && acmi_seen.contains(t.mun_id.value)) {
                    acmi->remove(t.mun_id.value);
                }
            }
        }
    }
    return out;
}

// --- the verdict ----------------------------------------------------------------

struct Verdict {
    bool ok = true;
    std::vector<std::string> failures;  // each names a scenario line
    std::vector<std::string> notes;     // e.g. reasons the runner cannot derive
};

std::string join(const std::vector<std::string>& parts, std::string_view sep) {
    std::string out;
    for (std::size_t i = 0; i < parts.size(); ++i) {
        if (i > 0) {
            out += sep;
        }
        out += parts[i];
    }
    return out;
}

std::string margin_text(const MarginSpec& m) {
    return std::format(
        "{}{}{:.3f}{}",
        m.silence ? "silence" : (m.drift_ratio ? "drift" : (m.closure ? "closure" : "miss")),
        m.greater ? ">" : "<", m.value, (m.closure || m.drift_ratio || m.silence) ? "" : " m");
}

// The expect lines against the run's results. Every failure names the
// scenario line (the plan's acceptance: a wrong expect fails naming the line).
Verdict evaluate(const Scenario& sc, const std::vector<ShotResult>& results) {
    Verdict v;
    for (std::size_t i = 0; i < sc.expects.size(); ++i) {
        const ExpectSpec& e = sc.expects[i];
        const ShotResult& r = results[i];
        const std::string line = std::format("line {}", e.line);
        for (const std::string& word : e.reasons) {
            if (!derivable_reason(word)) {
                v.notes.push_back(
                    std::format("{}: the runner cannot derive the reason \"{}\"; the closest "
                                "derivable reason is \"{}\"",
                                line, word, r.reason));
            }
        }
        if ((!r.fired || !r.done) && !(sc.is_site_scenario() && r.done)) {
            v.failures.push_back(
                std::format("{}: shot {} was {} — no verdict possible (a shot that does not fly "
                            "is a scenario error)",
                            line, i + 1, r.outcome));
            v.ok = false;
            continue;
        }
        // A site engagement with no round fired is a miss (the site
        // stayed silent, had no rounds or never saw the target); a
        // reason check on it has nothing to derive from beyond "unfired".
        if (sc.is_site_scenario() && !r.fired) {
            if (r.outcome_hit != e.outcome_hit) {
                v.failures.push_back(std::format("{}: expected {}, shot {} was {} (no round fired)",
                                                 line, e.outcome_hit ? "hit" : "miss", i + 1,
                                                 r.outcome));
                v.ok = false;
            }
            // "unfired" is the one reason a no-shot run can carry.
            if (!e.reasons.empty() && !(e.reasons.size() == 1 && e.reasons[0] == "unfired")) {
                v.failures.push_back(std::format("{}: expected reason {}, shot {} was \"unfired\"",
                                                 line, join(e.reasons, "|"), i + 1));
                v.ok = false;
            }
            continue;
        }
        if (r.outcome_hit != e.outcome_hit) {
            v.failures.push_back(
                std::format("{}: expected {}, shot {} was {} (miss_distance {:.3f} m)", line,
                            e.outcome_hit ? "hit" : "miss", i + 1, r.outcome, r.miss_distance_m));
            v.ok = false;
        }
        if (!e.reasons.empty()) {
            bool reason_ok = false;
            for (const std::string& word : e.reasons) {
                reason_ok = reason_ok || word == r.reason;
            }
            if (!reason_ok) {
                v.failures.push_back(std::format("{}: expected reason {}, shot {} was \"{}\"", line,
                                                 join(e.reasons, "|"), i + 1, r.reason));
                v.ok = false;
            }
        }
        if (e.require_memory && !(r.memory_seen && r.reacquired)) {
            v.failures.push_back(std::format(
                "{}: expected a Memory entry and re-acquisition, shot {} had memory_seen={} "
                "reacquired={}",
                line, i + 1, r.memory_seen ? "true" : "false", r.reacquired ? "true" : "false"));
            v.ok = false;
        }
        for (const MarginSpec& m : e.margins) {
            const double got =
                m.silence ? r.support_silence_s
                          : (m.drift_ratio ? r.drift_ratio
                                           : (m.closure ? r.launcher_closure : r.miss_distance_m));
            const bool met = m.greater ? got > m.value : got < m.value;
            if (!met) {
                v.failures.push_back(
                    std::format("{}: margin {} not met (got {:.3f})", line, margin_text(m), got));
                v.ok = false;
            }
        }
    }
    return v;
}

// Seeds must agree: the same outcome and reason per shot, and the same verdict
// (the plan: "run seeds 1..N; all must agree"). The miss distance is NOT
// compared for equality: a guided round's track noise is drawn from the
// per-seed stream, so it legitimately varies; the margin verdicts, which bound
// it, are evaluated per seed. A disagreement message reports the spread. The
// messages name the seeds as they ran (seeds_to_run's list, not 1..N
// positions), each result with its own seed.
void check_seed_agreement(const Scenario& /*sc*/, const std::vector<std::uint64_t>& seeds,
                          std::vector<RunResult>& runs, std::vector<Verdict>& verdicts) {
    for (std::size_t s = 1; s < runs.size(); ++s) {
        for (std::size_t i = 0; i < runs[0].shots.size(); ++i) {
            const ShotResult& a = runs[0].shots[i];
            const ShotResult& b = runs[s].shots[i];
            if (a.outcome != b.outcome || a.reason != b.reason) {
                verdicts[s].failures.push_back(std::format(
                    "seeds disagree: seed {} shot {} gave {}/{} at {:.3f} m, seed {} gave "
                    "{}/{} at {:.3f} m (spread {:.3f} m)",
                    seeds[0], i + 1, a.outcome.c_str(), a.reason.c_str(), a.miss_distance_m,
                    seeds[s], b.outcome.c_str(), b.reason.c_str(), b.miss_distance_m,
                    std::abs(a.miss_distance_m - b.miss_distance_m)));
                verdicts[s].ok = false;
            }
        }
        if (verdicts[s].ok != verdicts[0].ok) {
            verdicts[s].failures.push_back(std::format(
                "seeds disagree: seed {} verdict differs from seed {}", seeds[s], seeds[0]));
            verdicts[s].ok = false;
        }
    }
}

void print_shot(const ShotResult& r, const ShotSpec& s, std::size_t index) {
    std::printf("shot %zu: %s at target %zu (%s)\n", index + 1, s.weapon.c_str(), s.target + 1,
                s.by_edge ? std::format("edge {}", s.edge_frac).c_str()
                          : std::format("t={:.3f} s", s.t_s).c_str());
    std::printf("  outcome:           %s\n", r.outcome.c_str());
    if (r.fired && r.done) {
        std::printf("  miss_distance:     %.3f m\n", r.miss_distance_m);
        std::printf("  reason:            %s\n", r.reason.c_str());
        std::printf("  speed_at_end:      %.3f m/s (at the closest approach)\n", r.speed_at_ca);
        std::printf("  g_available_at_end %.3f g (at the closest approach)\n", r.g_at_ca);
        std::printf("  lock_time:         %.3f s\n", r.lock_time_s);
        std::printf("  target_speed_loss: %.3f m/s\n", r.target_speed_loss_ms);
        std::printf("  launcher_closure:  %.3f (midcourse window)\n", r.launcher_closure);
        std::printf("  support_silence:   %.3f s (Search max)\n", r.support_silence_s);
        std::printf("  seeker memory:     %s, reacquired: %s\n", r.memory_seen ? "yes" : "no",
                    r.reacquired ? "yes" : "no");
        if (r.drift_expected_m > 0.0) {
            std::printf("  drift_expected:    %.3f m, drift_ratio: %.3f\n", r.drift_expected_m,
                        r.drift_ratio);
        }
        std::printf("  end:               end_reason %u at tick %llu%s\n",
                    static_cast<unsigned>(r.end_reason),
                    static_cast<unsigned long long>(r.end_tick),
                    r.ground_impact ? ", ground impact" : "");
    }
}

// One scenario, all its seeds: run, evaluate, agree, report. Returns the
// verdict (and prints the report). The report shows the first run; --verbose
// shows every seed. `acmi` (null: no ACMI) receives the first seed's run only
// — one ACMI file is one engagement, like the trace.
Verdict run_scenario(const Scenario& sc, const tg::DroneData& drone_data,
                     const flt::BanditData& bandit_data, bool verbose, bool summary_row,
                     std::FILE* csv, tr::Writer* trace, flt::AcmiWriter* acmi) {
    // The seeds this scenario runs (the factored selection, unit-tested in
    // tests/unit/test_scenario_seeds.cpp): "seeds N" runs 1..N, "seed N"
    // alone runs N, neither runs seed 1. (Review 137 W1: the old loop ran
    // 1..seeds and never ran sc.seed.)
    const std::vector<std::uint64_t> seeds = scen::seeds_to_run({sc.seed, sc.seeds, sc.seeds_set});
    if (trace != nullptr && seeds.size() > 1) {
        // The trace is one engagement's dump, and a CSV has one header: it
        // covers the first seed's run — the run the report shows — and says
        // so rather than silently dropping the rest.
        std::fprintf(stderr,
                     "--trace: the trace covers the first seed's run only (the run the report "
                     "shows); %zu seeds ran\n",
                     seeds.size());
    }
    if (acmi != nullptr && seeds.size() > 1) {
        // The ACMI file is one engagement's dump: the first seed's run, the
        // run the report shows (the seeds agree, so the dump is the
        // engagement's).
        std::fprintf(stderr,
                     "--acmi: the ACMI covers the first seed's run only (the run the report "
                     "shows); %zu seeds ran\n",
                     seeds.size());
    }
    std::vector<RunResult> runs;
    std::vector<Verdict> verdicts;
    runs.reserve(seeds.size());
    verdicts.reserve(seeds.size());
    for (std::size_t s = 0; s < seeds.size(); ++s) {
        runs.push_back(run_once(sc, seeds[s], drone_data, bandit_data, verbose,
                                s == 0 ? trace : nullptr, s == 0 ? acmi : nullptr));
        verdicts.push_back(evaluate(sc, runs.back().shots));
    }
    check_seed_agreement(sc, seeds, runs, verdicts);

    if (!summary_row) {
        if (sc.seeds_set) {
            std::printf("scenario: %s (seeds 1..%u)\n", sc.path.string().c_str(), sc.seeds);
        } else {
            std::printf("scenario: %s (seed %llu)\n", sc.path.string().c_str(),
                        static_cast<unsigned long long>(sc.seed));
        }
        for (std::size_t seed = 0; seed < runs.size(); ++seed) {
            if (seed > 0 && !verbose) {
                break;  // the agreement check covers the rest
            }
            if (verbose && seed > 0) {
                std::printf("--- seed %llu ---\n", static_cast<unsigned long long>(seeds[seed]));
            }
            for (std::size_t i = 0; i < runs[seed].shots.size(); ++i) {
                if (sc.is_site_scenario()) {
                    const ShotResult& r = runs[seed].shots[i];
                    std::printf(
                        "site engagement: %s (reason %s, miss_distance %.3f m, lock_time %.3f s)\n",
                        r.outcome.c_str(), r.reason.c_str(), r.miss_distance_m, r.lock_time_s);
                } else {
                    print_shot(runs[seed].shots[i], sc.shots[i], i);
                }
            }
            if (runs[seed].cap_reached) {
                std::printf("note: the tick cap (%.0f s) was reached with flights open\n",
                            static_cast<double>(kTickCap) / static_cast<double>(sim::kBaseRateHz));
            }
            if (verbose) {
                std::printf("state hash: %016llx\n",
                            static_cast<unsigned long long>(runs[seed].hash));
            }
        }
        for (const std::string& note : verdicts[0].notes) {
            std::printf("note: %s\n", note.c_str());
        }
        for (std::size_t seed = 0; seed < verdicts.size(); ++seed) {
            for (const std::string& failure : verdicts[seed].failures) {
                std::printf("%s: %s\n", seed == 0 ? "FAIL" : "FAIL (seed agreement)",
                            failure.c_str());
            }
        }
    }
    // The overall verdict: every seed's, seed agreement included.
    Verdict overall = verdicts[0];
    for (const Verdict& v : verdicts) {
        overall.ok = overall.ok && v.ok;
    }
    if (summary_row && csv != nullptr) {
        for (std::size_t seed = 0; seed < runs.size(); ++seed) {
            for (std::size_t i = 0; i < runs[seed].shots.size(); ++i) {
                const ShotResult& r = runs[seed].shots[i];
                std::fprintf(csv, "%s,%llu,%zu,%s,%s,%.3f,%.3f,%.3f,%s\n",
                             sc.path.filename().string().c_str(),
                             static_cast<unsigned long long>(seeds[seed]), i + 1, r.outcome.c_str(),
                             r.reason.c_str(), r.miss_distance_m, r.lock_time_s,
                             r.target_speed_loss_ms, verdicts[seed].ok ? "pass" : "fail");
            }
        }
    }
    if (!summary_row) {
        std::printf("scenario verdict: %s%s\n", overall.ok ? "PASS" : "FAIL",
                    sc.seeds_set && sc.seeds > 1
                        ? (overall.ok ? " (all seeds agree)" : " (seeds disagree)")
                        : "");
    }
    return overall;
}

}  // namespace

// --- main ------------------------------------------------------------------------

int main(int argc, char** argv) {
    std::string file;
    std::string summary_out;
    std::string summary_dir;
    std::string trace_path;
    std::string acmi_path;
    bool verbose = false;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        const auto value = [&]() -> std::string {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "%s needs a value\n", argv[i]);
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--verbose") {
            verbose = true;
        } else if (a == "--summary") {
            summary_out = value();
        } else if (a == "--dir") {
            summary_dir = value();
        } else if (a == "--acmi") {
            acmi_path = value();
        } else if (a == "--trace") {
            trace_path = value();
        } else if (!a.starts_with("-") && file.empty()) {
            file = a;
        } else {
            std::fprintf(stderr, "unknown argument %s\n", argv[i]);
            return 2;
        }
    }

    if (!summary_out.empty() || !summary_dir.empty()) {
        if (summary_out.empty() || summary_dir.empty()) {
            std::fprintf(stderr, "--summary and --dir go together\n");
            return 2;
        }
        if (!trace_path.empty()) {
            // The golden mode runs every scenario in the directory; one trace
            // file has one header and one engagement. Named, not guessed.
            std::fprintf(stderr, "--trace goes with a single scenario, not --summary/--dir\n");
            return 2;
        }
        if (!acmi_path.empty()) {
            // One ACMI file is one engagement, like the trace file.
            std::fprintf(stderr, "--acmi goes with a single scenario, not --summary/--dir\n");
            return 2;
        }
        // The golden mode: one CSV row per (scenario, seed, shot) for every
        // scenario in the directory, compared exactly by
        // tools/ci/scenario_summary_check.py.
        std::vector<std::filesystem::path> files;
        for (const auto& entry : std::filesystem::directory_iterator(summary_dir)) {
            if (entry.path().extension() == ".scn" && entry.is_regular_file()) {
                files.push_back(entry.path());
            }
        }
        std::ranges::sort(files);
        std::FILE* csv = std::fopen(summary_out.c_str(), "wb");
        if (csv == nullptr) {
            std::fprintf(stderr, "cannot write %s\n", summary_out.c_str());
            return 2;
        }
        std::fprintf(csv,
                     "scenario,seed,shot,outcome,reason,miss_distance_m,lock_time_s,"
                     "target_speed_loss_ms,verdict\n");
        tg::DroneData drone_data;
        flt::BanditData bandit_data;
        try {
            drone_data = tg::DroneData::load(std::filesystem::path{VIPER_DATA_DIR} / "world");
            bandit_data = flt::BanditData::load(std::filesystem::path{VIPER_DATA_DIR} / "ai" /
                                                "bandit_l1.csv");
        } catch (const std::exception& e) {
            std::fprintf(stderr, "cannot load the target data: %s\n", e.what());
            std::fclose(csv);
            return 2;
        }
        bool all_ok = true;
        for (const auto& path : files) {
            std::optional<Scenario> sc = parse_scenario(path);
            if (!sc.has_value()) {
                std::fprintf(stderr, "%s does not parse\n", path.string().c_str());
                std::fclose(csv);
                return 2;
            }
            bool scenario_ok = true;
            try {
                scenario_ok =
                    run_scenario(*sc, drone_data, bandit_data, verbose, true, csv, nullptr, nullptr)
                        .ok;
            } catch (const SetupError& e) {
                std::fprintf(stderr, "%s: %s\n", path.string().c_str(), e.message.c_str());
                std::fclose(csv);
                return 2;
            } catch (const std::exception& e) {
                std::fprintf(stderr, "%s: %s\n", path.string().c_str(), e.what());
                std::fclose(csv);
                return 2;
            }
            all_ok = scenario_ok && all_ok;
        }
        if (std::fclose(csv) != 0) {
            std::fprintf(stderr, "cannot finish %s\n", summary_out.c_str());
            return 2;
        }
        std::printf("%zu scenario%s summarised to %s\n", files.size(), files.size() == 1 ? "" : "s",
                    summary_out.c_str());
        return all_ok ? 0 : 1;
    }

    if (file.empty()) {
        std::fprintf(stderr,
                     "usage: viper_wpn_scenario <file.scn> [--verbose] [--trace <file>] "
                     "[--acmi <file>]\n"
                     "       viper_wpn_scenario --summary <out.csv> --dir <dir> [--verbose]\n");
        return 2;
    }
    std::optional<Scenario> sc = parse_scenario(file);
    if (!sc.has_value()) {
        return 2;
    }
    tg::DroneData drone_data;
    flt::BanditData bandit_data;
    try {
        drone_data = tg::DroneData::load(std::filesystem::path{VIPER_DATA_DIR} / "world");
        bandit_data =
            flt::BanditData::load(std::filesystem::path{VIPER_DATA_DIR} / "ai" / "bandit_l1.csv");
    } catch (const std::exception& e) {
        std::fprintf(stderr, "cannot load the target data: %s\n", e.what());
        return 2;
    }
    if (verbose) {
        viper::core::Logger::instance().add_sink(std::make_shared<viper::core::ConsoleSink>());
        viper::core::Logger::instance().set_level(viper::core::LogLevel::Info);
    }
    // The trace file (W08 P3a --trace): opened and headed here; the writer
    // records a failed write for the report at the end. A trace that could
    // not be written is a named error (exit 2), like the summary CSV's.
    std::FILE* trace_file = nullptr;
    std::unique_ptr<tr::Writer> tracer;
    if (!trace_path.empty()) {
        trace_file = std::fopen(trace_path.c_str(), "wb");
        if (trace_file == nullptr) {
            std::fprintf(stderr, "cannot write %s\n", trace_path.c_str());
            return 2;
        }
        tracer = std::make_unique<tr::Writer>(trace_file);
        if (!tracer->write_header()) {
            std::fprintf(stderr, "cannot write the trace header to %s\n", trace_path.c_str());
            std::fclose(trace_file);
            return 2;
        }
    }
    // The ACMI file (W08 P3c --acmi): opened here, like the trace file, and
    // closed by the writer's destructor. The reference time is the scenario's
    // date, or the world's default epoch — the instant the headless app
    // hardcodes ("2026-10-15T18:30:00Z") — when the scenario names none. The
    // writer's only failure surface it exposes is the open (ok()); a failed
    // open is a named error (exit 2), like the trace/summary paths.
    std::unique_ptr<flt::AcmiWriter> acmi;
    if (!acmi_path.empty()) {
        const double epoch_days = sc->epoch_days.value_or(wd::kDefaultEpochDays);
        acmi = std::make_unique<flt::AcmiWriter>(acmi_path, sc->path.stem().string(),
                                                 iso_utc(epoch_days));
        if (!acmi->ok()) {
            std::fprintf(stderr, "cannot write %s\n", acmi_path.c_str());
            return 2;
        }
    }
    Verdict v;
    try {
        v = run_scenario(*sc, drone_data, bandit_data, verbose, false, nullptr, tracer.get(),
                         acmi.get());
    } catch (const SetupError& e) {
        std::fprintf(stderr, "%s: %s\n", sc->path.string().c_str(), e.message.c_str());
        return 2;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s: %s\n", sc->path.string().c_str(), e.what());
        return 2;
    }
    if (trace_file != nullptr) {
        if (tracer->failed()) {
            std::fprintf(stderr, "cannot finish the trace %s\n", trace_path.c_str());
            std::fclose(trace_file);
            return 2;
        }
        if (std::fclose(trace_file) != 0) {
            std::fprintf(stderr, "cannot finish %s\n", trace_path.c_str());
            return 2;
        }
    }
    return v.ok ? 0 : 1;
}
