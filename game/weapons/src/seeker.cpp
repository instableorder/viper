// The infrared seeker system (W10's state machine, W10b's signal model): the
// plan's seven steps per munition in flight, at 100 Hz (W10b P3 adds the
// Memory clock, the track_tau filter and the run time). See seeker.hpp.
#include "weapons_internal.hpp"

#include <viper/core/dmath.hpp>
#include <viper/core/profile.hpp>
#include <viper/sensors/imaging.hpp>
#include <viper/sensors/infrared.hpp>
#include <viper/sensors/laser.hpp>
#include <viper/sensors/radar.hpp>
#include <viper/sim/tick.hpp>
#include <viper/weapons/body.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/weapons/seeker.hpp>
#include <viper/world/aspect.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace viper::weapons {
namespace {

// Direction and range floors, the same values and jobs the guidance system's
// copies have (guidance.cpp keeps its own, file-local): kMinLos for a unit
// vector's norm, a small floor for a direction that must exist. Far below any
// physical value: they only bite on a degenerate state, where the output is
// meaningless anyway and must stay finite.
constexpr double kMinLos = 1e-9;
constexpr double kMinRange = 1e-6;  // m: below this there is no direction

// A source the seeker may see, snapshotted at the start of the step. The
// Signature and Kinematics are copied (not pointed at): the snapshot is taken
// before any munition is processed, and copying keeps it valid for the whole
// step whatever the ECS does with its chunks afterwards. The full Kinematics
// is carried, not just the pose: sensors::ir_signal and sensors::look take
// the source's Kinematics. The velocity is carried for the later W10b parts;
// ir_signal currently reads only the position and attitude.
struct Candidate {
    sim::Entity entity{};
    sim::SimId id{};
    world::Kinematics kin{};
    world::Signature sig{};
};

// An emitter the seeker may home on or be illuminated by, snapshotted with
// the candidates: entities having Emitter + Kinematics (Designation default
// when absent). Semi-active seekers read the Designation for illumination;
// anti-radiation seekers read the Emitter itself.
struct EmitterSource {
    sim::Entity entity{};
    sim::SimId id{};
    world::Kinematics kin{};
    world::Emitter emitter{};
    world::Designation designation{};
};

// The candidate-list filter shared by the Memory re-acquisition scan and the
// main candidate pass (review m4, one definition so the two cannot drift):
// not the munition itself (it sits at the munition's own position, range 0,
// degenerate, and is excluded by entity anyway), not the launcher, and the
// category inside the target_categories mask — the shared category_admitted
// (seeker.hpp), which the pre-launch rail seeker runs too (review 160 M1).
// Wrong-aircraft hazard (W13): the launcher alone is excluded — it is the
// shooter, range ~0 at launch. Every other entity admitted by
// target_categories is ranked, side not exempt: a seeker that goes active
// early can take a friendly.
bool is_candidate(const Candidate& c, sim::Entity self, sim::Entity launcher, std::uint8_t mask) {
    if (c.entity == self) {
        return false;
    }
    if (!launcher.is_null() && c.entity == launcher) {
        return false;
    }
    return category_admitted(c.sig.category, mask);
}

// Which gate a candidate fails, or kOk when it is lockable. The gates live
// in one place (the review's W7: Search and Track used to run them inline,
// in two orders); `evaluate_candidate`'s `want_cause` picks the order:
//
//   Loss-cause order (want_cause true): the recorded order — co-located
//   first (no direction, no signal — the closest of the loss causes), then
//   terrain, then field of view, then lockability. The physical block is the
//   strongest statement about a lost target, then the head pointing, then
//   the weakness (worker report 112; review 113 M6 kept this order for
//   the cause: signal first would call a masked target "cold"). Run once,
//   on the held target, when a Track is lost.
//
//   Per-update order (want_cause false): only kOk is observable — Search and
//   Track both run it every update and never record a cause from it — so the
//   cheap FOV gate runs first and the signal (whose line of sight is the
//   terrain raycast, the expensive part) only for a candidate in view (review
//   115 W-A). An out-of-view candidate pays for no raycast; a masked one has
//   signal 0, so the lockability gate drops it: the outcomes are unchanged,
//   LOS is pure. Costs: one raycast per in-view candidate (inside ir_signal)
//   plus the threshold's 1-25 for a lockable one.
namespace gate {
inline constexpr std::uint8_t kOk = 0;
inline constexpr std::uint8_t kFov = 1;
inline constexpr std::uint8_t kMasked = 2;
inline constexpr std::uint8_t kSignal = 3;
inline constexpr std::uint8_t kNotch = 4;  // radar only
inline constexpr std::uint8_t kRange = 5;  // radar only: out of range or co-located
}  // namespace gate

// One candidate's evaluation against the seeker head: the shared gate chain
// both Search and Track run (the W10b door: Track picks from the evaluated
// candidates, a centroid sums over them). Pure — everything is computed from
// the snapshot, no live ECS reads. The candidate-list filter (is_candidate:
// the munition itself, the launcher, the category mask) is applied before
// this, by both the Memory re-acquisition scan and the main candidate pass.
// `dir` and `signal` are meaningful only on kOk.
struct Evaluation {
    // Named `result`, not `gate`: the member and the `namespace gate` that
    // holds the values share the name otherwise (review 115 m6).
    std::uint8_t result = gate::kOk;
    sim::Vec3 dir{};      // unit, munition -> candidate
    double signal = 0.0;  // the candidate's IR signal at its real range
    double range = 0.0;   // m, munition -> candidate (the radar gates set it)
    // The signal it needed: the sensitivity, times the clutter of the ground
    // behind it (sensors::ir_threshold). Set once the gate chain reaches the
    // lockability test; until then (or for a candidate that fails an earlier
    // gate) it is the plain sensitivity, which is also what the telemetry
    // reports for a head with nothing in view.
    double threshold = 0.0;
};

Evaluation evaluate_candidate(const Candidate& c, const world::Kinematics& sensor,
                              const sim::Vec3& head, double fov, const sensors::IrParams& ir,
                              const world::Environment& env, bool want_cause) {
    Evaluation ev{};
    ev.threshold = ir.sensitivity;
    const sim::Vec3& origin = sensor.ecef;
    const sim::Vec3 rel = c.kin.ecef - origin;
    const double range = sim::norm(rel);
    if (!(range > kMinRange)) {
        ev.result = gate::kSignal;  // co-located: no direction, no signal
        return ev;
    }
    ev.dir = rel * (1.0 / range);
    double ccos = sim::dot(head, ev.dir);
    ccos = ccos < -1.0 ? -1.0 : (ccos > 1.0 ? 1.0 : ccos);
    const bool in_fov = core::dm::acos(ccos) <= fov;
    // Lockability: W02's full signal (atmospheric loss and skin heating on
    // top of the heat x aspect blend / range^2: rear hot, front weak, so the
    // tail aspect locks further than the nose aspect) against the threshold
    // the ground behind the source sets (W10b: looking down at hot ground
    // raises it). The signal holds a line-of-sight raycast and the threshold
    // a ground ray (ground_hit: 1 + 24 line-of-sight calls), so both are
    // taken only when a gate needs them (after the FOV gate), the threshold
    // only for a source that has a signal at all — a masked or silent one
    // (the signal is zero without line of sight) cannot lock against any
    // threshold.
    const auto lockable = [&]() {
        ev.signal = sensors::ir_signal(env, ir, sensor, c.kin, c.sig);
        if (!(ev.signal > 0.0)) {
            return false;
        }
        // sensor -> source along the real range; the look is the ray ir_threshold
        // extends past the source to find what lies behind it.
        const sensors::Look l = sensors::look(sensor, head, c.kin);
        ev.threshold = sensors::ir_threshold(env, ir, origin, l);
        return ev.signal > ev.threshold;
    };
    if (want_cause) {
        // Loss-cause order — terrain, then FOV, then signal.
        if (!env.line_of_sight(origin, c.kin.ecef)) {
            ev.result = gate::kMasked;
            return ev;
        }
        if (!in_fov) {
            ev.result = gate::kFov;
            return ev;
        }
        if (!lockable()) {
            ev.result = gate::kSignal;  // not lockable: strictly above the threshold
            return ev;
        }
        return ev;
    }
    // Per-update order: only kOk is observable, so the FOV gate runs first and the
    // signal (with its raycast) after it (review 115 W-A). A masked source has
    // signal 0 and fails lockable(), so no separate terrain gate is needed —
    // identical outcomes, LOS is pure.
    if (!in_fov) {
        ev.result = gate::kFov;
        return ev;
    }
    if (!lockable()) {
        ev.result = gate::kSignal;
        return ev;
    }
    return ev;
}

// The radar seeker's version of evaluate_candidate (W13 "Detectable"): the
// same Evaluation, the radar's gates. `head` is the beam axis and `beam` its
// half-angle (field_of_view in both Search and Track); `body` is
// the gimbal limit's reference (a zero body — a round at rest — skips the
// gimbal test, like the clamp). Detectable = inside the beam and the gimbal
// limit, line of sight, range <= radar_range(the aspect rcs) and not notched.
// There is no threshold/clutter test and no sun (a radar does not see them).
// `signal` is the return strength rcs / range^4 (W13: candidates rank by it)
// and `threshold` the strength at the radar's reference range, so signal >
// threshold reads the same as "inside the radar range" in telemetry.
// Cause order (want_cause): terrain, field of view (beam or gimbal), notch,
// range; the per-update order runs the cheap gates first (the ground raycasts
// of the line of sight and the notch last) — LOS is pure, same outcomes.
double radar_threshold(const sensors::RadarParams& radar) noexcept {
    const double r2 = radar.reference_range * radar.reference_range;
    const double r4 = r2 * r2;
    return radar.reference_rcs / (r4 > kMinRange ? r4 : kMinRange);
}

Evaluation evaluate_radar(const Candidate& c, const world::Kinematics& sensor,
                          const sim::Vec3& head, const sim::Vec3& body, double beam,
                          const Seeker& seeker, const world::Environment& env, bool want_cause,
                          const std::vector<EmitterSource>* illuminators = nullptr) {
    Evaluation ev{};
    ev.threshold = radar_threshold(seeker.radar);
    const sim::Vec3 rel = c.kin.ecef - sensor.ecef;
    const double range = sim::norm(rel);
    if (!(range > kMinRange)) {
        ev.result = gate::kRange;  // co-located: no direction, no return
        return ev;
    }
    ev.range = range;
    ev.dir = rel * (1.0 / range);
    double ccos = sim::dot(head, ev.dir);
    ccos = ccos < -1.0 ? -1.0 : (ccos > 1.0 ? 1.0 : ccos);
    const sensors::Look look = sensors::look(sensor, body, c.kin);
    const bool in_view =
        core::dm::acos(ccos) <= beam &&
        (!(sim::norm(body) > kMinLos) ||
         (look.off_boresight <= seeker.gimbal_limit &&
          (seeker.radar.gimbal_limit <= 0.0 || look.off_boresight <= seeker.radar.gimbal_limit)));
    const double rcs =
        world::blend(c.sig.rcs, world::aspect_weights(look.direction, c.kin.attitude));
    const double r2 = range * range;
    ev.signal = rcs / (r2 * r2);
    // The range test is the only gate the semi-active seeker replaces:
    // with illuminators supplied, detectable means some illuminator
    // designates this candidate and the bistatic geometry closes; else the
    // monostatic radar_range of the aspect rcs. All other gates are shared.
    bool in_range = range <= sensors::radar_range(seeker.radar, rcs);
    if (illuminators != nullptr) {
        in_range = false;
        for (const EmitterSource& illum : *illuminators) {
            if (illum.emitter.on &&
                (illum.emitter.kind == world::emitter::kSearchRadar ||
                 illum.emitter.kind == world::emitter::kTrackRadar) &&
                illum.designation.kind == world::designation::kIlluminate &&
                illum.designation.target == c.id &&
                sensors::bistatic_seen(env, seeker.radar, illum.kin.ecef, illum.emitter.power, rcs,
                                       c.kin.ecef, sensor.ecef)) {
                in_range = true;
                break;
            }
        }
    }
    const auto notched = [&]() {
        return sensors::in_notch(env, seeker.radar, sensor, c.kin, look);
    };
    if (want_cause) {
        if (!env.line_of_sight(sensor.ecef, c.kin.ecef)) {
            ev.result = gate::kMasked;
        } else if (!in_view) {
            ev.result = gate::kFov;
        } else if (notched()) {
            ev.result = gate::kNotch;
        } else if (!in_range) {
            ev.result = gate::kRange;
        }
        return ev;
    }
    if (!in_view) {
        ev.result = gate::kFov;
    } else if (!in_range) {
        ev.result = gate::kRange;
    } else if (!env.line_of_sight(sensor.ecef, c.kin.ecef)) {
        ev.result = gate::kMasked;
    } else if (notched()) {
        ev.result = gate::kNotch;
    }
    return ev;
}

// The sun's pull on a head looking along `head` from `origin`: ir_sun's cone
// test, then the sun must be visible from the munition — above the local
// horizon and not behind terrain (a ray of kSunRay along the sun direction),
// like every real source (ir_signal returns 0 without line of sight). Zero
// when it does not pull; otherwise the strength, with `dir` the sun's
// direction. The visibility checks run only when the cone test passes.
constexpr double kSunRay = 1e5;  // m: how far the terrain ray looks for a ridge

double sun_pull(const world::Environment& env, const sim::World& world, const sensors::IrParams& ir,
                const sim::Vec3& head, const sim::Vec3& origin, sim::Vec3& dir) {
    const double strength = sensors::ir_sun(env, world, ir, head);
    if (!(strength > 0.0)) {
        return 0.0;
    }
    dir = env.sun_direction(world);
    if (!(sim::dot(dir, env.down(origin)) < 0.0)) {
        return 0.0;  // below the horizon
    }
    return env.line_of_sight(origin, origin + dir * kSunRay) ? strength : 0.0;
}

// The unit vector `cur` rotated toward the unit vector `want` by at most
// `max_angle` radians (Rodrigues about cur x want; the n(n.v)(1-cos) term is
// zero because n is square to cur). Snaps onto `want` when it is already
// within the step. An anti-parallel `want` (angle pi) has no rotation plane:
// the head stays — the gimbal clamp downstream still applies. Pure.
sim::Vec3 rotate_toward(const sim::Vec3& cur, const sim::Vec3& want, double max_angle) noexcept {
    double c = sim::dot(cur, want);
    c = c < -1.0 ? -1.0 : (c > 1.0 ? 1.0 : c);
    const double angle = core::dm::acos(c);
    if (angle <= kMinLos) {
        return cur;  // already on the target
    }
    const sim::Vec3 n0 = sim::cross(cur, want);
    const double n_norm = sim::norm(n0);
    if (n_norm < kMinLos) {
        return cur;  // anti-parallel: no defined rotation plane
    }
    const double step = max_angle < angle ? max_angle : angle;
    const sim::Vec3 n = n0 * (1.0 / n_norm);
    // cos^2 + sin^2 is 1 to rounding; re-normalise so the axis stays unit.
    const sim::Vec3 out = cur * core::dm::cos(step) + sim::cross(n, cur) * core::dm::sin(step);
    const double out_norm = sim::norm(out);
    return out * (1.0 / out_norm);
}

// `axis` clamped to within `gimbal` radians of the unit body axis `body`: the
// projection keeps the direction as close to `axis` as the cone allows (the
// plan: "stop at gimbal_limit from the body axis"). A negative gimbal (bad
// data; the loader only checks finite) collapses the cone to its edge — the
// data's business, not guarded here. Pure.
sim::Vec3 clamp_gimbal(const sim::Vec3& axis, const sim::Vec3& body, double gimbal) noexcept {
    double c = sim::dot(axis, body);
    c = c < -1.0 ? -1.0 : (c > 1.0 ? 1.0 : c);
    if (core::dm::acos(c) <= gimbal) {
        return axis;  // inside the cone
    }
    sim::Vec3 perp = axis - body * c;
    const double pn = sim::norm(perp);
    if (pn >= kMinLos) {
        perp = perp * (1.0 / pn);
    } else {
        // Degenerate: axis is parallel to body (inside the cone already, so
        // unreachable) or anti-parallel to it (no defined perpendicular).
        // Take the coordinate axis least aligned with body — the same stable
        // basis apply_track_noise uses — so the clamp stays total.
        const double ax = std::fabs(body.x);
        const double ay = std::fabs(body.y);
        const double az = std::fabs(body.z);
        const sim::Vec3 ref = (ax <= ay && ax <= az) ? sim::Vec3{1.0, 0.0, 0.0}
                              : (ay <= az)           ? sim::Vec3{0.0, 1.0, 0.0}
                                                     : sim::Vec3{0.0, 0.0, 1.0};
        perp = sim::normalized(sim::cross(body, ref));
    }
    return body * core::dm::cos(gimbal) + perp * core::dm::sin(gimbal);
}

// The IR head's half-angle once it holds a track.
double track_fov(const Seeker& seeker) noexcept {
    return seeker.field_of_view * seeker.track_fov_factor;
}

// The turn carrying unit `from` onto unit `to` in `dt`, as a rate vector.
sim::Vec3 rotation_rate(const sim::Vec3& from, const sim::Vec3& to, double dt) noexcept {
    double c = sim::dot(from, to);
    c = c < -1.0 ? -1.0 : (c > 1.0 ? 1.0 : c);
    const double angle = core::dm::acos(c);
    if (angle > kMinLos) {
        const sim::Vec3 n = sim::cross(from, to);
        const double nn = sim::norm(n);
        if (nn > kMinLos) {
            return n * (angle / (dt * nn));
        }
    }
    return {};
}

// W12 rejection: does a decoy seen at `dir` with `signal` trip a gate against
// its own previous Track update? `risen` receives the latched rise result.
bool decoy_rejected(const Seeker& seeker, const MunitionSeeker& sk, sim::SimId id,
                    const sim::Vec3& dir, double signal, sim::Tick now, bool& risen) noexcept {
    const auto at = std::find(sk.decoys.id.begin(), sk.decoys.id.end(), id);
    if (at == sk.decoys.id.end() || now <= sk.prev_tick) {
        return false;
    }
    const auto i = static_cast<std::size_t>(at - sk.decoys.id.begin());
    const double elapsed = static_cast<double>(now - sk.prev_tick) * sim::kTickSeconds;
    risen =
        sk.decoys.risen[i] || (seeker.rise_gate > 0.0 &&
                               signal > sk.decoys.signal[i] * (1.0 + seeker.rise_gate * elapsed));
    const bool separated = seeker.separation_gate > 0.0 &&
                           sim::norm(rotation_rate(sk.decoys.los[i], dir, elapsed) - sk.los_rate) >
                               seeker.separation_gate;
    return risen || separated;
}

void clear_history(MunitionSeeker& sk) noexcept {
    sk.decoys = {};
    sk.prev_tick = 0;
    sk.decoy_contributor = {};
}

// The terminal Off: Off for good, the cause recorded, the timer contract
// honoured (the Off entry starts guidance's ballistic clock — the W09 C1
// resolution: the seeker owns its state, guidance's existing
// Off-with-no-aim-point entry handles the round from here). The target is
// cleared: the seeker tracks nothing now. The held los, los_rate, axis and
// signal stay as they were (telemetry; the round is ballistic anyway). Two
// callers (W10b P3): the loss of a Track with memory_time 0 (the W10 door —
// no Memory phase), and the Memory expiry, which passes the cause the Memory
// entry recorded (the loss's own reason, held to the end of the flight).
void lose(MunitionSeeker& sk, std::uint8_t cause, sim::Tick now) noexcept {
    sk.state = seeker_state::kOff;
    sk.loss_cause = cause;
    sk.state_since_tick = static_cast<std::uint32_t>(now);
    sk.target = sim::SimId{};
    clear_history(sk);
}

// The Memory entry (plan step 6, W10b P3): a lost Track is not gone for good
// — the seeker coasts on the last track for memory_time, trying to
// re-acquire. The cause is recorded now (this is where the seeker knows why
// the track was lost) and held to the terminal Off or cleared on a
// re-acquired Track; the target and the whole held track (los, los_rate,
// axis, signal, threshold) stay for guidance to hold and for the
// re-acquisition check. The timer contract: the tick of the change.
void enter_memory(MunitionSeeker& sk, std::uint8_t cause, sim::Tick now) noexcept {
    sk.state = seeker_state::kMemory;
    sk.loss_cause = cause;
    sk.state_since_tick = static_cast<std::uint32_t>(now);
    clear_history(sk);
}

// The active radar seeker's way out of a lost track (W13 "Otherwise back to
// Search around the prediction"): Search again, with the scan clock restarted
// (state_since_tick — the scan is a function of it), the target and the dwell
// cleared, and the cause kept: it is held while the seeker searches and is
// the cause of the terminal Off if the scan finds nothing (the W09 C1 rule;
// radar_search). The cause being non-kNone is also what marks this Search as
// one that radiates regardless of activation.
void resume_search(MunitionSeeker& sk, std::uint8_t cause, sim::Tick now) noexcept {
    sk.state = seeker_state::kSearch;
    sk.loss_cause = cause;
    sk.state_since_tick = static_cast<std::uint32_t>(now);
    sk.target = sim::SimId{};
    sk.dwell_target = {};
    sk.dwell_since_tick = 0;
    clear_history(sk);
}

// The Search update with nothing lockable in view: the head rides the body
// axis (owner decision, W10 P1 — the caged seeker follows boresight; W10b's
// search scan is boresight + a scan pattern, added here), the track fields
// say so (the launch grace — a round nothing acquires stays in Search and
// never takes the ballistic entry). A stale hand-built Track demoted to
// Search before the head was resolved (step_one), so this writes the Search
// head either way.
void hold_search(MunitionSeeker& sk, const sim::Vec3& head, double sensitivity) noexcept {
    sk.axis = head;
    sk.los = head;
    sk.los_rate = {};
    sk.range = 0.0;
    sk.closing = -1.0;
    sk.signal = 0.0;
    sk.threshold = sensitivity;
}

// The munition as ir_signal's sensor: only the position is read there, the
// velocity rides along for sensors::look (W10b P1 part b). The attitude is
// left identity — the head's direction is the `head` axis, not the body.
world::Kinematics sensor_kinematics(const MunitionBody& b) {
    world::Kinematics sensor{};
    sensor.ecef = b.s.ecef;
    sensor.velocity = b.s.velocity;
    return sensor;
}

// Plan steps 4-5, shared by every seeker kind: turn the axis toward `want` at
// no more than track_rate_limit (rad/s scaled by the 100 Hz dt), stop at
// gimbal_limit from the body axis, and write the track. los_rate is the
// axis's actual change per update — after the gimbal clamp, which can only
// reduce the turn — first-order filtered with track_tau (W10b P3): the exact
// discrete form of the continuous lag dy/dt = (x - y) / tau, y += (x - y) *
// (1 - exp(-dt / tau)). The track noise rides on the filter's INPUT (review
// M2): the raw change plus this update's noise is the filter's x, and the
// filter state y is the previously written (filtered) los_rate — so the
// filter genuinely attenuates the noise (stationary std sigma * sqrt(alpha /
// (2 - alpha)) for a noise std of sigma). The P3 draft had the noise after
// the filter instead — an AR(1) driven by the full noise, stationary std
// sigma / sqrt(alpha * (2 - alpha)): more filtering meant MORE reported
// noise. Writing the raw change, then the noise, then the filter keeps one
// helper, one draw pair per update, and the stream order unchanged. track_tau
// <= 0 is passthrough (the W10 door): the raw change plus the noise, bit for
// bit. `range` and `closing` are the seeker's measurements: a passive IR
// seeker does not range and passes 0 and -1 (unknown; the target distance
// was used for the signal formula only and is never reported); the active
// radar passes what it measured. The noise scaler reads sk.range, so it is
// written before the noise.
void write_track(const WeaponDefinition& def, MunitionBody& b, MunitionSeeker& sk,
                 const sim::Vec3& head, const sim::Vec3& want, const sim::Vec3& body,
                 double body_norm, double dt, double range, double closing, double signal,
                 double threshold) noexcept {
    sim::Vec3 axis = rotate_toward(head, want, def.seeker.track_rate_limit * dt);
    if (body_norm > kMinLos) {
        axis = clamp_gimbal(axis, body, def.seeker.gimbal_limit);
    }
    const sim::Vec3 raw_rate = rotation_rate(head, axis, dt);
    const sim::Vec3 prev = sk.los_rate;  // the filter state: the written value
    sk.axis = axis;
    sk.los = axis;
    sk.los_rate = raw_rate;
    sk.range = range;
    sk.closing = closing;
    sk.signal = signal;
    sk.threshold = threshold;
    // Track noise (W09 C2): the shared helper on the track just written, from
    // the munition's saved stream (DR-02) — on the filter's input (M2). A
    // no-op while track_noise is 0.
    apply_track_noise(def.guidance, sk, b.rng);
    if (def.seeker.track_tau > 0.0) {
        const double alpha = 1.0 - core::dm::exp(-dt / def.seeker.track_tau);
        sk.los_rate = prev + (sk.los_rate - prev) * alpha;
    }
}

// The Search -> Track dwell (W10b P5, plan step 2), shared: the strongest
// candidate must stay strongest for lock_time before the seeker enters Track.
// The dwell holds on the candidate's identity, not on a direction: a
// different source becoming strongest restarts the streak here, and no
// lockable candidate at all breaks it (the callers clear it). lock_time 0 is
// the W10 door: ticks_for(0) is 0, so the first update with a candidate
// enters Track at once — and the dwell fields are written and cleared within
// the same update, leaving no trace in the state hash. This "must stay
// strongest" policy is the plan-literal rule, kept by owner decision (DR-72);
// the hold-on-identity alternative (latch the first dwelled target, break it
// only if it is lost) is deferred as an edge case — see
// docs/plans/L00-later.md. Returns true when the dwell held and the state is
// now Track: the timer contract's tick of the change, the loss cause cleared
// with the entry (it is kNone while the seeker holds a track; the Memory ->
// Track re-acquisition clears it at its own entry), the dwell ended.
bool dwell_held(MunitionSeeker& sk, sim::SimId id, double lock_time, sim::Tick now) noexcept {
    if (sk.dwell_target != id) {
        sk.dwell_target = id;  // a different source is strongest: restart
        sk.dwell_since_tick = static_cast<std::uint32_t>(now);
    }
    const std::uint64_t since = static_cast<std::uint64_t>(sk.dwell_since_tick);
    const std::uint64_t elapsed = now > since ? now - since : 0;
    if (elapsed < ticks_for(lock_time)) {
        return false;
    }
    sk.state = seeker_state::kTrack;
    sk.state_since_tick = static_cast<std::uint32_t>(now);
    sk.loss_cause = loss_cause::kNone;
    sk.dwell_target = {};  // the dwell ends with the entry
    sk.dwell_since_tick = 0;
    return true;
}

// Anti-radiation detectability (W13): an emitter on, of a radar kind, whose
// signal at the receiver beats 1 / reference_range^2 (power normalised to 1,
// as avionics kEmitterPower), with line of sight and the candidate in the
// head's beam and gimbal. Passive: no range. Pure, from the snapshot.
struct ArEvaluation {
    bool ok = false;
    std::uint8_t result = gate::kSignal;  // kOk when ok; else the loss cause class
    sim::Vec3 dir{};
    double signal = 0.0;
};

ArEvaluation evaluate_emitter(const EmitterSource& em, const world::Kinematics& sensor,
                              const sim::Vec3& head, const sim::Vec3& body, double beam,
                              const Seeker& seeker, const world::Environment& env) {
    ArEvaluation ev{};
    if (!em.emitter.on || (em.emitter.kind != world::emitter::kSearchRadar &&
                           em.emitter.kind != world::emitter::kTrackRadar)) {
        return ev;  // quiet / non-radar: kSignal
    }
    const sim::Vec3 rel = em.kin.ecef - sensor.ecef;
    const double range = sim::norm(rel);
    if (!(range > kMinRange)) {
        return ev;
    }
    ev.dir = rel * (1.0 / range);
    double ccos = sim::dot(head, ev.dir);
    ccos = ccos < -1.0 ? -1.0 : (ccos > 1.0 ? 1.0 : ccos);
    if (core::dm::acos(ccos) > beam) {
        ev.result = gate::kFov;
        return ev;
    }
    if (sim::norm(body) > kMinLos) {
        const sensors::Look look = sensors::look(sensor, body, em.kin);
        if (look.off_boresight > seeker.gimbal_limit ||
            (seeker.radar.gimbal_limit > 0.0 && look.off_boresight > seeker.radar.gimbal_limit)) {
            ev.result = gate::kFov;
            return ev;
        }
    }
    if (!env.line_of_sight(sensor.ecef, em.kin.ecef)) {
        ev.result = gate::kMasked;
        return ev;
    }
    ev.signal = sensors::emitter_signal(em.emitter, em.kin, sensor.ecef);
    const double ref = seeker.radar.reference_range;
    ev.ok = ref > 0.0 && ev.signal > 1.0 / (ref * ref);
    if (ev.ok) {
        ev.result = gate::kOk;
    }
    return ev;
}

// The Memory update (plan step 6, W10b P3), with `head` the resolved axis
// (the held one, like Track) and `body`/`body_norm` for the gimbal clamp.
// Returns false when the seeker re-acquired and the update should fall
// through to the ordinary Track path in step_one; true when the update is
// done here.
//
// Three outcomes, in this order:
//
//   Re-acquisition: the held target is lockable again in view and the
//   re-acquisition gate has opened — reacquire_time has elapsed since the
//   Memory entry. That is the plan's "Track again after reacquire_time",
//   read as a recovery delay from the loss (the head needs that long to
//   recover before it can lock a source again): a dwell from re-entry would
//   need a re-entry timestamp the component does not carry, and adding one
//   is a new `MunitionSeeker` field and a `kVersion` bump — which this phase
//   excludes (no new fields, no renumbering) — so a delay measured from the
//   loss is the only form the existing `state_since_tick` can hold. The gate also
//   closes at the Memory expiry (elapsed <= ticks_for(memory_time), review
//   m1): without the upper bound a Memory whose expiry tick is not a seeker
//   tick — a memory_time that is not a multiple of the seeker rate, or a
//   hand-built state_since_tick off the 100 Hz grid — re-acquires up to 3
//   ticks after guidance has already gone ballistic on the expired Memory,
//   and a hand-carried Memory on a weapon with memory_time 0 (no Memory
//   phase in the live system: the loss goes straight to Off) re-acquires at
//   all. The expiry-tick boundary itself still re-acquires: the check runs
//   before the expiry and both sides are inclusive. The state
//   returns to Track here — the cause clears with the entry (kNone while a
//   track is held) — and the update falls through to the Track path: the
//   head re-slews onto the target and the track re-enters the centroid Track
//   like any other (P2). Checked before the expiry, so a target re-entering
//   on the expiry tick beats guidance's ballistic entry — the timer
//   contract's sanctioned winner (guidance.hpp). Only the held target
//   re-acquires: Memory is a coast on the last track, not a search, so a
//   different source in view does not pull the head off the prediction.
//   The held target is evaluated through the same gate chain and the same
//   candidate-list filters as the main pass, so an entity the filters drop
//   (the launcher, a changed category) or a destroyed one never re-acquires.
//
//   Expiry: memory_time has elapsed with no re-acquisition — Off, terminal,
//   exactly as a loss with memory_time 0 would be (lose with the held cause).
//   Guidance's memory timer reads the same ticks_for convention (shared in
//   weapons_internal.hpp), so the two agree on the expiry tick when a seeker
//   update lands on it; one landing later lets guidance see the expired
//   Memory for up to 4 Physics ticks — the timer contract's known subtlety,
//   accepted, not fought.
//
//   Hold: neither yet — the axis keeps turning at the CONSTANT last rate
//   (plan step 6: "the axis keeps turning at the last rate for memory_time",
//   review M1(a)): sk.los_rate keeps the entry rate, untouched, and the axis
//   turns by it each update. The decay of guidance's authority over the coast
//   is not the seeker's: guidance applies it statelessly when it reads a
//   Memory track's los_rate (exp(-kMemorySettle * elapsed / memory_time),
//   guidance.cpp). The accepted cost of that reading: the saved los_rate is
//   no longer the value guidance uses during Memory — telemetry shows the
//   undecayed entry rate. The rotation is about the los_rate direction
//   (square to the axis — the Track output writes it so, the noise rides in
//   the los-perpendicular plane, and the rotation preserves it — so the axis
//   turns at exactly |los_rate| per second), clamped to the gimbal like
//   Track's turn (the clamp can only reduce the turn). No track noise is
//   drawn: there is no new track to perturb, and the munition's stream must
//   not advance on a coast. The last track's los, signal, threshold, range
//   and closing stay as they were (held for guidance and telemetry).
bool update_memory(const sim::World& world, const world::Environment& env, sim::Entity e,
                   const MunitionBody& b, MunitionSeeker& sk, const WeaponDefinition& def,
                   const std::vector<Candidate>& candidates,
                   const std::vector<EmitterSource>& emitters, sim::Tick now, double dt,
                   const sim::Vec3& head, const sim::Vec3& body, double body_norm) {
    const world::Kinematics sensor = sensor_kinematics(b);
    const sim::Ecs& ecs = world.ecs();
    const sim::Entity launcher = b.launcher.valid() ? ecs.find(b.launcher) : sim::Entity{};
    const std::uint8_t mask = def.seeker.target_categories;
    const bool radar = def.seeker.kind == SeekerKind::RadarActive;
    const bool semi_active = def.seeker.kind == SeekerKind::RadarSemiActive;
    const bool anti_radiation = def.seeker.kind == SeekerKind::AntiRadiation;
    const Candidate* held = nullptr;
    for (const Candidate& c : candidates) {
        if (!is_candidate(c, e, launcher, mask)) {
            continue;
        }
        if (c.id == sk.target) {
            held = &c;
            break;
        }
    }
    const std::uint64_t since = static_cast<std::uint64_t>(sk.state_since_tick);
    const std::uint64_t elapsed = now > since ? now - since : 0;
    // The gate opens at reacquire_time and closes at the Memory expiry
    // (review m1): the re-acquisition window is the Memory itself, not the
    // half-open ray the lower bound alone would give.
    // Anti-radiation Memory never expires (guidance drifts on the last
    // aim point until run_time): only re-acquisition of the held emitter
    // leaves it. Hold the axis on the last known direction instead of
    // coasting at the last rate — Memory is unbounded, so a coast would
    // drift out of the re-acquisition beam and the emitter could never
    // be re-acquired (the emitter is a fixed source).
    if (anti_radiation) {
        if (elapsed >= ticks_for(def.seeker.reacquire_time)) {
            for (const EmitterSource& em : emitters) {
                if (em.id == sk.target) {
                    if (evaluate_emitter(em, sensor, head, body, def.seeker.field_of_view,
                                         def.seeker, env)
                            .ok) {
                        sk.state = seeker_state::kTrack;
                        sk.state_since_tick = static_cast<std::uint32_t>(now);
                        sk.loss_cause = loss_cause::kNone;
                        return false;  // fall through to the Track path
                    }
                    break;
                }
            }
        }
        sk.axis = head;
        sk.los = head;
        return true;
    }
    // The coast is the prediction: rotating `head` by the constant last
    // los_rate for this update gives the axis the track is expected on now.
    // A radar re-acquisition is gated on angular separation from that
    // coasted axis (<= field_of_view, via evaluate_radar's beam) plus the
    // existing radar gates; there is no range gate (no gate-size data).
    sim::Vec3 coasted = head;
    {
        const double rate0 = sim::norm(sk.los_rate);
        if (rate0 > kMinLos) {
            const sim::Vec3 move = sim::cross(sk.los_rate, coasted);
            const double mn = sim::norm(move);
            if (mn > kMinLos) {
                coasted = rotate_toward(coasted, move * (1.0 / mn), rate0 * dt);
                if (body_norm > kMinLos) {
                    coasted = clamp_gimbal(coasted, body, def.seeker.gimbal_limit);
                }
            }
        }
    }
    if (held != nullptr && elapsed >= ticks_for(def.seeker.reacquire_time) &&
        elapsed <= ticks_for(def.seeker.memory_time)) {
        // The radar seekers re-acquire on their own detectability (W13), not
        // the IR signal; semi-active re-acquires only under illumination.
        const Evaluation ev =
            radar         ? evaluate_radar(*held, sensor, coasted, body, def.seeker.field_of_view,
                                           def.seeker, env, /*want_cause=*/false)
            : semi_active ? evaluate_radar(*held, sensor, coasted, body, def.seeker.field_of_view,
                                           def.seeker, env, /*want_cause=*/false, &emitters)
                          : evaluate_candidate(*held, sensor, head, track_fov(def.seeker),
                                               def.seeker.ir, env, /*want_cause=*/false);
        if (ev.result == gate::kOk) {
            sk.state = seeker_state::kTrack;
            sk.state_since_tick = static_cast<std::uint32_t>(now);
            sk.loss_cause = loss_cause::kNone;
            return false;  // fall through to the Track path
        }
    }
    if (elapsed >= ticks_for(def.seeker.memory_time)) {
        if (radar && !semi_active) {
            resume_search(sk, sk.loss_cause, now);  // around the prediction (W13)
        } else {
            // Preserve the entry cause: illumination loss entered Memory
            // with kSupportLost; other losses keep their own cause.
            lose(sk, sk.loss_cause, now);
        }
        return true;
    }
    // Hold: the axis keeps turning at the constant last rate (plan step 6);
    // sk.los_rate keeps the entry rate — the decay of guidance's authority
    // over the coast lives in guidance's read (guidance.cpp, kMemorySettle),
    // not here (review M1(a)). `coasted` above is that turn.
    sk.axis = coasted;
    sk.los = coasted;
    return true;
}

// W13 "Activation": a support-lost round goes active after the support has
// been silent for this many support intervals — the data time the plan asks
// for, derived from the definition's own support_interval (there is no
// separate key: no data-format change). Three missed updates is a lost link,
// not a late one.
constexpr double kSupportLostIntervals = 3.0;

// What the launcher's support has told the round: the datalinked aim point
// extrapolated to now with the datalinked velocity (the midcourse law's own
// target estimate, without the inertial drift) and the time the support has
// been silent. With no aim point yet the silence is the round's age: a round
// the launcher never supports still goes active after the same time.
struct Support {
    bool has_aim = false;
    sim::Vec3 aim{};
    double silent = 0.0;  // s
};

Support read_support(const sim::Ecs& ecs, sim::Entity e, const MunitionBody& b, sim::Tick now) {
    Support out;
    out.silent = b.s.age;
    if (!ecs.has<MunitionGuidance>(e)) {
        return out;
    }
    const MunitionGuidance& g = ecs.get<MunitionGuidance>(e);
    if (!(sim::norm_squared(g.aim_point) > 0.0)) {
        return out;  // the has_aim sentinel (guidance.cpp): a zero aim point is none
    }
    const std::uint64_t last = static_cast<std::uint64_t>(g.last_support_tick);
    const std::uint64_t ticks = now > last ? now - last : 0;
    out.silent = static_cast<double>(ticks) * sim::kTickSeconds;
    out.has_aim = true;
    out.aim = g.aim_point + g.aim_velocity * out.silent;
    return out;
}

// The activation gate (W13): the radar radiates when the range to the aim
// point has fallen below activation_range, or when the support has been lost
// for longer than the data time. A definition with no support_interval has no
// datalink to lose: with an aim point (fixed coordinates) only the range
// opens the gate, with none the seeker is a fire-and-forget head and radiates
// at once. Stateless: re-evaluated every update while the seeker has no loss
// cause (radar_step).
bool radar_active(const Support& support, const WeaponDefinition& def, const MunitionBody& b) {
    if (support.has_aim && sim::norm(support.aim - b.s.ecef) < def.seeker.activation_range) {
        return true;
    }
    const double interval = def.guidance.support_interval;
    if (!(interval > 0.0)) {
        return !support.has_aim;
    }
    return support.silent > kSupportLostIntervals * interval;
}

// Multipath sign flips every kMultipathHalfPeriod seconds (W13): the
// measured direction is perturbed toward/away from the ground.
constexpr double kMultipathHalfPeriod = 1.0;  // s

// The timed Search sweep axis (W13 P1), stateless from the scan clock:
// elapsed = now - state_since_tick over search_time. The scan is a multi-bar
// raster covering the +-search_half_angle cone: each bar is a triangle
// across +-search_half_angle in the plane spanned by `centre` and the
// horizontal perpendicular to `centre` (perpendicular to env.down, so the
// plane is tilted when `centre` is pitched), and successive bars step the
// axis across the perpendicular (vertical) axis in steps of at most
// field_of_view. The bar order goes from the centre outward and back through
// the centre to the other side and back (4K+1 bars, K = ceil(half / beam)),
// so phase 0 and phase 0.5 both sit on the centre bar with the triangle at
// its centre. search_time 0 is unlimited: the axis stays on the centre.
[[nodiscard]] sim::Vec3 sweep_axis(const world::Environment& env, const sim::Vec3& origin,
                                   const sim::Vec3& centre, double search_half_angle,
                                   double search_time, double field_of_view, sim::Tick now,
                                   std::uint32_t state_since_tick) {
    const std::uint64_t scan = ticks_for(search_time);
    if (scan == 0 || !(search_half_angle > 0.0)) {
        return centre;
    }
    const std::uint64_t since = static_cast<std::uint64_t>(state_since_tick);
    const std::uint64_t elapsed = now > since ? now - since : 0;
    const double phase = static_cast<double>(elapsed % scan) / static_cast<double>(scan);
    const int bars =
        field_of_view > 0.0 ? static_cast<int>(std::ceil(search_half_angle / field_of_view)) : 1;
    const int slots = 4 * bars + 1;
    const double slot_frac = phase * static_cast<double>(slots);
    const int slot = static_cast<int>(slot_frac);
    const double local = slot_frac - static_cast<double>(slot);
    double factor = 0.0;
    if (local < 0.25) {
        factor = 4.0 * local;
    } else if (local < 0.75) {
        factor = 2.0 - 4.0 * local;
    } else {
        factor = 4.0 * local - 4.0;
    }
    const int bar = slot <= bars       ? slot
                    : slot <= 2 * bars ? 2 * bars - slot
                    : slot <= 3 * bars ? -(slot - 2 * bars)
                                       : -(4 * bars - slot);
    const double step = search_half_angle / static_cast<double>(bars);
    sim::Vec3 perp = sim::cross(centre, env.down(origin));
    const double pn = sim::norm(perp);
    if (!(pn > kMinLos)) {
        // Centre near vertical: fall back to the least-aligned coordinate axis.
        const double ax = std::fabs(centre.x);
        const double ay = std::fabs(centre.y);
        const double az = std::fabs(centre.z);
        const sim::Vec3 ref = (ax <= ay && ax <= az) ? sim::Vec3{1.0, 0.0, 0.0}
                              : (ay <= az)           ? sim::Vec3{0.0, 1.0, 0.0}
                                                     : sim::Vec3{0.0, 0.0, 1.0};
        perp = sim::normalized(sim::cross(centre, ref));
    } else {
        perp = perp * (1.0 / pn);
    }
    sim::Vec3 axis = centre;
    const double offset = factor * search_half_angle;
    if (std::fabs(offset) > kMinLos) {
        axis = rotate_toward(axis, offset > 0.0 ? perp : perp * -1.0, std::fabs(offset));
    }
    const double bar_offset = static_cast<double>(bar) * step;
    if (std::fabs(bar_offset) > kMinLos) {
        const sim::Vec3 perp_v = sim::normalized(sim::cross(perp, centre));
        axis =
            rotate_toward(axis, bar_offset > 0.0 ? perp_v : perp_v * -1.0, std::fabs(bar_offset));
    }
    return axis;
}

// Shared Search head: hold on the last axis while a candidate dwells,
// otherwise sweep about `centre`, gimbal-clamped when a body axis exists.
// The three radar seekers' Search blocks differ in their candidate
// evaluators and Track writes, not in this head or the scan expiry below.
sim::Vec3 search_head(const world::Environment& env, const sim::Vec3& origin,
                      const sim::Vec3& centre, const Seeker& seeker, const MunitionSeeker& sk,
                      const sim::Vec3& body, double body_norm, sim::Tick now) {
    if (sk.dwell_target.valid()) {
        return sk.axis;
    }
    const sim::Vec3 sweep =
        sweep_axis(env, origin, centre, seeker.search_half_angle, seeker.search_time,
                   seeker.field_of_view, now, sk.state_since_tick);
    return body_norm > kMinLos ? clamp_gimbal(sweep, body, seeker.gimbal_limit) : sweep;
}

// Whether a Search scan of search_time has elapsed without a detection
// (search_time 0 is unlimited).
bool search_scan_expired(const Seeker& seeker, const MunitionSeeker& sk, sim::Tick now) {
    const std::uint64_t scan = ticks_for(seeker.search_time);
    const std::uint64_t since = static_cast<std::uint64_t>(sk.state_since_tick);
    return scan > 0 && now > since && now - since >= scan;
}

// One active-radar munition's update (W13 "Active seeker"), after the Memory
// block of step_one: the same states, the radar's signal model. States:
//
//   Standby (option (b)): spawn_munition puts every round in Search (owner
//   decision, W09), so the dark phase before activation is a Search that does
//   not radiate: while the seeker has no loss cause and the activation gate
//   is closed it detects nothing, holds the body axis and keeps restamping
//   state_since_tick, so the scan clock starts at the tick the gate opens. It
//   never goes Off before activation: Off is terminal here, and guidance
//   enters Ballistic on an Off round with no aim point — the first instants
//   of midcourse, before the first support update, must not start the
//   self-destruct clock (W09 C1 / guidance.hpp timer contract).
//
//   Search: the head sweeps a timed triangle across +-search_half_angle
//   about the direction to the predicted aim point (the body axis when
//   there is none), stateless from state_since_tick over search_time
//   (centre at phase 0 and 0.5); detection is by the instantaneous
//   field_of_view beam about the sweep axis (sweep_axis). The strongest
//   return (rcs / range^4) wins, ties keep the first in storage order, and
//   the Search -> Track dwell (lock_time) is the shared one. A scan of
//   search_time that finds nothing ends Off with a loss cause (W09 C1):
//   the seeker's terminal, kRange for a Search that never detected, the
//   held cause for a post-Memory one. search_time 0 is unlimited, like
//   run_time 0.
//
//   Track: the head follows the held target (a measured return, not a
//   centroid) and writes the MEASURED range and closing rate — the active
//   seeker ranges, unlike IR. closing is the rate the range falls (positive
//   when closing, negative when receding); guidance's ProNav uses it when it
//   is >= 0. Multipath perturbs the measured direction in the vertical
//   plane (sign alternating every kMultipathHalfPeriod). Lost -> Memory
//   (or straight to Search with memory_time 0) with the cause in the
//   recorded order: terrain, field of view, notch, range — a held decoy
//   records kDecoy. The Memory coast and re-acquisition are update_memory's;
//   its expiry returns to Search around the prediction (resume_search).
//
//   Candidates: every entity admitted by target_categories (chaff, kDecoy,
//   through the same evaluate_radar + rcs / range^4 ranking, no IR
//   decoy-resistance/rise gates) except the launcher — any other entity,
//   side not exempt, is the wrong-aircraft hazard.
void step_radar(const sim::World& world, const world::Environment& env, sim::Entity e,
                MunitionBody& b, MunitionSeeker& sk, const WeaponDefinition& def,
                const std::vector<Candidate>& candidates, sim::Tick now, double dt,
                const sim::Vec3& held_head, const sim::Vec3& body, double body_norm) {
    const sim::Ecs& ecs = world.ecs();
    const Seeker& seeker = def.seeker;
    const world::Kinematics sensor = sensor_kinematics(b);
    const sim::Entity launcher = b.launcher.valid() ? ecs.find(b.launcher) : sim::Entity{};
    const std::uint8_t mask = seeker.target_categories;
    const double threshold = radar_threshold(seeker.radar);

    if (sk.state == seeker_state::kTrack) {
        const Candidate* held = nullptr;
        for (const Candidate& c : candidates) {
            if (is_candidate(c, e, launcher, mask) && c.id == sk.target) {
                held = &c;
                break;
            }
        }
        Evaluation ev{};
        if (held != nullptr) {
            ev = evaluate_radar(*held, sensor, held_head, body, seeker.field_of_view, seeker, env,
                                /*want_cause=*/false);
        }
        if (held == nullptr || ev.result != gate::kOk) {
            std::uint8_t cause = loss_cause::kRange;
            if ((held == nullptr && sk.decoy_contributor.valid()) ||
                (held != nullptr && held->sig.category == world::category::kDecoy)) {
                cause = loss_cause::kDecoy;  // held chaff (destroyed, e.g. at its lifetime)
            } else if (held != nullptr) {
                const Evaluation why = evaluate_radar(*held, sensor, held_head, body,
                                                      seeker.field_of_view, seeker, env,
                                                      /*want_cause=*/true);
                if (why.result == gate::kMasked) {
                    cause = loss_cause::kMasked;
                } else if (why.result == gate::kFov) {
                    cause = loss_cause::kFov;
                } else if (why.result == gate::kNotch) {
                    cause = loss_cause::kNotch;
                }
            }
            if (ticks_for(seeker.memory_time) == 0) {
                resume_search(sk, cause, now);
            } else {
                enter_memory(sk, cause, now);
            }
            return;
        }
        // Multipath (Track only, W13): perturb the measured direction in
        // the vertical plane by multipath_error * field_of_view, sign
        // alternating every kMultipathHalfPeriod from `now`.
        sim::Vec3 dir = ev.dir;
        const double mp = sensors::multipath_error(env, seeker.radar, held->kin);
        if (mp > 0.0 && seeker.field_of_view > 0.0) {
            const sim::Vec3 down = env.down(sensor.ecef);
            const bool toward_down =
                (static_cast<std::uint64_t>(now) / ticks_for(kMultipathHalfPeriod)) % 2 == 0;
            dir = rotate_toward(dir, toward_down ? down : down * -1.0, mp * seeker.field_of_view);
        }
        // Closing rate: the relative velocity along the line of sight, signed
        // so a falling range is positive.
        const double closing = -sim::dot(held->kin.velocity - b.s.velocity, dir);
        write_track(def, b, sk, held_head, dir, body, body_norm, dt, ev.range, closing, ev.signal,
                    ev.threshold);
        sk.decoy_contributor =
            held->sig.category == world::category::kDecoy ? held->id : sim::SimId{};
        return;
    }

    // Search (standby or scanning).
    const Support support = read_support(ecs, e, b, now);
    if (sk.loss_cause == loss_cause::kNone && !radar_active(support, def, b)) {
        hold_search(sk, held_head, threshold);
        sk.state_since_tick = static_cast<std::uint32_t>(now);
        sk.dwell_target = {};
        sk.dwell_since_tick = 0;
        return;
    }
    sim::Vec3 centre = held_head;  // the body axis in Search
    if (support.has_aim) {
        const sim::Vec3 to_aim = support.aim - sensor.ecef;
        const double n = sim::norm(to_aim);
        if (n > kMinRange) {
            centre = to_aim * (1.0 / n);
        }
    }
    // While a candidate dwells, hold the head where it first saw it: the
    // beam stops on a detection, so a lock_time longer than the beam's
    // crossing time can still lock, and a different candidate becoming
    // strongest cannot jump the sweep away from the dwell.
    const sim::Vec3 head = search_head(env, sensor.ecef, centre, seeker, sk, body, body_norm, now);
    bool found = false;
    std::size_t best = 0;
    Evaluation best_ev{};
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const Candidate& c = candidates[i];
        if (!is_candidate(c, e, launcher, mask)) {
            continue;
        }
        // Instantaneous beam only: detection when the sweep axis is within
        // field_of_view of the candidate (ranking still rcs / range^4).
        const Evaluation ev = evaluate_radar(c, sensor, head, body, seeker.field_of_view, seeker,
                                             env, /*want_cause=*/false);
        if (ev.result == gate::kOk && (!found || ev.signal > best_ev.signal)) {
            found = true;
            best = i;
            best_ev = ev;
        }
    }
    if (found && dwell_held(sk, candidates[best].id, seeker.lock_time, now)) {
        const Candidate& tc = candidates[best];
        sk.target = tc.id;
        const double closing = -sim::dot(tc.kin.velocity - b.s.velocity, best_ev.dir);
        write_track(def, b, sk, head, best_ev.dir, body, body_norm, dt, best_ev.range, closing,
                    best_ev.signal, best_ev.threshold);
        sk.decoy_contributor = tc.sig.category == world::category::kDecoy ? tc.id : sim::SimId{};
        return;
    }
    hold_search(sk, head, threshold);
    if (!found) {
        sk.dwell_target = {};  // the streak breaks
        sk.dwell_since_tick = 0;
        if (search_scan_expired(seeker, sk, now)) {
            lose(sk, sk.loss_cause == loss_cause::kNone ? loss_cause::kRange : sk.loss_cause, now);
        }
    }
}

// A laser designator: an entity with Emitter{kLaser, on} and
// Designation{kLaserSpot}. The spot is always Designation.point_ecef.
struct Designator {
    sim::Entity entity{};
    sim::SimId id{};
    sim::Vec3 ecef{};
    sim::Vec3 spot{};
};

// The laser seeker (W14 P2): scans the designator snapshot, takes the spot
// from Designation.point_ecef, and tests sensors::laser_spot_visible from
// the designator and from the bomb's seeker axis (activation_range as the
// seeker's max range). Visible -> Track with los to the spot (los_rate from
// the finite difference of the LOS direction, via write_track); not visible
// -> Memory with kMasked (LOS broken / out of range) or kFov (spot outside
// view), then Off past memory_time. Memory re-acquires when the spot
// reappears within memory_time. No candidate filtering: any designator may
// designate.
void laser_step(const world::Environment& env, MunitionBody& b, MunitionSeeker& sk,
                const WeaponDefinition& def, const std::vector<Designator>& designators,
                sim::Tick now, double dt, const sim::Vec3& head, const sim::Vec3& body,
                double body_norm) {
    const Seeker& seeker = def.seeker;
    bool visible = false;
    double best_signal = 0.0;
    sim::Vec3 best_dir{};
    sim::SimId best_id{};
    bool any_in_fov = false;
    for (const Designator& d : designators) {
        const sim::Vec3 rel = d.spot - b.s.ecef;
        const double range = sim::norm(rel);
        if (!(range > 0.0)) {
            continue;  // at the spot: no direction to track; 1/range would be NaN
        }
        if (range > kMinRange) {
            const double c = std::clamp(sim::dot(head, rel * (1.0 / range)), -1.0, 1.0);
            if (core::dm::acos(c) <= seeker.field_of_view) {
                any_in_fov = true;
            }
        }
        const double v = sensors::laser_spot_visible(
            env, d.ecef, d.spot, b.s.ecef, seeker.activation_range, seeker.field_of_view, head);
        if (v > 0.0 && (!visible || v > best_signal)) {
            visible = true;
            best_signal = v;
            best_dir = rel * (1.0 / range);
            best_id = d.id;
        }
    }
    if (visible) {
        if (sk.state != seeker_state::kTrack) {
            // Re-acquisition from Memory only within memory_time, and not
            // before reacquire_time after the Memory entry (update_memory's
            // gate, same elapsed-tick convention).
            if (sk.state == seeker_state::kMemory) {
                const std::uint64_t elapsed =
                    now > static_cast<sim::Tick>(sk.state_since_tick)
                        ? static_cast<std::uint64_t>(now - sk.state_since_tick)
                        : 0;
                if (elapsed > ticks_for(seeker.memory_time)) {
                    lose(sk, sk.loss_cause, now);
                    return;
                }
                if (elapsed < ticks_for(seeker.reacquire_time)) {
                    return;  // hold the Memory coast until the gate opens
                }
            }
            sk.state = seeker_state::kTrack;
            sk.state_since_tick = static_cast<std::uint32_t>(now);
            sk.loss_cause = loss_cause::kNone;
        }
        sk.target = best_id;
        write_track(def, b, sk, head, best_dir, body, body_norm, dt, 0.0, -1.0, best_signal, 0.0);
        return;
    }
    // No designator at all (e.g. switched off) means there is no spot to
    // view: record kMasked (line of sight broken), not kFov (spot outside
    // view). With a designator present, kFov only when the spot is off-axis.
    const std::uint8_t cause =
        designators.empty() || any_in_fov ? loss_cause::kMasked : loss_cause::kFov;
    if (sk.state == seeker_state::kTrack) {
        if (ticks_for(seeker.memory_time) == 0) {
            lose(sk, cause, now);
        } else {
            enter_memory(sk, cause, now);
        }
        return;
    }
    if (sk.state == seeker_state::kMemory) {
        const std::uint64_t since = static_cast<std::uint64_t>(sk.state_since_tick);
        const std::uint64_t elapsed = now > since ? now - since : 0;
        if (elapsed >= ticks_for(seeker.memory_time)) {
            lose(sk, sk.loss_cause, now);
        }
        return;  // hold the last track; guidance decays its authority
    }
    hold_search(sk, head, 0.0);
}

// Semi-active seeker (W13): the active radar's states, activation gate and
// sweep, with detectability replaced by illumination (evaluate_radar with
// the emitter snapshot). No own range: Track writes range 0, closing -1.
// Illumination loss enters Memory with kSupportLost.
void step_semi_active(const sim::World& world, const world::Environment& env, sim::Entity e,
                      MunitionBody& b, MunitionSeeker& sk, const WeaponDefinition& def,
                      const std::vector<Candidate>& candidates,
                      const std::vector<EmitterSource>& emitters, sim::Tick now, double dt,
                      const sim::Vec3& held_head, const sim::Vec3& body, double body_norm) {
    const sim::Ecs& ecs = world.ecs();
    const Seeker& seeker = def.seeker;
    const world::Kinematics sensor = sensor_kinematics(b);
    const sim::Entity launcher = b.launcher.valid() ? ecs.find(b.launcher) : sim::Entity{};
    const std::uint8_t mask = seeker.target_categories;
    const double threshold = radar_threshold(seeker.radar);
    if (sk.state == seeker_state::kTrack) {
        const Candidate* held = nullptr;
        for (const Candidate& c : candidates) {
            if (is_candidate(c, e, launcher, mask) && c.id == sk.target) {
                held = &c;
                break;
            }
        }
        Evaluation ev{};
        if (held != nullptr) {
            ev = evaluate_radar(*held, sensor, held_head, body, seeker.field_of_view, seeker, env,
                                /*want_cause=*/false, &emitters);
        }
        if (held == nullptr || ev.result != gate::kOk) {
            std::uint8_t cause = loss_cause::kSupportLost;
            if (held != nullptr) {
                const Evaluation why = evaluate_radar(*held, sensor, held_head, body,
                                                      seeker.field_of_view, seeker, env,
                                                      /*want_cause=*/true, &emitters);
                if (why.result == gate::kMasked) {
                    cause = loss_cause::kMasked;
                } else if (why.result == gate::kFov) {
                    cause = loss_cause::kFov;
                } else if (why.result == gate::kNotch) {
                    cause = loss_cause::kNotch;
                }  // kRange here is the illumination gate: kSupportLost
            }
            if (ticks_for(seeker.memory_time) == 0) {
                lose(sk, cause, now);
            } else {
                enter_memory(sk, cause, now);
            }
            return;
        }
        write_track(def, b, sk, held_head, ev.dir, body, body_norm, dt, 0.0, -1.0, ev.signal,
                    ev.threshold);
        return;
    }
    const Support support = read_support(ecs, e, b, now);
    if (sk.loss_cause == loss_cause::kNone && !radar_active(support, def, b)) {
        hold_search(sk, held_head, threshold);
        sk.state_since_tick = static_cast<std::uint32_t>(now);
        sk.dwell_target = {};
        sk.dwell_since_tick = 0;
        return;
    }
    sim::Vec3 centre = held_head;
    if (support.has_aim) {
        const sim::Vec3 to_aim = support.aim - sensor.ecef;
        const double n = sim::norm(to_aim);
        if (n > kMinRange) {
            centre = to_aim * (1.0 / n);
        }
    }
    const sim::Vec3 head = search_head(env, sensor.ecef, centre, seeker, sk, body, body_norm, now);
    bool found = false;
    std::size_t best = 0;
    Evaluation best_ev{};
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const Candidate& c = candidates[i];
        if (!is_candidate(c, e, launcher, mask)) {
            continue;
        }
        const Evaluation ev = evaluate_radar(c, sensor, head, body, seeker.field_of_view, seeker,
                                             env, /*want_cause=*/false, &emitters);
        if (ev.result == gate::kOk && (!found || ev.signal > best_ev.signal)) {
            found = true;
            best = i;
            best_ev = ev;
        }
    }
    if (found && dwell_held(sk, candidates[best].id, seeker.lock_time, now)) {
        sk.target = candidates[best].id;
        write_track(def, b, sk, head, best_ev.dir, body, body_norm, dt, 0.0, -1.0, best_ev.signal,
                    best_ev.threshold);
        return;
    }
    hold_search(sk, head, threshold);
    if (!found) {
        sk.dwell_target = {};
        sk.dwell_since_tick = 0;
        if (search_scan_expired(seeker, sk, now)) {
            lose(sk, sk.loss_cause == loss_cause::kNone ? loss_cause::kRange : sk.loss_cause, now);
        }
    }
}

// Anti-radiation seeker (W13): candidates are the emitter snapshot. Track
// writes the last measured emitter position into MunitionGuidance::aim_point;
// an emitter going quiet enters Memory with kSignal. Passive range 0.
void step_anti_radiation(sim::World& world, const world::Environment& env, sim::Entity e,
                         MunitionBody& b, MunitionSeeker& sk, const WeaponDefinition& def,
                         const std::vector<EmitterSource>& emitters, sim::Tick now, double dt,
                         const sim::Vec3& held_head, const sim::Vec3& body, double body_norm) {
    sim::Ecs& ecs = world.ecs();  // non-const: Track writes MunitionGuidance::aim_point
    const Seeker& seeker = def.seeker;
    const world::Kinematics sensor = sensor_kinematics(b);
    const double ref = seeker.radar.reference_range;
    const double threshold = ref > 0.0 ? 1.0 / (ref * ref) : 0.0;
    const auto write_aim = [&](const EmitterSource& em) {
        if (ecs.has<MunitionGuidance>(e)) {
            ecs.get<MunitionGuidance>(e).aim_point = em.kin.ecef;
        }
    };
    const sim::Entity launcher = b.launcher.valid() ? ecs.find(b.launcher) : sim::Entity{};
    const auto is_ar_candidate = [&](const EmitterSource& em) {
        return em.entity != e && (launcher.is_null() || em.entity != launcher);
    };
    if (sk.state == seeker_state::kTrack) {
        // Prefer the intended emitter while it is above threshold, as in
        // Search: switch to it if it is detectable now.
        const EmitterSource* held = nullptr;
        if (sk.intended.valid() && sk.intended != sk.target) {
            for (const EmitterSource& em : emitters) {
                if (is_ar_candidate(em) && em.id == sk.intended) {
                    held = &em;
                    break;
                }
            }
        }
        if (held == nullptr ||
            !evaluate_emitter(*held, sensor, held_head, body, seeker.field_of_view, seeker, env)
                 .ok) {
            held = nullptr;
            for (const EmitterSource& em : emitters) {
                if (is_ar_candidate(em) && em.id == sk.target) {
                    held = &em;
                    break;
                }
            }
        }
        const ArEvaluation ev = held != nullptr
                                    ? evaluate_emitter(*held, sensor, held_head, body,
                                                       seeker.field_of_view, seeker, env)
                                    : ArEvaluation{};
        if (held == nullptr || !ev.ok) {
            std::uint8_t cause = loss_cause::kSignal;
            if (held != nullptr) {
                if (ev.result == gate::kMasked) {
                    cause = loss_cause::kMasked;
                } else if (ev.result == gate::kFov) {
                    cause = loss_cause::kFov;
                }
            }
            if (ticks_for(seeker.memory_time) == 0) {
                lose(sk, cause, now);
            } else {
                enter_memory(sk, cause, now);
            }
            return;
        }
        sk.target = held->id;
        write_track(def, b, sk, held_head, ev.dir, body, body_norm, dt, 0.0, -1.0, ev.signal,
                    threshold);
        write_aim(*held);
        return;
    }
    // Search: sweep about the aim point (if any) or the body axis.
    const Support support = read_support(ecs, e, b, now);
    sim::Vec3 centre = held_head;
    if (support.has_aim) {
        const sim::Vec3 to_aim = support.aim - sensor.ecef;
        const double n = sim::norm(to_aim);
        if (n > kMinRange) {
            centre = to_aim * (1.0 / n);
        }
    }
    const sim::Vec3 head = search_head(env, sensor.ecef, centre, seeker, sk, body, body_norm, now);
    // Prefer the intended emitter while above threshold; else the strongest.
    bool found = false;
    std::size_t best = 0;
    ArEvaluation best_ev{};
    for (std::size_t i = 0; i < emitters.size(); ++i) {
        if (!is_ar_candidate(emitters[i])) {
            continue;
        }
        const ArEvaluation ev =
            evaluate_emitter(emitters[i], sensor, head, body, seeker.field_of_view, seeker, env);
        if (!ev.ok) {
            continue;
        }
        if (sk.intended.valid() && emitters[i].id == sk.intended) {
            found = true;
            best = i;
            best_ev = ev;
            break;
        }
        if (!found || ev.signal > best_ev.signal) {
            found = true;
            best = i;
            best_ev = ev;
        }
    }
    if (found && dwell_held(sk, emitters[best].id, seeker.lock_time, now)) {
        sk.target = emitters[best].id;
        write_track(def, b, sk, head, best_ev.dir, body, body_norm, dt, 0.0, -1.0, best_ev.signal,
                    threshold);
        write_aim(emitters[best]);
        return;
    }
    hold_search(sk, head, threshold);
    if (!found) {
        sk.dwell_target = {};
        sk.dwell_since_tick = 0;
        if (search_scan_expired(seeker, sk, now)) {
            lose(sk, loss_cause::kRange, now);
        }
    }
}

// Imaging seeker (W16): ground objects by contrast against the background.
// Search rides the body axis (the head passed in) and takes the lockable
// candidate nearest the MunitionGuidance aim point, gated by distance to
// that point (imaging.search_radius) and by imaging_evaluate; Track writes
// direction plus the measured range from seeker height and depression
// angle. Loss on LOS / FOV / gimbal enters Memory (or Off with no memory
// time); Memory re-acquires only the held target after reacquire_time and
// expires to Off past memory_time.
void step_imaging(sim::World& world, const world::Environment& env, sim::Entity e, MunitionBody& b,
                  MunitionSeeker& sk, const WeaponDefinition& def,
                  const std::vector<Candidate>& candidates, sim::Tick now, double dt,
                  const sim::Vec3& head, const sim::Vec3& body, double body_norm) {
    const sim::Ecs& ecs = world.ecs();
    const Seeker& seeker = def.seeker;
    const world::Kinematics sensor = sensor_kinematics(b);
    const sim::Entity launcher = b.launcher.valid() ? ecs.find(b.launcher) : sim::Entity{};
    const double seeker_height = env.height_above_ground(sensor.ecef);
    std::optional<sim::Vec3> aim;
    if (ecs.has<MunitionGuidance>(e)) {
        const sim::Vec3 point = ecs.get<MunitionGuidance>(e).aim_point;
        if (sim::norm_squared(point) > 0.0) {
            aim = point;
        }
    }
    const auto held_candidate = [&]() -> const Candidate* {
        for (const Candidate& c : candidates) {
            if (is_candidate(c, e, launcher, seeker.target_categories) && c.id == sk.target) {
                return &c;
            }
        }
        return nullptr;
    };
    const auto in_view = [&](const Candidate& c, double fov) {
        const sim::Vec3 rel = c.kin.ecef - sensor.ecef;
        const double range = sim::norm(rel);
        if (!(range > kMinRange)) {
            return false;
        }
        const double ccos = std::clamp(sim::dot(head, rel * (1.0 / range)), -1.0, 1.0);
        if (core::dm::acos(ccos) > fov) {
            return false;
        }
        if (body_norm > kMinLos) {
            const sensors::Look look = sensors::look(sensor, body, c.kin);
            if (look.off_boresight > seeker.gimbal_limit) {
                return false;
            }
        }
        return true;
    };
    const auto loss_cause_for = [&](const Candidate* held) {
        if (held == nullptr) {
            return loss_cause::kSignal;
        }
        if (!env.line_of_sight(sensor.ecef, held->kin.ecef)) {
            return loss_cause::kMasked;
        }
        if (!in_view(*held, track_fov(seeker))) {
            return loss_cause::kFov;
        }
        return loss_cause::kSignal;
    };
    if (sk.state == seeker_state::kMemory) {
        const std::uint64_t since = static_cast<std::uint64_t>(sk.state_since_tick);
        const std::uint64_t elapsed = now > since ? now - since : 0;
        const Candidate* held = held_candidate();
        if (held != nullptr && elapsed >= ticks_for(seeker.reacquire_time) &&
            elapsed <= ticks_for(seeker.memory_time) && in_view(*held, track_fov(seeker)) &&
            imaging_evaluate(env, world, seeker.imaging, sensor, held->kin, held->sig,
                             seeker_height)
                .lockable) {
            sk.state = seeker_state::kTrack;
            sk.state_since_tick = static_cast<std::uint32_t>(now);
            sk.loss_cause = loss_cause::kNone;
            // fall through to Track
        } else if (elapsed >= ticks_for(seeker.memory_time)) {
            lose(sk, sk.loss_cause, now);
            return;
        } else {
            sk.axis = head;
            sk.los = head;
            return;
        }
    }
    if (sk.state == seeker_state::kTrack) {
        const Candidate* held = held_candidate();
        const sensors::ImagingEvaluation ev =
            held != nullptr ? imaging_evaluate(env, world, seeker.imaging, sensor, held->kin,
                                               held->sig, seeker_height)
                            : sensors::ImagingEvaluation{};
        if (held == nullptr || !in_view(*held, track_fov(seeker)) || !ev.lockable) {
            const std::uint8_t cause = loss_cause_for(held);
            if (ticks_for(seeker.memory_time) == 0) {
                lose(sk, cause, now);
            } else {
                enter_memory(sk, cause, now);
            }
            return;
        }
        const sim::Vec3 dir = (held->kin.ecef - sensor.ecef) * (1.0 / ev.range);
        const double closing = -sim::dot(held->kin.velocity - b.s.velocity, dir);
        write_track(def, b, sk, head, dir, body, body_norm, dt, ev.measured_range, closing,
                    ev.contrast, ev.required);
        return;
    }
    // Search: nearest to the aim point among lockable candidates.
    bool found = false;
    double best_rank = 0.0;
    sensors::ImagingEvaluation best_ev{};
    const Candidate* best = nullptr;
    for (const Candidate& c : candidates) {
        if (!is_candidate(c, e, launcher, seeker.target_categories)) {
            continue;
        }
        const std::optional<double> rank =
            imaging_rank(seeker.imaging, aim, sensor.ecef, c.kin.ecef);
        if (!rank || !in_view(c, seeker.field_of_view)) {
            continue;
        }
        const sensors::ImagingEvaluation ev =
            imaging_evaluate(env, world, seeker.imaging, sensor, c.kin, c.sig, seeker_height);
        if (!ev.lockable) {
            continue;
        }
        if (!found || *rank < best_rank) {
            found = true;
            best_rank = *rank;
            best_ev = ev;
            best = &c;
        }
    }
    if (!found) {
        hold_search(sk, head, seeker.imaging.sensitivity);
        sk.dwell_target = {};
        sk.dwell_since_tick = 0;
        return;
    }
    if (!dwell_held(sk, best->id, seeker.lock_time, now)) {
        hold_search(sk, head, seeker.imaging.sensitivity);
        return;
    }
    sk.target = best->id;
    const sim::Vec3 dir = (best->kin.ecef - sensor.ecef) * (1.0 / best_ev.range);
    const double closing = -sim::dot(best->kin.velocity - b.s.velocity, dir);
    write_track(def, b, sk, head, dir, body, body_norm, dt, best_ev.measured_range, closing,
                best_ev.contrast, best_ev.required);
}

// One munition's seeker update: the plan's seven steps. `candidates` is the
// step's snapshot of every entity with Signature and Kinematics, in the ECS's
// deterministic storage order.
void step_one(sim::World& world, const world::Environment& env, sim::Entity e, MunitionBody& b,
              MunitionSeeker& sk, const WeaponDefinition& def,
              const std::vector<Candidate>& candidates, const std::vector<EmitterSource>& emitters,
              const std::vector<Designator>& designators, sim::Tick now, double dt) {
    const sim::Ecs& ecs = world.ecs();
    // Plan step 7 (W10b P3): the head is spent after run_time seconds of
    // flight — Off, terminal, however it got there (Search, Track or Memory).
    // run_time 0 is unlimited (the W10 door), and the loss cause is not
    // touched: spend is not a loss — the target may still be right there —
    // and a Memory entry's cause stays for the end of the flight. The age is
    // the dynamics' (MunitionBody::s.age); a world without dynamics never
    // advances it, so the check is inert there.
    if (def.seeker.run_time > 0.0 && b.s.age >= def.seeker.run_time &&
        sk.state != seeker_state::kOff) {
        sk.state = seeker_state::kOff;
        sk.state_since_tick = static_cast<std::uint32_t>(now);
        sk.target = sim::SimId{};
        sk.dwell_target = {};  // leaving Search ends the dwell
        sk.dwell_since_tick = 0;
        clear_history(sk);
        return;
    }
    const world::Kinematics sensor = sensor_kinematics(b);
    // The body axis: the Search head (owner decision, W10 P1, below) and the
    // gimbal limit's reference (W05). Zero when the round has no velocity, in
    // which case there is no body axis to measure from and the clamp is
    // skipped.
    const sim::Vec3 raw_body = body_axis(b.s);
    const double body_norm = sim::norm(raw_body);
    const sim::Vec3 body = body_norm > kMinLos ? raw_body * (1.0 / body_norm) : sim::Vec3{};

    // A hand-built Track with no valid target demotes to Search here (the
    // system itself only leaves a valid Track through a loss — to Memory or,
    // with no memory time, straight to Off); otherwise guidance
    // would run ProNav on the held los of a track that does not exist. The
    // timer contract: the demotion is a state change. It happens before the
    // head is resolved, so the demoted update already holds where Search
    // holds (the body axis, below).
    if (sk.state == seeker_state::kTrack && !sk.target.valid()) {
        sk.state = seeker_state::kSearch;
        sk.state_since_tick = static_cast<std::uint32_t>(now);
        clear_history(sk);
    }

    // The head's current direction. In Search the head rides the body axis
    // (owner decision, W10 P1): a real airframe-mounted, non-stabilised
    // seeker's gimbal is body-referenced and sits caged on boresight with no
    // track — it does not hold the launch direction inertially while the body
    // turns away from it (gravity over a long search, or a launch at angle of
    // attack). W10b's search scan is boresight + a scan pattern, added here.
    // At acquisition the axis slews from boresight onto the target within
    // track_rate_limit and the gimbal clamp below, with no one-update snap.
    // In Track and in Memory it is the held axis, normalised (the Memory
    // coast turns it further, at the decaying last rate); a zero axis means
    // "never set" (a MunitionSeeker built by hand, or a spawn older than W10)
    // and falls back to the body axis. With no body axis either (at rest),
    // there is nowhere to point: skip the update.
    //
    // W-B (owner ruling, W10 P1): `body_axis()` is the *flight path* — the
    // velocity direction, offset by angle of attack only while turning — so
    // this Search boresight is flight-path-based, not the launching jet's nose
    // attitude. That is the realistic reference: a fin-stabilised missile
    // weathervanes its nose into the relative wind and a body-mounted seeker
    // follows the airframe, so a sustained nose-referenced boresight (one that
    // ignored the missile's own flight path) would be less realistic. Accepted
    // consequence: at a high launch angle of attack (0.134 rad trimmed at
    // 200 KTAS against KESTREL's 0.05 rad FOV half-angle) a target on the nose
    // but not along the flight path can sit outside the cone. That is a real
    // launch-geometry constraint (launch with the flight path on or leading the
    // target), not a defect: do NOT re-reference the boresight to the nose to
    // "fix" it. A weapon meant to tolerate high-AoA launches gets a wider FOV
    // in its data (P2/W10b), not a different boresight.
    sim::Vec3 head{};
    if (sk.state == seeker_state::kSearch) {
        head = body;
    } else {
        head = sk.axis;
        const double head_norm = sim::norm(head);
        if (head_norm < kMinLos) {
            head = body;
        } else if (head_norm != 1.0) {
            head = head * (1.0 / head_norm);
        }
    }
    if (sim::norm(head) <= kMinLos) {
        return;  // at rest with no axis: nothing to point
    }

    // The laser seeker (W14 P2) has its own scan: designators, not
    // candidates. Its Memory is handled inside laser_step.
    if (def.seeker.kind == SeekerKind::Laser) {
        laser_step(env, b, sk, def, designators, now, dt, head, body, body_norm);
        return;
    }
    if (def.seeker.kind == SeekerKind::ImagingInfrared) {
        step_imaging(world, env, e, b, sk, def, candidates, now, dt, head, body, body_norm);
        return;
    }

    const std::uint8_t mask = def.seeker.target_categories;
    const double sensitivity = def.seeker.ir.sensitivity;
    const sim::Entity launcher = b.launcher.valid() ? ecs.find(b.launcher) : sim::Entity{};

    // Memory (plan step 6, W10b P3): the coasting update, before the
    // candidate pass — see update_memory for the three outcomes. A
    // re-acquisition leaves the state in Track and falls through to the
    // ordinary Track path below; expiry and hold finish the update here.
    if (sk.state == seeker_state::kMemory &&
        update_memory(world, env, e, b, sk, def, candidates, emitters, now, dt, head, body,
                      body_norm)) {
        return;
    }

    // The radar seekers (W13) have their own candidate passes and signal
    // models; the Memory block above is shared.
    if (def.seeker.kind == SeekerKind::RadarActive) {
        step_radar(world, env, e, b, sk, def, candidates, now, dt, head, body, body_norm);
        return;
    }
    if (def.seeker.kind == SeekerKind::RadarSemiActive) {
        step_semi_active(world, env, e, b, sk, def, candidates, emitters, now, dt, head, body,
                         body_norm);
        return;
    }
    if (def.seeker.kind == SeekerKind::AntiRadiation) {
        step_anti_radiation(world, env, e, b, sk, def, emitters, now, dt, head, body, body_norm);
        return;
    }

    // Plan steps 1-3: the candidates the head can see, one pass for both
    // states (Search and Track; a re-acquired Memory update arrives here in
    // Track). The shared is_candidate filter excludes the munition itself,
    // the launcher and the wrong categories (KESTREL: Air only). The gates
    // are the shared evaluate in the Search order: FOV first, the signal and
    // its raycast only for a candidate in view (review 115 W-A). Search takes
    // the strongest lockable one (ties keep the first in the ECS's storage
    // order, strict >); Track aims at the signal-weighted centroid of all of
    // them, in the same fixed order, so both are deterministic.
    const bool tracking = sk.state == seeker_state::kTrack;
    const double fov = tracking ? track_fov(def.seeker) : def.seeker.field_of_view;
    bool found = false;
    double best_signal = 0.0;
    double best_threshold = sensitivity;
    std::size_t best = 0;
    sim::Vec3 best_dir{};
    sim::Vec3 weighted{};  // sum of signal_i * dir_i
    double total = 0.0;    // sum of signal_i: the scale of `weighted`
    DecoyHistory seen{};
    std::size_t seen_count = 0;
    for (std::size_t i = 0; i < candidates.size(); ++i) {
        const Candidate& c = candidates[i];
        if (!is_candidate(c, e, launcher, mask)) {
            continue;
        }
        const Evaluation ev =
            evaluate_candidate(c, sensor, head, fov, def.seeker.ir, env, /*want_cause=*/false);
        if (ev.result != gate::kOk) {
            continue;
        }
        double contribution = ev.signal;
        if (c.sig.category == world::category::kDecoy) {
            bool risen = false;
            if (decoy_rejected(def.seeker, sk, c.id, ev.dir, ev.signal, now, risen)) {
                contribution *= 1.0 - def.seeker.decoy_resistance;
            }
            if (seen_count < DecoyHistory::kSlots) {
                seen.id[seen_count] = c.id;
                seen.signal[seen_count] = ev.signal;
                seen.los[seen_count] = ev.dir;
                seen.risen[seen_count] = risen;
                ++seen_count;
            }
        }
        weighted = weighted + ev.dir * contribution;
        total += contribution;
        if (!found || contribution > best_signal) {
            found = true;
            best_signal = contribution;
            best_threshold = ev.threshold;
            best = i;
            best_dir = ev.dir;
        }
    }

    if (!found) {
        if (!tracking) {
            hold_search(sk, head, sensitivity);
            // No candidate is lockable: the Search dwell's streak breaks —
            // whatever held the strongest candidate starts over when one
            // returns (W10b P5; the !found Track path below is the loss).
            sk.dwell_target = {};
            sk.dwell_since_tick = 0;
            return;
        }
        // Track lost: every source left the view or fell below its threshold.
        // The cause comes from the held target in the recorded order (see
        // evaluate_candidate), an entity the snapshot does not hold being
        // kSignal (nothing to hold, the closest cause). One refinement: the
        // sun's pull can drag the head off a target, so a loss
        // that would read kFov reads kSun when the sun is inside the head's
        // sun cone and at least as strong as the target was (the held
        // sk.signal) — the sun dominated the centroid. Precedence among the
        // held target's causes: kMasked keeps its cause and kSun outranks only
        // kFov, which it explains.
        // That is the gate order (terrain, FOV, signal), so a target both out
        // of view and cold reads kFov, hence kSun: kSignal keeps its cause
        // only for a target still in view. The sun counts only when visible
        // (sun_pull).
        std::uint8_t cause = loss_cause::kSignal;
        for (const Candidate& c : candidates) {
            if (c.id != sk.target) {
                continue;
            }
            const Evaluation ev =
                evaluate_candidate(c, sensor, head, fov, def.seeker.ir, env, /*want_cause=*/true);
            if (ev.result == gate::kMasked) {
                cause = loss_cause::kMasked;
            } else if (ev.result == gate::kFov) {
                sim::Vec3 sun_dir{};
                const double sun = sun_pull(env, world, def.seeker.ir, head, sensor.ecef, sun_dir);
                cause = sun > 0.0 && sun >= sk.signal ? loss_cause::kSun : loss_cause::kFov;
            }  // co-located or not lockable: kSignal (kOk only for a target the
               // candidate filters dropped: also kSignal)
            break;
        }
        // W12: a decoy that held the head outranks the held target's cause.
        if (sk.decoy_contributor.valid()) {
            cause = loss_cause::kDecoy;
        }
        // Plan step 6 (W10b P3): the lost Track is not gone for good — it
        // enters Memory: the head coasts on the last track for memory_time,
        // guidance keeps the held los_rate (decaying to zero over that time)
        // and the target is held for the re-acquisition check. The cause is
        // recorded at the entry — this is where the seeker knows why the
        // track was lost — and held to the terminal Off or cleared on a
        // re-acquired Track. memory_time 0 is the W10 door: no Memory phase,
        // the loss goes straight to Off as W10 did.
        if (ticks_for(def.seeker.memory_time) == 0) {
            lose(sk, cause, now);
        } else {
            enter_memory(sk, cause, now);
        }
        return;
    }

    // Search aims at the strongest lockable candidate (best_dir) and the sun
    // is not applied here: it is a Track-only pseudo-source (review 154 n4),
    // so a head in Search rides the body axis, never dragged toward the sun,
    // and acquisition is unaffected by it. The on-rail tone's "a head staring
    // at the sun should not give a clean lock" is a separate concern — the
    // rail seeker model carries no sun at all (review 160).
    sim::Vec3 want = best_dir;
    if (tracking) {
        // The sun is a pseudo-source (plan step 1): it pulls the centroid but
        // is no entity, so it never becomes the target.
        sim::Vec3 sun_dir{};
        const double sun = sun_pull(env, world, def.seeker.ir, head, sensor.ecef, sun_dir);
        if (sun > 0.0) {
            weighted = weighted + sun_dir * sun;
            total += sun;
        }
        // The norm floor is relative to the weights: wn / total in [0, 1] is
        // how coherent the sources are, so only real cancellation falls back.
        const double wn = sim::norm(weighted);
        if (wn > kMinLos * total) {
            want = weighted * (1.0 / wn);
        }
    }
    const Candidate& tc = candidates[best];
    const double signal = best_signal;  // the strongest source's, for telemetry
    const double threshold = best_threshold;
    if (!tracking) {
        // Search -> Track (plan step 2, W10b P5): the lock_time dwell, see
        // dwell_held. Not yet: the seeker stays in Search — the head rides the
        // body axis like any Search update, and nothing is written as a track
        // (the dwell fields are the only change).
        if (!dwell_held(sk, tc.id, def.seeker.lock_time, now)) {
            hold_search(sk, head, sensitivity);
            return;
        }
    }
    sk.target = tc.id;  // the strongest contributor

    // Plan steps 4-5: turn the head toward the centroid (the strongest source
    // in the Search->Track update) and write the track. A passive IR seeker
    // does not range: range 0, closing -1 (unknown).
    write_track(def, b, sk, head, want, body, body_norm, dt, 0.0, -1.0, signal, threshold);
    sk.decoys = seen;
    sk.prev_tick = static_cast<std::uint32_t>(now);
    sk.decoy_contributor = tc.sig.category == world::category::kDecoy ? tc.id : sim::SimId{};
}

}  // namespace

SeekerSystem::SeekerSystem(sim::World& world, const world::Environment& env,
                           const WeaponLibrary& library)
    : env_(env), library_(library) {
    register_components(world.ecs());
    world.add_system(sim::RateGroup::Systems, "weapons.seekers", [this](sim::World& w) {
        VIPER_PROFILE_ZONE("weapons.seekers");
        step(w);
    });
}

std::optional<double> imaging_rank(const sensors::ImagingParams& p,
                                   const std::optional<sim::Vec3>& aim, const sim::Vec3& sensor,
                                   const sim::Vec3& candidate) noexcept {
    if (!aim) {
        return sim::norm(candidate - sensor);
    }
    const double distance = sim::norm(candidate - *aim);
    if (p.search_radius > 0.0 && distance > p.search_radius) {
        return std::nullopt;
    }
    return distance;
}

void SeekerSystem::step(sim::World& world) {
    // The Systems group's period: the seekers update at 100 Hz; guidance
    // holds the values between updates (zero-order hold).
    const double dt =
        static_cast<double>(sim::divisor(sim::RateGroup::Systems)) * sim::kTickSeconds;
    const sim::Tick now = world.tick();
    sim::Ecs& ecs = world.ecs();

    // First pass: the rounds whose seeker updates this step, in the ECS's
    // deterministic storage order. Collecting them before the candidate
    // snapshot means a world with no infrared round in flight — most of the
    // game's runtime — never pays for the snapshot (review M6). The Round
    // references stay valid for the processing pass: nothing creates or
    // destroys entities between the two passes (step_one writes components
    // only), so the chunk storage does not move.
    struct Round {
        sim::Entity entity{};
        MunitionBody* body = nullptr;
        MunitionSeeker* seeker = nullptr;
        const WeaponDefinition* def = nullptr;
    };
    std::vector<Round> rounds;
    ecs.each<MunitionBody, MunitionSeeker>([&](sim::Entity e, MunitionBody& b, MunitionSeeker& sk) {
        if (b.phase == phase::kDead || b.phase == phase::kAttached) {
            return;
        }
        // Throws for a type the library lacks (see the class comment).
        const WeaponDefinition& def = library_[b.type];
        // The infrared (W10), active, semi-active and anti-radiation (W13)
        // and laser (W14) and imaging (W16) seekers are implemented. A
        // definition with SeekerKind::None keeps its MunitionSeeker for the
        // test-side truth seeker, which is gated the same way.
        if (def.seeker.kind != SeekerKind::Infrared && def.seeker.kind != SeekerKind::RadarActive &&
            def.seeker.kind != SeekerKind::RadarSemiActive &&
            def.seeker.kind != SeekerKind::AntiRadiation && def.seeker.kind != SeekerKind::Laser &&
            def.seeker.kind != SeekerKind::ImagingInfrared) {
            return;
        }
        // Off is terminal (a loss for good, or a spent head — W10b P3):
        // nothing more to do. Memory munitions are processed now (W10b P3):
        // the seeker coasts on the last track, tries to re-acquire and
        // expires to Off on its own clock; guidance's memory timer reads the
        // same ticks_for convention, and the timing subtlety between the two
        // is guidance.hpp's, accepted.
        if (sk.state == seeker_state::kOff) {
            return;
        }
        rounds.push_back(Round{e, &b, &sk, &def});
    });
    if (rounds.empty()) {
        return;
    }

    // The candidate snapshot (plan step 1): every entity with Signature and
    // Kinematics, in the ECS's deterministic storage order. Taken before any
    // round is processed; the copies are valid for the whole step whatever
    // the ECS does with its chunks afterwards (see Candidate).
    std::vector<Candidate> candidates;
    ecs.each_chunk<world::Signature, world::Kinematics>([&](std::uint32_t n, const sim::Entity* es,
                                                            const world::Signature* sigs,
                                                            const world::Kinematics* kins) {
        for (std::uint32_t i = 0; i < n; ++i) {
            candidates.push_back(Candidate{es[i], ecs.sim_id(es[i]), kins[i], sigs[i]});
        }
    });
    // Parallel emitter snapshot (W13): Emitter + Kinematics, Designation
    // defaulted when absent. Taken before any round is processed, like the
    // candidates, so per-round processing reads no live ECS state.
    std::vector<EmitterSource> emitters;
    ecs.each<world::Emitter, world::Kinematics>(
        [&](sim::Entity e, world::Emitter& em, world::Kinematics& kin) {
            EmitterSource src;
            src.entity = e;
            src.id = ecs.sim_id(e);
            src.kin = kin;
            src.emitter = em;
            if (ecs.has<world::Designation>(e)) {
                src.designation = ecs.get<world::Designation>(e);
            }
            emitters.push_back(src);
        });

    // The designator snapshot (W14 P2): only when a laser round flies.
    bool has_laser = false;
    for (const Round& r : rounds) {
        if (r.def->seeker.kind == SeekerKind::Laser) {
            has_laser = true;
            break;
        }
    }
    std::vector<Designator> designators;
    if (has_laser) {
        ecs.each_chunk<world::Emitter, world::Designation, world::Kinematics>(
            [&](std::uint32_t n, const sim::Entity* es, const world::Emitter* ems,
                const world::Designation* dess, const world::Kinematics* kins) {
                for (std::uint32_t i = 0; i < n; ++i) {
                    if (ems[i].kind == world::emitter::kLaser && ems[i].on != 0 &&
                        dess[i].kind == world::designation::kLaserSpot) {
                        designators.push_back(
                            Designator{es[i], ecs.sim_id(es[i]), kins[i].ecef, dess[i].point_ecef});
                    }
                }
            });
    }

    for (const Round& r : rounds) {
        step_one(world, env_, r.entity, *r.body, *r.seeker, *r.def, candidates, emitters,
                 designators, now, dt);
    }
}

}  // namespace viper::weapons
