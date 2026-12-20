// The guidance system: the phase machine, the guidance laws (proportional
// navigation, midcourse, fixed point, laser home) and the LostTarget
// self-destruct. See guidance.hpp.
#include "weapons_internal.hpp"

#include <viper/core/dmath.hpp>
#include <viper/core/pcg.hpp>
#include <viper/core/profile.hpp>
#include <viper/sim/tick.hpp>
#include <viper/weapons/guidance.hpp>

#include <cmath>
#include <limits>

namespace viper::weapons {
namespace {

// Floor for the los-norm division the plan leaves open. Far below any
// physical value, so it only bites on a degenerate state (no track); there
// the output is meaningless anyway and must stay finite. The velocity floor
// (kMinSpeed) and the one-shot event helper (emit) come from
// weapons_internal.hpp, shared with the dynamics system so neither can drift.
constexpr double kMinLos = 1e-9;  // los norm, for the unit los
// Range floor (metres) for the range division in the midcourse and fixed-point
// laws (review minor: kMinLos is a unit-vector norm floor and was being reused
// as a range floor). The value stays tiny — the command a degenerate range
// admits is finite and clamped downstream in step_body — but it is named, so
// the two floors cannot be confused for each other.
constexpr double kMinRange = 1e-9;  // range, in metres, for the range division

// One convention for both loss timers (review warning 7): a duration in
// seconds to whole ticks, and floored at zero. The memory timer used a
// plain float->uint64 cast, which is undefined for a negative value (the
// loader only checks finite, so a bad CSV reaches here) and truncated where
// the self-destruct timer compared sim::seconds(elapsed) >= limit, so the
// same number could give the two timers answers a tick apart. Both now
// compare whole ticks the same way; a zero or negative duration is zero
// ticks, "at once".
//
// Two further guards (W09 P2, review minor): the product is rounded to the
// nearest tick rather than floored, so a duration the CSV author wrote
// (0.29 s) becomes the tick count they meant (116) instead of the floor of
// its binary product (0.29 * 400 is 115.999... -> 115); and a duration too
// large to cast is saturated rather than cast, because the loader checks
// only finite and the cast of a double >= 2^64 to uint64 is undefined. The
// cap sits a little below 2^64 so the +0.5 of the rounding cannot cross it;
// anything that high is "effectively never" either way.
std::uint64_t ticks_for(double seconds) noexcept {
    if (!(seconds > 0.0)) {
        return 0;
    }
    const double ticks = seconds * static_cast<double>(sim::kBaseRateHz);
    if (!(ticks < 1.8e19)) {  // 1.8e19 < 2^64 (1.8446...e19); saturate above it
        return std::numeric_limits<std::uint64_t>::max();
    }
    // Round to the nearest tick. The floor is stated explicitly rather than
    // left as a bare (uint64)(ticks + 0.5) cast, which clang-tidy's
    // incorrect-roundings check flags; std::floor is exact (DR-02).
    return static_cast<std::uint64_t>(std::floor(ticks + 0.5));
}

// A uniform random unit direction from the munition's stream (the one new RNG
// use in W09 P2, drawn once for the midcourse drift). Spherical coordinates:
// cos(phi) uniform in [-1, 1] and theta uniform in [0, 2pi) give a direction
// uniform on the sphere (Archimedes' hat-box theorem). The trig is core::dm
// (DR-02); the sqrt argument is floored at zero for the cos(phi) = +-1 edges.
// Deterministic from the seeded stream, so the draw replays and survives a
// snapshot. There is no rejection sampling and no fallback path: the hat-box
// draw is total as written, and the only guard is the sqrt argument floored
// at zero for the cos(phi) = +-1 edges (above).
sim::Vec3 draw_unit_direction(core::Pcg32& rng) noexcept {
    const double theta = core::dm::kTwoPi * rng.next_double(0.0, 1.0);
    const double cos_phi = 1.0 - 2.0 * rng.next_double(0.0, 1.0);
    const double sin_sq = 1.0 - cos_phi * cos_phi;
    const double sin_phi = std::sqrt(sin_sq > 0.0 ? sin_sq : 0.0);
    return {sin_phi * core::dm::cos(theta), sin_phi * core::dm::sin(theta), cos_phi};
}

// The gravity-compensation term, shared by the ProNav, midcourse and
// fixed-point laws so all three honour the flag identically (review warning
// 4): the acceleration that cancels the component of gravity perpendicular to
// the velocity — what holds a level flight path when the law has nothing else
// to turn on. Zero when the flag is off or the round is at rest.
sim::Vec3 gravity_comp_accel(const Guidance& guidance, const sim::Vec3& velocity,
                             const sim::Vec3& down) noexcept {
    if (!guidance.gravity_compensation) {
        return {};
    }
    const double speed = sim::norm(velocity);
    if (speed <= kMinSpeed) {
        return {};
    }
    const sim::Vec3 grav = down * fm::kG0;
    const sim::Vec3 g_perp = grav - velocity * (sim::dot(grav, velocity) / (speed * speed));
    return g_perp * -1.0;  // cancel the perpendicular gravity component
}

}  // namespace

sim::Vec3 pronav_accel(const Guidance& guidance, const MunitionSeeker& track,
                       const sim::Vec3& velocity, const sim::Vec3& down) noexcept {
    const double los_norm = sim::norm(track.los);
    if (los_norm < kMinLos) {
        return {};  // no valid hold: nothing to steer on
    }
    const sim::Vec3 los = track.los * (1.0 / los_norm);
    // The closing speed: the seeker's when it knows one (>= 0); a passive
    // seeker's unknown closing (and a target pulling away, which the plan
    // folds into the same sign) falls back to the munition's own speed. No
    // floor: the law has no division by it.
    const double vc = track.closing >= 0.0 ? track.closing : sim::norm(velocity);
    // a = nav_gain * Vc * (los_rate x los): perpendicular to the line of
    // sight, proportional to its rotation and to the closing speed.
    sim::Vec3 a = (guidance.nav_gain * vc) * sim::cross(track.los_rate, los);
    a = a + gravity_comp_accel(guidance, velocity, down);
    if (guidance.target_accel_term) {
        // nav_gain/2 times the estimated target acceleration, perpendicular
        // to the line of sight (the seeker's estimate; zero when it has none).
        const sim::Vec3 at_perp = track.target_accel - los * sim::dot(track.target_accel, los);
        a = a + (0.5 * guidance.nav_gain) * at_perp;
    }
    return a;
}

double g_ramp_factor(double age, double unlock_time, double g_ramp_time) noexcept {
    // The same unlock comparison the phase machine's command gate uses, so
    // the command and the limit ramp agree on the timing to the tick.
    if (age < unlock_time) {
        return 0.0;
    }
    if (g_ramp_time <= 0.0) {
        return 1.0;  // a zero ramp time means full at once
    }
    const double t = (age - unlock_time) / g_ramp_time;
    return t < 1.0 ? t : 1.0;
}

sim::Vec3 predict_intercept(sim::Vec3 munition_position, double munition_speed,
                            sim::Vec3 target_position, sim::Vec3 target_velocity,
                            int iterations) noexcept {
    // The plan's fixed-point iteration: start at the target's current position
    // and repeat "time-to-go = range / speed; aim = target + target_velocity *
    // time-to-go". The speed division is floored (DR-02). For a straight
    // target with the munition faster than the target this is a contraction,
    // so it converges on the analytic intercept; the acceptance test checks
    // three iterations land within 1 % of it.
    //
    // Deviation from the plan (noted, not changed): the plan words time-to-go
    // as range / closing, but the speed used here is the munition's own. The
    // own-speed form is the true constant-speed intercept — the point the
    // munition reaches by flying its own speed directly at the lead point —
    // which is what the midcourse law steers at; the seeker's "closing" range
    // rate is not available on the support path that fills this in.
    double speed = munition_speed;
    if (!(speed > kMinSpeed)) {
        speed = kMinSpeed;
    }
    sim::Vec3 aim = target_position;
    for (int k = 0; k < iterations; ++k) {
        const double range = sim::norm(aim - munition_position);
        aim = target_position + target_velocity * (range / speed);
    }
    return aim;
}

sim::Vec3 midcourse_accel(const Guidance& guidance, sim::Vec3 target_position,
                          sim::Vec3 target_velocity, sim::Vec3 munition_position,
                          const sim::Vec3& velocity, const sim::Vec3& down) noexcept {
    const double speed = sim::norm(velocity);
    // Owner ruling (Option A): target_position / target_velocity are the
    // datalinked target estimates the support fields hold — the caller has
    // extrapolated the position with the target velocity between support
    // updates and displaced it by the drift — NOT a pre-computed intercept.
    // The law computes the intercept itself, every tick, with
    // predict_intercept (the helper is live law code here, not test-only),
    // from the munition's OWN ecef and speed, and steers at the result. The
    // target's true state is never read: the support fields are the datalink,
    // not truth.
    const sim::Vec3 intercept =
        predict_intercept(munition_position, speed, target_position, target_velocity);
    const sim::Vec3 rel = intercept - munition_position;
    const double range = sim::norm(rel);
    if (range < kMinRange) {
        return {};  // at the intercept: nothing to steer on
    }
    const sim::Vec3 los = rel * (1.0 / range);
    // The intercept point is fixed in space for a constant-velocity target, so
    // the line-of-sight rate is the rotation the munition's own motion produces
    // — the same geometry the fixed-point law uses — and proportional
    // navigation against it flies the round to the point the target will be.
    const sim::Vec3 los_rate = sim::cross(los, velocity * -1.0) * (1.0 / range);
    // Vc is the munition's own speed (the note on predict_intercept: the plan's
    // "closing" is not available on the support path, and the own-speed form is
    // the true constant-speed intercept).
    const double vc = speed;
    sim::Vec3 a = (guidance.nav_gain * vc) * sim::cross(los_rate, los);
    // Gravity compensation (review warning 4): the ProNav data option belongs
    // to these laws too — a midcourse round flown with the flag set must not
    // sag for the whole fly-out. (The target-acceleration term is deliberately
    // NOT applied here: it is the seeker's estimated target acceleration, and
    // this law reads no seeker track — only the datalinked support fields — so
    // there is no target acceleration to add.)
    a = a + gravity_comp_accel(guidance, velocity, down);
    // Loft (review Critical 1): an ADDED steering term toward the desired
    // flight path angle, NOT a rotation of the ProNav command, so it is
    // non-zero even when ProNav is at rest on a collision course. While the
    // range to the intercept exceeds the first entry of the loft table (the
    // gate Table1's clamping below its first break point does not give), the
    // table's climb angle is the desired flight path angle above the local
    // horizontal: push the velocity upward — perpendicular to it, toward the
    // local zenith — in proportion to the climb still wanted. As range falls
    // below the first entry, or the table's climb reaches zero, the term fades
    // to direct pursuit. The push direction shrinks to zero as the velocity
    // approaches vertical, so the term never drives the flight path past
    // vertical (the overshoot the old rotation code had). core::dm::asin (DR-02).
    if (!guidance.loft.x.empty() && !guidance.loft.y.empty() && range > guidance.loft.x.front()) {
        const double climb = guidance.loft(range);
        if (climb > 0.0 && speed > kMinSpeed) {
            const sim::Vec3 v_dir = velocity * (1.0 / speed);
            const sim::Vec3 up = down * -1.0;
            const double sin_elev = sim::dot(v_dir, up);  // sine of the current flight path angle
            const double sin_c = sin_elev < -1.0 ? -1.0 : (sin_elev > 1.0 ? 1.0 : sin_elev);
            const double err = climb - core::dm::asin(sin_c);  // climb still wanted
            if (err > 0.0) {
                const sim::Vec3 up_perp = up - v_dir * sin_elev;  // local up, ⊥ velocity
                const double up_norm = sim::norm(up_perp);
                if (up_norm > kMinLos) {  // velocity not already vertical
                    a = a + (fm::kG0 * err) * (up_perp * (1.0 / up_norm));
                }
            }
        }
    }
    return a;
}

sim::Vec3 fixed_point_accel(const Guidance& guidance, sim::Vec3 aim_point,
                            sim::Vec3 munition_position, const sim::Vec3& velocity,
                            const sim::Vec3& down) noexcept {
    const sim::Vec3 rel = aim_point - munition_position;
    const double range = sim::norm(rel);
    if (range < kMinRange) {
        return {};
    }
    const sim::Vec3 los = rel * (1.0 / range);
    // Stationary aim point: its velocity is zero, so the relative velocity is
    // the negative of the munition's, and the los rate is the rotation the
    // munition's own motion produces.
    const sim::Vec3 los_rate = sim::cross(los, velocity * -1.0) * (1.0 / range);
    // Vc is the munition's own speed (the note on predict_intercept: the plan's
    // "closing" is a seeker quantity and is not available on the fixed-point
    // path; the own-speed form is the true constant-speed intercept).
    const double vc = sim::norm(velocity);
    sim::Vec3 a = (guidance.nav_gain * vc) * sim::cross(los_rate, los);
    // Gravity compensation (review warning 4): as the midcourse law, the flag
    // belongs here too — a glide munition must not sag toward its aim point.
    // (The target-acceleration term is deliberately NOT applied: this law has
    // no seeker track, only a stationary aim point, so there is no target
    // acceleration to add.)
    a = a + gravity_comp_accel(guidance, velocity, down);
    // Impact-angle bias (review Critical 1): an ADDED dive-steering term toward
    // a steeper flight path, NOT a rotation of the ProNav command, so it is
    // non-zero even when ProNav is at rest on a collision course. It pushes the
    // velocity perpendicular to itself toward the local down, steepening the
    // final dive in proportion to the bias angle; the push shrinks to zero as
    // the dive approaches vertical (down_perp vanishes), so it cannot drive the
    // flight path past straight down. Zero bias (the default) is no bias.
    const double bias = guidance.impact_angle_bias;
    if (bias != 0.0 && vc > kMinSpeed) {
        const sim::Vec3 v_dir = velocity * (1.0 / vc);
        const sim::Vec3 down_perp = down - v_dir * sim::dot(v_dir, down);  // local down, ⊥ velocity
        const double down_norm = sim::norm(down_perp);
        if (down_norm > kMinLos) {  // velocity not already straight down
            a = a + (fm::kG0 * bias) * (down_perp * (1.0 / down_norm));
        }
    }
    return a;
}

sim::Vec3 laser_home_accel(const Guidance& guidance, const MunitionSeeker& track,
                           const sim::Vec3& velocity, const sim::Vec3& down,
                           double full_command) noexcept {
    if (!guidance.bang_bang) {
        return pronav_accel(guidance, track, velocity, down);  // ProNav on the spot
    }
    // Bang-bang: full command toward the spot while the pointing error
    // (the angle between the velocity and the los) exceeds the dead band,
    // nothing inside it. The error angle is core::dm::acos of the dot product
    // (DR-02); the command direction is the los component perpendicular to the
    // velocity, scaled to full_command.
    const double los_norm = sim::norm(track.los);
    if (los_norm < kMinLos) {
        return {};  // no valid track
    }
    const double speed = sim::norm(velocity);
    if (speed <= kMinSpeed) {
        return {};
    }
    const sim::Vec3 los = track.los * (1.0 / los_norm);
    const sim::Vec3 vel_dir = velocity * (1.0 / speed);
    double cos_err = sim::dot(vel_dir, los);
    cos_err = cos_err < -1.0 ? -1.0 : (cos_err > 1.0 ? 1.0 : cos_err);
    if (core::dm::acos(cos_err) <= guidance.laser_dead_band) {
        return {};  // inside the dead band: coast
    }
    const sim::Vec3 perp = los - vel_dir * cos_err;
    const double perp_norm = sim::norm(perp);
    if (perp_norm < kMinLos) {
        return {};  // spot straight ahead or behind: no lateral direction
    }
    return perp * (full_command / perp_norm);
}

void apply_track_noise(const Guidance& guidance, MunitionSeeker& track, core::Pcg32& rng) noexcept {
    if (!(guidance.track_noise > 0.0)) {
        return;  // noise off: the stream is not advanced
    }
    const double los_norm = sim::norm(track.los);
    if (los_norm < kMinLos) {
        return;  // no valid track to perturb
    }
    // The scale-up (the plan: "scaled up as range falls below a data distance
    // — the target stops being a point"): 1x at or above the data range,
    // growing as 1/r below it, capped at 16x. Continuous at the data range
    // (the ratio approaches 1 from above as the range approaches it).
    double scale = 1.0;
    if (guidance.track_noise_range > 0.0 && track.range < guidance.track_noise_range) {
        const double ratio = guidance.track_noise_range / std::max(track.range, kMinRange);
        scale = ratio < 16.0 ? ratio : 16.0;
    }
    const sim::Vec3 los = track.los * (1.0 / los_norm);
    // A stable perpendicular basis for the los: the coordinate axis least
    // aligned with it (|los . ref| <= 1/sqrt(3), so the first cross product
    // is never degenerate and the normalisation is safe), crossed twice.
    const double ax = std::fabs(los.x);
    const double ay = std::fabs(los.y);
    const double az = std::fabs(los.z);
    const sim::Vec3 ref = (ax <= ay && ax <= az) ? sim::Vec3{1.0, 0.0, 0.0}
                          : (ay <= az)           ? sim::Vec3{0.0, 1.0, 0.0}
                                                 : sim::Vec3{0.0, 0.0, 1.0};
    const sim::Vec3 e1 = sim::normalized(sim::cross(los, ref));
    const sim::Vec3 e2 = sim::cross(los, e1);
    // Two draws from the munition's saved stream: a direction in the
    // perpendicular plane and a signed magnitude (uniform, symmetric about
    // zero; with the direction uniform the error is zero-mean). The trig is
    // core::dm (DR-02).
    const double theta = core::dm::kTwoPi * rng.next_double(0.0, 1.0);
    const double mag = guidance.track_noise * scale * (2.0 * rng.next_double(0.0, 1.0) - 1.0);
    track.los_rate = track.los_rate + (core::dm::cos(theta) * e1 + core::dm::sin(theta) * e2) * mag;
}

GuidanceSystem::GuidanceSystem(sim::World& world, const world::Environment& env,
                               const WeaponLibrary& library)
    : env_(env), library_(library) {
    register_components(world.ecs());
    world.add_system(sim::RateGroup::Physics, "weapons.guidance", [this](sim::World& w) {
        VIPER_PROFILE_ZONE("weapons.guidance");
        step(w);
    });
}

void GuidanceSystem::step(sim::World& world) {
    const sim::Tick now = world.tick();
    sim::Ecs& ecs = world.ecs();
    // Every munition has Kinematics and Signature (spawn_munition creates
    // them together), so the self-destruct can end the flight and zero the
    // kinematics acceleration in the same pass.
    ecs.each<MunitionBody, MunitionGuidance, world::Kinematics, world::Signature>(
        [&](sim::Entity e, MunitionBody& b, MunitionGuidance& g, world::Kinematics& kin,
            world::Signature& sig) {
            if (b.phase == phase::kDead || b.phase == phase::kAttached) {
                return;
            }
            // Throws for a type the library lacks (see the class comment).
            const WeaponDefinition& def = library_[b.type];
            const bool has_seeker = ecs.has<MunitionSeeker>(e);
            const MunitionSeeker* sk = has_seeker ? &ecs.get<MunitionSeeker>(e) : nullptr;

            // Phase machine. Ballistic entry, per the plan: the seeker in
            // Memory past memory_time, or Off with no aim point. Spawn gives
            // every guided round a seeker in Search (owner decision, W09), so
            // a round whose seeker never acquires never goes ballistic; the
            // null guard stays for a world built without spawn_munition.
            // The has_aim sentinel (settled, W09 P2): the aim point is a
            // support-provided or fixed coordinate near the target, and in ECEF
            // the target sits at the surface (norm about the Earth radius,
            // ~6.4e6 m), so a zero-norm aim point reliably means "no aim
            // point". The norm test is exact here; last_support_tick would
            // conflate "no support yet" with "support arrived at tick 0".
            const bool has_aim = sim::norm_squared(g.aim_point) > 0.0;
            bool ballistic = false;
            sim::Tick loss_tick = now;
            if (sk != nullptr) {
                if (sk->state == seeker_state::kMemory) {
                    const std::uint64_t memory_ticks = ticks_for(def.seeker.memory_time);
                    const std::uint64_t since = static_cast<std::uint64_t>(sk->state_since_tick);
                    // Compare elapsed ticks, not `now >= since + memory_ticks`
                    // (review warning 1): ticks_for saturates a too-large
                    // duration to UINT64_MAX, and `since + UINT64_MAX` wraps to
                    // `since - 1`, which would make the round go ballistic on the
                    // first tick of the loss instead of never. Elapsed subtraction
                    // cannot wrap (now >= since), so a saturated memory_ticks means
                    // "never". The expiry tick below is only reached when the
                    // branch fires, i.e. memory_ticks <= now - since, so
                    // `since + memory_ticks <= now` and cannot overflow either.
                    const std::uint64_t elapsed = now > since ? now - since : 0;
                    if (elapsed >= memory_ticks) {
                        ballistic = true;
                        loss_tick = since + memory_ticks;
                    }
                } else if (sk->state == seeker_state::kOff && !has_aim) {
                    ballistic = true;
                    loss_tick = sk->state_since_tick;
                }
            }

            if (ballistic) {
                g.phase = guidance_phase::kBallistic;
                g.accel_command = {};
                // After self_destruct_after_loss seconds from the loss the
                // flight ends LostTarget, on the same floored-tick convention
                // as the memory timer above. A zero limit ends it the same
                // tick the flight turns ballistic — "self-destruct as soon
                // as it goes ballistic" (data/weapons/README.md); with the
                // Search-spawn grace that is not the spawn tick.
                const std::uint64_t limit_ticks = ticks_for(def.limits.self_destruct_after_loss);
                // Elapsed ticks, not `now >= loss_tick + limit_ticks` (review
                // warning 1): a saturated limit_ticks (UINT64_MAX) would wrap the
                // sum and end the flight at once instead of never. now >=
                // loss_tick (the loss tick is now or earlier), so the subtraction
                // cannot wrap; a zero limit still fires on the loss tick.
                const std::uint64_t since_loss = now > loss_tick ? now - loss_tick : 0;
                if (since_loss >= limit_ticks) {
                    end_flight(b, sig, end_reason::kLostTarget, now);
                    // The W05 end_flight contract: a caller that ends a
                    // flight itself zeroes the kinematics acceleration until
                    // that is settled, and emits Destroyed beside the call.
                    kin.acceleration = {};
                    emit(events_, world, ecs.sim_id(e), b.type, sim::EventKind::Destroyed, b.s.ecef,
                         b.s.velocity, sig.size);
                }
                return;
            }

            // The law for the weapon's kind, and the phase it puts the round
            // in. The command is written UNSCALED (owner decision, W09): the
            // post-unlock g-limit ramp scales the airframe's lift limit in
            // step_body (StepInput::g_ramp, fed by MunitionSystem::step from
            // g_ramp_factor), not the command — gravity compensation and the
            // rest of the law stay full through the ramp.
            const bool unlocked = b.s.age >= def.guidance.unlock_time;
            if (!unlocked) {
                // Unlock: zero command for unlock_time after launch (the
                // munition flies straight off the rail or falls clear). The
                // phase is kUnlock even while the seeker tracks — the law has
                // not started (the P1 review minor: P1 reported Terminal here).
                g.phase = guidance_phase::kUnlock;
                g.accel_command = {};
                return;
            }
            const bool tracking = sk != nullptr && (sk->state == seeker_state::kTrack ||
                                                    sk->state == seeker_state::kMemory);
            const Guidance& gd = def.guidance;
            const sim::Vec3 down = env_.down(b.s.ecef);
            sim::Vec3 cmd{};
            bool run = false;
            bool midcourse_mode = false;
            switch (gd.kind) {
                case GuidanceKind::ProNav:
                    // Terminal only: a ProNav round with no track holds.
                    run = tracking;
                    if (run) {
                        cmd = pronav_accel(gd, *sk, b.s.velocity, down);
                    }
                    break;
                case GuidanceKind::MidcourseThenProNav:
                    run = true;
                    if (tracking) {
                        cmd = pronav_accel(gd, *sk, b.s.velocity, down);  // Terminal
                    } else {
                        midcourse_mode = true;
                        // Midcourse entry: draw the drift direction once —
                        // the one new RNG use in P2, deterministic from the
                        // munition's stream and snapshot-safe (stored). The
                        // "not yet drawn" test is "all components zero": a
                        // drawn direction is a unit vector, never all zero.
                        // TODO(P3, owner decision): the draw is taken here even
                        // when inertial_drift is 0 and before any aim point
                        // exists, and its place in the stream depends on when
                        // the track is first absent. Drawing it at spawn would
                        // fix the stream order before P3's track noise shares
                        // the stream; deferred so the P2 diff stays focused.
                        const bool drawn = g.drift_direction.x != 0.0 ||
                                           g.drift_direction.y != 0.0 || g.drift_direction.z != 0.0;
                        if (!drawn) {
                            g.drift_direction = draw_unit_direction(b.rng);
                        }
                        // Steer toward the aim point only once support has
                        // provided one; until then the round holds. The
                        // has_aim sentinel above is the same test; reuse it.
                        if (has_aim) {
                            const std::int64_t since =
                                static_cast<std::int64_t>(now) -
                                static_cast<std::int64_t>(g.last_support_tick);
                            const double elapsed =
                                since > 0 ? static_cast<double>(since) * sim::kTickSeconds : 0.0;
                            g.drift = gd.inertial_drift * elapsed;
                            // Owner ruling (Option A): aim_point / aim_velocity
                            // are the datalinked TARGET position and velocity
                            // estimates, not an intercept. Extrapolate the
                            // target position with the target velocity between
                            // support updates and displace it by the drift; the
                            // law computes the intercept from these (and the
                            // munition's own state) and never sees the target's
                            // true state.
                            const sim::Vec3 eff_target = g.aim_point + g.aim_velocity * elapsed +
                                                         g.drift_direction * g.drift;
                            cmd = midcourse_accel(gd, eff_target, g.aim_velocity, b.s.ecef,
                                                  b.s.velocity, down);
                        }
                    }
                    break;
                case GuidanceKind::FixedPoint:
                    // ProNav on the fixed aim point; nothing to steer toward
                    // until one is set (the has_aim sentinel above).
                    run = has_aim;
                    if (run) {
                        cmd = fixed_point_accel(gd, g.aim_point, b.s.ecef, b.s.velocity, down);
                    }
                    break;
                case GuidanceKind::LaserHome:
                    // The seeker tracks the spot; without a track there is
                    // nothing to home on. full_command is the airframe's current
                    // ramped lift limit (step_body clamps to it anyway).
                    run = tracking;
                    if (run) {
                        cmd = laser_home_accel(gd, *sk, b.s.velocity, down,
                                               b.s.g_available * fm::kG0);
                    }
                    break;
                case GuidanceKind::None: break;
            }
            // Phase (settled, W09 P2), set every tick so it is never stale
            // (the review minor: kBallistic used to linger when the seeker
            // went Off -> Search). kMidcourse while the midcourse law coasts,
            // kTerminal while any law runs, kUnlock when nothing does (a
            // ProNav/LaserHome round without a track, a fixed-point round
            // without an aim point).
            // TODO(P3): kUnlock doubles as "nothing to steer on" after the
            // unlock, so W08's readout will show "Unlock" for a long-tracking
            // round that has lost its track; a distinct idle phase is a W08
            // decision, deferred.
            if (midcourse_mode) {
                g.phase = guidance_phase::kMidcourse;
            } else if (run) {
                g.phase = guidance_phase::kTerminal;
            } else {
                g.phase = guidance_phase::kUnlock;
            }
            if (!run) {
                g.accel_command = {};
                return;
            }
            g.accel_command = cmd;

            // Debug counters (W08). g_available is the ramped lift limit of
            // the last dynamics step (zero before the first one, hence the
            // age test); the clamp itself stays in step_body. Two known
            // coarsenesses, fine for a debug counter but not a guard: the
            // limit is one tick old, and the comparison is against the raw
            // command while step_body drops its along-velocity component
            // first, so a large lead angle over-counts.
            const double cmd_g = sim::norm(g.accel_command) / fm::kG0;
            if (cmd_g > g.max_commanded_g) {
                g.max_commanded_g = cmd_g;
            }
            if (b.s.age > 0.0 && cmd_g > b.s.g_available) {
                ++g.saturated_ticks;
            }
        });
}

}  // namespace viper::weapons
