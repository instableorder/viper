// The weapons.fuze system (docs/plans/W11-fuze-and-damage.md): arming, the
// closest approach within a tick, the proximity and impact triggers and the
// burst. See fuze.hpp for the ordering the system relies on.
#include "weapons_internal.hpp"

#include <viper/core/dmath.hpp>
#include <viper/core/profile.hpp>
#include <viper/sim/tick.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <cmath>

namespace viper::weapons {

namespace {

// A candidate further than this from the round (less the tick's relative
// travel) cannot matter: no fuze here reaches 5 km. It also bounds which
// entities MunitionFuze::min_miss sees.
constexpr double kRangeGate = 5000.0;  // m
// Bisection steps for the ground crossing: the step's travel over 2^24.
constexpr int kCrossingSteps = 24;
// Below this a body axis is "no axis" (it is unit length when it exists).
constexpr double kMinAxis = 0.5;
// Closing speeds below this have no meaningful delay: the cap applies.
constexpr double kMinClosing = 1e-3;  // m/s

}  // namespace

Approach closest_approach(const sim::Vec3& rel0, const sim::Vec3& rel1) noexcept {
    const sim::Vec3 d = rel1 - rel0;
    const double dd = sim::dot(d, d);
    double t = 0.0;
    if (dd > 0.0) {
        t = std::clamp(-sim::dot(rel0, d) / dd, 0.0, 1.0);
    }
    return {sim::norm(rel0 + d * t), t};
}

double damage_falloff(double x, double shape) noexcept {
    if (x <= 0.0) {
        return 1.0;
    }
    if (x >= 1.0) {
        return 0.0;
    }
    return shape == 1.0 ? 1.0 - x : core::dm::pow(1.0 - x, shape);
}

double damage_amount(const Fuze& fuze, double distance, bool direct, std::uint8_t category,
                     std::uint8_t hardness) noexcept {
    double falloff = 1.0;
    if (!direct) {
        falloff = fuze.damage_radius > 0.0
                      ? damage_falloff(distance / fuze.damage_radius, fuze.falloff_shape)
                      : 0.0;
    }
    return fuze.damage_at_centre * falloff *
           fuze.category_factor[std::min<std::size_t>(category, 3)] *
           fuze.hardness_factor[std::min<std::size_t>(hardness, 3)];
}

void DamageLog::push(const DamageRecord& r) noexcept {
    const std::size_t i = static_cast<std::size_t>(written % kDamageRingSize);
    tick[i] = r.tick;
    target[i] = r.event.target;
    source[i] = r.event.source;
    munition[i] = r.event.munition;
    weapon_type[i] = r.event.weapon_type;
    distance[i] = r.event.distance;
    direction_body[i] = r.event.direction_body;
    direct[i] = r.event.direct ? 1 : 0;
    amount[i] = r.amount;
    ++written;
}

DamageRecord DamageLog::at(std::size_t i) const noexcept {
    const std::size_t n = size();
    const std::size_t first = static_cast<std::size_t>((written - n) % kDamageRingSize);
    const std::size_t k = (first + i) % kDamageRingSize;
    DamageRecord r;
    r.tick = tick[k];
    r.event = {target[k],   source[k],         munition[k],   weapon_type[k],
               distance[k], direction_body[k], direct[k] != 0};
    r.amount = amount[k];
    return r;
}

const DamageLog* damage_log(const sim::World& world) {
    const DamageLog* found = nullptr;
    world.ecs().each_chunk<DamageLog>(
        [&](std::uint32_t n, const sim::Entity*, const DamageLog* logs) {
            if (n > 0 && found == nullptr) {
                found = &logs[0];
            }
        });
    return found;
}

bool fuze_arms(const Fuze& fuze, double age, double distance_from_launch) noexcept {
    return age >= fuze.arm_time && distance_from_launch >= fuze.arm_distance;
}

double fuze_delay(const Fuze& fuze, double closing_speed) noexcept {
    if (closing_speed < kMinClosing) {
        return kMaxFuzeDelay;
    }
    return std::min(fuze.delay_gain / closing_speed, kMaxFuzeDelay);
}

FuzeSystem::FuzeSystem(sim::World& world, const world::Environment& env,
                       const WeaponLibrary& library, MunitionSystem& dynamics)
    : env_(env), library_(library) {
    register_components(world.ecs());
    dynamics.defer_ground_to_fuze();
    world.add_system(sim::RateGroup::Physics, "weapons.fuze", [this](sim::World& w) {
        VIPER_PROFILE_ZONE("weapons.fuze");
        step(w);
    });
}

void FuzeSystem::step(sim::World& world) {
    const double dt = sim::kTickSeconds;
    sim::Ecs& ecs = world.ecs();
    rounds_.clear();
    candidates_.clear();

    ecs.each<MunitionBody, MunitionFuze>([&](sim::Entity e, MunitionBody& b, MunitionFuze&) {
        if (b.phase == phase::kBoost || b.phase == phase::kCoast) {
            rounds_.push_back({ecs.sim_id(e), e});
        }
    });
    if (rounds_.empty()) {
        return;  // most ticks: no snapshot of the candidates
    }
    // Storage order is not stable across a snapshot load; the SimId order is.
    // The scatter draws and the order damage is applied in depend on it.
    std::ranges::sort(rounds_, [](const Round& a, const Round& b) { return a.id < b.id; });

    // Start-of-tick positions are recovered, not stored: position minus
    // velocity times the tick. Exact for a straight path; for a manoeuvring
    // body it is off by half the acceleration times the tick squared (under
    // 1 cm at 30 g), far below any radius used here.
    ecs.each<world::Health, world::Kinematics, world::Signature>(
        [&](sim::Entity e, world::Health& h, world::Kinematics& k, world::Signature& sig) {
            if (h.dead != 0) {
                return;  // a wreck is neither a target nor damaged again
            }
            candidates_.push_back({e, ecs.sim_id(e), k.ecef - k.velocity * dt, k.ecef, k.velocity,
                                   k.attitude, sig.size, sig.category, sig.hardness});
        });
    std::ranges::sort(candidates_,
                      [](const Candidate& a, const Candidate& b) { return a.id < b.id; });

    pending_.clear();
    for (const Round& r : rounds_) {
        step_round(world, r);
    }
    // No entity is created or destroyed above, and Health is untouched until
    // here: the loop only collected events.
    apply_damage(world);
}

void FuzeSystem::collect_damage(sim::World& world, const Round& round, const sim::Vec3& point,
                                double t, const Candidate* direct) {
    MunitionBody& b = world.ecs().get<MunitionBody>(round.entity);
    const Fuze& fz = library_[b.type].fuze;
    // Candidates are in SimId order, so the scatter draws are too.
    for (const Candidate& c : candidates_) {
        const sim::Vec3 where = c.p0 + (c.p1 - c.p0) * t;
        const sim::Vec3 offset = point - where;
        const double distance = sim::norm(offset);
        const bool is_direct = &c == direct;
        if (!is_direct && !(distance < fz.damage_radius)) {
            continue;
        }
        double amount = damage_amount(fz, distance, is_direct, c.category, c.hardness);
        if (!(amount > 0.0)) {
            continue;  // nothing to take: no event, no ring slot, no scatter draw
        }
        if (fz.damage_scatter > 0.0) {
            // The one random number in the outcome, from the round's own
            // stream; none is drawn at the default scatter of 0.
            amount *= 1.0 + fz.damage_scatter * b.rng.next_double(-1.0, 1.0);
        }
        const sim::Vec3 direction = distance > 0.0
                                        ? sim::rotate(sim::conjugate(c.attitude), offset / distance)
                                        : sim::Vec3{};
        pending_.push_back({{c.id, b.launcher, round.id, b.type, distance, direction, is_direct},
                            c.entity,
                            amount,
                            false});
    }
}

void FuzeSystem::apply_damage(sim::World& world) {
    if (pending_.empty()) {
        return;
    }
    sim::Ecs& ecs = world.ecs();
    // First the Health (no entity is created here, so the references hold).
    // An entity an earlier event of this tick already killed takes nothing
    // and is not logged. An entity at value 0 that is not yet dead is alive
    // as far as this is concerned: a positive event marks it dead (a zero
    // event never reaches here).
    bool any = false;
    for (Pending& p : pending_) {
        world::Health& h = ecs.get<world::Health>(p.target);
        if (h.dead != 0) {
            continue;
        }
        h.value = std::max(0.0, h.value - p.amount);
        if (h.value <= 0.0) {
            h.dead = 1;  // what that means is the owner's business
        }
        p.applied = true;
        any = true;
    }
    if (!any) {
        return;  // no log for a burst that took nothing
    }
    sim::Entity log_entity{};
    ecs.each<DamageLog>([&](sim::Entity e, DamageLog&) {
        if (log_entity.is_null()) {
            log_entity = e;
        }
    });
    if (log_entity.is_null()) {
        log_entity = ecs.create<DamageLog>();  // outside every iteration
    }
    DamageLog& log = ecs.get<DamageLog>(log_entity);
    for (const Pending& p : pending_) {
        if (p.applied) {
            log.push({world.tick(), p.event, p.amount});
        }
    }
}

double FuzeSystem::ground_crossing(const sim::Vec3& start, const sim::Vec3& end) const {
    if (env_.height_above_ground(start) < 0.0) {
        return 0.0;  // it began the tick below the surface: nothing to walk back to
    }
    double lo = 0.0;  // at or above the ground
    double hi = 1.0;  // below it
    for (int i = 0; i < kCrossingSteps; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (env_.height_above_ground(start + (end - start) * mid) < 0.0) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    return lo;
}

void FuzeSystem::step_round(sim::World& world, const Round& round) {
    const double dt = sim::kTickSeconds;
    const sim::Tick now = world.tick();
    sim::Ecs& ecs = world.ecs();
    MunitionBody& b = ecs.get<MunitionBody>(round.entity);
    MunitionFuze& st = ecs.get<MunitionFuze>(round.entity);
    const Fuze& fz = library_[b.type].fuze;
    const PointMass& s = b.s;

    const sim::Vec3 m1 = s.ecef;
    const sim::Vec3 m0 = m1 - s.velocity * dt;

    // 1. Arming, latched.
    if (st.armed == 0 && fuze_arms(fz, s.age, sim::norm(m1 - st.launch_point))) {
        st.armed = 1;
    }
    const bool armed = st.armed != 0;

    // The fuze's forward half-space is the one in front of the body's nose
    // axis (the velocity direction, with the seeker's boresight a W13 matter).
    sim::Vec3 axis = body_axis(s);
    if (sim::norm(axis) < kMinAxis) {
        axis = s.velocity;  // no axis: the velocity direction (any positive length will do)
    }

    // 2. Closest approach within the tick, per candidate.
    const Candidate* hit = nullptr;  // a direct hit: the earliest in the tick
    Approach hit_a;
    const Candidate* nearest = nullptr;  // a proximity candidate: the closest
    Approach nearest_a;
    const Candidate* tracked = nullptr;  // the target of a running delay
    Approach tracked_a;
    for (const Candidate& c : candidates_) {
        if (c.id == b.launcher) {
            continue;  // never triggers on its own launcher (it can still be hurt)
        }
        const sim::Vec3 rel0 = c.p0 - m0;
        const sim::Vec3 rel1 = c.p1 - m1;
        if (sim::norm(rel1) - sim::norm(rel1 - rel0) > kRangeGate) {
            continue;  // the coarse range gate
        }
        const Approach a = closest_approach(rel0, rel1);
        st.min_miss = std::min(st.min_miss, a.distance);
        if (st.triggered != 0 && c.id == st.trigger_target) {
            tracked = &c;
            tracked_a = a;
        }
        if (a.distance < 0.5 * c.size) {
            if (hit == nullptr || a.t < hit_a.t) {
                hit = &c;
                hit_a = a;
            }
        } else if (fz.kind == FuzeKind::Proximity && a.distance < fz.trigger_radius &&
                   sim::dot(rel0, axis) > 0.0) {
            if (nearest == nullptr || a.distance < nearest_a.distance) {
                nearest = &c;
                nearest_a = a;
            }
        }
    }

    // 3. Impact triggers: the ground and a direct hit, whichever comes first
    // along the tick. A direct hit before arming is a dud. The ground is
    // never a dud here: a round is only in the fuze's hands below the surface
    // when the dynamics system deferred it, which it does only for an armed
    // one (both use fuze_arms); an unarmed round was ended there, below the
    // surface, as kGround. (So `ground` implies `armed` here.)
    const bool ground = env_.height_above_ground(m1) < 0.0;
    const double t_ground = ground ? ground_crossing(m0, m1) : 1.0;
    if (ground && (hit == nullptr || t_ground <= hit_a.t)) {
        finish(world, round, Ending::GroundBurst, t_ground, nullptr);
        return;
    }
    if (hit != nullptr) {
        finish(world, round, armed ? Ending::Burst : Ending::Dud, hit_a.t, hit);
        return;
    }

    // 4. The proximity trigger starts the delay.
    if (st.triggered == 0 && nearest != nullptr && armed) {
        const sim::Vec3 rel0 = nearest->p0 - m0;
        const double range = sim::norm(rel0);
        const double closing =
            range > 0.0 ? -sim::dot(rel0, nearest->velocity - s.velocity) / range : 0.0;
        const double ticks = std::ceil(fuze_delay(fz, closing) / dt);
        st.triggered = 1;
        st.trigger_target = nearest->id;
        st.trigger_tick = static_cast<std::uint32_t>(now) + static_cast<std::uint32_t>(ticks);
        tracked = nearest;
        tracked_a = nearest_a;
    }
    if (st.triggered == 0) {
        return;
    }

    // 5. Burst when the delay runs out or the range starts opening, whichever
    // is first. A target that is gone (destroyed, dead) ends it here and now.
    if (tracked == nullptr) {
        finish(world, round, Ending::Burst, 1.0, nullptr);
        return;
    }
    const bool due =
        static_cast<std::int32_t>(static_cast<std::uint32_t>(now) - st.trigger_tick) >= 0;
    if (tracked_a.t < 1.0) {
        // The minimum lies inside this tick: the range was already opening
        // at its end. The burst is at the closest point, not the tick's end.
        finish(world, round, Ending::Burst, tracked_a.t, nullptr);
    } else if (due) {
        finish(world, round, Ending::Burst, 1.0, nullptr);
    }
}

void FuzeSystem::finish(sim::World& world, const Round& round, Ending how, double t,
                        const Candidate* direct) {
    const sim::Tick now = world.tick();
    sim::Ecs& ecs = world.ecs();
    MunitionBody& b = ecs.get<MunitionBody>(round.entity);
    world::Kinematics& kin = ecs.get<world::Kinematics>(round.entity);
    world::Signature& sig = ecs.get<world::Signature>(round.entity);
    const Fuze& fz = library_[b.type].fuze;

    const sim::Vec3 m1 = b.s.ecef;
    const sim::Vec3 m0 = m1 - b.s.velocity * sim::kTickSeconds;
    const sim::Vec3 point = m0 + (m1 - m0) * t;

    const bool bursts = how == Ending::Burst || how == Ending::GroundBurst;
    const bool on_ground = how == Ending::GroundBurst;
    const std::uint8_t reason = how == Ending::Dud ? end_reason::kDud : end_reason::kFuzed;
    end_flight(b, sig, reason, now);
    // end_flight does not take the kinematics: the end state is the point,
    // at rest in acceleration, with the velocity it had (the dynamics
    // system's convention for its own ends).
    b.s.ecef = point;
    kin.ecef = point;
    kin.acceleration = {};

    if (bursts) {
        collect_damage(world, round, point, t, direct);
    }
    if (on_ground) {
        emit(events_, world, round.id, b.type, sim::EventKind::GroundImpact, point, b.s.velocity,
             sig.size);
    }
    if (bursts) {
        emit(events_, world, round.id, b.type, sim::EventKind::Burst, point, b.s.velocity,
             fz.damage_radius);
    }
    emit(events_, world, round.id, b.type, sim::EventKind::Destroyed, point, b.s.velocity,
         sig.size);
}

}  // namespace viper::weapons
