// Presentation snapshots (DR-02: rendering and audio).
//
// After each sim tick the app publishes what the renderer needs into a short
// history: every visible entity (id, kind, position, velocity, attitude) and
// the player's own data (cockpit, HUD). The main thread copies the history
// under the sim mutex, then samples it without the lock, at a fractional tick
// position: on a monitor just behind the newest tick (the render clock's
// alpha), in VR at the headset's predicted display time less a smoothed lead.
// The renderer never reads or writes sim state directly, so it can run at any
// frame rate.
//
// P (the player's data) provides a static `lerp(const P& a, const P& b, double t)`.
//
// Besides poses the stream carries what the presentation contract
// (docs/plans/README.md) asks for, nothing more: a VisualState per entity
// (the numbers that change how it looks or sounds) and one-shot events
// (launch, burnout, impact, destroyed: a smoke trail, an explosion or a sound
// is a pure consumer of them). Neither is sim state: no component, no
// fields(), no hash contribution, and nothing in the sim reads them back.
// Events are not state, so after a snapshot load a burning round exists with
// no Launch ever published: persistent effects (a trail, a motor sound) key
// on VisualState::burning, not on having seen Launch.
#pragma once

#include <viper/sim/tick.hpp>
#include <viper/sim/vec.hpp>

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace viper::sim {

// Normalised linear blend of two attitudes on the same hemisphere: one tick
// apart, as good as a slerp.
[[nodiscard]] inline Quat lerp_attitude(const Quat& a, const Quat& b, double t) noexcept {
    Quat q1 = b;
    if (a.w * q1.w + a.x * q1.x + a.y * q1.y + a.z * q1.z < 0.0) {
        q1 = {-q1.w, -q1.x, -q1.y, -q1.z};
    }
    return normalized(Quat{a.w + (q1.w - a.w) * t, a.x + (q1.x - a.x) * t, a.y + (q1.y - a.y) * t,
                           a.z + (q1.z - a.z) * t});
}

// How an entity looks or sounds beyond where it is. One struct for all kinds;
// a field its kind does not use stays zero. It is defined by the plans that
// fill it: W05 fills `burning` and `speed`. The contract's other examples
// (heat, damaged, emitting) are not defined yet, on purpose: no producer
// exists, and their meaning (a heat scale? a damage fraction or a flag?) is
// the first consumer's to settle. To add one: a field here, a line in lerp()
// below, a test of that line.
//
// Blending between two published ticks (lerp): a continuous field blends
// linearly. A discrete field (a flag, a mode) does not blend: it takes the
// newer tick's value, so a change shows at the start of the interval it
// happened in. All fields today are continuous. `burning` is a 0..1
// intensity rather than a flag so that it is continuous too: the motor
// switching on or off is a one-tick (2.5 ms) ramp, which is invisible, and
// a throttled motor or afterburner fits the same field later.
struct VisualState {
    double burning = 0.0;  // 0..1: motor (or afterburner) intensity, 0 = out
    double speed = 0.0;    // m/s, airspeed

    static VisualState lerp(const VisualState& a, const VisualState& b, double t) noexcept {
        return {a.burning + (b.burning - a.burning) * t, a.speed + (b.speed - a.speed) * t};
    }
};

// One object the renderer, sound or a display may show.
struct EntityPose {
    std::uint64_t id = 0;    // stable while the entity lives (sorted on this)
    std::uint32_t kind = 0;  // game-defined: which model, which sound
    Vec3 ecef{};             // m
    Vec3 velocity{};         // m/s, ECEF axes
    Quat attitude{};         // body -> ECEF
    // Part of the pose, not a parallel array: collectors of different kinds
    // append to one list that the app sorts by id, and the visual state moves
    // with its entity.
    VisualState visual{};
};

// What happened. The numbers are part of the stream (a recording of it, a
// sound table): add new kinds at the end, never renumber. W11 added Burst,
// W12 DecoyReleased, and so on, as they create them.
enum class EventKind : std::uint8_t {
    Launch = 1,   // a munition left its launcher
    Burnout = 2,  // the motor stopped
    // Flew into the ground. The position is the one after the step, below the
    // surface by up to a step's travel (about 2.5 m at 1000 m/s); it matches
    // the wreck's pose. W11: a round that was armed when it hit (the fuze
    // bursts it) is interpolated back to the crossing, state and event
    // together; an unarmed one (a dud) keeps the below-surface position, so a
    // crater must not use it as is.
    GroundImpact = 3,
    // The entity stopped being live: published at the tick its flight ended,
    // for every end reason (a ground death gives GroundImpact and Destroyed on
    // the same tick, in that order). Not at the removal a second later: the
    // pose leaving the list signals that, and needs no event. The dynamics
    // system emits it for the end conditions it checks; a producer that ends
    // a flight from its own system (W11's fuze) emits Destroyed beside its
    // end_flight call — end_flight takes no sink and emits nothing itself.
    Destroyed = 4,
    // A fuze went off (W11): the blast point (on a ground burst, the crossing:
    // the dynamics system's below-surface position is never used for it), the
    // round's velocity, `size` the blast's damage radius. The same tick, and
    // the same point, as the round's Destroyed; a ground burst also gives
    // GroundImpact. (A drain orders by kind within a tick: GroundImpact,
    // Destroyed, Burst.)
    Burst = 5,
    // A flare or chaff bundle left the jet's dispenser: entity and
    // source_kind are the decoy's, position and velocity its first ones.
    // (Drone releases emit no event; the drone has no event sink.)
    DecoyReleased = 6,
};

// The tick a change made now first shows in: the world tick after the step it
// happens in, which is the tick the app publishes poses under. Commands and
// systems run with tick() == N and the state is published as N + 1, so this is
// `world_tick + 1` for a spawn between steps, in a command and in a system.
// The one place for the "+ 1"; use it for every PresentationEvent::tick.
[[nodiscard]] constexpr Tick published_tick(Tick world_tick) noexcept {
    return world_tick + 1;
}

// A one-shot event, published once, on the tick it happens. `tick` is the
// published tick it first shows in: the world tick after the step in which
// it happened (the tick the app publishes poses under), so an event and the
// state it caused carry the same number.
struct PresentationEvent {
    Tick tick = 0;
    EventKind kind{};
    std::uint64_t entity = 0;       // EntityPose::id of the source (0 = none)
    std::uint32_t source_kind = 0;  // EntityPose::kind of the source: which model, which sound
    Vec3 ecef{};                    // m
    Vec3 velocity{};                // m/s, ECEF axes
    double size = 0.0;              // m: characteristic size of the source or the effect
};

// Where the sim leaves events during a tick, to be drained once per tick by
// whoever publishes. It is a session-level buffer, not sim state: systems
// push into it through a pointer they are given (null = nobody listens, and
// nothing is recorded), the publisher drains it after the step, and a world
// load or restart clears it. It lives here, not in game/, so the engine
// publisher and any module can use it without depending on each other.
//
// It is bounded: a publisher that stops draining (a headless run) must not
// grow memory. Delivery is at most once, oldest lost, counted: beyond
// kMaxPending the oldest event is dropped and dropped() counts it (the app
// logs it).
class EventBuffer {
public:
    static constexpr std::size_t kMaxPending = 4096;

    void push(const PresentationEvent& e) {
        if (pending_.size() == kMaxPending) {
            pending_.erase(pending_.begin());
            ++dropped_;
        }
        pending_.push_back(e);
    }

    // Moves the events of ticks up to and including `published` into `out`
    // (appended), ordered by tick, then source entity, then kind: the order
    // does not depend on the order systems ran or entities are stored in, so
    // it is the same live, after a snapshot load and in a replay. Later
    // events (a launch spawned after the step, before the drain) stay for
    // the next drain.
    void drain(Tick published, std::vector<PresentationEvent>& out) {
        const auto first = out.size();
        auto keep = pending_.begin();
        for (const PresentationEvent& e : pending_) {
            if (e.tick <= published) {
                out.push_back(e);
            } else {
                *keep++ = e;
            }
        }
        pending_.erase(keep, pending_.end());
        // Stable: events with the same tick, entity and kind keep push order.
        std::stable_sort(out.begin() + static_cast<std::ptrdiff_t>(first), out.end(),
                         [](const PresentationEvent& a, const PresentationEvent& b) {
                             if (a.tick != b.tick) {
                                 return a.tick < b.tick;
                             }
                             if (a.entity != b.entity) {
                                 return a.entity < b.entity;
                             }
                             return a.kind < b.kind;
                         });
    }

    void clear() noexcept { pending_.clear(); }
    [[nodiscard]] std::size_t size() const noexcept { return pending_.size(); }
    [[nodiscard]] std::uint64_t dropped() const noexcept { return dropped_; }

private:
    std::vector<PresentationEvent> pending_;
    std::uint64_t dropped_ = 0;
};

// What one tick publishes.
template <typename P>
struct Published {
    std::vector<EntityPose> entities;  // sorted by id
    P player{};
    // After `player` so that {entities, player} still initialises both
    // (the app's warning level still wants the explicit `{}`).
    // Events of this tick only (see PresentationEvent), in drain order.
    // lerp carries no events. sample() returns the newest stored entry as
    // it is, events included: a consumer reading events from a sampled
    // state would replay them every frame, so events come from events_since
    // on the buffer, never from a sample.
    std::vector<PresentationEvent> events{};

    // Entities in both are blended; one only in b (just appeared) shows
    // where b has it; one only in a (just gone) is dropped. Both lists must be
    // sorted by id. The result has no events.
    static Published lerp(const Published& a, const Published& b, double t) {
        [[maybe_unused]] const auto by_id = [](const EntityPose& x, const EntityPose& y) {
            return x.id < y.id;
        };
        assert(std::is_sorted(a.entities.begin(), a.entities.end(), by_id));
        assert(std::is_sorted(b.entities.begin(), b.entities.end(), by_id));
        Published out;
        out.player = P::lerp(a.player, b.player, t);
        out.entities.reserve(b.entities.size());
        auto it = a.entities.begin();
        for (const EntityPose& e : b.entities) {
            it = std::lower_bound(it, a.entities.end(), e.id,
                                  [](const EntityPose& x, std::uint64_t id) { return x.id < id; });
            EntityPose p = e;
            if (it != a.entities.end() && it->id == e.id) {
                p.ecef = it->ecef + (e.ecef - it->ecef) * t;
                p.velocity = it->velocity + (e.velocity - it->velocity) * t;
                p.attitude = lerp_attitude(it->attitude, e.attitude, t);
                p.visual = VisualState::lerp(it->visual, e.visual, t);
            }
            out.entities.push_back(p);
        }
        return out;
    }
};

// The last few published ticks. T provides a static lerp(a, b, t).
template <typename T>
class PresentationBuffer {
public:
    // At the 400 Hz base rate: 160 ms, more than a VR frame's lead.
    static constexpr std::size_t kHistory = 64;

    // Publish the state after `tick`. A tick that does not follow the newest
    // one (a load, a jump back) clears the history first.
    void publish(Tick tick, T state) {
        if (!entries_.empty() && tick != newest_tick() + 1) {
            entries_.clear();
        }
        if (entries_.size() == kHistory) {
            entries_.erase(entries_.begin());
        }
        entries_.push_back({tick, std::move(state)});
    }

    // Start over from one state (after a load or a jump), so nothing
    // interpolates across it.
    void reset(Tick tick, T state) {
        entries_.clear();
        entries_.push_back({tick, std::move(state)});
    }

    [[nodiscard]] bool empty() const noexcept { return entries_.empty(); }
    [[nodiscard]] Tick newest_tick() const noexcept {
        return entries_.empty() ? 0 : entries_.back().tick;
    }
    [[nodiscard]] Tick oldest_tick() const noexcept {
        return entries_.empty() ? 0 : entries_.front().tick;
    }

    // The state at a fractional tick, clamped to the history (no extrapolation).
    [[nodiscard]] T sample(double tick) const {
        if (entries_.empty()) {
            return T{};
        }
        const double first = static_cast<double>(entries_.front().tick);
        const double pos = std::clamp(tick, first, static_cast<double>(entries_.back().tick));
        const double rel = pos - first;
        const auto i = std::min(static_cast<std::size_t>(rel), entries_.size() - 1);
        if (i + 1 >= entries_.size()) {
            return entries_.back().state;
        }
        return T::lerp(entries_[i].state, entries_[i + 1].state, rel - static_cast<double>(i));
    }

    // alpha in [0, 1]: 0 = the tick before the newest, 1 = the newest.
    [[nodiscard]] T interpolated(double alpha) const {
        return sample(static_cast<double>(newest_tick()) - 1.0 + alpha);
    }

    [[nodiscard]] const T& current() const noexcept { return entries_.back().state; }

    // The events of the ticks after `after`, up to the newest, oldest first:
    // each is returned for exactly one `after` window, so a consumer that
    // remembers the newest tick it handled sees every event once, whatever
    // its frame rate. Events older than the history are gone: see
    // events_lost. Only for T with an `events` list (Published).
    [[nodiscard]] std::vector<PresentationEvent> events_since(Tick after) const {
        std::vector<PresentationEvent> out;
        for (const Entry& e : entries_) {
            if (e.tick > after) {
                out.insert(out.end(), e.state.events.begin(), e.state.events.end());
            }
        }
        return out;
    }

    // True when events_since(after) cannot be complete: the history (kHistory
    // ticks) no longer reaches back to tick after + 1, so events of the
    // ticks in between were dropped (a long stall, a high time scale). A
    // consumer starting fresh (after = 0) sees true once the history has
    // moved past its first tick; it should treat the first call as a
    // baseline.
    [[nodiscard]] bool events_lost(Tick after) const noexcept {
        return !entries_.empty() && oldest_tick() > after + 1;
    }

private:
    struct Entry {
        Tick tick = 0;
        T state{};
    };
    std::vector<Entry> entries_;
};

// Smooths how far ahead of "now" the headset will show a frame, so the
// sampled sim time steps with the display (one period per frame) instead of
// with when the main loop happened to run. A jump of more than 20 ms (a
// stall, a runtime change) restarts it. A whole number of display periods
// is followed at once: smoothing a one-period step at 5% a frame would
// leave the sampled time behind for ~0.4 s, and the world would jump in
// whole ticks against a steady cockpit.
class LeadFilter {
public:
    double update(double lead_ns, double period_ns) noexcept {
        if (!primed_ || std::abs(lead_ns - value_) > 20e6) {
            value_ = lead_ns;
            primed_ = true;
            return value_;
        }
        if (period_ns > 0.0) {
            const double periods = std::round((lead_ns - value_) / period_ns);
            if (periods != 0.0 && std::abs(lead_ns - value_ - periods * period_ns) < 2e6) {
                value_ += periods * period_ns;
            }
        }
        value_ += (lead_ns - value_) * 0.05;
        return value_;
    }
    [[nodiscard]] double value() const noexcept { return value_; }

private:
    double value_ = 0.0;
    bool primed_ = false;
};

}  // namespace viper::sim
