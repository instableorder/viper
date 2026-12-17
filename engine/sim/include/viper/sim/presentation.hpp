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
#pragma once

#include <viper/sim/tick.hpp>
#include <viper/sim/vec.hpp>

#include <algorithm>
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

// One object the renderer, sound or a display may show.
struct EntityPose {
    std::uint64_t id = 0;    // stable while the entity lives (sorted on this)
    std::uint32_t kind = 0;  // game-defined: which model, which sound
    Vec3 ecef{};             // m
    Vec3 velocity{};         // m/s, ECEF axes
    Quat attitude{};         // body -> ECEF
};

// What one tick publishes.
template <typename P>
struct Published {
    std::vector<EntityPose> entities;  // sorted by id
    P player{};

    // Entities in both are blended; one only in b (just appeared) shows
    // where b has it; one only in a (just gone) is dropped.
    static Published lerp(const Published& a, const Published& b, double t) {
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
// stall, a runtime change) restarts it.
class LeadFilter {
public:
    double update(double lead_ns) noexcept {
        if (!primed_ || std::abs(lead_ns - value_) > 20e6) {
            value_ = lead_ns;
            primed_ = true;
        } else {
            value_ += (lead_ns - value_) * 0.05;
        }
        return value_;
    }
    [[nodiscard]] double value() const noexcept { return value_; }

private:
    double value_ = 0.0;
    bool primed_ = false;
};

}  // namespace viper::sim
