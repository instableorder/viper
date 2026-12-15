// A small stand-in world for the M1 determinism check.
//
// It exercises what the real sim will do (all four rate groups, per-consumer
// PCG streams, commands stamped with ticks, coupled integration with many
// multiply-adds) using only +, -, *, / and sqrt, which IEEE 754 defines
// exactly. M2 replaces it with the real engine skeleton running headless.
//
// Two compile-time switches exist only to prove the check catches drift:
//   VIPER_DET_PERTURB_ORDER  sums the forces in a different order.
// The other drift variant (FP contraction allowed) is made with compiler
// flags in tests/CMakeLists.txt, not in this file.
#pragma once

#include <viper/core/fp_guard.hpp>
#include <viper/core/hash.hpp>
#include <viper/core/pcg.hpp>
#include <viper/sim/tick.hpp>

#include <cmath>
#include <cstdint>
#include <vector>

namespace viper::det {

struct Body {
    double px = 0.0, py = 0.0, pz = 0.0;
    double vx = 0.0, vy = 0.0, vz = 0.0;
    double ax = 0.0, ay = 0.0, az = 0.0;  // anchor the body is pulled towards
    double mass = 1.0;
};

struct Controls {
    double throttle = 0.0;  // 0..1
    double pitch = 0.0;     // -1..1
    double roll = 0.0;      // -1..1
};

enum class CommandKind : std::uint8_t { Throttle, Pitch, Roll };

struct Command {
    sim::Tick tick = 0;
    CommandKind kind = CommandKind::Throttle;
    std::int32_t milli = 0;  // value in thousandths, so the file holds integers only
};

class World {
public:
    static constexpr std::size_t kBodies = 64;

    explicit World(std::uint64_t seed) : seed_(seed) {
        core::Pcg32 init{seed, 0x5eedU};
        bodies_.resize(kBodies);
        for (std::size_t i = 0; i < kBodies; ++i) {
            Body& b = bodies_[i];
            b.px = static_cast<double>(init.next_below(20001U)) * 0.1 - 1000.0;
            b.py = static_cast<double>(init.next_below(20001U)) * 0.1 - 1000.0;
            b.pz = static_cast<double>(init.next_below(5001U)) * 0.1 + 100.0;
            b.ax = b.px;
            b.ay = b.py;
            b.az = b.pz;
            b.mass = 1.0 + static_cast<double>(init.next_below(1000U)) * 0.01;
            ai_.emplace_back(seed, 0xa1000000ULL + i);  // one stream per consumer
        }
    }

    void apply(const Command& c) {
        const double v = static_cast<double>(c.milli) / 1000.0;
        switch (c.kind) {
            case CommandKind::Throttle: controls_.throttle = v; break;
            case CommandKind::Pitch: controls_.pitch = v; break;
            case CommandKind::Roll: controls_.roll = v; break;
        }
    }

    // Run every group that is due at the current tick, then advance it.
    void step() {
        for (sim::RateGroup g : sim::kGroupOrder) {
            if (!sim::is_due(tick_, g)) {
                continue;
            }
            switch (g) {
                case sim::RateGroup::Campaign: campaign(); break;
                case sim::RateGroup::Tactical: tactical(); break;
                case sim::RateGroup::Systems: systems(); break;
                case sim::RateGroup::Physics: physics(); break;
            }
        }
        ++tick_;
    }

    [[nodiscard]] sim::Tick tick() const noexcept { return tick_; }

    [[nodiscard]] std::uint64_t hash() const noexcept {
        core::StateHasher h;
        h.add(tick_);
        h.add(seed_);
        for (const Body& b : bodies_) {
            h.add(b.px);
            h.add(b.py);
            h.add(b.pz);
            h.add(b.vx);
            h.add(b.vy);
            h.add(b.vz);
            h.add(b.ax);
            h.add(b.ay);
            h.add(b.az);
            h.add(b.mass);
        }
        h.add(controls_.throttle);
        h.add(controls_.pitch);
        h.add(controls_.roll);
        h.add(engine_);
        for (const core::Pcg32& r : ai_) {
            h.add(r.state());
        }
        h.add(ledger_);
        return h.value();
    }

private:
    // 400 Hz: coupled spring-damper bodies plus a thrusting "player" body 0,
    // semi-implicit Euler with dt = 2.5 ms.
    void physics() {
        constexpr double dt = sim::kTickSeconds;
        constexpr double k_anchor = 0.8;
        constexpr double k_link = 0.35;
        constexpr double damping = 0.12;
        for (std::size_t i = 0; i < bodies_.size(); ++i) {
            Body& b = bodies_[i];
            const Body& n = bodies_[(i + 1) % bodies_.size()];
            const double dx = n.px - b.px;
            const double dy = n.py - b.py;
            const double dz = n.pz - b.pz;
            const double dist = std::sqrt(dx * dx + dy * dy + dz * dz) + 1.0;
            const double link = k_link * (dist - 50.0) / dist;

            const double anchor_x = k_anchor * (b.ax - b.px);
            const double anchor_y = k_anchor * (b.ay - b.py);
            const double anchor_z = k_anchor * (b.az - b.pz);
            const double link_x = link * dx;
            const double link_y = link * dy;
            const double link_z = link * dz;
            const double damp_x = -damping * b.vx;
            const double damp_y = -damping * b.vy;
            const double damp_z = -damping * b.vz;
#if defined(VIPER_DET_PERTURB_ORDER)
            // Same terms, different association: (a + b) + c versus a + (b + c).
            double fx = anchor_x + (link_x + damp_x);
            double fy = anchor_y + (link_y + damp_y);
            double fz = anchor_z + (link_z + damp_z);
#else
            double fx = (anchor_x + link_x) + damp_x;
            double fy = (anchor_y + link_y) + damp_y;
            double fz = (anchor_z + link_z) + damp_z;
#endif
            if (i == 0) {
                // Thrust along a direction built from pitch and roll without trig.
                const double ux = 1.0;
                const double uy = controls_.roll;
                const double uz = controls_.pitch;
                const double inv = 1.0 / std::sqrt(ux * ux + uy * uy + uz * uz);
                const double thrust = 40.0 * engine_;
                fx += thrust * ux * inv;
                fy += thrust * uy * inv;
                fz += thrust * uz * inv;
            }
            const double inv_m = 1.0 / b.mass;
            b.vx += fx * inv_m * dt;
            b.vy += fy * inv_m * dt;
            b.vz += fz * inv_m * dt;
            b.px += b.vx * dt;
            b.py += b.vy * dt;
            b.pz += b.vz * dt;
        }
    }

    // 100 Hz: first-order engine spool towards the throttle command.
    void systems() { engine_ += (controls_.throttle - engine_) * 0.05; }

    // 10 Hz: each AI body draws from its own stream and nudges its anchor.
    void tactical() {
        for (std::size_t i = 1; i < bodies_.size(); ++i) {
            core::Pcg32& r = ai_[i];
            Body& b = bodies_[i];
            b.ax += (static_cast<double>(r.next_below(2001U)) - 1000.0) * 0.01;
            b.ay += (static_cast<double>(r.next_below(2001U)) - 1000.0) * 0.01;
            b.az += (static_cast<double>(r.next_below(201U)) - 100.0) * 0.01;
        }
    }

    // 1 Hz: an integer ledger fed from float state (conversion is exact
    // truncation, so it is deterministic too).
    void campaign() {
        const Body& p = bodies_[0];
        const auto x = static_cast<std::int64_t>(p.px * 1000.0);
        const auto z = static_cast<std::int64_t>(p.pz * 1000.0);
        ledger_ = ledger_ * 31U + static_cast<std::uint64_t>(x) + static_cast<std::uint64_t>(z);
    }

    std::uint64_t seed_;
    sim::Tick tick_ = 0;
    std::vector<Body> bodies_;
    std::vector<core::Pcg32> ai_;
    Controls controls_;
    double engine_ = 0.0;
    std::uint64_t ledger_ = 0;  // unsigned: wraps by definition
};

}  // namespace viper::det
