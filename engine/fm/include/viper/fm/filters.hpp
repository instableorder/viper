// Discrete filters for the flight control system, run at the fixed sim
// step. Transfer functions are discretized with the bilinear (Tustin)
// transform, so only +, -, * and / are needed (DR-02).
#pragma once

#include <algorithm>
#include <string_view>

namespace viper::fm {

// H(s) = (b1 s + b0) / (s + a0)
class Tf1 {
public:
    Tf1() = default;
    Tf1(double b1, double b0, double a0, double dt) noexcept {
        const double k = 2.0 / dt;
        const double d = k + a0;
        n0_ = (b1 * k + b0) / d;
        n1_ = (b0 - b1 * k) / d;
        d1_ = (a0 - k) / d;
    }
    static Tf1 lag(double a, double dt) noexcept { return {0.0, a, a, dt}; }  // a/(s+a)
    double step(double x) noexcept {
        const double y = n0_ * x + n1_ * x1_ - d1_ * y1_;
        x1_ = x;
        y1_ = y;
        return y;
    }
    // Start in steady state for a constant input.
    void reset(double x) noexcept {
        x1_ = x;
        const double dc = (n0_ + n1_) / (1.0 + d1_);
        y1_ = dc * x;
    }
    [[nodiscard]] double output() const noexcept { return y1_; }

    // The filter memory (not the coefficients), for FM state snapshots:
    // v(group, name, value), with the filter's own name as the group.
    template <typename Self, typename V>
    static void visit_state(Self& self, std::string_view name, V&& v) {
        v(name, "x1", self.x1_);
        v(name, "y1", self.y1_);
    }

private:
    double n0_ = 1.0, n1_ = 0.0, d1_ = 0.0;
    double x1_ = 0.0, y1_ = 0.0;
};

// H(s) = (b2 s^2 + b1 s + b0) / (s^2 + a1 s + a0)
class Tf2 {
public:
    Tf2() = default;
    Tf2(double b2, double b1, double b0, double a1, double a0, double dt) noexcept {
        const double k = 2.0 / dt;
        const double k2 = k * k;
        const double d = k2 + a1 * k + a0;
        n0_ = (b2 * k2 + b1 * k + b0) / d;
        n1_ = (2.0 * b0 - 2.0 * b2 * k2) / d;
        n2_ = (b2 * k2 - b1 * k + b0) / d;
        d1_ = (2.0 * a0 - 2.0 * k2) / d;
        d2_ = (k2 - a1 * k + a0) / d;
    }
    double step(double x) noexcept {
        const double y = n0_ * x + n1_ * x1_ + n2_ * x2_ - d1_ * y1_ - d2_ * y2_;
        x2_ = x1_;
        x1_ = x;
        y2_ = y1_;
        y1_ = y;
        return y;
    }
    void reset(double x) noexcept {
        x1_ = x2_ = x;
        const double dc = (n0_ + n1_ + n2_) / (1.0 + d1_ + d2_);
        y1_ = y2_ = dc * x;
    }

    template <typename Self, typename V>
    static void visit_state(Self& self, std::string_view name, V&& v) {
        v(name, "x1", self.x1_);
        v(name, "x2", self.x2_);
        v(name, "y1", self.y1_);
        v(name, "y2", self.y2_);
    }

private:
    double n0_ = 1.0, n1_ = 0.0, n2_ = 0.0, d1_ = 0.0, d2_ = 0.0;
    double x1_ = 0.0, x2_ = 0.0, y1_ = 0.0, y2_ = 0.0;
};

// First-order actuator with rate and position limits:
// d/dt pos = clamp(bandwidth (cmd - pos), -rate, rate), |pos| <= limit.
struct Actuator {
    double bandwidth = 20.2;  // 1/s
    double rate = 60.0;       // units/s
    double lo = -25.0;
    double hi = 25.0;
    double pos = 0.0;

    double step(double cmd, double dt) noexcept {
        const double v = std::clamp(bandwidth * (cmd - pos), -rate, rate);
        pos = std::clamp(pos + v * dt, lo, hi);
        return pos;
    }
};

[[nodiscard]] inline double dead_zone(double x, double half_width) noexcept {
    if (x > half_width) {
        return x - half_width;
    }
    if (x < -half_width) {
        return x + half_width;
    }
    return 0.0;
}

}  // namespace viper::fm
