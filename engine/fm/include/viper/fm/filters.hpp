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

// Integrated servoactuator of the digital flight control system (General
// Dynamics drawing 16DFCS5007 in Kassan 1987, data/fm/kassan1987):
//   p1 p2 wn^2 / ((s + p1)(s + p2)(s^2 + 2 zeta wn s + wn^2))
// behind a software rate limit on the command. The drawing gives one linear
// transfer function and one rate limit per surface; here the rate and
// travel limits act on the slowest stage (the main ram, pole p1) and the
// fast stages run ahead of it. With `full` off only the ram is left, which
// is the first-order actuator of NASA TP-1538.
struct Servo {
    Tf1 fast1;
    Tf2 fast2;
    Actuator ram;
    double software_rate = 0.0;  // units/s on the command; 0 = none
    bool full = true;
    double cmd = 0.0;  // command behind the software rate limit

    void reset(double pos) noexcept {
        cmd = pos;
        fast1.reset(pos);
        fast2.reset(pos);
        ram.pos = pos;
    }
    double step(double c, double dt) noexcept {
        if (!full) {
            reset_fast(c);
            return ram.step(c, dt);
        }
        const double d = software_rate * dt;
        cmd = software_rate > 0.0 ? cmd + std::clamp(c - cmd, -d, d) : c;
        return ram.step(fast2.step(fast1.step(cmd)), dt);
    }
    [[nodiscard]] double pos() const noexcept { return ram.pos; }

    template <typename Self, typename V>
    static void visit_state(Self& self, std::string_view name, std::string_view fast1_name,
                            std::string_view fast2_name, V&& v) {
        v(name, "cmd", self.cmd);
        v(name, "pos", self.ram.pos);
        Tf1::visit_state(self.fast1, fast1_name, v);
        Tf2::visit_state(self.fast2, fast2_name, v);
    }

private:
    void reset_fast(double c) noexcept {
        cmd = c;
        fast1.reset(c);
        fast2.reset(c);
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
