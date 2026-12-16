#include <viper/fm/atmosphere.hpp>
#include <viper/fm/f16_engine.hpp>

#include <algorithm>

namespace viper::fm {
namespace {

constexpr double kTsfcUnit = 1.0 / (3600.0 * kG0);  // (lb/h)/lbf -> kg/(N s)
constexpr double kDeckTop = 15240.0;                // highest altitude in Table VI, m

}  // namespace

F16Engine::F16Engine(const std::filesystem::path& data_fm) {
    const auto tp = data_fm / "tp1538";
    idle_ = load_table2(tp / "thrust_idle.csv");
    mil_ = load_table2(tp / "thrust_mil.csv");
    max_ = load_table2(tp / "thrust_max.csv");
    gearing_ = load_table1(tp / "engine_throttle_gearing.csv");
    inv_tau_ = load_table1(tp / "engine_inv_tau.csv");
    const auto c = load_constants(data_fm / "estimated" / "f110_engine.csv");
    scale_mil_ = constant(c, "thrust_scale_mil");
    scale_max_ = constant(c, "thrust_scale_max");
    tsfc_mil_ = constant(c, "tsfc_mil") * kTsfcUnit;
    tsfc_max_ = constant(c, "tsfc_max") * kTsfcUnit;
    idle_ff_ = constant(c, "idle_fuel_flow");
    slope_mil_ = constant(c, "thrust_mach_slope_mil");
    slope_max_ = constant(c, "thrust_mach_slope_max");
    h_ = constant(c, "angular_momentum");
}

void F16Engine::reset(double throttle) {
    p3_ = gearing_(100.0 * std::clamp(throttle, 0.0, 1.0));
}

void F16Engine::step(double throttle, double dt) noexcept {
    // Figure 66(a): logic for the commanded power P2 and the time constant.
    const double p1 = gearing_(100.0 * std::clamp(throttle, 0.0, 1.0));
    double p2 = 0.0;
    double inv_tau = 5.0;
    if (p1 >= 50.0) {
        if (p3_ >= 50.0) {
            p2 = p1;
            inv_tau = 5.0;
        } else {
            p2 = 60.0;
            inv_tau = inv_tau_(p2 - p3_);
        }
    } else {
        if (p3_ >= 50.0) {
            p2 = 40.0;
            inv_tau = 5.0;
        } else {
            p2 = p1;
            inv_tau = inv_tau_(p2 - p3_);
        }
    }
    p3_ = std::clamp(p3_ + dt * inv_tau * (p2 - p3_), 0.0, 100.0);
}

double F16Engine::level(const Table2& t, double mach, double alt,
                        double mach_slope) const noexcept {
    // Table VI spans M0.2-1.0 and 0-15 240 m. Below M0.2 the deck is
    // extrapolated linearly in Mach (the take-off roll); above M1.0 it grows
    // by the estimated ram slope; above the top altitude it scales with density.
    const double h = std::clamp(alt, 0.0, kDeckTop);
    double v = 0.0;
    if (mach < t.a.front()) {
        const double v0 = t(t.a[0], h);
        const double v1 = t(t.a[1], h);
        v = v0 + (mach - t.a[0]) / (t.a[1] - t.a[0]) * (v1 - v0);
    } else if (mach > t.a.back()) {
        const double v1 = t(t.a.back(), h);
        v = v1 * (1.0 + mach_slope * (mach - t.a.back()));
    } else {
        v = t(mach, h);
    }
    if (alt > kDeckTop) {
        v *= isa(alt).density / isa(kDeckTop).density;
    }
    return v;
}

double F16Engine::thrust(double mach, double alt) const noexcept {
    const double t_idle = level(idle_, mach, alt, 0.0);
    const double t_mil = scale_mil_ * level(mil_, mach, alt, slope_mil_);
    if (p3_ < 50.0) {
        return t_idle + (t_mil - t_idle) * (p3_ / 50.0);
    }
    const double t_max = scale_max_ * level(max_, mach, alt, slope_max_);
    return t_mil + (t_max - t_mil) * ((p3_ - 50.0) / 50.0);
}

double F16Engine::fuel_flow(double mach, double alt) const noexcept {
    const double t_mil = scale_mil_ * level(mil_, mach, alt, slope_mil_);
    const double ff_mil = std::max(idle_ff_, tsfc_mil_ * t_mil);
    if (p3_ < 50.0) {
        return idle_ff_ + (ff_mil - idle_ff_) * (p3_ / 50.0);
    }
    const double t_max = scale_max_ * level(max_, mach, alt, slope_max_);
    const double ff_max = tsfc_max_ * t_max;
    return ff_mil + (ff_max - ff_mil) * ((p3_ - 50.0) / 50.0);
}

}  // namespace viper::fm
