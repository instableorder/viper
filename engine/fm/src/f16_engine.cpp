#include <viper/fm/atmosphere.hpp>
#include <viper/fm/f16_engine.hpp>

#include <algorithm>
#include <utility>

namespace viper::fm {
namespace {

constexpr double kDeckTop = 15240.0;  // highest altitude in Table VI, m

// Corrected cycle-model table in the given air, times a deck ratio.
double full_power(const Table2& corrected, const Table2& ratio, double mach, double altitude,
                  const Air& air) noexcept {
    const double theta = air.temperature / kSeaLevelTemperature;
    const double delta = air.pressure / kSeaLevelPressure;
    return corrected(mach, theta) * delta * ratio(mach, altitude);
}

}  // namespace

F16EngineData::F16EngineData(const std::filesystem::path& data_fm) {
    const auto tp = data_fm / "tp1538";
    idle = load_table2(tp / "thrust_idle.csv");
    gearing = load_table1(tp / "engine_throttle_gearing.csv");
    inv_tau = load_table1(tp / "engine_inv_tau.csv");
    const auto est = data_fm / "estimated";
    mil = load_table2(est / "f110_thrust_mil.csv");
    max = load_table2(est / "f110_thrust_max.csv");
    fuel_mil = load_table2(est / "f110_fuel_mil.csv");
    fuel_max = load_table2(est / "f110_fuel_max.csv");
    ratio_mil = load_table2(est / "f110_deck_ratio_mil.csv");
    ratio_max = load_table2(est / "f110_deck_ratio_max.csv");
    const auto c = load_constants(est / "f110_engine.csv");
    idle_ff = constant(c, "idle_fuel_flow");
    angular_momentum = constant(c, "angular_momentum");
}

double F16EngineData::thrust_mil(double mach, double altitude, const Air& air) const noexcept {
    return full_power(mil, ratio_mil, mach, altitude, air);
}
double F16EngineData::thrust_max(double mach, double altitude, const Air& air) const noexcept {
    return full_power(max, ratio_max, mach, altitude, air);
}
double F16EngineData::fuel_flow_mil(double mach, double altitude, const Air& air) const noexcept {
    return full_power(fuel_mil, ratio_mil, mach, altitude, air);
}
double F16EngineData::fuel_flow_max(double mach, double altitude, const Air& air) const noexcept {
    return full_power(fuel_max, ratio_max, mach, altitude, air);
}

F16Engine::F16Engine(const std::filesystem::path& data_fm)
    : F16Engine(std::make_shared<const F16EngineData>(data_fm)) {}

F16Engine::F16Engine(std::shared_ptr<const F16EngineData> data) : d_(std::move(data)) {}

void F16Engine::reset(double throttle) {
    p3_ = d_->gearing(100.0 * std::clamp(throttle, 0.0, 1.0));
}

void F16Engine::step(double throttle, double dt) noexcept {
    // Figure 66(a): logic for the commanded power P2 and the time constant.
    const double p1 = d_->gearing(100.0 * std::clamp(throttle, 0.0, 1.0));
    double p2 = 0.0;
    double inv_tau = 5.0;
    if (p1 >= 50.0) {
        if (p3_ >= 50.0) {
            p2 = p1;
            inv_tau = 5.0;
        } else {
            p2 = 60.0;
            inv_tau = d_->inv_tau(p2 - p3_);
        }
    } else {
        if (p3_ >= 50.0) {
            p2 = 40.0;
            inv_tau = 5.0;
        } else {
            p2 = p1;
            inv_tau = d_->inv_tau(p2 - p3_);
        }
    }
    p3_ = std::clamp(p3_ + dt * inv_tau * (p2 - p3_), 0.0, 100.0);
}

double F16Engine::idle_thrust(double mach, double alt) const noexcept {
    // Table VI spans M0.2-1.0 and 0-15 240 m. Below M0.2 the deck is
    // extrapolated linearly in Mach (the take-off roll); above M1.0 the M1.0
    // value holds; above the top altitude it scales with density.
    const Table2& t = d_->idle;
    const double h = std::clamp(alt, 0.0, kDeckTop);
    double v = 0.0;
    if (mach < t.a.front()) {
        const double v0 = t(t.a[0], h);
        const double v1 = t(t.a[1], h);
        v = v0 + (mach - t.a[0]) / (t.a[1] - t.a[0]) * (v1 - v0);
    } else {
        v = t(std::min(mach, t.a.back()), h);
    }
    if (alt > kDeckTop) {
        v *= isa(alt).density / isa(kDeckTop).density;
    }
    return v;
}

double F16Engine::thrust(double mach, double alt, const Air& air) const noexcept {
    const double t_idle = idle_thrust(mach, alt);
    const double t_mil = d_->thrust_mil(mach, alt, air);
    if (p3_ < 50.0) {
        return t_idle + (t_mil - t_idle) * (p3_ / 50.0);
    }
    const double t_max = d_->thrust_max(mach, alt, air);
    return t_mil + (t_max - t_mil) * ((p3_ - 50.0) / 50.0);
}

double F16Engine::fuel_flow(double mach, double alt, const Air& air) const noexcept {
    const double ff_mil = std::max(d_->idle_ff, d_->fuel_flow_mil(mach, alt, air));
    if (p3_ < 50.0) {
        return d_->idle_ff + (ff_mil - d_->idle_ff) * (p3_ / 50.0);
    }
    const double ff_max = d_->fuel_flow_max(mach, alt, air);
    return ff_mil + (ff_max - ff_mil) * ((p3_ - 50.0) / 50.0);
}

}  // namespace viper::fm
