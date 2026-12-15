// F110-GE-129 class engine for the Block 50 (estimated, DR-07).
//
// Thrust dynamics follow the TP-1538 powerplant model (appendix B and
// figure 66): throttle gearing to commanded power P1, a first-order power
// lag P3 whose time constant depends on the power error, military at
// P3 = 50 and maximum afterburner at 100. The thrust levels are the
// TP-1538 Table VI idle/military/maximum deck, military and maximum each
// scaled by the ratio of the published F110-GE-129 and F100 ratings
// (data/fm/estimated/f110_engine.csv), with an estimated supersonic
// extension above M1.0 and density scaling above 15 240 m.
#pragma once

#include <viper/fm/table.hpp>

#include <filesystem>

namespace viper::fm {

class F16Engine {
public:
    explicit F16Engine(const std::filesystem::path& data_fm);

    // throttle 0 (idle) .. 1 (full afterburner); 0.77 is military (fig. 66(b)).
    void reset(double throttle);
    void step(double throttle, double dt) noexcept;

    [[nodiscard]] double power() const noexcept { return p3_; }                   // percent, 0..100
    [[nodiscard]] double thrust(double mach, double altitude) const noexcept;     // N
    [[nodiscard]] double fuel_flow(double mach, double altitude) const noexcept;  // kg/s
    [[nodiscard]] double angular_momentum() const noexcept { return h_; }  // kg m^2/s about body x
    [[nodiscard]] bool afterburner() const noexcept { return p3_ > 50.0; }

    static constexpr double kMilitaryThrottle = 0.77;

    // Dynamic state, for FM state snapshots (h_ is a constant).
    template <typename Self, typename V>
    static void visit_state(Self& self, V&& v) {
        v(self.p3_);
    }

private:
    [[nodiscard]] double level(const Table2& t, double mach, double alt,
                               double mach_slope) const noexcept;

    Table2 idle_, mil_, max_;
    Table1 gearing_, inv_tau_;
    double scale_mil_ = 1.0;
    double scale_max_ = 1.0;
    double tsfc_mil_ = 0.0;  // kg/(N s)
    double tsfc_max_ = 0.0;
    double idle_ff_ = 0.0;
    double slope_mil_ = 0.0;
    double slope_max_ = 0.0;
    double h_ = 0.0;
    double p3_ = 0.0;
};

}  // namespace viper::fm
