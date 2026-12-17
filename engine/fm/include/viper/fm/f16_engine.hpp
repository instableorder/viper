// F110-GE-129 class engine for the Block 50 (estimated, DR-07, DR-44).
//
// Thrust dynamics follow the TP-1538 powerplant model (appendix B and
// figure 66): throttle gearing to commanded power P1, a first-order power
// lag P3 whose time constant depends on the power error, military at
// P3 = 50 and maximum afterburner at 100.
//
// Military and maximum thrust and fuel flow come from tables computed
// offline by the cycle model in tools/fm_engine (data/fm/estimated/
// f110_thrust_*.csv, f110_fuel_*.csv): Mach 0-2.5, sea level to 19 812 m,
// with the normal-shock loss of the fixed inlet. Beyond the Mach range the
// edge value holds; above the top altitude thrust and fuel flow scale with
// air pressure. Idle thrust is the TP-1538 Table VI idle deck.
#pragma once

#include <viper/fm/table.hpp>

#include <filesystem>
#include <memory>

namespace viper::fm {

// Thrust deck and engine constants: read once from data/fm and shared,
// read-only, by every engine of the type.
struct F16EngineData {
    explicit F16EngineData(const std::filesystem::path& data_fm);

    Table2 idle;                // TP-1538 Table VI, N
    Table2 mil, max;            // cycle model, N
    Table2 fuel_mil, fuel_max;  // cycle model, kg/s
    Table1 gearing, inv_tau;
    double idle_ff = 0.0;
    double angular_momentum = 0.0;  // kg m^2/s about body x
};

class F16Engine {
public:
    // Loads its own copy of the data (tests, tools).
    explicit F16Engine(const std::filesystem::path& data_fm);
    explicit F16Engine(std::shared_ptr<const F16EngineData> data);

    // throttle 0 (idle) .. 1 (full afterburner); 0.77 is military (fig. 66(b)).
    void reset(double throttle);
    void step(double throttle, double dt) noexcept;

    [[nodiscard]] double power() const noexcept { return p3_; }                   // percent, 0..100
    [[nodiscard]] double thrust(double mach, double altitude) const noexcept;     // N
    [[nodiscard]] double fuel_flow(double mach, double altitude) const noexcept;  // kg/s
    // kg m^2/s about body x
    [[nodiscard]] double angular_momentum() const noexcept { return d_->angular_momentum; }
    [[nodiscard]] bool afterburner() const noexcept { return p3_ > 50.0; }

    static constexpr double kMilitaryThrottle = 0.77;

    // Dynamic state, for FM state snapshots.
    template <typename Self, typename V>
    static void visit_state(Self& self, V&& v) {
        v("engine", "power", self.p3_);
    }

private:
    [[nodiscard]] double idle_thrust(double mach, double alt) const noexcept;

    std::shared_ptr<const F16EngineData> d_;
    double p3_ = 0.0;
};

}  // namespace viper::fm
