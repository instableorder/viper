// F110-GE-129 class engine for the Block 50 (estimated, DR-07, DR-44).
//
// Thrust dynamics follow the TP-1538 powerplant model (appendix B and
// figure 66): throttle gearing to commanded power P1, a first-order power
// lag P3 whose time constant depends on the power error, military at
// P3 = 50 and maximum afterburner at 100.
//
// Military and maximum thrust and fuel flow come from the cycle model in
// tools/fm_engine (DR-44), stored in corrected form: tables against Mach
// number (0-2.5, with the normal-shock loss of the fixed inlet) and air
// temperature ratio theta = T / 288.15 K at sea level pressure, multiplied
// here by the air pressure ratio. So thrust follows the actual air
// temperature and pressure (hot day, cold day, any altitude). Thrust and
// fuel flow are then multiplied by the ratio of the NASA TP-1538 deck to the
// same model with F100 values (f110_deck_ratio_*.csv, by Mach number and
// altitude, held at the nearest edge outside the deck). Idle thrust is the
// TP-1538 Table VI idle deck.
#pragma once

#include <viper/fm/atmosphere.hpp>
#include <viper/fm/table.hpp>

#include <filesystem>
#include <memory>

namespace viper::fm {

// Thrust deck and engine constants: read once from data/fm and shared,
// read-only, by every engine of the type.
struct F16EngineData {
    explicit F16EngineData(const std::filesystem::path& data_fm);

    Table2 idle;                  // TP-1538 Table VI, N
    Table2 mil, max;              // cycle model (mach, theta), N at sea level pressure
    Table2 fuel_mil, fuel_max;    // cycle model (mach, theta), kg/s at sea level pressure
    Table2 ratio_mil, ratio_max;  // NASA deck / F100 model (mach, altitude m)

    // Full-power values in the given air: the corrected table times the
    // pressure ratio times the deck ratio at that Mach number and altitude.
    [[nodiscard]] double thrust_mil(double mach, double altitude, const Air& air) const noexcept;
    [[nodiscard]] double thrust_max(double mach, double altitude, const Air& air) const noexcept;
    [[nodiscard]] double fuel_flow_mil(double mach, double altitude, const Air& air) const noexcept;
    [[nodiscard]] double fuel_flow_max(double mach, double altitude, const Air& air) const noexcept;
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

    [[nodiscard]] double power() const noexcept { return p3_; }  // percent, 0..100
    // altitude: geometric height above mean sea level, m; air: the air there
    // (its temperature and pressure set the engine's operating point).
    [[nodiscard]] double thrust(double mach, double altitude, const Air& air) const noexcept;  // N
    [[nodiscard]] double fuel_flow(double mach, double altitude,
                                   const Air& air) const noexcept;  // kg/s
    // The same in the standard atmosphere.
    [[nodiscard]] double thrust(double mach, double altitude) const noexcept {
        return thrust(mach, altitude, isa(altitude));
    }
    [[nodiscard]] double fuel_flow(double mach, double altitude) const noexcept {
        return fuel_flow(mach, altitude, isa(altitude));
    }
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
