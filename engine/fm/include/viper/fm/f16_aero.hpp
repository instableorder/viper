// F-16 aerodynamic model: the total-coefficient build-up of NASA TP-1538,
// appendix B (printed pages 37-40), on the Table III data in
// data/fm/tp1538/, plus Mach effects above M0.6 from data/fm/estimated/:
// lift ratio, zero-lift angle, aerodynamic centre and drag derived from
// public wind tunnel curves (DR-45, tools/fm_tables/mach_tables.py and
// tests/fm/fm_tunnel_report.cpp).
//
// Body axes: x forward, y right, z down. Angles in degrees as in the report:
// alpha, beta, dh (stabilator, + trailing edge down), da (aileron, + left
// roll), dr (rudder, + left yaw), dlef (+ leading edge down), dsb.
// Rates p, q, r in rad/s. Coefficients are TP-1538 body-axis CX, CY, CZ and
// Cl, Cm, Cn about the actual CG.
#pragma once

#include <viper/fm/table.hpp>

#include <array>
#include <filesystem>

namespace viper::fm {

struct AeroInput {
    double alpha_deg = 0.0;
    double beta_deg = 0.0;
    double airspeed = 100.0;  // m/s, true
    double mach = 0.3;
    double p = 0.0;
    double q = 0.0;
    double r = 0.0;
    double dh_deg = 0.0;
    double da_deg = 0.0;
    double dr_deg = 0.0;
    double dlef_deg = 0.0;
    double dsb_deg = 0.0;
    double dtef_deg = 0.0;   // trailing-edge flaps, + down (estimated increments, tef.csv)
    double xcg = 0.35;       // CG, fraction of the mean aerodynamic chord
    double gear_down = 0.0;  // 0 retracted .. 1 extended
};

struct AeroCoefficients {
    double cx = 0.0;
    double cy = 0.0;
    double cz = 0.0;
    double cl = 0.0;
    double cm = 0.0;
    double cn = 0.0;
};

struct F16Geometry {
    double wing_area = 27.87;  // m^2, overwritten from Table I on load
    double span = 9.144;
    double mac = 3.45;
    double xcg_ref = 0.35;
};

class F16Aero {
public:
    // data_fm: the data/fm directory.
    explicit F16Aero(const std::filesystem::path& data_fm);

    [[nodiscard]] AeroCoefficients evaluate(const AeroInput& in) const noexcept;
    [[nodiscard]] const F16Geometry& geometry() const noexcept { return geom_; }
    // The Mach part of the axial force that evaluate() adds: zero-lift drag
    // change and drag due to lift (mach_cx0.csv, mach_cdi.csv). Public so
    // that the tunnel report can fit and check those two tables.
    [[nodiscard]] double mach_drag_cx(double mach, double cz) const noexcept {
        return mach_cx0_(mach) - mach_cdi_(mach) * cz * cz;
    }

private:
    // Tables with a stabilator dimension: interpolated between break points.
    struct ByDh {
        std::vector<double> dh;
        std::vector<Table2> t;
        [[nodiscard]] double operator()(double a, double b, double at_dh) const noexcept;
        [[nodiscard]] double at_zero(double a, double b) const noexcept;
    };
    struct ByDh1 {
        std::vector<double> dh;
        std::vector<Table1> t;
        [[nodiscard]] double operator()(double a, double at_dh) const noexcept;
    };

    F16Geometry geom_;
    ByDh cx_, cz_, cm_, cn_, cl_;
    Table2 cx_lef_, cz_lef_, cm_lef_;
    Table2 cy_, cy_lef_, cy_da20_, cy_da20_lef_, cy_dr30_;
    Table2 cn_lef_, cn_da20_, cn_da20_lef_, cn_dr30_;
    Table2 cl_lef_, cl_da20_, cl_da20_lef_, cl_dr30_;
    Table1 cx_sb_, cz_sb_, cm_sb_;
    Table1 cxq_, cxq_lef_, czq_, czq_lef_, cmq_, cmq_lef_;
    Table1 cyr_, cyr_lef_, cyp_, cyp_lef_;
    Table1 cnr_, cnr_lef_, cnp_, cnp_lef_;
    Table1 clr_, clr_lef_, clp_, clp_lef_;
    Table1 cm_delta_, eta_dh_, cn_dbeta_, cl_dbeta_;
    ByDh1 cm_ds_;
    Table2 mach_lift_;  // (alpha, Mach)
    Table1 mach_alpha0_, mach_cx0_, mach_xac_, mach_cdi_;
    double gear_dcx_ = 0.0;
    // Estimated correction to the printed speed-brake normal force
    // (data/fm/estimated/speedbrake.csv).
    double sb_cz_factor_ = 1.0;
    // Trailing-edge flap increments (estimated, tef.csv)
    double tef_dcl_ = 0.0, tef_dcd_ = 0.0, tef_dcm_ = 0.0, tef_alpha_full_ = 15.0,
           tef_alpha_zero_ = 35.0;
};

}  // namespace viper::fm
