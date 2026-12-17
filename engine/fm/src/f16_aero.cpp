#include <viper/core/dmath.hpp>
#include <viper/fm/f16_aero.hpp>

#include <algorithm>
#include <string>

namespace viper::fm {
namespace {

std::string dh_name(int dh) {
    return dh < 0 ? "m" + std::to_string(-dh) : std::to_string(dh);
}

}  // namespace

double F16Aero::ByDh::operator()(double a, double b, double at_dh) const noexcept {
    const Bracket k = bracket(dh, at_dh);
    const double v0 = t[k.i](a, b);
    const double v1 = t[k.i + 1](a, b);
    return v0 + k.t * (v1 - v0);
}

double F16Aero::ByDh::at_zero(double a, double b) const noexcept {
    return (*this)(a, b, 0.0);
}

double F16Aero::ByDh1::operator()(double a, double at_dh) const noexcept {
    const Bracket k = bracket(dh, at_dh);
    const double v0 = t[k.i](a);
    const double v1 = t[k.i + 1](a);
    return v0 + k.t * (v1 - v0);
}

F16Aero::F16Aero(const std::filesystem::path& data_fm) {
    const auto tp = data_fm / "tp1538";
    const auto est = data_fm / "estimated";
    auto t2 = [&](const std::string& id) { return load_table2(tp / (id + ".csv")); };
    auto t1 = [&](const std::string& id) { return load_table1(tp / (id + ".csv")); };
    auto by_dh = [&](const std::string& prefix, std::initializer_list<int> dhs) {
        ByDh out;
        for (int d : dhs) {
            out.dh.push_back(d);
            out.t.push_back(t2(prefix + "_dh" + dh_name(d)));
        }
        return out;
    };

    const auto table1 = load_constants(tp / "table1_mass_geometry.csv");
    geom_.wing_area = constant(table1, "wing_area");
    geom_.span = constant(table1, "span");
    geom_.mac = constant(table1, "mac");
    geom_.xcg_ref = constant(table1, "cg_ref");

    cx_ = by_dh("CX", {-25, -10, 0, 10, 25});
    cz_ = by_dh("CZ", {-25, -10, 0, 10, 25});
    cm_ = by_dh("CM", {-25, -10, 0, 10, 25});
    cn_ = by_dh("CN", {-25, 0, 25});
    cl_ = by_dh("CL", {-25, 0, 25});
    cx_lef_ = t2("CX_lef");
    cz_lef_ = t2("CZ_lef");
    cm_lef_ = t2("CM_lef");
    cy_ = t2("CY");
    cy_lef_ = t2("CY_lef");
    cy_da20_ = t2("CY_da20");
    cy_da20_lef_ = t2("CY_da20_lef");
    cy_dr30_ = t2("CY_dr30");
    cn_lef_ = t2("CN_lef");
    cn_da20_ = t2("CN_da20");
    cn_da20_lef_ = t2("CN_da20_lef");
    cn_dr30_ = t2("CN_dr30");
    cl_lef_ = t2("CL_lef");
    cl_da20_ = t2("CL_da20");
    cl_da20_lef_ = t2("CL_da20_lef");
    cl_dr30_ = t2("CL_dr30");
    cx_sb_ = t1("CX_sb");
    cz_sb_ = t1("CZ_sb");
    cm_sb_ = t1("CM_sb");
    cxq_ = t1("CXq");
    cxq_lef_ = t1("CXq_lef");
    czq_ = t1("CZq");
    czq_lef_ = t1("CZq_lef");
    cmq_ = t1("CMq");
    cmq_lef_ = t1("CMq_lef");
    cyr_ = t1("CYr");
    cyr_lef_ = t1("CYr_lef");
    cyp_ = t1("CYp");
    cyp_lef_ = t1("CYp_lef");
    cnr_ = t1("CNr");
    cnr_lef_ = t1("CNr_lef");
    cnp_ = t1("CNp");
    cnp_lef_ = t1("CNp_lef");
    clr_ = t1("CLr");
    clr_lef_ = t1("CLr_lef");
    clp_ = t1("CLp");
    clp_lef_ = t1("CLp_lef");
    cm_delta_ = t1("CM_delta");
    eta_dh_ = t1("CM_eta_dh");
    cn_dbeta_ = t1("CN_dbeta");
    cl_dbeta_ = t1("CL_dbeta");
    // CN_dda (TP-1538 p. 81) is printed in Table III but does not appear in
    // the appendix B equations, so it is not used.
    for (int d : {-25, -10, 0, 10, 15, 20, 25}) {
        cm_ds_.dh.push_back(d);
        cm_ds_.t.push_back(t1("CM_ds_dh" + dh_name(d)));
    }
    mach_lift_ = load_table2(est / "mach_lift_ratio.csv");
    mach_alpha0_ = load_table1(est / "mach_alpha0.csv");
    mach_cx0_ = load_table1(est / "mach_cx0.csv");
    mach_xac_ = load_table1(est / "mach_xac.csv");
    mach_cdi_ = load_table1(est / "mach_cdi.csv");
    gear_dcx_ = constant(load_constants(est / "f16_gear.csv"), "gear_dcx");
    sb_cz_factor_ = constant(load_constants(est / "speedbrake.csv"), "cz_factor");
    const auto tef = load_constants(est / "tef.csv");
    tef_dcl_ = constant(tef, "dcl_per_deg");
    tef_dcd_ = constant(tef, "dcd_per_deg2");
    tef_dcm_ = constant(tef, "dcm_per_deg");
    tef_alpha_full_ = constant(tef, "alpha_full");
    tef_alpha_zero_ = constant(tef, "alpha_zero");
}

AeroCoefficients F16Aero::evaluate(const AeroInput& in) const noexcept {
    const double a = in.alpha_deg;
    const double b = in.beta_deg;
    const double dh = in.dh_deg;
    const double lef = 1.0 - in.dlef_deg / 25.0;  // weight of the LEF-retracted increments
    const double sb = in.dsb_deg / 60.0;
    const double v = std::max(in.airspeed, 1.0);
    const double cq = geom_.mac * in.q / (2.0 * v);   // c q / 2V
    const double bp = geom_.span * in.p / (2.0 * v);  // b p / 2V
    const double br = geom_.span * in.r / (2.0 * v);  // b r / 2V
    const double dx = geom_.xcg_ref - in.xcg;
    // LEF tables stop at alpha 45; the lookup clamps there.

    AeroCoefficients c;

    // X axis
    const double cx0 = cx_.at_zero(a, b);
    c.cx = cx_(a, b, dh) + (cx_lef_(a, b) - cx0) * lef + cx_sb_(a) * sb +
           cq * (cxq_(a) + cxq_lef_(a) * lef);

    // Z axis. Mach effects from public wind tunnel curves (DR-45,
    // tools/fm_tables/mach_tables.py): the static lift tables are read at an
    // angle moved by the zero-lift shift and scaled by the lift ratio. The
    // ratio is tabulated by angle from zero lift; the base's zero-lift angle
    // is within 1.5 deg of zero, which the table does not resolve.
    const double az = a - mach_alpha0_(in.mach);
    const double cz0 = cz_.at_zero(az, b);
    double cz_static =
        cz_(az, b, dh) + (cz_lef_(az, b) - cz0) * lef + cz_sb_(a) * sb_cz_factor_ * sb;
    cz_static *= mach_lift_(az, in.mach);
    c.cz = cz_static + cq * (czq_(a) + czq_lef_(a) * lef);
    c.cx += gear_dcx_ * in.gear_down;
    // Trailing-edge flaps (estimated, tef.csv): lift and drag in wind axes,
    // turned into body axes; the effectiveness fades at high alpha.
    double tef_fade = 0.0;
    if (in.dtef_deg != 0.0) {
        tef_fade =
            std::clamp((tef_alpha_zero_ - a) / (tef_alpha_zero_ - tef_alpha_full_), 0.0, 1.0);
        const double dcl = tef_dcl_ * in.dtef_deg * tef_fade;
        const double dcd = tef_dcd_ * in.dtef_deg * in.dtef_deg;
        constexpr double kRadPerDeg = 0.017453292519943295;
        const double ca = core::dm::cos(a * kRadPerDeg);
        const double sa = core::dm::sin(a * kRadPerDeg);
        c.cz -= dcl * ca + dcd * sa;
        c.cx += dcl * sa - dcd * ca;
    }

    // Mach part of the drag (fitted to tunnel polars, see mach_drag_cx), on
    // the complete normal force.
    c.cx += mach_drag_cx(in.mach, c.cz);

    // Pitching moment
    const double cm0 = cm_.at_zero(a, b);
    c.cm = cm_(a, b, dh) * eta_dh_(dh) + c.cz * dx + (cm_lef_(a, b) - cm0) * lef + cm_sb_(a) * sb +
           cq * (cmq_(a) + cmq_lef_(a) * lef) + cm_delta_(a) + cm_ds_(a, dh);
    c.cm += c.cz * mach_xac_(in.mach);  // aft shift of the aerodynamic centre
    c.cm += tef_dcm_ * in.dtef_deg * tef_fade;

    // Y axis
    const double cy = cy_(a, b);
    const double cy_lef = cy_lef_(a, b);
    const double d_cy_da = cy_da20_(a, b) - cy;
    const double d_cy_da_lef = cy_da20_lef_(a, b) - cy_lef - d_cy_da;
    c.cy = cy + (cy_lef - cy) * lef + (d_cy_da + d_cy_da_lef * lef) * (in.da_deg / 20.0) +
           (cy_dr30_(a, b) - cy) * (in.dr_deg / 30.0) + br * (cyr_(a) + cyr_lef_(a) * lef) +
           bp * (cyp_(a) + cyp_lef_(a) * lef);

    // Yawing moment
    const double cn0 = cn_.at_zero(a, b);
    const double cn_lef = cn_lef_(a, b);
    const double d_cn_da = cn_da20_(a, b) - cn0;
    const double d_cn_da_lef = cn_da20_lef_(a, b) - cn_lef - d_cn_da;
    c.cn = cn_(a, b, dh) + (cn_lef - cn0) * lef - c.cy * dx * (geom_.mac / geom_.span) +
           (d_cn_da + d_cn_da_lef * lef) * (in.da_deg / 20.0) +
           (cn_dr30_(a, b) - cn0) * (in.dr_deg / 30.0) + br * (cnr_(a) + cnr_lef_(a) * lef) +
           bp * (cnp_(a) + cnp_lef_(a) * lef) + cn_dbeta_(a) * b;

    // Rolling moment
    const double cl0 = cl_.at_zero(a, b);
    const double cl_lef = cl_lef_(a, b);
    const double d_cl_da = cl_da20_(a, b) - cl0;
    const double d_cl_da_lef = cl_da20_lef_(a, b) - cl_lef - d_cl_da;
    c.cl = cl_(a, b, dh) + (cl_lef - cl0) * lef +
           (d_cl_da + d_cl_da_lef * lef) * (in.da_deg / 20.0) +
           (cl_dr30_(a, b) - cl0) * (in.dr_deg / 30.0) + br * (clr_(a) + clr_lef_(a) * lef) +
           bp * (clp_(a) + clp_lef_(a) * lef) + cl_dbeta_(a) * b;
    return c;
}

}  // namespace viper::fm
