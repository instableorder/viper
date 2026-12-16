#include <viper/fm/f16_flcs.hpp>

#include <algorithm>
#include <cmath>

namespace viper::fm {
namespace {

constexpr double kDegPerRad = 57.29577951308232;
// Dynamic pressure below which the pitch integrator is held on the ground:
// about 60 kt at sea level (assumption).
constexpr double kGroundQbarHold = 590.0;
// Time constant of the pitch integrator leak with weight on wheels, s
// (assumption, tuned so that the rotation follows the stick).
constexpr double kGroundLeakTime = 1.0;

// Stabilator, aileron and rudder actuators, TP-1538 appendix A and figures
// 62(a), 64(a), 65(a): 20.2 rad/s first-order lags.
Actuator make(double bw, double rate, double lim) {
    Actuator a;
    a.bandwidth = bw;
    a.rate = rate;
    a.lo = -lim;
    a.hi = lim;
    return a;
}

}  // namespace

F16Flcs::F16Flcs(const std::filesystem::path& data_fm, double dt) : dt_(dt) {
    const auto tp = data_fm / "tp1538";
    pitch_gradient_ = load_table1(tp / "flcs_pitch_gradient.csv");
    neg_g_limit_ = load_table1(tp / "flcs_neg_g_limit.csv");
    pitch_rate_gain_ = load_table1(tp / "flcs_pitch_rate_gain.csv");
    pitch_loop_gain_ = load_table1(tp / "flcs_pitch_loop_gain.csv");
    roll_gradient_ = load_table1(tp / "flcs_roll_gradient.csv");
    rudder_gradient_ = load_table1(tp / "flcs_rudder_gradient.csv");
    roll_feedforward_ = load_table1(data_fm / "estimated" / "flcs_roll_feedforward.csv");
    const auto gd = load_constants(data_fm / "estimated" / "flcs_gear_down.csv");
    gd_q_gain_ = constant(gd, "q_gain");
    gd_blend_time_ = constant(gd, "blend_time");
    const auto tef = load_constants(data_fm / "estimated" / "tef.csv");
    tef_down_ = constant(tef, "gear_down_deflection");

    // Figure 62(a)
    pitch_force_lag_ = Tf1::lag(60.0, dt);
    n_cmd_lag_ = Tf1::lag(8.3, dt);
    alpha_f_ = Tf1::lag(10.0, dt);
    q_washout_ = Tf1(1.0, 0.0, 1.0, dt);  // s/(s+1)
    an_lag_ = Tf1::lag(50.0, dt);
    pitch_lead_ = Tf1(3.0, 12.0, 12.0, dt);  // (3s+12)/(s+12)
    // Figure 64(a)
    roll_force_lag_ = Tf1::lag(60.0, dt);
    roll_cmd_lag_ = Tf1::lag(10.0, dt);
    roll_shape_pos_ = Tf1(6.0, 0.0, 20.0, dt);  // 6s/(s+20)
    roll_shape_neg_ = Tf1(6.0, 0.0, 20.0, dt);
    p_lag_ = Tf1::lag(50.0, dt);
    p_lead_ = Tf2(4.0, 64.0, 6400.0, 80.0, 6400.0, dt);  // (4s^2+64s+6400)/(s^2+80s+6400)
    // Figure 65(a)
    pedal_lag_ = Tf1::lag(60.0, dt);
    r_lag_ = Tf1::lag(50.0, dt);
    yaw_lead_ = Tf1(3.0, 15.0, 15.0, dt);   // (3s+15)/(s+15)
    yaw_washout_ = Tf1(1.5, 0.0, 1.0, dt);  // 1.5s/(s+1)
    // Appendix A: dlef = 1.38 (2s+7.25)/(s+7.25) alpha - 9.05 qbar/ps + 1.45
    lef_lead_ = Tf1(1.38 * 2.0, 1.38 * 7.25, 7.25, dt);

    stab_left_ = make(20.2, 60.0, 25.0);
    stab_right_ = make(20.2, 60.0, 25.0);
    aileron_ = make(20.2, 80.0, 21.5);
    rudder_ = make(20.2, 120.0, 30.0);
    // Flap actuator: 0.136 s lag, 25 deg/s, 0..25 deg (appendix A)
    lef_ = make(1.0 / 0.136, 25.0, 25.0);
    lef_.lo = 0.0;
    // Trailing-edge flaps: rate from tef.csv, 0..gear_down_deflection.
    tef_ = make(20.2, constant(tef, "rate"), tef_down_);
    tef_.lo = 0.0;
}

void F16Flcs::reset(const FlcsSensors& s, double dh_trim, bool gear_handle_down) {
    pitch_force_lag_.reset(0.0);
    n_cmd_lag_.reset(0.0);
    alpha_f_.reset(std::clamp(s.alpha_deg, -5.0, 30.0));
    q_washout_.reset(s.q_dps);
    an_lag_.reset(s.an_g - 1.0);
    roll_force_lag_.reset(0.0);
    roll_cmd_lag_.reset(0.0);
    roll_shape_pos_.reset(0.0);
    roll_shape_neg_.reset(0.0);
    p_lag_.reset(s.p_dps);
    p_lead_.reset(s.p_dps);
    pedal_lag_.reset(0.0);
    r_lag_.reset(s.r_dps);
    yaw_lead_.reset(s.r_dps);
    yaw_washout_.reset(s.r_dps);
    lef_lead_.reset(s.alpha_deg);

    // Steady state: the proportional path carries the error of a 1 g
    // condition (zero once settled), the integrator holds the trim.
    const double alpha_f = alpha_f_.output();
    integrator_ = std::clamp(dh_trim - 0.5 * alpha_f, -25.0, 25.0);
    dh_cmd_ = dh_trim;
    stab_left_.pos = stab_right_.pos = dh_trim;
    aileron_.pos = 0.0;
    rudder_.pos = 0.0;
    const double lef = std::clamp(1.38 * s.alpha_deg - 9.05 * s.qbar / s.ps + 1.45, 0.0, 25.0);
    lef_.pos = lef;
    gear_blend_ = gear_handle_down ? 1.0 : 0.0;
    tef_.pos = gear_handle_down ? tef_down_ : 0.0;
    pos_ = {dh_trim, 0.0, 0.0, 0.0, lef, tef_.pos};
}

const Surfaces& F16Flcs::step(const FlcsPilot& in, const FlcsSensors& s) {
    const double qbar_kpa = s.qbar / 1000.0;
    const double alpha_f = alpha_f_.step(std::clamp(s.alpha_deg, -5.0, 30.0));

    // ---- Pitch (figure 62) ----------------------------------------------
    const double n_pilot = pitch_gradient_(pitch_force_lag_.step(in.pitch_force)) +
                           std::clamp(in.pitch_trim, -2.4, 2.4);
    const double n_lim = std::clamp(n_pilot, neg_g_limit_(qbar_kpa), 8.0);
    const double n_f = n_cmd_lag_.step(n_lim);
    const double q_wo = q_washout_.step(s.q_dps);
    const double q_term = 0.7 * pitch_rate_gain_(qbar_kpa) * q_wo;
    const double limiter_hi = std::max(0.0, alpha_f + q_term - 20.4);          // gain 1
    const double limiter_lo = 0.322 * std::max(0.0, alpha_f + q_term - 15.0);  // gain 0.322
    // Gear-down law (estimated, see the header): unwashed pitch-rate feedback.
    gear_blend_ =
        std::clamp(gear_blend_ + (in.gear_handle_down ? dt_ : -dt_) / gd_blend_time_, 0.0, 1.0);
    const double inner =
        limiter_lo + 0.334 * q_wo + gear_blend_ * gd_q_gain_ * s.q_dps + an_lag_.step(s.an_g - 1.0);
    const double error =
        1.5 * pitch_loop_gain_(qbar_kpa) * (-n_f + limiter_hi + pitch_lead_.step(inner));
    // Forward-loop integrator 5/s, limited to +-25 deg, bled by 5 x the
    // part of the total command beyond +-25 deg.
    const double total_prev = dh_cmd_;
    integrator_ = std::clamp(integrator_ + dt_ * 5.0 * (error - 5.0 * dead_zone(total_prev, 25.0)),
                             -25.0, 25.0);
    if (on_ground_) {
        // Not in TP-1538 (no ground model): with weight on wheels the jet
        // cannot answer a g command, so an integrator left alone winds up and
        // keeps rotating the jet after the stick is released. On the ground it
        // leaks to zero instead (below the taxi speed it is held at zero):
        // aft stick still drives the stabilator far enough to rotate, and the
        // stabilator comes back when the stick does.
        integrator_ = s.qbar < kGroundQbarHold ? 0.0 : integrator_ * (1.0 - dt_ / kGroundLeakTime);
    }
    dh_cmd_ = integrator_ + error + 0.5 * alpha_f;

    // ---- Roll (figure 64) -----------------------------------------------
    double da_cmd = 0.0;
    const double p_fb = p_lead_.step(p_lag_.step(s.p_dps));
    {
        const double p_cmd = roll_gradient_(roll_force_lag_.step(in.roll_force));
        const double y = roll_cmd_lag_.output();
        const double shape_pos = std::max(0.0, roll_shape_pos_.step(std::max(0.0, y)));
        const double shape_neg = std::min(0.0, roll_shape_neg_.step(std::min(0.0, y)));
        const double y_new = roll_cmd_lag_.step(p_cmd - shape_pos - shape_neg);
        const double r_f = r_lag_.output();
        if (alpha_f < 29.0) {
            da_cmd = 0.12 * (p_fb - y_new - 1.67 * std::clamp(in.roll_trim, -40.0, 40.0));
            if (roll_ff_on_) {
                // Estimated feed-forward (not in TP-1538), scheduled on Mach
                // from qbar/ps = 0.7 M^2.
                const double mach = std::sqrt(std::max(0.0, s.qbar / (0.7 * s.ps)));
                da_cmd -= roll_feedforward_(mach) * y_new;
            }
        } else {
            da_cmd = 0.12 * 8.34 * r_f;  // departure/spin prevention
        }
        da_cmd = std::clamp(da_cmd, -21.5, 21.5);
    }
    const double dd_cmd = 0.25 * da_cmd;

    // ---- Yaw (figure 65) ------------------------------------------------
    double dr_cmd = 0.0;
    {
        const double fade = std::clamp((30.0 - alpha_f) / 10.0, 0.0, 1.0);
        const double pilot = fade * (rudder_gradient_(pedal_lag_.step(in.pedal_force)) +
                                     std::clamp(in.yaw_trim, -8.0, 8.0));
        const double r_f = r_lag_.step(s.r_dps);
        const double r_stab = r_f - s.p_dps / kDegPerRad * alpha_f;
        const double damper = yaw_washout_.step(yaw_lead_.step(r_stab));
        const double sas = 0.5 * (damper + 19.32 * s.ay_g);
        const double tri = std::max(0.0, 1.0 - std::abs(alpha_f) / 10.0);
        const double ramp = std::clamp((s.qbar / s.ps - 0.187) / (1.129 - 0.187), 0.0, 1.0);
        const double ari = da_cmd * (0.075 * alpha_f - tri * ramp);
        const double aug = alpha_f < 29.0 ? sas + ari : 0.75 * r_f;
        dr_cmd = pilot + aug;
    }

    // ---- Leading-edge flaps (appendix A) --------------------------------
    const double lef_cmd =
        std::clamp(lef_lead_.step(s.alpha_deg) - 9.05 * s.qbar / s.ps + 1.45, 0.0, 25.0);

    // ---- Actuators ------------------------------------------------------
    const double left = stab_left_.step(dh_cmd_ + dd_cmd, dt_);
    const double right = stab_right_.step(dh_cmd_ - dd_cmd, dt_);
    pos_.dh = 0.5 * (left + right);
    pos_.dd = 0.5 * (left - right);
    pos_.da = aileron_.step(da_cmd, dt_);
    pos_.dr = rudder_.step(dr_cmd, dt_);
    pos_.dlef = lef_.step(lef_cmd, dt_);
    pos_.dtef = tef_.step(in.gear_handle_down ? tef_down_ : 0.0, dt_);
    return pos_;
}

}  // namespace viper::fm
