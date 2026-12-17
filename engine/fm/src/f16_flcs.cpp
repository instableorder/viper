#include <viper/fm/f16_flcs.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace viper::fm {
namespace {

constexpr double kDegPerRad = 57.29577951308232;
// Dynamic pressure below which the pitch integrator is held on the ground:
// about 60 kt at sea level (assumption); also the 60 kt wheel speed above
// which the aileron-rudder interconnect is removed on the ground.
constexpr double kGroundQbarHold = 590.0;
constexpr double kPaPerPsf = 47.88025898;
// ISA static pressure at 10,000 and 15,000 ft, Pa (leading-edge flap limit
// of table X; linear in pressure between the two, within 0.05 deg of linear
// in altitude).
constexpr double kPs10kFt = 69681.7;
constexpr double kPs15kFt = 57182.0;
constexpr double kFt = 0.3048;

// ISA static pressure (Pa) at a pressure altitude of 20,000 or 36,089 ft or
// below, by linear interpolation in a short table (no logarithm, DR-02).
// Only used for the fixed pressure of lef_fixed_alt.
double isa_pressure_at(double alt_m) noexcept {
    static constexpr double kAlt[] = {0.0, 3048.0, 4572.0, 6096.0, 7620.0, 9144.0, 11000.0};
    static constexpr double kPs[] = {101325.0, 69681.7, 57182.0, 46563.3,
                                     37600.9,  30089.6, 22632.1};
    for (int i = 1; i < 7; ++i) {
        if (alt_m <= kAlt[i]) {
            const double t = (alt_m - kAlt[i - 1]) / (kAlt[i] - kAlt[i - 1]);
            return kPs[i - 1] + (kPs[i] - kPs[i - 1]) * t;
        }
    }
    return kPs[6];
}

// Impact pressure over static pressure from the incompressible qbar the sim
// carries: Mach from qbar = 0.7 ps M^2, then the pitot formulas.
double impact_ratio(double qbar, double ps) noexcept {
    const double m2 = std::max(0.0, qbar / (0.7 * ps));
    if (m2 <= 1.0) {
        const double x = 1.0 + 0.2 * m2;
        return x * x * x * std::sqrt(x) - 1.0;  // (1 + 0.2 M^2)^3.5 - 1
    }
    const double y = 7.0 * m2 - 1.0;
    return 166.9215801 * m2 * m2 * m2 * std::sqrt(m2) / (y * y * std::sqrt(y)) - 1.0;  // Rayleigh
}

Actuator make(double bw, double rate, double lim) {
    Actuator a;
    a.bandwidth = bw;
    a.rate = rate;
    a.lo = -lim;
    a.hi = lim;
    return a;
}

}  // namespace

F16FlcsData::F16FlcsData(const std::filesystem::path& data_fm) {
    const auto tp = data_fm / "tp1538";
    pitch_gradient = load_table1(tp / "flcs_pitch_gradient.csv");
    rudder_gradient = load_table1(tp / "flcs_rudder_gradient.csv");
    roll_feedforward = load_table1(data_fm / "estimated" / "flcs_roll_feedforward.csv");
    // Dykhoff 1989 (F-16A/B): slow-flight gains, flap schedules and limits.
    const auto dy = data_fm / "dykhoff1989";
    slow_gradient = load_table1(dy / "flcs_pitch_gradient.csv");
    // Gain schedules F1-F3, F7, F8, F10, F12 of the block diagram, on impact
    // pressure (lb/ft2) or impact over static pressure.
    neg_g_limit = load_table1(dy / "flcs_f01_neg_g_limit.csv");
    static_gain = load_table1(dy / "flcs_f02_static_stability.csv");
    pitch_loop_gain = load_table1(dy / "flcs_f03_pitch_loop_gain.csv");
    turn_coordination = load_table1(dy / "flcs_f07_turn_coordination.csv");
    yaw_gain = load_table1(dy / "flcs_f08_yaw_axis.csv");
    roll_tail_ratio = load_table1(dy / "flcs_f10_roll_tail_ratio.csv");
    pitch_rate_gain = load_table1(dy / "flcs_f12_pitch_rate.csv");
    roll_gradient = load_table1(dy / "flcs_roll_gradient.csv");
    lef_part1 = load_table1(dy / "flcs_lef_part1.csv");
    lef_part2 = load_table1(dy / "flcs_lef_part2.csv");
    tef_f11 = load_table1(dy / "flcs_f11_te_flap.csv");
    tef_f9 = load_table1(dy / "flcs_f09_transonic_flap.csv");
    const auto k = load_constants(dy / "flcs_constants.csv");
    sf_q_gain = constant(k, "slow_q_gain");
    sf_alpha_gain = constant(k, "slow_alpha_gain");
    sf_alpha_bias = constant(k, "slow_alpha_bias");
    sf_fade_time = constant(k, "slow_fade_time");
    sf_neg_limit = constant(k, "slow_neg_limit");
    sf_limiter_alpha = constant(k, "slow_limiter_alpha");
    limiter_alpha_add = constant(k, "cruise_limiter_alpha_add");
    limiter_lo_alpha = constant(k, "limiter_lo_alpha");
    sf_static_add = constant(k, "slow_static_gain_add");
    ground_cmd_gain = constant(k, "ground_command_gain");
    ground_int_feedback = constant(k, "ground_integrator_feedback");
    // Full stick (F16Flcs::kPitchForceAft, F16Flcs::kPitchForceFwd) is the force for maximum
    // command of table I: 25 lb aft, 17 lb forward.
    stick_lb_per_n_aft = constant(k, "stick_max_aft") / F16Flcs::kPitchForceAft;
    stick_lb_per_n_fwd = constant(k, "stick_max_fwd") / F16Flcs::kPitchForceFwd;
    lef_min_low = constant(k, "lef_min_low");
    lef_min_high = constant(k, "lef_min_high");
    lef_ground = constant(k, "lef_ground");
    lef_part1_slope = constant(k, "lef_part1_slope");
    lef_part2_slope = constant(k, "lef_part2_slope");
    lef_fixed_ps = isa_pressure_at(constant(k, "lef_fixed_alt") * kFt);
    lef_fixed_mach = constant(k, "lef_fixed_mach");
    tef_bandwidth = constant(k, "tef_bandwidth");
    tef_rate = constant(k, "tef_rate");
    roll_limit_cruise = constant(k, "roll_limit_cruise");
    roll_limit_slow = constant(k, "roll_limit_slow");
    roll_limit_max_reduction = constant(k, "roll_limit_max_reduction");
    roll_limit_qc_bias = constant(k, "roll_limit_qc_bias");
    roll_limit_qc_gain = constant(k, "roll_limit_qc_gain");
    roll_limit_alpha_bias = constant(k, "roll_limit_alpha_bias");
    roll_limit_alpha_gain = constant(k, "roll_limit_alpha_gain");
    roll_limit_tail_bias = constant(k, "roll_limit_tail_bias");
    roll_limit_tail_gain = constant(k, "roll_limit_tail_gain");
    flaperon_max_down = constant(k, "flaperon_max_down");
    flaperon_max_up = constant(k, "flaperon_max_up");
    pedal_fade_start = constant(k, "pedal_fade_start");
    pedal_fade_end = constant(k, "pedal_fade_end");
    // Digital system: mixer and servoactuators (Kassan 1987 figure 3.5).
    const auto ka = load_constants(data_fm / "kassan1987" / "dfcs_mixer_actuators.csv");
    servo_pole_1 = constant(ka, "servo_pole_1");
    servo_pole_2 = constant(ka, "servo_pole_2");
    servo_wn = constant(ka, "servo_wn");
    servo_zeta = constant(ka, "servo_zeta");
    srl_tail = constant(ka, "srl_tail");
    srl_flaperon = constant(ka, "srl_flaperon");
    srl_rudder = constant(ka, "srl_rudder");
    flaperon_cross_threshold = constant(ka, "flaperon_cross_threshold");
    const auto kr = load_constants(data_fm / "kassan1987" / "dfcs_roll.csv");
    roll_prefilter_in = constant(kr, "roll_prefilter_in");
    roll_prefilter_out = constant(kr, "roll_prefilter_out");
    roll_prefilter_threshold = constant(kr, "roll_prefilter_threshold");
}

F16Flcs::F16Flcs(const std::filesystem::path& data_fm, double dt)
    : F16Flcs(std::make_shared<const F16FlcsData>(data_fm), dt) {}

F16Flcs::F16Flcs(std::shared_ptr<const F16FlcsData> data, double dt)
    : d_(std::move(data)), dt_(dt) {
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
    // TP-1538 appendix A: the flap schedule sees (2s+7.25)/(s+7.25) alpha
    lef_lead_ = Tf1(2.0, 7.25, 7.25, dt);

    // Servoactuators: dynamics and software rate limits of the digital
    // system (Kassan 1987 figure 3.5). The rate limits of the rams are those
    // of NASA TP-1538 appendix A (60, 80 and 120 deg/s): the tail and
    // flaperon values of the drawing cannot be read with confidence, the
    // rudder value agrees. Travel: tail as in TP-1538, flaperons 20 deg down
    // and 23 deg up, rudder 30 deg.
    const auto servo = [this](double rate, double lo, double hi, double software_rate) {
        Servo sv;
        sv.fast1 = Tf1::lag(d_->servo_pole_2, dt_);
        const double w2 = d_->servo_wn * d_->servo_wn;
        sv.fast2 = Tf2(0.0, 0.0, w2, 2.0 * d_->servo_zeta * d_->servo_wn, w2, dt_);
        sv.ram.bandwidth = d_->servo_pole_1;
        sv.ram.rate = rate;
        sv.ram.lo = lo;
        sv.ram.hi = hi;
        sv.software_rate = software_rate;
        return sv;
    };
    stab_left_ = servo(60.0, -25.0, 25.0, d_->srl_tail);
    stab_right_ = stab_left_;
    flaperon_a_ = servo(80.0, -d_->flaperon_max_up, d_->flaperon_max_down, d_->srl_flaperon);
    flaperon_b_ = flaperon_a_;
    rudder_ = servo(120.0, -30.0, 30.0, d_->srl_rudder);
    set_digital_servos(true);
    // Flap actuator: 0.136 s lag, 25 deg/s, 0..25 deg (appendix A)
    lef_ = make(1.0 / 0.136, 25.0, 25.0);
    lef_.lo = std::min(d_->lef_min_high, d_->lef_ground);
    // Trailing-edge flap command: 8/s loop with a 5 deg/s rate limit, 2 deg
    // up to 20 deg down (Dykhoff 1989 figure 5).
    tef_ = make(d_->tef_bandwidth, d_->tef_rate, 20.0);
    tef_.lo = -2.0;
}

// Not yet on by default (set_full_output_stage): the software rate limits
// and the fast stages of the flaperon and rudder servoactuators. With the
// control laws of NASA TP-1538 they upset the roll and yaw loops of this
// model (limit cycles at high speed; with the rudder stages alone the yaw
// loop diverges for some seconds at Mach 1.6), so they come in with the roll
// and yaw laws of the same drawings.
void F16Flcs::set_full_output_stage(bool on) noexcept {
    full_output_stage_ = on;
    set_digital_servos(digital_servos_);
}

void F16Flcs::set_digital_servos(bool on) noexcept {
    digital_servos_ = on;
    const bool all = on && full_output_stage_;
    stab_left_.full = stab_right_.full = on;
    flaperon_a_.full = flaperon_b_.full = rudder_.full = all;
    stab_left_.software_rate = stab_right_.software_rate = all ? d_->srl_tail : 0.0;
    flaperon_a_.software_rate = flaperon_b_.software_rate = all ? d_->srl_flaperon : 0.0;
    rudder_.software_rate = all ? d_->srl_rudder : 0.0;
}

double F16Flcs::tef_command(double qbar, double ps, bool gear_handle_down) const noexcept {
    const double qc_ps = impact_ratio(qbar, ps);
    const double f11 = gear_handle_down ? d_->tef_f11(qc_ps * ps / kPaPerPsf) : 0.0;
    return f11 + d_->tef_f9(qc_ps);
}

double F16Flcs::roll_limit(double qc, double alpha_deg, double dh_cmd_deg,
                           bool gear_handle_down) const noexcept {
    if (gear_handle_down) {
        return d_->roll_limit_slow;
    }
    // Three reductions, summed and limited (0..244 deg/s): low impact
    // pressure, high angle of attack, tail command trailing edge down.
    const double reduction =
        d_->roll_limit_qc_gain * std::max(0.0, d_->roll_limit_qc_bias - qc / kPaPerPsf) +
        d_->roll_limit_alpha_gain * std::max(0.0, alpha_deg - d_->roll_limit_alpha_bias) +
        d_->roll_limit_tail_gain * std::max(0.0, dh_cmd_deg - d_->roll_limit_tail_bias);
    return d_->roll_limit_cruise - std::min(reduction, d_->roll_limit_max_reduction);
}

double F16Flcs::lef_min(double ps) const noexcept {
    const double t = std::clamp((kPs10kFt - ps) / (kPs10kFt - kPs15kFt), 0.0, 1.0);
    return d_->lef_min_low + (d_->lef_min_high - d_->lef_min_low) * t;
}

double F16Flcs::lef_steady(double alpha_deg, double qbar, double ps) const noexcept {
    // Above 20,000 ft and at Mach 1 or more: fixed at -2 deg (table X).
    if (ps < d_->lef_fixed_ps && qbar >= 0.7 * ps * d_->lef_fixed_mach * d_->lef_fixed_mach) {
        return d_->lef_min_high;
    }
    // Figure 7: the more positive of part 1 (by Mach number, here by impact
    // over static pressure) and part 2 (by altitude, here by static pressure).
    const double part1 =
        d_->lef_part1_slope * (alpha_deg - d_->lef_part1.extrapolate(impact_ratio(qbar, ps)));
    const double part2 = d_->lef_part2_slope * (alpha_deg - d_->lef_part2.extrapolate(ps));
    return std::clamp(std::max(part1, part2), lef_min(ps), 25.0);
}

void F16Flcs::reset(const FlcsSensors& s, double dh_trim, bool gear_handle_down) {
    pitch_force_lag_.reset(0.0);
    n_cmd_lag_.reset(0.0);
    alpha_f_.reset(std::clamp(s.alpha_deg, -5.0, 30.0));
    q_washout_.reset(s.q_dps);
    an_lag_.reset(s.an_g - 1.0);
    roll_force_lag_.reset(0.0);
    roll_cmd_lag_.reset(0.0);
    roll_prefilter_ = 0.0;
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
    dh_cmd_ = dh_trim;
    stab_left_.reset(dh_trim);
    stab_right_.reset(dh_trim);
    rudder_.reset(0.0);
    gear_blend_ = gear_handle_down ? 1.0 : 0.0;
    const double lef = lef_steady(s.alpha_deg, s.qbar, s.ps);
    lef_.pos = lef;
    const double f2 = d_->static_gain(impact_ratio(s.qbar, s.ps));
    integrator_ =
        std::clamp(dh_trim - (f2 + d_->sf_static_add * gear_blend_) * alpha_f, -25.0, 25.0);
    tef_.pos = tef_command(s.qbar, s.ps, gear_handle_down);
    flaperon_a_.reset(tef_.pos);
    flaperon_b_.reset(tef_.pos);
    pos_ = {dh_trim, 0.0, 0.0, 0.0, lef, tef_.pos};
}

const Surfaces& F16Flcs::step(const FlcsPilot& in, const FlcsSensors& s) {
    // Impact pressure over static pressure, and impact pressure in lb/ft2:
    // what the gain schedules of the block diagram are drawn against.
    const double qc_ps = impact_ratio(s.qbar, s.ps);
    const double qc_psf = qc_ps * s.ps / kPaPerPsf;
    const double alpha_f = alpha_f_.step(std::clamp(s.alpha_deg, -5.0, 30.0));

    // ---- Pitch (TP-1538 figure 62; slow-flight gains Dykhoff 1989 figure 5) ----
    // Cruise or slow-flight gains: the switch behind a 1/(Ts+1) lag.
    gear_blend_ +=
        (dt_ / (d_->sf_fade_time + 0.5 * dt_)) * ((in.gear_handle_down ? 1.0 : 0.0) - gear_blend_);
    const double slow = gear_blend_;
    const double cruise = 1.0 - slow;
    const double force = pitch_force_lag_.step(in.pitch_force);
    const double trim = std::clamp(in.pitch_trim, -2.4, 2.4);
    // The gear-up law keeps the TP-1538 stick gradient, the slow-flight law
    // uses the F-16A/B gradient (the fade between the two is ours).
    const double n_pilot =
        cruise * d_->pitch_gradient(force) +
        slow * d_->slow_gradient(force *
                                 (force >= 0.0 ? d_->stick_lb_per_n_aft : d_->stick_lb_per_n_fwd)) +
        trim;
    const double n_lim =
        std::clamp(n_pilot, in.gear_handle_down ? d_->sf_neg_limit : d_->neg_g_limit(qc_psf), 8.0);
    // With slow-flight gains the pitch command counts double on the ground.
    const double n_f =
        n_cmd_lag_.step(n_lim * (on_ground_ ? 1.0 + (d_->ground_cmd_gain - 1.0) * slow : 1.0));
    const double q_wo = q_washout_.step(s.q_dps);
    const double q_term = 0.7 * d_->pitch_rate_gain(qc_psf) * q_wo;
    // Unity-gain alpha limiter: from 20.7 deg (cruise) down to 13.9 deg.
    const double limiter_hi =
        std::max(0.0, alpha_f + q_term - (d_->sf_limiter_alpha + d_->limiter_alpha_add * cruise));
    const double limiter_lo =
        0.322 * std::max(0.0, alpha_f + q_term - d_->limiter_lo_alpha);  // gain 0.322
    // Cruise: load factor, washed-out pitch rate and the lower alpha limiter.
    // Slow flight: pitch rate, and angle of attack above 10 deg.
    const double inner_cruise = limiter_lo + 0.334 * q_wo + an_lag_.step(s.an_g - 1.0);
    const double inner_slow =
        d_->sf_q_gain * s.q_dps + d_->sf_alpha_gain * std::max(0.0, alpha_f - d_->sf_alpha_bias);
    const double inner = cruise * inner_cruise + slow * inner_slow;
    const double error =
        1.5 * d_->pitch_loop_gain(qc_psf) * (-n_f + limiter_hi + pitch_lead_.step(inner));
    // Forward-loop integrator 5/s, limited to +-25 deg, bled by 5 x the
    // part of the total command beyond +-25 deg.
    const double total_prev = dh_cmd_;
    double integrator_in = error - 5.0 * dead_zone(total_prev, 25.0);
    if (on_ground_) {
        // Weight on wheels (Dykhoff 1989 figure 5, note C): the integrator
        // output is fed back to its input, so it is the lag 5/(s+2.5) and
        // cannot wind up against a jet that cannot answer on the ground.
        integrator_in -= d_->ground_int_feedback * integrator_;
    }
    integrator_ = std::clamp(integrator_ + dt_ * 5.0 * integrator_in, -25.0, 25.0);
    if (on_ground_ && s.qbar < kGroundQbarHold) {
        integrator_ = 0.0;  // below the taxi speed (assumption)
    }
    // Static stability: schedule F2 times alpha (0.5 up to Mach 0.8, falling
    // to -1.0 by Mach 1.4), plus 0.5 with the gear handle down.
    dh_cmd_ = integrator_ + error + (d_->static_gain(qc_ps) + d_->sf_static_add * slow) * alpha_f;

    // ---- Roll (figure 64; gradient and command limit Dykhoff 1989) --------
    double da_cmd = 0.0;
    const double p_fb = p_lead_.step(p_lag_.step(s.p_dps));
    {
        const double p_max = roll_limit_on_
                                 ? roll_limit(qc_ps * s.ps, alpha_f, dh_cmd_, in.gear_handle_down)
                                 : d_->roll_gradient.y.back();
        const double p_cmd = std::clamp(
            d_->roll_gradient(roll_force_lag_.step(in.roll_force) / kNPerLb), -p_max, p_max);
        double y_new = 0.0;
        if (roll_prefilter_on_) {
            // Non-linear prefilter N25/(s+N25) (Kassan 1987 figure 3.4,
            // Dykhoff 1989 section 2.2.2.2): slow while the stick moves away
            // from neutral above 20 deg/s, fast otherwise.
            const double w = roll_prefilter_;
            const bool away = std::abs(p_cmd) > std::abs(w) &&
                              std::abs(w) > d_->roll_prefilter_threshold && p_cmd * w > 0.0;
            const double k = (away ? d_->roll_prefilter_in : d_->roll_prefilter_out) * dt_;
            roll_prefilter_ = w + k / (1.0 + k) * (p_cmd - w);
            y_new = roll_prefilter_;
        } else {
            // NASA TP-1538 figure 64: 10/(s+10) with a shaping feedback.
            const double y = roll_cmd_lag_.output();
            const double shape_pos = std::max(0.0, roll_shape_pos_.step(std::max(0.0, y)));
            const double shape_neg = std::min(0.0, roll_shape_neg_.step(std::min(0.0, y)));
            y_new = roll_cmd_lag_.step(p_cmd - shape_pos - shape_neg);
        }
        const double r_f = r_lag_.output();
        if (alpha_f < 29.0) {
            da_cmd = 0.12 * (p_fb - y_new - 1.67 * std::clamp(in.roll_trim, -40.0, 40.0));
            if (roll_ff_on_) {
                // Estimated feed-forward (not in TP-1538), scheduled on Mach
                // from qbar/ps = 0.7 M^2.
                const double mach = std::sqrt(std::max(0.0, s.qbar / (0.7 * s.ps)));
                da_cmd -= d_->roll_feedforward(mach) * y_new;
            }
        } else {
            da_cmd = 0.12 * 8.34 * r_f;  // departure/spin prevention
        }
        da_cmd = std::clamp(da_cmd, -21.5, 21.5);
    }
    // Differential tail per flaperon: schedule F10 (TP-1538 has 0.25).
    const double dd_cmd = d_->roll_tail_ratio(qc_ps) * da_cmd;

    // ---- Yaw (figure 65) ------------------------------------------------
    double dr_cmd = 0.0;
    {
        // Pedal authority falls from 14 deg angle of attack to none at 26 deg
        // (Dykhoff 1989; TP-1538 has 20 to 30 deg).
        const double fade = std::clamp(
            (d_->pedal_fade_end - alpha_f) / (d_->pedal_fade_end - d_->pedal_fade_start), 0.0, 1.0);
        const double pilot = fade * (d_->rudder_gradient(pedal_lag_.step(in.pedal_force)) +
                                     std::clamp(in.yaw_trim, -8.0, 8.0));
        const double r_f = r_lag_.step(s.r_dps);
        const double r_stab = r_f - s.p_dps / kDegPerRad * alpha_f;
        const double damper = yaw_washout_.step(yaw_lead_.step(r_stab));
        // Yaw axis gain F8 (0.5, rising to 1.0 at high qc/ps) and the turn
        // coordination schedule F7 of the interconnect.
        const double sas = d_->yaw_gain(qc_ps) * (damper + 19.32 * s.ay_g);
        const double tri = std::max(0.0, 1.0 - std::abs(alpha_f) / 10.0);
        const double ramp = d_->turn_coordination(qc_ps);
        // No interconnect with the wheels on the ground above 60 kt.
        const bool ari_off = on_ground_ && s.qbar >= kGroundQbarHold;
        const double ari = ari_off ? 0.0 : da_cmd * (0.075 * alpha_f - tri * ramp);
        const double aug = alpha_f < 29.0 ? sas + ari : 0.75 * r_f;
        dr_cmd = pilot + aug;
    }

    // ---- Leading-edge flaps (Dykhoff 1989 figure 7 and table X) -----------
    // The schedule on the angle of attack behind the lead filter of TP-1538;
    // fixed at -2 deg with weight on wheels.
    const double lef_sched = lef_steady(lef_lead_.step(s.alpha_deg), s.qbar, s.ps);
    const double lef_cmd = on_ground_ ? d_->lef_ground : lef_sched;

    // ---- Actuators ------------------------------------------------------
    const double left = stab_left_.step(dh_cmd_ + dd_cmd, dt_);
    const double right = stab_right_.step(dh_cmd_ - dd_cmd, dt_);
    pos_.dh = 0.5 * (left + right);
    pos_.dd = 0.5 * (left - right);
    pos_.dr = rudder_.step(dr_cmd, dt_);
    pos_.dlef = lef_.step(lef_cmd, dt_);
    // Flaperons: flap and roll commands add on each side, 20 deg down and 23
    // deg up at most. Digital mixer (Kassan 1987 figure 3.5): what one side
    // is commanded beyond 21.5 deg is taken from the other side, so with the
    // flaps down a roll command keeps its full difference and gives up flap.
    // Without the crossover (F-16A/B, Dykhoff 1989 table VI) only the
    // up-going flaperon moves.
    const double flap = tef_.step(tef_command(s.qbar, s.ps, in.gear_handle_down), dt_);
    double cmd_a = flap + da_cmd;
    double cmd_b = flap - da_cmd;
    if (digital_servos_) {
        const double over_a = std::max(0.0, cmd_a - d_->flaperon_cross_threshold);
        const double over_b = std::max(0.0, cmd_b - d_->flaperon_cross_threshold);
        cmd_a -= over_b;
        cmd_b -= over_a;
    }
    const double one = flaperon_a_.step(cmd_a, dt_);
    const double other = flaperon_b_.step(cmd_b, dt_);
    pos_.da = 0.5 * (one - other);
    pos_.dtef = 0.5 * (one + other);
    return pos_;
}

}  // namespace viper::fm
