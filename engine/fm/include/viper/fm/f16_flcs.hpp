// F-16 flight control system: "control system A" of NASA TP-1538,
// appendix A and figures 62-65 (printed pages 34-35, 210-217).
//
// Pitch: g-command CAS with alpha limiter (0.322 g/deg above 15 deg, 1.322
// g/deg above 20.4 deg, about 25 deg in 1 g), pitch-rate and normal
// acceleration feedback, forward-loop integrator and alpha feedback for
// static stability. Roll: roll-rate command, plus an estimated aileron
// feed-forward that is not in TP-1538 (see below). Yaw: rudder command,
// faded out at high angle of attack, stability-axis yaw damper,
// lateral acceleration feedback and the aileron-rudder interconnect. Above
// 29 deg alpha the departure/spin-prevention mode drives ailerons and rudder
// from yaw rate. Leading-edge flaps follow the two-part schedule of the
// F-16A/B (Dykhoff 1989 figure 7): the more positive of a line by Mach
// number and a steeper line by altitude, on lead-filtered angle of attack.
//
// Gear handle down: the slow-flight gains of the F-16A/B (Dykhoff 1989,
// appendix A figure 5; data/fm/dykhoff1989, see the README there). The load
// factor feedback fades out over a 1/(8s+1) lag and a pitch-rate feedback
// fades in, so the stick commands pitch rate (2 deg/s per g of command, +16
// to -8 deg/s) below 10 deg angle of attack and a blend of pitch rate and
// angle of attack above; the unity-gain alpha limiter moves down to 13.9 deg.
// The trailing-edge flaps follow schedule F11 (20 deg below 240 KCAS, none
// above 370 KCAS) and F9 (2 deg up above Mach 0.95), and the leading-edge
// flaps get the limits of table X (-2 deg on the ground and above 15,000 ft).
// The gear-up pitch law keeps the structure and stick gradient of system A
// of TP-1538 with the gain schedules of the F-16A/B diagram (F1-F3, F12, on
// impact pressure) and its limiter thresholds (15.8 and 20.7 deg).
//
// Roll and yaw details of the F-16A/B (Dykhoff 1989): the stick force
// gradient of table VII (full stick 17.6 lb), the roll command limit of the
// diagram (324 deg/s, less at low impact pressure, above 15 deg angle of
// attack and with the tail trailing edge down, never under 80 deg/s; 167
// deg/s with the gear handle down), the flaperon limits of table VI (20 deg
// down, 23 deg up: with the flaps down only the up-going flaperon answers a
// roll command), the rudder pedal authority fading from 14 to 26 deg angle
// of attack, and no aileron-rudder interconnect on the ground above 60 kt.
//
// Gains and filters are as printed in the block diagrams; the schedules are
// the digitized figures in data/fm/dykhoff1989/flcs_f*.csv (the TP-1538 ones
// in data/fm/tp1538/flcs_*.csv are kept as transcriptions).
//
// Roll feed-forward (estimated, data/fm/estimated/flcs_roll_feedforward.csv):
// system A's proportional rate loop settles well below its own command, at
// about 210-230 deg/s for full stick. The feed-forward adds the aileron that
// the commanded rate needs, so full stick gives about 300 deg/s like the
// Block 50. set_roll_feedforward(false) flies system A as published. The pilot inputs are
// stick and pedal forces in newtons, as in the report.
#pragma once

#include <viper/fm/filters.hpp>
#include <viper/fm/table.hpp>

#include <filesystem>
#include <memory>

namespace viper::fm {

struct FlcsSensors {
    double alpha_deg = 0.0;
    double p_dps = 0.0;  // body rates, deg/s
    double q_dps = 0.0;
    double r_dps = 0.0;
    double an_g = 1.0;     // normal load factor (positive up), g
    double ay_g = 0.0;     // lateral load factor (positive right), g
    double qbar = 0.0;     // dynamic pressure, Pa
    double ps = 101325.0;  // static pressure, Pa
};

struct FlcsPilot {
    double pitch_force = 0.0;       // N, positive aft (nose up)
    double roll_force = 0.0;        // N, positive right
    double pedal_force = 0.0;       // N, positive right pedal
    double pitch_trim = 0.0;        // g
    double roll_trim = 0.0;         // deg/s
    double yaw_trim = 0.0;          // deg
    bool gear_handle_down = false;  // take-off and landing law, flaps down
};

// Surface positions, degrees, TP-1538 sign conventions.
struct Surfaces {
    double dh = 0.0;    // symmetric stabilator, + trailing edge down
    double dd = 0.0;    // differential stabilator, + left roll
    double da = 0.0;    // aileron (flaperon), + left roll
    double dr = 0.0;    // rudder, + left yaw
    double dlef = 0.0;  // leading-edge flap, + leading edge down
    double dtef = 0.0;  // trailing-edge flap (symmetric flaperon), + trailing edge down
};

// Gains, schedules and limits of the control system: read once from
// data/fm and shared, read-only, by every aircraft of the type.
struct F16FlcsData {
    explicit F16FlcsData(const std::filesystem::path& data_fm);

    Table1 pitch_gradient, neg_g_limit, pitch_rate_gain, pitch_loop_gain;
    Table1 static_gain, turn_coordination, yaw_gain, roll_tail_ratio;
    Table1 roll_gradient, rudder_gradient, roll_feedforward;
    // Dykhoff 1989: stick gradient of the slow-flight law (lb), flap schedules.
    Table1 slow_gradient, tef_f11, tef_f9;
    // Slow-flight gains and limits (data/fm/dykhoff1989/flcs_constants.csv)
    double sf_q_gain = 0.0, sf_alpha_gain = 0.0, sf_alpha_bias = 0.0, sf_fade_time = 1.0;
    double sf_neg_limit = -4.0, sf_limiter_alpha = 0.0, sf_static_add = 0.0;
    double limiter_alpha_add = 0.0, limiter_lo_alpha = 0.0;
    double ground_cmd_gain = 1.0, ground_int_feedback = 0.0;
    double stick_lb_per_n_aft = 0.0, stick_lb_per_n_fwd = 0.0;
    double lef_min_low = 0.0, lef_min_high = 0.0, lef_ground = 0.0;
    // Leading-edge flap schedule (figure 7): angle of attack of zero flap
    // against qc/ps (part 1) and against static pressure (part 2), slopes.
    Table1 lef_part1, lef_part2;
    double lef_part1_slope = 0.0, lef_part2_slope = 0.0;
    double lef_fixed_ps = 0.0, lef_fixed_mach = 1.0;
    double tef_bandwidth = 8.0, tef_rate = 5.0;
    // Roll command limit, flaperon limits, pedal fade
    double roll_limit_cruise = 0.0, roll_limit_slow = 0.0, roll_limit_max_reduction = 0.0;
    double roll_limit_qc_bias = 0.0, roll_limit_qc_gain = 0.0;
    double roll_limit_alpha_bias = 0.0, roll_limit_alpha_gain = 0.0;
    double roll_limit_tail_bias = 0.0, roll_limit_tail_gain = 0.0;
    double flaperon_max_down = 0.0, flaperon_max_up = 0.0;
    // Digital system, Kassan 1987 figure 3.5 (kassan1987/dfcs_mixer_actuators.csv)
    double servo_pole_1 = 0.0, servo_pole_2 = 0.0, servo_wn = 0.0, servo_zeta = 0.0;
    double srl_tail = 0.0, srl_flaperon = 0.0, srl_rudder = 0.0;
    double flaperon_cross_threshold = 0.0;
    // Roll non-linear prefilter N25 (kassan1987/dfcs_roll.csv)
    double roll_prefilter_in = 0.0, roll_prefilter_out = 0.0, roll_prefilter_threshold = 0.0;
    double pedal_fade_start = 0.0, pedal_fade_end = 1.0;
};

class F16Flcs {
public:
    // Loads its own copy of the data (tests, tools).
    F16Flcs(const std::filesystem::path& data_fm, double dt);
    F16Flcs(std::shared_ptr<const F16FlcsData> data, double dt);

    // Start in a steady state for the given flight condition, with the
    // stabilator already at dh (used for trimmed starts).
    void reset(const FlcsSensors& s, double dh_trim_deg, bool gear_handle_down = false);
    const Surfaces& step(const FlcsPilot& pilot, const FlcsSensors& s);
    [[nodiscard]] const Surfaces& surfaces() const noexcept { return pos_; }
    void set_weight_on_wheels(bool on_ground) noexcept { on_ground_ = on_ground; }
    void set_roll_feedforward(bool on) noexcept { roll_ff_on_ = on; }
    // Off: no F-16A/B roll command limit, as in system A of TP-1538.
    void set_roll_limit(bool on) noexcept { roll_limit_on_ = on; }
    // On (default): the tail servoactuators and the flaperon
    // crossover of the digital system (Kassan 1987 figure 3.5). Off: the
    // first-order actuators of NASA TP-1538 and no crossover.
    void set_digital_servos(bool on) noexcept;
<<<<<<< HEAD
    // On (default): the non-linear roll command prefilter of the production
    // jets (N25: 2.5 rad/s for stick inputs away from neutral, 5 rad/s
    // otherwise). Off: the 10 rad/s command filter of NASA TP-1538.
    void set_roll_prefilter(bool on) noexcept { roll_prefilter_on_ = on; }
    // Also the software rate limits and the full flaperon servoactuators
=======
    // Also the software rate limits and the full flaperon and rudder
    // servoactuators
>>>>>>> claude/fm-dfcs-actuators-pgtnws
    // (off until the digital roll and yaw laws are in, see f16_flcs.cpp).
    void set_full_output_stage(bool on) noexcept;
    [[nodiscard]] double alpha_filtered() const noexcept { return alpha_f_.output(); }

    // Flap schedules (Dykhoff 1989), also used by the trim solver.
    // Trailing-edge flap command, deg, + down: F11 with the gear handle down
    // plus the transonic F9.
    [[nodiscard]] double tef_command(double qbar, double ps, bool gear_handle_down) const noexcept;
    // Least leading-edge-down deflection the leading-edge flaps may take at
    // this static pressure (table X: 0 below 10,000 ft, -2 above 15,000 ft).
    [[nodiscard]] double lef_min(double ps) const noexcept;
    // Leading-edge flap position for a steady angle of attack in the air.
    // Largest roll-rate command, deg/s (Dykhoff 1989 figure 5): impact
    // pressure in Pa, filtered angle of attack and tail command in deg.
    [[nodiscard]] double roll_limit(double qc, double alpha_deg, double dh_cmd_deg,
                                    bool gear_handle_down) const noexcept;
    [[nodiscard]] double lef_steady(double alpha_deg, double qbar, double ps) const noexcept;

    // Maximum stick and pedal forces of the command gradients (figures
    // 62(e), 65(b); roll: 17.6 lb, Dykhoff 1989 table VII), for mapping
    // normalized controls. The roll breakout is 1 lb.
    static constexpr double kPitchForceAft = 180.0;
    static constexpr double kPitchForceFwd = 80.0;
    static constexpr double kNPerLb = 4.4482216152605;
    static constexpr double kRollForce = 17.6 * kNPerLb;
    static constexpr double kRollBreakout = 1.0 * kNPerLb;
    static constexpr double kPedalForce = 470.0;

    // Everything step() and reset() change, for FM state snapshots
    // (filter memories, integrator, actuators, surface positions), each
    // value with a group and a name: v(group, name, value). The order is
    // the state layout.
    template <typename Self, typename V>
    static void visit_state(Self& self, V&& v) {
        Tf1::visit_state(self.pitch_force_lag_, "flcs.pitch_force_lag", v);
        Tf1::visit_state(self.n_cmd_lag_, "flcs.n_cmd_lag", v);
        Tf1::visit_state(self.alpha_f_, "flcs.alpha_filter", v);
        Tf1::visit_state(self.q_washout_, "flcs.q_washout", v);
        Tf1::visit_state(self.an_lag_, "flcs.an_lag", v);
        Tf1::visit_state(self.pitch_lead_, "flcs.pitch_lead", v);
        Tf1::visit_state(self.roll_force_lag_, "flcs.roll_force_lag", v);
        Tf1::visit_state(self.roll_cmd_lag_, "flcs.roll_cmd_lag", v);
        Tf1::visit_state(self.roll_shape_pos_, "flcs.roll_shape_pos", v);
        Tf1::visit_state(self.roll_shape_neg_, "flcs.roll_shape_neg", v);
        Tf1::visit_state(self.p_lag_, "flcs.p_lag", v);
        Tf1::visit_state(self.pedal_lag_, "flcs.pedal_lag", v);
        Tf1::visit_state(self.r_lag_, "flcs.r_lag", v);
        Tf1::visit_state(self.yaw_lead_, "flcs.yaw_lead", v);
        Tf1::visit_state(self.yaw_washout_, "flcs.yaw_washout", v);
        Tf1::visit_state(self.lef_lead_, "flcs.lef_lead", v);
        Tf2::visit_state(self.p_lead_, "flcs.p_lead", v);
        v("flcs", "integrator", self.integrator_);
        v("flcs", "dh_cmd", self.dh_cmd_);
        v("flcs", "gear_blend", self.gear_blend_);
        v("flcs", "on_ground", self.on_ground_);
        v("flcs", "roll_feedforward_on", self.roll_ff_on_);
        v("flcs", "roll_limit_on", self.roll_limit_on_);
        v("flcs", "roll_prefilter_on", self.roll_prefilter_on_);
        v("flcs", "roll_prefilter", self.roll_prefilter_);
        v("flcs", "digital_servos", self.digital_servos_);
        v("flcs", "full_output_stage", self.full_output_stage_);
        Servo::visit_state(self.stab_left_, "servo.stab_left", "servo.stab_left.fast1",
                           "servo.stab_left.fast2", v);
        Servo::visit_state(self.stab_right_, "servo.stab_right", "servo.stab_right.fast1",
                           "servo.stab_right.fast2", v);
        Servo::visit_state(self.flaperon_a_, "servo.flaperon_a", "servo.flaperon_a.fast1",
                           "servo.flaperon_a.fast2", v);
        Servo::visit_state(self.flaperon_b_, "servo.flaperon_b", "servo.flaperon_b.fast1",
                           "servo.flaperon_b.fast2", v);
        Servo::visit_state(self.rudder_, "servo.rudder", "servo.rudder.fast1", "servo.rudder.fast2",
                           v);
        v("actuator", "lef", self.lef_.pos);
        v("actuator", "tef", self.tef_.pos);
        v("surface", "dh", self.pos_.dh);
        v("surface", "dd", self.pos_.dd);
        v("surface", "da", self.pos_.da);
        v("surface", "dr", self.pos_.dr);
        v("surface", "dlef", self.pos_.dlef);
        v("surface", "dtef", self.pos_.dtef);
    }

private:
    std::shared_ptr<const F16FlcsData> d_;
    double dt_;

    // Pitch
    Tf1 pitch_force_lag_, n_cmd_lag_, alpha_f_, q_washout_, an_lag_, pitch_lead_;
    double integrator_ = 0.0;
    double dh_cmd_ = 0.0;
    bool on_ground_ = false;
    // 0 cruise gains .. 1 slow-flight gains (1 minus the fader of the diagram)
    double gear_blend_ = 0.0;
    // Roll
    Tf1 roll_force_lag_, roll_cmd_lag_, roll_shape_pos_, roll_shape_neg_, p_lag_;
    Tf2 p_lead_;
    bool roll_ff_on_ = true;
    bool roll_limit_on_ = true;
    bool roll_prefilter_on_ = true;
    double roll_prefilter_ = 0.0;  // output of the N25 prefilter, deg/s
    // Yaw
    Tf1 pedal_lag_, r_lag_, yaw_lead_, yaw_washout_;
    // Leading-edge flap
    Tf1 lef_lead_;

    // Flaperon a carries flap plus roll command, flaperon b flap minus roll.
    Servo stab_left_, stab_right_, flaperon_a_, flaperon_b_, rudder_;
    Actuator lef_, tef_;
    bool digital_servos_ = true;
    bool full_output_stage_ = false;
    Surfaces pos_;
};

}  // namespace viper::fm
