// F-16 flight control system: "control system A" of NASA TP-1538,
// appendix A and figures 62-65 (printed pages 34-35, 210-217).
//
// Pitch: g-command CAS with alpha limiter (0.322 g/deg above 15 deg, 1.322
// g/deg above 20.4 deg, about 25 deg in 1 g), pitch-rate and normal
// acceleration feedback, forward-loop integrator and alpha feedback for
// static stability. Roll: roll-rate command, up to 308 deg/s, plus an
// estimated aileron feed-forward that is not in TP-1538 (see below). Yaw: rudder
// command faded out from 20 to 30 deg alpha, stability-axis yaw damper,
// lateral acceleration feedback and the aileron-rudder interconnect. Above
// 29 deg alpha the departure/spin-prevention mode drives ailerons and rudder
// from yaw rate. Leading-edge flaps follow alpha and qbar/ps.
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
// The gear-up law stays system A of TP-1538.
//
// Gains and filters are as printed in the block diagrams; the schedules are
// the digitized figures in data/fm/tp1538/flcs_*.csv.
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
    Table1 roll_gradient, rudder_gradient, roll_feedforward;
    // Dykhoff 1989: stick gradient of the slow-flight law (lb), flap schedules.
    Table1 slow_gradient, tef_f11, tef_f9;
    // Slow-flight gains and limits (data/fm/dykhoff1989/flcs_constants.csv)
    double sf_q_gain = 0.0, sf_alpha_gain = 0.0, sf_alpha_bias = 0.0, sf_fade_time = 1.0;
    double sf_neg_limit = -4.0, sf_limiter_alpha = 0.0, sf_static_add = 0.0;
    double ground_cmd_gain = 1.0, ground_int_feedback = 0.0;
    double stick_lb_per_n_aft = 0.0, stick_lb_per_n_fwd = 0.0;
    double lef_min_low = 0.0, lef_min_high = 0.0, lef_ground = 0.0;
    double tef_bandwidth = 8.0, tef_rate = 5.0;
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
    [[nodiscard]] double alpha_filtered() const noexcept { return alpha_f_.output(); }

    // Flap schedules (Dykhoff 1989), also used by the trim solver.
    // Trailing-edge flap command, deg, + down: F11 with the gear handle down
    // plus the transonic F9.
    [[nodiscard]] double tef_command(double qbar, double ps, bool gear_handle_down) const noexcept;
    // Least leading-edge-down deflection the leading-edge flaps may take at
    // this static pressure (table X: 0 below 10,000 ft, -2 above 15,000 ft).
    [[nodiscard]] double lef_min(double ps) const noexcept;
    // Leading-edge flap position for a steady angle of attack in the air.
    [[nodiscard]] double lef_steady(double alpha_deg, double qbar, double ps) const noexcept;

    // Maximum stick and pedal forces of the command gradients (figures
    // 62(e), 64(b), 65(b)), for mapping normalized controls.
    static constexpr double kPitchForceAft = 180.0;
    static constexpr double kPitchForceFwd = 80.0;
    static constexpr double kRollForce = 75.0;
    static constexpr double kPedalForce = 470.0;

    // Everything step() and reset() change, for FM state snapshots
    // (filter memories, integrator, actuators, surface positions).
    template <typename Self, typename V>
    static void visit_state(Self& self, V&& v) {
        for (auto* f :
             {&self.pitch_force_lag_, &self.n_cmd_lag_, &self.alpha_f_, &self.q_washout_,
              &self.an_lag_, &self.pitch_lead_, &self.roll_force_lag_, &self.roll_cmd_lag_,
              &self.roll_shape_pos_, &self.roll_shape_neg_, &self.p_lag_, &self.pedal_lag_,
              &self.r_lag_, &self.yaw_lead_, &self.yaw_washout_, &self.lef_lead_}) {
            Tf1::visit_state(*f, v);
        }
        Tf2::visit_state(self.p_lead_, v);
        v(self.integrator_);
        v(self.dh_cmd_);
        v(self.gear_blend_);
        v(self.on_ground_);
        v(self.roll_ff_on_);
        for (auto* a : {&self.stab_left_, &self.stab_right_, &self.aileron_, &self.rudder_,
                        &self.lef_, &self.tef_}) {
            v(a->pos);
        }
        v(self.pos_.dh);
        v(self.pos_.dd);
        v(self.pos_.da);
        v(self.pos_.dr);
        v(self.pos_.dlef);
        v(self.pos_.dtef);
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
    // Yaw
    Tf1 pedal_lag_, r_lag_, yaw_lead_, yaw_washout_;
    // Leading-edge flap
    Tf1 lef_lead_;

    Actuator stab_left_, stab_right_, aileron_, rudder_, lef_, tef_;
    Surfaces pos_;
};

}  // namespace viper::fm
