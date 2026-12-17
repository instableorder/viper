#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/flight/flight.hpp>
#include <viper/fm/f16_flcs.hpp>
#include <viper/sim/components.hpp>

#include <algorithm>
#include <cmath>

namespace viper::flight {

namespace {

using input::AxisRange;
using input::OnLoss;

// Trim limits of the FLCS (f16_flcs.cpp): +-2.4 g, +-40 deg/s, +-8 deg.
constexpr double kPitchTrimLimit = 2.4;
constexpr double kRollTrimLimit = 40.0;
constexpr double kYawTrimLimit = 8.0;

// Breakout forces of the FLCS stick gradients (data/fm/tp1538/
// flcs_pitch_gradient.csv and flcs_roll_gradient.csv: no command within
// +-9 N in pitch and +-5.5 N in roll), as fractions of full stick.
constexpr double kPitchBreakoutAft = 9.0 / fm::F16Flcs::kPitchForceAft;
constexpr double kPitchBreakoutFwd = 9.0 / fm::F16Flcs::kPitchForceFwd;
constexpr double kRollBreakout = 5.5 / fm::F16Flcs::kRollForce;

// The flight model reads the stick as force (the F-16's side stick barely
// moves), which is right for force-sensing sticks (the default). On a stick
// that moves, the breakout is dead travel: 11 % of the forward throw
// commands nothing. flight.displacement_stick = 1 skips it: any deflection
// starts just past the breakout, and full stick is still full force.
double skip_breakout(double x, double breakout_pos, double breakout_neg) noexcept {
    if (x > 0.0) {
        return breakout_pos + x * (1.0 - breakout_pos);
    }
    if (x < 0.0) {
        return -breakout_neg + x * (1.0 - breakout_neg);
    }
    return 0.0;
}

}  // namespace

const input::ControlSet& control_set() {
    static const input::ControlSet set{
        .axes =
            {
                {"pitch", AxisRange::Bipolar, OnLoss::Neutral, "stick, -1 forward .. +1 aft"},
                {"roll", AxisRange::Bipolar, OnLoss::Neutral, "stick, -1 left .. +1 right"},
                {"yaw", AxisRange::Bipolar, OnLoss::Neutral, "rudder pedals, + right"},
                {"throttle", AxisRange::Unipolar, OnLoss::Hold,
                 "0 idle .. 0.77 military .. 1 full afterburner"},
                {"brake_left", AxisRange::Unipolar, OnLoss::Neutral, "left toe brake"},
                {"brake_right", AxisRange::Unipolar, OnLoss::Neutral, "right toe brake"},
            },
        .actions =
            {
                {"gear_toggle", false, "landing gear handle up/down"},
                {"gear_up", false, "landing gear up"},
                {"gear_down", false, "landing gear down"},
                {"speedbrake_out", false, "speed brakes open"},
                {"speedbrake_in", false, "speed brakes close"},
                {"speedbrake_toggle", false, "speed brakes open/close"},
                {"trim_nose_down", false, "pitch trim, nose down (hold)"},
                {"trim_nose_up", false, "pitch trim, nose up (hold)"},
                {"trim_left_wing_down", false, "roll trim, left wing down (hold)"},
                {"trim_right_wing_down", false, "roll trim, right wing down (hold)"},
                {"trim_nose_left", false, "yaw trim, nose left (hold)"},
                {"trim_nose_right", false, "yaw trim, nose right (hold)"},
                {"wheel_brakes", false, "both wheel brakes, full (hold)"},
                {"nws_toggle", false, "nosewheel steering on/off"},
                {"pause", true, "pause the sim"},
                {"console", true, "open the tuning console"},
                {"binding_screen", true, "open the binding screen"},
            },
    };
    return set;
}

std::string_view default_bindings_text() {
    // Keyboard flying (M6 acceptance: a whole flight without a HOTAS), plus
    // known HOTAS profiles; a profile whose device is not connected is inert.
    // Arrows: stick, returning to centre when released. Z/X: rudder.
    // Page Up/Down or +/- (keypad): throttle, which stays where it is put.
    return R"(# Viper bindings, format 1 (see engine/input/include/viper/input/bindings.hpp)
# Keyboard defaults and known HOTAS profiles. Change them in the binding screen (F2).

keyaxis pitch keyboard minus=Up plus=Down rate=1.5 return=3
keyaxis roll keyboard minus=Left plus=Right rate=2 return=4
keyaxis yaw keyboard minus=Z plus=X rate=2 return=4
keyaxis throttle keyboard minus=PageDown plus=PageUp rate=0.4 hold
keyaxis throttle keyboard minus="Keypad -" plus="Keypad +" rate=0.4 hold

button gear_toggle keyboard key=G
button speedbrake_toggle keyboard key=B
button wheel_brakes keyboard key=W
button nws_toggle keyboard key=N
button trim_nose_down keyboard key=";"
button trim_nose_up keyboard key=.
button trim_left_wing_down keyboard key=,
button trim_right_wing_down keyboard key=/
button trim_nose_left keyboard key=[
button trim_nose_right keyboard key=]
button pause keyboard key=Pause
button pause keyboard key=P
button console keyboard key=F1
button binding_screen keyboard key=F2

# WinWing Orion 2 with the F-16 grips: stick base (pid 0xbeaa) and throttle
# base II (pid 0xbe68), numbered as SDL reports them on Linux (measured with
# viper_input_probe, 2026-12-15). Stick: axis 0 roll (+ right), axis 1 pitch
# (- forward), no dead zone: the F-16 base senses force, and the FLCS
# breakout does that job, as in the jet. Throttle: axes 3 and 4 are the two levers (+1 at OFF, idle
# near +0.87, -1 at full afterburner); buttons 40/41 the gear handle up/down.
# The afterburner detent sits at about 70 % of the travel past idle (owner's
# unit, recorded flight: the lever resting on it read 70.3 %). A short flat
# band around it maps to military (77 %), so resting on the detent is
# always full MIL and never a few percent short.
# Below the idle detent (OFF) reads 0 until engine start/stop exists.
device winwing-stick vid=0x4098 pid=0xbeaa instance=0 name="WinWing Orion Joystick Base 2 + F-16 grip"
device winwing-throttle vid=0x4098 pid=0xbe68 instance=0 name="WinWing Orion Throttle Base II + F-16 grip"
axis roll winwing-stick axis=0
axis pitch winwing-stick axis=1
axis throttle winwing-throttle axis=3 invert deadzone=0.07 map=0:0,0.68:0.77,0.73:0.77,1:1
button gear_up winwing-throttle button=40
button gear_down winwing-throttle button=41
)";
}

// --- presentation ---------------------------------------------------------------

JetView JetView::lerp(const JetView& a, const JetView& b, double t) {
    JetView v = b;
    v.ecef = a.ecef + (b.ecef - a.ecef) * t;
    v.velocity = a.velocity + (b.velocity - a.velocity) * t;
    v.attitude = sim::lerp_attitude(a.attitude, b.attitude, t);
    const auto mix = [t](double x, double y) { return x + (y - x) * t; };
    v.data.altitude = mix(a.data.altitude, b.data.altitude);
    v.data.cas = mix(a.data.cas, b.data.cas);
    v.data.tas = mix(a.data.tas, b.data.tas);
    v.data.mach = mix(a.data.mach, b.data.mach);
    v.data.alpha_deg = mix(a.data.alpha_deg, b.data.alpha_deg);
    v.data.nz = mix(a.data.nz, b.data.nz);
    v.data.vertical_speed = mix(a.data.vertical_speed, b.data.vertical_speed);
    v.power = mix(a.power, b.power);
    v.gear = mix(a.gear, b.gear);
    return v;  // the Euler angles snap to the newer tick (no wrap-around lerp here)
}

// --- the world -------------------------------------------------------------------

struct Flight::Tunings {
    sim::TunableHandle pitch_trim_rate;
    sim::TunableHandle roll_trim_rate;
    sim::TunableHandle yaw_trim_rate;
    sim::TunableHandle displacement_stick;
    sim::TunableHandle wind_from;
    sim::TunableHandle wind_speed;
};

Flight::Flight(sim::World& world, const std::filesystem::path& data_dir)
    : jet_(std::make_unique<fm::F16>(data_dir / "fm")),
      terrain_(0.0),
      tunings_(std::make_unique<Tunings>()) {
    sim::Ecs& ecs = world.ecs();
    sim::register_engine_components(ecs);
    ecs.register_component<PilotControls>();
    ecs.register_component<FmState>();

    sim::Tunables& t = world.tunables();
    tunings_->pitch_trim_rate =
        t.add({"flight.pitch_trim_rate", 0.5, 0.0, 5.0, "g/s", "pitch trim speed while held"});
    tunings_->roll_trim_rate =
        t.add({"flight.roll_trim_rate", 8.0, 0.0, 40.0, "deg/s/s", "roll trim speed while held"});
    tunings_->yaw_trim_rate =
        t.add({"flight.yaw_trim_rate", 2.0, 0.0, 10.0, "deg/s", "yaw trim speed while held"});
    tunings_->displacement_stick =
        t.add({"flight.displacement_stick", 0.0, 0.0, 1.0, "",
               "0: stick reads force (force-sensing sticks, TP-1538); 1: stick moves, skip the "
               "FLCS breakout"});
    tunings_->wind_from = t.add({"flight.wind_from", 0.0, 0.0, 360.0, "deg",
                                 "direction the wind blows from, true (steady, all altitudes)"});
    tunings_->wind_speed = t.add({"flight.wind_speed", 0.0, 0.0, 150.0, "kt", "wind speed"});

    world.add_system(sim::RateGroup::Physics, "flight.physics",
                     [this](sim::World& w) { physics(w); });
    for (const sim::CommandType type : {command::kAxis, command::kAction}) {
        world.on_command(type, [this](sim::World& w, const sim::Command& c) { on_command(w, c); });
    }
    world.on_loaded([this](sim::World& w) { restore(w); });
}

Flight::~Flight() = default;

void Flight::update_wind(const sim::World& world) {
    constexpr double kRad = 0.017453292519943295;
    const sim::Tunables& t = world.tunables();
    const double from = t.get(tunings_->wind_from) * kRad;
    const double speed = t.get(tunings_->wind_speed) * (1852.0 / 3600.0);
    // The air moves away from where the wind comes from.
    atm_.wind_ned = {-speed * core::dm::cos(from), -speed * core::dm::sin(from), 0.0};
}

void Flight::populate(sim::World& world, const Spawn& spawn) {
    constexpr double kRad = 0.017453292519943295;
    world.tunables().set(tunings_->wind_from.index, spawn.wind_from_deg);
    world.tunables().set(tunings_->wind_speed.index, spawn.wind_kt);
    update_wind(world);
    terrain_ = fm::FlatTerrain{spawn.elevation};
    const bool airborne = spawn.altitude > 0.0;
    jet_->set_loadout(spawn.loadout);
    if (airborne) {
        if (!jet_->place_in_air(spawn.lat_deg * kRad, spawn.lon_deg * kRad, spawn.altitude,
                                spawn.heading_deg * kRad, spawn.tas, atm_, spawn.fuel_fraction)) {
            VIPER_LOG_WARN("flight", "no trim at {:.0f} m, {:.0f} m/s", spawn.altitude, spawn.tas);
        }
    } else {
        jet_->place_on_ground(spawn.lat_deg * kRad, spawn.lon_deg * kRad, spawn.heading_deg * kRad,
                              ground(), 0.0, spawn.fuel_fraction);
    }
    sim::Ecs& ecs = world.ecs();
    const sim::Entity e = ecs.create<PilotControls, FmState>();
    ecs.get<PilotControls>(e) = PilotControls{};  // create() zero-fills
    if (airborne) {
        PilotControls& pc = ecs.get<PilotControls>(e);
        pc.gear_down = false;
        pc.axes[axis::kThrottle] = jet_->trim_throttle();
    }
    FmState& st = ecs.get<FmState>(e);
    st.ground_elevation = spawn.elevation;
    st.geoid_undulation = atm_.geoid_undulation;
    st.layout = jet_->state_layout();
    st.data = jet_->data().fingerprint;
    st.size = static_cast<std::uint32_t>(jet_->save_state(st.values));
    VIPER_LOG_INFO("flight", "F-16 {} at {:.4f} {:.4f}, heading {:.0f}, {} state values",
                   airborne ? "in the air" : "on the ground", spawn.lat_deg, spawn.lon_deg,
                   spawn.heading_deg, st.size);
}

void Flight::restore(sim::World& world) {
    update_wind(world);
    world.ecs().each<FmState>([&](sim::Entity, const FmState& st) {
        terrain_ = fm::FlatTerrain{st.ground_elevation};
        atm_.geoid_undulation = st.geoid_undulation;
        const std::span<const double> values{st.values.data(), st.size};
        if (st.layout != jet_->state_layout()) {
            VIPER_LOG_ERROR("flight",
                            "snapshot FM state was saved by a build with another state layout "
                            "({:016x}, this build {:016x}): not loaded",
                            st.layout, jet_->state_layout());
        } else if (st.data != jet_->data().fingerprint) {
            VIPER_LOG_ERROR("flight",
                            "snapshot FM state was flown with other flight-model data "
                            "({:016x}, this build {:016x}): not loaded",
                            st.data, jet_->data().fingerprint);
        } else if (!jet_->load_state(values)) {
            VIPER_LOG_ERROR("flight", "snapshot FM state has {} values, this build expects {}",
                            st.size, jet_->state_size());
        }
    });
}

void Flight::on_command(sim::World& world, const sim::Command& c) {
    world.ecs().each<PilotControls>([&](sim::Entity, PilotControls& pc) {
        if (c.type == command::kAxis) {
            if (c.target < axis::kCount) {
                const bool unipolar =
                    control_set().axes[c.target].range == input::AxisRange::Unipolar;
                pc.axes[c.target] = std::clamp(c.value, unipolar ? 0.0 : -1.0, 1.0);
            }
            return;
        }
        if (c.target >= action::kCount || control_set().actions[c.target].local) {
            return;
        }
        const bool pressed = c.value != 0.0;
        pc.held[c.target] = pressed ? 1 : 0;
        if (!pressed) {
            return;
        }
        switch (c.target) {
            case action::kGearToggle: pc.gear_down = !pc.gear_down; break;
            case action::kGearUp: pc.gear_down = false; break;
            case action::kGearDown: pc.gear_down = true; break;
            case action::kSpeedBrakeOut: pc.speed_brake = true; break;
            case action::kSpeedBrakeIn: pc.speed_brake = false; break;
            case action::kSpeedBrakeToggle: pc.speed_brake = !pc.speed_brake; break;
            case action::kNwsToggle: pc.nosewheel_steering = !pc.nosewheel_steering; break;
            default: break;  // held actions act in physics()
        }
    });
}

void Flight::physics(sim::World& world) {
    VIPER_PROFILE_ZONE("flight.physics");
    constexpr double dt = sim::kTickSeconds;
    const sim::Tunables& t = world.tunables();
    const double pitch_rate = t.get(tunings_->pitch_trim_rate);
    const double roll_rate = t.get(tunings_->roll_trim_rate);
    const double yaw_rate = t.get(tunings_->yaw_trim_rate);
    const bool displacement = t.get(tunings_->displacement_stick) >= 0.5;
    update_wind(world);

    world.ecs().each<PilotControls, FmState>([&](sim::Entity, PilotControls& pc, FmState& st) {
        const auto held = [&](std::size_t a) { return pc.held[a] != 0 ? 1.0 : 0.0; };
        pc.pitch_trim =
            std::clamp(pc.pitch_trim + (held(action::kTrimNoseUp) - held(action::kTrimNoseDown)) *
                                           pitch_rate * dt,
                       -kPitchTrimLimit, kPitchTrimLimit);
        pc.roll_trim = std::clamp(
            pc.roll_trim + (held(action::kTrimRightWingDown) - held(action::kTrimLeftWingDown)) *
                               roll_rate * dt,
            -kRollTrimLimit, kRollTrimLimit);
        pc.yaw_trim =
            std::clamp(pc.yaw_trim + (held(action::kTrimNoseRight) - held(action::kTrimNoseLeft)) *
                                         yaw_rate * dt,
                       -kYawTrimLimit, kYawTrimLimit);

        fm::Controls c;
        c.pitch = pc.axes[axis::kPitch];
        c.roll = pc.axes[axis::kRoll];
        if (displacement) {
            c.pitch = skip_breakout(c.pitch, kPitchBreakoutAft, kPitchBreakoutFwd);
            c.roll = skip_breakout(c.roll, kRollBreakout, kRollBreakout);
        }
        c.yaw = pc.axes[axis::kYaw];
        c.throttle = pc.axes[axis::kThrottle];
        const double both = held(action::kWheelBrakes);
        c.brake_left = std::max(pc.axes[axis::kBrakeLeft], both);
        c.brake_right = std::max(pc.axes[axis::kBrakeRight], both);
        c.pitch_trim = pc.pitch_trim;
        c.roll_trim = pc.roll_trim;
        c.yaw_trim = pc.yaw_trim;
        c.speed_brake = pc.speed_brake;
        c.gear_down = pc.gear_down;
        c.nosewheel_steering = pc.nosewheel_steering;
        const bool was_failed = jet_->failed();
        jet_->step(c, ground(), atm_);
        if (jet_->failed() && !was_failed) {
            VIPER_LOG_ERROR("flight",
                            "flight model produced a non-finite value at t = {:.2f} s: "
                            "the aircraft is frozen at its last good state",
                            jet_->time());
        }
        st.size = static_cast<std::uint32_t>(jet_->save_state(st.values));
    });
}

std::vector<sim::EntityPose> Flight::entities(const sim::World& world) const {
    std::vector<sim::EntityPose> out;
    world.ecs().each_chunk<PilotControls>(
        [&](std::uint32_t n, const sim::Entity* entities, const PilotControls*) {
            if (n == 0) {
                return;
            }
            out.push_back({entities[0].bits, kind::kF16, jet_->state().position,
                           jet_->state().velocity, jet_->state().attitude});
        });
    return out;
}

JetView Flight::view(const sim::World& world) const {
    JetView v;
    world.ecs().each_chunk<PilotControls>(
        [&](std::uint32_t n, const sim::Entity*, const PilotControls* rows) {
            if (n == 0) {
                return;
            }
            const PilotControls& pc = rows[0];
            v.axes = pc.axes;
            v.speed_brake = pc.speed_brake;
            v.nws = pc.nosewheel_steering;
            v.pitch_trim = pc.pitch_trim;
            v.roll_trim = pc.roll_trim;
            v.yaw_trim = pc.yaw_trim;
        });
    v.ecef = jet_->state().position;
    v.velocity = jet_->state().velocity;
    v.attitude = jet_->state().attitude;
    v.data = jet_->flight_data(atm_);
    v.power = jet_->engine().power();
    v.gear = jet_->gear_position();
    return v;
}

}  // namespace viper::flight
