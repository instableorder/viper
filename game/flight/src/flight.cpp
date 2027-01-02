#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/flight/bandit.hpp>
#include <viper/flight/crash.hpp>
#include <viper/flight/f16_vehicle.hpp>
#include <viper/flight/flight.hpp>
#include <viper/sim/components.hpp>
#include <viper/weapons/library.hpp>
#include <viper/world/components.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>

namespace viper::flight {

namespace {

using input::AxisRange;
using input::OnLoss;

}  // namespace

const input::ControlSet& control_set() {
    using world::command::kSteerpoint;
    namespace steerpoint = world::command::steerpoint;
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
                {"master_arm_toggle", false, "master arm safe/armed"},
                {"station_next", false, "select the next station holding the same store"},
                {"weapon_release", false,
                 "release the selected store (press), end a ripple (release)"},
                {"mark_log", true, "a mark in the log: something looked wrong just now (also F10)"},
                {"view_centre", true,
                 "centre the view, in the headset where the head is (also keypad 5)"},
                {"steerpoint_next", false, "steer to the next steerpoint",
                 input::OwnCommand{kSteerpoint, steerpoint::kNext}},
                {"steerpoint_previous", false, "steer to the previous steerpoint",
                 input::OwnCommand{kSteerpoint, steerpoint::kPrevious}},
                {"ded_steerpoint", true, "the DED's page about the steerpoint on/off"},
                {"view_chase", true,
                 "the view from behind the next wingman or bandit, with Shift the previous"},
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
button master_arm_toggle keyboard key=M
button station_next keyboard key=Tab
button weapon_release keyboard key=Space
button steerpoint_next keyboard key=E
button steerpoint_previous keyboard key=Q
button ded_steerpoint keyboard key=D
button view_chase keyboard key=V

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
# Release (pickle) and trigger buttons of the grip: not measured yet, so not bound.
# Run viper_input_probe, then bind weapon_release in the binding screen (F2).
)";
}

std::size_t add_missing_default_bindings(input::Bindings& bindings) {
    constexpr std::array<std::string_view, 7> kAdded{
        "master_arm_toggle",   "station_next",   "weapon_release", "steerpoint_next",
        "steerpoint_previous", "ded_steerpoint", "view_chase"};
    input::Bindings defaults;
    std::vector<input::ParseError> errors;
    (void)input::parse_bindings(default_bindings_text(), defaults, errors);
    std::size_t added = 0;
    for (const std::string_view action : kAdded) {
        const auto bound = [&](const input::ButtonBinding& b) { return b.action == action; };
        if (std::ranges::any_of(bindings.buttons, bound)) {
            continue;
        }
        for (const input::ButtonBinding& d : defaults.buttons) {
            const auto same_source = [&](const input::ButtonBinding& b) {
                return b.source == d.source;
            };
            if (d.action == action && !std::ranges::any_of(bindings.buttons, same_source)) {
                bindings.buttons.push_back(d);
                ++added;
            }
        }
    }
    return added;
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
    v.sim_days = mix(a.sim_days, b.sim_days);
    // The rail seeker's signal and threshold are measurements like the ones
    // above; the locked flag snaps to the newer tick (the copy above).
    v.seeker_signal = mix(a.seeker_signal, b.seeker_signal);
    v.seeker_threshold = mix(a.seeker_threshold, b.seeker_threshold);
    if (a.impact_valid && b.impact_valid) {
        v.impact_point = a.impact_point + (b.impact_point - a.impact_point) * t;
    }
    if (a.has_target && b.has_target) {
        // Both ticks hold a target: the position blends. The slice has one
        // bandit, so a between-tick re-lock onto another contact cannot
        // slide the box between two targets (review 189); snapping on a
        // target-id change would need the id in JetView.
        v.target_ecef = a.target_ecef + (b.target_ecef - a.target_ecef) * t;
    }
    // The stores, the target flags and the death flag snap to the newer tick (b, copied above).
    return v;  // the Euler angles snap to the newer tick (no wrap-around lerp here)
}

// --- the world -------------------------------------------------------------------

Flight::Flight(sim::World& world, const std::filesystem::path& data_dir, world::Environment& env)
    : env_(env) {
    sim::register_engine_components(world.ecs());
    // The F-16 registers its components and tunables first: tunable order is
    // part of the saved state.
    auto f16 = std::make_unique<F16Vehicle>(world, data_dir, env_);
    sim::Tunables& t = world.tunables();
    wind_from_ = t.add({"flight.wind_from", 0.0, 0.0, 360.0, "deg",
                        "direction the wind blows from, true (steady, all altitudes)"});
    wind_speed_ = t.add({"flight.wind_speed", 0.0, 0.0, 150.0, "kt", "wind speed"});

    // The air first, then the vehicles flying through it.
    world.add_system(sim::RateGroup::Physics, "flight.environment",
                     [this](sim::World& w) { update_wind(w); });
    world.on_loaded([this](sim::World& w) { update_wind(w); });
    vehicles_ = std::make_unique<sim::Vehicles>(world);
    f16_ = &vehicles_->add(std::move(f16));
}

Flight::~Flight() = default;

void Flight::arm(sim::World& world, const weapons::WeaponLibrary& library, sim::EventBuffer* events,
                 std::span<const StoreWeapon> replace) {
    f16_->arm(world, library, events, replace);
}

sim::Entity Flight::spawn_ai(sim::World& world, const Spawn& spawn) {
    return f16_->spawn_ai(world, spawn);
}

sim::SimId Flight::player() const noexcept {
    return f16_->player();
}

const fm::F16& Flight::jet() const noexcept {
    return f16_->jet();
}

const fm::F16* Flight::jet(sim::SimId id) const noexcept {
    return f16_->jet(id);
}

const RailSeeker& Flight::rail_seeker() const noexcept {
    return f16_->rail_seeker();
}

void Flight::update_wind(const sim::World& world) {
    constexpr double kRad = 0.017453292519943295;
    const sim::Tunables& t = world.tunables();
    const double from = t.get(wind_from_) * kRad;
    const double speed = t.get(wind_speed_) * (1852.0 / 3600.0);
    // The air moves away from where the wind comes from.
    env_.atmosphere().wind_ned = {-speed * core::dm::cos(from), -speed * core::dm::sin(from), 0.0};
}

void Flight::populate(sim::World& world, const Spawn& spawn) {
    world.tunables().set(wind_from_.index, spawn.wind_from_deg);
    world.tunables().set(wind_speed_.index, spawn.wind_kt);
    update_wind(world);
    env_.set_flat_elevation(spawn.elevation);
    (void)world::ensure_clock(world.ecs(), spawn.epoch_days);
    (void)f16_->spawn(world, spawn);
}

double Flight::hull_depth(sim::SimId id) const {
    return f16_->hull_depth(id);
}

std::vector<sim::Vec3> Flight::wrecks(const sim::World& world) {
    std::vector<sim::Vec3> places;
    world.ecs().each<Crashed, world::Kinematics>(
        [&](sim::Entity, const Crashed&, const world::Kinematics& k) { places.push_back(k.ecef); });
    world.ecs().each<Bandit, world::Kinematics>(
        [&](sim::Entity, const Bandit& b, const world::Kinematics& k) {
            if (b.status == BanditStatus::Crashed) {
                places.push_back(k.ecef);
            }
        });
    return places;
}

std::vector<sim::EntityPose> Flight::entities(const sim::World& world) const {
    std::vector<sim::EntityPose> out;
    for (const sim::VehicleState& v : vehicles_->states(world)) {
        out.push_back({v.id.value, v.kind, v.ecef, v.velocity, v.attitude});
    }
    return out;
}

JetView Flight::view(const sim::World& world) const {
    JetView v;
    v.id = player();
    world.ecs().each<PilotControls>([&](sim::Entity e, const PilotControls& pc) {
        if (world.ecs().sim_id(e) != player()) {
            return;
        }
        v.axes = pc.axes;
        v.speed_brake = pc.speed_brake;
        v.nws = pc.nosewheel_steering;
        v.pitch_trim = pc.pitch_trim;
        v.roll_trim = pc.roll_trim;
        v.yaw_trim = pc.yaw_trim;
    });
    world.ecs().each_chunk<StoresControl>(
        [&](std::uint32_t n, const sim::Entity*, const StoresControl* rows) {
            if (n > 0) {
                v.master_arm = rows[0].master_arm != 0;
                v.selected_station = rows[0].selected;
                v.refusal = rows[0].last_refusal;
            }
        });
    world.ecs().each_chunk<world::Clock>(
        [&](std::uint32_t n, const sim::Entity*, const world::Clock* rows) {
            if (n > 0) {
                v.sim_days = world::sim_days(rows[0].epoch_days, world.tick());
            }
        });
    const fm::F16& jet = f16_->jet();
    v.ecef = jet.state().position;
    v.velocity = jet.state().velocity;
    v.attitude = jet.state().attitude;
    v.data = jet.flight_data(env_.atmosphere());
    v.power = jet.engine().power();
    v.gear = jet.gear_position();
    v.stores = jet.stores().store;
    v.dead = f16_->health_dead();  // the Health watcher's flag (W11)
    const sim::Entity me = world.ecs().find(player());
    v.crashed = !me.is_null() && world.ecs().has<Crashed>(me);
    // The rail seeker (W10b P4): the selected station's pre-launch seeker, as
    // its last update left it (on Systems-due steps, at every release, and on
    // a snapshot load — W10b P4 review 160 m2/m6).
    v.seeker_signal = f16_->rail_seeker().signal;
    v.seeker_threshold = f16_->rail_seeker().threshold;
    v.seeker_locked = f16_->rail_seeker().locked;
    // The radar's lock, written on the jet while it holds a Track.
    world.ecs().each<StoresControl, world::Designation>(
        [&](sim::Entity, const StoresControl&, const world::Designation& des) {
            if (des.kind == world::designation::kTrack && des.target.valid()) {
                v.has_target = true;
                v.target_ecef = des.point_ecef;
            }
        });
    // The SHOOT cue asks the same question the pickle button does (review
    // 189 M1): F16Vehicle::shot_ready mirrors release()'s gates, per weapon
    // — a store list hard-coded here would copy the mapping and go stale
    // with a third weapon.
    v.shoot_cue = f16_->shot_ready(world);
    v.impact_point = f16_->impact_point();
    v.impact_valid = f16_->impact_valid();
    return v;
}

}  // namespace viper::flight
