#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/flight/f16_vehicle.hpp>
#include <viper/fm/f16_flcs.hpp>
#include <viper/fm/table.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <array>
#include <map>
#include <span>
#include <stdexcept>
#include <string>

namespace viper::flight {

namespace {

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

// A data value that must fit a byte (a side, a damage class).
std::uint8_t byte_constant(const std::map<std::string, double>& c, const std::string& key) {
    const double v = fm::constant(c, key);
    if (!(v >= 0.0 && v <= 255.0)) {
        throw std::runtime_error("data/world: " + key + " must be 0 to 255");
    }
    return static_cast<std::uint8_t>(v);
}

constexpr std::array<sim::CommandType, 2> kCommandTypes{command::kAxis, command::kAction};

// The ids in flight.hpp and the allocation table agree.
static_assert(PilotControls::kComponentId == world::component::kPilotControls);
static_assert(FmState::kComponentId == world::component::kFmState);
static_assert(kind::kF16 == world::kind::kJet);

}  // namespace

struct F16Vehicle::Tunings {
    sim::TunableHandle pitch_trim_rate;
    sim::TunableHandle roll_trim_rate;
    sim::TunableHandle yaw_trim_rate;
    sim::TunableHandle displacement_stick;
    // How the jet looks to sensors (data/world, all tuning values).
    fm::Table1 heat_by_power;  // engine heat by power, percent
    fm::Table1 skin_by_mach;   // skin heat by Mach number
    std::map<std::string, double> body;
};

F16Vehicle::F16Vehicle(sim::World& world, const std::filesystem::path& data_dir,
                       world::Environment& env)
    : jet_(std::make_unique<fm::F16>(data_dir / "fm")),
      env_(env),
      tunings_(std::make_unique<Tunings>()) {
    sim::Ecs& ecs = world.ecs();
    const std::filesystem::path world_dir = data_dir / "world";
    tunings_->heat_by_power = fm::load_table1(world_dir / "signature_jet.csv");
    tunings_->skin_by_mach = fm::load_table1(world_dir / "signature_jet_skin.csv");
    tunings_->body = fm::load_constants(world_dir / "signature_jet_body.csv");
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
}

F16Vehicle::~F16Vehicle() = default;

std::span<const sim::CommandType> F16Vehicle::command_types() const noexcept {
    return kCommandTypes;
}

sim::Entity F16Vehicle::spawn(sim::World& world, const Spawn& spawn) {
    constexpr double kRad = 0.017453292519943295;
    sim::Ecs& ecs = world.ecs();
    bool exists = false;
    ecs.each_chunk<FmState>(
        [&](std::uint32_t n, const sim::Entity*, const FmState*) { exists = exists || n > 0; });
    if (exists) {
        VIPER_LOG_ERROR("flight", "this world already has an F-16: one per world for now");
        return {};
    }
    const bool airborne = spawn.altitude > 0.0;
    jet_->set_loadout(spawn.loadout);
    if (airborne) {
        if (!jet_->place_in_air(spawn.lat_deg * kRad, spawn.lon_deg * kRad, spawn.altitude,
                                spawn.heading_deg * kRad, spawn.tas, env_.atmosphere(),
                                spawn.fuel_fraction)) {
            VIPER_LOG_WARN("flight", "no trim at {:.0f} m, {:.0f} m/s", spawn.altitude, spawn.tas);
        }
    } else {
        jet_->place_on_ground(spawn.lat_deg * kRad, spawn.lon_deg * kRad, spawn.heading_deg * kRad,
                              env_.ground(), 0.0, spawn.fuel_fraction);
    }
    const sim::Entity e = ecs.create<PilotControls, FmState, world::Kinematics, world::Signature,
                                     world::Emitter, world::Designation, world::Health>();
    ecs.get<PilotControls>(e) = PilotControls{};  // create() zero-fills
    if (airborne) {
        PilotControls& pc = ecs.get<PilotControls>(e);
        pc.gear_down = false;
        pc.axes[axis::kThrottle] = jet_->trim_throttle();
    }
    FmState& st = ecs.get<FmState>(e);
    st.ground_elevation = spawn.elevation;
    st.geoid_undulation = env_.atmosphere().geoid_undulation;
    st.layout = jet_->state_layout();
    st.data = jet_->data().fingerprint;
    st.size = static_cast<std::uint32_t>(jet_->save_state(st.values));
    const auto& body = tunings_->body;
    world::Signature& sig = ecs.get<world::Signature>(e);
    sig.heat_aspect = {fm::constant(body, "heat_nose"), fm::constant(body, "heat_beam"),
                       fm::constant(body, "heat_tail")};
    sig.rcs = {fm::constant(body, "rcs_nose"), fm::constant(body, "rcs_beam"),
               fm::constant(body, "rcs_tail")};
    sig.size = fm::constant(body, "size");
    sig.category = world::category::kAir;
    sig.side = byte_constant(body, "side");
    sig.hardness = byte_constant(body, "hardness");
    ecs.get<world::Health>(e).value = fm::constant(body, "health");
    ecs.get<world::Emitter>(e).boresight_body = {1.0, 0.0, 0.0};
    publish(ecs.get<world::Kinematics>(e), sig, true);
    VIPER_LOG_INFO("flight", "F-16 {} at {:.4f} {:.4f}, heading {:.0f}, {} state values",
                   airborne ? "in the air" : "on the ground", spawn.lat_deg, spawn.lon_deg,
                   spawn.heading_deg, st.size);
    return e;
}

void F16Vehicle::publish(world::Kinematics& k, world::Signature& sig, bool first) const {
    const fm::BodyState& s = jet_->state();
    constexpr double dt = sim::kTickSeconds;
    k.acceleration = first ? sim::Vec3{} : (s.velocity - k.velocity) / dt;
    k.ecef = s.position;
    k.velocity = s.velocity;
    k.attitude = s.attitude;
    sig.heat = tunings_->heat_by_power(jet_->engine().power());
    sig.skin_heat = tunings_->skin_by_mach(jet_->flight_data(env_.atmosphere()).mach);
}

void F16Vehicle::restore(sim::World& world) {
    world.ecs().each<FmState>([&](sim::Entity e, const FmState& st) {
        if (!world.ecs().has<world::Kinematics>(e) || !world.ecs().has<world::Signature>(e)) {
            VIPER_LOG_ERROR("flight",
                            "the jet in this snapshot lacks the shared world components "
                            "(saved by an older build): it will not fly");
        }
        env_.set_flat_elevation(st.ground_elevation);
        env_.atmosphere().geoid_undulation = st.geoid_undulation;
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

void F16Vehicle::control(sim::World& world, const sim::Command& c) {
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
            default: break;  // held actions act in step()
        }
    });
}

void F16Vehicle::step(sim::World& world) {
    VIPER_PROFILE_ZONE("f16.step");
    constexpr double dt = sim::kTickSeconds;
    const sim::Tunables& t = world.tunables();
    const double pitch_rate = t.get(tunings_->pitch_trim_rate);
    const double roll_rate = t.get(tunings_->roll_trim_rate);
    const double yaw_rate = t.get(tunings_->yaw_trim_rate);
    const bool displacement = t.get(tunings_->displacement_stick) >= 0.5;

    world.ecs().each<PilotControls, FmState, world::Kinematics, world::Signature>(
        [&](sim::Entity, PilotControls& pc, FmState& st, world::Kinematics& kin,
            world::Signature& sig) {
            const auto held = [&](std::size_t a) { return pc.held[a] != 0 ? 1.0 : 0.0; };
            pc.pitch_trim = std::clamp(
                pc.pitch_trim +
                    (held(action::kTrimNoseUp) - held(action::kTrimNoseDown)) * pitch_rate * dt,
                -kPitchTrimLimit, kPitchTrimLimit);
            pc.roll_trim = std::clamp(pc.roll_trim + (held(action::kTrimRightWingDown) -
                                                      held(action::kTrimLeftWingDown)) *
                                                         roll_rate * dt,
                                      -kRollTrimLimit, kRollTrimLimit);
            pc.yaw_trim = std::clamp(
                pc.yaw_trim +
                    (held(action::kTrimNoseRight) - held(action::kTrimNoseLeft)) * yaw_rate * dt,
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
            jet_->step(c, env_.ground(), env_.atmosphere());
            if (jet_->failed() && !was_failed) {
                VIPER_LOG_ERROR("flight",
                                "flight model produced a non-finite value at t = {:.2f} s: "
                                "the aircraft is frozen at its last good state",
                                jet_->time());
            }
            st.size = static_cast<std::uint32_t>(jet_->save_state(st.values));
            publish(kin, sig, false);
        });
}

void F16Vehicle::collect(const sim::World& world, std::vector<sim::VehicleState>& out) const {
    const sim::Ecs& ecs = world.ecs();
    ecs.each_chunk<FmState>([&](std::uint32_t n, const sim::Entity* entities, const FmState*) {
        if (n == 0) {
            return;
        }
        const fm::BodyState& s = jet_->state();
        out.push_back({ecs.sim_id(entities[0]), kind::kF16, s.position, s.velocity, s.attitude});
    });
}

}  // namespace viper::flight
