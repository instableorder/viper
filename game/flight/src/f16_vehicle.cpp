#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/flight/crash.hpp>
#include <viper/flight/f16_vehicle.hpp>
#include <viper/fm/f16_flcs.hpp>
#include <viper/fm/table.hpp>
#include <viper/sensors/geometry.hpp>
#include <viper/sensors/infrared.hpp>
#include <viper/sim/tick.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/weapons/release_cue.hpp>
#include <viper/weapons/seeker.hpp>
#include <viper/world/components.hpp>
#include <viper/world/decoys.hpp>

#include <algorithm>
#include <array>
#include <map>
#include <optional>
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

// Shot down: nobody flies it any more. It rolls over and over and comes down.
fm::Controls falling(bool gear_down) noexcept {
    fm::Controls c;
    c.roll = 0.5;
    c.gear_down = gear_down;
    return c;
}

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

constexpr std::array<sim::CommandType, 6> kCommandTypes{
    command::kAxis,          command::kAction,  command::kMasterArm,
    command::kSelectStation, command::kRelease, command::kDispense};

// Station sides: stations 1-4 (index 0-3) left, 6-9 right, 5 the centreline.
constexpr int side_of(std::size_t station) noexcept {
    return station < 4 ? -1 : (station > 4 ? 1 : 0);
}

// Below this range there is no direction (the rail seeker, W10b P4): the same
// floor the in-flight seeker's candidate evaluation uses (seeker.cpp), only
// for the jet as the sensor. Far below any physical value; it only bites on a
// degenerate (co-located) state, where the output is meaningless anyway.
constexpr double kMinRailRange = 1e-6;  // m

// The rail seeker's gate chain over one source, in the order both its paths
// run them (review 163 m1, W10b P5): the category mask, the range floor, the
// slaving cone, the IR signal (which carries the line-of-sight raycast) and
// the threshold the ground behind the source sets. One definition, so the
// designation path and the self-acquisition scan cannot drift — the way
// `category_admitted` made the mask drift-proof. The ray-carrying signal and
// its threshold are taken only for a source that passed the cheap gates
// (category, range, cone), exactly when the two paths used to take them.
// `dir`, `signal` and `threshold` are meaningful only on `admitted`; the
// threshold is set only with a signal (a masked or silent source has none
// against any threshold).
struct RailSourceEval {
    bool admitted = false;   // category, range floor and cone all passed
    sim::Vec3 dir{};         // unit, jet -> source
    double signal = 0.0;     // ir_signal at the source's real range
    double threshold = 0.0;  // ir_threshold behind the source; with a signal only
};

RailSourceEval evaluate_rail_source(const world::Environment& env, const sim::Vec3& boresight,
                                    const world::Kinematics& jet,
                                    const weapons::WeaponDefinition& def,
                                    const world::Kinematics& tk, const world::Signature& ts) {
    RailSourceEval r{};
    // The category the weapon's seeker admits, the in-flight candidate filter's
    // own predicate (seeker.hpp): a hot Ground or Decoy is no candidate for an
    // Air-only mask, and a lock the round would drop at its first update is a
    // wasted round (review 160 M1).
    if (!weapons::category_admitted(ts.category, def.seeker.target_categories)) {
        return r;  // the category is not one this seeker sees
    }
    const sim::Vec3 rel = tk.ecef - jet.ecef;
    const double range = sim::norm(rel);
    if (!(range > kMinRailRange)) {
        return r;  // co-located: no direction, no signal
    }
    r.dir = rel * (1.0 / range);
    double c = sim::dot(boresight, r.dir);
    c = c < -1.0 ? -1.0 : (c > 1.0 ? 1.0 : c);
    // Slaving cone (review 160 m3): this cone is measured from the jet's
    // nose, but the in-flight seeker's gimbal clamp is measured from the
    // round's velocity axis (body_axis). A target at the far cone edge can end up outside the
    // round's gimbal once launched — the launch angle of attack adds to the cone angle — and the
    // first in-flight update clamps the head off it, past the field of view.
    // Keep max_off_boresight + launch AoA < gimbal_limit. The kestrel holds
    // it with margin (0.3 + ~0.134 at 200 KTAS < 0.45); the cone-edge
    // acceptance shot in test_seekers.cpp launches at that AoA and pins it.
    if (core::dm::acos(c) > def.limits.max_off_boresight) {
        return r;  // outside the slaving cone
    }
    r.admitted = true;
    r.signal = sensors::ir_signal(env, def.seeker.ir, jet, tk, ts);
    if (!(r.signal > 0.0)) {
        return r;  // masked or silent: no lock against any threshold
    }
    // The threshold the ground behind the source sets, taken as the in-flight
    // evaluation takes it (the look is the ray ir_threshold extends past the
    // source to find what lies behind it).
    const sensors::Look l = sensors::look(jet, r.dir, tk);
    r.threshold = sensors::ir_threshold(env, def.seeker.ir, jet.ecef, l);
    return r;
}

// The station to fire after `from` released a store of `kind`: another one
// holding the same kind, preferring the other wing (a pair stays balanced),
// then the one nearest the mirror image of `from`, then the lower index.
// kNoStation if no other station holds that kind. Integer arithmetic only.
std::uint8_t next_alternating(const fm::StoresState& stores, fm::Store kind,
                              std::size_t from) noexcept {
    std::uint8_t best = kNoStation;
    int best_same_side = 0;
    int best_distance = 0;
    for (std::size_t i = 0; i < fm::kStations; ++i) {
        if (i == from || stores.store[i] != kind) {
            continue;
        }
        const int same_side = (side_of(i) == side_of(from) && side_of(from) != 0) ? 1 : 0;
        const int mirror = static_cast<int>(fm::kStations - 1 - from);
        const int d = static_cast<int>(i) - mirror;
        const int distance = d < 0 ? -d : d;
        if (best == kNoStation || same_side < best_same_side ||
            (same_side == best_same_side && distance < best_distance)) {
            best = static_cast<std::uint8_t>(i);
            best_same_side = same_side;
            best_distance = distance;
        }
    }
    return best;
}

// The ids in flight.hpp and the allocation table agree.
static_assert(PilotControls::kComponentId == world::component::kPilotControls);
static_assert(FmState::kComponentId == world::component::kFmState);
static_assert(StoresControl::kComponentId == world::component::kStoresControl);
static_assert(Manoeuvre::kComponentId == world::component::kManoeuvre);
static_assert(Dispenser::kComponentId == world::component::kDispenser);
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
    world::DecoyData decoys;
    CrashData crash;
};

F16Vehicle::F16Vehicle(sim::World& world, const std::filesystem::path& data_dir,
                       world::Environment& env)
    : data_(fm::F16Data::load(data_dir / "fm")),
      player_{.id = {}, .model = std::make_unique<fm::F16>(data_)},
      hands_(HandsData::load(data_dir / "ai" / "f16_pilot.csv", *data_->flcs)),
      env_(env),
      tunings_(std::make_unique<Tunings>()) {
    sim::Ecs& ecs = world.ecs();
    const std::filesystem::path world_dir = data_dir / "world";
    tunings_->heat_by_power = fm::load_table1(world_dir / "signature_jet.csv");
    tunings_->skin_by_mach = fm::load_table1(world_dir / "signature_jet_skin.csv");
    tunings_->body = fm::load_constants(world_dir / "signature_jet_body.csv");
    tunings_->decoys = world::DecoyData::load(world_dir);
    tunings_->crash = CrashData::load(data_dir / "fm" / "estimated" / "f16_crash.csv");
    ecs.register_component<PilotControls>();
    ecs.register_component<FmState>();
    ecs.register_component<StoresControl>();
    ecs.register_component<Dispenser>();
    ecs.register_component<Manoeuvre>();
    ecs.register_component<Crashed>();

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

F16Vehicle::Airframe& F16Vehicle::airframe(sim::SimId id) noexcept {
    const auto other = std::ranges::find(others_, id, &Airframe::id);
    return other != others_.end() ? *other : player_;
}

const F16Vehicle::Airframe& F16Vehicle::airframe(sim::SimId id) const noexcept {
    const auto other = std::ranges::find(others_, id, &Airframe::id);
    return other != others_.end() ? *other : player_;
}

void F16Vehicle::place(fm::F16& model, const Spawn& spawn) const {
    constexpr double kRad = 0.017453292519943295;
    model.set_loadout(spawn.loadout);
    if (spawn.altitude > 0.0) {
        if (!model.place_in_air(spawn.lat_deg * kRad, spawn.lon_deg * kRad, spawn.altitude,
                                spawn.heading_deg * kRad, spawn.tas, env_.atmosphere(),
                                spawn.fuel_fraction)) {
            VIPER_LOG_WARN("flight", "no trim at {:.0f} m, {:.0f} m/s", spawn.altitude, spawn.tas);
        }
    } else {
        model.place_on_ground(spawn.lat_deg * kRad, spawn.lon_deg * kRad, spawn.heading_deg * kRad,
                              env_.ground(), 0.0, spawn.fuel_fraction);
    }
}

void F16Vehicle::begin(sim::Ecs& ecs, sim::Entity e, const fm::F16& model,
                       const Spawn& spawn) const {
    PilotControls& pc = ecs.get<PilotControls>(e);
    pc = PilotControls{};  // create() zero-fills
    if (spawn.altitude > 0.0) {
        pc.gear_down = false;
        pc.axes[axis::kThrottle] = model.trim_throttle();
    }
    FmState& st = ecs.get<FmState>(e);
    st.ground_elevation = spawn.elevation;
    st.geoid_undulation = env_.atmosphere().geoid_undulation;
    st.layout = model.state_layout();
    st.data = model.data().fingerprint;
    st.size = static_cast<std::uint32_t>(model.save_state(st.values));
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
    publish(model, ecs.get<world::Kinematics>(e), sig, true);
    VIPER_LOG_INFO("flight", "F-16 {} at {:.4f} {:.4f}, heading {:.0f}, {} state values",
                   spawn.altitude > 0.0 ? "in the air" : "on the ground", spawn.lat_deg,
                   spawn.lon_deg, spawn.heading_deg, st.size);
}

sim::Entity F16Vehicle::spawn(sim::World& world, const Spawn& spawn) {
    sim::Ecs& ecs = world.ecs();
    if (!ecs.find(player_.id).is_null()) {
        VIPER_LOG_ERROR("flight", "this world already has the player's F-16");
        return {};
    }
    place(*player_.model, spawn);
    const sim::Entity e =
        ecs.create<PilotControls, FmState, StoresControl, Dispenser, world::Kinematics,
                   world::Signature, world::Emitter, world::Designation, world::Health>();
    player_.id = ecs.sim_id(e);
    ecs.get<Dispenser>(e) = {kInitialFlares, kInitialChaff,
                             static_cast<std::uint32_t>(world.tick()) - kMinDispenseTicks};
    StoresControl& sc = ecs.get<StoresControl>(e);
    sc = StoresControl{};
    // The last release lies one minimum interval back: the first may go at once.
    sc.last_release_tick = static_cast<std::uint32_t>(world.tick()) - kMinReleaseTicks;
    ecs.get<world::Emitter>(e).boresight_body = {1.0, 0.0, 0.0};
    begin(ecs, e, *player_.model, spawn);
    return e;
}

sim::Entity F16Vehicle::spawn_ai(sim::World& world, const Spawn& spawn) {
    sim::Ecs& ecs = world.ecs();
    Airframe jet{.id = {}, .model = std::make_unique<fm::F16>(data_)};
    place(*jet.model, spawn);
    const sim::Entity e = ecs.create<PilotControls, FmState, Manoeuvre, world::Kinematics,
                                     world::Signature, world::Health>();
    jet.id = ecs.sim_id(e);
    begin(ecs, e, *jet.model, spawn);
    const PilotControls& pc = ecs.get<PilotControls>(e);
    Manoeuvre& m = ecs.get<Manoeuvre>(e);
    m = Manoeuvre{};
    m.lift = sim::rotate(jet.model->state().attitude, {0.0, 0.0, -1.0});
    m.throttle = pc.axes[axis::kThrottle];
    m.gear_down = pc.gear_down;
    others_.push_back(std::move(jet));
    return e;
}

void F16Vehicle::publish(const fm::F16& model, world::Kinematics& k, world::Signature& sig,
                         bool first) const {
    const fm::BodyState& s = model.state();
    constexpr double dt = sim::kTickSeconds;
    k.acceleration = first ? sim::Vec3{} : (s.velocity - k.velocity) / dt;
    k.ecef = s.position;
    k.velocity = s.velocity;
    k.attitude = s.attitude;
    sig.heat = tunings_->heat_by_power(model.engine().power());
    sig.skin_heat = tunings_->skin_by_mach(model.flight_data(env_.atmosphere()).mach);
}

void F16Vehicle::wreck(Airframe& jet, FmState& st, world::Kinematics& kin, world::Signature& sig,
                       world::Health& h) const {
    constexpr double kLowest = 0.5;  // m: it does not stay in the ground
    const sim::Vec3 position = jet.model->state().position;
    sim::Vec3 up;
    const double height = env_.ground().height_above(position, up);
    jet.model->come_to_rest(position + up * std::max(kLowest - height, 0.0));
    st.size = static_cast<std::uint32_t>(jet.model->save_state(st.values));
    publish(*jet.model, kin, sig, true);
    h.value = 0.0;
    h.dead = 1;
}

double F16Vehicle::hull_depth(sim::SimId id) const {
    const fm::BodyState& s = airframe(id).model->state();
    return depth_of(s.position, s.attitude, env_.ground(), tunings_->crash);
}

void F16Vehicle::restore(sim::World& world) {
    player_.id = {};
    player_.dead = false;
    others_.clear();
    world.ecs().each<FmState>([&](sim::Entity e, const FmState& st) {
        const bool ai = world.ecs().has<Manoeuvre>(e);
        if (ai) {
            others_.push_back({.id = {}, .model = std::make_unique<fm::F16>(data_)});
        }
        Airframe& jet = ai ? others_.back() : player_;
        jet.id = world.ecs().sim_id(e);
        jet.dead = world.ecs().has<world::Health>(e) && world.ecs().get<world::Health>(e).dead != 0;
        if (!world.ecs().has<world::Kinematics>(e) || !world.ecs().has<world::Signature>(e)) {
            VIPER_LOG_ERROR("flight",
                            "the jet in this snapshot lacks the shared world components "
                            "(saved by an older build): it will not fly");
        }
        // Not reachable from a pre-W06 snapshot (PilotControls v2 refuses it
        // first, with a version message); kept for a snapshot that lacks only
        // this component.
        if (!ai && !world.ecs().has<StoresControl>(e)) {
            VIPER_LOG_WARN("flight",
                           "the jet in this snapshot has no stores control (saved by an older "
                           "build): it cannot release stores");
        }
        if (!ai && !world.ecs().has<Dispenser>(e)) {
            VIPER_LOG_WARN("flight",
                           "the jet in this snapshot has no dispenser (saved by an older "
                           "build): it cannot dispense decoys");
        }
        if (!ai) {
            env_.set_flat_elevation(st.ground_elevation);
        }
        env_.atmosphere().geoid_undulation = st.geoid_undulation;
        const std::span<const double> values{st.values.data(), st.size};
        if (st.layout != jet.model->state_layout()) {
            VIPER_LOG_ERROR("flight",
                            "snapshot FM state was saved by a build with another state layout "
                            "({:016x}, this build {:016x}): not loaded",
                            st.layout, jet.model->state_layout());
        } else if (st.data != jet.model->data().fingerprint) {
            VIPER_LOG_ERROR("flight",
                            "snapshot FM state was flown with other flight-model data "
                            "({:016x}, this build {:016x}): not loaded",
                            st.data, jet.model->data().fingerprint);
        } else if (!jet.model->load_state(values)) {
            VIPER_LOG_ERROR("flight", "snapshot FM state has {} values, this build expects {}",
                            st.size, jet.model->state_size());
        }
    });
    // The rail-seeker cache is derived, not saved (stores_control.hpp): refresh
    // it here so a snapshot load — which may pause the sim — does not show the
    // pre-load lock in Flight::view() until the next step (review 160 m6).
    // update_rail_seeker tolerates a null library (an unarmed world stays dead).
    update_rail_seeker(world);
    update_impact_prediction(world);
}

void F16Vehicle::update_impact_prediction(const sim::World& world) {
    impact_point_ = {};
    impact_valid_ = false;
    if (library_ == nullptr) {
        return;
    }
    world.ecs().each<StoresControl, world::Kinematics>([&](sim::Entity, const StoresControl& sc,
                                                           const world::Kinematics& kin) {
        if (sc.selected >= fm::kStations) {
            return;
        }
        const std::optional<std::uint16_t>& weapon =
            weapon_of_store_[static_cast<std::size_t>(player_.model->stores().store[sc.selected])];
        if (!weapon) {
            return;
        }
        const weapons::WeaponDefinition& def = (*library_)[*weapon];
        if (def.guidance.kind != weapons::GuidanceKind::None) {
            return;
        }
        // The release launches from the station's position and velocity
        // (release() uses station_state), which includes the rotation
        // term; the cue must fly from the same state, not the CG's.
        const fm::F16::StationState at = player_.model->station_state(sc.selected);
        world::Kinematics station_kin = kin;
        station_kin.velocity = at.velocity;
        const weapons::ImpactPrediction p =
            weapons::predict_impact(def, env_, station_kin, at.position);
        impact_point_ = p.point_ecef;
        impact_valid_ = p.valid;
    });
}

void F16Vehicle::control(sim::World& world, const sim::Command& c) {
    switch (c.type) {
        case command::kMasterArm: master_arm(world, c.value != 0.0); return;
        case command::kSelectStation: select_station(world, c.target); return;
        case command::kRelease: press_release(world, c.value != 0.0, c.target); return;
        case command::kDispense:
            if (c.value != 0.0) {
                dispense(world, c.target);
            }
            return;
        default: break;
    }
    world.ecs().each<PilotControls>([&](sim::Entity e, PilotControls& pc) {
        if (world.ecs().sim_id(e) != player_.id) {
            return;
        }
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
    // The stores actions do what their commands do (after the loop: a release
    // creates an entity).
    if (c.type == command::kAction && c.target < action::kCount) {
        const bool pressed = c.value != 0.0;
        switch (c.target) {
            case action::kMasterArmToggle:
                if (pressed) {
                    bool armed = false;
                    world.ecs().each<StoresControl>(
                        [&](sim::Entity, const StoresControl& sc) { armed = sc.master_arm != 0; });
                    master_arm(world, !armed);
                }
                break;
            case action::kStationNext:
                if (pressed) {
                    select_station(world, kNoStation);
                }
                break;
            case action::kWeaponRelease: press_release(world, pressed, 1); break;
            default: break;
        }
    }
}

// --- stores control (W06) ---------------------------------------------------------

void F16Vehicle::arm(sim::World& world, const weapons::WeaponLibrary& library,
                     sim::EventBuffer* events, std::span<const StoreWeapon> replace) {
    // A bad entry is a setup mistake (a typo in a test or a tool), not a
    // reason to launch nothing quietly: refuse it before touching anything.
    for (const StoreWeapon& r : replace) {
        const auto k = static_cast<std::size_t>(r.store);
        if (k == 0 || k >= fm::kStoreKinds) {
            throw std::invalid_argument("Flight::arm: replace entry for store " +
                                        std::to_string(k) + ", which is not a store kind (1 to " +
                                        std::to_string(fm::kStoreKinds - 1) + ")");
        }
    }
    std::array<std::optional<std::uint16_t>, fm::kStoreKinds> resolved{};
    for (std::size_t k = 1; k < fm::kStoreKinds; ++k) {
        std::string name = player_.model->data().stores.store[k].weapon;
        for (const StoreWeapon& r : replace) {
            if (static_cast<std::size_t>(r.store) == k) {
                name = std::string(r.weapon);
            }
        }
        if (name.empty()) {
            continue;  // a tank, or a store with no weapon yet
        }
        const std::optional<std::uint16_t> type = library.find(name);
        if (!type) {
            throw std::runtime_error(
                "store " + std::string(fm::store_name(static_cast<fm::Store>(k))) +
                " launches weapon '" + name + "', which is not in the weapon library");
        }
        resolved[k] = type;
    }
    weapons::register_components(world.ecs());  // a release spawns a MunitionBody
    weapon_of_store_ = resolved;
    library_ = &library;
    events_ = events;
}

void F16Vehicle::master_arm(sim::World& world, bool armed) {
    world.ecs().each<StoresControl>(
        [&](sim::Entity, StoresControl& sc) { sc.master_arm = armed ? 1 : 0; });
}

void F16Vehicle::select_station(sim::World& world, std::uint32_t target) {
    world.ecs().each<StoresControl>([&](sim::Entity, StoresControl& sc) {
        const fm::StoresState& stores = player_.model->stores();
        if (target < fm::kStations) {
            sc.selected = static_cast<std::uint8_t>(target);
        } else if (target == kNoStation) {
            const bool holds =
                sc.selected < fm::kStations && stores.store[sc.selected] != fm::Store::kNone;
            for (std::size_t k = 1; k <= fm::kStations; ++k) {
                // Same store as the selected one, after it (wrapping); with
                // nothing selected, the first station that holds a weapon.
                const std::size_t i = holds ? (sc.selected + k) % fm::kStations : k - 1;
                const fm::Store here = stores.store[i];
                const bool match =
                    holds ? here == stores.store[sc.selected]
                          : weapon_of_store_[static_cast<std::size_t>(here)].has_value();
                if (match && here != fm::Store::kNone) {
                    sc.selected = static_cast<std::uint8_t>(i);
                    break;
                }
            }
        }
    });
}

void F16Vehicle::press_release(sim::World& world, bool pressed, std::uint32_t count) {
    if (!pressed) {  // the trigger is let go: the rest of the ripple stays in the rack
        world.ecs().each<StoresControl>(
            [&](sim::Entity, StoresControl& sc) { sc.ripple_count = 0; });
        return;
    }
    // `count` stores in all; the first goes now, the rest on the ripple
    // schedule. Nothing is written until the first store leaves (a refused
    // press changes only last_refusal and ends a ripple that was running).
    (void)release(world, false, std::min<std::uint32_t>(count, fm::kStations));
}

void F16Vehicle::dispense(sim::World& world, std::uint32_t kind) {
    if (kind != world::decoy::kFlare && kind != world::decoy::kChaff) {
        return;
    }
    const auto decoy_kind = static_cast<std::uint8_t>(kind);
    const world::DecoySpec& spec = tunings_->decoys.of(decoy_kind);
    const auto now = static_cast<std::uint32_t>(world.tick());
    struct Request {
        sim::Vec3 ecef;
        sim::Vec3 velocity;
        std::uint8_t side;
    };
    std::optional<Request> request;  // only the player's jet has a dispenser
    world.ecs().each<Dispenser, world::Kinematics, world::Signature>(
        [&](sim::Entity, Dispenser& d, const world::Kinematics& kin, const world::Signature& sig) {
            std::uint16_t& count = decoy_kind == world::decoy::kFlare ? d.flares : d.chaff;
            if (count == 0 || static_cast<std::uint32_t>(now - d.last_tick) < kMinDispenseTicks) {
                return;
            }
            --count;
            d.last_tick = now;
            request = Request{
                kin.ecef, kin.velocity + sim::rotate(kin.attitude, {0.0, 0.0, spec.eject_speed}),
                sig.side};
        });
    if (!request) {
        return;
    }
    const sim::Entity e = world::create_decoy(world, decoy_kind, request->ecef, request->velocity,
                                              spec.drag_area_over_mass, request->side, now);
    if (events_ != nullptr) {
        events_->push(
            {sim::published_tick(world.tick()), sim::EventKind::DecoyReleased,
             world.ecs().sim_id(e).value,
             decoy_kind == world::decoy::kFlare ? world::kind::kFlare : world::kind::kChaff,
             request->ecef, request->velocity, spec.size});
    }
}

void F16Vehicle::step_ripple(sim::World& world) {
    bool due = false;
    const std::uint32_t now = static_cast<std::uint32_t>(world.tick());
    world.ecs().each<StoresControl>([&](sim::Entity, const StoresControl& sc) {
        // Wrap-safe "now is at or past the scheduled tick".
        due = sc.ripple_count > 0 &&
              static_cast<std::uint32_t>(now - sc.ripple_next_tick) < 0x80000000U;
    });
    if (due) {
        release(world, true, 0);
    }
}

// The selected station's pre-launch seeker, recomputed from the jet's state
// (W10b P4, stores_control.hpp). The jet is the carrier and the sensor, the
// target the source. The lockability test is the in-flight
// seeker's — sensors::ir_signal strictly above sensors::ir_threshold, the
// threshold the ground behind the source sets — with the field-of-view gate
// replaced by the weapon's max_off_boresight: the head only slaves inside
// that cone, and a target outside it is not seen at all. No track noise, no
// sun, no centroid: the pre-launch seeker holds one target on a stable
// carrier, with no flight time for the in-flight state machine to run (see
// stores_control.hpp).
//
// The target is the jet's Designation while it is valid inside the cone (the
// plan: "axis slaved to boresight, or to the jet's `Designation` if within
// `max_off_boresight`"). With no valid designation inside the cone the head
// self-acquires (W10b P4b): the radar writes Designation only while it holds a
// lock, so without the scan an infrared weapon could not lock or release. The
// scan runs the designation path's own gates over every other entity with
// Kinematics and Signature and slaves to the strongest lockable source; the
// pick is named in the cache (RailSeeker::target) for the release to hand the
// round. The rail lock has no dwell by decision: `lock_time` applies in flight
// only. The pick is stateless on purpose — a pure function of the
// world at the refresh tick — because any held state (a hysteresis, a dwell)
// would live in this unsaved cache and break save/load determinism (review 166
// C1); a Saved pick is the prerequisite for any such memory.
void F16Vehicle::update_rail_seeker(const sim::World& world) {
    RailSeeker rs{};  // dead until the station earns it
    const sim::Ecs& ecs = world.ecs();
    // What the designation pass hands the self-acquisition scan: the jet's
    // entity (excluded from the scan) and its pose, and the weapon's
    // definition. The pose is copied, not referenced: the scan runs after
    // this pass. `slaved` says a valid designation inside the cone owns the
    // head — it keeps priority over the scan, lockable or not.
    sim::Entity jet{};
    world::Kinematics jet_kin{};
    const weapons::WeaponDefinition* def = nullptr;
    bool slaved = false;
    ecs.each<StoresControl, world::Kinematics,
             world::Designation>([&](sim::Entity e, const StoresControl& sc,
                                     const world::Kinematics& kin, const world::Designation& des) {
        if (sc.master_arm == 0 || sc.selected >= fm::kStations) {
            return;  // safe, or nothing selected: the seeker is not alive
        }
        const std::optional<std::uint16_t>& weapon =
            weapon_of_store_[static_cast<std::size_t>(player_.model->stores().store[sc.selected])];
        if (library_ == nullptr || !weapon) {
            return;  // the station carries nothing launchable
        }
        const weapons::WeaponDefinition& d = (*library_)[*weapon];
        if (d.seeker.kind != weapons::SeekerKind::Infrared) {
            // Only the infrared seeker has a rail model (W10b P4). None and
            // RadarActive need no pre-launch lock at all; the other
            // lock-before-launch kinds (semi-active radar, anti-radiation,
            // laser, imaging IR — W13/W16) keep the release rule's
            // designation gate until they get one of their own (review
            // 160 m1): running them through this infrared model would give
            // them an IR lock (sensitivity 0 for a non-IR weapon locks any
            // hot source) and a Track SeekerSystem::step never services.
            return;
        }
        def = &d;  // the scan below reads it; set only for the IR model
        rs.alive = true;
        jet = e;
        jet_kin = kin;
        rs.threshold = def->seeker.ir.sensitivity;  // until a source has a signal
        // The head's boresight: the jet's nose, the launch attitude's body x
        // the munition's seeker starts on (munition.hpp).
        const sim::Vec3 boresight = sim::rotate(jet_kin.attitude, {1.0, 0.0, 0.0});
        rs.axis = boresight;
        if (des.kind == world::designation::kNone || !des.target.valid()) {
            return;  // nothing designated: the scan below may self-acquire
        }
        const sim::Entity t = ecs.find(des.target);
        if (t.is_null() || !ecs.has<world::Kinematics>(t) || !ecs.has<world::Signature>(t)) {
            return;  // the designation names nothing the seeker can see
        }
        const world::Kinematics& tk = ecs.get<world::Kinematics>(t);
        const world::Signature& ts = ecs.get<world::Signature>(t);
        // The shared gate chain (evaluate_rail_source): the category mask,
        // the range floor and the slaving cone decide whether the
        // designation is valid for this seeker at all; the signal and the
        // threshold it sets decide whether the lock holds.
        const RailSourceEval ev = evaluate_rail_source(env_, boresight, kin, d, tk, ts);
        if (!ev.admitted) {
            return;  // category, co-located or outside the cone: not a valid
                     // designation for this seeker; the scan below runs
                     // the same gates
        }
        slaved = true;
        rs.target = des.target;
        rs.axis = ev.dir;  // slaved to the designation
        rs.signal = ev.signal;
        if (!(rs.signal > 0.0)) {
            return;  // masked or silent: no lock against any threshold
        }
        rs.threshold = ev.threshold;
        rs.locked = rs.signal > rs.threshold;
    });
    // Boresight self-acquisition (W10b P4b): the head scans for a lockable
    // source itself when no valid designation owns it. The same gates as the
    // designation path — evaluate_rail_source, the one definition both run
    // (review 163 m1) — over every entity with Kinematics and Signature but
    // the launching jet. The strongest lockable source wins; a tie keeps the
    // first in the ECS's deterministic order (strict >).
    // No side gate, deliberately (review 163 m3): Signature::side is not
    // consulted, so the strongest source may be a friendly. It reads as a
    // decision, not an omission: the in-flight filter (is_candidate) has no
    // side test either, and the design is that friendly fire is on by
    // decision — the seeker takes the best source it sees, whatever side it
    // is on (L00-later.md). A side-aware head, when one is ever wanted,
    // adds its gate here.
    // Cost note (review 160 m2's, widened): every in-cone candidate pays a
    // signal raycast plus the threshold's ground ray, on the Systems-due
    // ticks and at every release.
    if (rs.alive && !slaved && def != nullptr) {
        const sim::Vec3 boresight = sim::rotate(jet_kin.attitude, {1.0, 0.0, 0.0});
        sim::Entity best{};
        sim::Vec3 best_dir{};
        double best_signal = 0.0;
        double best_threshold = 0.0;
        ecs.each_chunk<world::Kinematics, world::Signature>(
            [&](std::uint32_t n, const sim::Entity* es, const world::Kinematics* kins,
                const world::Signature* sigs) {
                for (std::uint32_t i = 0; i < n; ++i) {
                    if (es[i] == jet) {
                        continue;  // the launching jet is not its own target
                    }
                    const RailSourceEval ev =
                        evaluate_rail_source(env_, boresight, jet_kin, *def, kins[i], sigs[i]);
                    if (!ev.admitted || !(ev.signal > 0.0) || !(ev.signal > ev.threshold)) {
                        continue;  // category, cone, LOS or lockability: the
                                   // shared chain's gates, in its order
                    }
                    if (ev.signal > best_signal) {  // strict: a tie keeps the first
                        best = es[i];
                        best_dir = ev.dir;
                        best_signal = ev.signal;
                        best_threshold = ev.threshold;
                    }
                }
            });
        if (!best.is_null()) {
            rs.target = ecs.sim_id(best);
            rs.axis = best_dir;
            rs.signal = best_signal;
            rs.threshold = best_threshold;
            rs.locked = true;  // only lockable candidates became best
        }
    }
    rail_seeker_ = rs;
}

bool F16Vehicle::shot_ready(const sim::World& world) const {
    // The SHOOT cue (Flight::view): the same question release() asks, minus
    // the release — keep the two in step (review 189 M1). The validity gates
    // are release()'s own, with the same primitives and thresholds: master
    // arm, a valid station holding a weapon, off the ground, inside the
    // launch load factor window, and the weapon's own lock. The timing gate
    // (kMinReleaseTicks) is left out on purpose: it rate-limits releases
    // rather than gating a shot's validity, and the cue must not blink off
    // for 0.2 s after every one.
    //
    // The lock gate follows release()'s rule per seeker kind: the infrared
    // weapon needs the rail seeker in Track — the cache release() refreshes
    // and this reads, the state the cockpit shows; every other kind needs
    // the jet's Designation in Track. RadarActive needs no lock to release,
    // but the cue still means "radar lock plus this weapon", not just "this
    // weapon on the rail" (review 189 M1).
    bool ready = false;
    world.ecs().each<StoresControl, world::Designation>([&](sim::Entity, const StoresControl& sc,
                                                            const world::Designation& des) {
        if (sc.master_arm == 0 || sc.selected >= fm::kStations) {
            return;
        }
        const fm::Store kind = player_.model->stores().store[sc.selected];
        if (kind == fm::Store::kNone) {
            return;
        }
        const std::optional<std::uint16_t>& weapon =
            weapon_of_store_[static_cast<std::size_t>(kind)];
        if (library_ == nullptr || !weapon) {
            return;
        }
        const fm::FlightData fd = player_.model->flight_data(env_.atmosphere());
        if (fd.weight_on_wheels || fd.nz < kReleaseNzMin || fd.nz > kReleaseNzMax) {
            return;
        }
        const weapons::SeekerKind seeker = (*library_)[*weapon].seeker.kind;
        ready = seeker == weapons::SeekerKind::Infrared ? rail_seeker_.locked
                : seeker == weapons::SeekerKind::Laser  ? des.kind == world::designation::kLaserSpot
                                                        : des.kind == world::designation::kTrack;
    });
    return ready;
}

bool F16Vehicle::release(sim::World& world, bool ripple_step, std::uint32_t total) {
    // The rail seeker (W10b P4) is refreshed first: the lock gate below reads
    // the state the cockpit shows, never one step old — the selection may have
    // moved since the last step (a release advanced it, a command moved it).
    if (player_.dead) {
        return false;
    }
    update_rail_seeker(world);
    sim::Ecs& ecs = world.ecs();
    const std::uint32_t now = static_cast<std::uint32_t>(world.tick());
    bool released = false;
    std::uint16_t type = 0;
    weapons::LaunchState launch;
    ecs.each<StoresControl, FmState, world::Designation, world::Signature>(
        [&](sim::Entity e, StoresControl& sc, FmState& st, const world::Designation& des,
            const world::Signature& sig) {
            const auto refuse = [&](std::uint8_t reason) {
                sc.last_refusal = reason;
                sc.ripple_count = 0;  // a refused release ends the ripple
            };
            // 1. The switches and the station.
            if (sc.master_arm == 0) {
                return refuse(refusal::kSafe);
            }
            if (sc.selected >= fm::kStations) {
                return refuse(refusal::kNoSelection);
            }
            const std::size_t station = sc.selected;
            const fm::Store kind = player_.model->stores().store[station];
            if (kind == fm::Store::kNone) {
                return refuse(refusal::kEmpty);
            }
            const fm::FlightData fd = player_.model->flight_data(env_.atmosphere());
            if (fd.weight_on_wheels) {
                return refuse(refusal::kOnGround);
            }
            if (static_cast<std::uint32_t>(now - sc.last_release_tick) < kMinReleaseTicks) {
                return refuse(refusal::kTooSoon);
            }
            // 2. The weapon's launch limits.
            const std::optional<std::uint16_t>& weapon =
                weapon_of_store_[static_cast<std::size_t>(kind)];
            if (library_ == nullptr || !weapon) {
                return refuse(refusal::kNoWeapon);
            }
            if (fd.nz < kReleaseNzMin || fd.nz > kReleaseNzMax) {
                return refuse(refusal::kLoadFactor);
            }
            // A seeker that must see its target before it leaves needs the
            // rail seeker in Track (W10b P4): the designated target lockable
            // now, not merely designated. Only the infrared seeker has a rail
            // model; the other lock-before-launch kinds (W13/W16) keep the
            // pre-P4 gate — a designation of any kind — until they get one of
            // their own (review 160 m1). The refresh at the top of release()
            // makes this read the fresh state.
            const weapons::SeekerKind seeker = (*library_)[*weapon].seeker.kind;
            if (seeker == weapons::SeekerKind::Infrared) {
                if (!rail_seeker_.locked) {
                    return refuse(refusal::kNoLock);
                }
            } else if (seeker == weapons::SeekerKind::Laser) {
                if (des.kind != world::designation::kLaserSpot) {
                    return refuse(refusal::kNoLock);
                }
            } else if (seeker != weapons::SeekerKind::None &&
                       seeker != weapons::SeekerKind::RadarActive &&
                       des.kind == world::designation::kNone) {
                return refuse(refusal::kNoLock);
            }
            // 3. The store leaves; the flight model's state goes back to FmState
            // (4. the station's position and velocity, before the CG moves).
            const fm::F16::StationState at = player_.model->station_state(station);
            player_.model->release(station);
            st.size = static_cast<std::uint32_t>(player_.model->save_state(st.values));
            sc.last_release_tick = now;
            sc.last_refusal = refusal::kNone;
            launch.ecef = at.position;
            launch.velocity = at.velocity;
            launch.attitude = player_.model->state().attitude;
            launch.launcher = ecs.sim_id(e);
            launch.side = sig.side;
            launch.target = des.target;
            // The infrared lock names its own target (W10b P4b): the
            // designation, or the boresight self-acquisition's pick when
            // nothing is designated — the gate above admitted the lock, and
            // the cache is fresh (this function's top refreshes it), so the
            // pick is the target the cockpit just showed as locked. The round
            // inherits Track on it (spawn_munition): the in-flight seeker's
            // field of view is far narrower than the slaving cone, so a round
            // launched without a named target would never see one that far
            // off the nose. A non-infrared weapon keeps the designation.
            if (seeker == weapons::SeekerKind::Infrared && rail_seeker_.locked) {
                launch.target = rail_seeker_.target;
            }
            // The rail seeker's state rides along (W10b P4): the round leaves
            // the rail in Track when the pre-launch seeker was locked (the gate
            // above admitted it), on the same target, axis, signal and
            // threshold; a ballistic weapon carries the dead cache, which
            // spawns in Search.
            launch.seeker_locked = rail_seeker_.locked;
            launch.seeker_axis = rail_seeker_.axis;
            launch.seeker_signal = rail_seeker_.signal;
            launch.seeker_threshold = rail_seeker_.threshold;
            // A FixedPoint store (W14 DRIFT) takes its aim point from the
            // designation at this instant; spawn freezes it there.
            if ((*library_)[*weapon].guidance.kind == weapons::GuidanceKind::FixedPoint &&
                des.kind != world::designation::kNone) {
                launch.aim_point = des.point_ecef;
                launch.has_aim_point = true;
            }
            type = *weapon;
            released = true;
            // 6. On to the next station with the same store; none: stay, and
            // a ripple has nothing more to go.
            const std::uint8_t next = next_alternating(player_.model->stores(), kind, station);
            if (next != kNoStation) {
                sc.selected = next;
            }
            if (ripple_step) {
                if (next == kNoStation) {
                    sc.ripple_count = 0;
                } else if (sc.ripple_count > 0) {
                    --sc.ripple_count;
                    sc.ripple_next_tick += sc.ripple_interval;
                }
            } else if (next != kNoStation && total > 1) {  // a press: the rest of the ripple
                sc.ripple_count = static_cast<std::uint8_t>(total - 1);
                sc.ripple_interval = kRippleTicks;
                sc.ripple_next_tick = now + kRippleTicks;
            } else {
                sc.ripple_count = 0;
            }
        });
    // 5. The munition, outside the ECS loop (it creates an entity).
    if (released) {
        (void)weapons::spawn_munition(world, *library_, type, launch, events_);
    }
    return released;
}

void F16Vehicle::step(sim::World& world) {
    VIPER_PROFILE_ZONE("f16.step");
    constexpr double dt = sim::kTickSeconds;
    const sim::Tunables& t = world.tunables();
    const double pitch_rate = t.get(tunings_->pitch_trim_rate);
    const double roll_rate = t.get(tunings_->roll_trim_rate);
    const double yaw_rate = t.get(tunings_->yaw_trim_rate);
    const bool displacement = t.get(tunings_->displacement_stick) >= 0.5;

    std::vector<sim::Entity> crashed;
    step_ripple(world);  // before the step, as a command would act at the tick's start
    world.ecs().each<PilotControls, FmState, world::Kinematics, world::Signature, world::Health>(
        [&](sim::Entity e, PilotControls& pc, FmState& st, world::Kinematics& kin,
            world::Signature& sig, world::Health& h) {
            if (world.ecs().has<Crashed>(e)) {
                return;
            }
            Airframe& jet = airframe(world.ecs().sim_id(e));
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

            const bool ai = world.ecs().has<Manoeuvre>(e);
            if (ai) {
                Manoeuvre& m = world.ecs().get<Manoeuvre>(e);
                const Stick stick = follow(m, hands_, jet.model->state(),
                                           jet.model->flight_data(env_.atmosphere()), dt);
                pc.axes[axis::kPitch] = stick.pitch;
                pc.axes[axis::kRoll] = stick.roll;
                pc.axes[axis::kThrottle] = m.throttle;
                pc.axes[axis::kYaw] = stick.yaw;
                pc.axes[axis::kBrakeLeft] = m.brake;
                pc.axes[axis::kBrakeRight] = m.brake;
                pc.pitch_trim = stick.pitch_trim;
                pc.roll_trim = stick.roll_trim;
                pc.gear_down = m.gear_down;
                pc.speed_brake = m.speed_brake;
            }

            fm::Controls c;
            c.pitch = pc.axes[axis::kPitch];
            c.roll = pc.axes[axis::kRoll];
            if (displacement && !ai) {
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
            if (h.dead != 0) {
                c = falling(pc.gear_down);
                jet.model->set_fuel(0.0);
            }
            const bool was_on_wheels = jet.model->on_wheels();
            const bool was_failed = jet.model->failed();
            jet.model->step(c, env_.ground(), env_.atmosphere());
            if (jet.model->failed() && !was_failed) {
                VIPER_LOG_ERROR("flight",
                                "flight model produced a non-finite value at t = {:.2f} s: "
                                "the aircraft is frozen at its last good state",
                                jet.model->time());
            }
            st.size = static_cast<std::uint32_t>(jet.model->save_state(st.values));
            publish(*jet.model, kin, sig, false);
            const fm::BodyState& now = jet.model->state();
            if (crashes(now.position, now.velocity, now.attitude, jet.model->gear_position() >= 1.0,
                        jet.model->on_wheels() && !was_on_wheels, env_.ground(), tunings_->crash)) {
                wreck(jet, st, kin, sig, h);
                crashed.push_back(e);
            }
            // Whatever takes the jet's last Health: one log per death (the rising edge of
            // Airframe::dead, so a reload that restores a living Health clears it silently).
            const bool dead = h.dead != 0;
            if (dead && !jet.dead) {
                VIPER_LOG_WARN("flight", "jet {} {} at t = {:.2f} s", jet.id.value,
                               crashed.empty() || crashed.back() != e ? "is shot down" : "crashes",
                               jet.model->time());
            }
            jet.dead = dead;
        });
    for (const sim::Entity e : crashed) {
        world.ecs().add<Crashed>(e, {.tick = world.tick()});
    }
    // The pre-launch seeker (W10b P4) reads this tick's published pose and the
    // designations as they now stand. It refreshes on the Systems group's due
    // ticks only — the same divisor the in-flight seekers run at (review 160
    // m2): the evaluation is raycasts (ir_signal plus the threshold's ground
    // ray), and the cockpit rate it feeds is the seeker's own 100 Hz, not the
    // 400 Hz Physics rate. release() refreshes it again at its top, so the
    // release gate never reads a state older than the last step.
    if (sim::is_due(world.tick(), sim::RateGroup::Systems)) {
        update_rail_seeker(world);
        // The release cue is a 20 Hz display value, not 100 Hz: every fifth
        // Systems tick. The cache is derived and feeds nothing in the sim,
        // so the gate does not affect determinism.
        if (world.tick() % 20 == 0) {
            update_impact_prediction(world);
        }
    }
}

void F16Vehicle::collect(const sim::World& world, std::vector<sim::VehicleState>& out) const {
    const sim::Ecs& ecs = world.ecs();
    ecs.each<FmState>([&](sim::Entity e, const FmState&) {
        const sim::SimId id = ecs.sim_id(e);
        const fm::BodyState& s = airframe(id).model->state();
        out.push_back({id, kind::kF16, s.position, s.velocity, s.attitude});
    });
}

}  // namespace viper::flight
