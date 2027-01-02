// The F-16 as a vehicle type (viper/sim/vehicle.hpp): the M3 flight model
// flown by the pilot's commands.
//
// Controls in: the axis and action commands of flight.hpp, kept in the saved
// PilotControls component (trim, gear, speed brake and nosewheel steering
// logic live here). Tick: trim, the stick mapping, one flight-model step,
// then the whole flight-model state saved into FmState. State out: the jet's
// pose, kind kind::kF16.
//
// The jet's entity also carries the shared world components (viper/world/
// components.hpp): Kinematics after every step, Signature with the engine and
// skin heat from data/world.
//
// Stores control (W06): master arm, station selection and release, on the
// jet's StoresControl component (stores_control.hpp); the release rule is
// release() in f16_vehicle.cpp.
//
// One of the jets is the player's: the commands, the stores control, the rail
// seeker and the release cue are its own. Each jet has a flight-model object,
// which holds its dynamic state between ticks; the data behind them is shared.
// The others carry a Manoeuvre (manoeuvre.hpp), which an AI pilot writes, and have
// neither stores control nor dispenser: what hangs on them is weight and drag.
#pragma once

#include <viper/flight/flight.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/fm/f16.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/tunables.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/weapons/library.hpp>
#include <viper/world/components.hpp>

#include <array>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace viper::flight {

class F16Vehicle final : public sim::VehicleType {
public:
    // Registers the F-16 components and its tunables. The environment must
    // outlive this object. data_dir holds fm/ and world/.
    F16Vehicle(sim::World& world, const std::filesystem::path& data_dir, world::Environment& env);
    ~F16Vehicle() override;
    F16Vehicle(const F16Vehicle&) = delete;
    F16Vehicle& operator=(const F16Vehicle&) = delete;
    F16Vehicle(F16Vehicle&&) = delete;
    F16Vehicle& operator=(F16Vehicle&&) = delete;

    [[nodiscard]] std::string_view name() const noexcept override { return "f16"; }
    [[nodiscard]] std::span<const sim::CommandType> command_types() const noexcept override;
    void control(sim::World& world, const sim::Command& c) override;
    void step(sim::World& world) override;
    void restore(sim::World& world) override;
    void collect(const sim::World& world, std::vector<sim::VehicleState>& out) const override;

    // Place the player's jet (on the ground, or trimmed in the air when
    // spawn.altitude > 0) over the environment's surface and create its
    // entity. Returns a null entity if the world already has it.
    sim::Entity spawn(sim::World& world, const Spawn& spawn);

    // Another jet, placed in the same way; it flies straight until somebody writes
    // its Manoeuvre. Elevation, wind and date are the player's, not those of `spawn`.
    sim::Entity spawn_ai(sim::World& world, const Spawn& spawn);

    // The player's jet: who it is (invalid in a world without one), and its flight
    // model, which is always there.
    [[nodiscard]] sim::SimId player() const noexcept { return player_.id; }
    [[nodiscard]] const fm::F16& jet() const noexcept { return *player_.model; }

    // The flight model of any of the jets; null if none of them has this id.
    [[nodiscard]] const fm::F16* jet(sim::SimId id) const noexcept {
        const Airframe& found = airframe(id);
        return found.id == id ? found.model.get() : nullptr;
    }

    // The player's Health is dead (W11): F16Vehicle::step watches the Health,
    // logs the death once and keeps this flag; Flight::view() copies it into
    // JetView::dead. Setup state, not sim state: a reload that restores a
    // living Health clears it on the next step.
    [[nodiscard]] bool health_dead() const noexcept { return player_.dead; }

    // How deep the hull of a jet is in the ground, m (crash.hpp); negative above it.
    [[nodiscard]] double hull_depth(sim::SimId id) const;

    // Flight::arm: resolve the stores' weapons and remember where to spawn.
    void arm(sim::World& world, const weapons::WeaponLibrary& library, sim::EventBuffer* events,
             std::span<const StoreWeapon> replace);

    // The pre-launch (rail) seeker state (W10b P4): the selected station's
    // seeker, a derived runtime cache (stores_control.hpp) recomputed every
    // step and at every release. Flight::view() copies the display fields
    // into JetView; release() gates on locked.
    [[nodiscard]] const RailSeeker& rail_seeker() const noexcept { return rail_seeker_; }

    // Whether the selected store could be released right now — the SHOOT
    // cue (Flight::view). The same question release() asks, minus the
    // release: master arm, a valid station holding a weapon, off the ground,
    // inside the launch load factor window, and the weapon's own lock (the
    // rail seeker for an infrared weapon, the jet's Designation Track for
    // the rest). Side-effect-free: it reads the rail seeker cache the
    // cockpit shows, it does not refresh it (release() does that at its top).
    [[nodiscard]] bool shot_ready(const sim::World& world) const;

    // The selected store's cached impact prediction (W14 release cue),
    // refreshed every fifth Systems tick (every 20th base tick, 20 Hz);
    // Flight::view() copies it into JetView.
    [[nodiscard]] sim::Vec3 impact_point() const noexcept { return impact_point_; }
    [[nodiscard]] bool impact_valid() const noexcept { return impact_valid_; }

private:
    struct Tunings;

    // What a jet has beside its components. Setup state, rebuilt by restore().
    struct Airframe {
        sim::SimId id;
        std::unique_ptr<fm::F16> model;
        // Its Health went dead on an earlier step (W11): the one-shot log in
        // step() fires on the rising edge of this.
        bool dead = false;
    };

    // The jet lies where it hit the ground, from now on.
    void wreck(Airframe& jet, FmState& st, world::Kinematics& kin, world::Signature& sig,
               world::Health& h) const;

    // The airframe of a jet that spawn() or restore() has seen.
    [[nodiscard]] Airframe& airframe(sim::SimId id) noexcept;
    [[nodiscard]] const Airframe& airframe(sim::SimId id) const noexcept;

    void place(fm::F16& model, const Spawn& spawn) const;
    // Fill the components every jet has from its model, just placed.
    void begin(sim::Ecs& ecs, sim::Entity e, const fm::F16& model, const Spawn& spawn) const;

    // Write a jet's pose and heat into its shared world components;
    // `first`: no earlier velocity to estimate the acceleration from.
    void publish(const fm::F16& model, world::Kinematics& k, world::Signature& sig,
                 bool first) const;

    // Stores control (W06). A press or a ripple tick releases one store when
    // the rule allows; each refusal is written to StoresControl::last_refusal.
    // Spawns the munition after the ECS loop (an entity is created).
    // `total`: the stores in this press (the ripple size; 0 on a ripple tick)
    // — written to the ripple fields only when the first store leaves.
    // Returns true if a store left.
    bool release(sim::World& world, bool ripple_step, std::uint32_t total);
    void master_arm(sim::World& world, bool armed);
    void select_station(sim::World& world, std::uint32_t target);
    void press_release(sim::World& world, bool pressed, std::uint32_t count);
    // One decoy of `kind` leaves the jet, unless that kind is used up or the
    // last item is less than kMinDispenseTicks old.
    void dispense(sim::World& world, std::uint32_t kind);
    // The Physics-tick part of a ripple: the next store when it is due.
    void step_ripple(sim::World& world);
    // Recompute rail_seeker_ from the jet's state and the jet's Designation
    // (W10b P4, stores_control.hpp): alive when the selected station is armed
    // and carries a weapon that must see its target before launch; the axis
    // slaves to the designation within max_off_boresight; with no valid
    // designation inside that cone the head self-acquires the strongest
    // lockable source in it (W10b P4b); locked when the target's signal is
    // strictly above the threshold. Refreshed on the Systems-due ticks (after
    // the publish), on snapshot restore, and at the top of release(), so the
    // gate and the cockpit read the same fresh state.
    void update_rail_seeker(const sim::World& world);
    // Refresh the impact prediction cache from the selected store (W14).
    void update_impact_prediction(const sim::World& world);

    std::shared_ptr<const fm::F16Data> data_;
    Airframe player_;
    std::vector<Airframe> others_;
    HandsData hands_;
    // Armament (setup, not state): null library = no weapons.
    const weapons::WeaponLibrary* library_ = nullptr;
    sim::EventBuffer* events_ = nullptr;
    std::array<std::optional<std::uint16_t>, fm::kStoreKinds> weapon_of_store_{};
    // The selected station's pre-launch seeker state (W10b P4): runtime cache,
    // not saved state (see stores_control.hpp).
    RailSeeker rail_seeker_;
    sim::Vec3 impact_point_{};
    bool impact_valid_ = false;
    world::Environment& env_;
    std::unique_ptr<Tunings> tunings_;
};

}  // namespace viper::flight
