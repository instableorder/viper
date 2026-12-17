// Vehicles: one interface for everything in the detail layer that moves under
// its own physics (crude-fight slice, step S7). The player's F-16 is the first
// vehicle type; the L1 bandit and missiles follow on the same interface.
//
// A vehicle type is one object per world (the F-16 flight model, a
// kinematic aircraft, a missile class). It keeps the state of every vehicle
// of its type in its own saved components, so snapshots, state hashes and
// replays cover it as before; anything else it holds (flight-model objects,
// data tables, caches) is rebuilt from those components by restore().
//
// The interface is four seams:
//   * controls in: commands of the types the vehicle type declares, applied
//     at the start of the tick (DR-02); AI and autopilots later write the
//     type's control component directly from the slower rate groups, which
//     run before physics on the same tick.
//   * tick: step() advances every vehicle of the type by one 400 Hz base
//     tick, in the Physics group, types in the order they were added.
//   * state out: collect() reports each vehicle's pose, with its SimId and
//     a game-defined kind. Presentation, ACMI and (later) sensors, AI and
//     weapons read vehicles only through this, never a type's internals.
//   * restore: after a snapshot load, rebuild the non-saved working state.
//
// Types are setup, not state: add them in setup code, the same for a new
// world and one about to load a snapshot or replay a recording.
//
// Deliberately not here yet:
//   * Ownership for multiplayer (state sync with distributed ownership): an
//     engine component naming the peer that owns each vehicle, with
//     Vehicles stepping only the vehicles this peer owns. It is added with
//     multiplayer, because a new component changes every state hash.
//   * Sensors, stores and weapons, damage: their own interfaces, built on
//     VehicleState.
#pragma once

#include <viper/sim/command.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/vec.hpp>

#include <cstdint>
#include <memory>
#include <span>
#include <string_view>
#include <utility>
#include <vector>

namespace viper::sim {

class World;

// What every vehicle shows the rest of the sim after a tick.
struct VehicleState {
    SimId id;
    std::uint32_t kind = 0;  // game-defined: model, sound, ACMI type
    Vec3 ecef{};             // m
    Vec3 velocity{};         // m/s relative to the Earth, ECEF axes
    Quat attitude{};         // body -> ECEF
};

class VehicleType {
public:
    VehicleType() = default;
    VehicleType(const VehicleType&) = delete;
    VehicleType& operator=(const VehicleType&) = delete;
    VehicleType(VehicleType&&) = delete;
    VehicleType& operator=(VehicleType&&) = delete;
    virtual ~VehicleType() = default;

    // A short stable name for logs and tools ("f16").
    [[nodiscard]] virtual std::string_view name() const noexcept = 0;

    // Controls in: the command types this vehicle type handles. Each type is
    // registered with the world once, when the type is added.
    [[nodiscard]] virtual std::span<const CommandType> command_types() const noexcept { return {}; }
    virtual void control(World& world, const Command& c) {
        (void)world;
        (void)c;
    }

    // Advance every vehicle of this type by one base tick.
    virtual void step(World& world) = 0;

    // After a snapshot load: rebuild what is not saved from the saved
    // components. The world's tunables are already loaded.
    virtual void restore(World& world) { (void)world; }

    // State out: append every vehicle of this type, in ECS iteration order.
    virtual void collect(const World& world, std::vector<VehicleState>& out) const = 0;
};

// The vehicle types of one world. It registers one Physics system,
// "vehicles.step", and a load hook, so create it at the point in setup where
// vehicles should step relative to the other systems.
class Vehicles {
public:
    explicit Vehicles(World& world);
    Vehicles(const Vehicles&) = delete;
    Vehicles& operator=(const Vehicles&) = delete;
    Vehicles(Vehicles&&) = delete;
    Vehicles& operator=(Vehicles&&) = delete;
    ~Vehicles();

    // Add a type (setup only). Types step in the order they are added.
    template <typename T>
    T& add(std::unique_ptr<T> type) {
        T& ref = *type;
        add_type(std::move(type));
        return ref;
    }

    [[nodiscard]] std::size_t type_count() const noexcept { return types_.size(); }
    [[nodiscard]] const VehicleType& type(std::size_t i) const noexcept { return *types_[i]; }

    // Every vehicle of every type, sorted by SimId.
    [[nodiscard]] std::vector<VehicleState> states(const World& world) const;

private:
    void add_type(std::unique_ptr<VehicleType> type);

    World& world_;
    std::vector<std::unique_ptr<VehicleType>> types_;
};

}  // namespace viper::sim
