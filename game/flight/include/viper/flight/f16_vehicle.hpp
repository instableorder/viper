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
// One F-16 per world for now: the flight-model object holds the dynamic
// state of a single jet between ticks. spawn() refuses a second one.
#pragma once

#include <viper/flight/flight.hpp>
#include <viper/fm/f16.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/tunables.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/world/components.hpp>

#include <filesystem>
#include <memory>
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

    // Place the jet (on the ground, or trimmed in the air when
    // spawn.altitude > 0) over the environment's surface and create its
    // entity. Returns a null entity if the world already has an F-16.
    sim::Entity spawn(sim::World& world, const Spawn& spawn);

    [[nodiscard]] const fm::F16& jet() const noexcept { return *jet_; }

private:
    struct Tunings;

    // Write the jet's pose and heat into its shared world components;
    // `first`: no earlier velocity to estimate the acceleration from.
    void publish(world::Kinematics& k, world::Signature& sig, bool first) const;

    std::unique_ptr<fm::F16> jet_;
    world::Environment& env_;
    std::unique_ptr<Tunings> tunings_;
};

}  // namespace viper::flight
