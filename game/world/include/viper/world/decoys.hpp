// Decoys (flares and chaff): point masses that only drag and fall, with a
// signature that follows a curve of their age. A seeker sees them as it sees
// anything else with a Signature. All numbers are invented and live in
// data/world/flare.csv and chaff.csv.
//
// Decoys have no ground interaction: they end with their lifetime only.
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/environment.hpp>

#include <cstdint>
#include <filesystem>
#include <vector>

namespace viper::sim {
class World;
}

namespace viper::world {

// Decoy.kind
namespace decoy {
inline constexpr std::uint8_t kFlare = 1;
inline constexpr std::uint8_t kChaff = 2;
}  // namespace decoy

// One kind of decoy. The signature (a flare's heat, chaff's cross-section)
// rises linearly to `peak`, holds, then falls linearly to `end`.
struct DecoySpec {
    double peak = 0.0;                 // heat, or m^2
    double end = 0.0;                  // heat, or m^2, at the end of the lifetime
    double rise_time = 0.0;            // s
    double hold_time = 0.0;            // s
    double decay_time = 0.0;           // s
    double drag_area_over_mass = 0.0;  // m^2/kg
    double eject_speed = 0.0;          // m/s, out of the dispenser's belly
    double size = 0.0;                 // m

    [[nodiscard]] double lifetime() const noexcept { return rise_time + hold_time + decay_time; }
    [[nodiscard]] double strength(double age) const noexcept;
};

struct DecoyData {
    DecoySpec flare;
    DecoySpec chaff;

    // Reads flare.csv and chaff.csv from a data directory's world/ folder.
    // Throws std::runtime_error on a missing key.
    static DecoyData load(const std::filesystem::path& world_dir);

    [[nodiscard]] const DecoySpec& of(std::uint8_t kind) const noexcept {
        return kind == decoy::kFlare ? flare : chaff;
    }
};

// Create a decoy with Kinematics, Signature and Decoy. `velocity` includes the
// ejection velocity. The system writes the signature from its first step on.
// Never call inside an ECS loop.
sim::Entity create_decoy(sim::World& world, std::uint8_t kind, const sim::Vec3& ecef,
                         const sim::Vec3& velocity, double drag_area_over_mass, std::uint8_t side,
                         std::uint32_t tick);

// Append the pose of every decoy, in ascending id order.
void collect_decoys(const sim::World& world, std::vector<sim::EntityPose>& out);

// The Physics system "world.decoys". The environment must outlive it, and the
// world components must be registered already.
class DecoySystem {
public:
    DecoySystem(sim::World& world, const Environment& env, const std::filesystem::path& world_dir);
    DecoySystem(const DecoySystem&) = delete;
    DecoySystem& operator=(const DecoySystem&) = delete;
    DecoySystem(DecoySystem&&) = delete;
    DecoySystem& operator=(DecoySystem&&) = delete;
    ~DecoySystem() = default;

    void step(sim::World& world);

private:
    const Environment& env_;
    DecoyData data_;
    std::vector<sim::Entity> expired_;  // scratch, rebuilt every step
};

}  // namespace viper::world
