// How a module asks the environment a question: air, wind, the ground, the
// sun. One object per world, owned by the session. It holds no sim state
// itself: the date is the Clock component, and the wind is set by whoever
// owns the weather (flight's tunables for now).
#pragma once

#include <viper/fm/atmosphere.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/vec.hpp>

#include <cstdint>

namespace viper::sim {
class World;
}

namespace viper::world {

// The part of the spectrum a signal travels in (for transmission()).
enum class Band : std::uint8_t { Visible, Infrared, Radar };

class Environment {
public:
    // Over this ground (must outlive the environment) and atmosphere.
    Environment(const sim::Ground& ground, const fm::Atmosphere& atmosphere) noexcept
        : ground_(&ground), atm_(atmosphere) {}
    // No ground given: a level plane (see set_flat_elevation).
    explicit Environment(const fm::Atmosphere& atmosphere = {}) noexcept : atm_(atmosphere) {}

    // Fly over this ground instead of the flat plane (nullptr: the plane).
    void set_ground(const sim::Ground* ground) noexcept { ground_ = ground; }
    // The level plane used when there is no ground, m above the ellipsoid.
    void set_flat_elevation(double elevation) noexcept { flat_ = sim::FlatGround{elevation}; }
    [[nodiscard]] const sim::Ground& ground() const noexcept {
        return ground_ != nullptr ? *ground_ : flat_;
    }
    [[nodiscard]] bool has_ground() const noexcept { return ground_ != nullptr; }

    [[nodiscard]] fm::Atmosphere& atmosphere() noexcept { return atm_; }
    [[nodiscard]] const fm::Atmosphere& atmosphere() const noexcept { return atm_; }

    // ISA at the point's height above mean sea level.
    [[nodiscard]] fm::Air air(const sim::Vec3& ecef) const;
    // The wind (the direction the air moves to) in ECEF axes.
    [[nodiscard]] sim::Vec3 wind_ecef(const sim::Vec3& ecef) const;
    // Local down, unit, ECEF axes.
    [[nodiscard]] sim::Vec3 down(const sim::Vec3& ecef) const;
    [[nodiscard]] double height_above_ground(const sim::Vec3& ecef) const;
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const {
        return ground().line_of_sight(a, b);
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3& ecef) const {
        return ground().surface_kind(ecef);
    }
    // Unit vector to the sun, ECEF axes, at the world's current tick.
    [[nodiscard]] sim::Vec3 sun_direction(const sim::World& world) const;
    // Fraction of a signal that survives the weather between two points.
    // There is no weather model yet: always 1.
    [[nodiscard]] double transmission(const sim::Vec3& a, const sim::Vec3& b, Band band) const;

private:
    const sim::Ground* ground_ = nullptr;
    sim::FlatGround flat_{0.0};
    fm::Atmosphere atm_;
};

}  // namespace viper::world
