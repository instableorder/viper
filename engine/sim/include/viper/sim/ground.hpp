// The ground under a point, as the sim sees it (DR-12).
//
// height_above returns the height of an ECEF point over the surface (negative
// below it) and the surface normal as an ECEF unit vector. The terrain
// service (engine/terrain) implements it from the baked theatre; FlatGround
// is a level plane for tests and the flight-model regression.
#pragma once

#include <viper/sim/geo.hpp>
#include <viper/sim/vec.hpp>

#include <cstdint>

namespace viper::sim {

// What the ground is made of under a point, for sensors (hot or cold
// background, radar clutter, multipath).
enum class SurfaceKind : std::uint8_t { Unknown, Water, Bare, Vegetation, Urban, Paved, Snow };

class Ground {
public:
    virtual ~Ground() = default;
    [[nodiscard]] virtual double height_above(const Vec3& ecef, Vec3& up_ecef) const = 0;
    // True if the straight segment a-b clears the surface.
    [[nodiscard]] virtual bool line_of_sight(const Vec3& a, const Vec3& b) const = 0;
    // Surface kind under an ECEF point.
    [[nodiscard]] virtual SurfaceKind surface_kind(const Vec3& ecef) const = 0;
};

// Level ground at a fixed height above the WGS-84 ellipsoid.
class FlatGround final : public Ground {
public:
    explicit FlatGround(double elevation) noexcept : elevation_(elevation) {}
    [[nodiscard]] double height_above(const Vec3& ecef, Vec3& up_ecef) const override {
        const geo::Geodetic g = geo::to_geodetic(ecef);
        up_ecef = -geo::ned_frame(g.latitude, g.longitude).down;
        return g.height.si() - elevation_;
    }
    // Both ends above the plane and 16 fixed points between them, so the
    // curvature of the Earth hides what is far enough apart and low enough.
    [[nodiscard]] bool line_of_sight(const Vec3& a, const Vec3& b) const override {
        constexpr int kSamples = 16;
        Vec3 up;
        if (height_above(a, up) < 0.0 || height_above(b, up) < 0.0) {
            return false;
        }
        for (int i = 1; i <= kSamples; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(kSamples + 1);
            if (height_above(a + (b - a) * t, up) < 0.0) {
                return false;
            }
        }
        return true;
    }
    [[nodiscard]] SurfaceKind surface_kind(const Vec3& /*ecef*/) const override {
        return SurfaceKind::Bare;
    }
    [[nodiscard]] double elevation() const noexcept { return elevation_; }

private:
    double elevation_;
};

}  // namespace viper::sim
