// The ground under a point, as the sim sees it (DR-12).
//
// height_above returns the height of an ECEF point over the surface (negative
// below it) and the surface normal as an ECEF unit vector. The terrain
// service (engine/terrain) implements it from the baked theatre; FlatGround
// is a level plane for tests and the flight-model regression.
#pragma once

#include <viper/sim/geo.hpp>
#include <viper/sim/vec.hpp>

namespace viper::sim {

class Ground {
public:
    virtual ~Ground() = default;
    [[nodiscard]] virtual double height_above(const Vec3& ecef, Vec3& up_ecef) const = 0;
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
    [[nodiscard]] double elevation() const noexcept { return elevation_; }

private:
    double elevation_;
};

}  // namespace viper::sim
