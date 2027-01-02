#include "ground_fires.hpp"

#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>

#include <array>

namespace viper::app {

std::span<const FirePlace> fires_around_las_vegas() noexcept {
    static constexpr std::array<FirePlace, 9> kPlaces{{
        // North-east, past Nellis and the speedway: ahead after a take-off from runway 03.
        {36.3180, -114.9520, 28.0, 1.0},
        {36.3205, -114.9485, 14.0, 0.9},
        {36.3150, -114.9555, 10.0, 1.0},
        // North, in the wash at Tule Springs: brush.
        {36.3450, -115.1750, 22.0, 0.25},
        // North-west, under Kyle Canyon.
        {36.3450, -115.3600, 16.0, 0.9},
        // South-west, behind Blue Diamond: brush, in two places.
        {36.0000, -115.3700, 35.0, 0.15},
        {36.0030, -115.3650, 18.0, 0.3},
        // South, in the hills at Sloan.
        {35.9050, -115.1600, 24.0, 1.0},
        // East, between Frenchman Mountain and Lake Mead.
        {36.1350, -114.9300, 18.0, 0.7},
    }};
    return kPlaces;
}

std::vector<render::GroundFire> light_fires(std::span<const FirePlace> places,
                                            const world::Environment& environment) {
    std::vector<render::GroundFire> fires;
    fires.reserve(places.size());
    for (const FirePlace& p : places) {
        const auto at = [&](double height) {
            return sim::geo::to_ecef(
                {sim::degrees(p.latitude), sim::degrees(p.longitude), sim::metres(height)});
        };
        const double ground = -environment.height_above_ground(at(0.0));
        fires.push_back({.position = at(ground), .width = p.width, .soot = p.soot, .wind = {}});
    }
    return fires;
}

render::GroundFire fire_at_wreck(const sim::Vec3& ecef, const world::Environment& environment) {
    constexpr double kWidth = 12.0;  // m
    const sim::Vec3 up = -environment.down(ecef);
    return {.position = ecef - up * environment.height_above_ground(ecef),
            .width = kWidth,
            .soot = 1.0,
            .wind = {}};
}

void blow_on(std::span<render::GroundFire> fires, const world::Environment& environment) {
    for (render::GroundFire& fire : fires) {
        fire.wind = environment.wind_ecef(fire.position);
    }
}

}  // namespace viper::app
