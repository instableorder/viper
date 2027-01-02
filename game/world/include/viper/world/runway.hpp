// The runway that AI pilots take off from and land on. A world has one or none.
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/ids.hpp>

#include <cstdint>
#include <string_view>

namespace viper::world {

struct Runway {
    static constexpr sim::ComponentId kComponentId = component::kRunway;
    static constexpr std::string_view kComponentName = "world.Runway";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    // Both thresholds, degrees; one lands from the first towards the second.
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double end_lat_deg = 0.0;
    double end_lon_deg = 0.0;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("lat_deg", s.lat_deg);
        v("lon_deg", s.lon_deg);
        v("end_lat_deg", s.end_lat_deg);
        v("end_lon_deg", s.end_lon_deg);
    }
};

// Nellis AFB, 03L (FAA).
inline constexpr Runway kNellis03L{36.0 + 13.601667 / 60.0, -(115.0 + 2.808167 / 60.0),
                                   36.0 + 14.854833 / 60.0, -(115.0 + 1.450000 / 60.0)};

// A point of the runway: metres from the first threshold towards the second, and to the right.
struct OnRunway {
    double along = 0.0;
    double across = 0.0;
};

// The runway as a straight line, for somebody near it.
struct RunwayLine {
    sim::Vec3 begin{};  // the first threshold, at the ellipsoid, ECEF
    sim::Vec3 along{};  // unit
    sim::Vec3 right{};  // unit
    double length = 0.0;
    double heading = 0.0;  // rad true

    explicit RunwayLine(const Runway& runway) noexcept;
    [[nodiscard]] OnRunway where(const sim::Vec3& ecef) const noexcept;
    // At the ellipsoid.
    [[nodiscard]] sim::Vec3 ecef_of(const OnRunway& at) const noexcept;
};

// Null if the world has none.
[[nodiscard]] const Runway* runway_of(const sim::Ecs& ecs) noexcept;

}  // namespace viper::world
