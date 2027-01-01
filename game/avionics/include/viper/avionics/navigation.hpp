// The navigation computer: the route that was loaded into the jet, and the steerpoint it
// guides to. That is changed by command (world/ids.hpp, kSteerpoint), so a recording has it.
//
// State: an entity of its own (NavigationState), linked to its platform by SimId. A jet
// without a route has none, so worlds without routes hash as before.
#pragma once

#include <viper/mission/route.hpp>
#include <viper/sim/command.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/world/ids.hpp>

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <string_view>

namespace viper::sim {
class World;
}

namespace viper::avionics {

// A mission::Route in saved form, without its names.
struct NavigationState {
    static constexpr sim::ComponentId kComponentId = world::component::kNavigation;
    static constexpr std::string_view kComponentName = "avionics.Navigation";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 2;  // 2: speed_kt
    static constexpr std::int32_t kNoTime = -1;

    sim::SimId platform;  // the vehicle carrying it
    std::uint8_t count = 0;
    std::uint8_t selected = 0;  // of `count`, from 0
    std::array<double, mission::kMostSteerpoints> lat_deg{};
    std::array<double, mission::kMostSteerpoints> lon_deg{};
    std::array<double, mission::kMostSteerpoints> altitude_ft{};
    std::array<std::int32_t, mission::kMostSteerpoints> time_s{};  // of the day, or kNoTime
    std::array<std::uint8_t, mission::kMostSteerpoints> kind{};    // mission::Steerpoint::Kind
    std::array<double, mission::kMostSteerpoints> speed_kt{};  // over the ground, on the way to it

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("platform", s.platform);
        v("count", s.count);
        v("selected", s.selected);
        v("lat_deg", s.lat_deg);
        v("lon_deg", s.lon_deg);
        v("altitude_ft", s.altitude_ft);
        v("time_s", s.time_s);
        v("kind", s.kind);
        v("speed_kt", s.speed_kt);
    }
};

// Where the pilot is guided to.
struct Destination {
    int number = 1;  // as the pilot counts them, from 1
    mission::Steerpoint steerpoint;
};

// The navigation computers of one world. Create it in setup: it registers the component and
// the command, which only the player's jet hears.
class Navigation {
public:
    Navigation(sim::World& world, std::function<sim::SimId()> player);

    // Load a route into a vehicle, in place of the one it had, with the steerpoint of this number
    // selected, or the last one if there are fewer. Nothing happens if the route is empty. A leg
    // without a speed gets mission::kUsualSpeed (see mission::with_speeds).
    static void load(sim::World& world, sim::SimId platform, const mission::Route& route,
                     int number);

    // The computer of a vehicle; null if it has none. Good until an entity comes or goes.
    [[nodiscard]] static NavigationState* of(sim::World& world, sim::SimId platform);

    // Nullopt without a route.
    [[nodiscard]] static std::optional<Destination> destination(const sim::World& world,
                                                                sim::SimId platform);
    // Without names and speeds; empty without one.
    [[nodiscard]] static mission::Route route(const sim::World& world, sim::SimId platform);
};

}  // namespace viper::avionics
