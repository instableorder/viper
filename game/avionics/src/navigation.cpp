#include <viper/avionics/navigation.hpp>
#include <viper/mission/timetable.hpp>
#include <viper/sim/world.hpp>

#include <algorithm>
#include <cstddef>
#include <utility>

namespace viper::avionics {

namespace {

namespace steerpoint = world::command::steerpoint;

// Next and previous go round: after the last one comes the first.
void select(NavigationState& s, const sim::Command& c) {
    switch (c.target) {
        case steerpoint::kNext:
            s.selected = static_cast<std::uint8_t>((s.selected + 1) % s.count);
            break;
        case steerpoint::kPrevious:
            s.selected = static_cast<std::uint8_t>((s.selected + s.count - 1) % s.count);
            break;
        case steerpoint::kNumber:
            if (c.value >= 1.0 && c.value <= static_cast<double>(s.count)) {
                s.selected = static_cast<std::uint8_t>(c.value - 1.0);
            }
            break;
        default: break;
    }
}

mission::Steerpoint steerpoint_of(const NavigationState& s, std::size_t i) {
    mission::Steerpoint out;
    out.lat_deg = s.lat_deg[i];
    out.lon_deg = s.lon_deg[i];
    out.altitude_ft = s.altitude_ft[i];
    out.kind = static_cast<mission::Steerpoint::Kind>(s.kind[i]);
    if (s.time_s[i] != NavigationState::kNoTime) {
        out.time_s = s.time_s[i];
    }
    return out;
}

}  // namespace

Navigation::Navigation(sim::World& world, std::function<sim::SimId()> player) {
    world.ecs().register_component<NavigationState>();
    world.on_command(world::command::kSteerpoint,
                     [player = std::move(player)](sim::World& w, const sim::Command& c) {
                         if (NavigationState* s = of(w, player()); s != nullptr) {
                             select(*s, c);
                         }
                     });
}

NavigationState* Navigation::of(sim::World& world, sim::SimId platform) {
    NavigationState* found = nullptr;
    world.ecs().each<NavigationState>([&](sim::Entity, NavigationState& s) {
        if (s.platform == platform) {
            found = &s;
        }
    });
    return found;
}

void Navigation::load(sim::World& world, sim::SimId platform, const mission::Route& route,
                      int number) {
    if (route.empty()) {
        return;
    }
    NavigationState* const had = of(world, platform);
    sim::Ecs& ecs = world.ecs();
    NavigationState& s =
        had != nullptr ? *had : ecs.get<NavigationState>(ecs.create<NavigationState>());
    s = NavigationState{};
    s.platform = platform;
    s.count = static_cast<std::uint8_t>(std::min(route.size(), mission::kMostSteerpoints));
    s.selected = static_cast<std::uint8_t>(std::clamp(number, 1, static_cast<int>(s.count)) - 1);
    for (std::size_t i = 0; i < s.count; ++i) {
        const mission::Steerpoint& from = route[i];
        s.lat_deg[i] = from.lat_deg;
        s.lon_deg[i] = from.lon_deg;
        s.altitude_ft[i] = from.altitude_ft;
        s.time_s[i] = from.time_s.value_or(NavigationState::kNoTime);
        s.kind[i] = static_cast<std::uint8_t>(from.kind);
        s.speed_kt[i] = from.speed_kt.value_or(mission::kUsualSpeed);
    }
}

std::optional<Destination> Navigation::destination(const sim::World& world, sim::SimId platform) {
    std::optional<Destination> found;
    world.ecs().each<NavigationState>([&](sim::Entity, const NavigationState& s) {
        if (s.platform == platform) {
            found = {.number = s.selected + 1, .steerpoint = steerpoint_of(s, s.selected)};
        }
    });
    return found;
}

mission::Route Navigation::route(const sim::World& world, sim::SimId platform) {
    mission::Route route;
    world.ecs().each<NavigationState>([&](sim::Entity, const NavigationState& s) {
        for (std::size_t i = 0; s.platform == platform && i < s.count; ++i) {
            route.push_back(steerpoint_of(s, i));
        }
    });
    return route;
}

}  // namespace viper::avionics
