#include "departures.hpp"

#include <viper/fm/f16.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <string>

namespace viper::app {

namespace {

constexpr double kFoot = 0.3048;            // m
constexpr double kKnot = 1852.0 / 3600.0;   // m/s
constexpr double kUsualUndulation = -30.0;  // m, around Nellis
constexpr double kDegree = 0.017453292519943295;

void set_undulation(fight::Start& start, const terrain::EnvironmentService* ground) {
    if (ground != nullptr) {
        start.geoid_undulation = ground->geoid_undulation(sim::degrees(start.spawn.lat_deg),
                                                          sim::degrees(start.spawn.lon_deg));
    }
}

// "2 kestrel, 2 tank370", or "clean".
std::string stores_text(const std::array<fm::Store, fm::kStations>& loadout) {
    std::string text;
    for (std::size_t k = 1; k < fm::kStoreKinds; ++k) {
        const auto store = static_cast<fm::Store>(k);
        const auto count = std::ranges::count(loadout, store);
        if (count > 0) {
            text += std::format("{}{} {}", text.empty() ? "" : ", ", count, fm::store_name(store));
        }
    }
    return text.empty() ? "clean" : text;
}

}  // namespace

void begin_in_the_air(fight::Start& start, const AirStart& place,
                      const terrain::EnvironmentService* ground) {
    const auto& [lat_deg, lon_deg, altitude_ft, heading_deg, knots] = place;
    start.spawn.lat_deg = lat_deg;
    start.spawn.lon_deg = lon_deg;
    start.spawn.heading_deg = heading_deg;
    set_undulation(start, ground);
    start.spawn.altitude =
        altitude_ft * kFoot + (ground != nullptr ? start.geoid_undulation : kUsualUndulation);
    start.spawn.tas = knots * kKnot;
}

// FAA: threshold 36-13.601667N 115-02.808167W, far end 36-14.854833N 115-01.450000W.
void begin_on_the_runway(fight::Start& start, const terrain::EnvironmentService* ground) {
    constexpr double kLat0 = 36.0 + 13.601667 / 60.0, kLon0 = -(115.0 + 2.808167 / 60.0);
    constexpr double kLat1 = 36.0 + 14.854833 / 60.0, kLon1 = -(115.0 + 1.450000 / 60.0);
    const double north = (kLat1 - kLat0) * 111'000.0;
    const double east = (kLon1 - kLon0) * 111'000.0 * std::cos(kLat0 * kDegree);
    const double length = std::hypot(north, east);
    start.spawn.heading_deg = std::atan2(east, north) / kDegree;
    start.spawn.lat_deg = kLat0 + (kLat1 - kLat0) * 100.0 / length;
    start.spawn.lon_deg = kLon0 + (kLon1 - kLon0) * 100.0 / length;
    if (ground != nullptr) {
        start.spawn.elevation =
            ground->height(sim::degrees(start.spawn.lat_deg), sim::degrees(start.spawn.lon_deg));
    }
    start.spawn.altitude = 0.0;
    start.spawn.tas = 0.0;
    set_undulation(start, ground);
}

std::vector<Departure> departures(const fight::Start& common, const fight::Setup& bandit,
                                  const terrain::EnvironmentService* ground) {
    fight::Start local = common;
    local.bandit.reset();
    begin_on_the_runway(local, ground);
    fight::Start ranges = local;
    begin_in_the_air(ranges, kNorthRanges, ground);
    fight::Start intercept = ranges;
    intercept.bandit = bandit;
    std::array<fm::Store, fm::kStations>& stores = intercept.spawn.loadout;
    if (std::ranges::count(stores, fm::Store::kNone) == std::ssize(stores)) {
        stores[1] = stores[7] = fm::Store::kKestrel;
    }
    const std::string time = sim::utc_text(common.spawn.epoch_days).substr(11, 5);
    return {
        {{time, "Viper 11", "Local", "Runway 03L", stores_text(local.spawn.loadout)}, local},
        {{time, "Viper 21", "North ranges", "Air, 20,000 ft", stores_text(ranges.spawn.loadout)},
         ranges},
        {{time, "Viper 31", "Intercept, 1 v 1", "Air, 20,000 ft", stores_text(stores)}, intercept}};
}

}  // namespace viper::app
