// What the weather model says, as the renderer's clouds (apps/viper/weather_sky.hpp).
#include "test_harness.hpp"

#include <viper/render/clouds.hpp>
#include <viper/sim/sun.hpp>

#include <algorithm>
#include <clouds_boxes.h>
#include <cmath>
#include <filesystem>
#include <weather_sky.hpp>

using namespace viper;
using render::clouds::Place;

namespace {

world::Weather low_cloud(double cover, double heaped, double base, double deep) {
    world::Weather w;
    w.low = {cover, base, base + deep, heaped};
    w.sight = 60.0;
    return w;
}

std::filesystem::path climates() {
    return std::filesystem::path{VIPER_SOURCE_DIR} / "data" / "climate";
}

}  // namespace

VIPER_TEST("weather sky: more cloud in the weather is more cloud in the sky") {
    for (const double heaped : {0.0, 0.5, 1.0}) {
        float last = -1.0F;
        for (int i = 0; i <= 20; ++i) {
            const double cover = 0.05 * i;
            const Place p = app::place_of(low_cloud(cover, heaped, 2000.0, 900.0), 570.0);
            const float much = p.heaps + 2.0F * std::max(p.closed, p.banks);
            CHECK(much >= last - 1e-4F);
            last = much;
        }
    }
    const Place none = app::place_of(low_cloud(0.0, 0.0, 2000.0, 900.0), 570.0);
    CHECK(none.heaps == 0.0F && none.closed == 0.0F && none.lid == 0.0F && none.veil == 0.0F);
    const Place closed = app::place_of(low_cloud(1.0, 0.0, 2000.0, 1300.0), 570.0);
    CHECK(closed.closed == 1.0F && closed.heaps == 0.0F && closed.banks == 0.0F);
    CHECK(std::abs(closed.base - 1430.0F) < 1.0F && std::abs(closed.deep - 1300.0F) < 1.0F);
}

VIPER_TEST("weather sky: flat cloud that is not deep and brings no rain lies in calm banks") {
    world::Weather w = low_cloud(0.6, 0.0, 2000.0, 400.0);
    const Place calm = app::place_of(w, 570.0);
    CHECK(std::abs(calm.banks - 0.6F) < 1e-4F && calm.closed == 0.0F && calm.heaps == 0.0F);
    CHECK(std::abs(calm.deep - 400.0F) < 1.0F);
    // They are all where the boxes look for cloud.
    const auto range = render::clouds::cloudy(render::clouds::kAround, {&calm, 1});
    CHECK(range && (*range)[0] < calm.base - 200.0F &&
          (*range)[1] > calm.base + calm.deep + 450.0F);
    // A few cumulus among them would be spots on them.
    w.low.heaped = 0.1;
    CHECK(app::place_of(w, 570.0).heaps == 0.0F);
    // The deeper it is, or the harder it rains, the less.
    w = low_cloud(0.6, 0.0, 2000.0, 1100.0);
    CHECK(app::place_of(w, 570.0).banks < 0.4F && app::place_of(w, 570.0).closed > 0.0F);
    // On the way from one to the other an overcast sky does not open.
    for (double deep = 400.0; deep < 1500.0; deep += 50.0) {
        const Place p = app::place_of(low_cloud(1.0, 0.0, 2000.0, deep), 570.0);
        CHECK(std::max(p.banks, p.closed) > 0.99F);
    }
    w = low_cloud(0.6, 0.0, 2000.0, 400.0);
    w.rain = 1.0;
    CHECK(app::place_of(w, 570.0).banks == 0.0F && app::place_of(w, 570.0).closed > 0.5F);
}

VIPER_TEST("weather sky: what rains is closed, and towers stand on it if the sun has made them") {
    world::Weather w = low_cloud(0.5, 1.0, 2500.0, 5000.0);
    const Place dry = app::place_of(w, 570.0);
    CHECK(dry.closed < 0.5F && dry.heaps > 0.0F && dry.deep < 700.0F);
    w.rain = 5.0;
    const Place wet = app::place_of(w, 570.0);
    CHECK(wet.closed == 1.0F && wet.deep > 900.0F && wet.deep < 1100.0F);
    CHECK(wet.heaps == 1.0F && wet.tall > 3.0F);
    // Without rain, too, if they are thick and take most of the sky.
    const Place dark = app::place_of(low_cloud(0.75, 0.7, 2500.0, 5000.0), 570.0);
    CHECK(dark.closed == 1.0F && dark.heaps == 1.0F && dark.deep < 600.0F);
    // They reach through middle cloud.
    w.middle = {1.0, 4000.0, 6500.0, 0.0};
    CHECK(app::place_of(w, 570.0).mid_closed == 0.0F);
    // Rain of a front: no towers, one deep sheet.
    w.low = {1.0, 2500.0, 5000.0, 0.0};
    const Place front = app::place_of(w, 570.0);
    CHECK(front.closed == 1.0F && front.deep > 2000.0F && front.heaps == 0.0F);
    const Place grey = app::place_of(w, 570.0);
    CHECK(grey.mid_closed == 1.0F && std::abs(grey.mid_base - 3430.0F) < 1.0F && grey.lid == 0.0F);
    w.high = {1.0, 8200.0, 9400.0, 0.0};
    CHECK(app::place_of(w, 570.0).lid > 3.0F);
    w.middle.cover = 0.0;
    CHECK(app::place_of(w, 570.0).lid == 0.0F && app::place_of(w, 570.0).mid_closed == 0.0F);
}

VIPER_TEST("weather sky: under a clear sky there is no cloud, nor does one begin at the ground") {
    // Smoke rises up to where clouds begin, and haze lies under that.
    const world::WeatherModel model{world::Climate::load(climates() / "nevada.csv"), 1};
    const double base = model.climate().elevation;
    int clear = 0;
    for (int hour = 0; hour < 24 * 60; ++hour) {
        const world::Weather w = model.at(36.2, -115.2, 9677.5 + hour / 24.0);
        const Place p = app::place_of(w, base);
        if (w.low.cover > 0.0 || w.middle.cover > 0.0) {
            continue;
        }
        ++clear;
        CHECK(!render::clouds::cloudy(render::clouds::kOfTheTheatre, {&p, 1}).has_value());
        CHECK(p.base >= 350.0F);
    }
    CHECK(clear > 200);
}

VIPER_TEST("weather sky: no cloud jumps up or down from one minute to the next") {
    for (const char* name : {"nevada.csv", "iceland.csv"}) {
        const world::WeatherModel model{world::Climate::load(climates() / name), 11};
        const world::Climate& c = model.climate();
        const auto base = static_cast<double>(app::sky_of(c).base);
        Place last;
        for (int minute = 0; minute < 60 * 24 * 14; ++minute) {
            const Place p =
                app::place_of(model.at(c.latitude, c.longitude, 9685.5 + minute / 1440.0), base);
            const auto still = [&](float Place::* of) {
                return std::abs(p.*of - last.*of) < 160.0F;
            };
            if (minute > 0 && std::min(p.heaps + p.closed + p.banks,
                                       last.heaps + last.closed + last.banks) > 0.05F) {
                CHECK(still(&Place::base));
            }
            if (std::min(p.mid_closed, last.mid_closed) > 0.35F) {
                CHECK(still(&Place::mid_base) && still(&Place::mid_deep));
            }
            last = p;
        }
    }
}

VIPER_TEST("weather sky: there are small towers in the view that CI draws of them") {
    // tests/render/ci.views, `weather`, with .github/workflows/ci.yml.
    const world::WeatherModel model{world::Climate::load(climates() / "nevada.csv"), 1};
    const auto days = sim::parse_utc_days("2026-07-16T15:00");
    CHECK(days.has_value());
    const Place p = app::place_of(model.at(36.12, -115.18, days.value_or(0.0)), 570.0);
    CHECK(p.mid_towers == 1.0F && p.mid_closed > 0.45F);
}

VIPER_TEST("weather sky: all clouds of a year fit under the top of the boxes") {
    for (const char* name : {"nevada.csv", "iceland.csv"}) {
        const world::WeatherModel model{world::Climate::load(climates() / name), 3};
        const world::Climate& c = model.climate();
        const double base = static_cast<double>(app::sky_of(c).base);
        for (int i = 0; i < 365 * 8; ++i) {
            const world::Weather w = model.at(c.latitude, c.longitude, 9496.5 + 0.125 * i);
            const Place p = app::place_of(w, base);
            constexpr float kTop = VIPER_BOX_CLOUDS_TOP_M;
            // The rest is how far shapes stand out, box_low_clouds and box_middle_clouds.
            CHECK(p.base + p.deep + 200.0F + VIPER_BOX_UNEVEN_UP <= kTop + 1.0F);
            CHECK(p.mid_base + p.mid_deep + 200.0F <= kTop + 1.0F);
            // There is room for cumulus, and one that pours is deep enough to be dark.
            CHECK(kTop - 280.0F - p.base >= 770.0F);
            CHECK(w.rain < 5.8 || w.low.heaped < 0.99 || p.deep > 1300.0F);
        }
    }
}

VIPER_TEST("weather sky: small towers half way up fit under the top of the boxes") {
    world::Weather w;
    w.middle = {0.4, 4000.0, 4900.0, 1.0};
    const Place towers = app::place_of(w, 570.0);
    CHECK(towers.mid_towers == 1.0F && std::abs(towers.mid_deep - 900.0F) < 1.0F);
    w.middle.top = 9000.0;
    const Place high = app::place_of(w, 570.0);
    CHECK(high.mid_base + high.mid_deep <= 4500.0F);
    // They let more light through than a sheet as deep.
    Place sheet = towers;
    sheet.mid_towers = 0.0F;
    const auto left = [](const Place& p) {
        return render::clouds::air_over(render::clouds::kAround, p, 0.8F, 1000.0F).left.under_high;
    };
    CHECK(left(towers) > left(sheet));
    // Beside them they do not turn into a sheet.
    std::vector<Place> map(static_cast<std::size_t>(render::clouds::kPlaces) *
                           render::clouds::kPlaces);
    map[100] = towers;
    CHECK(app::with_heights(map)[101].mid_towers == 1.0F);
    CHECK(app::with_heights(map)[103].mid_towers == 0.0F);
}

VIPER_TEST("weather sky: clouds do not sink to the ground at the edge of a field") {
    using render::clouds::kPlaces;
    // Cumulus on one side at 3,400 m, a closed deck on the other at 900, nothing between them.
    std::vector<Place> map(static_cast<std::size_t>(kPlaces) * kPlaces);
    for (std::size_t i = 0; i < map.size(); ++i) {
        const auto column = static_cast<int>(i) % kPlaces;
        const bool heaps = column < 20;
        const bool deck = column >= 40 && column < 50;
        map[i] = app::place_of(heaps  ? low_cloud(0.3, 1.0, 3400.0, 1500.0)
                               : deck ? low_cloud(1.0, 0.0, 900.0, 600.0)
                                      : world::Weather{},
                               0.0);
        CHECK(heaps || deck || (map[i].base < 100.0F && map[i].heaps == 0.0F));
    }
    const std::vector<Place> all = app::with_heights(map);
    const float wide = render::clouds::kPlacesWide;
    for (int k = 0; k < 1000; ++k) {
        const float x = wide * static_cast<float>(k) / 1000.0F;
        const Place p = render::clouds::place_at(all, x, 0.31F * wide);
        CHECK(p.heaps <= 0.0F || std::abs(p.base - 3400.0F) < 1.0F);
        CHECK(p.closed <= 0.0F || std::abs(p.base - 900.0F) < 1.0F);
    }
}

VIPER_TEST("weather sky: a place on the clouds' plane is found again") {
    for (const double latitude : {34.0, 36.2, 39.0}) {
        for (const double longitude : {-119.0, -115.0, -112.5}) {
            const auto at = render::clouds::plane_at(latitude, longitude);
            const auto again = render::clouds::degrees_at(at[0], at[1]);
            // Some 10 m.
            CHECK(std::abs(again[0] - latitude) < 1e-4 && std::abs(again[1] - longitude) < 1e-4);
        }
    }
}

VIPER_TEST("weather sky: the climate closest by, and a map that is the weather of its places") {
    const world::Climate home = app::climate_near(climates(), 36.24, -115.03);
    CHECK(std::abs(home.latitude - 36.0) < 1.0);
    CHECK(app::climate_near(climates(), 65.0, -20.0).latitude > 60.0);

    const world::WeatherModel model{home, 1};
    const render::clouds::Weather sky = app::sky_of(home);
    const double days = sim::days_since_j2000(2026, 2, 9, 21.0);
    const auto here = render::clouds::plane_at(36.24, -115.03);
    // The wind has carried the clouds a long way: the map says for them what the weather is where
    // they are now.
    const std::array<double, 2> drift{41000.0, -83000.0};
    const auto base = static_cast<double>(sky.base);
    const std::vector<Place> all =
        app::places_around(model, here[0] - drift[0], here[1] - drift[1], days, base, drift, {});
    CHECK(all.size() ==
          static_cast<std::size_t>(render::clouds::kPlaces) * render::clouds::kPlaces);
    for (const auto& way : {std::array{0.0, 0.0}, std::array{-120000.0, 40000.0}}) {
        const double x = here[0] + way[0];
        const double y = here[1] + way[1];
        const auto at = render::clouds::degrees_at(x, y);
        const Place is = app::place_of(model.at(at[0], at[1], days), base);
        const Place map = render::clouds::place_at(all, static_cast<float>(x - drift[0]),
                                                   static_cast<float>(y - drift[1]));
        CHECK(std::abs(is.closed - map.closed) < 0.08F);
        CHECK(std::abs(is.base - map.base) < 150.0F);
        CHECK(std::abs(is.lid - map.lid) < 1.0F);
    }
}
