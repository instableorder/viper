// The air the weather's clouds come from (clouds_weather.hpp). The eddies are laid on the GPU.
#include "test_harness.hpp"

#include <viper/render/clouds_weather.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <shared.h>
#include <vector>

using namespace viper::render;
using namespace viper::render::clouds;

VIPER_TEST("cloud weather: a name, and numbers to change") {
    const auto changed = parse_weather("around,closing=0.25,seed=7");
    CHECK(changed.has_value() && changed->closing == 0.25F && changed->seed == 7);
    CHECK(changed.has_value() && changed->depth == kAround.depth && changed->name == "around");
    const auto first = parse_weather("cirrus=0");
    CHECK(first.has_value() && first->cirrus == 0.0F && first->name == kOfTheTheatre.name);
    for (const char* wrong : {"tornado", "around,weather", "closing=0.5,around", "closing=1.1",
                              "closing=", "size=10", "seed=1.5", "seed=-1", "colour=1", "reach=900",
                              "sight=0.5", "rolls=700", "roll-long=0"}) {
        CHECK(!parse_weather(wrong).has_value());
    }
}

VIPER_TEST("cloud weather: its text gives the same sky back") {
    for (const Weather* w : kWeathers) {
        CHECK(weather_text(*w) == w->name && parse_weather(w->name) == *w);
    }
    const auto changed = parse_weather("around,closing=0.1,seed=70000,sight=0");
    CHECK(changed.has_value());
    if (changed) {
        CHECK(weather_text(*changed) == "around,sight=0,seed=70000,closing=0.1");
        CHECK(parse_weather(weather_text(*changed)) == changed);
    }
}

VIPER_TEST("cloud weather: eddies get smaller by half, rounder and weaker, down to the grid") {
    const std::vector<Eddies> sizes = eddy_sizes();
    CHECK(sizes.size() > 5);
    for (std::size_t i = 0; i < sizes.size(); ++i) {
        const Eddies& e = sizes[i];
        // Two cells to an eddy, and the whole square covered.
        const float cell_m = VIPER_WEATHER_TILE_M / static_cast<float>(e.across);
        CHECK(std::abs(2.0F * cell_m - e.wide) < 1e-3F * e.wide);
        CHECK(e.drawn >= 1.0F && e.drawn <= 4.8F);
        CHECK(e.tall >= e.flat);
        CHECK(e.layers >= 2);
        if (i + 1 < sizes.size()) {
            const Eddies& next = sizes[i + 1];
            CHECK(next.wide == 0.5F * e.wide);
            CHECK(e.wide > 10000.0F || next.strength < e.strength);
            CHECK(next.wide / next.flat <= e.wide / e.flat);
        }
    }
    CHECK(sizes.front().wide > 10.0F * sizes.front().flat);
    // Large ones make the banks themselves; where the air lies still small ones are held down.
    CHECK(sizes.front().still == 1.0F && sizes.back().still < 0.5F);
    CHECK(sizes.back().across == VIPER_STIRRED_SIZE && sizes.back().along <= VIPER_STIRRED_SIZE);
    CHECK(sizes.back().low < VIPER_STIRRED_LOW_M && sizes.back().high > VIPER_STIRRED_HIGH_M);
}

VIPER_TEST("cloud weather: air at rest is all but cloud at the base and nowhere more") {
    const StillAir base = still_air(0.0F);
    CHECK(std::abs(base.water - base.holds) < 1e-3F);
    for (int i = 0; i < 92; ++i) {
        const StillAir air = still_air(50.0F * static_cast<float>(i) - VIPER_WEATHER_AIR_LOW_M);
        CHECK(air.water > 0.0F && air.water <= air.holds + 1e-3F);
    }
}

VIPER_TEST("cloud weather: eddies are strongest where water changes most with height") {
    const Eddies eddies = eddy_sizes()[3];
    const std::vector<float4> air = eddy_air(eddies);
    CHECK(air.size() == static_cast<std::size_t>(eddies.layers));
    const auto at = [&](float up) {
        return air[static_cast<std::size_t>((up - eddies.low) / eddies.layer_m())].x;
    };
    CHECK(at(VIPER_STIRRED_DEEP_M) > at(0.0F) && at(0.0F) > at(-800.0F));
    CHECK(std::all_of(air.begin(), air.end(), [](const float4& a) { return a.x >= 0.0F; }));
}

VIPER_TEST("cloud weather: an eddy takes from its rim what it gives its middle") {
    constexpr float kPi = std::numbers::pi_v<float>;
    for (const float layers : {2.0F, 3.7F, 6.4F}) {
        constexpr float kLayerM = 25.0F;
        const float high = layers * kLayerM;
        const float middle = eddy_middle(kLayerM, high);
        const int reach = static_cast<int>(std::ceil(high / kLayerM));
        float sum = 0.0F;
        float most = 0.0F;
        for (int k = -reach; k <= reach; ++k) {
            for (int j = -2; j <= 2; ++j) {
                for (int i = -2; i <= 2; ++i) {
                    const float up = kPi * static_cast<float>(k) * kLayerM / high;
                    const float s = up * up + 0.25F * kPi * kPi * static_cast<float>(i * i + j * j);
                    const float change = (middle - s) * std::exp(-0.5F * s);
                    sum += change;
                    most = std::max(most, change);
                }
            }
        }
        CHECK(most > 2.0F);
        CHECK(std::abs(sum) < 1e-3F * most);
    }
}

VIPER_TEST("cloud weather: as dry as it takes for the share of columns asked for") {
    std::vector<float> wettest(1000);
    for (std::size_t i = 0; i < wettest.size(); ++i) {
        wettest[i] = std::sin(static_cast<float>(i) * 12.9898F) * 3.0F;
    }
    for (const float share : {0.1F, 0.35F, 0.8F}) {
        const float dry = dryness(wettest, share);
        const auto cloudy =
            std::count_if(wettest.begin(), wettest.end(), [&](float w) { return w > dry; });
        CHECK(std::abs(static_cast<float>(cloudy) / 1000.0F - share) < 0.005F);
    }
}

VIPER_TEST("cloud weather: veils are there if asked for, one above the other") {
    const auto all = veils(kAround);
    CHECK(all[VIPER_VEIL_CIRRUS].cover == kAround.cirrus);
    CHECK(all[VIPER_VEIL_CIRROSTRATUS].cover == kAround.cirrostratus);
    CHECK(all[VIPER_VEIL_CIRROCUMULUS].cover == kAround.cirrocumulus);
    CHECK(all[VIPER_VEIL_CIRRUS].height > all[VIPER_VEIL_CIRROSTRATUS].height);
    CHECK(all[VIPER_VEIL_CIRROSTRATUS].height > all[VIPER_VEIL_CIRROCUMULUS].height);
}

VIPER_TEST("cloud weather: a sky that closes does so from one side, and nowhere at once") {
    const auto share_closed = [](const std::vector<Place>& all) {
        return static_cast<double>(std::count_if(all.begin(), all.end(),
                                                 [](const Place& p) { return p.closed > 0.8F; })) /
               static_cast<double>(all.size());
    };
    Weather w = kAround;
    double last = -1.0;
    for (const float closing : {0.0F, 0.3F, 0.5F, 0.7F, 1.0F}) {
        w.closing = closing;
        const std::vector<Place> all = places(w);
        CHECK(all.size() == static_cast<std::size_t>(kPlaces) * kPlaces);
        const double closed = share_closed(all);
        CHECK(closed >= last);
        last = closed;
        for (std::size_t i = 0; i < all.size(); ++i) {
            const Place& p = all[i];
            CHECK(p.heaps >= 0.0F && p.heaps <= 1.0F && p.closed >= 0.0F && p.closed <= 1.0F);
            // Under a closed sheet stand no cumulus of their own.
            CHECK(p.closed < 0.9F || p.heaps < 0.02F);
            // The next place, 10 km on and also where the map repeats, is much the same.
            const std::size_t row = i / kPlaces;
            const Place& next = all[row * kPlaces + (i + 1) % kPlaces];
            CHECK(std::abs(p.closed - next.closed) < 0.2F && std::abs(p.base - next.base) < 300.0F);
        }
    }
    w.closing = 0.0F;
    CHECK(share_closed(places(w)) < 0.01);
    w.closing = 1.0F;
    CHECK(share_closed(places(w)) > 0.99);
}

VIPER_TEST("cloud weather: cumulus shade the air by what they cover") {
    for (const float share : {0.0F, 0.05F, 0.2F, 0.39F}) {
        CHECK(std::abs(covered_by_heaps(heaps_that_cover(share)) - share) < 1e-4F);
        CHECK(std::abs(covered_by_sheet(sheet_that_covers(share)) - share) < 1e-4F);
    }
    Place field;
    field.heaps = heaps_that_cover(0.15F);
    const float left = air_over(kAround, field, 0.8F, 3000.0F).left.under_low;
    CHECK(left > 0.8F && left < 0.95F);
}

VIPER_TEST("cloud weather: the light on the air is that of the clouds over a place") {
    Weather w = kAround;
    w.closing = 0.5F;
    const std::vector<Place> all = places(w);
    const auto [open, closed] = std::minmax_element(
        all.begin(), all.end(), [](const Place& a, const Place& b) { return a.closed < b.closed; });
    constexpr float kLow = 300.0F;
    const AirOver under_open = air_over(w, *open, 0.7F, kLow);
    const AirOver under_closed = air_over(w, *closed, 0.7F, kLow);
    CHECK(under_open.left.under_low > under_closed.left.under_low + 0.15F);
    // It is hazier there, and all of that is gone for an eye over the deck.
    CHECK(under_closed.air.mist.x > 2.0F * under_open.air.mist.x);
    CHECK(under_closed.air.shade.x > 0.5F);
    const AirOver over_closed = air_over(w, *closed, 0.7F, 9000.0F);
    CHECK(over_closed.air.mist.x == 0.0F && over_closed.air.shade.x == 0.0F);
    // On the way from one to the other nothing jumps.
    const float cell = kPlacesWide / static_cast<float>(kPlaces);
    float last = -1.0F;
    for (int i = 0; i <= 20 * kPlaces; ++i) {
        const float x = 0.05F * cell * static_cast<float>(i) - 7000.0F;
        const float left = air_over(w, place_at(all, x, 12000.0F), 0.7F, kLow).left.under_low;
        CHECK(last < 0.0F || std::abs(left - last) < 0.05F);
        last = left;
    }
    // It repeats with the field.
    const Place here = place_at(all, 1234.0F, 777.0F);
    const Place there = place_at(all, 1234.0F - 2.0F * kPlacesWide, 777.0F + kPlacesWide);
    CHECK(std::abs(here.closed - there.closed) < 1e-3F && std::abs(here.base - there.base) < 1.0F);
}
