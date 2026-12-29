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
    const auto broken = parse_weather("broken");
    CHECK(broken.has_value() && broken->cover == kBroken.cover);
    const auto changed = parse_weather("banks,cover=0.25,seed=7");
    CHECK(changed.has_value() && changed->cover == 0.25F && changed->seed == 7);
    CHECK(changed.has_value() && changed->depth == kBanks.depth);
    const auto first = parse_weather("growth=0");
    CHECK(first.has_value() && first->growth == 0.0F && first->name == kScattered.name);
    for (const char* wrong :
         {"tornado",   "broken,banks", "cover=0.5,broken", "cover=1.1", "cover=",     "size=10",
          "seed=1.5",  "seed=-1",      "levels=5",         "colour=1",  "wisps=2",    "glows=2",
          "upper=4",   "reach=900",    "sight=0.5",        "coarse=0",  "coarse=1.5", "soft=-1",
          "rolls=700", "roll-long=0",  "bank-folds=0.9"}) {
        CHECK(!parse_weather(wrong).has_value());
    }
}

VIPER_TEST("cloud weather: its text gives the same sky back") {
    for (const Weather* w : kWeathers) {
        CHECK(weather_text(*w) == w->name);
    }
    const auto changed = parse_weather("mackerel,cover=0.1,seed=70000,sight=0,upper=2");
    CHECK(changed.has_value());
    if (changed) {
        CHECK(weather_text(*changed) == "mackerel,cover=0.1,upper=2,sight=0,seed=70000");
        CHECK(parse_weather(weather_text(*changed)) == changed);
    }
}

VIPER_TEST(
    "cloud weather: eddies get smaller by half, rounder and weaker, down to the field's cells") {
    for (const Weather* named : kWeathers) {
        const Weather& w = *named;
        const std::vector<Eddies> sizes = eddy_sizes(w);
        CHECK(sizes.size() > 5);
        for (std::size_t i = 0; i < sizes.size(); ++i) {
            const Eddies& e = sizes[i];
            // Two cells to an eddy, and the whole square covered.
            const float cell_m = VIPER_WEATHER_TILE_M / static_cast<float>(e.across);
            CHECK(std::abs(2.0F * cell_m - e.wide) < 1e-3F * e.wide);
            CHECK(e.drawn >= 1.0F && e.drawn <= 1.2F * w.stretch);
            CHECK(e.tall >= e.flat);
            CHECK(e.layers >= 2);
            if (i + 1 < sizes.size()) {
                const Eddies& next = sizes[i + 1];
                CHECK(next.wide == 0.5F * e.wide);
                CHECK(w.cells > 0.0F || e.wide > w.size || next.strength[0] < e.strength[0]);
                CHECK(next.wide / next.flat <= e.wide / e.flat);
            }
        }
        CHECK(sizes.front().wide > 10.0F * sizes.front().flat);
        const Eddies& last = sizes.back();
        CHECK(last.across == air_box(w).across && last.along == last.across);
        CHECK(last.layers == air_box(w).layers + 2 * VIPER_WEATHER_MARGIN);
        CHECK(last.low < -VIPER_WEATHER_FIELD_FLOOR_M);
    }
}

VIPER_TEST("cloud weather: small eddies are weaker in calm weather and where the air lies still") {
    Weather calm = kScattered;
    Weather torn = kScattered;
    calm.broken = 0.0F;
    torn.broken = 1.0F;
    CHECK(eddy_sizes(calm).back().strength[0] < 0.5F * eddy_sizes(torn).back().strength[0]);
    CHECK(eddy_sizes(calm).back().still[0] < 0.5F * eddy_sizes(torn).back().still[0]);
    // Large ones make the banks themselves.
    CHECK(eddy_sizes(calm).front().still[0] == 1.0F);
}

VIPER_TEST("cloud weather: low air at rest is all but cloud at the base and nowhere more") {
    for (const Weather* named : kWeathers) {
        const Weather& w = *named;
        if (w.heap > 0.0F || w.crowded) {
            continue;  // these are shapes
        }
        const StillAir base = still_air(w, 0.0F);
        CHECK(std::abs(base.water - base.holds) < 1e-3F);
        const int steps = static_cast<int>((w.depth + VIPER_WEATHER_AIR_LOW_M) / 50.0F);
        for (int i = 0; i <= steps; ++i) {
            const StillAir air =
                still_air(w, 50.0F * static_cast<float>(i) - VIPER_WEATHER_AIR_LOW_M);
            CHECK(air.water > 0.0F && air.water <= air.holds + 1e-3F);
        }
    }
}

VIPER_TEST("cloud weather: eddies are strongest where water changes most with height") {
    const std::vector<Eddies> sizes = eddy_sizes(kBroken);
    const std::vector<float4> air = eddy_air(kBroken, sizes[3]);
    CHECK(air.size() == static_cast<std::size_t>(sizes[3].layers));
    const auto at = [&](float up) {
        const float layer = (up - sizes[3].low) / sizes[3].layer_m();
        return air[static_cast<std::size_t>(layer)].x;
    };
    CHECK(at(kBroken.depth) > at(0.5F * kBroken.depth));
    CHECK(at(0.5F * kBroken.depth) > at(-VIPER_WEATHER_AIR_LOW_M + 50.0F));
    CHECK(std::all_of(air.begin(), air.end(), [](const float4& a) { return a.x >= 0.0F; }));
}

VIPER_TEST(
    "cloud weather: eddies shape cumulus at every height alike and make no cloud themselves") {
    for (const Weather* w : {&kScattered, &kCongestus, &kStreets, &kStorm, &kCongestusOvercast}) {
        const std::vector<Eddies> sizes = eddy_sizes(*w);
        const std::vector<float4> air = eddy_air(*w, sizes[4]);
        CHECK(air.front().x > 0.0F);
        CHECK(std::all_of(air.begin(), air.end(), [&](const float4& a) {
            return std::abs(a.x - air.front().x) < 0.01F * air.front().x && a.y < a.z - 1.0F;
        }));
    }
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

VIPER_TEST("cloud weather: every sky has a name of its own that gives it back") {
    for (const Weather* w : kWeathers) {
        const auto found = parse_weather(w->name);
        CHECK(found.has_value() && found->name == w->name && found->base == w->base);
        CHECK(std::count_if(kWeathers.begin(), kWeathers.end(),
                            [&](const Weather* other) { return other->name == w->name; }) == 1);
    }
}

VIPER_TEST("cloud weather: all of a sky fits into the space it is stored in") {
    for (const Weather* w : kWeathers) {
        const AirBox box = air_box(*w);
        const bool storeys = w->high > 0.0F && w->banks > 0.0F;
        const float top = box.high - VIPER_WEATHER_FIELD_FLOOR_M;
        CHECK(box.gap >= 0.0F);
        if (w->storms > 0) {
            CHECK(w->storm_top < top);
        }
        if (storeys) {
            // The clear air that is left out lies between the two.
            CHECK(box.split > w->depth && box.split + w->bank_depth < top);
            CHECK(w->base + box.split + box.gap < w->high);
        } else {
            CHECK(w->depth < top);
        }
        // The smallest eddies are two voxels wide.
        const float smallest = eddy_sizes(*w).back().wide;
        CHECK(std::abs(smallest - 2.0F * box.voxel_m()) < 0.01F * smallest);
    }
}

VIPER_TEST("cloud weather: less light is left on the air the more cloud there is over it") {
    Weather w = kScattered;
    float last = 1.0F;
    for (const float cover : {0.0F, 0.3F, 0.7F, 1.0F}) {
        w.cover = cover;
        const float left = light_left(w, 0.5F).under_low;
        CHECK(left > 0.0F && left <= last);
        last = left;
    }
    CHECK(light_left(kScattered, 0.5F).under_high == 1.0F);
    CHECK(light_left(kDecks, 0.5F).under_high < 0.6F);
    // More comes through a sheet with thin places.
    Weather even = kDecks;
    even.bank_folds = 0.0F;
    CHECK(light_left(even, 0.5F).under_high < light_left(kDecks, 0.5F).under_high);
}

VIPER_TEST(
    "cloud weather: between two closed decks light goes to and fro, but never adds up to more") {
    for (const Weather* w : kWeathers) {
        const LightLeft left = light_left(*w, 0.5F);
        const bool two = w->high > 0.0F && w->banks >= 1.0F && w->cover >= 1.0F;
        CHECK(two ? left.again > 1.2F : left.again == 1.0F);
        CHECK(left.under_high * left.again <= 1.0F);
    }
    CHECK(light_left(kDecks, 0.5F).again > 1.2F);
}

VIPER_TEST("cloud weather: under a closed upper storey no sky is seen above") {
    for (const Weather* w : {&kDecks, &kFrontNear}) {
        const float lid = lid_over(*w);
        CHECK(w->base + lid > w->high && w->base + lid < w->high + w->bank_depth);
    }
    for (const Weather* w : {&kOvercast, &kBroken, &kMackerel}) {
        CHECK(lid_over(*w) == 0.0F);
    }
}

VIPER_TEST("cloud weather: the upper storey's base is where it was asked for") {
    for (const Weather* w : kWeathers) {
        if (w->high <= 0.0F || w->banks <= 0.0F) {
            CHECK(w->upper == Upper::Sheets);
            continue;
        }
        CHECK(std::abs(w->base + upper_base(*w) + air_box(*w).gap - w->high) < 1.0F);
    }
    CHECK(kMackerel.upper == Upper::Heads);
    CHECK(kTurrets.upper == Upper::Turrets);
    CHECK(kWaves.upper == Upper::Lenses);
}

VIPER_TEST("cloud weather: mist lies under the clouds and gets thinner in them") {
    for (const Weather* w : kWeathers) {
        const LightLeft left = light_left(*w, 0.5F);
        const Air air = air_around(*w, left, w->base - 200.0F);
        if (w->sight <= 0.0F) {
            CHECK(air.mist.x == 0.0F);
            continue;
        }
        // Of something dark 2 % of the contrast is left at that distance.
        // Together with what clear air takes, 0.018 of it over a km.
        CHECK(std::abs(std::exp(-(air.mist.x + 0.018F) * w->sight) - 0.02F) < 0.0005F);
        // In a closed field of congestus it fills the valleys.
        CHECK((1000.0F * air.mist.y > w->base) == field_with_valleys(*w));
        CHECK(1000.0F * air.mist.z > w->base);
        CHECK(air.shade.x > 0.0F || w->cover == 0.0F);
        CHECK(air.shade.y < air.shade.z);
    }
}

VIPER_TEST("cloud weather: over closed cloud nothing is seen of the air under it") {
    const LightLeft left = light_left(kOvercast, 0.5F);
    const float top = kOvercast.base + kOvercast.depth;
    const Air under = air_around(kOvercast, left, kOvercast.base - 300.0F);
    const Air over = air_around(kOvercast, left, top + 300.0F);
    CHECK(under.mist.x > 0.0F && under.shade.x > 0.5F);
    CHECK(over.mist.x == 0.0F && over.shade.x == 0.0F);
    // The base hides the air over it from an eye below, and from no other.
    CHECK(under.mist.w == 2.0F && over.mist.w == 1.0F);
    CHECK(air_around(kBroken, left, 500.0F).mist.w == 1.0F);
    // Between two decks the upper one still takes its light away.
    const LightLeft both = light_left(kDecks, 0.5F);
    const Air between = air_around(kDecks, both, kDecks.base + kDecks.depth + 800.0F);
    CHECK(between.shade.x == 0.0F && between.shade.w > 0.4F);
    // Through gaps it is seen from any height.
    const LightLeft gaps = light_left(kScattered, 0.5F);
    CHECK(air_around(kScattered, gaps, 500.0F).mist == air_around(kScattered, gaps, 9000.0F).mist);
}

VIPER_TEST("cloud weather: veils are there if asked for, one above the other") {
    for (const Weather* w : kWeathers) {
        const auto all = veils(*w);
        CHECK(all[VIPER_VEIL_CIRRUS].cover == w->cirrus);
        CHECK(all[VIPER_VEIL_CIRROSTRATUS].cover == w->cirrostratus);
        CHECK(all[VIPER_VEIL_CIRROCUMULUS].cover == w->cirrocumulus);
    }
    const auto all = veils(kOvercast);
    CHECK(all[VIPER_VEIL_CIRRUS].height > all[VIPER_VEIL_CIRROSTRATUS].height);
    CHECK(all[VIPER_VEIL_CIRROSTRATUS].height > all[VIPER_VEIL_CIRROCUMULUS].height);
}

VIPER_TEST("cloud weather: a sky that closes does so from one side, and nowhere at once") {
    CHECK(kScattered.closing < 0.0F && kChanging.closing >= 0.0F);
    const auto share_closed = [](const std::vector<Place>& all) {
        return static_cast<double>(std::count_if(all.begin(), all.end(),
                                                 [](const Place& p) { return p.closed > 0.8F; })) /
               static_cast<double>(all.size());
    };
    Weather w = kChanging;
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
            // The next place, also where the square begins again, is much the same.
            const std::size_t row = i / kPlaces;
            const Place& next = all[row * kPlaces + (i + 1) % kPlaces];
            CHECK(std::abs(p.closed - next.closed) < 0.08F && std::abs(p.base - next.base) < 70.0F);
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
    Weather w = kChanging;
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
    const float cell = VIPER_WEATHER_TILE_M / static_cast<float>(kPlaces);
    float last = -1.0F;
    for (int i = 0; i <= 4 * kPlaces; ++i) {
        const float x = 0.25F * cell * static_cast<float>(i) - 7000.0F;
        const float left = air_over(w, place_at(all, VIPER_WEATHER_TILE_M, x, 12000.0F), 0.7F, kLow)
                               .left.under_low;
        CHECK(last < 0.0F || std::abs(left - last) < 0.05F);
        last = left;
    }
    // It repeats with the field.
    const Place here = place_at(all, VIPER_WEATHER_TILE_M, 1234.0F, 777.0F);
    const Place there = place_at(all, VIPER_WEATHER_TILE_M, 1234.0F - 2.0F * VIPER_WEATHER_TILE_M,
                                 777.0F + VIPER_WEATHER_TILE_M);
    CHECK(std::abs(here.closed - there.closed) < 1e-3F && std::abs(here.base - there.base) < 1.0F);
}

VIPER_TEST("cloud weather: a deck turns over at the width of its cells, and only there more") {
    Weather cells = kOvercast;
    cells.cells = 0.9F;
    Weather plain = kOvercast;
    plain.cells = 0.0F;
    const std::vector<Eddies> turned = eddy_sizes(cells);
    const std::vector<Eddies> without = eddy_sizes(plain);
    CHECK(turned.size() == without.size());
    float most = 0.0F;
    float at = 0.0F;
    for (std::size_t i = 0; i < turned.size(); ++i) {
        const float more = turned[i].strength[0] / without[i].strength[0];
        if (more > most) {
            most = more;
            at = turned[i].wide;
        }
    }
    CHECK(most > 1.5F);
    CHECK(at > 0.4F * kOvercast.cell && at < 2.0F * kOvercast.cell);
    // The largest masses do not get any.
    CHECK(turned.front().strength[0] <= without.front().strength[0]);
}

VIPER_TEST(
    "cloud weather: the upper storey ends over its cloud, and air there makes none by itself") {
    for (const Weather* w : kWeathers) {
        const AirBox box = air_box(*w);
        if (w->high <= 0.0F || w->banks <= 0.0F) {
            continue;
        }
        CHECK(box.ends > box.split + w->bank_depth);
        const int steps = static_cast<int>((box.high - box.ends - 600.0F) / 100.0F);
        for (int i = 0; i <= steps; ++i) {
            const StillAir air = still_air(*w, box.ends + 600.0F + 100.0F * static_cast<float>(i));
            CHECK(air.water < air.holds - 1.0F);
        }
    }
}
