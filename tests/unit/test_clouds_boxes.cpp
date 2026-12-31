// The boxes that hold the clouds around the aircraft (engine/render/shaders/clouds_boxes.h), as the
// shaders run them.
#include "test_harness.hpp"

#include <viper/render/clouds_weather.hpp>

#include <algorithm>
#include <array>
#include <clouds_boxes.h>
#include <cmath>
#include <initializer_list>
#include <vector>

using namespace viper::render;

VIPER_TEST("cloud boxes: one volume holds them all, one over the other") {
    int field = 0;
    int light = 0;
    for (int box = 0; box < VIPER_BOXES; ++box) {
        CHECK(gpu::box_first(box) == field);
        CHECK(gpu::box_light_first(box) == light);
        field += gpu::box_layers(box);
        light += gpu::box_light_layers(box);
        // A cell of the map of clear air is a whole number of layers high.
        CHECK(gpu::box_layers(box) % VIPER_BOX_CLEAR_LAYERS == 0);
    }
    CHECK(field == VIPER_BOX_LAYERS && light == VIPER_BOX_LIGHT_LAYERS);
    CHECK(gpu::box_wide(VIPER_BOXES - 1) == VIPER_AROUND_M);
    CHECK(VIPER_AROUND_M == VIPER_AROUND_SQUARES * VIPER_WEATHER_TILE_M);
}

VIPER_TEST("cloud boxes: far clouds look as fine as near ones, and nothing jumps") {
    const float farthest = VIPER_BOX_USED * VIPER_AROUND_M;
    int last = 0;
    float before = 0.0F;
    constexpr int kSteps = 8000;
    for (int i = 0; i < kSteps; ++i) {
        // From 100 m to the farthest, each step a thousandth farther.
        const float far =
            100.0F * std::pow(farthest / 100.0F, (static_cast<float>(i) + 0.5F) / kSteps);
        const int box = gpu::box_of(far);
        CHECK(box == last || box == last + 1);
        CHECK(far <= VIPER_BOX_USED * gpu::box_wide(box) * 1.0001F);
        // No voxel is wider than some 9 pixels of a headset (VIPER_SMALL_CLOUDS: coarser).
        CHECK(box == 0 || gpu::box_voxel(box) / far < 5.0e-3F * 1024.0F / VIPER_BOX_SIZE);
        const float next = gpu::box_next(box, far);
        CHECK(next == 0.0F || far >= gpu::box_alone(box) * 0.999F);
        // How coarse it is, with the next box in it.
        const float coarse = static_cast<float>(box) + next;
        CHECK(coarse >= before - 0.02F && coarse - before < 0.05F);
        before = coarse;
        last = box;
    }
    CHECK(last == VIPER_BOXES - 1);
}

VIPER_TEST("cloud boxes: before a front there is fair weather, a closed sheet, and rain") {
    clouds::Weather sky = clouds::kAround;
    sky.closing = 0.6F;
    const std::vector<clouds::Place> all = clouds::places(sky);
    const auto any = [&](auto&& of) { return std::any_of(all.begin(), all.end(), of); };
    CHECK(any([](const clouds::Place& p) { return p.closed < 0.1F && p.heaps > 0.1F; }));
    CHECK(any([](const clouds::Place& p) { return p.closed >= 1.0F && p.deep < 500.0F; }));
    CHECK(any([](const clouds::Place& p) { return p.deep > 2500.0F && p.sight < 10.0F; }));
    // From one place to the next, 10 km on, little changes, also where the map repeats.
    const float cell = clouds::kPlacesWide / static_cast<float>(clouds::kPlaces);
    for (int i = 0; i < clouds::kPlaces; ++i) {
        const float x = (static_cast<float>(i) + 0.5F) * cell;
        const clouds::Place a = clouds::place_at(all, x, 5000.0F);
        const clouds::Place b = clouds::place_at(all, x + cell, 5000.0F);
        CHECK(std::abs(a.closed - b.closed) < 0.2F && std::abs(a.base - b.base) < 300.0F);
    }
}

VIPER_TEST("cloud boxes: what has no room gets lower, but the higher one stays the higher") {
    for (const float room : {200.0F, 1000.0F, 3000.0F}) {
        CHECK(gpu::box_fitted(0.5F * room, room) == 0.5F * room);
        float last = 0.0F;
        for (int i = 1; i <= 100; ++i) {
            const float deep = 0.03F * static_cast<float>(i) * room;
            const float fits = gpu::box_fitted(deep, room);
            CHECK(fits > last && fits <= deep && fits < room);
            CHECK(fits - last <= 0.031F * room);
            last = fits;
        }
    }
}

VIPER_TEST("cloud boxes: the highest cumulus end under the top, wherever they begin") {
    for (const float base : {60.0F, 1500.0F, 3000.0F, 3800.0F, 4000.0F}) {
        for (const float tall : {200.0F, 900.0F, 2100.0F}) {
            const float fits = gpu::box_fitted_heap(tall, base);
            CHECK(fits > 0.0F && fits <= tall && base + fits + 280.0F <= VIPER_BOX_CLOUDS_TOP_M);
        }
    }
}

VIPER_TEST("cloud boxes: smoke ends under clouds, and goes on where there are hardly any") {
    clouds::Place place;
    place.base = 2000.0F;
    const auto ends = [&] { return clouds::smoke_ends(clouds::kAround, place); };
    CHECK(ends() > 15000.0F);
    float last = ends();
    for (int i = 1; i <= 100; ++i) {
        place.heaps = clouds::heaps_that_cover(0.002F * static_cast<float>(i));
        CHECK(ends() <= last && last - ends() < 1000.0F);
        last = ends();
    }
    CHECK(last < place.base - 200.0F);
    place.heaps = 0.0F;
    place.mid_closed = 0.8F;
    CHECK(ends() < place.mid_base && ends() > place.base);
}

VIPER_TEST("cloud boxes: where there may be cloud") {
    clouds::Place clear;
    clear.base = 3000.0F;
    clouds::Place heaps = clear;
    heaps.base = 1000.0F;
    heaps.heaps = 0.2F;
    const std::vector<clouds::Place> none{clear, clear};
    CHECK(!clouds::cloudy(clouds::kAround, none).has_value());
    // From where to where, or nowhere at all.
    const auto of = [](std::initializer_list<clouds::Place> places) {
        return clouds::cloudy(clouds::kAround, std::vector<clouds::Place>{places})
            .value_or(std::array{0.0F, 0.0F});
    };
    const std::array<float, 2> alone = of({heaps});
    CHECK(alone[0] < 1000.0F && alone[1] > 2000.0F && alone[1] < 3500.0F);
    // On the way to a clear place their base goes over to that of the other.
    const std::array<float, 2> both = of({clear, heaps});
    CHECK(both[0] == alone[0] && both[1] > 4000.0F);
    clouds::Place sheet = clear;
    sheet.closed = 0.6F;
    sheet.deep = 1500.0F;
    CHECK(of({sheet})[1] > 3000.0F + 1500.0F + 345.0F);
    // The tallest cumulus may stand on the way to a place with a higher base.
    clouds::Place low_base = heaps;
    low_base.tall = 1.6F;
    clouds::Place high_base = heaps;
    high_base.base = 1500.0F;
    high_base.tall = 0.15F;
    const float highest = of({low_base, high_base})[1];
    for (const float part : {0.0F, 0.25F, 0.5F, 0.6F, 0.75F, 1.0F}) {
        CHECK(of({clouds::between(low_base, high_base, part)})[1] <= highest + 1.0F);
    }
    // Middle cloud alone says nothing of the heights below it.
    clouds::Place middle = heaps;
    middle.heaps = 0.0F;
    middle.mid_closed = 0.5F;
    const std::array<float, 2> above = of({middle, middle});
    CHECK(above[0] == middle.mid_base - 250.0F);
    CHECK(above[1] >= middle.mid_base + middle.mid_deep + 200.0F);
}
