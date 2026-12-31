// The boxes that hold the clouds around the aircraft (engine/render/shaders/clouds_boxes.h), as the
// shaders run them.
#include "test_harness.hpp"

#include <viper/render/clouds_weather.hpp>

#include <algorithm>
#include <clouds_boxes.h>
#include <cmath>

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
