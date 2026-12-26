// The layered clouds (render/clouds.hpp, shaders/clouds_sheets.h), run on the CPU. The noise they
// read is that of test_clouds.cpp.
#include "test_harness.hpp"

#include <viper/render/clouds.hpp>
#include <viper/render/clouds_field.hpp>

#include <algorithm>
#include <array>
#include <clouds_sheets.h>
#include <cmath>
#include <cstddef>

namespace {

using namespace viper::render::clouds;
namespace gpu = viper::render::gpu;

constexpr float kPlanetM = 6360000.0F;

gpu::vec3 slope(float climb) {
    return {std::sqrt(1.0F - climb * climb), 0.0F, climb};
}

gpu::CloudRay ray_from(float x, float y, float height, float climb) {
    const gpu::vec3 d = slope(climb);
    return {{x, y, height}, {0.0F, 0.0F}, {d.x, d.y}, d.z, kPlanetM + height, 1.0e-3F};
}

gpu::SheetLight white_sun(float height, float towards) {
    const gpu::vec3 none{0.0F, 0.0F, 0.0F};
    return {{1.0F, 1.0F, 1.0F}, none, none, slope(height), height, towards};
}

}  // namespace

VIPER_TEST("cloud sheets: names and amounts are read, and wrong ones change nothing") {
    SheetAmounts amounts{};
    CHECK(!any_sheet(amounts) && sheets_text(amounts).empty());
    CHECK(parse_sheets("cirrus=0.5,stratus=1", amounts));
    CHECK(amounts[static_cast<std::size_t>(Sheet::Cirrus)] == 0.5);
    CHECK(amounts[static_cast<std::size_t>(Sheet::Stratus)] == 1.0);
    CHECK(any_sheet(amounts));
    const SheetAmounts before = amounts;
    for (const char* wrong : {"cirrus", "cirrus=", "cirrus=1.1", "cirrus=-0.1", "cirrus=nan",
                              "nimbus=0.5", "stratus=0,cirrus=x"}) {
        CHECK(!parse_sheets(wrong, amounts));
        CHECK(amounts == before);
    }
    for (std::size_t i = 0; i < kSheets; ++i) {
        const auto s = static_cast<Sheet>(i);
        CHECK(parse_sheet(sheet_name(s)) == s);
    }
}

VIPER_TEST("cloud sheets: no layer reaches into the next, the cumulus of any field among them") {
    static_assert(kSheets == VIPER_CLOUDS_SHEETS);
    constexpr auto kLow = static_cast<std::size_t>(gpu::SHEETS_BELOW_CUMULUS);
    const auto top = [](std::size_t i) { return gpu::SHEET_BASE_M[i] + gpu::SHEET_THICK_M[i]; };
    for (const FieldStyle* style : {&kSmallCumulus, &kTowers}) {
        CHECK(top(kLow - 1) <= style->base - gpu::CLOUD_BELOW_M);
        CHECK(style->base + style->thickness + gpu::CLOUD_ABOVE_M <= gpu::SHEET_BASE_M[kLow]);
    }
    CHECK(top(0) <= gpu::SHEET_BASE_M[1]);
    for (std::size_t i = kLow; i + 1 < kSheets; ++i) {
        // Drawn one after the other: a ray must be out of one before it is in the next.
        CHECK(top(i) <= gpu::SHEET_BASE_M[i + 1]);
    }
}

VIPER_TEST("cloud sheets: they join up where the field repeats") {
    for (int kind = 0; kind < VIPER_CLOUDS_SHEETS; ++kind) {
        for (int i = 0; i < 200; ++i) {
            const auto n = static_cast<float>(i);
            const gpu::vec3 at{std::fmod(n * 7919.3F, 40000.0F), std::fmod(n * 1237.1F, 40000.0F),
                               gpu::SHEET_BASE_M[kind] + 0.5F * gpu::SHEET_THICK_M[kind]};
            const auto density = [&](float dx, float dy) {
                const gpu::vec3 p{at.x + dx, at.y + dy, at.z};
                const float patches = gpu::sheet_patches(kind, p, 60.0F);
                return gpu::sheet_density(kind, p, 0.5F, patches, 0.6F, 60.0F, 60.0F).x;
            };
            const float here = density(0.0F, 0.0F);
            CHECK(std::abs(density(VIPER_CLOUDS_MAP_M, 0.0F) - here) < 0.03F);
            CHECK(std::abs(density(0.0F, -VIPER_CLOUDS_MAP_M) - here) < 0.03F);
        }
    }
}

VIPER_TEST("cloud sheets: more of a kind covers more of the sky, none at all is clear") {
    for (int kind = 0; kind < VIPER_CLOUDS_SHEETS; ++kind) {
        double last = -1.0;
        for (const float amount : {0.0F, 0.02F, 0.25F, 0.5F, 1.0F}) {
            double hidden = 0.0;
            constexpr int kRays = 400;
            for (int i = 0; i < kRays; ++i) {
                const auto n = static_cast<float>(i);
                const float thick = gpu::SHEET_THICK_M[kind];
                const gpu::CloudRay up =
                    ray_from(std::fmod(n * 7919.3F, 81920.0F), std::fmod(n * 1237.1F, 81920.0F),
                             gpu::SHEET_BASE_M[kind] - 2000.0F, 1.0F);
                const gpu::SheetMarch seen = gpu::march_sheet(kind, up, white_sun(0.7F, 0.0F),
                                                              amount, 2000.0F, 2000.0F + thick);
                CHECK(seen.transmittance >= 0.0F && seen.transmittance <= 1.0F);
                CHECK(seen.light.x >= 0.0F && std::isfinite(seen.light.x));
                hidden += static_cast<double>(1.0F - seen.transmittance) / kRays;
            }
            CHECK(hidden > last);
            CHECK(amount > 0.0F || hidden <= 0.0);
            CHECK(amount > 0.02F || hidden < 0.05);
            last = hidden;
        }
        CHECK(last > (gpu::sheet_is_flat(kind) ? 0.1 : 0.4));
    }
}

VIPER_TEST("cloud sheets: a thick one is thin where one enters and leaves it") {
    for (const int kind : {gpu::SHEET_STRATUS, gpu::SHEET_STRATOCUMULUS, gpu::SHEET_ALTOCUMULUS,
                           gpu::SHEET_ALTOSTRATUS}) {
        for (int i = 0; i < 300; ++i) {
            const auto n = static_cast<float>(i);
            const gpu::vec3 at{n * 263.0F, n * 91.0F, gpu::SHEET_BASE_M[kind]};
            const float patches = gpu::sheet_patches(kind, at, 5.0F);
            // 1 m inside either face: next to nothing against the middle.
            const float edge = 1.0F / gpu::SHEET_THICK_M[kind];
            for (const float up : {edge, 1.0F - edge}) {
                CHECK(gpu::sheet_density(kind, at, up, patches, 1.0F, 5.0F, 5.0F).x < 0.75F);
            }
            CHECK(gpu::sheet_density(kind, at, 1.0F, patches, 1.0F, 5.0F, 5.0F).x <= 0.0F);
        }
    }
}

VIPER_TEST("cloud sheets: a deck sends back and lets through no more light than falls on it") {
    for (int kind = 0; kind < VIPER_CLOUDS_SHEETS; ++kind) {
        for (const float sun : {0.3F, 0.6F, 1.0F}) {
            for (const float depth : {0.3F, 2.0F, 10.0F, 25.0F}) {
                // Seen from straight above and below, away from the sun; the same in every
                // direction.
                double out = 0.0;
                constexpr int kLooks = 200;
                double from_top = 1.0;
                double from_base = 1.0;
                for (int i = 0; i < kLooks; ++i) {
                    const float share = (static_cast<float>(i) + 0.5F) / kLooks;
                    const auto light = [&](float gone) {
                        return static_cast<double>(
                            gpu::sheet_lit(kind, depth * gone, depth, 1.0F, white_sun(sun, -0.5F))
                                .x);
                    };
                    const double part = 1.0 - std::exp(-static_cast<double>(depth) / kLooks);
                    out += 3.14159 * (light(share) * from_top + light(1.0F - share) * from_base) *
                           part;
                    from_top *= 1.0 - part;
                    from_base *= 1.0 - part;
                }
                CHECK(out < 1.15 * static_cast<double>(sun));
                CHECK(depth < 10.0F || out > 0.7 * static_cast<double>(sun));
            }
        }
    }
}

VIPER_TEST("cloud sheets: one number leads the low clouds from clear to overcast") {
    CHECK(low_clouds(0.0).coverage == 0.0 && low_clouds(0.0).stratocumulus == 0.0);
    CHECK(low_clouds(1.0).stratocumulus == 1.0);
    LowClouds last = low_clouds(0.0);
    for (int i = 1; i <= 100; ++i) {
        const double cover = 0.01 * i;
        const LowClouds low = low_clouds(cover);
        CHECK(low.coverage >= last.coverage && low.stratocumulus >= last.stratocumulus);
        CHECK(low.coverage + low.stratocumulus > last.coverage + last.stratocumulus);
        CHECK(std::abs(cover_of(low) - cover) < 1e-9);
        last = low;
    }
}
