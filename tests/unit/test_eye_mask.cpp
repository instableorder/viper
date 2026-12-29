// The hidden-area mask's pure parts: the projection the vertex shader uses and
// the share of an eye's image the triangles hide. No GPU.
#include "test_harness.hpp"

#include <viper/render/edge_rate.hpp>
#include <viper/render/eye_mask.hpp>

#include <array>
#include <cmath>

using namespace viper::render;

namespace {

// Off centre, like a headset's eye: more to the outside and below.
constexpr Fov kFov{1.2, 0.9, 0.8, 1.0};

bool near(float a, float b) {
    return std::abs(a - b) < 1e-6F;
}

bool near_share(double a, double b) {
    return std::abs(a - b) < 1e-6;
}

}  // namespace

VIPER_TEST("eye mask: the field of view's corners are the image's corners, up is up") {
    const float2 top_left = eye_mask_position(kFov, {-1.2F, 0.8F});
    CHECK(near(top_left.x, -1.0F) && near(top_left.y, -1.0F));  // clip y points down
    const float2 bottom_right = eye_mask_position(kFov, {0.9F, -1.0F});
    CHECK(near(bottom_right.x, 1.0F) && near(bottom_right.y, 1.0F));
    const float2 forward = eye_mask_position(kFov, {0.0F, 0.0F});
    CHECK(forward.x > 0.0F);  // the image's centre is to the left of the forward axis
    CHECK(forward.y < 0.0F);  // and below it
}

VIPER_TEST("eye mask: it lands where the scene's projection puts the same direction") {
    const float4x4 p = reverse_z_infinite(kFov, 0.05);
    const float2 v{-0.7F, 0.3F};
    // Camera axes: x right, y down, z forward.
    const float2 mask = eye_mask_position(kFov, v);
    CHECK(near(mask.x, p.at(0, 0) * v.x + p.at(0, 2)));
    CHECK(near(mask.y, p.at(1, 1) * -v.y + p.at(1, 2)));
}

VIPER_TEST("eye mask: the hidden share of the image") {
    const double image = 2.1 * 1.8;
    CHECK(eye_mask_hidden_share({}, kFov) == 0.0);
    // A corner triangle with legs of 0.4, either winding.
    const std::array<float2, 6> corners{float2{-1.2F, 0.8F}, float2{-0.8F, 0.8F},
                                        float2{-1.2F, 0.4F}, float2{0.9F, -1.0F},
                                        float2{0.9F, -0.6F}, float2{0.5F, -1.0F}};
    CHECK(near_share(eye_mask_hidden_share(corners, kFov), 2.0 * 0.08 / image));
    // Only what lies inside the image counts.
    const std::array<float2, 3> all{float2{-10.0F, -10.0F}, float2{30.0F, -10.0F},
                                    float2{-10.0F, 30.0F}};
    CHECK(near_share(eye_mask_hidden_share(all, kFov), 1.0));
    const std::array<float2, 3> outside{float2{2.0F, 0.0F}, float2{3.0F, 0.0F}, float2{2.0F, 1.0F}};
    CHECK(eye_mask_hidden_share(outside, kFov) == 0.0);
}

VIPER_TEST("edge rate: the middle of a headset's view is as fine as it can be, its edge is not") {
    constexpr double kEdge = 0.91;  // 52 degrees
    CHECK(edge_rate_at(0.0, 0.0, kEdge, 0.3) == 0);
    int last = 0;
    for (int i = 0; i <= 100; ++i) {
        const double angle = kEdge * i / 100.0;
        const int rate = edge_rate_at(std::tan(angle), 0.0, kEdge, 0.7);
        CHECK(rate == 0 || angle > 0.7 * kEdge - 1e-9);
        CHECK(rate >= last);
        last = rate;
        // Nowhere, if all of it is to be sharp.
        CHECK(edge_rate_at(0.0, -std::tan(angle), kEdge, 1.0) == 0);
    }
    CHECK(last == 5);
    // Blocks lie along the way outwards.
    const double between = std::tan(0.76 * kEdge);
    CHECK(edge_rate_at(between, 0.0, kEdge, 0.7) == 4);
    CHECK(edge_rate_at(0.0, between, kEdge, 0.7) == 1);
}
