// The per-frame uniform block, set 0 binding 0. Mirrors FrameUniforms in
// shaders/common.glsl (std140): change both together. The offsets are
// checked here so a field added on one side only fails the build.
#pragma once

#include "context.hpp"

#include <viper/render/math.hpp>

#include <array>
#include <cstddef>

namespace viper::render {

struct ViewGpu {
    float4x4 view_proj;    // camera-relative ECEF metres -> clip (reverse-Z, infinite far)
    float4x4 cam_to_ecef;  // rotation: camera axes (x right, y down, z forward) -> ECEF
    float4 fov;            // tangents: left, right, up, down
    float4 eye_up;         // xyz geodetic up at the eye (ECEF), w eye height above ellipsoid (m)
    float4 viewport;       // width, height, 1/width, 1/height (pixels of the scene target)
};

struct FrameUniforms {
    std::array<ViewGpu, kMaxViews> views;
    float4x4 cockpit;       // cockpit model (body axes, m from the design eye) -> camera-relative
    float4x4 body_to_ecef;  // rotation, aircraft body axes -> ECEF
    float4 sun_dir;         // ECEF unit vector to the sun, w cos of the sun's angular radius
    float4 sun_illum;       // rgb solar illuminance at the top of the atmosphere, w exposure
    float4 atmo;            // bottom radius km, top radius km, camera radius km, AP range km
    float4 hud_rect;        // HUD field: az min, az max, el min, el max (radians, body)
    float4 hud_color;       // rgb radiance (pre-exposure), w unused (line width: hud_pass)
    float4 params;          // x unused, y view count, z terrain relief lighting, w mie scale
    float4 ground_albedo;   // rgb albedo of the sphere beyond the theatre
    float4x4 sky_frame;     // rotation ECEF -> sky frame at the reference eye: x towards the
                            // sun's azimuth, z geodetic up (sky-view table, haze volume)
};

static_assert(sizeof(ViewGpu) == 176);
static_assert(offsetof(ViewGpu, fov) == 128);
static_assert(offsetof(ViewGpu, viewport) == 160);
static_assert(offsetof(FrameUniforms, cockpit) == 352);
static_assert(offsetof(FrameUniforms, body_to_ecef) == 416);
static_assert(offsetof(FrameUniforms, sun_dir) == 480);
static_assert(offsetof(FrameUniforms, hud_color) == 544);
static_assert(offsetof(FrameUniforms, ground_albedo) == 576);
static_assert(offsetof(FrameUniforms, sky_frame) == 592);
static_assert(sizeof(FrameUniforms) == 656);

}  // namespace viper::render
