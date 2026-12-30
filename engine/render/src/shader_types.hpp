// The structures shared with the shaders (shaders/shared.h), in C++
// (namespace gpu), with their layouts checked against std140 / std430: a
// member added in shared.h that breaks the rules fails the build here.
#pragma once

#include "context.hpp"

#include <cstddef>
#include <shared.h>

namespace viper::render {

using gpu::ExposureData;
using gpu::FrameUniforms;
using gpu::ViewData;

static_assert(VIPER_MAX_VIEWS == kMaxViews);
static_assert(sizeof(ViewData) == 192);
static_assert(offsetof(ViewData, fov) == 128);
static_assert(offsetof(ViewData, viewport) == 160);
static_assert(offsetof(ViewData, cloud_eye) == 176);
static_assert(offsetof(FrameUniforms, cockpit) == 384);
static_assert(offsetof(FrameUniforms, body_to_ecef) == 448);
static_assert(offsetof(FrameUniforms, sun_dir) == 512);
static_assert(offsetof(FrameUniforms, hud_color) == 576);
static_assert(offsetof(FrameUniforms, ground_albedo) == 608);
static_assert(offsetof(FrameUniforms, sky_frame) == 624 &&
              offsetof(FrameUniforms, cloud_east) == 688);
static_assert(offsetof(FrameUniforms, mist) == 736 && sizeof(FrameUniforms) == 784);
static_assert(sizeof(ExposureData) == 16);
static_assert(sizeof(gpu::HudSegment) == 32);
static_assert(sizeof(gpu::HudPush) == 16 && offsetof(gpu::HudPush, size) == 8);
static_assert(sizeof(gpu::DisplaySegment) == 32);
static_assert(sizeof(gpu::DisplayPush) == 16 && offsetof(gpu::DisplayPush, line_px) == 8);
static_assert(sizeof(gpu::CockpitPush) == 16);
static_assert(sizeof(gpu::TerrainPush) == 32);
static_assert(sizeof(gpu::TerrainSlot) == 320);
static_assert(sizeof(gpu::TerrainDetail) == 1120);
static_assert(sizeof(gpu::TerrainInstance) == 64);
static_assert(sizeof(gpu::ExposurePush) == 16);
static_assert(sizeof(gpu::Material) == 32 && offsetof(gpu::Material, albedo) == 16);
static_assert(sizeof(gpu::ModelMaterial) == 80 && offsetof(gpu::ModelMaterial, base_tex) == 48);
static_assert(sizeof(gpu::ModelPush) == 64 && offsetof(gpu::ModelPush, material) == 48);

static_assert(sizeof(gpu::CloudsPush) == 48 && offsetof(gpu::CloudsPush, near_plane) == 16);
static_assert(sizeof(gpu::CloudLightPush) == 64);
static_assert(sizeof(gpu::AirPlace) == 48);
static_assert(sizeof(gpu::Fire) == 336 && sizeof(gpu::FirePush) == 32);

static_assert(sizeof(gpu::StressInstance) == 64 && offsetof(gpu::StressInstance, mesh) == 48);
static_assert(sizeof(gpu::StressMesh) == 32);
static_assert(sizeof(gpu::StressCull) == 304 && offsetof(gpu::StressCull, eye) == 192 &&
              offsetof(gpu::StressCull, box) == 240 && offsetof(gpu::StressCull, instances) == 224);
static_assert(sizeof(gpu::StressPush) == 64 && offsetof(gpu::StressPush, instanced) == 48 &&
              offsetof(gpu::StressPush, list_base) == 52);

static_assert(sizeof(gpu::SunMapPush) == 48 && offsetof(gpu::SunMapPush, instanced) == 32);
static_assert(sizeof(gpu::SunShadow) == 192 && offsetof(gpu::SunShadow, level) == 96);

}  // namespace viper::render
