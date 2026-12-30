#version 460
#extension GL_GOOGLE_include_directive : require
// The ray inspector's picture, over everything: what the rays through a pixel did, those of the near, the shared and the far
// march together. Red: steps in cloud, green: looks for cloud in clear air, blue: looks at the light.
// WAITING: what that cost the card. Green: work done for these rays, red: what it did only because others in their group
// needed it.
#include "clouds.glsl"
#include "clouds_far.glsl"
#include "clouds_upsample.h"

layout(set = 1, binding = 9) uniform sampler2DArray march_image;
layout(set = 1, binding = 7) uniform sampler2DArray far_image;
#ifdef SHARED
layout(set = 1, binding = 14) uniform sampler2DArray shared_image;
#endif
layout(set = 2, binding = 0, std430) readonly buffer RaysBlock {
    uvec2 rays[];
};

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_color;

const float RAY_LANES = 32.0;  // rays in a group

uvec2 ray_at(int march, vec2 place, ivec2 size) {
    ivec2 p = clamp(ivec2(place * vec2(size)), ivec2(0), min(size, ivec2(VIPER_RAYS_WIDE)) - 1);
    return rays[march * VIPER_RAYS_WIDE * VIPER_RAYS_WIDE + p.y * VIPER_RAYS_WIDE + p.x];
}

void main() {
    ViewData v = frame.views[gl_ViewIndex];
    vec3 dir = view_ray(v, in_ndc);
    vec2 march_ndc = in_ndc;
    if (pc.layer.w > 0.0) {
        march_ndc.x = ndc_to_march(in_ndc.x, -v.fov.x, v.fov.y);
        march_ndc.y = ndc_to_march(in_ndc.y, -v.fov.z, v.fov.w);
    }
    uvec2 found[3];
    found[0] = ray_at(VIPER_RAYS_NEAR + gl_ViewIndex, 0.5 * march_ndc + 0.5, textureSize(march_image, 0).xy);
    found[1] = uvec2(0u);
#ifdef SHARED
    found[1] = ray_at(VIPER_RAYS_SHARED, shared_place(dir), textureSize(shared_image, 0).xy);
#endif
    // Of the far view as many as are marched in a frame.
    found[2] = ray_at(VIPER_RAYS_FAR, far_place(dir * mat3(far.axes), far.shape.x).xy, textureSize(far_image, 0).xy / VIPER_CLOUDS_FAR_APART);
    vec3 looks = vec3(0.0);
    float runs = 0.0;
    for (int k = 0; k < 3; ++k) {
        const uint most = (1u << VIPER_RAYS_BITS) - 1u;
        looks += vec3(uvec3(found[k].x, found[k].x >> VIPER_RAYS_BITS, found[k].x >> (2 * VIPER_RAYS_BITS)) & most);
        runs += float(found[k].y) / 16.0;
    }
#ifdef WAITING
    float used = looks.x + looks.y + looks.z;
    vec3 shown = vec3(max(RAY_LANES * runs - used, 0.0), used, 0.0) / 512.0;
#else
    vec3 shown = vec3(looks.y, looks.x, 2.0 * looks.z) / 128.0;
#endif
    out_color = vec4(sqrt(shown), 0.0);
}
