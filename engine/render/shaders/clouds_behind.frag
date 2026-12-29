#version 460
#extension GL_GOOGLE_include_directive : require
// What lies behind the clouds, seen through thin cloud (clouds_upsample.frag): a droplet turns half
// of the light that meets it aside by a few degrees only. So the scene as it is before clouds are
// laid over it, in a small image of which each pixel is the mean of what lies some two degrees
// around it.
#include "clouds.glsl"

layout(set = 1, binding = 6) uniform sampler2DArray scene_depth;  // resolved, full size
#ifdef SAMPLES
layout(set = 1, binding = 7) uniform sampler2DMSArray scene;
#else
layout(set = 1, binding = 7) uniform sampler2DArray scene;
#endif

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_behind;  // a 0: there is only the cockpit

void main() {
    // Few places: each is a read of its own from the whole of the scene, and 64 of them took ten times as long.
    const int across = 4;
    const float apart = 18.0;
    ivec2 last = textureSize(scene_depth, 0).xy - 1;
    vec2 middle = gl_FragCoord.xy * VIPER_CLOUDS_BEHIND_APART;
    vec4 sum = vec4(0.0);
    for (int k = 0; k < across * across; ++k) {
        vec2 off = vec2(k % across, k / across) - 0.5 * float(across - 1);
        ivec3 p = ivec3(clamp(ivec2(middle + off * apart), ivec2(0), last), gl_ViewIndex);
        // The cockpit is in front of the clouds: it would darken them all around it.
        if (surface_distance(texelFetch(scene_depth, p, 0).r, 1.0) < 30.0) {
            continue;
        }
        float weight = 1.0 / (1.0 + 0.4 * dot(off, off));
        // A pixel of the sun itself is no light that lies over two degrees.
        sum += weight * vec4(min(texelFetch(scene, p, 0).rgb, vec3(4.0)), 1.0);
    }
    out_behind = sum.a > 0.0 ? sum / sum.a : vec4(0.0);
}
