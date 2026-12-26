#version 460
#extension GL_GOOGLE_include_directive : require
// Two ways to calm the march image. Far clouds are collected over the last frames: each pixel is
// looked up where its cloud was in the last one, by its distance, and mixed with this frame's. That
// takes the shimmer out of detail as fine as the pixels, and no sharpness. And, for `calm` above 0,
// the march image, each pixel mixed with those around it, far clouds more than near ones
// (clouds_upsample.h). It takes the detail out of far clouds that is as fine as the pixels, for the
// price of a little sharpness. A neighbour counts by how well its surface fits, so clouds stay on
// their side of a ridge or the cockpit's edge.
#include "clouds.glsl"
#include "clouds_upsample.h"

layout(set = 1, binding = 7) uniform sampler2DArray march_image;     // linear
layout(set = 1, binding = 8) uniform sampler2DArray march_distance;  // clouds_march.frag

layout(set = 1, binding = 11, std140) uniform HistoryBlock {
    CloudsHistory history;
};
layout(set = 1, binding = 12) uniform sampler2DArray last_smooth;    // linear
layout(set = 1, binding = 13) uniform sampler2DArray last_distance;

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_march;

// This pixel's cloud, `distance` metres away, in the last frame: xy its place in that image, 0..1; z 0
// if it was not in view.
vec3 last_place(float distance) {
    ViewData v = frame.views[gl_ViewIndex];
    vec2 ndc = in_ndc;
    if (pc.layer.w > 0.0) {
        ndc.x = march_to_ndc(in_ndc.x, -v.fov.x, v.fov.y);
        ndc.y = march_to_ndc(in_ndc.y, -v.fov.z, v.fov.w);
    }
    vec3 p = (history.to_last[gl_ViewIndex] * vec4(view_ray(v, ndc) * distance, 1.0)).xyz;
    if (p.z <= 0.0) {
        return vec3(0.0);
    }
    vec4 f = history.fov[gl_ViewIndex];
    ndc = (p.xy / p.z - 0.5 * vec2(f.y - f.x, f.w - f.z)) / (0.5 * vec2(f.x + f.y, f.z + f.w));
    if (any(greaterThan(abs(ndc), vec2(1.0)))) {
        return vec3(0.0);
    }
    if (pc.layer.w > 0.0) {
        ndc.x = ndc_to_march(ndc.x, -f.x, f.y);
        ndc.y = ndc_to_march(ndc.y, -f.z, f.w);
    }
    return vec3(ndc * 0.5 + 0.5, 1.0);
}

// The last frames' image at a place, by a cubic (cubic_weights) in nine linear reads: looked up
// linearly again and again it would blur.
vec4 last_image(vec2 uv, vec2 size) {
    vec2 at = uv * size - 0.5;
    vec2 i = floor(at);
    vec4 wx = cubic_weights(at.x - i.x, 0.5);
    vec4 wy = cubic_weights(at.y - i.y, 0.5);
    vec3 x_weight = vec3(wx.x, wx.y + wx.z, wx.w);
    vec3 y_weight = vec3(wy.x, wy.y + wy.z, wy.w);
    vec3 x = vec3(i.x - 1.0, i.x + wx.z / x_weight.y, i.x + 2.0) + 0.5;
    vec3 y = vec3(i.y - 1.0, i.y + wy.z / y_weight.y, i.y + 2.0) + 0.5;
    vec4 sum = vec4(0.0);
    for (int k = 0; k < 9; ++k) {
        vec2 place = vec2(x[k % 3], y[k / 3]) / size;
        sum += x_weight[k % 3] * y_weight[k / 3] * textureLod(last_smooth, vec3(place, gl_ViewIndex), 0.0);
    }
    return sum;
}

void main() {
    ivec2 size = textureSize(march_image, 0).xy;
    vec2 pixel = 1.0 / vec2(size);
    vec2 uv = gl_FragCoord.xy * pixel;
    // The mean of a linear read at each corner of this pixel holds all nine.
    vec4 mean = vec4(0.0);
    for (int k = 0; k < 4; ++k) {
        vec3 corner = vec3(uv + (vec2(k & 1, k >> 1) - 0.5) * pixel, gl_ViewIndex);
        mean += 0.25 * textureLod(march_image, corner, 0.0);
    }
    if (mean == vec4(0.0, 0.0, 0.0, 1.0)) {
        out_march = mean;  // no cloud
        return;
    }
    ivec2 at = ivec2(gl_FragCoord.xy);
    ivec2 last = size - 1;
    // How far away the cloud around here is, more of it counting more.
    float cloud = 0.0;
    float seen = 0.0;
    vec4 least = vec4(1.0e30);
    vec4 most = vec4(-1.0e30);
    for (int k = 0; k < 9; ++k) {
        ivec3 p = ivec3(clamp(at + ivec2(k % 3, k / 3) - 1, ivec2(0), last), gl_ViewIndex);
        vec4 around = texelFetch(march_image, p, 0);
        least = min(least, around);
        most = max(most, around);
        float share = 1.0 - around.a;
        cloud += share * texelFetch(march_distance, p, 0).g;
        seen += share;
    }
    cloud /= max(seen, 1e-6);
    vec2 here = texelFetch(march_distance, ivec3(at, gl_ViewIndex), 0).rg;
    out_march = texelFetch(march_image, ivec3(at, gl_ViewIndex), 0);
    if (pc.calm > 0.0) {
    vec4 sum = vec4(0.0);
    float weights = 0.0;
    int reach = cloud > SMOOTH_FAR_FROM_M ? 2 : 1;
    for (int y = -reach; y <= reach; ++y) {
        for (int x = -reach; x <= reach; ++x) {
            ivec3 p = ivec3(clamp(at + ivec2(x, y), ivec2(0), last), gl_ViewIndex);
            vec2 there = texelFetch(march_distance, p, 0).rg;
            float w = smooth_weight(float(x), float(y), cloud) *
                      smooth_fit(there.r, there.g, here.r, here.g);
            sum += w * texelFetch(march_image, p, 0);
            weights += w;
        }
    }
        out_march = sum / weights;
    }
    float keep = history.keep.x * keep_share(cloud);
    if (keep <= 0.0) {
        return;
    }
    vec3 place = last_place(cloud);
    // What was hidden by the cockpit, an aircraft or a ridge is not known.
    if (place.z == 0.0 || textureLod(last_distance, vec3(place.xy, gl_ViewIndex), 0.0).r < 0.8 * min(cloud, here.r)) {
        return;
    }
    // Nothing that this frame has not got around here: no trails.
    vec4 kept = clamp(last_image(place.xy, vec2(size)), least, most);
    out_march = mix(out_march, kept, keep);
}
