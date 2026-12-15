#version 460
#extension GL_GOOGLE_include_directive : require
// Terrain shading: imagery albedo lit by the sun through the atmosphere and
// by the sky, then aerial perspective from the per-view volume.
//
// Sharp mode (--sharp-terrain, proof of concept): the normal and a cavity
// term come per pixel from the node's relief texture, and the sun is
// occluded by a ray marched through the theatre's height field.
#include "atmosphere.glsl"

layout(set = 1, binding = 0) uniform sampler2DArray terrain_albedo;
layout(set = 1, binding = 1) uniform sampler2DArray terrain_relief;
layout(set = 1, binding = 2) uniform sampler2D shadow_heights;

layout(push_constant) uniform Push {
    vec4 origin;
    vec4 shadow;
    vec4 sun;  // xy uv per metre towards the sun, z tan(elevation), w 1 = sharp
} pc;

layout(location = 0) in vec3 in_rel;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec2 in_uv;
layout(location = 3) flat in float in_layer;
layout(location = 4) in vec2 in_shadow_uv;
layout(location = 0) out vec4 out_color;

vec4 aerial(int view, float dist_km) {
    ViewData v = frame.views[view];
    vec2 suv = gl_FragCoord.xy * v.viewport.zw;
    float w = sqrt(max(dist_km, 0.0) / frame.atmo.w);
    // The volume holds AP_SIZE columns per view, room for every view the
    // renderer supports (only the views drawn are written).
    float u = (float(view) * float(AP_SIZE) + clamp(suv.x * float(AP_SIZE), 0.5,
                                                     float(AP_SIZE) - 0.5)) /
              float(textureSize(aerial_lut, 0).x);
    vec4 ap = texture(aerial_lut, vec3(u, suv.y, w));
    float fade = clamp(w * float(AP_SLICES) * 2.0, 0.0, 1.0);
    return vec4(ap.rgb * fade, mix(1.0, ap.a, fade));
}

// Sun visibility (0..1) along a ray from this point through the height
// field: steps grow geometrically to ~60 km; the earth's curvature lowers the
// ground under the ray. The penumbra is widened past the real sun's (0.5 deg)
// to hide the 40 m field's texels.
float terrain_shadow(vec2 uv0, float frag_h, float dist_m) {
    if (pc.sun.z <= 0.0) {
        return 0.0;  // sun below the horizon: the relief term is already dark
    }
    if (any(lessThan(uv0, vec2(0.0))) || any(greaterThan(uv0, vec2(1.0)))) {
        return 1.0;
    }
    const float R = 6371000.0;
    const float k_penumbra = 0.035;  // rad
    // Start from the drawn surface (it carries the detail) or the field,
    // whichever is higher, a little out and up, so the 40 m field's own
    // facets do not shadow the slope they sit on.
    float h0 = max(textureLod(shadow_heights, uv0, 0.0).r, frag_h) + 4.0;
    float vis = 1.0;
    float s = 50.0 + dist_m * 0.002;
    for (int i = 0; i < 64; ++i) {
        vec2 uv = uv0 + pc.sun.xy * s;
        if (any(lessThan(uv, vec2(0.0))) || any(greaterThan(uv, vec2(1.0)))) {
            break;
        }
        float ray = h0 + s * pc.sun.z + s * s / (2.0 * R);
        float ground = textureLod(shadow_heights, uv, 0.0).r;
        vis = min(vis, clamp(0.5 + (ray - ground) / (s * k_penumbra), 0.0, 1.0));
        if (vis <= 0.0 || s > 60000.0) {
            break;
        }
        s *= 1.12;
    }
    return vis;
}

void main() {
    int view = gl_ViewIndex;
    ViewData v = frame.views[view];
    vec3 albedo = texture(terrain_albedo, vec3(in_uv, in_layer)).rgb;
    vec3 n = normalize(in_normal);
    float cavity = 1.0;
    float shadow = 1.0;
    bool sharp = pc.sun.w > 0.5;
    if (sharp) {
        vec4 rel = texture(terrain_relief, vec3(in_uv, in_layer));
        if (rel.a > 0.0) {
            n = normalize(rel.xyz * 2.0 - 1.0);
            cavity = rel.a;
        }
        // Height above the ellipsoid from the eye's, with the earth's curvature.
        float u = dot(in_rel, v.eye_up.xyz);
        float horiz2 = max(dot(in_rel, in_rel) - u * u, 0.0);
        float frag_h = v.eye_up.w + u + horiz2 / (2.0 * 6371000.0);
        shadow = terrain_shadow(in_shadow_uv, frag_h, length(in_rel));
    }
    vec3 sun = frame.sun_dir.xyz;
    vec3 up = v.eye_up.xyz;
    float r_eye = bottom_radius() + v.eye_up.w * 1e-3;
    vec3 p = up * r_eye + in_rel * 1e-3;
    float r = length(p);
    vec3 pu = p / r;
    vec3 sun_t = sun_transmittance(r, dot(pu, sun));
    // Imagery already carries the shading of its own sun, so only part of
    // the relief lighting is applied (frame.params.z).
    float ndl = mix(max(dot(pu, sun), 0.0), max(dot(n, sun), 0.0), frame.params.z) * shadow;
    // Illuminance (lux) from the sun through the atmosphere and from the sky.
    vec3 e = frame.sun_illum.rgb * sun_t * ndl + sky_irradiance_at(n) * cavity;
    if (sharp) {
        // Light bounced off the sunlit ground around: what keeps real
        // shadows in the desert from going black. More for steep faces
        // (they see more ground), some even on flat ground among hills.
        float sees_ground = 0.5 * (1.0 - dot(n, pu)) + 0.5;
        e += frame.sun_illum.rgb * sun_t * max(dot(pu, sun), 0.0) * frame.ground_albedo.rgb *
             sees_ground * cavity;
    }
    vec3 lit = albedo / PI * e;  // Lambertian: luminance, cd/m2
    vec4 ap = aerial(view, length(in_rel) * 1e-3);
    vec3 L = lit * ap.a + ap.rgb * frame.sun_illum.rgb;
    out_color = vec4(min(L * exposure.pre_exposure, vec3(HDR_MAX)), 0.0);
}
