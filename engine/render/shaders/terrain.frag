#version 460
#extension GL_GOOGLE_include_directive : require
// Terrain shading: imagery albedo lit by the sun through the atmosphere and
// by the sky, then haze from the volume all views share. Normals come per
// pixel from the height texture; across the morph band albedo and normal
// fade to the parent's, so a node turns into its parent without a seam.
#include "atmosphere.glsl"
#include "terrain.glsl"

layout(location = 0) in vec3 in_rel;
layout(location = 1) in vec2 in_uv;
layout(location = 2) in vec3 in_tu;
layout(location = 3) in vec3 in_tv;
layout(location = 4) flat in int in_instance;
layout(location = 0) out vec4 out_color;

void main() {
    int view = gl_ViewIndex;
    ViewData v = frame.views[view];
    TerrainInstance inst = terrain_instances[in_instance];
    int layer = int(inst.origin.w);
    TerrainSlot s = terrain_slots[layer];
    vec2 uv = clamp(in_uv, 0.0, 1.0);

    vec3 albedo = texture(terrain_albedo, vec3(uv, float(layer))).rgb;
    vec2 grad = terrain_gradient(layer, s, uv);
    float k = terrain_morph(inst, length(in_rel - pc.origin.xyz));
    if (k > 0.0) {
        int parent = int(inst.morph.z);
        int q = int(inst.morph.w);
        vec2 puv = (uv + vec2(q & 1, q >> 1)) * 0.5;
        vec3 pa = texture(terrain_albedo, vec3(puv, float(parent))).rgb;
        vec2 pg = terrain_gradient(parent, terrain_slots[parent], puv) * 0.5;
        albedo = mix(albedo, pa, k);
        grad = mix(grad, pg, k);
    }

    // Surface normal: the frame's tangents tilted by the height gradient.
    vec3 up = normalize(cross(in_tv, in_tu));
    vec3 n = normalize(cross(in_tv + up * grad.y, in_tu + up * grad.x));

    vec3 sun = frame.sun_dir.xyz;
    float r_eye = bottom_radius() + v.eye_up.w * 1e-3;
    vec3 p = v.eye_up.xyz * r_eye + in_rel * 1e-3;
    float r = length(p);
    vec3 pu = p / r;
    vec3 sun_t = sun_transmittance(r, dot(pu, sun));
    // Imagery already carries the shading of its own sun, so only part of
    // the relief lighting is applied (frame.params.z).
    float ndl = mix(max(dot(pu, sun), 0.0), max(dot(n, sun), 0.0), frame.params.z);
    // Illuminance (lux) from the sun through the atmosphere and from the sky.
    vec3 e = frame.sun_illum.rgb * sun_t * ndl + sky_irradiance_at(n);
    vec3 lit = albedo / PI * e;  // Lambertian: luminance, cd/m2
    vec4 ap = aerial_perspective(in_rel);
    vec3 L = lit * ap.a + ap.rgb * frame.sun_illum.rgb;
    out_color = vec4(min(L * exposure.pre_exposure, vec3(HDR_MAX)), 0.0);
}
