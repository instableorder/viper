#version 460
#extension GL_GOOGLE_include_directive : require
// Terrain shading: imagery albedo lit by the sun through the atmosphere and
// by the sky, then haze from the volume all views share (both worked out at
// the corners of the triangles, terrain.vert). Cast shadows come
// from the node's horizon cache (terrain_horizon.comp): the sun is hidden
// where its elevation is below the stored horizon angle, over a soft edge. Normals come per
// pixel from the height texture; across the morph band albedo and normal
// fade to the parent's, so a node turns into its parent without a seam.
#include "atmosphere.glsl"
#include "cloud_shade.glsl"
#include "triangles.glsl"
#include "terrain.glsl"
#include "terrain_detail.glsl"
#include "terrain_markings.glsl"
#ifdef SUN_SHADOWS
#include "sun_visibility.glsl"
#endif

layout(location = 0) in vec3 in_rel;
layout(location = 1) in vec2 in_uv;
layout(location = 2) in vec3 in_tu;
layout(location = 3) in vec3 in_tv;
layout(location = 4) flat in int in_instance;
layout(location = 5) in float in_skirt;
layout(location = 6) in vec3 in_sun;
layout(location = 7) in vec4 in_haze;
layout(location = 8) in vec3 in_cloud_place;
layout(location = 9) in float in_height;
layout(location = 0) out vec4 out_color;

layout(set = 1, binding = 9) uniform sampler2DArray terrain_sharp_albedo;  // one level finer

int photo_layer(vec4 where) {
    return int(where.x < 0.0 ? -where.x - 1.0 : where.x);
}

// The imagery at node coordinates uv (TerrainInstance::albedo).
vec3 terrain_photo(vec4 where, vec2 uv) {
    vec3 at = vec3(uv * where.y + where.zw, float(photo_layer(where)));
    if (where.x < 0.0) {
        return texture(terrain_sharp_albedo, at).rgb;
    }
    return texture(terrain_albedo, at).rgb;
}

// Debug view "photos": a colour per imagery resolution, darkened where the
// sampler reads a smaller mip than the photo itself.
vec3 photo_tint(vec4 where, vec2 uv) {
    bool sharp = where.x < 0.0;
    float metres = terrain_slots[photo_layer(where)].frame[0].w;  // 0: no photo
    int coarser = metres > 0.0 ? int(round(log2(metres / 0.6))) - int(sharp) : 99;
    vec3 tint = coarser <= 0   ? vec3(0.2, 0.4, 1.0)    // 0.6 m
                : coarser == 1 ? vec3(0.1, 1.0, 0.1)    // 1.2 m
                : coarser == 2 ? vec3(1.0, 1.0, 0.1)    // 2.4 m
                : coarser == 3 ? vec3(1.0, 0.45, 0.05)  // 4.8 m
                               : vec3(1.0, 0.1, 0.1);
    vec2 at = uv * where.y + where.zw;
    float mip = sharp ? textureQueryLod(terrain_sharp_albedo, at).x
                      : textureQueryLod(terrain_albedo, at).x;
    return tint * mix(1.0, 0.35, clamp(mip, 0.0, 1.0));
}

void main() {
    TerrainInstance inst = terrain_instances[in_instance];
    int layer = int(inst.origin.w);
    TerrainSlot s = terrain_slots[layer];
    vec2 uv = clamp(in_uv, 0.0, 1.0);
    // Ground metres for the detail materials, and their screen derivatives
    // (taken here, before any branch).
    vec3 ground = vec3(s.detail.xy + uv * s.detail.zw, in_height);
    vec3 dgx = dFdx(ground);
    vec3 dgy = dFdy(ground);
    vec3 drx = dFdx(in_rel);
    vec3 dry = dFdy(in_rel);

    vec3 albedo = terrain_photo(inst.albedo, uv);
    vec2 grad = terrain_gradient(layer, s, uv);
    float k = terrain_morph(inst, length(in_rel - pc.origin.xyz));
    if (k > 0.0) {
        int parent = int(inst.morph.z);
        int q = int(inst.morph.w);
        vec2 puv = (uv + vec2(q & 1, q >> 1)) * 0.5;
        vec3 pa = terrain_photo(inst.parent_albedo, puv);
        vec2 pg = terrain_gradient(parent, terrain_slots[parent], puv) * 0.5;
        albedo = mix(albedo, pa, k);
        grad = mix(grad, pg, k);
    }

    // Surface normal: the frame's tangents tilted by the height gradient.
    vec3 up = normalize(cross(in_tv, in_tu));
    vec3 n = normalize(cross(in_tv + up * grad.y, in_tu + up * grad.x));

    // Detail materials close up: texture in the colour, relief in the light.
    vec3 ratio;
    vec3 bump = vec3(0.0);
    float detail_shade = 1.0;
    DetailFrame fr = DetailFrame(ground, dgx, dgy, normalize(in_tu), -normalize(in_tv), up);
    // Skirts (the walls hiding cracks between levels) stay plain imagery:
    // the materials would streak down them.
    float detail_dist = in_skirt > 0.0 ? 1e9 : length(in_rel);
    if (terrain_detail(layer, s, uv, fr, n, detail_dist, ratio, bump)) {
        albedo *= ratio;
        vec3 nb = normalize(n + bump);
        // The bump's light relative to the surface's: imagery already
        // carries the larger relief's shading, this adds the small one.
        float base = max(dot(n, frame.sun_dir.xyz), 0.0);
        detail_shade = clamp(max(dot(nb, frame.sun_dir.xyz), 0.0) / max(base, 0.05), 0.0, 1.6);
    }

    // Runway markings: the imagery's own (blurred, maybe a few metres off)
    // paint is toned down to the pavement's local mean, then the markings
    // are painted in white.
    if (s.up[0].w > 0.0 && in_skirt <= 0.0) {
        float pavement;
        vec3 prw = in_rel - pc.origin.xyz - pc.anchor.xyz;
        float paint = terrain_runway_paint(prw, drx, dry, pavement);
        if (pavement > 0.0) {
            // The bare pavement's colour: the darkest of five coarse
            // samples around the pixel (paint is brighter than pavement,
            // so a mean would keep some of it; rubber stays, being darker
            // still at full resolution).
            vec3 auv =
                vec3(uv * inst.albedo.y + inst.albedo.zw, float(photo_layer(inst.albedo)));
            const float k_lod = 3.0;
            vec2 o = 1.5 * exp2(k_lod) / vec2(textureSize(terrain_albedo, 0).xy);
            vec3 bare = textureLod(terrain_albedo, auv, k_lod).rgb;
            bare = min(bare, textureLod(terrain_albedo, auv + vec3(o.x, 0.0, 0.0), k_lod).rgb);
            bare = min(bare, textureLod(terrain_albedo, auv - vec3(o.x, 0.0, 0.0), k_lod).rgb);
            bare = min(bare, textureLod(terrain_albedo, auv + vec3(0.0, o.y, 0.0), k_lod).rgb);
            bare = min(bare, textureLod(terrain_albedo, auv - vec3(0.0, o.y, 0.0), k_lod).rgb);
            albedo = mix(albedo, min(albedo, bare * 1.1), pavement);
            const vec3 k_paint = vec3(0.60);  // white runway paint, linear albedo
            albedo = mix(albedo, k_paint * clamp(ratio, vec3(0.8), vec3(1.2)), paint);
        }
    }

    vec3 sun = frame.sun_dir.xyz;
    float sun_flat = max(dot(up, sun), 0.0);
    // Imagery already carries the shading of its own sun, so only part of
    // the relief lighting is applied (frame.params.z).
    float ndl = mix(sun_flat, max(dot(n, sun), 0.0), frame.params.z);

    // Cast shadow: sun elevation against the cached horizon, softened over
    // a little more than the sun's own size (distant ridges blur more in
    // reality; this keeps near edges crisp).
    const float k_penumbra = 0.012;  // rad, half width
    float horizon_angle = VIPER_TERRAIN_HORIZON_MIN +
                          VIPER_TERRAIN_HORIZON_SPAN *
                              texture(terrain_horizon, vec3(uv, float(layer))).r;
    float sun_elev = asin(clamp(dot(up, sun), -1.0, 1.0));
    float vis = clamp(0.5 + (sun_elev - horizon_angle) / (2.0 * k_penumbra), 0.0, 1.0);
#ifdef SUN_SHADOWS
    // The objects' shadows. The smaller of the two, not the product: two soft
    // edges that overlap must not darken twice. The photos have their own
    // shadows, so ours are only partly applied.
    if (vis > 0.0) {
        vis = min(vis, mix(1.0, sun_visibility(in_rel, drx, dry, n), sun_shadow.info.w));
    }
#endif
    // Light the shadowed ground bounces back from the sunlit ground around.
    const float k_bounce = 0.12;
    CloudShade cloud = cloud_shade_in(in_cloud_place);

    // Illuminance (lux) from the sun through the atmosphere and from the sky.
    vec3 e = frame.sun_illum.rgb * in_sun *
                 (ndl * detail_shade * vis * cloud.sun +
                  k_bounce * sun_flat * (1.0 - vis) * (cloud.sun + cloud.spread) +
                  sun_flat * cloud.spread) +
             sky_irradiance_at(n) * cloud.sky;
    vec3 lit = albedo / PI * e;  // Lambertian: luminance, cd/m2

    // Sun glint off glossy ground (asphalt, snow, playa): GGX with the
    // height-correlated Smith term and Schlick's Fresnel for a dielectric
    // (F0 0.04), on the detail-bumped normal where there is one.
    float gloss = terrain_gloss(layer, uv, dot(n, up));
    if (gloss > 0.0) {
        vec3 ns = normalize(n + bump);  // bump is zero without detail
        vec3 vdir = -normalize(in_rel);
        vec3 h = normalize(vdir + sun);
        float nl = max(dot(ns, sun), 0.0);
        float nv = max(dot(ns, vdir), 1e-3);
        float nh = max(dot(ns, h), 0.0);
        float rough = max(1.0 - gloss, 0.08);
        float a2 = rough * rough * rough * rough;
        float dd = nh * nh * (a2 - 1.0) + 1.0;
        float D = a2 / (PI * dd * dd);
        float V = 0.5 / (nl * sqrt(nv * nv * (1.0 - a2) + a2) + nv * sqrt(nl * nl * (1.0 - a2) + a2) +
                         1e-5);
        float F = 0.04 + 0.96 * pow(1.0 - max(dot(vdir, h), 0.0), 5.0);
        // Fades in over the first tenth of gloss so matte ground is unchanged.
        float spec = D * V * F * nl * vis * cloud.sun * smoothstep(0.0, 0.1, gloss);
        lit += frame.sun_illum.rgb * in_sun * spec;
    }
    // Under a closed sky the haze lies in the shade, too.
    vec3 L = lit * in_haze.a + in_haze.rgb * frame.sun_illum.rgb * cloud.haze;
    out_color = vec4(min(L * exposure.pre_exposure, vec3(HDR_MAX)), 0.0);
    if (frame.params.x == VIPER_VIEW_PHOTOS) {
        vec3 tint = photo_tint(inst.albedo, uv);
        if (k > 0.0) {
            int q = int(inst.morph.w);
            tint = mix(tint,
                       photo_tint(inst.parent_albedo,
                                  (uv + vec2(q & 1, q >> 1)) * 0.5),
                       k);
        }
        out_color.rgb = dot(out_color.rgb, vec3(0.2126, 0.7152, 0.0722)) * 2.0 * tint;
    }
    out_color = with_triangles(out_color);
}
