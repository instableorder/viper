// Model surfaces: glTF metal-rough materials lit by the sun (GGX specular,
// Lambert diffuse) and the sky, seen through the haze, in physical units
// like the rest of the scene. No cast shadows yet (terrain or self).
// Emission is taken as luminance in cd/m2; disp_ nodes add their display
// image (ModelPush.display). Included by model.frag and by
// model_hud_glass.frag (HUD_GLASS: the combiner glass, glass_hud, which
// marks the scene target's alpha as the HUD's mask like the placeholder
// cockpit's combiner; its opacity is then COMBINER_ALPHA).
#ifndef VIPER_MODEL_GLSL
#define VIPER_MODEL_GLSL
#include "atmosphere.glsl"
#include "cloud_shade.glsl"
#include "triangles.glsl"
#include "materials.glsl"

layout(set = 1, binding = 0, std430) readonly buffer ModelMaterials {
    ModelMaterial model_materials[];
};
layout(push_constant) uniform Push {
    ModelPush pc;
};

layout(location = 0) in vec3 in_rel;
layout(location = 1) in vec3 in_normal;
layout(location = 2) in vec2 in_uv;
layout(location = 3) in vec4 in_tangent;
layout(location = 0) out vec4 out_color;

void main() {
    ModelMaterial m = model_materials[pc.material];
    vec4 base = m.base_color;
    if (m.base_tex >= 0) {
        base *= material_texture(m.base_tex, VIPER_SAMPLER_LINEAR_REPEAT, in_uv);
    }
    int mode = int(m.params.w);
    if (mode == VIPER_ALPHA_MASK && base.a < m.params.z) {
        discard;
    }
    float metal = m.params.x;
    float rough = m.params.y;
    if (m.mr_tex >= 0) {
        vec4 mr = material_texture(m.mr_tex, VIPER_SAMPLER_LINEAR_REPEAT, in_uv);
        rough *= mr.g;
        metal *= mr.b;
    }
    float ao = 1.0;
    if (m.occlusion_tex >= 0) {
        ao = material_texture(m.occlusion_tex, VIPER_SAMPLER_LINEAR_REPEAT, in_uv).r;
    }

    vec3 n = normalize(in_normal);
    if (!gl_FrontFacing) {
        n = -n;  // the back of a double-sided surface
    }
    if (m.normal_tex >= 0 && pc.has_tangents != 0) {
        vec3 t = normalize(in_tangent.xyz - n * dot(n, in_tangent.xyz));
        vec3 b = cross(n, t) * in_tangent.w;
        vec3 tn;  // z from x and y: BC5 has no more
        tn.xy = material_texture(m.normal_tex, VIPER_SAMPLER_LINEAR_REPEAT, in_uv).xy * 2.0 - 1.0;
        tn.z = sqrt(max(1.0 - dot(tn.xy, tn.xy), 0.0));
        tn.xy *= m.emissive.w;
        n = normalize(mat3(t, b, n) * tn);
    }

    ViewData v = frame.views[0];
    vec3 sun = frame.sun_dir.xyz;
    float r_eye = bottom_radius() + v.eye_up.w * 1e-3;
    vec3 p = v.eye_up.xyz * r_eye + in_rel * 1e-3;
    float r = length(p);
    vec3 sun_t = sun_transmittance(r, dot(p / r, sun));

    vec3 vdir = -normalize(in_rel);
    float nl = max(dot(n, sun), 0.0);
    float nv = max(dot(n, vdir), 1e-3);
    vec3 h = normalize(vdir + sun);
    float nh = max(dot(n, h), 0.0);
    float a = max(rough, 0.04);
    float a2 = a * a * a * a;
    float dd = nh * nh * (a2 - 1.0) + 1.0;
    float D = a2 / (PI * dd * dd);
    float V = 0.5 / (nl * sqrt(nv * nv * (1.0 - a2) + a2) + nv * sqrt(nl * nl * (1.0 - a2) + a2) +
                     1e-5);
    vec3 f0 = mix(vec3(0.04), base.rgb, metal);
    vec3 F = f0 + (1.0 - f0) * pow(1.0 - max(dot(vdir, h), 0.0), 5.0);
    vec3 sun_e = frame.sun_illum.rgb * sun_t;
    vec3 diffuse = (1.0 - metal) * base.rgb / PI;
    // Sky light: diffuse from the irradiance, and a rough stand-in for the
    // sky's reflection (no environment map yet) from the mirror direction.
    vec3 rdir = reflect(-vdir, n);
    vec3 sky_spec = f0 * sky_irradiance_at(rdir) / PI;
    CloudShade cloud = cloud_shade(in_rel);
    // What cloud scatters comes from above.
    float open = 0.5 + 0.5 * dot(n, v.eye_up.xyz);
    vec3 spread = sun_e * (max(dot(p / r, sun), 0.0) * cloud.spread * open);
    vec3 lit = (diffuse * nl + D * V * F * nl) * sun_e * cloud.sun +
               (diffuse * (sky_irradiance_at(n) * cloud.sky + spread) +
                sky_spec * cloud.sky * (1.0 - rough)) * ao;
    if (m.emissive_tex >= 0) {
        lit += m.emissive.rgb *
               material_texture(m.emissive_tex, VIPER_SAMPLER_LINEAR_REPEAT, in_uv).rgb;
    } else {
        lit += m.emissive.rgb;
    }
    if (pc.display >= 0) {  // a disp_ node: its cockpit display image
        lit += pc.display_luminance *
               material_texture(pc.display, VIPER_SAMPLER_LINEAR_CLAMP, in_uv).rgb;
    }

    vec4 ap = aerial_perspective(in_rel);
    vec3 L = lit * ap.a + ap.rgb * frame.sun_illum.rgb;
    // Alpha: blended surfaces blend with their own; opaque ones clear the
    // HUD mask like the rest of the scene (blended ones leave it alone).
#ifdef HUD_GLASS
    out_color = vec4(min(L * exposure.pre_exposure, vec3(HDR_MAX)), COMBINER_ALPHA);
#else
    out_color = vec4(min(L * exposure.pre_exposure, vec3(HDR_MAX)),
                     mode == VIPER_ALPHA_BLEND ? base.a : 0.0);
#endif
    out_color = with_triangles(out_color);
}

#endif
