#version 460
#extension GL_GOOGLE_include_directive : require
// Sky where nothing else was drawn: the sky-view table plus the sun's disc.
#include "atmosphere.glsl"
#include "cloud_shade.glsl"

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_color;

// What stands in place of the sky under closed cloud, a: how closed it is where one looks. Such
// cloud hides the sky, except in a pixel that a far ridge covers in part: no cloud is laid over
// that, and the sky in it would draw a bright line along the ridge. So it looks like what is beside
// it: the clouds' underside, as bright as the light that comes from there, through all the haze
// before it.
vec4 under_closed(ViewData v, vec3 dir) {
    vec3 up = v.eye_up.xyz;
    float centre = bottom_radius() * 1e3 + v.eye_up.w;
    float to_base = max(frame.air_shade.y - v.eye_up.w, 0.0);
    float climb = dot(dir, up);
    float level = centre * climb;
    float t = sqrt(level * level + to_base * (2.0 * centre + to_base)) - level;
    vec2 along = vec2(dot(dir, frame.cloud_east.xyz), dot(dir, frame.cloud_north.xyz));
    // Overhead one sees through the smallest gap, near the horizon not even through broken cloud.
    float flat_on = 1.0 - smoothstep(0.02, 0.15, climb);
    float taken = air_here(v.cloud_eye.xy + t * along).shade.x;
    float closed = smoothstep(mix(0.80, 0.35, flat_on), mix(0.93, 0.65, flat_on), taken);
    if (closed <= 0.0) {
        return vec4(0.0);
    }
    CloudShade left = cloud_shade(dir * t);
    float sun_height = max(dot(up, frame.sun_dir.xyz), 0.0);
    vec3 from_sun = frame.sun_illum.rgb * sun_transmittance(centre * 1e-3, sun_height) * sun_height;
    vec3 underside = (sky_irradiance_at(up) * left.sky + from_sun * left.spread) / PI;
    vec4 haze = aerial_perspective(dir * t);
    return vec4(underside * haze.a + haze.rgb * frame.sun_illum.rgb, closed);
}

void main() {
    ViewData v = frame.views[gl_ViewIndex];
    vec3 dir = view_ray(v, in_ndc);
    vec3 sun = frame.sun_dir.xyz;
    float r = frame.atmo.z;
    mat3 to_local = mat3(frame.sky_frame);
    vec3 ld = to_local * dir;
    vec3 L = texture(skyview_lut, skyview_uv(ld, r, float(textureSize(skyview_lut, 0).x))).rgb;
    float c = dot(dir, sun);
    float cos_radius = frame.sun_dir.w;
    if (c > cos_radius - 2e-5 && ray_sphere(vec3(0.0, 0.0, r), ld, bottom_radius()) < 0.0) {
        float solid_angle = 2.0 * PI * (1.0 - cos_radius);
        float edge = smoothstep(cos_radius - 2e-5, cos_radius + 2e-5, c);
        L += transmittance_to_top(r, ld.z) * (edge / solid_angle);
    }
    if (c > 0.9) {
        // What eye and glass spread of it: bright close by, gone after some ten degrees.
        float off = degrees(acos(min(c, 1.0)));
        float glare =
            2.2 * exp(-off * off * 2.2) + 0.30 * exp(-1.1 * off) + 0.035 * exp(-0.28 * off);
        L += transmittance_to_top(r, max(ld.z, 0.0)) * glare * smoothstep(-0.02, 0.02, ld.z + 0.01);
    }
    vec3 seen = L * frame.sun_illum.rgb;
    if (air_in_boxes()) {
        vec4 closed = under_closed(v, dir);
        seen = mix(seen, closed.rgb, closed.a);
    }
    out_color = vec4(min(seen * exposure.pre_exposure, vec3(HDR_MAX)), 0.0);
}
