// What clouds leave of the light on everything in the scene. The map is made by clouds_shade.comp:
// for a place at the clouds' base, along the way to the sun, what gets through all layers.
#ifndef VIPER_CLOUD_SHADE_GLSL
#define VIPER_CLOUD_SHADE_GLSL

#include "air_places.glsl"
#include "clouds_boxes.h"
#include "common.glsl"

layout(set = 0, binding = 9) uniform sampler3D cloud_shade_map;  // a layer for each box (clouds_boxes.h), or one

// `at`: metres in the field.
vec3 cloud_shade_at(vec2 at) {
    if (!air_in_boxes()) {
        return textureLod(cloud_shade_map, vec3(at / VIPER_CLOUDS_MAP_M, 0.5), 0.0).rgb;
    }
    vec2 off = abs(at - frame.views[0].cloud_eye.xy);
    float far = max(off.x, off.y);
    int box = box_of(far);
    float next = box_next(box, far);
    vec3 left = textureLod(cloud_shade_map, vec3(at / box_wide(box), (float(box) + 0.5) / float(VIPER_BOXES)), 0.0).rgb;
    if (next > 0.0) {
        left = mix(left, textureLod(cloud_shade_map, vec3(at / box_wide(box + 1), (float(box) + 1.5) / float(VIPER_BOXES)), 0.0).rgb, next);
    }
    return left;
}

struct CloudShade {
    float sun;     // of the sunlight, straight on
    float spread;  // of the sunlight on level ground, scattered about by the cloud
    float sky;     // of the light from the sky
    float haze;    // of the light on the air in front of it, beyond what the haze volume knows
};

// Where in the map the shade on a place is: xy as cloud_shade_at, z how far it is over the clouds' base (m).
// Even enough to be worked out at the corners of triangles. rel: ECEF metres from the first view's eye.
vec3 cloud_shade_place(vec3 rel) {
    if (frame.cloud_east.w <= 0.0) {
        return vec3(0.0);
    }
    ViewData v = frame.views[0];
    // As cloud_ray_at.
    float centre = frame.atmo.x * 1e3 + v.eye_up.w;
    float more = 2.0 * centre * dot(rel, v.eye_up.xyz) + dot(rel, rel);
    float radius = sqrt(centre * centre + more);
    float height = v.eye_up.w + more / (radius + centre);
    vec2 gone = vec2(dot(rel, frame.cloud_east.xyz), dot(rel, frame.cloud_north.xyz));
    vec2 eye = vec2(dot(v.eye_up.xyz, frame.cloud_east.xyz), dot(v.eye_up.xyz, frame.cloud_north.xyz)) * centre;
    vec2 at = v.cloud_eye.xy + gone - height / radius * (eye + gone);
    // Around the aircraft the clouds' base is not the same everywhere, and the map is one for the ground.
    float below = (air_in_boxes() ? air_here(at).shade.y : frame.cloud_sun.w) - height;
    at += frame.cloud_sun.xy * ((frame.cloud_sun.w - height) / frame.cloud_sun.z);
    return vec3(at, -below);
}

CloudShade cloud_shade_in(vec3 place) {
    if (frame.cloud_east.w <= 0.0) {
        return CloudShade(1.0, 0.0, 1.0, 1.0);
    }
    vec3 left = cloud_shade_at(place.xy);
    // The map holds for what is below the clouds. Higher up less and less of them is above.
    left = mix(left, vec3(1.0, 0.0, 1.0), smoothstep(0.0, 600.0, place.z));
    return CloudShade(left.r, left.g, left.b, max(left.b, min(frame.mist.w, 1.0)));
}

CloudShade cloud_shade(vec3 rel) { return cloud_shade_in(cloud_shade_place(rel)); }

#endif
