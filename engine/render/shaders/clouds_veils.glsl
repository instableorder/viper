// Veils of ice high over the weather's clouds: cirrus, cirrostratus, cirrocumulus. They are thin and
// far away, so each is one look at a map of how deep it is (clouds_veil.comp), taken for every pixel
// of the eye in the last step (clouds_upsample.frag), and one where it shades what lies below.
//
// Before this is included VEIL_MAP is the map, a sampler2DArray, and VEIL_LIST the vec4 array that says
// for each: x the height of its middle above the ellipsoid (m), y how thick it is (m), z its optical
// depth where the map is 1, 0 if there is none, w unused.
//
// The share of light that gets through by being scattered many times follows cloudyview
// (https://github.com/thomasdewitt/cloudyview, clouds.wgsl), Copyright (c) 2026 Thomas D. DeWitt, MIT
// License (engine/render/licenses/STEAM.txt).
#ifndef VIPER_CLOUDS_VEILS_GLSL
#define VIPER_CLOUDS_VEILS_GLSL
#include "air_places.glsl"

// What the weather at a place in the field makes of a veil: x how much there is of it, over what the sky says, y how deep a grey
// sheet is that comes in with the cirrostratus before a front.
vec2 veil_here(int kind, vec2 at) {
    if (!air_in_boxes()) {
        return vec2(1.0, 0.0);
    }
    vec2 much = textureLod(air_places, vec3(at / VIPER_AROUND_M, 2.0), 0.0).yz;
    return vec2(much.x, kind == VIPER_VEIL_CIRROSTRATUS ? much.y : 0.0);
}
// How deep it is there where its map holds `map`.
float veil_deep(int kind, vec2 here, float map) { return VEIL_LIST[kind].z * here.x * map + here.y * (0.55 + 0.9 * min(map, 1.0)); }

float veil_phase(float g, float c) {
    float g2 = g * g;
    return (1.0 - g2) / (12.5663706 * pow(max(1.0 + g2 - 2.0 * g * c, 1.0e-4), 1.5));
}

// What the veils leave of the sunlight on a place in the field, `at.z` above the ellipsoid. Most of
// what ice scatters goes almost straight on. `lod`: how coarse the map is read.
float veils_leave(vec3 at, vec3 to_sun, float lod) {
    float deep = 0.0;
    for (int i = 0; i < VIPER_VEILS; ++i) {
        float up = VEIL_LIST[i].x - at.z;
        if (VEIL_LIST[i].z > 0.0 && up > 0.0) {
            vec2 there = at.xy + to_sun.xy * (up / to_sun.z);
            vec2 here = veil_here(i, there);
            if (here.x + here.y > 0.002) {
                deep += veil_deep(i, here, textureLod(VEIL_MAP, vec3(there / VIPER_CLOUDS_MAP_M, float(i)), lod).r);
            }
        }
    }
    return exp(-0.45 * deep / max(to_sun.z, 0.12));
}
// And of all that light, for what they scatter mostly goes on down, too, only not straight: under a closed veil it is bright and
// white, not in the shade. `straight`: what veils_leave says.
float veils_let_through(float straight) { return 1.0 / (1.0 - 0.222 * log(max(straight, 1.0e-6))); }
// The same over a place in the field. Between a grey sheet and closed low cloud light goes to and fro, each sends back what it does not let
// through: it is far brighter there than under the sheet alone (as clouds::LightLeft::again).
float veils_let_through(float straight, vec2 at) {
    float through = veils_let_through(straight);
    if (!air_in_boxes()) {
        return through;
    }
    float below = 0.15 + 0.7 * textureLod(air_places, vec3(at / VIPER_AROUND_M, 2.0), 0.0).x;
    return through / (1.0 - (1.0 - through) * below);
}



struct VeilLight {
    vec3 sun;       // sunlight on a surface that faces the sun, up there
    vec3 from_sky;  // from a whole half of the view
    vec3 from_ground;
    float sun_height;  // sine
    float towards;     // cosine of the angle between the ray and the sun
};

// Light out of a veil `deep` straight through, for the share of the view it hides, over that share.
vec3 veil_lit(float deep, bool from_below, VeilLight light) {
    float slant = max(light.sun_height, 0.12);
    // Of what meets ice once half goes on within a degree or two and counts as not scattered (veils_leave). The rest is spread as by rough
    // crystals of all kinds: so the sun is a small bright disc behind a veil, in a sky that is about as bright all around it. The
    // ring of 22 degrees that smooth crystals add is mostly faint, and left out.
    float once = 0.07 * veil_phase(0.97, light.towards) + 0.12 * veil_phase(0.80, light.towards) + 0.28 * veil_phase(0.45, light.towards);
    vec3 direct = light.sun * (exp(-0.5 * deep / slant) * once);
    // Many times: what does not get through goes back up.
    float through = 1.0 / (1.0 + 0.13 * deep / slant);
    float many = (1.0 - exp(-deep / slant)) * (from_below ? through : 1.3 - through);
    // Behind a grey sheet the sun is a pale disc without an edge, the fainter the deeper it is. The sheet itself is as grey there as elsewhere.
    float off = degrees(acos(min(light.towards, 1.0)));
    float disc = from_below ? smoothstep(1.2, 2.5, deep) * 14.0 * exp(-0.22 * deep / slant - off * off / 0.9) : 0.0;
    vec3 spread = light.sun * (slant * many * 0.3183099 * (1.0 + disc));
    return direct + spread + (light.from_sky + light.from_ground) * 0.09;
}

#endif
