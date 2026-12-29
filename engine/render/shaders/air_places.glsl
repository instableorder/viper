// What clouds leave of the light on the air, and how much mist is in it: the same everywhere (the frame's
// numbers), or by place (clouds::air_over on the grid of clouds::places).
#ifndef VIPER_AIR_PLACES_GLSL
#define VIPER_AIR_PLACES_GLSL

#include "common.glsl"

layout(set = 0, binding = 10) uniform sampler2DArray air_places;  // the vectors of AirPlace, a layer for each

struct AirHere {
    vec4 shade;   // FrameUniforms::air_shade
    vec4 mist;    // FrameUniforms::mist
    float taken;  // of the light, what low clouds take away, whatever height it is seen from
    vec2 veils;   // x how much there is of the veils high above, over what the sky says, y how deep a grey sheet is up there
};

AirHere air_at_eye() { return AirHere(frame.air_shade, frame.mist, frame.cloud_north.w, vec2(1.0, 0.0)); }
bool air_by_place() { return frame.cloud_look.z > 0.0; }

// Whether the clouds lie in boxes around the aircraft (clouds_boxes.h).
bool air_in_boxes() { return frame.cloud_look.w > 0.0; }

// `at`: metres in the field (clouds::field_eye).
AirHere air_here(vec2 at) {
    if (!air_by_place()) {
        return air_at_eye();
    }
    vec2 place = at / (air_in_boxes() ? VIPER_AROUND_M : VIPER_WEATHER_TILE_M);
    vec4 rest = textureLod(air_places, vec3(place, 2.0), 0.0);
    return AirHere(textureLod(air_places, vec3(place, 0.0), 0.0), textureLod(air_places, vec3(place, 1.0), 0.0), rest.x, rest.yz);
}

#endif
