// What clouds leave of the light on the air, and how much mist is in it, by place (clouds::air_over on the grid
// of clouds::places). Without clouds it is the same everywhere: the frame's numbers.
#ifndef VIPER_AIR_PLACES_GLSL
#define VIPER_AIR_PLACES_GLSL

#include "common.glsl"

layout(set = 0, binding = 10) uniform sampler2DArray air_places;  // the vectors of AirPlace, a layer for each

struct AirHere {
    vec4 shade;   // FrameUniforms::air_shade
    vec4 mist;    // FrameUniforms::mist
    float taken;  // of the light, what low clouds take away, whatever height it is seen from
};

AirHere air_at_eye() { return AirHere(frame.air_shade, frame.mist, frame.cloud_north.w); }
bool air_by_place() { return frame.cloud_look.y > 0.0; }

// `at`: metres in the field (clouds::field_eye).
AirHere air_here(vec2 at) {
    if (!air_by_place()) {
        return air_at_eye();
    }
    vec2 place = at / VIPER_AROUND_M;
    return AirHere(textureLod(air_places, vec3(place, 0.0), 0.0), textureLod(air_places, vec3(place, 1.0), 0.0),
                   textureLod(air_places, vec3(place, 2.0), 0.0).x);
}

#endif
