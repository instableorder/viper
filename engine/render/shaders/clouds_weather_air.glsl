// Simulated air (clouds_weather_pass.hpp). Cells as high as wide in a square that repeats sideways.
// Of a cell's velocity (cells per second) each part belongs to the face it is lowest on: x to its
// west face, y to its south face, z to its underside. Warmth (x, K of potential temperature, without
// what cloud water released) and water (y, g/kg, vapour and droplets) belong to its middle, and are
// stored less those of the air at rest at that height.
#ifndef VIPER_CLOUDS_WEATHER_AIR_GLSL
#define VIPER_CLOUDS_WEATHER_AIR_GLSL

layout(set = 0, binding = 10, std430) readonly buffer RestBlock {
    vec4 rest[];  // clouds::resting_air
};

layout(push_constant) uniform PushBlock {
    WeatherPush pc;
};

const float GRAVITY = 9.81;
const float LATENT_OVER_HEAT = 2.4876;  // K a g/kg of water warms the air by as it condenses

// At `level` cells above the lowest cell's underside.
vec4 rest_at(float level) {
    float l = clamp(level - 0.5, 0.0, float(rest.length() - 1));
    int i = min(int(l), rest.length() - 2);
    return mix(rest[i], rest[i + 1], l - float(i));
}

// Water beyond what the air can hold, as far as it makes droplets (g/kg); below 0: what is missing.
float cloud_water(vec2 air, vec4 at_rest) {
    float t = (at_rest.x + air.x) * at_rest.z;
    float e = 611.2 * exp(17.67 * (t - 273.15) / (t - 29.65));
    float holds = 622.0 * e / (at_rest.w - 0.378 * e);
    return (at_rest.y + air.y - holds) / (1.0 + 13476.0 * holds / (t * t));
}

// How hard the air is pushed up for being lighter than that at rest (m/s2).
float lift(vec2 air, vec4 at_rest) {
    float droplets = max(cloud_water(air, at_rest), 0.0);
    float warmer = air.x + LATENT_OVER_HEAT / at_rest.z * droplets;
    return GRAVITY * (warmer / 300.0 + 1e-3 * (0.61 * (air.y - droplets) - droplets));
}

#endif
