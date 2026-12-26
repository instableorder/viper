// Noise for the weather's clouds, all of it repeating after a whole number of cells.
#ifndef VIPER_CLOUDS_WEATHER_NOISE_GLSL
#define VIPER_CLOUDS_WEATHER_NOISE_GLSL

uint mix_bits(uint x) {
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    return x ^ (x >> 16);
}
uint cell_hash(ivec3 c, int seed) {
    return mix_bits(uint(c.x) + mix_bits(uint(c.y) + mix_bits(uint(c.z) + mix_bits(uint(seed)))));
}
ivec3 wrapped(ivec3 c, ivec3 cells) { return ivec3(mod(vec3(c), vec3(cells))); }

vec3 direction_of(uint h) {
    float z = float(h & 0xffffu) / 32767.5 - 1.0;
    float turn = float(h >> 16) * (6.2831853 / 65536.0);
    return vec3(sqrt(max(1.0 - z * z, 0.0)) * vec2(cos(turn), sin(turn)), z);
}

// Smooth, one bump to a cell, about -1..1.
float smooth_noise(vec3 p, ivec3 cells, int seed) {
    ivec3 c = ivec3(floor(p));
    vec3 f = p - vec3(c);
    vec3 e = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    float v[8];
    for (int k = 0; k < 8; ++k) {
        ivec3 o = ivec3(k & 1, k >> 1 & 1, k >> 2);
        v[k] = dot(direction_of(cell_hash(wrapped(c + o, cells), seed)), f - vec3(o));
    }
    vec4 x = mix(vec4(v[0], v[2], v[4], v[6]), vec4(v[1], v[3], v[5], v[7]), e.x);
    vec2 y = mix(x.xz, x.yw, e.y);
    return 1.5 * mix(y.x, y.y, e.z);
}

// Round caps side by side, one to a cell, with creases between them: 1 on top of one.
float caps(vec3 p, ivec3 cells, int seed) {
    ivec3 c = ivec3(floor(p));
    vec3 f = p - vec3(c);
    float nearest = 9.0;
    for (int k = 0; k < 27; ++k) {
        ivec3 o = ivec3(k % 3, k / 3 % 3, k / 9) - 1;
        uint h = cell_hash(wrapped(c + o, cells), seed);
        vec3 r = vec3(o) + vec3(h & 1023u, h >> 10 & 1023u, h >> 20 & 1023u) / 1023.0 - f;
        nearest = min(nearest, dot(r, r));
    }
    return 1.0 - nearest;
}

#endif
