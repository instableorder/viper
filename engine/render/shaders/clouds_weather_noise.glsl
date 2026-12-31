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
// In whole numbers: a GPU's division of a number by itself may come out a hair under 1, and then the last cell would not be the
// first again: a straight cut through the clouds where the field repeats. `c` may be a little below 0. `cells`: in one
// square of VIPER_WEATHER_TILE_M; after SQUARES of those along the ground all of it repeats.
#ifndef SQUARES
#define SQUARES 1
#endif
ivec3 wrapped(ivec3 c, ivec3 cells) {
    cells.xy *= SQUARES;
    return (c + 4 * cells) % cells;
}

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
// The same over the ground, `place` in squares: `cells` bumps to a square, whole numbers, or it would not repeat after
// the last. `slice`: which cut through them, for more than one of the same size.
float bumps(vec2 place, vec2 cells, float slice, int seed) { return smooth_noise(vec3(place * cells, slice), ivec3(ivec2(cells), 64), seed); }

// Domes side by side, about one to a cell, with narrow creases where they meet: 1 on top, some -1.2 in the
// creases.
float domes(vec3 p, ivec3 cells, int seed) {
    ivec3 c = ivec3(floor(p));
    vec3 f = p - vec3(c);
    float least = 9.0;
    for (int k = 0; k < 27; ++k) {
        ivec3 o = ivec3(k % 3, k / 3 % 3, k / 9) - 1;
        uint h = cell_hash(wrapped(c + o, cells), seed);
        vec3 r = vec3(h & 1023u, h >> 10 & 1023u, h >> 20 & 1023u) / 1023.0;
        vec3 way = vec3(o) + 0.15 + 0.7 * r - f;
        // Not all as wide.
        least = min(least, dot(way, way) * mix(0.75, 1.5, fract(7.0 * r.x + 3.0 * r.y)));
    }
    return max(1.0 - 3.0 * least, -1.2);
}

// Where clouds grow, 1, and where the air lies still, 0: regions of some kilometres, longer along the
// wind. `growth`: the share of the sky they take.
float growing(vec3 at, float growth, int seed) {
    const ivec2 cells = ivec2(4, 9);
    vec2 place = at.xy / VIPER_WEATHER_TILE_M;
    float n = bumps(place, vec2(cells), 0.4, seed + 300) +
              0.5 * bumps(place, vec2(2 * cells), 0.7, seed + 301);
    // What this share of the noise lies above: it is spread about like a bell curve.
    float edge = 2.06 * (pow(1.0 - growth, 0.14) - pow(growth, 0.14));
    return smoothstep(edge - 0.18, edge + 0.18, n);
}

#endif
