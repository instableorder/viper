// The clouds feature's shared shader code (features::kClouds, DR-56): the layer
// shell, the world-anchored dither and noise coordinates, density and lighting.
// include/viper/render/clouds.hpp has the same shell, dither and noise
// arithmetic in C++ (the unit tests pin that side down); keep them together.
//
// One layer between two heights above the ellipsoid, a shell around the
// planet sphere the atmosphere uses. Lengths in metres here (the atmosphere's
// are km). Positions are camera-relative ECEF (rel), as in every scene shader.
#ifndef VIPER_CLOUDS_GLSL
#define VIPER_CLOUDS_GLSL

#include "atmosphere.glsl"

layout(push_constant) uniform PushBlock {
    CloudsPush pc;
};

const float NOISE_TILE_M = 12000.0;  // clouds::kNoiseTileM
const float MAX_RANGE_M = 100000.0;  // clouds::kMaxRangeM
const float SIGMA_E = 0.04;          // extinction of density 1, per metre
const float NO_SURFACE = 1.0e7;      // distance stored where the scene target has no depth

// Roots of t^2 + 2 b t + c = 0 without cancelling: x = near, y = far.
vec2 stable_roots(float b, float c, float s) {
    float q = -(b + (b >= 0.0 ? s : -s));  // the larger root in magnitude
    float r = q != 0.0 ? c / q : q;
    return vec2(min(q, r), max(q, r));
}

// clouds::intersect_shell, first piece only: where a ray from the eye (height
// h_eye, up-cosine mu) is inside the shell. False if it never meets it. A ray
// that dips under the base and comes back up crosses the shell a second time;
// that piece can start well inside MAX_RANGE_M, so when it does we march
// straight through the hole (density is zero below the base) instead of
// dropping it.
bool shell_first_piece(float h_eye, float mu, float base, float top, out vec2 piece) {
    float rg = bottom_radius() * 1000.0;
    float centre = rg + h_eye;
    float b = centre * mu;
    float c_top = (h_eye - top) * (centre + rg + top);
    float disc_top = b * b - c_top;
    piece = vec2(0.0);
    if (disc_top < 0.0) {
        return false;
    }
    vec2 rt = stable_roots(b, c_top, sqrt(disc_top));
    if (rt.y <= 0.0) {
        return false;
    }
    float enter = max(rt.x, 0.0);
    float c_base = (h_eye - base) * (centre + rg + base);
    float disc_base = b * b - c_base;
    if (disc_base >= 0.0) {
        vec2 rb = stable_roots(b, c_base, sqrt(disc_base));
        if (rb.y > enter) {
            if (rb.x > enter) {
                piece = vec2(enter, min(rb.x, rt.y));
                return true;
            }
            // The base's far root is the second piece's entry. Within range,
            // march through the hole to the top exit; beyond it, start there.
            piece = rb.y < MAX_RANGE_M ? vec2(enter, rt.y) : vec2(max(rb.y, enter), rt.y);
            return true;
        }
    }
    piece = vec2(enter, rt.y);
    return true;
}

// Height above the ellipsoid of the point `rel` metres from the eye.
float height_at(ViewData v, vec3 rel) {
    float centre = bottom_radius() * 1000.0 + v.eye_up.w;
    vec3 p = v.eye_up.xyz * centre + rel;
    return v.eye_up.w + (2.0 * centre * dot(rel, v.eye_up.xyz) + dot(rel, rel)) / (length(p) + centre);
}

// Ray length per unit of view-axis distance for a pixel, so a depth (distance
// along the view axis) becomes a distance along the ray.
float ray_scale(ViewData v, vec2 ndc) {
    vec4 f = v.fov;
    vec2 xy = vec2(ndc.x * 0.5 * (f.x + f.y) + 0.5 * (f.y - f.x),
                   ndc.y * 0.5 * (f.z + f.w) + 0.5 * (f.w - f.z));
    return length(vec3(xy, 1.0));
}

// Distance along the ray to what the scene target holds there (NO_SURFACE: sky).
float surface_distance(float depth, float scale) {
    return depth > 0.0 ? pc.near_plane / depth * scale : NO_SURFACE;
}

// --- The world-anchored dither: clouds::dither_at, bit for bit --------------------------------
uvec3 pcg3d(uvec3 v) {
    v = v * 1664525u + 1013904223u;
    v.x += v.y * v.z;
    v.y += v.z * v.x;
    v.z += v.x * v.y;
    v ^= v >> 16u;
    v.x += v.y * v.z;
    v.y += v.z * v.x;
    v.z += v.x * v.y;
    return v;
}

// `rel`: a sample's camera-relative position; `distance`: how far it is; `pixel_angle`: the
// tangent one march pixel covers. Cells are about a pixel wide there, 1 m to 256 m.
float world_dither(ViewData v, vec3 rel, float distance, float pixel_angle) {
    int shift = findMSB(uint(clamp(distance * pixel_angle, 1.0, 256.0)));
    ivec3 world = ivec3(v.eye_x, v.eye_y, v.eye_z) + ivec3(floor(v.eye_rem.xyz + rel));
    uvec3 h = pcg3d(uvec3(world >> shift));
    return float(h.x >> 8u) * (1.0 / 16777216.0);
}

// --- Density ----------------------------------------------------------------------------------
layout(set = 1, binding = 1) uniform sampler3D noise_volume;  // clouds.hpp bake_noise, repeating

// clouds::noise_origin: this eye in noise tiles, a whole number of eight-tile
// periods (96 km) removed. Any whole number keeps the lookups anchored, so the
// rounding of the float division does not matter.
vec3 noise_origin(ViewData v) {
    const int wrap = int(8.0 * NOISE_TILE_M);
    ivec3 m = ivec3(v.eye_x, v.eye_y, v.eye_z);
    m -= wrap * ivec3(floor(vec3(m) / float(wrap)));
    return (vec3(m) + v.eye_rem.xyz) / NOISE_TILE_M;
}

vec3 eye_noise;  // noise_origin of the eye being marched, set before cloud_density

// Density 0..1 at `rel`, `h` metres above the ellipsoid.
float cloud_density(vec3 rel, float h) {
    float hf = (h - pc.layer.x) / pc.layer.y;
    if (hf <= 0.0 || hf >= 1.0) {
        return 0.0;
    }
    vec3 q = eye_noise + rel / NOISE_TILE_M;
    // Coverage varies over tens of kilometres: the lumps channel read at a fraction of the frequency.
    float weather = textureLod(noise_volume, q * 0.125 + 0.31, 0.0).g;
    float cover = clamp(pc.layer.z + (weather - 0.4) * 1.5, 0.0, 1.0);
    float profile = smoothstep(0.0, 0.12, hf) * smoothstep(1.0, 0.55, hf);
    // shape <= 1, so here the density below is 0 whatever it is: spare the fetch.
    if ((1.0 - cover) * 0.85 >= profile) {
        return 0.0;
    }
    float shape = textureLod(noise_volume, q, 0.0).r;
    float d = clamp((shape * profile - (1.0 - cover) * 0.85) * 2.5, 0.0, 1.0);
#ifdef CLOUDS_TARGET
    // Erosion: wisps and billows eat the edges, more where the cloud is thin.
    if (d > 0.0) {
        vec4 n = textureLod(noise_volume, q * 4.0, 0.0);
        float wisps = n.g * 0.5 + n.b * 0.3 + n.a * 0.2;
        d = clamp(d - (1.0 - wisps) * 0.35 * (1.0 - 0.5 * d), 0.0, 1.0);
    }
#endif
    return d;
}

// --- Light -----------------------------------------------------------------------------------
float henyey_greenstein(float g, float c) {
    float g2 = g * g;
    return (1.0 - g2) / (4.0 * PI * pow(max(1.0 + g2 - 2.0 * g * c, 1e-4), 1.5));
}

// A forward lobe and a back lobe; `k` narrows both (the multiple-scattering octaves).
float cloud_phase(float c, float k) {
    return mix(henyey_greenstein(0.8 * k, c), henyey_greenstein(-0.3 * k, c), 0.25);
}

#ifdef CLOUDS_TARGET
const int LIGHT_STEPS = 5;
#else
const int LIGHT_STEPS = 3;
#endif

// Optical depth from `rel` towards the sun, a few samples that double in length.
float sun_optical_depth(ViewData v, vec3 rel, vec3 sun) {
    float tau = 0.0;
    float len = 80.0;
    float at = 0.0;
    for (int i = 0; i < LIGHT_STEPS; ++i) {
        vec3 p = rel + sun * (at + 0.5 * len);
        tau += cloud_density(p, height_at(v, p)) * SIGMA_E * pc.layer.w * len;
        at += len;
        len *= 2.0;
    }
    return tau;
}

// The sun's scattering at a point: its phase function times what reaches it.
float sun_scatter(float tau, float c) {
#ifdef CLOUDS_TARGET
    // Wrenninge's multiple-scattering approximation: octaves that scatter less,
    // are attenuated less and are less forward-peaked.
    float sum = 0.0;
    float a = 1.0;
    float b = 1.0;
    float k = 1.0;
    for (int i = 0; i < 4; ++i) {
        sum += a * cloud_phase(c, k) * exp(-tau * b);
        a *= 0.5;
        b *= 0.5;
        k *= 0.5;
    }
    return sum;
#else
    return cloud_phase(c, 1.0) * exp(-tau);
#endif
}

#endif
