// Physically based atmosphere after Hillaire, "A Scalable and Production
// Ready Sky and Atmosphere Rendering Technique" (EGSR 2020): transmittance
// and multiple-scattering tables, a sky-view table per frame and an aerial
// perspective volume per view. Lengths in km. The planet is a sphere of
// radius frame.atmo.x centred below the eye along the geodetic up, at the
// eye's ellipsoid height, which is accurate to metres over the theatre.
#ifndef VIPER_ATMOSPHERE_GLSL
#define VIPER_ATMOSPHERE_GLSL

#include "air_places.glsl"
#include "common.glsl"

// Earth's clear-sky constituents (per km), the usual reference values.
const vec3 RAYLEIGH_SCATTERING = vec3(5.802e-3, 13.558e-3, 33.1e-3);
const float RAYLEIGH_SCALE_HEIGHT = 8.0;
const float MIE_SCATTERING = 3.996e-3;
const float MIE_EXTINCTION = 4.40e-3;
const float MIE_SCALE_HEIGHT = 1.2;
const float MIE_G = 0.8;
const vec3 OZONE_ABSORPTION = vec3(0.650e-3, 1.881e-3, 0.085e-3);
const float MIST_SCATTERS = 0.97;  // of the light it takes

float bottom_radius() { return frame.atmo.x; }
float top_radius() { return frame.atmo.y; }

struct Medium {
    vec3 scattering;   // rayleigh + mie
    vec3 extinction;
    vec3 rayleigh;     // scattering parts, for the phase functions
    float mie;
    float mist;
};

Medium medium_at(float r) {
    float h = max(r - bottom_radius(), 0.0);
    float dr = exp(-h / RAYLEIGH_SCALE_HEIGHT);
    float dm = exp(-h / MIE_SCALE_HEIGHT) * frame.params.w;
    float doz = max(0.0, 1.0 - abs(h - 25.0) / 15.0);
    Medium m;
    m.rayleigh = RAYLEIGH_SCATTERING * dr;
    m.mie = MIE_SCATTERING * dm;
    m.mist = 0.0;
    m.scattering = m.rayleigh + vec3(m.mie);
    m.extinction = m.rayleigh + vec3(MIE_EXTINCTION * dm) + OZONE_ABSORPTION * doz;
    return m;
}

// As much mist as there is on average between two radii, 0..1: a step may be longer than the mist is high.
float mist_between(float r0, float r1, vec4 mist) {
    vec2 h = vec2(r0, r1) - bottom_radius();
    float full = mist.y;
    float ends = max(mist.z - full, 1e-3);
    vec2 over = clamp(h - full, 0.0, ends);
    vec2 below = min(h, vec2(full)) + over - over * over / (2.0 * ends);
    float way = h.y - h.x;
    return abs(way) > 2e-3 ? clamp((below.y - below.x) / way, 0.0, 1.0) : 1.0 - over.x / ends;
}

// The air at a radius, with the mist of a step of a ray from one radius to another.
Medium medium_on_step(float r, float r0, float r1, AirHere here) {
    Medium m = medium_at(r);
    if (here.mist.x > 0.0) {
        float mist = here.mist.x * mist_between(r0, r1, here.mist);
        m.mist = MIST_SCATTERS * mist;
        m.scattering += MIST_SCATTERS * mist;
        m.extinction += mist;
    }
    return m;
}

float rayleigh_phase(float c) { return 3.0 / (16.0 * PI) * (1.0 + c * c); }

float mie_phase(float c) {
    // Cornette-Shanks
    float g = MIE_G, g2 = g * g;
    float k = 3.0 / (8.0 * PI) * (1.0 - g2) / (2.0 + g2);
    return k * (1.0 + c * c) / pow(max(1.0 + g2 - 2.0 * g * c, 1e-4), 1.5);
}

// Light goes to and fro in mist, and much of it is no longer on its way ahead: with all of that the sun's
// side of the sky would burn out.
float mist_phase(float c) { return mix(mie_phase(c), 0.25 / PI, 0.6); }

// Of air, mie and mist.
vec3 air_phases(float c) { return vec3(rayleigh_phase(c), mie_phase(c), mist_phase(c)); }

// Distance along a ray from origin o (|o| = r) in direction d to a sphere
// of radius R: nearest positive hit, or -1.
float ray_sphere(vec3 o, vec3 d, float R) {
    float b = dot(o, d);
    float c = dot(o, o) - R * R;
    float disc = b * b - c;
    if (disc < 0.0) {
        return -1.0;
    }
    float s = sqrt(disc);
    float t0 = -b - s;
    float t1 = -b + s;
    if (t0 > 0.0) {
        return t0;
    }
    return t1 > 0.0 ? t1 : -1.0;
}

// Transmittance table parameterisation (Bruneton 2017): (r, mu) <-> uv.
vec2 transmittance_uv(float r, float mu) {
    float Rb = bottom_radius(), Rt = top_radius();
    float H = sqrt(Rt * Rt - Rb * Rb);
    float rho = sqrt(max(r * r - Rb * Rb, 0.0));
    float disc = r * r * (mu * mu - 1.0) + Rt * Rt;
    float d = max(0.0, -r * mu + sqrt(max(disc, 0.0)));
    float d_min = Rt - r;
    float d_max = rho + H;
    return vec2((d - d_min) / max(d_max - d_min, 1e-6), rho / H);
}

void transmittance_r_mu(vec2 uv, out float r, out float mu) {
    float Rb = bottom_radius(), Rt = top_radius();
    float H = sqrt(Rt * Rt - Rb * Rb);
    float rho = H * uv.y;
    r = sqrt(rho * rho + Rb * Rb);
    float d_min = Rt - r;
    float d_max = rho + H;
    float d = d_min + uv.x * (d_max - d_min);
    mu = d == 0.0 ? 1.0 : (H * H - rho * rho - d * d) / (2.0 * r * d);
    mu = clamp(mu, -1.0, 1.0);
}

// Transmittance from radius r along mu to the top of the atmosphere (0 if
// the ray meets the ground).
vec3 transmittance_to_top(float r, float mu) {
    float Rb = bottom_radius();
    float mu_horizon = -sqrt(max(1.0 - (Rb * Rb) / (r * r), 0.0));
    if (mu < mu_horizon) {
        return vec3(0.0);
    }
    return texture(transmittance_lut, transmittance_uv(r, mu)).rgb;
}

// Sun light reaching a point at radius r with sun cosine mu_s, softened
// over the sun's disc at the horizon.
vec3 sun_transmittance(float r, float mu_s) {
    float Rb = bottom_radius();
    float mu_horizon = -sqrt(max(1.0 - (Rb * Rb) / (r * r), 0.0));
    float t = smoothstep(mu_horizon - 0.0047, mu_horizon + 0.0047, mu_s);
    vec2 uv = transmittance_uv(r, max(mu_s, mu_horizon));
    return texture(transmittance_lut, uv).rgb * t;
}

vec3 multiscatter(float r, float mu_s) {
    vec2 uv = vec2(mu_s * 0.5 + 0.5, (r - bottom_radius()) / (top_radius() - bottom_radius()));
    return texture(multiscatter_lut, clamp(uv, vec2(0.0), vec2(1.0))).rgb;
}

// From far away in clear air a little green is left at the horizon: blue has been scattered out of it on the way, and of red
// hardly any was scattered to begin with. That is how it is, but pictures show less of it. So air sends the less green the
// more of its own `passed` lies before the eye (optical depth). Not mist: that would turn pink.
const float LESS_GREEN = 0.15;
Medium less_green(Medium m, float passed) {
    float less = LESS_GREEN * (1.0 - exp(-passed)) * m.rayleigh.g;
    m.rayleigh.g -= less;
    m.scattering.g -= less;
    return m;
}

// What a km of air sends along a ray, for a sun of illuminance 1. `phases`: air_phases for it. `height`: where it is for the
// shade of clouds (m).
vec3 air_lit(Medium m, float r, float mu_s, vec3 phases, float height, AirHere here) {
    vec3 sun_t = sun_transmittance(r, mu_s);
    vec3 ms = multiscatter(r, mu_s);
    vec3 straight = m.rayleigh * phases.x + vec3(m.mie * phases.y + 0.35 * m.mist * phases.z);
    // Under wide cloud the air is not in the sun: without this it would be a blue glow there.
    float low = here.shade.x * (1.0 - smoothstep(here.shade.y, here.shade.z, height));
    float high = here.shade.w * (1.0 - smoothstep(3800.0, 5600.0, height));
    if (low + high <= 0.0) {
        return straight * sun_t + m.scattering * ms;
    }
    float left = (1.0 - low) * (1.0 - high);
    // Between two closed decks light goes to and fro.
    float again = mix(1.0, frame.cloud_look.y, min(5.0 * high, 1.0));
    ms = mix(vec3(dot(ms, vec3(0.3, 0.5, 0.2))), ms, left);  // what comes through cloud is grey
    // Closed cloud leaves about a fifth, and that comes from all of its base, over a deck from below as well.
    // It is grey: air takes the blue out of sunlight, but the sky has put it back before.
    float around = height > here.shade.z ? mix(0.2, 1.0 / PI, here.taken) : 0.2;
    float through = dot(sun_t, vec3(0.3, 0.5, 0.2)) * max(mu_s, 0.0) * around;
    float direct = max(1.0 - 1.25 * low, 0.0) * max(1.0 - 1.25 * high, 0.0);
    return straight * sun_t * direct + m.scattering * (again * ms * left + through * max(again * left - direct, 0.0));
}

// In-scattered radiance and transmittance along a ray segment, raymarched.
// Sun illuminance 1; multiply by frame.sun_illum.rgb.
struct Scatter {
    vec3 radiance;
    vec3 transmittance;
};

// How far a km along a direction of the sky frame goes in the field, east and north (m).
vec2 field_way(vec3 d) {
    vec3 ecef = d * mat3(frame.sky_frame);
    return 1e3 * vec2(dot(ecef, frame.cloud_east.xyz), dot(ecef, frame.cloud_north.xyz));
}

// `o`: at the reference eye.
Scatter integrate(vec3 o, vec3 d, float t_max, vec3 sun, int steps) {
    bool misty = frame.mist.x > 0.0 || air_by_place();
    vec2 way = field_way(d);
    Scatter s;
    s.radiance = vec3(0.0);
    s.transmittance = vec3(1.0);
    float c = dot(d, sun);
    vec3 phases = air_phases(c);
    float dt = t_max / float(steps);
    float before = length(o);
    float passed = 0.0;
    for (int i = 0; i < steps; ++i) {
        float t = (float(i) + 0.5) * dt;
        float next = 0.0;
        if (misty) {
            // Mist lies low and near: short steps first.
            vec2 share = vec2(i, i + 1) / float(steps);
            vec2 ends = t_max * share * share;
            dt = ends.y - ends.x;
            t = 0.5 * (ends.x + ends.y);
            next = length(o + d * ends.y);
        }
        vec3 p = o + d * t;
        float r = max(length(p), bottom_radius() + 1e-3);
        vec3 up = p / length(p);
        float mu_s = dot(up, sun);
        AirHere here = air_here(frame.views[0].cloud_eye.xy + way * t);
        Medium m = medium_on_step(r, before, next, here);
        before = next;
        vec3 S = air_lit(less_green(m, passed), r, mu_s, phases, (r - bottom_radius()) * 1e3, here);
        passed += m.rayleigh.g * dt;
        vec3 step_t = exp(-m.extinction * dt);
        vec3 ext = max(m.extinction, vec3(1e-7));
        s.radiance += s.transmittance * (S - S * step_t) / ext;
        s.transmittance *= step_t;
    }
    return s;
}

// A direction (ECEF unit vector) in the sky frame at the reference eye:
// z up, the sun in the x-z plane (frame.sky_frame, built on the CPU).
vec3 sky_local(vec3 d) {
    return mat3(frame.sky_frame) * d;
}

// Sky-view table mapping: (azimuth from the sun, all round, elevation relative
// to the ground horizon) <-> uv, with more texels near the horizon and the sun,
// which is in the middle of the `wide` texels. The first and the last look away
// from it, both the same way.
vec2 skyview_uv(vec3 local_dir, float r, float wide) {
    float Rb = bottom_radius();
    float beta = acos(clamp(sqrt(max(r * r - Rb * Rb, 0.0)) / r, -1.0, 1.0));
    float el = asin(clamp(local_dir.z, -1.0, 1.0)) + beta;
    float v;
    if (el >= 0.0) {
        v = 0.5 + 0.5 * sqrt(el / (0.5 * PI + beta));
    } else {
        v = 0.5 - 0.5 * sqrt(-el / max(0.5 * PI - beta, 1e-4));
    }
    float az = atan(abs(local_dir.y), local_dir.x);  // 0 .. pi
    float across = 0.5 + 0.5 * (local_dir.y < 0.0 ? -1.0 : 1.0) * sqrt(az / PI);
    return vec2((0.5 + across * (wide - 1.0)) / wide, v);
}

// The direction of a texel of a table of this size.
vec3 skyview_dir(ivec2 p, vec2 size, float r) {
    vec2 uv = vec2(float(p.x) / (size.x - 1.0), (float(p.y) + 0.5) / size.y);
    float Rb = bottom_radius();
    float beta = acos(clamp(sqrt(max(r * r - Rb * Rb, 0.0)) / r, -1.0, 1.0));
    float el;
    if (uv.y >= 0.5) {
        float k = (uv.y - 0.5) * 2.0;
        el = k * k * (0.5 * PI + beta);
    } else {
        float k = (0.5 - uv.y) * 2.0;
        el = -k * k * (0.5 * PI - beta);
    }
    el -= beta;
    float from_sun = 2.0 * uv.x - 1.0;
    float az = sign(from_sun) * from_sun * from_sun * PI;
    return vec3(cos(el) * cos(az), cos(el) * sin(az), sin(el));
}

// Haze volume (aerial perspective), shared by every view: aligned with the
// sky frame at the reference eye, not with the screen, so a turn or a roll
// of the head does not change it. x and y are the sky-view table's mapping
// (azimuth from the sun, elevation from the horizon), slice k holds
// in-scattered radiance (rgb) and mean transmittance (a) from the eye to
// distance range * ((k + 0.5) / AP_SLICES)^2 (range: frame.atmo.w).
float ap_slice_distance(float k) {
    float w = (k + 0.5) / float(AP_SLICES);
    return frame.atmo.w * w * w;
}

// Haze between the reference eye and a point `rel` metres from it (the
// camera-relative position every scene shader has): rgb in-scattered
// radiance for a sun of illuminance 1, a transmittance.
vec4 aerial_perspective(vec3 rel) {
    float dist = length(rel);
    if (dist < 1e-3) {
        return vec4(0.0, 0.0, 0.0, 1.0);
    }
    vec2 uv = skyview_uv(sky_local(rel / dist), frame.atmo.z, float(textureSize(aerial_lut, 0).x));
    float w = sqrt(dist * 1e-3 / frame.atmo.w);
    vec4 ap = texture(aerial_lut, vec3(uv, w));
    // Inside the first slice: fade to no haze at the eye.
    float fade = clamp(w * float(AP_SLICES) * 2.0, 0.0, 1.0);
    return vec4(ap.rgb * fade, mix(1.0, ap.a, fade));
}

#endif
