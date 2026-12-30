#version 460
#extension GL_GOOGLE_include_directive : require
// A fire on the ground and its smoke (src/fire_pass.hpp): one ray per pixel through the boxes around it
// that fire.vert has drawn. The smoke is a volume, so both eyes of a headset see the same one from where
// they are, and it stands still while the sim does.
//
// Its surface is that of fire_shape.h, pushed in and out by billows as wide as the smoke is there,
// which move up along its axis. Writes light and, as alpha, what the smoke hides (premultiplied), and the depth where
// the ray meets the first of it: each sample of the scene is tested against that.
#include "atmosphere.glsl"
#include "cloud_shade.glsl"
#include "fire.glsl"

layout(set = 1, binding = 0) uniform sampler3D billows;  // fires::bake_noise

layout(location = 0) flat in int in_box;
layout(depth_less) out float gl_FragDepth;
layout(location = 0) out vec4 out_color;

const int LOOKS = 44;  // the most places a ray looks at
const float CANOPY = 2.0;  // m from the eye: smoke does not come into the cockpit
const float SHOWN = 0.12;  // share of the picture after which the light is looked at again
const float EVEN = 0.5;  // of the noise, on average
const mat3 TURN = mat3(2.0, 2.0, -1.0, -1.0, 2.0, 2.0, 2.0, -1.0, 2.0) / 3.0;

// How deep (optical depth) one looks into the smoke right over the fire, across all of it.
const float DEEP_BLACK = 45.0;
const float DEEP_PALE = 14.0;
// Share of the light that smoke scatters and does not take.
const vec3 SCATTERS_BLACK = vec3(0.26, 0.24, 0.22);
const vec3 SCATTERS_PALE = vec3(0.965, 0.965, 0.97);

// Flames of 1,500 to 1,600 K, as bright as a black body is then (cd/m2, linear sRGB).
const vec3 FLAME_HOT = 14000.0 * vec3(2.45, 0.63, 0.06);
const vec3 FLAME_TIPS = 4000.0 * vec3(2.90, 0.40, 0.02);
// By night that is thousands of times too bright for the exposure, and white. So it gets no brighter
// in the picture than this: there flames are yellow, and smoke in their light is still darker.
const float FLAME_MOST = 5.0;

// The fire's numbers (Fire in shared.h).
float bend;
float highest;
float width;
float soot;
float reach;
float number;
vec4 moved;

// The wind is never quite steady: what has risen at another time has gone another way.
float swayed(float way) {
    float then = 2.0 * PI * (moved.z - way / SMOKE_RISES);
    float turn = 2.0 * PI * number;
    return SMOKE_SWAYS * way * (0.8 * sin(then / 160.0 + turn) + 0.2 * sin(then / 64.0 + 3.0 * turn));
}

// Which tile of noise fits smoke of a radius. Where that has grown to the next size both blend into
// each other.
struct Grain {
    float tile;    // m
    float aside;   // each size is read somewhere else: as they are, they would lie one on the other
    float part;    // of the next size
    float uneven;  // over that of a blend: together they are as uneven as each alone
};

Grain grain_of(float radius) {
    float size = clamp(log2(radius), SMOKE_SMALLEST, SMOKE_LARGEST - 1.0);
    float part = smoothstep(0.3, 0.7, fract(size));
    return Grain(SMOKE_TILE * exp2(floor(size)), 0.37 * floor(size), part, inversesqrt(part * part + (1.0 - part) * (1.0 - part)));
}

// The noise at a place for billows `smaller` times smaller than the smoke's own, no finer than `finest`
// metres.
float noise_of(vec3 at, Grain grain, float smaller, float finest) {
    float tile = grain.tile / smaller;
    vec3 q = TURN * at / tile;
    float lod = log2(max(finest * SMOKE_NOISE / tile, 1.0e-3));
    if (grain.part <= 0.0) {
        return textureLod(billows, q + grain.aside, lod).r;
    }
    float next = textureLod(billows, 0.5 * q + grain.aside + 0.37, lod - 1.0).r;
    if (grain.part >= 1.0) {
        return next;
    }
    return EVEN + grain.uneven * (mix(textureLod(billows, q + grain.aside, lod).r, next, grain.part) - EVEN);
}

// A place seen from the axis of the smoke.
struct Place {
    vec3 at;       // m: along the axis, to its left, over it
    float radius;  // of the smoke there (m)
    vec3 ahead;    // where the axis goes there, in the fire's axes
    vec3 over;     // and what is over it
};

Place place_of(vec3 p) {
    float h = smoke_nearest(bend, p.x, max(p.z, 0.0));
    float way = smoke_way(bend, h);
    float leans = 2.0 * bend * h;
    float unit = inversesqrt(1.0 + leans * leans);
    Place here;
    here.ahead = unit * vec3(leans, 0.0, 1.0);
    here.over = unit * vec3(-1.0, 0.0, leans);
    vec3 off = p - vec3(bend * h * h, swayed(way), h);
    here.at = vec3(way + dot(off, here.ahead), off.y, dot(off, here.over));
    here.radius = smoke_radius(width, way);
    return here;
}

vec3 moving(vec3 at, float by) { return vec3(at.x - by, at.yz); }

// How far inside the smoke a place is, in radii: below 0 outside.
float within(vec3 at, float radius, float billow) {
    return 1.0 - length(at.yz) / radius + SMOKE_BILLOWS * (billow - EVEN);
}

// Over which part of its radius the smoke's rim is thin: crisp over the fire, washed out far away. It
// is never less than two pixels wide, or it would flicker.
float rim(Place here, float finest) {
    float thin = mix(mix(0.35, 0.10, soot), 0.9, smoothstep(0.0, 0.7, here.at.x / reach));
    return max(thin, 2.0 * finest / here.radius);
}

// Extinction inside the smoke (per metre): it is spread over an ever larger cross section, and
// there is none beyond its end and where clouds begin.
float thickness(float way, float height) {
    float first = 0.5 * width;
    float radius = smoke_radius(width, way);
    float deep = mix(DEEP_PALE, DEEP_BLACK, soot);
    return deep * first / (2.0 * radius * radius) * (1.0 - smoothstep(0.3, 1.0, way / reach)) *
           (1.0 - smoothstep(highest - 200.0, highest, height));
}

// Optical depth from a place towards the sun, in three looks that lie farther and farther apart.
// `deep`: that of the smoke there, over its radius. Between lit and dark it goes as slowly as light
// does that is scattered about: with the smoke's crisp rim each billow would be either, in patches.
float shaded(Place here, Grain grain, vec3 sun, float deep, float finest) {
    const vec3 far = vec3(0.14, 0.48, 1.4);  // radii
    const vec3 wide = vec3(0.28, 0.50, 1.6);
    vec3 towards = here.radius * vec3(dot(sun, here.ahead), sun.y, dot(sun, here.over));
    float met = 0.0;
    for (int k = 0; k < 3; ++k) {
        vec3 there = here.at + far[k] * towards;
        float radius = smoke_radius(width, max(there.x, 0.0));
        float billow = noise_of(moving(there, moved.x), grain, 1.0, finest + 0.05 * radius);
        met += wide[k] * clamp(1.8 * within(there, radius, billow) + 0.1, 0.0, 1.0);
    }
    return met * deep;
}

// How far outside of where there may be flames a place is (m), below 0 inside.
float from_flames(vec3 p) {
    return max(length(p.xy) - FLAMES_OUT * width, p.z - FLAMES_UP * width);
}

// How far inside flames a place is: below 0 outside. `grain`: that of the fire's width.
float in_flames(vec3 p, Grain grain, float finest) {
    float up = max(p.z, 0.0) / width;
    float aside = length(p.xy) / width;
    float left = 4.0 * min(FLAMES_OUT - aside, FLAMES_UP - up);
    float inside = 0.85 - 1.7 * aside * aside - up * mix(1.15, 0.62, soot);  // low ones at the rim
    const float most = 0.9;  // that noise adds, but for the rarest places
    if (min(inside + most, left) <= 0.0) {
        return -1.0;
    }
    // What burns is not round, and tongues are longer than wide.
    float ragged = noise_of(vec3(0.0, p.xy), grain, 1.0, finest);
    float tongues = noise_of(vec3(0.5 * p.z - moved.y, p.xy), grain, 4.0, finest);
    return min(inside + 0.7 * (ragged - EVEN) + 1.5 * (tongues - EVEN), left);
}

// A step inside: the thinner and softer the smoke, the longer.
float stride_in(Place here, float finest, int look) {
    float thin = smoothstep(0.0, 0.5, here.at.x / reach);
    return max(mix(0.08, 0.17, thin) * here.radius, finest) * (1.0 + 0.03 * float(look));
}

float henyey_greenstein4(float g, float c) {  // 1 on average over all directions
    float g2 = g * g;
    return (1.0 - g2) / pow(max(1.0 + g2 - 2.0 * g * c, 1.0e-4), 1.5);
}

void main() {
    ViewData v = frame.views[gl_ViewIndex];
    // How wide a pixel is a metre away, or the block of them that is shaded at once.
    float pixel = (v.fov.x + v.fov.y) * v.viewport.z * fwidth(gl_FragCoord.x);
    mat3 axes = fire_axes();
    vec3 from = eye_from_reference(v);
    vec3 dir = view_ray(v, gl_FragCoord.xy * v.viewport.zw * 2.0 - 1.0);
    vec3 eye = (from - pc.origin.xyz) * axes;
    vec3 d = dir * axes;
    float t = 1.0e9;
    float end = 0.0;
    int box = -1;  // the first on the ray
    vec3 box_eye = eye * box_axes();
    vec3 box_d = d * box_axes();
    vec3 inverse = 1.0 / mix(box_d, vec3(1.0e-6), lessThan(abs(box_d), vec3(1.0e-6)));
    for (int k = 0; k < VIPER_FIRE_BOXES; ++k) {
        vec3 a = (fires[pc.fire].low[k].xyz - box_eye) * inverse;
        vec3 b = (fires[pc.fire].high[k].xyz - box_eye) * inverse;
        vec3 near = min(a, b);
        vec3 far = max(a, b);
        float enters = max(max(near.x, near.y), max(near.z, CANOPY));
        float leaves = min(min(far.x, far.y), far.z);
        if (enters < leaves) {
            box = enters < t ? k : box;
            t = min(t, enters);
            end = max(end, leaves);
        }
    }
    if (box != in_box) {
        discard;  // one of them does all of the ray
    }
    bend = fires[pc.fire].along.w;
    highest = fires[pc.fire].up.w;
    width = fires[pc.fire].look.x;
    soot = fires[pc.fire].look.y;
    reach = fires[pc.fire].look.z;
    number = fires[pc.fire].look.w;
    moved = fires[pc.fire].moved;
    vec3 sun = frame.sun_dir.xyz * axes;

    vec3 scatters = mix(SCATTERS_PALE, SCATTERS_BLACK, soot * soot);
    float again = 0.8 * scatters.g;  // of light that has met smoke once and meets it again
    float towards_sun = dot(d, sun);
    float phase = mix(henyey_greenstein4(0.65, towards_sun), henyey_greenstein4(-0.2, towards_sun), 0.35);

    float through = 1.0;
    float first = -1.0;
    float distance_sum = 0.0;
    vec4 lit = vec4(0.0);  // of the light from the sun, the sky, the ground, and the fire
    vec3 flame = vec3(0.0);
    Grain of_flames = grain_of(width);
    vec2 outside = vec2(t, -1.0);  // the last place outside, and how far that is from smoke
    bool in_it = false;
    bool tried = false;  // to find the surface
    float stride = 0.0;
    float shown = 1.0;  // since the light was last looked at
    float from_sun = 0.0;
    for (int i = 0; i < LOOKS && t < end; ++i) {
        // Inside, in the middle of each step.
        float look = in_it ? t + 0.5 * stride : t;
        vec3 p = eye + d * look;
        Place here = place_of(p);
        float aside = length(here.at.yz) - SMOKE_ENDS * here.radius;
        float gap = min(aside, from_flames(p));
        if (gap > 0.0) {
            in_it = false;
            tried = false;
            outside = vec2(look, -gap / here.radius - 0.3);
            t = look + max(0.85 * gap, 0.12 * here.radius);
            continue;
        }
        float finest = pixel * look;
        Grain grain = grain_of(here.radius);
        float billow = noise_of(moving(here.at, moved.x), grain, 1.0, finest);
        float deep_in = aside > 0.0 ? -0.1 - aside / here.radius : within(here.at, here.radius, billow);
        float burns = in_flames(p, of_flames, finest);
        float inside = max(deep_in, burns);
        if (inside <= 0.0) {
            tried = tried && !in_it;
            in_it = false;
            outside = vec2(look, inside);
            // The longer it takes a ray to get by, the less closely it looks: else those along the
            // smoke's surface would not come to an end.
            t = look + max(-0.7 * inside * here.radius, max(0.045 * exp2(0.12 * float(i)) * here.radius, finest));
            continue;
        }
        if (!in_it) {
            // Steps begin right at the surface. If they began wherever a ray has got to, each would
            // see it another way than the one beside it, and in each frame.
            t = mix(outside.x, look, outside.y / (outside.y - inside));
            if (!tried && look - t > 0.02 * here.radius) {
                tried = true;
                continue;
            }
            in_it = true;
            shown = 1.0;  // the light on one billow says nothing about the next one behind it
            stride = min(stride_in(here, finest, i), end - t);
            continue;
        }
        float whole = thickness(max(here.at.x, 0.0), p.z);
        // Flames burn what will be smoke over them.
        float smoke = whole * smoothstep(0.0, rim(here, finest), deep_in) *
                      smoothstep(0.1, 0.9, p.z / width + 0.6 * (billow - EVEN));
        float burning = 5.0 / width * smoothstep(0.0, 0.22, burns);
        float sigma = smoke + burning;
        float step_through = exp(-sigma * stride);
        float weight = through * (1.0 - step_through);
        if (weight > 0.0) {
            first = first < 0.0 ? t : first;
            float share = smoke / sigma;
            // Smoke scatters most light ahead, so that gets deeper into it than one sees.
            float deep = min(whole * here.radius, 9.0);
            if (smoke > 0.0 && shown > SHOWN) {
                shown = 0.0;
                float tau = shaded(here, grain, sun, deep, finest);
                from_sun = phase * exp(-tau);
                float part = again;
                for (int k = 0; k < 3; ++k) {
                    tau *= 0.5;
                    from_sun += part * exp(-tau);
                    part *= again;
                }
            }
            shown += weight * share;
            // Hardly any light from all around gets into clefts.
            float open = exp(-0.35 * deep * max(deep_in, 0.0)) * clamp(1.5 * billow, 0.25, 1.0);
            float upper = 0.5 + 0.5 * here.at.z * here.over.z / max(length(here.at.yz), 1.0e-3);
            float glows = exp(-max(p.z, 0.0) / (0.8 * width));
            lit += weight * share * vec4(from_sun / (4.0 * PI), vec2(upper, 1.0 - upper) * open / PI, glows);
            flame += weight * (1.0 - share) * mix(FLAME_TIPS, FLAME_HOT, smoothstep(0.1, 0.8, burns));
            distance_sum += weight * look;
        }
        through *= step_through;
        if (through < 0.015) {
            through = 0.0;
            break;
        }
        t += stride;
        stride = min(stride_in(here, finest, i), end - t);
    }
    float hidden = 1.0 - through;
    if (hidden < 0.003 || first < 0.0) {
        discard;
    }

    vec3 rel = from + dir * (distance_sum / hidden);
    vec3 p = v.eye_up.xyz * (bottom_radius() + v.eye_up.w * 1.0e-3) + rel * 1.0e-3;
    float r = length(p);
    CloudShade cloud = cloud_shade(rel);
    vec3 sunlight = frame.sun_illum.rgb * sun_transmittance(r, dot(p / r, frame.sun_dir.xyz));
    vec3 above = sky_irradiance_at(fires[pc.fire].up.xyz) * cloud.sky + sunlight * max(sun.z, 0.0) * cloud.spread;
    vec3 below = sky_irradiance_at(-fires[pc.fire].up.xyz) * cloud.sky;
    float more = 1.0 / (1.0 - again);  // light from around meets smoke more than once, too
    vec3 glow = flame + 0.10 * lit.w * scatters * FLAME_TIPS;
    glow *= min(1.0, FLAME_MOST / (FLAME_HOT.r * exposure.pre_exposure));
    vec3 light = glow + scatters * (lit.x * sunlight * cloud.sun + 0.5 * more * (lit.y * above + lit.z * below));
    vec4 ap = aerial_perspective(rel);
    light = light * ap.a + ap.rgb * frame.sun_illum.rgb * cloud.haze * hidden;
    out_color = vec4(min(light * exposure.pre_exposure, vec3(HDR_MAX)), hidden);
    vec4 clip = v.view_proj * vec4(from + dir * first, 1.0);
    gl_FragDepth = clip.z / clip.w;
}
