// EXPERIMENT, see clouds_lab.glsl. boundary(), scatter() and integrate() of Cloud Lab's trace.glsl.
// Changed: rays skip what the map of clear air says is empty, steps grow with the distance, the noise
// is read as coarse as the pixels are, the sun and the sky are the simulator's. Left out: its motion,
// its beams in the air and its own sky.
#ifndef VIPER_CLOUDS_LAB_MARCH_GLSL
#define VIPER_CLOUDS_LAB_MARCH_GLSL
#include "clouds_lab.glsl"

// Its lamp and sky colours are made for its own film curve: these turn the simulator's into them.
const float LAB_SUN = 0.215;
const float LAB_SKY = 0.45;
const float LAB_GROUND = 0.07;

float lab_seen;  // width of a pixel here, units
vec3 lab_direct, lab_sky, lab_bounce;

vec4 noise3(vec3 p, float freq) {
    freq = lab_freq(freq);
    return textureLod(detail_volume, p * freq + LAB_OFFSET, log2(max(lab_seen * freq * LAB_CELLS, 1.0)));
}
vec2 lab_field(vec3 uv) {
    return textureLod(shape_volume, uv, log2(max(lab_seen / LAB_FIELD_CELL, 1.0))).rg;
}
vec4 lab_light(vec3 uv, float lod) { return textureLod(open_volume, uv, max(lod - .72, 0.)); }

float boundary(vec3 p, float d, bool fine) {
    vec4 a = noise3(p, 1.48);
    vec4 b = noise3(p + .047 / 3.84 * (a.brg - .5), 3.84);
    float ripple = .207 * cell(a) + .101 * (a.r - .5) + .096 * cell(b);
    if (fine) {
        vec4 c = noise3(p + .052 / 9.5 * (b.rab - .5), 9.5);
        ripple += .052 * cell(c) + .029 * (c.r - .5);
    }
    return d + LAB_EROSION * ripple;
}

float forwardPhase(float mu, float g) {
    float d = 1. + g * g - 2. * g * mu;
    return (1. - g * g) / (d * sqrt(d));
}

vec3 scatter(vec3 p, vec3 sun, float mu, float k, float phase) {
    vec3 span = vec3(LAB_TILE, LAB_TILE, LAB_HIGH);
    vec3 uv = lab_coord(p);
    vec3 dir = sun.xzy / span;
    // Resolve the first two hundred metres at the actual erosion frequency.
    vec3 nearP = p + .035 * sun;
    float d = lab_field(lab_coord(nearP)).r - .5;
    if (lab_seen < .05 && abs(d) < .28) d = boundary(nearP, d, false);
    float k1 = mask(d);
    float k2 = lab_field(uv + .128 * dir).g;
    vec4 cache = lab_light(uv + .205 * dir, 0.);
    float tau = (.014 * k + .063 * k1 + .128 * k2) * LAB_EXTINCTION + (1. / max(.022, cache.r) - 1.) / .24;
    float h = sat((p.y + .22) / 4.4);
    vec4 aperture = lab_light(uv, 0.);
    float openSky = aperture.g;
    // Successive orders have shorter effective optical paths and broader lobes.
    float beam = phase * exp(-tau);
    float multiple = (.406 + .103 * mu) * exp(-.32 * tau) + (.221 + .02 * mu) * exp(-.094 * tau) +
                     .068 * exp(-.034 * tau);
    // Irradiance from illuminated neighbours at two radii.
    vec4 local = lab_light(uv, 2.);
    vec4 wide = lab_light(uv + vec3(0., 0., .042 / LAB_HIGH), 3.6);
    float indirect = local.b * .31 + wide.b * .52;
    vec3 fill = lab_sky * (.038 + .095 * h + (.16 + .34 * h) * openSky) + lab_bounce * (.245 + .19 * (1. - h));
    fill += aperture.a * .24 * (lab_bounce * .76 + lab_direct * .041 + lab_sky * .092);
    vec3 reflected = lab_direct * (multiple + indirect) + fill;
    // In frontal light, a little headroom for surface relief. The original takes half of the light
    // away there; but with the sun behind the eye real clouds are at their brightest.
    float back = smoothstep(.03, .91, -mu);
    float relief = mix(.42, 1., openSky);
    float shoulder = mix(1., .75 + .3 * relief, back);
    return (lab_direct * beam + reflected) * shoulder;
}

// Where the ray is `t` units along it.
vec3 lab_at(CloudRay ray, float t) {
    vec3 at = cloud_ray_at(ray, t * LAB_UNIT_M);
    lab_seen = ray.spread * t;
    return vec3(at.x, at.z - CLOUDS_BASE_M, at.y) / LAB_UNIT_M - vec3(0., LAB_BASE_DOWN, 0.);
}

// How deep in cloud a point is, with all its detail; its density begins at LAB_SKIN.
const float LAB_SKIN = -.018;
float lab_depth(vec3 p) {
    float d = lab_field(lab_coord(p)).r - .5;
    return d < -.166 || d >= .39 ? d : boundary(p, d, true);
}

// Without the original's offsets by chance, which it averages over many frames: they shimmer in a
// headset. Instead a ray looks for the surface it has just crossed, and goes on from there in steps as
// short as the cloud is dense.
CloudMarch lab_march(CloudRay ray, CloudLight light, float start, float end) {
    CloudMarch seen = CloudMarch(vec3(0.0), 1.0, 0.0, 0.0);
    float mu = clamp(dot(ray_dir, frame.sun_dir.xyz), -1., 1.);
    vec3 sun = light.to_sun.xzy;
    lab_sky = LAB_SKY * light.from_sky;
    lab_bounce = LAB_GROUND * light.from_ground;
    lab_direct = vec3(0.0);
    bool unlit = true;
    float phase = .22 + .335 * forwardPhase(mu, .64) + .043 * forwardPhase(mu, .89) + .13 * forwardPhase(mu, -.28);
    float T = 1.;
    vec3 sum = vec3(0.);
    float t = start / LAB_UNIT_M;
    float bound = end / LAB_UNIT_M;
    float first = 0.;
    float before = t;  // the last point outside, and how far outside
    float before_d = -1.0;
    bool inside = false;
    float last_k = 0.;
    for (int i = 0; i < 400; ++i) {
        if (t >= bound || T < .004) break;
        float ds = .045 * (.55 + .45 * smoothstep(.0, .72, t) + .04 * t) + max(.0, t - 6.) * .004;
        vec3 p = lab_at(ray, t);
        if (!inside) {
            ivec3 c = ivec3(floor(lab_coord(p) * vec3(512.0, 512.0, 16.0)));
            c = ivec3(c.xy & 511, clamp(c.z, 0, 15));
            float clear = texelFetch(lanes, c, 0).r * 255.0 * 0.1 * LAB_CLEAR_CELL;
            if (clear > ds) {
                before = t;
                before_d = -1.0;
                t += clear;
                continue;
            }
        }
        float d = lab_depth(p);
        if (!inside) {
            if (d <= LAB_SKIN) {
                before = t;
                before_d = d;
                t += ds;
                continue;
            }
            if (t > before) {
                float low = before, high = t, low_d = min(before_d, LAB_SKIN - .001), high_d = d;
                for (int k = 0; k < 4 && high - low > .5 * lab_seen; ++k) {
                    float share = (LAB_SKIN - low_d) / (high_d - low_d);
                    float mid = mix(low, high, clamp(share, .15, .85));
                    float mid_d = lab_depth(lab_at(ray, mid));
                    if (mid_d > LAB_SKIN) {
                        high = mid;
                        high_d = mid_d;
                    } else {
                        low = mid;
                        low_d = mid_d;
                    }
                }
                t = mix(low, high, clamp((LAB_SKIN - low_d) / (high_d - low_d), 0., 1.));
                p = lab_at(ray, t);
                d = LAB_SKIN;
            }
            inside = true;
            last_k = mask(d);
            if (unlit) {
                lab_direct = LAB_SUN * cloud_sunlight(t * LAB_UNIT_M);
                unlit = false;
            }
        }
        float stride = max(min(ds, .012 + .45 * max(d - LAB_SKIN, 0.)), .8 * lab_seen);
        float next = min(t + stride, bound);
        p = lab_at(ray, next);
        d = lab_depth(p);
        float k = mask(d);
        float mean = .5 * (k + last_k);
        if (mean > .0002) {
            vec3 lit = scatter(p, sun, mu, k, phase);
            // Resolve depth inside saturated fog with a short near-field fade.
            float local = mean;
            if (next < 1.4) {
                vec4 eddy = noise3(p, .93);
                float wet = smoothstep(.12, .84, .62 * eddy.r + .38 * eddy.b);
                float nearFade = smoothstep(.16, 1.4, next);
                local *= mix(.024 + .14 * wet, 1., nearFade);
                lit *= mix(.54 + wet * .87, 1., nearFade);
            }
            float w = T * (1. - exp(-local * LAB_EXTINCTION * (next - t)));
            first += w * .5 * (t + next);
            sum += w * lit;
            T -= w;
            if (w > .002) seen.farthest = next * LAB_UNIT_M;
        }
        t = next;
        last_k = k;
        if (d <= LAB_SKIN) {
            inside = false;
            before = t;
            before_d = d;
            t += .5 * ds;
        }
    }
    seen.light = sum;
    seen.distance = first / max(1. - T, 1e-4) * LAB_UNIT_M;
    seen.transmittance = T * smoothstep(.004, .008, T);
    return seen;
}
#endif
