// The march through the weather's clouds (clouds_weather.glsl), in place of march_clouds
// (clouds_ray.h) and with its light.
#ifndef VIPER_CLOUDS_WEATHER_MARCH_GLSL
#define VIPER_CLOUDS_WEATHER_MARCH_GLSL
#include "clouds_weather.glsl"

layout(set = 1, binding = 1) uniform sampler3D soft_volume;  // in place of the other fields' map
layout(set = 1, binding = 12) uniform sampler2DArray veil_map;
layout(set = 1, binding = 11, std140) uniform WeatherFarBlock {
    CloudsFar veiled;
};
#define VEIL_MAP veil_map
#define VEIL_LIST veiled.veils
#include "clouds_veils.glsl"

// Of light that falls on a cloud from all around, what goes to the eye: nearly all, evenly spread.
const float WEATHER_ALL_ROUND = 0.9 / 6.2831853;

// Hardly anywhere does the water change by more than this over a metre (g/kg): from how dry a place
// is follows how far it is to the next cloud at least.
const float WEATHER_STEEPEST = 0.03;

// March pixels to a sample: what is smaller is drawn as a soft rim, or it would shimmer when the head
// turns.
const float WEATHER_CALM = 1.6;

struct WeatherPoint {
    float excess;  // water beyond what the air can hold (g/kg), without the smallest eddies
    float fray;    // how much those change it
};

// `ray.eye` counts heights from the ellipsoid, the field from the clouds' base.
vec3 weather_ray_at(CloudRay ray, float t) {
    vec3 at = cloud_ray_at(ray, t);
    return vec3(at.xy, at.z - CLOUDS_BASE_M);
}

// `foot`: the metres a sample stands for.
WeatherPoint weather_body(vec3 at, float foot) {
    // No coarser than this, or flat banks are thinner than a voxel is high.
    float lod = min(log2(max(foot / veiled.air.y, 1.0)), 2.0);
    vec2 f = textureLod(shape_volume, weather_place(veiled.air, at), lod).xy;
    return WeatherPoint(weather_excess(f.x) - weather_no_storm(veiled.air, at), weather_fray(f.y));
}

// With the smallest eddies, as far as they are not smaller than a sample.
float weather_detailed(vec3 at, WeatherPoint p, float foot) {
    // Deep in a cloud and far from one they change nothing that shows.
    float shows = 1.0 - smoothstep(0.5, 1.0, abs(p.excess) / (WEATHER_NOISE_MOST * p.fray + 1.0e-6));
    if (foot > veiled.air.y || shows <= 0.0) {
        return p.excess;
    }
    float tile_m = VIPER_WEATHER_NOISE_VOXELS * veiled.air.y;
    float lod = log2(max(foot * (float(VIPER_WEATHER_NOISE_SIZE) / tile_m), 1.0));
    float eddies = 2.0 * textureLod(detail_volume, at / tile_m, lod).r - 1.0;
    return p.excess + shows * p.fray * WEATHER_NOISE_MOST * eddies;
}

// The droplets there, g/kg.
float weather_droplets(vec3 at, WeatherPoint p, float foot) {
    return weather_water(weather_detailed(at, p, foot), weather_unseen(veiled.air, p.fray, foot));
}

// Around here, over some 160 m.
float weather_wide(vec3 at) { return weather_excess(textureLod(shape_volume, weather_place(veiled.air, at), 3.0).x); }

// Patches of low cloud under a closed sheet get light only from its base, and send back or let through half of
// it: they are darker than the sheet. A closed deck is not, it sends nearly all back.
float weather_hung(vec3 at) {
    float sheet = smoothstep(0.0, 0.5, 1.0 - frame.cloud_east.w) * (1.0 - smoothstep(0.4, 0.8, frame.cloud_north.w));
    return at.z < veiled.air.z ? mix(1.0, 0.42, sheet) : 1.0;
}

// `ahead`: of light that droplets hardly turn aside, what goes to the eye. It makes the sun a bright patch
// in a thin sheet.
// `many`: 1 where a pixel holds many heads of a thin sheet, one behind the other: it shows their mean, not
// whichever is hit, or far sheets are full of specks.
vec3 weather_lit(vec3 at, WeatherPoint p, float foot, vec3 sunlight, CloudLight light, float ahead, float many) {
    vec3 to_sun = light.to_sun;
    // What the smallest eddies hide from the sun is only looked up near by; light wanders in a cloud
    // and washes out small shadows.
    WeatherPoint far_off = weather_body(at + 62.0 * to_sun, max(foot, 15.0));
    vec3 next = at + 16.0 * to_sun;
    float tau = 32.0 * weather_droplets(next, weather_body(next, foot), foot) +
                60.0 * weather_water(far_off.excess, weather_unseen(veiled.air, far_off.fray, max(foot, 30.0)));
    tau *= WEATHER_LIGHT_EXTINCTION;
    tau = mix(tau, 1.5, many);
    vec2 far = textureLod(sun_depth, weather_light_place(veiled.air, at + 92.0 * to_sun), 0.0).rg;
    tau += far.r;
    vec2 open = textureLod(open_volume, weather_light_place(veiled.air, at), 0.0).xy;
    // Less than for the cumulus of balls: with all of it a sunlit face would send back more light than
    // falls on it.
    float glow = 0.35 * CLOUD_GLOW * exp(-light.glow_fade * tau);
    // On a crest more of what is around is clear air, in a crease more of it is cloud.
    float around = weather_wide(at);
    // Where light only comes through a lid of cloud it is the other way round: that is even, and what is small
    // hides some of it from itself.
    float lid = 1.0 - smoothstep(0.15, 0.40, open.x);
    float crest = mix(mix(1.1, 0.65, smoothstep(-0.6, 0.6, around)), mix(0.6, 0.8, smoothstep(-0.5, 0.3, around)), lid);
    open.x *= mix(crest, 0.88, many);
    // Where the water gets less towards the sun, the cloud faces it. A face that is turned away gets
    // its light at a flat angle, small ones and, more so, whole flanks.
    float faces = clamp(0.8 * (p.excess - far_off.excess) + 0.8 * (around - weather_wide(at + 260.0 * to_sun)), -1.0, 1.0) * (1.0 - many);
    float turned = faces > 0.0 ? mix(0.8, 1.0, faces) : mix(0.8, 0.35, -faces);
    sunlight *= veils_leave(vec3(at.xy, at.z + CLOUDS_BASE_M), to_sun, 2.0);
    // What gets through a wide cloud has been scattered so often that it comes from everywhere: it gets
    // less far more slowly than a beam does (two-stream; after cloudyview, see clouds_veils.glsl).
    float diffused = to_sun.z * (1.0 - exp(-0.35 * tau)) / (1.0 + 0.24 * tau) * 0.3183099;
    // Between clouds light goes to and fro: what comes from around is less blue than the sky, and grey where
    // all of it has come through cloud. In a valley there is some from its other side, under a deep cloud
    // there is not.
    float from_around = max(open.x, min(0.26, 1.5 * open.x));
    float grey = mix(0.95, 0.45, smoothstep(0.08, 0.30, open.x));
    // On that long way it mixes with that from the sky, and water takes a little of the red.
    vec3 long_way = mix(sunlight * vec3(0.82, 0.97, 1.12), vec3(dot(sunlight, vec3(0.3, 0.5, 0.2))) * vec3(0.97, 1.0, 1.03), 0.6);
    float hung = weather_hung(at);
    // The ground under closed cloud is lit by what gets through that.
    float ground_lit = mix((1.0 - frame.cloud_north.w) * frame.cloud_east.w, 1.0, far.g);
    return sunlight * (vec3((cloud_scattered(light.phase, tau) + glow) * turned + ahead * exp(-0.55 * tau))) + long_way * (diffused * hung) +
           (mix(light.from_sky, vec3(dot(light.from_sky, vec3(0.3, 0.5, 0.2))), grey) * (2.2 * from_around * hung) + light.from_ground * (0.5 * open.y * ground_lit)) * WEATHER_ALL_ROUND;
}

// How far it is from here to the next cloud (x) and to the next moist air (y), whatever the direction.
vec2 weather_clear(vec3 at) {
    vec3 cells = vec3(VIPER_WEATHER_CLEAR_SIZE, VIPER_WEATHER_CLEAR_SIZE, VIPER_WEATHER_CLEAR_LAYERS);
    ivec3 c = ivec3(floor(weather_place(veiled.air, at) * cells));
    c.xy &= VIPER_WEATHER_CLEAR_SIZE - 1;
    c.z = clamp(c.z, 0, VIPER_WEATHER_CLEAR_LAYERS - 1);
    float moist = veiled.turn.w > 0.0 ? texelFetch(lanes, c + ivec3(0, 0, VIPER_WEATHER_CLEAR_LAYERS), 0).r : 1.0;
    return vec2(texelFetch(lanes, c, 0).r, moist) * VIPER_WEATHER_CLEAR_M;
}

// Air that holds nearly as much water as it can is not clear: very thin cloud lies round the others and
// in the gaps of their layer, soft and without a rim. Of light, the share it takes over a metre.
float weather_soft(vec3 at, float lod) {
    float there = textureLod(soft_volume, weather_place(veiled.air, at), lod).r;
    return veiled.turn.w * there * clamp(1.0 - weather_no_storm(veiled.air, at) / WEATHER_MOIST, 0.0, 1.0);
}

// Light out of that. It hardly shades itself, but lies in the shade of clouds, and white ones all around
// light it from the side.
vec3 weather_soft_lit(vec3 at, vec3 sunlight, CloudLight light, float phase) {
    vec3 place = weather_light_place(veiled.air, at);
    float tau = textureLod(sun_depth, place, 0.0).r;
    vec2 open = textureLod(open_volume, place, 0.0).xy;
    float many = 0.14 * (0.4 + 0.6 * light.to_sun.z) / (1.0 + 0.24 * tau) * weather_hung(at);
    return sunlight * (phase * exp(-0.6 * tau) + many) + (light.from_sky * open.x + light.from_ground * (0.5 * open.y)) * WEATHER_ALL_ROUND;
}

// Thin cloud is laid down in pieces of a ray whose ends lie at the same distances for the rays beside it,
// whatever steps these take between clouds: or one would find what the next one misses. It lies in sheets
// some 200 m high, so no piece may be much higher (`most`, m, for rays that climb).
const float WEATHER_SOFT_PIECE_M = 250.0;
const float WEATHER_SOFT_EVEN_M = 3000.0;  // farther away the pieces get longer, each by a twelfth
float weather_soft_end(float t, float most) {
    float even = min(t < WEATHER_SOFT_EVEN_M ? WEATHER_SOFT_PIECE_M : t / 12.0, most);
    if (t < WEATHER_SOFT_EVEN_M || even >= most) {
        return even * (floor(t / even + 0.001) + 1.0);
    }
    const float longer = 0.1155;  // log2(13 / 12)
    return WEATHER_SOFT_EVEN_M * exp2(longer * (floor(log2(t / WEATHER_SOFT_EVEN_M) / longer + 0.001) + 1.0));
}

void weather_lay_soft(inout CloudMarch seen, inout float opacity, CloudRay ray, CloudLight light, vec3 sunlight, float phase, float from, float to) {
    float middle = 0.5 * (from + to);
    vec3 at = weather_ray_at(ray, middle);
    vec3 first = weather_ray_at(ray, mix(from, to, 0.25));
    vec3 last = weather_ray_at(ray, mix(from, to, 0.75));
    float lod = max(log2(middle / 40.0 * (float(VIPER_WEATHER_SOFT_SIZE) / VIPER_WEATHER_TILE_M)), 0.0);
    float deep = 0.5 * (to - from) * (weather_soft(first, lod) + weather_soft(last, lod));
    if (deep < 5.0e-4) {
        return;
    }
    float weight = seen.transmittance * (1.0 - exp(-deep));
    seen.light += weight * weather_soft_lit(at, sunlight, light, phase);
    seen.distance += weight * middle;
    opacity += weight;
    seen.transmittance -= weight;
}

CloudMarch weather_march(CloudRay ray, CloudLight light, float start, float end, int samples) {
    CloudMarch seen = CloudMarch(vec3(0.0), 1.0, 0.0, 0.0);
    float t = start;
    bool in_cloud = false;
    float before = start;  // the last place known to be outside, and how dry it is
    float before_over = -1.0;
    float here_sigma = 0.0;
    float here_fray = 0.0;
    vec3 here_light = vec3(0.0);
    vec3 sunlight = vec3(0.0);
    bool unlit = true;
    float shown = 0.0;  // since the light was last looked at
    float ahead = 0.10 * henyey_greenstein(0.96, dot(ray_dir, frame.sun_dir.xyz));
    float opacity = 0.0;
    float towards = dot(ray_dir, frame.sun_dir.xyz);
    float soft_phase = 0.6 * henyey_greenstein(0.75, towards) + 0.4 * henyey_greenstein(0.05, towards);
    bool soft = veiled.turn.w > 0.0;
    vec3 soft_sun = soft ? cloud_sunlight(start) : vec3(0.0);
    float soft_from = start;  // up to there it is laid down
    float soft_most = 130.0 / max(abs(ray.climb), 0.02);
    float soft_end = weather_soft_end(start, soft_most);
    for (int left = samples; left > 0 && t < end; --left) {
        float foot = WEATHER_CALM * ray.spread * t;
        float pace = cloud_pace(t, end, float(left), float(samples));
        float finest = clamp(0.0016 * t, 5.0, 40.0);
        if (!in_cloud) {
            vec3 at = weather_ray_at(ray, t);
            if (soft && t >= soft_end) {
                weather_lay_soft(seen, opacity, ray, light, soft_sun, soft_phase, soft_from, soft_end);
                soft_from = soft_end;
                soft_end = weather_soft_end(soft_end, soft_most);
            }
            float least = max(max(1.5 * finest, foot), pace);
            // Far clouds are read more coarsely, which makes them wider than the map knows.
            vec2 free = weather_clear(at) - 2.0 * foot;
            float clear = free.x;
            if (clear > least) {
                before = t;
                before_over = -1.0;
                if (soft && free.y > max(least, 0.25 * clear)) {
                    // Dry up to there.
                    if (t > soft_from) {
                        weather_lay_soft(seen, opacity, ray, light, soft_sun, soft_phase, soft_from, t);
                    }
                    clear = min(clear, free.y);
                    soft_from = t + clear;
                    soft_end = weather_soft_end(soft_from, soft_most);
                } else if (soft) {
                    clear = min(clear, max(soft_end - t, 1.0));
                }
                t += clear;
                continue;
            }
            WeatherPoint p = weather_body(at, foot);
            float unseen = weather_unseen(veiled.air, p.fray, foot);
            float room = (-p.excess - unseen - (foot > veiled.air.y ? 0.0 : WEATHER_NOISE_MOST * p.fray)) / WEATHER_STEEPEST;
            if (room > least) {
                before = t;
                before_over = p.excess;
                t += room;
                continue;
            }
            float over = weather_detailed(at, p, foot) + unseen;
            if (over <= 0.0) {
                before = t;
                before_over = over;
                t += least;
                continue;
            }
            // Just crossed: where does it begin?
            float low = before;
            float high = t;
            float low_over = max(before_over, -1.0);
            float high_over = over;
            for (int k = 0; k < 4 && high - low > max(0.5 * foot, 1.5); ++k) {
                float share = clamp(-low_over / (high_over - low_over), 0.12, 0.88);
                float middle = mix(low, high, share);
                vec3 there = weather_ray_at(ray, middle);
                WeatherPoint m = weather_body(there, foot);
                float middle_over = weather_detailed(there, m, foot) + weather_unseen(veiled.air, m.fray, foot);
                if (middle_over > 0.0) {
                    high = middle;
                    high_over = middle_over;
                } else {
                    low = middle;
                    low_over = middle_over;
                }
            }
            t = mix(low, high, clamp(-low_over / (high_over - low_over), 0.0, 1.0));
            in_cloud = true;
            if (soft && t > soft_from) {
                weather_lay_soft(seen, opacity, ray, light, soft_sun, soft_phase, soft_from, t);
            }
            here_sigma = 0.0;
            here_fray = 1.0;
            unlit = true;
            sunlight = cloud_sunlight(t);
            continue;
        }
        float stride = max(finest, max(foot, 0.5 * pace)) * mix(2.0, 1.0, smoothstep(0.1, 0.5, seen.transmittance));
        // Thin cloud hides little and changes slowly, the more so where no small eddies tear it.
        stride *= mix(1.8, 1.0, smoothstep(0.003, 0.02, here_sigma));
        float calm = 1.0 - smoothstep(0.01, 0.04, here_fray);
        stride = max(stride, calm * min(0.15 / max(here_sigma, 0.005), 15.0 + 0.02 * t));
        float next_t = min(t + stride, end);
        vec3 there = weather_ray_at(ray, next_t);
        float next_foot = max(WEATHER_CALM * ray.spread * next_t, 0.3 * stride);
        WeatherPoint p = weather_body(there, next_foot);
        float sigma = WEATHER_EXTINCTION * weather_droplets(there, p, next_foot);
        vec3 next_light = here_light;
        if (unlit || (sigma > 0.0 && shown > CLOUD_SHOWN)) {
            float slope = abs(ray.climb * ray.centre + next_t) / ray.centre;
            float many = there.z > veiled.air.z ? smoothstep(120.0, 900.0, ray.spread * next_t / max(slope, 0.01)) : 0.0;
            next_light = weather_lit(there, p, next_foot, sunlight, light, ahead, many);
            shown = 0.0;
        }
        if (unlit) {
            here_light = next_light;
            unlit = false;
        }
        float through = exp(-0.5 * (here_sigma + sigma) * (next_t - t));
        float weight = seen.transmittance * (1.0 - through);
        seen.light += 0.5 * weight * (here_light + next_light);
        seen.distance += weight * 0.5 * (t + next_t);
        opacity += weight;
        shown += weight;
        if (weight > 0.002) {
            seen.farthest = next_t;
        }
        seen.transmittance *= through;
        if (seen.transmittance < CLOUD_HIDDEN) {
            seen.light += next_light * seen.transmittance;
            seen.transmittance = 0.0;
            break;
        }
        t = next_t;
        here_sigma = sigma;
        here_fray = p.fray;
        here_light = next_light;
        if (sigma <= 0.0) {
            in_cloud = false;
            before = t;
            before_over = -0.01;
            soft_from = t;
            soft_end = weather_soft_end(t, soft_most);
            t += finest;
        }
    }
    if (soft && !in_cloud && min(t, end) > soft_from) {
        weather_lay_soft(seen, opacity, ray, light, soft_sun, soft_phase, soft_from, min(t, end));
    }
    if (opacity > 0.0) {
        seen.distance /= opacity;
    }
    return seen;
}

#endif
