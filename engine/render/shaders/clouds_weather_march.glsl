// The march through the weather's clouds (clouds_weather.glsl), in place of march_clouds
// (clouds_ray.h) and with its light.
#ifndef VIPER_CLOUDS_WEATHER_MARCH_GLSL
#define VIPER_CLOUDS_WEATHER_MARCH_GLSL
#include "clouds_weather.glsl"

// The finest detail: how far it moves the surface at most (m), and what the three sizes of its lumps
// add. They are 48, 19 and 9.5 m wide.
const float WEATHER_FINEST_M = 28.0;
const vec3 WEATHER_LUMPS_M = vec3(24.0, 10.0, 4.5);

// Of light that falls on a cloud from all around, what goes to the eye: nearly all, evenly spread.
const float WEATHER_ALL_ROUND = 0.9 / 6.2831853;

struct WeatherPoint {
    float inside;  // metres in the cloud, about, below 0 outside
    float firm;    // 0 dissolving .. 1 growing
};

// `ray.eye` counts heights from the ellipsoid, the field from the clouds' base.
vec3 weather_ray_at(CloudRay ray, float t) {
    vec3 at = cloud_ray_at(ray, t);
    return vec3(at.xy, at.z - CLOUDS_BASE_M);
}

// Without the finest detail. `foot`: the metres a sample stands for.
WeatherPoint weather_body(vec3 at, float foot) {
    // No coarser than this: a level further on, long flat banks are thinner than a voxel is high.
    float lod = min(log2(max(foot / WEATHER_VOXEL_M, 1.0)), 1.0);
    vec2 f = textureLod(shape_volume, weather_place(at), lod).xy;
    return WeatherPoint(weather_inside(f.x), f.y);
}

// How far the finest detail moves the surface. Lumps narrower than two pixels fade away.
float weather_finest(vec3 at, WeatherPoint p, float foot) {
    if (foot > 20.0) {
        return 0.0;
    }
    vec3 q = at * (106.0 / VIPER_WEATHER_TILE_M);
    vec4 wide = textureLod(detail_volume, q, log2(max(foot * (106.0 * float(VIPER_WEATHER_NOISE_SIZE) / VIPER_WEATHER_TILE_M), 1.0)));
    float lumps = WEATHER_LUMPS_M.x * (wide.x - 0.62) * smoothstep(20.0, 8.0, foot);
    float threads = 26.0 * (wide.w - 0.5) * smoothstep(20.0, 8.0, foot);
    if (foot < 8.0) {
        q = at.yxz * (270.0 / VIPER_WEATHER_TILE_M) + 0.31;
        vec4 narrow = textureLod(detail_volume, q, log2(max(foot * (270.0 * float(VIPER_WEATHER_NOISE_SIZE) / VIPER_WEATHER_TILE_M), 1.0)));
        // Small ones sit on the crests of larger ones, not in the creases.
        lumps += WEATHER_LUMPS_M.y * (narrow.x - 0.62) * smoothstep(8.0, 3.0, foot) * clamp(0.8 + 1.1 * (wide.x - 0.62), 0.3, 1.3) +
                 WEATHER_LUMPS_M.z * (narrow.y - 0.62) * smoothstep(4.0, 1.5, foot);
        threads += 10.0 * (narrow.w - 0.5) * smoothstep(5.0, 2.0, foot);
    }
    return mix(threads, lumps, p.firm);
}

WeatherPoint weather_point(vec3 at, float foot) {
    WeatherPoint p = weather_body(at, foot);
    if (p.inside > -WEATHER_FINEST_M && p.inside < 3.0 * WEATHER_FINEST_M) {
        p.inside += weather_finest(at, p, foot);
    }
    return p;
}

// Of firm cloud, 0..1. Where it dissolves the edge is wide and thin.
float weather_density(WeatherPoint p, float foot) {
    float soft = 1.0 - smoothstep(0.1, 0.7, p.firm);
    float edge = max(mix(14.0, 90.0, soft), 1.2 * foot);
    return smoothstep(0.0, edge, p.inside) * mix(1.0, 0.18, soft);
}

vec3 weather_lit(vec3 at, WeatherPoint p, float foot, vec3 sunlight, CloudLight light) {
    vec3 to_sun = light.to_sun;
    // What the finest detail hides from the sun is only looked up near by; light wanders in a cloud
    // and washes out small shadows.
    float tau = 0.0;
    vec3 to = at + 16.0 * to_sun;
    tau += 32.0 * weather_density(weather_point(to, foot), foot);
    to = at + 62.0 * to_sun;
    tau += 60.0 * weather_density(weather_body(to, max(foot, 15.0)), foot);
    tau *= WEATHER_LIGHT_EXTINCTION;
    vec2 far = textureLod(sun_depth, weather_place(at + 92.0 * to_sun), 0.0).rg;
    tau += far.r;
    vec2 open = textureLod(open_volume, weather_place(at), 0.0).xy;
    // Less than for the cumulus of balls: with all of it a sunlit face would send back more light than
    // falls on it.
    float glow = 0.35 * CLOUD_GLOW * exp(-light.glow_fade * tau);
    // On a crest more of what is around is clear air, in a crease more of it is cloud.
    float around = weather_body(at, 8.0 * WEATHER_VOXEL_M).inside;
    float crest = smoothstep(-45.0, 45.0, clamp(p.inside, 0.0, 40.0) - around - 20.0);
    open.x *= mix(0.65, 1.1, crest);
    return sunlight * ((cloud_scattered(light.phase, tau) + glow) * mix(0.70, 0.90, crest)) +
           (light.from_sky * open.x + light.from_ground * (0.5 * open.y * (0.18 + 0.82 * far.g))) * WEATHER_ALL_ROUND;
}

// How far it is from here to the next cloud, whatever the direction.
float weather_clear(vec3 at) {
    vec3 cells = vec3(VIPER_WEATHER_CLEAR_SIZE, VIPER_WEATHER_CLEAR_SIZE, VIPER_WEATHER_CLEAR_LAYERS);
    ivec3 c = ivec3(floor(weather_place(at) * cells));
    c.xy &= VIPER_WEATHER_CLEAR_SIZE - 1;
    return texelFetch(lanes, ivec3(c.xy, clamp(c.z, 0, VIPER_WEATHER_CLEAR_LAYERS - 1)), 0).r * VIPER_WEATHER_CLEAR_M;
}

CloudMarch weather_march(CloudRay ray, CloudLight light, float start, float end, int samples) {
    CloudMarch seen = CloudMarch(vec3(0.0), 1.0, 0.0, 0.0);
    float t = start;
    bool in_cloud = false;
    float before = start;  // the last place known to be outside, and how far
    float before_inside = -1.0;
    float here_inside = 0.0;
    float here_sigma = 0.0;
    vec3 here_light = vec3(0.0);
    vec3 sunlight = vec3(0.0);
    bool unlit = true;
    float shown = 0.0;  // since the light was last looked at
    float opacity = 0.0;
    for (int left = samples; left > 0 && t < end; --left) {
        float foot = ray.spread * t;
        float pace = cloud_pace(t, end, float(left), float(samples));
        float finest = clamp(0.0016 * t, 5.0, 40.0);
        vec3 at = weather_ray_at(ray, t);
        if (!in_cloud) {
            float least = max(max(1.5 * finest, foot), pace);
            float clear = weather_clear(at);
            if (clear > least) {
                before = t;
                before_inside = -clear;
                t += clear;
                continue;
            }
            WeatherPoint p = weather_body(at, foot);
            float room = -p.inside - WEATHER_FINEST_M;
            if (room > least) {
                before = t;
                before_inside = p.inside;
                t += room;
                continue;
            }
            if (p.inside > -WEATHER_FINEST_M) {
                p.inside += weather_finest(at, p, foot);
            }
            if (p.inside <= 0.0) {
                before = t;
                before_inside = p.inside;
                t += least;
                continue;
            }
            // Just crossed: where is the surface?
            float low = before;
            float high = t;
            float low_inside = max(before_inside, -60.0);
            float high_inside = p.inside;
            for (int k = 0; k < 4 && high - low > max(0.5 * foot, 1.5); ++k) {
                float share = clamp(-low_inside / (high_inside - low_inside), 0.12, 0.88);
                float middle = mix(low, high, share);
                WeatherPoint m = weather_point(weather_ray_at(ray, middle), foot);
                if (m.inside > 0.0) {
                    high = middle;
                    high_inside = m.inside;
                } else {
                    low = middle;
                    low_inside = m.inside;
                }
            }
            t = mix(low, high, clamp(-low_inside / (high_inside - low_inside), 0.0, 1.0));
            in_cloud = true;
            here_inside = 0.0;
            here_sigma = 0.0;
            unlit = true;
            sunlight = cloud_sunlight(t);
            continue;
        }
        float stride = max(finest * (1.0 + 0.02 * clamp(here_inside, 0.0, 150.0)), max(foot, 0.5 * pace));
        stride *= mix(2.0, 1.0, smoothstep(0.1, 0.5, seen.transmittance));
        float next_t = min(t + stride, end);
        vec3 there = weather_ray_at(ray, next_t);
        float next_foot = ray.spread * next_t;
        WeatherPoint p = weather_point(there, max(next_foot, 0.3 * stride));
        float sigma = WEATHER_EXTINCTION * weather_density(p, next_foot);
        vec3 next_light = here_light;
        if (unlit || (sigma > 0.0 && shown > CLOUD_SHOWN)) {
            next_light = weather_lit(there, p, next_foot, sunlight, light);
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
        here_inside = p.inside;
        here_sigma = sigma;
        here_light = next_light;
        if (p.inside <= 0.0) {
            in_cloud = false;
            before = t;
            before_inside = min(p.inside, -1.0);
            t += finest;
        }
    }
    if (opacity > 0.0) {
        seen.distance /= opacity;
    }
    return seen;
}

#endif
