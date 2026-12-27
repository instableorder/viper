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

// Whether the low clouds are stored as shapes (clouds_weather.glsl). Known when this is built: with both ways in
// one shader the skies without any took a tenth longer.
#ifdef CLOUD_SHAPES
const bool WEATHER_SHAPES = true;
#else
const bool WEATHER_SHAPES = false;
#endif

// March pixels to a sample: what is smaller is drawn as a soft rim, or it would shimmer when the head
// turns.
const float WEATHER_CALM = 1.6;

struct WeatherPoint {
    float excess;  // water beyond what the air can hold (g/kg), without the smallest eddies
    float fray;    // how much those change it. Of a shape (clouds_weather.glsl) how crisp it is,
    bool shape;    // and the first how far inside
    float head;    // set by weather_detailed: 1 on a small head, -1 in a crease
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
    bool shape = WEATHER_SHAPES && at.z <= veiled.air.z;
    return WeatherPoint(weather_excess(f.x) - weather_no_storm(veiled.air, at), shape ? f.y : weather_fray(f.y), shape, 0.0);
}

// How much what is too small for the field changes it at most, and how much a sample `foot` metres wide adds to
// where there may be cloud.
float weather_most(WeatherPoint p) {
    return p.shape ? 1.5 * dot(weather_shape_relief(veiled.air, p.fray), vec2(1.0)) / WEATHER_SHAPE_M : WEATHER_NOISE_MOST * p.fray;
}
float weather_beyond(WeatherPoint p, float foot) {
    return p.shape ? 0.5 * foot / WEATHER_SHAPE_M : weather_unseen(veiled.air, p.fray, foot);
}

// With the smallest eddies, as far as they are not smaller than a sample.
float weather_detailed(vec3 at, inout WeatherPoint p, float foot) {
    // Deep in a cloud and far from one they change nothing that shows.
    float most = weather_most(p);
    float shows = p.shape ? 1.0 - smoothstep(1.0, 1.5, (abs(p.excess) - 0.25) / (most + 1.0e-6)) : 1.0 - smoothstep(0.5, 1.0, abs(p.excess) / (most + 1.0e-6));
    if (foot > veiled.air.y || shows <= 0.0) {
        return p.excess;
    }
    float tile_m = VIPER_WEATHER_NOISE_VOXELS * veiled.air.y;
    float lod = log2(max(foot * (float(VIPER_WEATHER_NOISE_SIZE) / tile_m), 1.0));
    vec3 small = WEATHER_NOISE_MOST * (2.0 * textureLod(detail_volume, at / tile_m, lod).rgb - 1.0);
    if (p.shape) {
        p.head = small.g;
        float close = 1.0 - smoothstep(0.35, 0.9, foot);
        if (close > 0.0) {
            vec3 finer = WEATHER_NOISE_MOST * (2.0 * textureLod(detail_volume, at * (3.7 / tile_m) + 0.37, lod + 1.9).rgb - 1.0);
            small += close * 0.34 * finer;
        }
        return p.excess + shows * dot(weather_shape_relief(veiled.air, p.fray), small.gb) / WEATHER_SHAPE_M;
    }
    return p.excess + shows * p.fray * small.r;
}

// The droplets there, g/kg.
float weather_droplets(vec3 at, inout WeatherPoint p, float foot) {
    float here = weather_detailed(at, p, foot);
    return p.shape ? weather_shape_water(here * WEATHER_SHAPE_M, p.fray, at.z, foot) : weather_water(here, weather_unseen(veiled.air, p.fray, foot));
}
// Without the smallest eddies.
float weather_coarse(vec3 at, WeatherPoint p, float foot) {
    return p.shape ? weather_shape_water(p.excess * WEATHER_SHAPE_M, p.fray, at.z, foot) : weather_water(p.excess, weather_unseen(veiled.air, p.fray, foot));
}

// Around here, over some 160 m.
float weather_wide(vec3 at) { return weather_excess(textureLod(shape_volume, weather_place(veiled.air, at), 3.0).x); }

// Patches of low cloud under a closed sheet get light only from its base, and send back or let through half of
// it: they are darker than the sheet. A closed deck is not, it sends nearly all back.
float weather_hung(vec3 at) {
    float sheet = smoothstep(0.0, 0.5, 1.0 - frame.cloud_east.w) * (1.0 - smoothstep(0.4, 0.8, frame.cloud_north.w));
    return at.z < veiled.air.z ? mix(1.0, 0.36, sheet) : 1.0;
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
    WeatherPoint close_by = weather_body(next, foot);
    float tau = 32.0 * weather_droplets(next, close_by, foot) +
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
    return sunlight * (vec3((cloud_scattered(light.phase, tau) + glow) * turned * hung + ahead * exp(-0.55 * tau))) + long_way * (diffused * hung) +
           (mix(light.from_sky, vec3(dot(light.from_sky, vec3(0.3, 0.5, 0.2))), grey) * (2.2 * from_around * hung) + light.from_ground * (0.5 * open.y * ground_lit)) * WEATHER_ALL_ROUND;
}

// The same for shapes.
vec3 weather_shape_lit(vec3 at, WeatherPoint p, float foot, vec3 sunlight, CloudLight light, float ahead) {
    vec3 to_sun = light.to_sun;
    // Light wanders some 50 m in a cloud before it comes out again: what is smaller shows in the outline, but
    // hardly shades itself.
    float wide = max(foot, 45.0);
    vec3 next = at + 16.0 * to_sun;
    vec3 near_by = at + 26.0 * to_sun;
    vec3 far_by = at + 62.0 * to_sun;
    WeatherPoint fine = weather_body(next, foot);
    WeatherPoint far_off = weather_body(far_by, wide);
    float beyond = weather_coarse(far_by, far_off, wide);
    float tau = 0.3 * (32.0 * weather_droplets(next, fine, foot) + 60.0 * beyond) +
                0.7 * (40.0 * weather_coarse(near_by, weather_body(near_by, wide), wide) + 52.0 * beyond);
    tau *= WEATHER_LIGHT_EXTINCTION;
    vec2 far = textureLod(sun_depth, weather_light_place(veiled.air, at + 92.0 * to_sun), 0.0).rg;
    tau += far.r;
    vec2 open = textureLod(open_volume, weather_light_place(veiled.air, at), 0.0).xy;
    float glow = 0.35 * CLOUD_GLOW * exp(-3.0 * light.glow_fade * tau);
    // By how much deeper inside it is around than here, m for each m: crests get light from the sky, creases little.
    float here = weather_body(at, wide).excess;
    float around = weather_wide(at);
    float nearer = weather_excess(textureLod(shape_volume, weather_place(veiled.air, at), 2.0).x);
    float hollow = (0.6 * (around - here) + (nearer - here)) * (WEATHER_SHAPE_M / 45.0);
    float small = mix(1.0, mix(0.90, 1.03, smoothstep(-1.0, 0.6, p.head)), smoothstep(0.3, 0.9, p.fray));
    open.x *= mix(1.3, 0.45, smoothstep(-0.8, 0.8, hollow)) * small;
    // A crest that faces the sun is the brightest there is, a wall that the light only grazes far less so.
    float faces = clamp(dot(vec2(here - far_off.excess, around - weather_wide(at + 260.0 * to_sun)), 0.32 * WEATHER_SHAPE_M / vec2(62.0, 260.0)), -1.0, 1.0);
    float turned = faces > 0.0 ? mix(0.55, 1.36, faces * (2.0 - faces)) : mix(0.55, 0.2, -faces);
    // In a crease light is lost between its sides, crests throw all of it back.
    turned *= mix(1.10, 0.70, smoothstep(-0.7, 0.8, hollow));
    // Light goes right through what dissolves.
    turned = mix(0.85, turned, smoothstep(0.1, 0.6, p.fray));
    sunlight *= veils_leave(vec3(at.xy, at.z + CLOUDS_BASE_M), to_sun, 2.0);
    // As in weather_lit, but less: a heap loses most of it through its sides.
    float diffused = 0.36 * to_sun.z * (1.0 - exp(-0.35 * tau)) / (1.0 + 0.24 * tau) * 0.3183099;
    const vec3 grey = vec3(0.3, 0.5, 0.2);
    vec3 long_way = mix(sunlight * vec3(0.82, 0.97, 1.12), dot(sunlight, grey) * vec3(0.97, 1.0, 1.03), 0.85);
    // What stands free is blue in its shade: it is lit by the sky.
    float from_around = max(open.x, min(0.26, 1.5 * open.x));
    vec3 from_sky = mix(light.from_sky, vec3(dot(light.from_sky, grey)), mix(0.6, 0.12, smoothstep(0.0, 0.55, open.x)));
    // What comes from below is mostly the light of other clouds.
    vec3 from_ground = mix(light.from_ground, vec3(dot(light.from_ground, grey)), 0.7);
    float ground_lit = mix((1.0 - frame.cloud_north.w) * frame.cloud_east.w, 1.0, far.g);
    float hung = weather_hung(at);
    return sunlight * (vec3((cloud_scattered(light.phase, tau) + glow) * turned * hung + ahead * exp(-0.55 * tau))) + long_way * (diffused * hung) +
           (from_sky * (2.3 * from_around * hung) + from_ground * (0.5 * open.y * ground_lit)) * WEATHER_ALL_ROUND;
}

// How far it is from here to the next cloud, or to the next moist air (VIPER_WEATHER_CLEAR_KINDS), whatever
// the direction.
const int WEATHER_CLOUD = 0;
const int WEATHER_MOIST_AIR = 1;
float weather_clear(vec3 at, int kind) {
    vec3 cells = vec3(VIPER_WEATHER_CLEAR_SIZE, VIPER_WEATHER_CLEAR_SIZE, VIPER_WEATHER_CLEAR_LAYERS);
    ivec3 c = ivec3(floor(weather_place(veiled.air, at) * cells));
    c.xy &= VIPER_WEATHER_CLEAR_SIZE - 1;
    c.z = clamp(c.z, 0, VIPER_WEATHER_CLEAR_LAYERS - 1) + kind * VIPER_WEATHER_CLEAR_LAYERS;
    return texelFetch(lanes, c, 0).r * VIPER_WEATHER_CLEAR_M;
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
    float many = 0.14 * (0.4 + 0.6 * light.to_sun.z) / (1.0 + 0.24 * tau);
    float ground_lit = (1.0 - frame.cloud_north.w) * frame.cloud_east.w;
    return (sunlight * (phase * exp(-0.6 * tau) + many) + (light.from_sky * open.x + light.from_ground * (0.5 * open.y * ground_lit)) * WEATHER_ALL_ROUND) * weather_hung(at);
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

// Lays the thin cloud into what a ray has `seen` of the others. In a loop of its own: all that the march would
// have to hold on to for it would cost time at every one of its steps. So of the others only their mean
// distance is known and how far they are `spread` around it (m), over which they hide it more and more. Not
// where the first begins: that jumps wherever a ray touches a wisp, and would draw its outline.
void weather_add_soft(inout CloudMarch seen, CloudRay ray, CloudLight light, float start, float end, float spread) {
    float towards = dot(ray_dir, frame.sun_dir.xyz);
    float phase = 0.6 * henyey_greenstein(0.75, towards) + 0.4 * henyey_greenstein(0.05, towards);
    vec3 sunlight = cloud_sunlight(start);
    float most = 130.0 / max(abs(ray.climb), 0.02);
    float opaque = 1.0 - seen.transmittance;
    // The march ends where less than CLOUD_HIDDEN is left: what lies behind goes out up to there.
    float hidden = min(opaque / (1.0 - CLOUD_HIDDEN), 1.0);
    float wide = max(1.732 * spread, 10.0);  // as if they lay evenly
    float first = seen.distance - wide;
    if (hidden >= 1.0) {
        end = min(end, seen.distance + wide);
    }
    vec4 laid = vec4(0.0, 0.0, 0.0, 1.0);  // light, and what gets through
    float before = 0.0;                     // how deep it is up to the other clouds
    vec2 mean = vec2(0.0);                  // distance and weight
    for (float t = start; t < end && laid.a > 0.02;) {
        float dry = weather_clear(weather_ray_at(ray, t), WEATHER_MOIST_AIR);
        float next = min(weather_soft_end(t, most), end);
        if (dry > next - t) {
            t += dry;
            continue;
        }
        float middle = 0.5 * (t + next);
        float lod = max(log2(middle / 40.0 * (float(VIPER_WEATHER_SOFT_SIZE) / VIPER_WEATHER_TILE_M)), 0.0);
        float deep = 0.5 * (next - t) * (weather_soft(weather_ray_at(ray, mix(t, next, 0.25)), lod) + weather_soft(weather_ray_at(ray, mix(t, next, 0.75)), lod));
        if (deep > 5.0e-4) {
            float weight = laid.a * (1.0 - exp(-deep));
            float shows = weight * (1.0 - hidden * clamp((middle - first) / (2.0 * wide), 0.0, 1.0));
            laid.rgb += shows * weather_soft_lit(weather_ray_at(ray, middle), sunlight, light, phase);
            laid.a -= weight;
            before += deep * clamp((seen.distance - t) / (next - t), 0.0, 1.0);
            mean += shows * vec2(middle, 1.0);
        }
        t = next;
    }
    float left = exp(-before);
    seen.light = seen.light * left + laid.rgb;
    mean += opaque * left * vec2(seen.distance, 1.0);
    seen.distance = mean.y > 0.0 ? mean.x / mean.y : seen.distance;
    seen.transmittance *= laid.a;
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
    float squares = 0.0;  // of the distance, by weight
    bool here_shape = false;
    for (int left = samples; left > 0 && t < end; --left) {
        float foot = WEATHER_CALM * ray.spread * t;
        float pace = cloud_pace(t, end, float(left), float(samples));
        float finest = clamp(0.0016 * t, 5.0, 40.0);
        if (!in_cloud) {
            vec3 at = weather_ray_at(ray, t);
            float least = max(max(1.5 * finest, foot), pace);
            // Far clouds are read more coarsely, which makes them wider than the map knows.
            float clear = weather_clear(at, WEATHER_CLOUD) - 2.0 * foot;
            if (clear > least) {
                before = t;
                before_over = -1.0;
                t += clear;
                continue;
            }
            WeatherPoint p = weather_body(at, foot);
            float unseen = weather_beyond(p, foot);
            float room = (-p.excess - unseen - (foot > veiled.air.y ? 0.0 : weather_most(p))) * (p.shape ? 0.5 * WEATHER_SHAPE_M : 1.0 / WEATHER_STEEPEST);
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
                float middle_over = weather_detailed(there, m, foot) + weather_beyond(m, foot);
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
            here_sigma = 0.0;
            here_fray = 1.0;
            here_shape = p.shape;
            unlit = true;
            sunlight = cloud_sunlight(t);
            continue;
        }
        float stride = max(finest, max(foot, 0.5 * pace)) * mix(3.5, 1.0, smoothstep(0.1, 0.6, seen.transmittance));
        // Thin cloud hides little and changes slowly, the more so where no small eddies tear it.
        stride *= mix(1.8, 1.0, smoothstep(0.003, 0.02, here_sigma));
        float calm = here_shape ? 0.0 : 1.0 - smoothstep(0.01, 0.04, here_fray);
        stride = max(stride, calm * min(0.15 / max(here_sigma, 0.005), 15.0 + 0.02 * t));
        float next_t = min(t + stride, end);
        vec3 there = weather_ray_at(ray, next_t);
        float next_foot = max(WEATHER_CALM * ray.spread * next_t, 0.3 * stride);
        WeatherPoint p = weather_body(there, next_foot);
        // The smallest eddies only while there is something to see of them.
        float droplets = seen.transmittance > 0.4 ? weather_droplets(there, p, next_foot) : weather_coarse(there, p, next_foot);
        float sigma = WEATHER_EXTINCTION * droplets;
        vec3 next_light = here_light;
        if (unlit || (sigma > 0.0 && shown > CLOUD_SHOWN)) {
            float slope = abs(ray.climb * ray.centre + next_t) / ray.centre;
            float many = there.z > veiled.air.z ? smoothstep(120.0, 900.0, ray.spread * next_t / max(slope, 0.01)) : 0.0;
            next_light = p.shape ? weather_shape_lit(there, p, next_foot, sunlight, light, ahead)
                                 : weather_lit(there, p, next_foot, sunlight, light, ahead, many);
            shown = 0.0;
        }
        if (unlit) {
            here_light = next_light;
            unlit = false;
        }
        float through = exp(-0.5 * (here_sigma + sigma) * (next_t - t));
        float weight = seen.transmittance * (1.0 - through);
        seen.light += 0.5 * weight * (here_light + next_light);
        float middle = 0.5 * (t + next_t);
        seen.distance += weight * middle;
        squares += weight * middle * middle;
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
        here_shape = p.shape;
        here_light = next_light;
        if (sigma <= 0.0) {
            in_cloud = false;
            before = t;
            before_over = -0.01;
            t += finest;
        }
    }
    if (opacity > 0.0) {
        seen.distance /= opacity;
    }
    if (veiled.turn.w > 0.0) {
        float spread = opacity > 0.0 ? sqrt(max(squares / opacity - seen.distance * seen.distance, 0.0)) : 0.0;
        weather_add_soft(seen, ray, light, start, end, spread);
    }
    return seen;
}

#endif
