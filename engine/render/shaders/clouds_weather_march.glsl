// The march through the weather's clouds (clouds_weather.glsl) along one ray, and the light in them.
#ifndef VIPER_CLOUDS_WEATHER_MARCH_GLSL
#define VIPER_CLOUDS_WEATHER_MARCH_GLSL
// The boxes are used around the first eye.
#define BOXES_MIDDLE frame.views[0].cloud_eye.xy
#include "clouds_weather.glsl"

#ifndef CLOUD_BOXES
layout(set = 1, binding = 1) uniform sampler3D soft_volume;
#endif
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
// Whether they are lit by light that is followed from droplet to droplet (weather_glow_lit); else by weather_lit.
#if defined(CLOUD_SHAPES) || defined(CLOUD_GLOWS)
const bool WEATHER_GLOWS = true;
#else
const bool WEATHER_GLOWS = false;
#endif

// March pixels to a sample: what is smaller is drawn as a soft rim, or it would shimmer when the head
// turns.
const float WEATHER_CALM = 1.6;

// The far view begins where the near one ends, maybe in the midst of a cloud: what that has left of the light from there.
float weather_left_before = 1.0;

struct WeatherPoint {
    float excess;  // water beyond what the air can hold (g/kg), without the smallest eddies
    float fray;    // how much those change it. Of a shape (clouds_weather.glsl) how crisp it is,
    bool shape;    // and the first how far inside
    float head;    // set by weather_detailed: 1 on a small head, -1 in a crease
    float voxel;   // how wide a voxel of the field is there (m)
    float next;    // how much of a field twice as coarse there is in it, 0..1 (clouds_boxes.h)
    float whole;   // set by weather_droplets: `excess` with the smallest eddies
};

// `ray.eye` counts heights from the ellipsoid, the field from the clouds' base.
vec3 weather_ray_at(CloudRay ray, float t) {
    vec3 at = cloud_ray_at(ray, t);
    return vec3(at.xy, at.z - CLOUDS_BASE_M);
}

// `foot`: the metres a sample stands for.
WeatherPoint weather_body(vec3 at, float foot) {
    vec2 f = weather_field(shape_volume, veiled.air, at, foot);
    vec4 air = weather_air(veiled.air);
    bool shape = WEATHER_SHAPES && at.z <= air.z;
#ifdef CLOUD_BOXES
    float next = weather_next;
#else
    const float next = 0.0;
#endif
    return WeatherPoint(weather_excess(f.x) - weather_no_storm(air, at), shape ? f.y : weather_fray(f.y), shape, 0.0, air.y, next, weather_excess(f.x));
}

// How much what is too small for the field changes it at most, and how much a sample `foot` metres wide adds to
// where there may be cloud.
float weather_most(WeatherPoint p) {
    return p.shape ? 1.5 * (1.0 + p.next) * dot(weather_shape_relief(p.voxel, p.fray), vec2(1.0)) / WEATHER_SHAPE_M : WEATHER_NOISE_MOST * p.fray;
}
float weather_beyond(WeatherPoint p, float foot) {
    return p.shape ? 0.5 * foot / WEATHER_SHAPE_M : weather_unseen(p.voxel, p.fray, foot);
}

// The smallest eddies of a field with such voxels (clouds_weather_noise.comp).
vec3 weather_small(vec3 at, float voxel, float foot) {
    float tile_m = VIPER_WEATHER_NOISE_VOXELS * voxel;
    float lod = log2(max(foot * (float(VIPER_WEATHER_NOISE_SIZE) / tile_m), 1.0));
    return WEATHER_NOISE_MOST * (2.0 * textureLod(detail_volume, at / tile_m, lod).rgb - 1.0);
}

// With the smallest eddies, as far as they are not smaller than a sample.
float weather_detailed(vec3 at, inout WeatherPoint p, float foot) {
    // Deep in a cloud and far from one they change nothing that shows.
    float most = weather_most(p);
    float shows = p.shape ? 1.0 - smoothstep(1.0, 1.5, (abs(p.excess) - 0.25) / (most + 1.0e-6)) : 1.0 - smoothstep(0.5, 1.0, abs(p.excess) / (most + 1.0e-6));
    if (foot > p.voxel || shows <= 0.0 || most < 1.0e-3) {
        return p.excess;
    }
    vec3 small = weather_small(at, p.voxel, foot);
#ifdef CLOUD_BOXES
    small.g -= 0.26;  // their mean: or the coarser the box the larger its clouds
#endif
    if (p.shape) {
        p.head = small.g;
        float close = 1.0 - smoothstep(0.2, 0.55, foot);
        if (close > 0.0) {
            float tile_m = VIPER_WEATHER_NOISE_VOXELS * p.voxel;
            float lod = log2(max(foot * (float(VIPER_WEATHER_NOISE_SIZE) / tile_m), 1.0));
            vec3 finer = WEATHER_NOISE_MOST * (2.0 * textureLod(detail_volume, at * (3.7 / tile_m) + 0.37, lod + 1.9).rgb - 1.0);
            small += close * 0.34 * finer;
        }
        float moved = dot(weather_shape_relief(p.voxel, p.fray), small.gb);
#ifdef CLOUD_BOXES
        if (p.next > 0.0) {
            moved = mix(moved, dot(weather_shape_relief(2.0 * p.voxel, p.fray), weather_small(at, 2.0 * p.voxel, foot).gb - vec2(0.26, 0.0)), p.next);
        }
#endif
        return p.excess + shows * moved / WEATHER_SHAPE_M;
    }
    return p.excess + shows * p.fray * small.r;
}

// The droplets there, g/kg.
float weather_droplets(vec3 at, inout WeatherPoint p, float foot) {
    float here = weather_detailed(at, p, foot);
    p.whole = here;
    return p.shape ? weather_shape_water(here * WEATHER_SHAPE_M, p.fray, at.z, foot) : weather_water(here, weather_unseen(p.voxel, p.fray, foot));
}
// Without the smallest eddies.
float weather_coarse(vec3 at, WeatherPoint p, float foot) {
    return p.shape ? weather_shape_water(p.excess * WEATHER_SHAPE_M, p.fray, at.z, foot) : weather_water(p.excess, weather_unseen(p.voxel, p.fray, foot));
}

// Around here, over some 160 m.
float weather_wide(vec3 at) {
#ifdef CLOUD_BOXES
    return weather_excess(weather_field(shape_volume, veiled.air, at, 160.0).x);
#else
    return weather_excess(textureLod(shape_volume, weather_place(veiled.air, at), 3.0).x);
#endif
}

// Patches of low cloud under a closed sheet get light only from its base, and send back or let through half of
// it: they are darker than the sheet. A closed deck is not, it sends nearly all back.
float weather_hung(vec3 at, float least) {
    float sheet = smoothstep(0.0, 0.5, 1.0 - frame.cloud_east.w) * (1.0 - smoothstep(0.4, 0.8, frame.cloud_north.w));
    return at.z < veiled.air.z ? mix(1.0, least, sheet) : 1.0;
}
const float WEATHER_HUNG = 0.36;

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
                60.0 * weather_water(far_off.excess, weather_unseen(far_off.voxel, far_off.fray, max(foot, 30.0)));
    tau *= WEATHER_LIGHT_EXTINCTION;
    tau = mix(tau, 1.5, many);
    vec2 far = weather_light(sun_depth, veiled.air, at + 92.0 * to_sun).rg;
    tau += far.r;
    vec2 open = weather_light(open_volume, veiled.air, at).xy;
    // Less than for the cumulus of balls: with all of it a sunlit face would send back more light than
    // falls on it.
    float glow = 0.35 * CLOUD_GLOW * exp(-0.060256 * tau);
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
    float hung = weather_hung(at, WEATHER_HUNG);
    // The ground under closed cloud is lit by what gets through that.
    float ground_lit = mix((1.0 - frame.cloud_north.w) * frame.cloud_east.w, 1.0, far.g);
    return sunlight * (vec3((cloud_scattered(light.phase, tau) + glow) * turned * hung + ahead * exp(-0.55 * tau))) + long_way * (diffused * hung) +
           (mix(light.from_sky, vec3(dot(light.from_sky, vec3(0.3, 0.5, 0.2))), grey) * (2.2 * from_around * hung) + light.from_ground * (0.5 * open.y * ground_lit)) * WEATHER_ALL_ROUND;
}

// The same in two parts: light that has met a few droplets still knows where it came from and shows what is
// small, light that has met many goes every way alike (clouds_weather_thrown.comp). All numbers were fitted to pictures of
// the same clouds for which light had been followed from droplet to droplet.
//
// Half of the light that meets a droplet goes on within a few degrees and counts as not scattered at all: so a view gets
// twice as deep as the droplets alone would let it.
const float WEATHER_GLOW_EXTINCTION = 0.5 * WEATHER_EXTINCTION;
// A camera is set for clouds to come out white: so much brighter than they are.
const float WEATHER_GLOW_BRIGHT = 1.2;
#ifdef CLOUD_BOXES
float weather_bright = 1.0;  // clouds::Look::bright, as much of it as holds here
#define WEATHER_BRIGHT (WEATHER_GLOW_BRIGHT * weather_bright)
#else
#define WEATHER_BRIGHT WEATHER_GLOW_BRIGHT
#endif
// Where so little of the light that goes every way gets out to the eye the march ends.
const float WEATHER_GLOW_ENDS = 0.2;

const float WEATHER_VIEW_EXTINCTION = WEATHER_GLOWS ? WEATHER_GLOW_EXTINCTION : WEATHER_EXTINCTION;

// How sunlight goes on from a droplet of 20 um, 1/sr, without what goes straight on (Draine's phase function, after
// Jendersie and d'Eon, "An Approximate Mie Scattering Function for Fog and Cloud Rendering", 2023), and after two, three
// and four of them: a sum of Legendre polynomials, of each of which one droplet leaves so much.
const float WEATHER_LEAVES[8] = float[8](1.0, 0.763, 0.617, 0.397, 0.245, 0.149, 0.090, 0.054);
vec4 weather_glow_phase(float c) {
    vec3 more = vec3(0.0);
    float last = 0.0;
    float here = 1.0;
    for (int l = 0; l < 8; ++l) {
        float left = WEATHER_LEAVES[l];
        more += 0.0795774715 * float(2 * l + 1) * here * left * left * vec3(1.0, left, left * left);
        float next = (float(2 * l + 1) * c * here - float(l) * last) / float(l + 1);
        last = here;
        here = next;
    }
    return vec4(henyey_greenstein(0.594, c) * (1.0 + 27.1 * c * c) / 16.4 + 0.5 * henyey_greenstein(0.985, c), more);
}

// How much the small heads and creases at a place face the sun, -1..1: only what they add to the shape without them.
float weather_facing = 0.0;
// Sunlight that has met up to four droplets. `seen_through`: how deep it is from the eye to here.
vec3 weather_glow_lit(vec3 at, WeatherPoint p, float foot, vec3 sunlight, vec3 to_sun, vec4 phase, float seen_through, float many) {
    // In a coarser field what shades it is coarser, too, and so are the volumes of light.
#ifdef CLOUD_BOXES
    float coarse = p.voxel * (1.0 + p.next) / box_voxel(0);
#else
    const float coarse = 1.0;
#endif
    vec3 next = at + 8.0 * coarse * to_sun;
    vec3 near_by = at + 32.0 * coarse * to_sun;
    vec3 far_by = at + 80.0 * coarse * to_sun;
    WeatherPoint fine = weather_body(next, foot);
    float fine_water = weather_droplets(next, fine, foot);
    float slope = p.shape && fine.shape ? ((p.whole - p.excess) - (fine.whole - fine.excess)) * (WEATHER_SHAPE_M / (8.0 * coarse)) : 0.0;
    weather_facing = slope / (1.0 + abs(slope));
    float tau = WEATHER_GLOW_EXTINCTION * coarse *
                (16.0 * fine_water +
                 32.0 * weather_coarse(near_by, weather_body(near_by, foot), max(foot, 5.0 * coarse)) +
                 64.0 * weather_coarse(far_by, weather_body(far_by, max(foot, 40.0)), max(foot, 40.0 * coarse)));
    tau = mix(tau, 1.5, many);  // as in weather_lit
    tau += (WEATHER_GLOW_EXTINCTION / WEATHER_LIGHT_EXTINCTION) *
           weather_light(sun_depth, veiled.air, at + 112.0 * coarse * to_sun).r;
    // Only where the sun itself gets to: in shade and under rain small bumps look like dirt.
    weather_facing *= (1.0 - smoothstep(3.0, 14.0, tau)) * (1.0 - smoothstep(4.0, 10.0, foot));
    // Over a depth u light meets n droplets as often as exp(-u) u^n / n! says.
    float u = tau + seen_through;
    return WEATHER_BRIGHT * sunlight * (exp(-tau) * dot(phase, vec4(1.0, u, u * u / 2.0, u * u * u / 6.0)));
}

// Light that goes every way alike.
vec3 weather_glow_from(vec3 at) { return weather_light(open_volume, veiled.air, at).xyz; }
// How much of the way from the shade of a cloud to its sunlit side is taken back (clouds::Look::shade).
float weather_lift = 0.0;
vec3 weather_glow_sum(vec3 at, vec3 from, vec3 sunlight, CloudLight light) {
    if (weather_lift > 0.0) {
        float lit = 0.0795774715 * 2.0 * max(light.to_sun.z, 0.1);  // as right behind a sunlit rim (weather_behind_rim)
        from.z = from.z < lit ? lit * pow(max(from.z, 1.0e-6) / lit, 1.0 - weather_lift) : from.z;
    }
    return WEATHER_BRIGHT * (sunlight * (1.12 * from.z) + (light.from_sky * from.x + light.from_ground * from.y) * 0.159154943);
}
vec3 weather_glow_thrown(vec3 at, vec3 sunlight, CloudLight light) { return weather_glow_sum(at, weather_glow_from(at), sunlight, light); }

#ifdef CLOUD_BOXES
// Light from the sun that goes every way, right behind the rim of a cloud that is lit by it: twice as much some 50 m deep as at
// the rim itself (in_layers in clouds_weather_thrown.comp), and less and less outside.
float weather_behind_rim(float inside, float sun_height) {
    float h = max(sun_height, 0.1);
    return inside > 0.0 ? 3.0 * h + 2.0 - 3.0 * h * exp(-WEATHER_THROWN_EXTINCTION * inside / h) : 1.0 + exp(inside / 60.0);
}
// Light in a calm sheet some 400 m deep, `inside` metres under its upper rim (in_layers in clouds_weather_thrown.comp): x from the sky,
// y from the sun.
vec2 weather_under_top(float inside, float sun_height) {
    float left = max(1.0 - 0.0024 * max(inside, 0.0), 0.2);
    float h = max(sun_height, 0.1);
    return vec2(left, (3.0 * h + 2.0) * left - 3.0 * h * exp(-WEATHER_THROWN_EXTINCTION * max(inside, 0.0) / h));
}
// The same in a coarse box, where the cells of light are wider than the rolls and heads of a cloud: they hold what is right for a rim
// at a mean height, and crests would be dark and valleys bright. How far the place is behind the true rim is known, and also how far it
// is behind the mean one, from a box as coarse as the cells.
vec3 weather_glow_thrown(vec3 at, WeatherPoint p, vec3 sunlight, CloudLight light) {
    float inside = WEATHER_SHAPE_M * p.whole;
    float coarse = smoothstep(1.0, 3.0, p.voxel * (1.0 + p.next) / box_voxel(0));
    // Right under the rim of a calm sheet it changes a lot within a cell, and what the cells make of that depends on where the rim lies
    // between them: on a smooth surface that climbs slowly there would be ripples. A cell lower all of them are in the cloud.
    float high = VIPER_BOX_HIGH_M / float(box_light_layers(weather_box));
    float lower = high * weather_calm(p.fray) * (1.0 - smoothstep(0.5 * high, 1.2 * high, inside));
    float sunny = coarse + lower > 0.0 ? exp(-0.3 * weather_light(sun_depth, veiled.air, at).r) : 0.0;
    lower *= sunny;
    vec3 from = weather_glow_from(vec3(at.xy, at.z - lower));
    if (lower > 0.0) {
        from.xz *= weather_under_top(inside, light.to_sun.z) / weather_under_top(inside + lower, light.to_sun.z);
        coarse *= 1.0 - lower / high;
    }
    if (coarse > 0.0) {
        float mean = WEATHER_SHAPE_M * weather_excess(weather_field(shape_volume, veiled.air, at, 4.0 * p.voxel).x);
        float rim = weather_behind_rim(inside, light.to_sun.z);
        from.z *= mix(1.0, rim / weather_behind_rim(mean, light.to_sun.z), coarse * sunny);
        // Clouds that are smaller than a cell are not known in there at all, only the air around them: they would be black dots. Their light
        // is that of a small cloud that stands alone, which lets much of it out at its sides.
        float alone = coarse * smoothstep(-40.0, -160.0, mean);
        from = mix(from, vec3(0.6, 0.5, 0.0795774715 * light.to_sun.z * 0.7 * rim), alone);
    }
    return weather_glow_sum(at, from, sunlight, light);
}
#else
vec3 weather_glow_thrown(vec3 at, WeatherPoint p, vec3 sunlight, CloudLight light) { return weather_glow_thrown(at, sunlight, light); }
#endif

#ifdef CLOUD_BOXES
// What one sees over the cloud the ray is in: the open sky with its veils, and middle cloud, from below; w how much of the sky that takes.
vec3 weather_open_sky = vec3(0.0);
vec4 weather_mid_sky = vec4(0.0);
void weather_look_up(vec3 at, vec3 sunlight, float straight, float let_through, CloudLight whole) {
    const float even = 0.3183099 * whole.to_sun.z;
    // What veils have scattered comes from them (veil_lit in clouds_veils.glsl).
    float deep = -log(max(straight, 1.0e-6)) / 0.45;
    weather_open_sky = 0.159154943 * whole.from_sky * let_through + sunlight * (0.3183099 * max(whole.to_sun.z, 0.12) * (1.0 - exp(-deep)) / (1.0 + 0.13 * deep));
    vec4 by = textureLod(air_places, vec3(at.xy / VIPER_AROUND_M, 2.0), 0.0);
    float taken = by.w;
    // Not where low or middle cloud is all but closed: rain is dark.
    float fair = (1.0 - smoothstep(0.65, 0.95, by.x)) * (1.0 - smoothstep(0.4, 0.75, by.w));
    weather_lift = pc.shade * fair;
    weather_bright = mix(1.0, pc.bright, fair);
    float low_top = textureLod(air_places, vec3(at.xy / VIPER_AROUND_M, 0.0), 0.0).z;
    float much = clamp(taken / 0.7, 0.0, 1.0) * (1.0 - smoothstep(200.0, 700.0, at.z + CLOUDS_BASE_M - low_top));
    // Not from under low cloud that is all but closed: that hides it.
    much *= 1.0 - smoothstep(0.35, 0.70, by.x);
    weather_mid_sky = vec4((sunlight * even + 0.159154943 * whole.from_sky) * (let_through * (1.0 - min(taken / max(much, 0.05), 0.75))), much);
}
#endif

// Light that has got through a cloud whose rim the ray leaves at `t`, turned aside on its way: it comes from all of what lies
// ahead there. Behind the head of a cumulus that is a third the rest of the cloud, the rest the sky or the ground; behind a sheet
// all of it, or its thin places would show as blue lines. `deep`: as in weather_march. Where that is so
// little that a ray may as well end in the cloud, both look alike, or rims would be speckled.
// The ground is not known here: `shown` is the share of that light that comes from what lies behind all clouds.
vec3 weather_glow_through(CloudRay ray, float t, float deep, vec3 sunlight, CloudLight light, out float shown) {
    vec3 at = weather_ray_at(ray, t);
    vec3 from = weather_glow_from(at);
    vec3 own = weather_glow_sum(at, from, sunlight, light);
    // Where hardly any light comes from the sky, cloud is what one sees above, and where clouds shade the ground, below.
    #ifdef CLOUD_BOXES
    vec3 above = mix(mix(own, weather_open_sky, smoothstep(0.1, 0.35, from.x)), weather_mid_sky.rgb, weather_mid_sky.a);
#else
    vec3 above = mix(own, 0.159154943 * light.from_sky, at.z < veiled.reach.z ? 0.0 : smoothstep(0.1, 0.35, from.x));
#endif
    float lit = weather_light(sun_depth, veiled.air, at).g;
    float down = 1.0 - smoothstep(-0.05, 0.05, ray.climb);
    float aside = WEATHER_SHAPES ? 1.0 - mix(1.0, 0.3, smoothstep(WEATHER_GLOW_ENDS, 0.55, deep)) : 0.0;
    shown = aside * down * lit;
    return own * (1.0 - aside + aside * down * (1.0 - lit)) + above * (aside * (1.0 - down));
}
// How little of that comes from the next cloud on the ray, `gap` metres on.
float weather_glow_gap(float gap) { return gap / (gap + 150.0); }

// What light that goes every way adds over a step `tau` deep, from where it is as bright as `here` to `next`. `deep`: as in weather_march.
vec3 weather_glow_step(inout float deep, float ends, float tau, vec3 here, inout vec3 next) {
    float left_over = exp(-(WEATHER_THROWN_EXTINCTION / WEATHER_GLOW_EXTINCTION) * tau);
    if (deep * left_over < ends) {
        // It ends right where so much is left, not with the step: or where steps end would show as contour lines.
        float part = clamp(log(deep / ends) / max(-log(left_over), 1.0e-4), 0.0, 1.0);
        next = mix(here, next, part);
        left_over = min(ends / deep, 1.0);
    }
    float taken = 0.5 * deep * (1.0 - left_over);
    deep *= left_over;
    return taken * (here + next);
}

// How far it is from here to the next cloud, or to the next moist air (VIPER_WEATHER_CLEAR_KINDS), whatever
// the direction.
const int WEATHER_CLOUD = 0;
const int WEATHER_MOIST_AIR = 1;
float weather_clear(vec3 at, int kind) {
#ifdef CLOUD_BOXES
    #ifdef NEAR
    if (weather_close) {
        return box_clear(lanes, 0, at);
    }
#endif
    float far = weather_far(at);
    int box = box_of(far);
    float clear = box_clear(lanes, box, at);
    if (box == VIPER_BOXES - 1) {
        return clear;
    }
    // It knows of no cloud that is only in the next one, and where the two are blended there may be some of either.
    float alone = box_alone(box) - far;
    return min(clear, alone > 0.0 ? max(alone, 0.5 * box_voxel(box)) : box_clear(lanes, box + 1, at));
#else
    vec3 cells = vec3(VIPER_WEATHER_CLEAR_SIZE, VIPER_WEATHER_CLEAR_SIZE, VIPER_WEATHER_CLEAR_LAYERS);
    ivec3 c = ivec3(floor(weather_place(veiled.air, at) * cells));
    c.xy &= VIPER_WEATHER_CLEAR_SIZE - 1;
    c.z = clamp(c.z, 0, VIPER_WEATHER_CLEAR_LAYERS - 1) + kind * VIPER_WEATHER_CLEAR_LAYERS;
    return texelFetch(lanes, c, 0).r * VIPER_WEATHER_CLEAR_M;
#endif
}

#ifndef CLOUD_BOXES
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
    return (sunlight * (phase * exp(-0.6 * tau) + many) + (light.from_sky * open.x + light.from_ground * (0.5 * open.y * ground_lit)) * WEATHER_ALL_ROUND) * weather_hung(at, WEATHER_HUNG);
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

#endif

// The shortest step through a cloud `t` metres away.
float weather_finest(float t) {
#ifdef CLOUD_BOXES
    return clamp(0.0016 * t, 5.0, 400.0);  // the farther the coarser are the boxes, too
#else
    return clamp(0.0016 * t, 5.0, 40.0);
#endif
}

// The graphics card runs neighbouring rays in step: one that does something else makes all of them wait. Most steps go through air and
// cost little, so after each step in a cloud the rays that look for one take so many. With more of them those in a cloud wait too long:
// 2 and 8 were slower, and to look until all have found one was slower than single steps.
const int WEATHER_LOOKS_AT_ONCE = 4;

CloudMarch weather_march(CloudRay ray, CloudLight light, float start, float end, int samples) {
    CloudMarch seen = CloudMarch(vec3(0.0), 1.0, 0.0, 0.0);
    float t = start;
    bool in_cloud = false;
    CloudLight whole = light;
    float before = start;  // the last place known to be outside, and how dry it is
    float before_over = -1.0;
    float here_sigma = 0.0;
    float here_fray = 0.0;
    vec3 here_light = vec3(0.0);
    vec3 sunlight = vec3(0.0);
    vec3 all_sunlight = vec3(0.0);  // with what veils over the clouds have scattered
    bool unlit = true;
    float shown = 0.0;  // since the light was last looked at
    float ahead = 0.10 * henyey_greenstein(0.96, dot(ray_dir, frame.sun_dir.xyz));
    float opacity = 0.0;
    float squares = 0.0;  // of the distance, by weight
    bool here_shape = false;
    // How much of the light that goes every way gets out to the eye from here: it comes from far deeper than one
    // sees.
    float deep = 1.0;
    // A march that takes over in the midst of a cloud ends where the one before would have: else it adds light from deeper in, and a line
    // shows wherever it begins. The far view does without: there it does not show, and would take a twentieth longer.
#ifdef FAR_VIEW
    const float left_before = 1.0;
#else
    float left_before = weather_left_before;
#endif
    float deep_before = pow(left_before, WEATHER_THROWN_EXTINCTION / WEATHER_GLOW_EXTINCTION);
    float ends = min(WEATHER_GLOW_ENDS / deep_before, 1.0);
    vec3 here_thrown = vec3(0.0);
    float left_at = start;  // where the ray has left the last cloud
    float behind_shown = 0.0;
    float facing = 0.0;  // of the surface the ray came in through (weather_facing)
    vec4 glow_phase = weather_glow_phase(dot(ray_dir, frame.sun_dir.xyz));
    int left = samples;
    while (left > 0 && t < end) {
        // Of the last step through air. Set to nothing, for else the driver makes a slower loop of it (a tenth of the far view).
        vec3 at = vec3(0.0);
        WeatherPoint p = WeatherPoint(0.0, 0.0, false, 0.0, 0.0, 0.0, 0.0);
        float foot = 0.0;
        float over = 0.0;
        bool found = false;
        for (int k = 0; k < WEATHER_LOOKS_AT_ONCE && left > 0 && t < end && !in_cloud && !found; ++k, --left) {
            ray_does(RAY_IN_AIR);
            foot = WEATHER_CALM * ray.spread * t;
            float pace = cloud_pace(t, end, float(left), float(samples));
            float finest = weather_finest(t);
            at = weather_ray_at(ray, t);
#ifdef CLOUD_BOXES
            // Coarser than in the skies that are not shapes alone: where one begins is looked for between two steps anyway.
            float least = max(max(3.0 * finest, foot), pace);
#else
            float least = max(max(1.5 * finest, foot), pace);
#endif
            float shortest = max(max(finest, foot), pace);
            // Far clouds are read more coarsely, which makes them wider than the map knows.
            float clear = weather_clear(at, WEATHER_CLOUD) - 2.0 * foot;
            if (clear > least) {
                before = t;
                before_over = -1.0;
                t += clear;
                continue;
            }
            p = weather_body(at, foot);
            float unseen = weather_beyond(p, foot);
            float room = (-p.excess - unseen - (foot > p.voxel ? 0.0 : weather_most(p))) * (p.shape ? 0.8 * WEATHER_SHAPE_M : 1.0 / WEATHER_STEEPEST);
            if (room > least) {
                before = t;
                before_over = p.excess;
                t += room;
                continue;
            }
            over = weather_detailed(at, p, foot) + unseen;
            if (over <= 0.0) {
                before = t;
                before_over = over;
#ifdef NEAR
                // As far as the rim is away: a longer step misses where a cloud is thin, and its rim becomes a staircase that runs along it as
                // the head turns.
                t += p.shape ? clamp(-0.9 * over * WEATHER_SHAPE_M, shortest, 2.0 * least) : least;
#else
                // Far off a small cloud fits between two steps: one ray would find it and the next one not.
                t += p.shape ? max(-over * WEATHER_SHAPE_M, 0.6 * least) : least;
#endif
                continue;
            }
            found = true;
        }
        if (found) {
            // Just crossed: where does it begin?
            float low = before;
            float high = t;
            float low_over = max(before_over, -1.0);
            float high_over = over;
            for (int k = 0; k < 4 && high - low > max(0.5 * foot, 1.5); ++k) {
                ray_does(RAY_IN_AIR);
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
            float aside = WEATHER_GLOWS ? (deep - seen.transmittance) * weather_glow_gap(t - left_at) : 0.0;
            if (aside > 0.004) {
#ifdef CLOUD_BOXES
                // How bright a sheet above is one need not guess: the ray has just got there.
                weather_mid_sky.rgb = weather_glow_thrown(weather_ray_at(ray, t + 40.0), all_sunlight, light);
#endif
                seen.light += aside * weather_glow_through(ray, left_at, deep_before * deep, all_sunlight, light, behind_shown);
                deep -= aside * (1.0 - behind_shown);  // what comes from behind comes from this cloud now
            }
            // The far view, or an eye in the midst of a cloud, begins inside.
            here_sigma = t > start ? 0.0 : WEATHER_VIEW_EXTINCTION * weather_coarse(at, p, foot);
            here_fray = 1.0;
            here_shape = p.shape;
            unlit = true;
            sunlight = cloud_sunlight(t);
            if (WEATHER_GLOWS) {
                vec3 there = weather_ray_at(ray, t);
                float straight = veils_leave(vec3(there.xy, there.z + CLOUDS_BASE_M), light.to_sun, 2.0);
                float let_through = veils_let_through(straight, there.xy);
                all_sunlight = sunlight * let_through;
#ifdef CLOUD_BOXES
                weather_look_up(there, sunlight, straight, let_through, whole);
#endif
                sunlight *= straight;
#ifdef CLOUD_BOXES
                // Under a grey sheet there is as little of the blue sky as of the sun.
                light.from_sky = whole.from_sky * let_through;
                light.from_ground = whole.from_ground * let_through;
#endif
            }
        }
        if (!in_cloud || left <= 0 || t >= end) {
            continue;
        }
        foot = WEATHER_CALM * ray.spread * t;
        float pace = cloud_pace(t, end, float(left), float(samples));
        float finest = weather_finest(t);
        --left;
        ray_does(RAY_IN_CLOUD);
        float to_eye = left_before * seen.transmittance;
        // Nothing shows here any more but how bright it is deeper in.
        bool blind = WEATHER_GLOWS && to_eye < CLOUD_HIDDEN;
        float stride = max(finest, max(foot, 0.5 * pace)) * mix(3.5, 1.0, smoothstep(0.1, 0.6, to_eye));
        // Thin cloud hides little and changes slowly, the more so where no small eddies tear it.
        stride *= here_shape ? mix(1.0, 0.7, smoothstep(0.5, 0.95, to_eye)) * mix(2.2, 1.0, smoothstep(0.42, 0.75, here_fray)) : mix(1.8, 1.0, smoothstep(0.015, 0.1, here_sigma / WEATHER_VIEW_EXTINCTION));
        #ifdef CLOUD_BOXES
        // A smooth grey sheet has nothing small in it at all: its rim is some 100 m deep.
        stride *= 1.0 + 2.0 * (1.0 - smoothstep(0.04, 0.12, here_fray));
#endif
        float calm = here_shape ? 0.0 : 1.0 - smoothstep(0.01, 0.04, here_fray);
        stride = max(stride, calm * min((WEATHER_SHAPES ? 0.3 : 0.15) / max(here_sigma, 0.005), 15.0 + 0.02 * t));
        stride = blind ? max(stride, 45.0) : stride;
        float next_t = min(t + stride, end);
        vec3 there = weather_ray_at(ray, next_t);
        float next_foot = max(WEATHER_CALM * ray.spread * next_t, 0.3 * stride);
        p = weather_body(there, next_foot);
        // The smallest eddies only while there is something to see of them.
        float droplets = to_eye > (p.shape ? 0.12 : 0.4) ? weather_droplets(there, p, next_foot) : weather_coarse(there, p, next_foot);
        float sigma = WEATHER_VIEW_EXTINCTION * droplets;
        vec3 next_light = here_light;
        vec3 next_thrown = here_thrown;
        if (unlit || blind || (sigma > 0.0 && shown > (here_fray < 0.1 ? 0.2 : CLOUD_SHOWN))) {
            ray_does(RAY_LIGHT);
            float slope = abs(ray.climb * ray.centre + next_t) / ray.centre;
            // The light is looked at again after so much has been seen: of what is less there is only the last look. A march that takes over
            // there must not know better.
            float seen_through = -log(max(weather_left_before * seen.transmittance, CLOUD_SHOWN));
            float many = there.z > veiled.air.z ? smoothstep(120.0, 900.0, ray.spread * next_t / max(slope, 0.01)) : 0.0;
            next_light = blind ? vec3(0.0) : WEATHER_GLOWS ? weather_glow_lit(there, p, next_foot, sunlight, light.to_sun, glow_phase, seen_through, many)
                                 : weather_lit(there, p, next_foot, sunlight, light, ahead, many);
            next_thrown = WEATHER_GLOWS ? weather_glow_thrown(there, p, all_sunlight, light) : vec3(0.0);
#ifdef CLOUD_BOXES
            // The cells this light is kept in know nothing of small heads and creases: with the same light on all their sides a cloud looks
            // molten. Most of it comes from where the sun is. Not on a calm sheet.
            // Light from deep inside comes out through the same head: what the ray has met at the surface counts for all of it.
            float here_facing = to_eye > 0.12 ? (1.0 - weather_calm(p.fray)) * weather_facing : 0.0;  // else nobody has looked at the small ones here
            facing = unlit ? here_facing : to_eye > 0.25 ? mix(facing, here_facing, 0.4) : facing;
            next_thrown *= 1.0 + pc.relief * facing;
#endif

            shown = 0.0;
        }
        if (unlit) {
            here_light = next_light;
            here_thrown = next_thrown;
            unlit = false;
        }
        float tau = 0.5 * (here_sigma + sigma) * (next_t - t);
        float through = exp(-tau);
        float weight = seen.transmittance * (1.0 - through);
        seen.light += 0.5 * weight * (here_light + next_light);
        if (WEATHER_GLOWS) {
            seen.light += weather_glow_step(deep, ends, tau, here_thrown, next_thrown);
        }
        float middle = 0.5 * (t + next_t);
        seen.distance += weight * middle;
        squares += weight * middle * middle;
        opacity += weight;
        shown += weight;
        if (weight > 0.002) {
            seen.farthest = next_t;
        }
        seen.transmittance *= through;
        if (WEATHER_GLOWS ? deep <= ends * 1.0001 : seen.transmittance < CLOUD_HIDDEN) {
            seen.light += WEATHER_GLOWS ? deep * next_thrown : next_light * seen.transmittance;
            seen.transmittance = 0.0;
            deep = 0.0;
            break;
        }
        t = next_t;
        here_sigma = sigma;
        here_fray = p.fray;
        here_shape = p.shape;
        here_light = next_light;
        here_thrown = next_thrown;
        if (sigma <= 0.0) {
            in_cloud = false;
            left_at = t;
            before = t;
            before_over = -0.01;
            t += finest;
        }
    }
    if (opacity > 0.0) {
        seen.distance /= opacity;
    }
    seen.farthest = in_cloud && t >= end ? end : seen.farthest;
    if (WEATHER_GLOWS && deep < 0.996) {
        seen.transmittance = left_before * seen.transmittance < CLOUD_HIDDEN ? 0.0 : seen.transmittance;
        // What the ray has yet to see but for the light that goes straight on: that belongs to what comes behind.
        float aside = 1.0 - seen.transmittance / max(deep, 1.0e-4);
#ifdef NEAR
        // The next march takes over in the midst of a cloud, and shows as much of it as gets through here. The rest is
        // from here on, or a line would show where it begins.
        for (int k = 0; k < 6 && in_cloud && deep > ends * 1.0001; ++k) {
            float next_t = t + 45.0;
            vec3 there = weather_ray_at(ray, next_t);
            WeatherPoint p = weather_body(there, 15.0);
            float sigma = WEATHER_VIEW_EXTINCTION * weather_coarse(there, p, 15.0);
            vec3 next_thrown = weather_glow_thrown(there, p, all_sunlight, light);
            seen.light += aside * weather_glow_step(deep, ends, 0.5 * (here_sigma + sigma) * 45.0, here_thrown, next_thrown);
            t = next_t;
            here_sigma = sigma;
            here_thrown = next_thrown;
            in_cloud = sigma > 0.0;
            left_at = t;
        }
#endif
        float next = in_cloud ? t : -1.0;  // where the ray goes on in cloud that only the far view shows
        if (!in_cloud && left_at <= end && end - t < 60.0 && weather_body(weather_ray_at(ray, end + 20.0), 35.0).excess > 0.0) {
            next = end;
        }
#ifdef NEAR
#ifdef CLOUD_BOXES
        weather_close = false;
#endif
        float ahead_at = max(t, STRETCH.y);
        for (int k = 0; k < 10 && next < 0.0 && end >= STRETCH.y - 1.0; ++k) {
            vec3 on = weather_ray_at(ray, ahead_at);
            float clear = weather_clear(on, WEATHER_CLOUD);
            next = clear <= 0.0 && weather_body(on, 60.0).excess > 0.0 ? ahead_at : -1.0;
            ahead_at += max(clear, 90.0);
        }
#endif
        float open = next < 0.0 ? 1.0 : in_cloud ? 0.0 : weather_glow_gap(next - left_at);
        vec3 cloud = next < 0.0 ? vec3(0.0) : in_cloud ? here_thrown : weather_glow_thrown(weather_ray_at(ray, next + 40.0), all_sunlight, light);
#ifdef CLOUD_BOXES
        weather_mid_sky.rgb = next < 0.0 ? weather_mid_sky.rgb : cloud;
#endif
        aside *= deep;
        seen.light += aside * (1.0 - open) * cloud;
        if (open > 0.0) {
            seen.light += aside * open * weather_glow_through(ray, left_at, deep_before * deep, all_sunlight, light, behind_shown);
            // How much of what shows through is sharp is worked out where it is known (clouds_upsample.frag).
            seen.transmittance += aside * open * behind_shown;
            seen.transmittance = left_before * seen.transmittance < CLOUD_HIDDEN ? 0.0 : seen.transmittance;
        }
    }
#ifndef CLOUD_BOXES
    if (veiled.turn.w > 0.0) {
        float spread = opacity > 0.0 ? sqrt(max(squares / opacity - seen.distance * seen.distance, 0.0)) : 0.0;
        weather_add_soft(seen, ray, light, start, end, spread);
    }
#endif
    return seen;
}

#endif
