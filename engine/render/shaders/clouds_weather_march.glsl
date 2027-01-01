// The march through the weather's clouds (clouds_weather.glsl) along one ray, and the light in them.
#ifndef VIPER_CLOUDS_WEATHER_MARCH_GLSL
#define VIPER_CLOUDS_WEATHER_MARCH_GLSL
// The boxes are used around the first eye.
#define BOXES_MIDDLE frame.views[0].cloud_eye.xy
#include "clouds_weather.glsl"

layout(set = 1, binding = 12) uniform sampler2DArray veil_map;
layout(set = 1, binding = 11, std140) uniform WeatherFarBlock {
    CloudsFar veiled;
};
#define VEIL_MAP veil_map
#define VEIL_LIST veiled.veils
#include "clouds_veils.glsl"

// March pixels to a sample: what is smaller is drawn as a soft rim, or it would shimmer when the head
// turns.
const float WEATHER_CALM = 1.6;

// The far view begins where the near one ends, maybe in the midst of a cloud: what that has left of the light from there.
float weather_left_before = 1.0;

struct WeatherPoint {
    float excess;  // how far inside, over WEATHER_SHAPE_M, without the smallest eddies
    float fray;    // how crisp the cloud is there (clouds_weather.glsl)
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
    vec2 f = weather_field(shape_volume, at, foot);
    float excess = weather_excess(f.x);
    return WeatherPoint(excess, f.y, box_voxel(weather_box), weather_next, excess);
}

// How much what is too small for the field changes it at most.
float weather_most(WeatherPoint p) {
    return 1.5 * (1.0 + p.next) * dot(weather_shape_relief(p.voxel, p.fray), vec2(1.0)) / WEATHER_SHAPE_M;
}

// The mean of the heads in the tile: with it, the coarser the box the larger its clouds would be.
const float WEATHER_HEADS_MEAN = 0.26;
// The smallest eddies of a field with such voxels (clouds_weather_noise.comp): x heads, y wisps.
vec2 weather_small(vec3 at, float voxel, float foot) {
    float tile_m = VIPER_WEATHER_NOISE_VOXELS * voxel;
    float lod = log2(max(foot * (float(VIPER_WEATHER_NOISE_SIZE) / tile_m), 1.0));
    return WEATHER_NOISE_MOST * (2.0 * textureLod(detail_volume, at / tile_m, lod).rg - 1.0);
}

// With the smallest eddies, as far as they are not smaller than a sample.
float weather_detailed(vec3 at, WeatherPoint p, float foot) {
    // Deep in a cloud and far from one they change nothing that shows.
    float most = weather_most(p);
    float shows = 1.0 - smoothstep(1.0, 1.5, (abs(p.excess) - 0.25) / (most + 1.0e-6));
    if (foot > p.voxel || shows <= 0.0 || most < 1.0e-3) {
        return p.excess;
    }
    vec2 small = weather_small(at, p.voxel, foot);
    small.x -= WEATHER_HEADS_MEAN;
    float moved = dot(weather_shape_relief(p.voxel, p.fray), small);
    if (p.next > 0.0) {
        moved = mix(moved, dot(weather_shape_relief(2.0 * p.voxel, p.fray), weather_small(at, 2.0 * p.voxel, foot) - vec2(WEATHER_HEADS_MEAN, 0.0)), p.next);
    }
    return p.excess + shows * moved / WEATHER_SHAPE_M;
}

// The droplets there, g/kg.
float weather_droplets(vec3 at, inout WeatherPoint p, float foot) {
    float here = weather_detailed(at, p, foot);
    p.whole = here;
    return weather_shape_water(here * WEATHER_SHAPE_M, p.fray, at.z, foot);
}
// Without the smallest eddies.
float weather_coarse(vec3 at, WeatherPoint p, float foot) {
    return weather_shape_water(p.excess * WEATHER_SHAPE_M, p.fray, at.z, foot);
}

// The light in two parts: light that has met a few droplets still knows where it came from and shows what is
// small, light that has met many goes every way alike (clouds_weather_thrown.comp). All numbers were fitted to pictures of
// the same clouds for which light had been followed from droplet to droplet.
//
// Half of the light that meets a droplet goes on within a few degrees and counts as not scattered at all: so a view gets
// twice as deep as the droplets alone would let it.
const float WEATHER_GLOW_EXTINCTION = 0.5 * WEATHER_EXTINCTION;
// A camera is set for clouds to come out white: so much brighter than they are.
const float WEATHER_GLOW_BRIGHT = 1.2;
float weather_bright = 1.0;  // clouds::Look::bright, as much of it as holds here
#define WEATHER_BRIGHT (WEATHER_GLOW_BRIGHT * weather_bright)
// Of sunlight that has met two to four droplets so much gets out to the eye: the way it has gone aside is longer than the depths it is worked out from.
const float WEATHER_GLOW_STRAIGHT = 0.48;
// Where so little of the light that goes every way gets out to the eye the march ends.
const float WEATHER_GLOW_ENDS = 0.2;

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
vec3 weather_glow_lit(vec3 at, WeatherPoint p, float foot, vec3 sunlight, vec3 to_sun, vec4 phase, float seen_through) {
    // In a coarser field what shades it is coarser, too, and so are the volumes of light.
    float coarse = p.voxel * (1.0 + p.next) / box_voxel(0);
    vec3 next = at + 8.0 * coarse * to_sun;
    vec3 near_by = at + 32.0 * coarse * to_sun;
    vec3 far_by = at + 80.0 * coarse * to_sun;
    WeatherPoint fine = weather_body(next, foot);
    float fine_water = weather_droplets(next, fine, foot);
    float slope = ((p.whole - p.excess) - (fine.whole - fine.excess)) * (WEATHER_SHAPE_M / (8.0 * coarse));
    weather_facing = slope / (1.0 + abs(slope));
    float tau = WEATHER_GLOW_EXTINCTION * coarse *
                (16.0 * fine_water +
                 32.0 * weather_coarse(near_by, weather_body(near_by, foot), max(foot, 5.0 * coarse)) +
                 64.0 * weather_coarse(far_by, weather_body(far_by, max(foot, 40.0)), max(foot, 40.0 * coarse)));
    tau += (WEATHER_GLOW_EXTINCTION / WEATHER_LIGHT_EXTINCTION) *
           weather_light(sun_depth, at + 112.0 * coarse * to_sun).r;
    // Only where the sun itself gets to: in shade and under rain small bumps look like dirt.
    weather_facing *= (1.0 - smoothstep(3.0, 14.0, tau)) * (1.0 - smoothstep(4.0, 10.0, foot));
    // Over a depth u light meets n droplets as often as exp(-u) u^n / n! says.
    float u = tau + seen_through;
    // Depths read from a coarser field are too even, without the thin places where most of this light gets through (against followed light).
    float straight = WEATHER_GLOW_STRAIGHT * sqrt(coarse);
    return WEATHER_BRIGHT * sunlight * (exp(-tau) * dot(phase, vec4(1.0, straight * vec3(u, u * u / 2.0, u * u * u / 6.0))));
}

// Light that goes every way alike.
vec3 weather_glow_from(vec3 at) { return weather_light(open_volume, at).xyz; }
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
    float sunny = coarse + lower > 0.0 ? exp(-0.3 * weather_light(sun_depth, at).r) : 0.0;
    lower *= sunny;
    vec3 from = weather_glow_from(vec3(at.xy, at.z - lower));
    if (lower > 0.0) {
        from.xz *= weather_under_top(inside, light.to_sun.z) / weather_under_top(inside + lower, light.to_sun.z);
        coarse *= 1.0 - lower / high;
    }
    if (coarse > 0.0) {
        float mean = WEATHER_SHAPE_M * weather_excess(weather_field(shape_volume, at, 4.0 * p.voxel).x);
        float rim = weather_behind_rim(inside, light.to_sun.z);
        from.z *= mix(1.0, rim / weather_behind_rim(mean, light.to_sun.z), coarse * sunny);
        // Clouds that are smaller than a cell are not known in there at all, only the air around them: they would be black dots. Their light
        // is that of a small cloud that stands alone, which lets much of it out at its sides.
        float alone = coarse * smoothstep(-40.0, -160.0, mean);
        from = mix(from, vec3(0.6, 0.5, 0.0795774715 * light.to_sun.z * 0.7 * rim), alone);
    }
    return weather_glow_sum(at, from, sunlight, light);
}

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
    vec3 above = mix(mix(own, weather_open_sky, smoothstep(0.1, 0.35, from.x)), weather_mid_sky.rgb, weather_mid_sky.a);
    float lit = weather_light(sun_depth, at).g;
    float down = 1.0 - smoothstep(-0.05, 0.05, ray.climb);
    float aside = 1.0 - mix(1.0, 0.3, smoothstep(WEATHER_GLOW_ENDS, 0.55, deep));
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

// How far it is from here to the next cloud, whatever the direction.
float weather_clear(vec3 at) {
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
}

// --- The march ------------------------------------------------------------------------------------------------------------------
//
// Rays beside each other have to look at places beside each other and to weigh them alike. Where one of them takes a step more than the
// next, or a longer one, or leaves out what the next one looks at, there is a line between the two: contour lines on the surface of a cloud
// and stripes along its rim, and as the eye moves they wander over it like an oil film. So
// - a ray does not look for the rim of a cloud. Where there may be one it goes on in pieces, in air as in cloud, and adds up what is there;
// - each piece has four looks at the smallest eddies, evenly spread. The card takes them at once, in hardly more time than one;
// - what makes a piece longer or leaves something out does so little by little;
// - the light is looked at in the middle of what is seen, not where a piece happens to end.

// The graphics card runs neighbouring rays in step: one that does something else makes all of them wait. So many looks through clear air
// are taken at once by those that are there, while the others wait.
const int WEATHER_LOOKS_AT_ONCE = 2;

// How far the looks of a piece are apart: over a voxel, as fibres are sheets of a few metres and firm clouds are full of droplets 8 m behind
// their rim, and farther off over what a look stands for. The picture both eyes share takes the most time: it is far enough away for a
// little less.
#ifdef SHARED_VIEW
const float WEATHER_APART = 0.08;
const float WEATHER_APART_FAR = 1.5;
#else
const float WEATHER_APART = 0.06;
const float WEATHER_APART_FAR = 1.0;
#endif
// So long is a piece at least (m).
float weather_piece(float voxel, float foot) { return 4.0 * max(WEATHER_APART * voxel, WEATHER_APART_FAR * foot); }

// How wide a look at the light is, over how far the looks of a piece are apart. Where a rim lies is known no better than that: with finer light
// torn cloud gets stripes. With coarser light the small heads of cumulus are gone (weather_facing), but far clouds need it: at the horizon they
// would be specks, some bright, some dark.
#ifdef FAR_VIEW
const float WEATHER_LIT_WIDE = 2.0;
#else
const float WEATHER_LIT_WIDE = 1.0;
#endif

// How far the smallest eddies move a rim out (m). Hardly any reach farther, and what those hold does not show.
float weather_reach(float voxel, float crisp) { return 1.15 * dot(weather_shape_relief(voxel, crisp), vec2(1.0)); }

// How far there is surely no cloud from a place `inside` metres inside one (m): the field does not know that exactly.
float weather_room(float inside, float reach, float foot) { return 0.8 * (-inside - 0.5 * foot - reach); }

// A place on a ray.
struct WeatherPlace {
    float t;
    vec3 at;
    float inside;  // how far inside a cloud (m), without the smallest eddies
    float crisp;   // clouds_weather.glsl
    float voxel;   // and the next: WeatherPoint
    float next;
};
WeatherPlace weather_place(CloudRay ray, float t, float foot) {
    vec3 at = weather_ray_at(ray, t);
    WeatherPoint p = weather_body(at, foot);
    return WeatherPlace(t, at, WEATHER_SHAPE_M * p.excess, p.fray, p.voxel, p.next);
}

// How far the smallest eddies move the rim at the four looks of a piece (m), the last one at its end.
vec4 weather_eddies(vec3 from, vec3 to, float voxel, float crisp, float foot) {
    float tile_m = VIPER_WEATHER_NOISE_VOXELS * voxel;
    float lod = log2(max(foot * (float(VIPER_WEATHER_NOISE_SIZE) / tile_m), 1.0));
    vec3 at = from / tile_m;
    vec3 way = (to - from) / (4.0 * tile_m);
    vec4 heads;
    vec4 wisps;
    for (int k = 0; k < 4; ++k) {
        vec2 there = textureLod(detail_volume, at + float(k + 1) * way, lod).rg;
        heads[k] = there.x;
        wisps[k] = there.y;
    }
    vec2 relief = weather_shape_relief(voxel, crisp);
    return relief.x * (WEATHER_NOISE_MOST * (2.0 * heads - 1.0) - WEATHER_HEADS_MEAN) + relief.y * (WEATHER_NOISE_MOST * (2.0 * wisps - 1.0));
}

// What the light on a ray hangs on that is the same for hundreds of metres.
struct WeatherSky {
    float t;  // where it was worked out
    vec3 sunlight;
    vec3 all_sunlight;  // with what veils over the clouds have scattered
    CloudLight light;
};
void weather_look_around(CloudRay ray, float t, CloudLight unveiled, inout WeatherSky sky) {
    vec3 at = weather_ray_at(ray, t);
    vec3 sunlight = cloud_sunlight(t);
    float straight = veils_leave(vec3(at.xy, at.z + CLOUDS_BASE_M), unveiled.to_sun, 2.0);
    float let_through = veils_let_through(straight, at.xy);
    weather_look_up(at, sunlight, straight, let_through, unveiled);
    sky.t = t;
    sky.sunlight = sunlight * straight;
    sky.all_sunlight = sunlight * let_through;
    // Under a grey sheet there is as little of the blue sky as of the sun.
    sky.light.from_sky = unveiled.from_sky * let_through;
    sky.light.from_ground = unveiled.from_ground * let_through;
}

// What has been seen of a cloud since the light was last looked at. x: by how much of the light straight from the sun gets out to the eye
// from there, y: the same for light that goes every way.
struct WeatherShown {
    vec2 much;
    vec2 way;      // times how far that is from `from`
    vec2 squares;  // and times the square of that
    vec3 inside;   // x and y together, times how far inside it is with and without the smallest eddies (m), and how crisp
    float from;
    float left;  // how much gets through to there
};
const WeatherShown WEATHER_NOTHING = WeatherShown(vec2(0.0), vec2(0.0), vec2(0.0), vec3(0.0), 0.0, 1.0);

// The last look at the light.
struct WeatherLit {
    float t;
    vec2 bright;  // x and y as in WeatherShown, 0 where nobody has looked
    // How much the surface that is seen faces the sun, times how much is known of that, and that. Light from deep inside comes out through
    // the same head: what the ray has met at the surface counts for all of it.
    vec2 faced;
};

// How much brighter the light is on average over all that is seen than in the middle of it. With each metre it changes by about the same
// share, which the last look tells: in the shaded side of a cloud with the sun behind it is several times as bright 30 m farther in.
vec2 weather_evenly(WeatherShown shown, float middle, vec2 bright, WeatherLit last) {
    const vec2 LEAST = vec2(1.0e-9);
    vec2 grows = log(max(bright, LEAST) / max(last.bright, LEAST)) / max(middle - last.t, 1.0);
    grows = clamp(grows, -0.2, 0.2) * step(LEAST, min(bright, last.bright));
    vec2 much = max(shown.much, vec2(1.0e-7));
    vec2 own = shown.way / much;
    vec2 spread = max(shown.squares / much - own * own, vec2(0.0));
    return exp(clamp(grows * (own - (middle - shown.from)) + 0.5 * grows * grows * spread, -0.7, 0.7));
}

// How deep it is to what is seen, on average, where `from` gets through to where that begins and `to` to where it ends.
float weather_depth(float from, float to) {
    from = max(from, 1.0e-6);
    to = max(to, 1.0e-6);
    return from - to > 1.0e-3 ? 1.0 - (from * log(from) - to * log(to)) / (from - to) : -log(from);
}

// Adds the light of all that to `light`; returns that which goes every way there. `apart`: how far the looks were (m), `left`: how much gets
// through all of it.
vec3 weather_light_up(CloudRay ray, WeatherPlace here, WeatherShown shown, float apart, float left, vec4 phase, WeatherSky sky, inout WeatherLit last,
                      inout vec3 light) {
    ray_does(RAY_LIGHT);
    float all = 1.0 / (shown.much.x + shown.much.y);
    float middle = shown.from + (shown.way.x + shown.way.y) * all;
    vec3 inside = shown.inside * all;
    vec3 at = weather_ray_at(ray, middle);
    float foot = max(WEATHER_CALM * ray.spread * middle, WEATHER_LIT_WIDE * apart);
    WeatherPoint p = WeatherPoint(inside.y / WEATHER_SHAPE_M, inside.z, here.voxel, here.next, inside.x / WEATHER_SHAPE_M);
    float depth = weather_depth(shown.left, left);
    vec3 lit = vec3(0.0);
    if (shown.much.x > 0.003) {
        lit = weather_glow_lit(at, p, foot, sky.sunlight, sky.light.to_sun, phase, min(depth, -log(CLOUD_SHOWN)));
        // The cells this light is kept in know nothing of small heads and creases: with the same light on all their sides a cloud looks
        // molten. Most of it comes from where the sun is. Not on a calm sheet, and not on what dissolves: that has no heads, it would get a wrinkled skin.
        float learns = (1.0 - pow(0.6, shown.much.x / CLOUD_SHOWN)) * smoothstep(0.15, 0.35, exp(-depth));
        last.faced = mix(last.faced, vec2(weather_firm(p.fray) * (1.0 - weather_calm(p.fray)) * weather_facing, 1.0), learns);
    }
    vec3 thrown = weather_glow_thrown(at, p, sky.all_sunlight, sky.light) * (1.0 + pc.relief * last.faced.x / max(last.faced.y, 1.0e-4));
    vec2 bright = vec2(lit.g, thrown.g);
    vec2 evenly = weather_evenly(shown, middle, bright, last);
    light += shown.much.x * evenly.x * lit + shown.much.y * evenly.y * thrown;
    last.t = middle;
    last.bright = bright;
    return thrown;
}

// Of what gets through a cloud that is all but opaque nothing is shown, or all behind it would have to be worked out. It fades: cut off it
// would end in a line.
float weather_shows(float left) { return smoothstep(0.5 * CLOUD_HIDDEN, 2.0 * CLOUD_HIDDEN, left); }

// Where a march stops: what weather_march knows by then.
struct WeatherEnd {
    float t;
    float end;
    float deep;  // and the next: see there
    float ends;
    float deep_before;
    float left_before;
    float here_sigma;
    vec3 here_thrown;
    float left_at;
    bool in_cloud;
};

// What the ray has yet to see but for the light that goes straight on: that belongs to what comes behind.
void weather_goes_on(inout CloudMarch seen, CloudRay ray, WeatherEnd stop, vec3 all_sunlight, CloudLight light) {
    float behind_shown = 0.0;
    seen.transmittance *= weather_shows(stop.left_before * seen.transmittance);
    float aside = 1.0 - seen.transmittance / max(stop.deep, 1.0e-4);
#ifdef NEAR
    // The next march takes over in the midst of a cloud, and shows as much of it as gets through here. The rest is
    // from here on, or a line would show where it begins.
    for (int k = 0; k < 6 && stop.in_cloud && stop.deep > stop.ends * 1.0001; ++k) {
        float next_t = stop.t + 45.0;
        vec3 there = weather_ray_at(ray, next_t);
        WeatherPoint p = weather_body(there, 15.0);
        float sigma = WEATHER_GLOW_EXTINCTION * weather_coarse(there, p, 15.0);
        vec3 next_thrown = weather_glow_thrown(there, p, all_sunlight, light);
        seen.light += aside * weather_glow_step(stop.deep, stop.ends, 0.5 * (stop.here_sigma + sigma) * 45.0, stop.here_thrown, next_thrown);
        stop.t = next_t;
        stop.here_sigma = sigma;
        stop.here_thrown = next_thrown;
        stop.in_cloud = sigma > 0.0;
        stop.left_at = stop.t;
    }
#endif
    float next = stop.in_cloud ? stop.t : -1.0;  // where the ray goes on in cloud that only the far view shows
    if (!stop.in_cloud && stop.left_at <= stop.end && stop.end - stop.t < 60.0 && weather_body(weather_ray_at(ray, stop.end + 20.0), 35.0).excess > 0.0) {
        next = stop.end;
    }
#ifdef NEAR
    weather_close = false;
    float ahead_at = max(stop.t, STRETCH.y);
    for (int k = 0; k < 10 && next < 0.0 && stop.end >= STRETCH.y - 1.0; ++k) {
        vec3 on = weather_ray_at(ray, ahead_at);
        float clear = weather_clear(on);
        next = clear <= 0.0 && weather_body(on, 60.0).excess > 0.0 ? ahead_at : -1.0;
        ahead_at += max(clear, 90.0);
    }
#endif
    float open = next < 0.0 ? 1.0 : stop.in_cloud ? 0.0 : weather_glow_gap(next - stop.left_at);
    vec3 cloud = next < 0.0 ? vec3(0.0) : stop.in_cloud ? stop.here_thrown : weather_glow_thrown(weather_ray_at(ray, next + 40.0), all_sunlight, light);
    weather_mid_sky.rgb = next < 0.0 ? weather_mid_sky.rgb : cloud;
    aside *= stop.deep;
    seen.light += aside * (1.0 - open) * cloud;
    if (open > 0.0) {
        seen.light += aside * open * weather_glow_through(ray, stop.left_at, stop.deep_before * stop.deep, all_sunlight, light, behind_shown);
        // How much of what shows through is sharp is worked out where it is known (clouds_upsample.frag).
        seen.transmittance += aside * open * behind_shown;
        seen.transmittance *= weather_shows(stop.left_before * seen.transmittance);
    }
}

// How far a ray has come.
struct WeatherWay {
    WeatherPlace here;
    float room;   // how far around there is surely no cloud (m)
    bool near;    // hardly any: a piece begins there
    float whole;  // how far inside a cloud it is there, with the smallest eddies (m)
    float water;  // and how much there is of it, over the most
};
// So far it has come: through air as far as there is surely no cloud.
float weather_come(WeatherWay way) { return way.here.t + (way.near ? 0.0 : way.room); }

// A jump through air ends in front of a cloud or in it: over a flat top the field only guesses how far that is. Whoever began where the jump has
// ended would miss the first metres, which are the brightest, another number of them in each ray: there would be arcs on the cloud that wander as
// the eye moves. So the ray goes back to where there is just so much room left, `least`, or at least to where it was surely outside.
void weather_step_back(CloudRay ray, WeatherPlace last, float last_room, float least, float reach, float foot, inout WeatherWay way) {
    for (int k = 0; k < 4 && (k == 0 || way.room < 0.0); ++k) {
        ray_does(RAY_IN_AIR);
        float part = clamp((last_room - least) / max(last_room - way.room, 1.0e-3), 0.0, 1.0);
        WeatherPlace there = weather_place(ray, mix(last.t, way.here.t, part), foot);
        float room = weather_room(there.inside, reach, foot);
        if (room > least) {
            last = there;
            last_room = room;
        } else {
            way.here = there;
            way.room = room;
        }
    }
    way.here = way.room < 0.0 ? last : way.here;
}

// Through air, as far as there is surely no cloud. `pace`: cloud_pace. `left`: the looks it still has.
void weather_through_air(CloudRay ray, float start, float end, float pace, inout int left, inout WeatherWay way) {
    for (int k = 0; k < WEATHER_LOOKS_AT_ONCE && !way.near && way.here.t + way.room < end && left > 0; ++k, --left) {
        ray_does(RAY_IN_AIR);
        WeatherPlace last = way.here;
        float last_room = way.room;
        float t = last.t + last_room;
        float foot = WEATHER_CALM * ray.spread * t;
        WeatherPlace here = weather_place(ray, t, foot);
        float voxel = here.voxel * (1.0 + here.next);
        float reach = foot > here.voxel ? 0.0 : weather_reach(voxel, here.crisp);
        // Far clouds are read more coarsely, which makes them wider than the map knows.
        way.room = max(weather_clear(here.at) - 2.0 * foot, weather_room(here.inside, reach, foot));
        float least = 0.5 * max(weather_piece(voxel, foot), pace);
        way.near = way.room <= least;
        way.here = here;
        if (way.near && last_room > 0.0) {
            weather_step_back(ray, last, last_room, least, reach, foot, way);
            here = way.here;
        }
        way.whole = min(here.inside, -0.5 * foot);
        way.water = 0.0;
        if (way.near && t <= start && here.inside + reach > 0.0) {
            // The far view, or an eye in the midst of a cloud, begins inside.
            way.whole = WEATHER_SHAPE_M * weather_detailed(here.at, WeatherPoint(here.inside / WEATHER_SHAPE_M, here.crisp, here.voxel, here.next, 0.0), foot);
            way.water = weather_shape_ramp(way.whole, here.crisp, foot);
        }
    }
}

// How long the piece from `here` on is (m), where so much gets to the eye.
float weather_wide(WeatherPlace here, float least, float to_eye) {
    // Where little is left to see it may be longer, the more so in a smooth grey sheet, whose rim is some 100 m deep.
    float wide = least * mix(3.0, 1.0, smoothstep(0.02, 0.5, to_eye)) * mix(3.0, 1.0, smoothstep(0.04, 0.12, here.crisp));
    // But not past where the cloud may end: it is about as far to its rim as the field says.
    return min(wide, max(least, 0.7 * here.inside));
}

// How far inside a cloud it is at the four looks of a piece (m).
vec4 weather_inside(WeatherPlace here, WeatherPlace next, float crisp, float reach, float foot, float to_eye) {
    vec4 inside = mix(vec4(here.inside), vec4(next.inside), vec4(0.25, 0.5, 0.75, 1.0));
    // Deep in a cloud the smallest eddies change nothing that shows, and they fade where hardly anything is left to see.
    vec4 shows = smoothstep(0.01, 0.06, to_eye) * (1.0 - smoothstep(vec4(1.0), vec4(1.5), (abs(inside) - 30.0) / max(reach, 1.0e-3)));
    if (foot > here.voxel || reach < 0.1 || shows == vec4(0.0)) {
        return inside;
    }
    vec4 eddies = weather_eddies(here.at, next.at, here.voxel, crisp, foot);
    if (here.next > 0.0) {
        eddies = mix(eddies, weather_eddies(here.at, next.at, 2.0 * here.voxel, crisp, foot), here.next);
    }
    return inside + shows * eddies;
}

CloudMarch weather_march(CloudRay ray, CloudLight unveiled, float start, float end, int samples) {
    CloudMarch seen = CloudMarch(vec3(0.0), 1.0, 0.0, 0.0);
    // How much of the light that goes every way gets out to the eye from here: it comes from far deeper than one
    // sees.
    float deep = 1.0;
    // A march that takes over in the midst of a cloud ends where the one before would have, and lights it as deep in as it is: else a line
    // shows wherever it begins.
    float left_before = weather_left_before;
    const float LESS = WEATHER_THROWN_EXTINCTION / WEATHER_GLOW_EXTINCTION;
    float deep_before = pow(left_before, LESS);
    float ends = min(WEATHER_GLOW_ENDS / deep_before, 1.0);
    vec4 phase = weather_glow_phase(dot(ray_dir, frame.sun_dir.xyz));
    WeatherSky sky = WeatherSky(-1.0e9, vec3(0.0), vec3(0.0), unveiled);
    WeatherShown shown = WEATHER_NOTHING;
    WeatherLit last_lit = WeatherLit(-1.0e9, vec2(0.0), vec2(0.0));
    vec3 thrown = vec3(0.0);  // the last light that goes every way
    float opacity = 0.0;
    float left_at = start;  // where the ray has left the last cloud
    WeatherWay way = WeatherWay(WeatherPlace(start, vec3(0.0), 0.0, 0.0, 0.0, 0.0), 0.0, false, 0.0, 0.0);
    float apart = 0.0;  // the looks of the last piece
    bool over = false;  // all that shows has been seen
    for (int left = samples;;) {
        float pace = cloud_pace(way.here.t, end, float(max(left, 1)), float(samples));
        weather_through_air(ray, start, end, pace, left, way);
        bool at_end = weather_come(way) >= end || left <= 0;
        if (way.near && !at_end) {
            --left;
            WeatherPlace here = way.here;
            float to_eye = left_before * seen.transmittance;
            float foot = WEATHER_CALM * ray.spread * here.t;
            float voxel = here.voxel * (1.0 + here.next);
            float least = max(weather_piece(voxel, foot), pace);
            float wide = min(weather_wide(here, least, to_eye), end - here.t);
            apart = 0.25 * wide;
            WeatherPlace next = weather_place(ray, here.t + wide, foot);
            float crisp = 0.5 * (here.crisp + next.crisp);
            float reach = weather_reach(voxel, crisp);
            vec4 inside = weather_inside(here, next, crisp, reach, foot, to_eye);
            vec4 ramp = weather_shape_ramp(inside, crisp, foot);
            vec4 wet = vec4(way.water, ramp.xyz) + ramp;  // between two looks, twice
            ray_does(wet == vec4(0.0) ? RAY_IN_AIR : RAY_IN_CLOUD);
            if (wet != vec4(0.0)) {
                // Between two looks there is cloud only behind its rim, `from` and `to` in parts of the piece.
                const vec4 EACH = vec4(0.0, 0.25, 0.5, 0.75);
                vec4 low = vec4(way.whole, inside.xyz) + 0.5 * foot;
                vec4 high = inside + 0.5 * foot;
                vec4 rim = clamp(low / (low - high + vec4(lessThan(abs(low - high), vec4(1.0e-3)))), 0.0, 1.0);
                vec4 from = EACH + 0.25 * rim * step(low, vec4(0.0));
                vec4 to = EACH + 0.25 * mix(vec4(1.0), rim, step(high, vec4(0.0)));
                if (way.water <= 0.0) {
                    float begins = here.t + wide * (wet.x > 0.0 ? from.x : wet.y > 0.0 ? from.y : wet.z > 0.0 ? from.z : from.w);
                    last_lit.faced *= exp((left_at - begins) / 40.0);
                    float aside = (deep - seen.transmittance) * weather_glow_gap(begins - left_at);
                    if (aside > 0.004) {
                        // How bright a sheet above is one need not guess: the ray has just got there.
                        vec4 mid_sky = weather_mid_sky;
                        weather_mid_sky.rgb = weather_glow_thrown(weather_ray_at(ray, begins + 40.0), sky.all_sunlight, sky.light);
                        float behind_shown;
                        seen.light += aside * weather_glow_through(ray, left_at, deep_before * deep, sky.all_sunlight, sky.light, behind_shown);
                        weather_mid_sky = mid_sky;
                        deep -= aside * (1.0 - behind_shown);  // what comes from behind comes from this cloud now
                    }
                }
                if (here.t - sky.t > 400.0) {
                    weather_look_around(ray, here.t, unveiled, sky);
                }
                vec4 tau = (0.125 * WEATHER_GLOW_EXTINCTION * wide * weather_shape_most(0.5 * (here.inside + next.inside), crisp, next.at.z)) * wet;
                vec4 sofar = vec4(tau.x, tau.x + tau.y, tau.x + tau.y + tau.z, dot(tau, vec4(1.0)));
                vec4 through = seen.transmittance * exp(-sofar);
                vec4 deeper = max(deep * exp(-LESS * sofar), vec4(ends));
                vec4 weight = vec4(seen.transmittance, through.xyz) - through;
                vec4 deep_weight = vec4(deep, deeper.xyz) - deeper;
                over = deeper.w <= ends * 1.0001;
                if (shown.much == vec2(0.0)) {
                    shown.from = here.t;
                    shown.left = to_eye;
                }
                // The middle of what is there, thicker towards the look where it is.
                vec4 heavy = (wet + ramp) / (3.0 * max(wet, vec4(1.0e-6)));
                vec4 part = mix(from, to, heavy);
                vec4 gone = here.t - shown.from + wide * part;
                vec4 both = weight + deep_weight;
                float much = dot(weight, vec4(1.0));
                shown.much += vec2(much, deep - deeper.w);
                shown.way += vec2(dot(weight, gone), dot(deep_weight, gone));
                shown.squares += vec2(dot(weight, gone * gone), dot(deep_weight, gone * gone));
                shown.inside += vec3(dot(both, mix(low, high, 4.0 * (part - EACH)) - 0.5 * foot), dot(both, mix(vec4(here.inside), vec4(next.inside), part)), dot(both, vec4(crisp)));
                if (over) {
                    // It ends right where so little is left, not with the piece. What gets out from deeper in is as bright as there.
                    vec4 got = clamp((log(deep / ends) / LESS - vec4(0.0, sofar.xyz)) / max(tau, vec4(1.0e-6)), 0.0, 1.0);
                    float last_part = dot(got, vec4(0.25));
                    float last_gone = here.t - shown.from + wide * last_part;
                    shown.much.y += ends;
                    shown.way.y += ends * last_gone;
                    shown.squares.y += ends * last_gone * last_gone;
                    shown.inside += ends * vec3(vec2(mix(here.inside, next.inside, last_part)), crisp);
                }
                opacity += much;
                seen.distance += dot(weight, here.t + wide * part);
                seen.farthest = much > 0.002 ? next.t : seen.farthest;
                seen.transmittance = through.w;
                deep = deeper.w;
                left_at = here.t + wide * (wet.w > 0.0 ? to.w : wet.z > 0.0 ? to.z : wet.y > 0.0 ? to.y : to.x);
            }
            float room = weather_room(next.inside, reach, foot);
            way = WeatherWay(next, room, ramp.w > 0.0 || room <= 0.5 * least, inside.w, ramp.w);
            at_end = next.t >= end;
        }
        if (shown.much != vec2(0.0) && (way.water <= 0.0 || at_end || over || shown.much.x + 0.5 * shown.much.y > 0.1)) {
            thrown = weather_light_up(ray, way.here, shown, apart, left_before * seen.transmittance, phase, sky, last_lit, seen.light);
            shown = WEATHER_NOTHING;
        }
        if (at_end || over) {
            break;
        }
    }
    if (over) {
        seen.transmittance = 0.0;
        deep = 0.0;
    }
    if (opacity > 0.0) {
        seen.distance /= opacity;
    }
    bool in_cloud = way.water > 0.0;
    seen.farthest = in_cloud && way.here.t >= end ? end : seen.farthest;
    if (deep < 0.996) {
        float sigma = WEATHER_GLOW_EXTINCTION * way.water * weather_shape_most(way.here.inside, way.here.crisp, way.here.at.z);
        float t = min(weather_come(way), end);
        WeatherEnd stop = WeatherEnd(t, end, deep, ends, deep_before, left_before, sigma, thrown, in_cloud ? t : left_at, in_cloud);
        weather_goes_on(seen, ray, stop, sky.all_sunlight, sky.light);
    }
    return seen;
}

#endif
