#version 460
#extension GL_GOOGLE_include_directive : require
// The far view (clouds_far.glsl) out of the share of it that was marched in this frame and of what
// it was in the last. Where nothing is known from before, that share alone, softer until the others
// have had their turn.
//
// Distances as in the march: r the surface the ray stopped at, below 0 where nobody saw the pixel;
// g how far away the cloud is, below 0 while it is only filled in from its neighbours.
//
// From an aircraft near clouds slide over far ones, and the colours of two that do must never mix: what of a cloud
// stayed behind where it has just been was a pattern of dots along its rim, until each pixel had had its turn.
#include "clouds.glsl"
#include "clouds_far.glsl"
#include "clouds_upsample.h"

layout(set = 1, binding = 7) uniform sampler2DArray new_image;
layout(set = 1, binding = 8) uniform sampler2DArray new_distance;
layout(set = 1, binding = 12) uniform sampler2DArray last_image;  // linear
layout(set = 1, binding = 13) uniform sampler2DArray last_distance;

layout(location = 0) in vec2 in_ndc;
layout(location = 0) out vec4 out_image;
layout(location = 1) out vec2 out_distance;

// How many pixels what is one metre away has moved since the last frame, by the eye's own way.
float slide;

// Whether what is seen at two distances has moved alike since then. 0: nothing is there, or the sky.
bool together(float a, float b) {
    float one = a == 0.0 ? 0.0 : 1.0 / abs(a);
    float other = b == 0.0 ? 0.0 : 1.0 / abs(b);
    return slide * abs(one - other) < 0.25;
}

vec4 last_at(vec2 at, vec2 size) {
    vec2 i = floor(at);
    vec4 wx = cubic_weights(at.x - i.x, 0.5);
    vec4 wy = cubic_weights(at.y - i.y, 0.5);
    vec3 x_weight = vec3(wx.x, wx.y + wx.z, wx.w);
    vec3 y_weight = vec3(wy.x, wy.y + wy.z, wy.w);
    vec3 x = vec3(i.x - 1.0, i.x + wx.z / x_weight.y, i.x + 2.0) + 0.5;
    vec3 y = vec3(i.y - 1.0, i.y + wy.z / y_weight.y, i.y + 2.0) + 0.5;
    vec4 sum = vec4(0.0);
    for (int k = 0; k < 9; ++k) {
        sum += x_weight[k % 3] * y_weight[k / 3] *
               textureLod(last_image, vec3(vec2(x[k % 3], y[k / 3]) / size, 0.0), 0.0);
    }
    // A cubic overshoots at an edge, a little more in each frame: white dots along the rims of far clouds.
    vec4 least = vec4(1.0e30);
    vec4 most = vec4(-1.0e30);
    for (int k = 0; k < 4; ++k) {
        vec4 c = texelFetch(last_image, ivec3(ivec2(i) + ivec2(k & 1, k >> 1), 0), 0);
        least = min(least, c);
        most = max(most, c);
    }
    return clamp(sum, least, most);
}

// The same for a cloud so far away: beside one that moves differently only from its own pixels.
vec4 last_of(vec2 at, vec2 size, float away) {
    ivec2 i = ivec2(floor(at));
    vec2 part = at - vec2(i);
    vec4 sum = vec4(0.0);
    float weights = 0.0;
    bool alone = true;
    for (int k = 0; k < 4; ++k) {
        ivec2 o = ivec2(k & 1, k >> 1);
        vec2 d = texelFetch(last_distance, ivec3(i + o, 0), 0).rg;
        if (d.r < 0.0 || !together(d.g, away)) {
            alone = false;
            continue;
        }
        vec2 b = mix(1.0 - part, part, vec2(o));
        float w = b.x * b.y + 1.0e-4;
        sum += w * texelFetch(last_image, ivec3(i + o, 0), 0);
        weights += w;
    }
    return alone || weights <= 0.0 ? last_at(at, size) : sum / weights;
}

void main() {
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    vec2 size = vec2(far.shape.y);
    ivec2 mine = ivec2(far.turn.xy);
    // The marched pixels around: those of this frame's turn.
    const int apart = VIPER_CLOUDS_FAR_APART;
    vec2 at = vec2(pixel - mine) / float(apart);
    ivec2 corner = ivec2(floor(at));
    vec2 part = at - vec2(corner);
    ivec2 last_cell = textureSize(new_image, 0).xy - 1;
    vec4 filled = vec4(0.0);
    vec2 filled_distance = vec2(-1.0, 0.0);
    float weights = 0.0;
    float best = 0.0;
    float nearest = 1.0e5;
    vec4 least = vec4(1.0e30);
    vec4 most = vec4(-1.0e30);
    for (int k = 0; k < 4; ++k) {
        ivec2 o = ivec2(k & 1, k >> 1);
        ivec3 cell = ivec3(clamp(corner + o, ivec2(0), last_cell), 0);
        vec2 d = texelFetch(new_distance, cell, 0).rg;
        if (d.r < 0.0) {
            continue;
        }
        vec4 c = texelFetch(new_image, cell, 0);
        vec2 b = mix(1.0 - part, part, vec2(o));
        float w = b.x * b.y + 1.0e-4;
        filled += w * c;
        weights += w;
        least = min(least, c);
        most = max(most, c);
        if (d.g > 0.0) {
            nearest = min(nearest, d.g);
        }
        if (w > best) {
            best = w;
            filled_distance = vec2(d.r, -d.g);
        }
    }

    // Where this pixel was in the last frame, by how far away the cloud around it is, and then by
    // how far away the one is that is found there, until the two agree.
    vec2 place = (vec2(pixel) + 0.5) / size;
    vec3 dir = far_ray(place);
    // A GPU's atan is some hundredths of a pixel off. Added up from frame to frame that shifts the
    // pixels the more the older they are, which shows as stripes: less what it is off right here.
    vec2 off = far_place(dir * mat3(far.axes), far.shape.x).xy - place;
    bool known = far.shape.z > 0.0;
    vec2 kept_distance = vec2(-1.0, 0.0);
    vec4 kept = vec4(0.0, 0.0, 0.0, 1.0);
    vec2 was = vec2(0.0);
    float away = nearest;
    slide = length(cross(mat3(far.to_last) * dir, far.to_last[3].xyz)) * 0.5 * size.y / far.shape.x;
    // The rim of a cloud moves by whole pixels here. Rounded another way in each of the nine frames it is as fast as the cloud.
    vec2 rounded = (3.0 * far.turn.xy + far.turn.yx + 0.5) / float(apart * apart);
    bool found = false;
    for (int k = 0; known && !found && k < 3; ++k) {
        vec3 before = far_place((far.to_last * vec4(dir * away, 1.0)).xyz, far.shape.w);
        was = (before.xy - off) * size - 0.5;
        known =
            before.z > 0.0 && all(greaterThan(was, vec2(1.0))) && all(lessThan(was, size - 2.0));
        if (known) {
            kept_distance = texelFetch(last_distance, ivec3(ivec2(was + rounded), 0), 0).rg;
            known = kept_distance.r >= 0.0;
            found = together(kept_distance.g, away);
            away = kept_distance.g == 0.0 ? 1.0e5 : abs(kept_distance.g);
        }
    }
    // Not found: another cloud was in front of it. And what was only filled in is filled in anew.
    known = known && (weights <= 0.0 || (found && kept_distance.g >= 0.0));
    if (known) {
        kept = last_of(was, size, kept_distance.g);
    }
    if (weights <= 0.0) {
        // Nobody sees it now: it stays for when they do again.
        out_image = kept;
        out_distance = known ? kept_distance : vec2(-1.0, 0.0);
        return;
    }
    bool my_turn = pixel % apart == mine;
    if (known && my_turn) {
        // Not far from what is there now, or a cloud that has moved on would leave a trail.
        vec4 room = 0.5 * (most - least) + vec4(0.03 * most.rgb, 0.03);
        kept = clamp(kept, least - room, most + room);
    } else if (known) {
        // The pixels marched now lie apart, and between them there may be a small cloud or a gap:
        // that stays until its own turn. Only where clouds pass by quickly it gives way a little.
        vec3 turned = far_place((far.to_last * vec4(dir, 0.0)).xyz, far.shape.w);
        float trail = float(apart * apart) * length(was + 0.5 - (turned.xy - off) * size);
        float room = mix(1.0, 0.4, smoothstep(2.0, 6.0, trail));
        float covers = 1.0 - kept.a;
        float fits = clamp(covers, 1.0 - most.a - room, 1.0 - least.a + room);
        // With less of it there is less light, too, and never less light alone: that would be a
        // dark dot.
        vec4 around = filled / weights;
        kept.rgb = kept.rgb * min(fits / max(covers, 1.0e-3), 1.0) +
                   around.rgb * (max(fits - covers, 0.0) / max(1.0 - around.a, 1.0e-3));
        kept.a = 1.0 - fits;
    }
    kept = vec4(max(kept.rgb, vec3(0.0)), clamp(kept.a, 0.0, 1.0));
    if (my_turn) {
        ivec3 cell = ivec3(clamp(pixel / apart, ivec2(0), last_cell), 0);
        vec2 d = texelFetch(new_distance, cell, 0).rg;
        if (d.r >= 0.0) {
            vec4 c = texelFetch(new_image, cell, 0);
            out_image = known ? mix(c, kept, far.turn.z) : c;
            out_distance = d;
            return;
        }
    }
    if (known) {
        out_image = kept;
        out_distance = kept_distance;
        return;
    }
    vec4 same = vec4(0.0);
    float fits = 0.0;
    for (int k = 0; k < 4; ++k) {
        ivec2 o = ivec2(k & 1, k >> 1);
        ivec3 cell = ivec3(clamp(corner + o, ivec2(0), last_cell), 0);
        vec2 d = texelFetch(new_distance, cell, 0).rg;
        if (d.r >= 0.0 && together(d.g, filled_distance.g)) {
            vec2 b = mix(1.0 - part, part, vec2(o));
            float w = b.x * b.y + 1.0e-4;
            same += w * texelFetch(new_image, cell, 0);
            fits += w;
        }
    }
    out_image = same / fits;
    out_distance = filled_distance;
}
