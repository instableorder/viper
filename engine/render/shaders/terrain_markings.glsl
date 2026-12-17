// Runway markings (terrain plan PR 8): painted analytically from the
// theatre's runway records (TerrainDetail.runways), so they stay sharp from
// the cockpit on the runway and fade to the right grey far away.
//
// Layout after the FAA's precision instrument runway markings (AC
// 150/5340-1M, a public US government document), in feet:
//   threshold stripes  from 20 to 170, 5.75 wide with 5.75 gaps, the two
//                      middle ones 11.5 apart; 4/6/8/12/16 stripes for
//                      60/75/100/150/200 ft wide runways
//   designator         60 high; the letter (L, C, R) 20 after the stripes,
//                      the number 20 after the letter (the two gaps are not
//                      given in the AC's text: read from its figure style)
//   centre line        120 long, 80 gaps, 3 wide
//   aiming point       1,020 to 1,170, 30 wide, inner edges 72 apart (150 ft
//                      runway; narrower ones scaled)
//   touchdown zone     bars 75 x 6, 5 apart, inner edges in line with the
//                      aiming point: 3 pairs at 500, 2 at 1,500 and 2,000,
//                      1 at 2,500 and 3,000 (positions from the AC's
//                      500 ft increments); none within 900 of mid-runway
//   edge stripes       3 wide on both edges
// The designator glyphs are simple stroke shapes, not the AC's numeral forms.
// Needs terrain_detail.glsl (the TerrainDetail record).

const float RW_FT = 0.3048;

// Coverage of [a, b] by a box filter of width w centred on x: antialiasing
// that also averages stripes thinner than a pixel.
float rw_cover(float x, float w, float a, float b) {
    return clamp((min(x + 0.5 * w, b) - max(x - 0.5 * w, a)) / w, 0.0, 1.0);
}

float rw_rect(vec2 p, vec2 fw, float x0, float x1, float y0, float y1) {
    return rw_cover(p.x, fw.x, x0, x1) * rw_cover(p.y, fw.y, y0, y1);
}

// A stroke from a to b, half width h.
float rw_stroke(vec2 q, vec2 a, vec2 b, float h, float fw) {
    vec2 ab = b - a;
    float t = clamp(dot(q - a, ab) / max(dot(ab, ab), 1e-6), 0.0, 1.0);
    float d = length(q - a - ab * t);
    return clamp((h - d) / fw + 0.5, 0.0, 1.0) * min(1.0, 2.0 * h / fw);
}

// One glyph (0..9 digits, 10 L, 11 C, 12 R) in a box w wide and 60 ft high;
// q in feet from the box's near left corner, y away from the threshold.
float rw_glyph(int g, vec2 q, float w, float fw) {
    const float h = 2.5;  // half stroke
    float x0 = h, x1 = w - h, xm = 0.5 * w;
    float y0 = h, y1 = 60.0 - h, ym = 30.0;
    vec2 bl = vec2(x0, y0), br = vec2(x1, y0), ml = vec2(x0, ym), mr = vec2(x1, ym),
         tl = vec2(x0, y1), tr = vec2(x1, y1);
    float c = 0.0;
    bool top = false, mid = false, bot = false, ul = false, ur = false, ll = false, lr = false;
    if (g == 0) {
        top = bot = ul = ur = ll = lr = true;
    } else if (g == 1) {
        c = rw_stroke(q, vec2(xm, y0), vec2(xm, y1), h, fw);
    } else if (g == 2) {
        top = ur = mid = ll = bot = true;
    } else if (g == 3) {
        top = ur = mid = lr = bot = true;
    } else if (g == 4) {
        ul = mid = ur = lr = true;
    } else if (g == 5) {
        top = ul = mid = lr = bot = true;
    } else if (g == 6) {
        top = ul = ll = mid = lr = bot = true;
    } else if (g == 7) {
        top = ur = lr = true;
    } else if (g == 8) {
        top = mid = bot = ul = ur = ll = lr = true;
    } else if (g == 9) {
        top = ul = ur = mid = lr = bot = true;
    } else if (g == 10) {
        ul = ll = bot = true;
    } else if (g == 11) {
        top = ul = ll = bot = true;
    } else if (g == 12) {
        top = ul = ll = ur = mid = true;
        c = rw_stroke(q, vec2(xm, ym), br, h, fw);
    }
    if (top) c = max(c, rw_stroke(q, tl, tr, h, fw));
    if (mid) c = max(c, rw_stroke(q, ml, mr, h, fw));
    if (bot) c = max(c, rw_stroke(q, bl, br, h, fw));
    if (ul) c = max(c, rw_stroke(q, ml, tl, h, fw));
    if (ur) c = max(c, rw_stroke(q, mr, tr, h, fw));
    if (ll) c = max(c, rw_stroke(q, bl, ml, h, fw));
    if (lr) c = max(c, rw_stroke(q, br, mr, h, fw));
    return c;
}

float rw_glyph_width(int g) {
    return g == 1 ? 7.0 : 22.0;
}

// The markings of one runway end; p in feet from its threshold (x along
// the runway, y to the right), fw the pixel's footprint in feet, wd the
// runway's width and len its length (ft).
float rw_end(vec2 p, vec2 fw, float wd, float len, int number, int letter) {
    float half_len = 0.5 * len;
    if (p.x < -fw.x || p.x > half_len + fw.x) {
        return 0.0;
    }
    float ay = abs(p.y);
    vec2 a = vec2(p.x, ay);
    float s = min(wd / 150.0, 1.0);  // lateral scale of narrower runways
    float m = 0.0;

    // Edge stripes.
    m = max(m, rw_cover(ay, fw.y, 0.5 * wd - 3.0, 0.5 * wd) * rw_cover(p.x, fw.x, 0.0, half_len));

    // Threshold stripes.
    int stripes = wd >= 199.0 ? 16 : wd >= 149.0 ? 12 : wd >= 99.0 ? 8 : wd >= 74.0 ? 6 : 4;
    if (p.x < 170.0 + fw.x) {
        for (int i = 0; i < stripes / 2; ++i) {
            float y_in = 5.75 + 11.5 * float(i);
            m = max(m, rw_rect(a, fw, 20.0, 170.0, y_in, y_in + 5.75));
        }
    }

    // Designator: the letter nearer the threshold, then the number.
    float d0 = 190.0;
    float fwd = max(fw.x, fw.y);
    if (p.x > d0 - fw.x && p.x < d0 + 140.0 + fw.x) {
        if (letter > 0) {
            int g = 9 + letter;
            float w = rw_glyph_width(g);
            m = max(m, rw_glyph(g, vec2(p.y + 0.5 * w, p.x - d0), w, fwd));
        }
        float nb = letter > 0 ? d0 + 80.0 : d0;
        int tens = number / 10;
        int ones = number - tens * 10;
        if (tens > 0) {
            float wt = rw_glyph_width(tens);
            float wo = rw_glyph_width(ones);
            float x = -0.5 * (wt + 15.0 + wo);
            m = max(m, rw_glyph(tens, vec2(p.y - x, p.x - nb), wt, fwd));
            m = max(m, rw_glyph(ones, vec2(p.y - x - wt - 15.0, p.x - nb), wo, fwd));
        } else if (number > 0) {
            float wo = rw_glyph_width(ones);
            m = max(m, rw_glyph(ones, vec2(p.y + 0.5 * wo, p.x - nb), wo, fwd));
        }
    }

    // Centre line, from 40 ft past the designator to mid-runway.
    float c0 = (letter > 0 ? 270.0 : 190.0) + 60.0 + 40.0;
    if (p.x > c0) {
        float k = mod(p.x - c0, 200.0);
        m = max(m, rw_cover(k, fw.x, 0.0, 120.0) * rw_cover(ay, fw.y, 0.0, 1.5) *
                       rw_cover(p.x, fw.x, c0, half_len));
    }

    // Aiming point.
    float inner = 36.0 * s;
    float aim_w = wd >= 149.0 ? 30.0 : wd >= 99.0 ? 20.0 : wd >= 74.0 ? 15.0 : 12.0;
    if (abs(1095.0 - half_len) >= 900.0) {
        m = max(m, rw_rect(a, fw, 1020.0, 1170.0, inner, inner + aim_w));
    }

    // Touchdown zone bars.
    for (int gi = 0; gi < 5; ++gi) {
        float at = gi == 0 ? 500.0 : 1000.0 + 500.0 * float(gi);
        int bars = gi == 0 ? 3 : gi < 3 ? 2 : 1;
        if (abs(at + 37.5 - half_len) < 900.0 || p.x < at - fw.x || p.x > at + 75.0 + fw.x) {
            continue;
        }
        for (int b = 0; b < bars; ++b) {
            float y_in = inner + float(b) * 11.0 * s;
            m = max(m, rw_rect(a, fw, at, at + 75.0, y_in, y_in + 6.0 * s));
        }
    }
    return m;
}

// Paint coverage (0..1) at p, metres relative to the runway anchor, with
// the screen derivatives dx, dy of p. `pavement` is 1 on a runway's paved
// width (where the imagery's own, blurred markings are toned down).
float terrain_runway_paint(vec3 p, vec3 dx, vec3 dy, out float pavement) {
    pavement = 0.0;
    float m = 0.0;
    int n = int(detail.runway_info.x);
    for (int i = 0; i < n; ++i) {
        TerrainRunway r = detail.runways[i];
        vec3 d = p - r.origin.xyz;
        float x = dot(d, r.along.xyz) / RW_FT;
        float y = dot(d, r.across.xyz) / RW_FT;
        float len = r.origin.w / RW_FT;
        float wd = r.along.w / RW_FT;
        if (x < -50.0 || x > len + 50.0 || abs(y) > 0.5 * wd + 10.0) {
            continue;
        }
        vec2 fw = vec2(abs(dot(dx, r.along.xyz)) + abs(dot(dy, r.along.xyz)),
                       abs(dot(dx, r.across.xyz)) + abs(dot(dy, r.across.xyz))) /
                  RW_FT;
        fw = max(fw, vec2(0.05));
        pavement = max(pavement, rw_rect(vec2(x, abs(y)), fw, 0.0, len, 0.0, 0.5 * wd));
        m = max(m, rw_end(vec2(x, y), fw, wd, len, int(r.ident.x), int(r.ident.y)));
        m = max(m, rw_end(vec2(len - x, -y), fw, wd, len, int(r.ident.z), int(r.ident.w)));
    }
    return m;
}
