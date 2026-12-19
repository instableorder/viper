#include <viper/render/cockpit.hpp>

#include <array>
#include <cmath>

namespace viper::render {

namespace {

struct V3 {
    double x, y, z;
};
V3 operator+(V3 a, V3 b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
V3 operator-(V3 a, V3 b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
V3 operator*(V3 a, double s) {
    return {a.x * s, a.y * s, a.z * s};
}
V3 cross(V3 a, V3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
V3 normalize(V3 a) {
    const double n = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
    return n > 0 ? a * (1.0 / n) : a;
}

using Colour = std::array<std::uint8_t, 4>;

// Corners a, b, c, d in order; a screen's are its top-left, top-right,
// bottom-right and bottom-left as the pilot sees it.
void quad(std::vector<CockpitVertex>& out, V3 a, V3 b, V3 c, V3 d, Colour col) {
    const V3 n = normalize(cross(b - a, c - a));
    const auto v = [&](V3 p, float u, float w) {
        return CockpitVertex{
            {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)},
            {static_cast<float>(n.x), static_cast<float>(n.y), static_cast<float>(n.z)},
            {col[0], col[1], col[2], col[3]},
            {u, w}};
    };
    out.insert(out.end(), {v(a, 0, 0), v(b, 1, 0), v(c, 1, 1), v(a, 0, 0), v(c, 1, 1), v(d, 0, 1)});
}

void screen(CockpitMesh& m, const char* display, V3 a, V3 b, V3 c, V3 d, Colour col) {
    m.screen_list.push_back({display, static_cast<std::uint32_t>(m.screens.size())});
    quad(m.screens, a, b, c, d, col);
}

void box(std::vector<CockpitVertex>& out, V3 lo, V3 hi, Colour col) {
    const V3 p[8] = {{lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z},
                     {lo.x, hi.y, lo.z}, {lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z},
                     {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}};
    quad(out, p[0], p[1], p[2], p[3], col);  // top (z low = up)
    quad(out, p[4], p[7], p[6], p[5], col);  // bottom
    quad(out, p[0], p[4], p[5], p[1], col);  // left (y low)
    quad(out, p[3], p[2], p[6], p[7], col);  // right
    quad(out, p[1], p[5], p[6], p[2], col);  // front
    quad(out, p[0], p[3], p[7], p[4], col);  // back
}

constexpr double kPi = 3.14159265358979323846;

}  // namespace

CockpitMesh build_cockpit(double hud_az_max, double hud_el_min, double hud_el_max) {
    CockpitMesh m;
    auto& o = m.opaque;
    const Colour coaming{14, 14, 15, 255};
    const Colour panel{20, 21, 23, 255};
    const Colour display{3, 4, 4, 255};
    const Colour frame{30, 30, 32, 255};
    const Colour sill{36, 37, 40, 255};
    const Colour console{42, 43, 46, 255};

    // Glareshield: its front edge 0.55 m ahead and 0.15 m below the eye
    // (about 15 deg over the nose), curving back at the sides.
    const double gx = 0.55;
    const double gz = 0.15;
    const int n = 12;
    for (int i = 0; i < n; ++i) {
        const double a0 = -0.5 * kPi + kPi * i / n;
        const double a1 = -0.5 * kPi + kPi * (i + 1) / n;
        const auto rim = [&](double a, double scale) {
            return V3{0.25 + (gx - 0.25) * std::cos(a) * scale, 0.30 * std::sin(a) * scale,
                      gz + 0.02 * (1.0 - std::cos(a))};
        };
        // Top surface from the rim inwards and a lip down the front.
        quad(o, rim(a0, 1.0), rim(a1, 1.0), rim(a1, 0.55), rim(a0, 0.55), coaming);
        const V3 down{0, 0, 0.06};
        quad(o, rim(a0, 1.0) + down, rim(a1, 1.0) + down, rim(a1, 1.0), rim(a0, 1.0), coaming);
    }
    // Instrument panel below the glareshield, leaning back.
    const V3 p0{0.42, -0.30, 0.21};
    const V3 p1{0.42, 0.30, 0.21};
    const V3 p2{0.47, 0.30, 0.62};
    const V3 p3{0.47, -0.30, 0.62};
    quad(o, p0, p3, p2, p1, panel);
    // Two multifunction displays (about 4 in square, a little in front of
    // the panel) and the centre console with the DED on its face.
    for (const double y : {-0.165, 0.165}) {
        const double s = 0.052;
        screen(m, y < 0 ? "mfd_l" : "mfd_r", V3{0.424, y - s, 0.31}, V3{0.424, y + s, 0.31},
               V3{0.437, y + s, 0.414}, V3{0.437, y - s, 0.414}, display);
    }
    box(o, {0.36, -0.07, 0.24}, {0.43, 0.07, 0.36}, frame);
    screen(m, "ded", V3{0.359, -0.04, 0.265}, V3{0.359, 0.04, 0.265}, V3{0.359, 0.04, 0.293},
           V3{0.359, -0.04, 0.293}, display);

    // HUD combiner: two side posts and a top bar around the field, 0.6 m out.
    const double hx = 0.60;
    const double half_w = hx * std::tan(hud_az_max * kPi / 180.0) + 0.012;
    const double top = -hx * std::tan(hud_el_max * kPi / 180.0) - 0.012;
    const double bottom = gz;
    for (const double side : {-1.0, 1.0}) {
        const double y = side * half_w;
        box(o, {hx - 0.012, y - 0.008, top}, {hx + 0.012, y + 0.008, bottom}, frame);
    }
    box(o, {hx - 0.012, -half_w, top - 0.012}, {hx + 0.012, half_w, top}, frame);
    (void)hud_el_min;
    // The combiner glass, faintly tinted.
    quad(m.glass, V3{hx, -half_w, top}, V3{hx, half_w, top}, V3{hx, half_w, bottom},
         V3{hx, -half_w, bottom}, Colour{90, 120, 100, 18});

    // Canopy sills and side consoles.
    for (const double side : {-1.0, 1.0}) {
        box(o, {-0.9, side * 0.40 - 0.03, 0.17}, {0.45, side * 0.40 + 0.03, 0.24}, sill);
        const double y0 = side > 0 ? 0.22 : -0.38;
        const double y1 = side > 0 ? 0.38 : -0.22;
        box(o, {-0.55, y0, 0.33}, {0.25, y1, 0.40}, console);
    }
    // The canopy's aft arch behind the pilot.
    const int k = 16;
    for (int i = 0; i < k; ++i) {
        const double a0 = kPi * i / k;
        const double a1 = kPi * (i + 1) / k;
        const auto arc = [&](double a, double r, double x) {
            return V3{x, -r * std::cos(a), 0.20 - r * std::sin(a) * 1.05};
        };
        for (const double x : {-0.62, -0.56}) {
            quad(o, arc(a0, 0.40, x), arc(a1, 0.40, x), arc(a1, 0.46, x), arc(a0, 0.46, x), frame);
        }
        quad(o, arc(a0, 0.40, -0.62), arc(a1, 0.40, -0.62), arc(a1, 0.40, -0.56),
             arc(a0, 0.40, -0.56), frame);
    }
    return m;
}

}  // namespace viper::render
