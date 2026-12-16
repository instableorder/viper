#include "terrain_detail.hpp"

#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/platform/platform.hpp>
#include <viper/render/terrain_renderer.hpp>
#include <viper/sim/geo.hpp>
#include <viper/terrain/theatre.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <optional>
#include <stb_image.h>
#include <thread>

namespace viper::render {

using terrain::span_deg;
using terrain::TileKey;
using terrain::TileRect;

struct TerrainRenderer::NodeData {
    TileKey key;
    bool ok = false;
    sim::Vec3 origin{};
    sim::Vec3 center{};
    double radius = 0.0;
    std::vector<Vertex> vertices;
    std::vector<std::uint8_t> texels;  // RGBA, all mips, largest first
    std::vector<std::uint8_t> relief;  // sharp mode: normal + cavity, same layout
    double build_ms = 0.0;
};

namespace {

constexpr double kMetresPerDegree = 111320.0;
constexpr std::size_t kTexelBytes = [] {
    std::size_t n = 0;
    for (std::uint32_t s = TerrainRenderer::kTexSize; s >= 1; s /= 2) {
        n += static_cast<std::size_t>(s) * s * 4;
    }
    return n;
}();

// Colours (sRGB) for terrain without imagery, by surface material.
constexpr std::array<std::array<std::uint8_t, 3>, terrain::kMaterialCount> kMaterialColours{{
    {172, 160, 140},  // unknown
    {40, 70, 110},    // water
    {92, 92, 96},     // runway
    {112, 112, 112},  // paved
    {150, 140, 130},  // built
    {192, 172, 140},  // bare
    {160, 150, 115},  // shrub
    {120, 140, 80},   // grass
    {110, 150, 70},   // crop
    {70, 95, 55},     // trees
    {90, 110, 90},    // wetland
    {240, 240, 245},  // snow
}};

[[nodiscard]] bool intersects(const TileRect& r, const TileKey& k) {
    if (r.z >= k.z) {
        const std::uint32_t d = r.z - k.z;
        const std::uint32_t x0 = k.x << d;
        const std::uint32_t x1 = ((k.x + 1) << d) - 1;
        const std::uint32_t y0 = k.y << d;
        const std::uint32_t y1 = ((k.y + 1) << d) - 1;
        return x0 <= r.x1 && x1 >= r.x0 && y0 <= r.y1 && y1 >= r.y0;
    }
    const std::uint32_t d = k.z - r.z;
    return r.contains({r.z, k.x >> d, k.y >> d});
}

[[nodiscard]] sim::Vec3 ecef(double lat_deg, double lon_deg, double h) {
    return sim::geo::to_ecef({sim::degrees(lat_deg), sim::degrees(lon_deg), sim::metres(h)});
}

[[nodiscard]] sim::Vec3 geodetic_up(double lat_deg, double lon_deg) {
    const double la = lat_deg * (3.14159265358979323846 / 180.0);
    const double lo = lon_deg * (3.14159265358979323846 / 180.0);
    return {std::cos(la) * std::cos(lo), std::cos(la) * std::sin(lo), std::sin(la)};
}

// Height above the ellipsoid from level-L posts, bilinear; nullopt where
// the theatre has no tile.
std::optional<double> sample_height(const terrain::Theatre& th, std::uint32_t level, double lat,
                                    double lon) {
    const double span = span_deg(static_cast<int>(level));
    const double fx = (lon + 180.0) / span;
    const double fy = (90.0 - lat) / span;
    const auto tx = static_cast<std::uint32_t>(std::floor(fx));
    const auto ty = static_cast<std::uint32_t>(std::floor(fy));
    const terrain::HeightTile* t = th.height_tile({level, tx, ty});
    double u = (fx - tx) * terrain::kCells;
    double v = (fy - ty) * terrain::kCells;
    if (t == nullptr) {
        // On a west or north tile edge at the theatre's border: the posts
        // are also the last ones of the tile before.
        if (u < 1e-6 && tx > 0) {
            t = th.height_tile({level, tx - 1, ty});
            u = terrain::kCells;
        } else if (v < 1e-6 && ty > 0) {
            t = th.height_tile({level, tx, ty - 1});
            v = terrain::kCells;
        }
        if (t == nullptr) {
            return std::nullopt;
        }
    }
    const int c0 = std::clamp(static_cast<int>(u), 0, terrain::kCells - 1);
    const int r0 = std::clamp(static_cast<int>(v), 0, terrain::kCells - 1);
    const double fu = std::clamp(u - c0, 0.0, 1.0);
    const double fv = std::clamp(v - r0, 0.0, 1.0);
    const double h00 = t->height(r0, c0);
    const double h01 = t->height(r0, c0 + 1);
    const double h10 = t->height(r0 + 1, c0);
    const double h11 = t->height(r0 + 1, c0 + 1);
    return (h00 * (1 - fu) + h01 * fu) * (1 - fv) + (h10 * (1 - fu) + h11 * fu) * fv;
}

bool read_file(const std::filesystem::path& p, std::vector<std::uint8_t>& out) {
    std::ifstream f(p, std::ios::binary);
    if (!f) {
        return false;
    }
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return !out.empty();
}

// Decoded 256 x 256 RGB imagery tile.
bool load_image(const std::filesystem::path& dir, const TileKey& k,
                std::vector<std::uint8_t>& rgb) {
    std::vector<std::uint8_t> bytes;
    const auto path =
        dir / "image" / std::to_string(k.z) / std::to_string(k.x) / (std::to_string(k.y) + ".jpg");
    if (!read_file(path, bytes)) {
        return false;
    }
    int w = 0;
    int h = 0;
    int n = 0;
    stbi_uc* px =
        stbi_load_from_memory(bytes.data(), static_cast<int>(bytes.size()), &w, &h, &n, 3);
    if (px == nullptr) {
        return false;
    }
    const bool ok = w == static_cast<int>(TerrainRenderer::kTexSize) &&
                    h == static_cast<int>(TerrainRenderer::kTexSize);
    if (ok) {
        rgb.assign(px, px + static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 3);
    }
    stbi_image_free(px);
    return ok;
}

// Box-filter mips in place after the 256 x 256 level.
void build_mips(std::vector<std::uint8_t>& texels) {
    std::size_t src = 0;
    std::size_t dst =
        static_cast<std::size_t>(TerrainRenderer::kTexSize) * TerrainRenderer::kTexSize * 4;
    for (std::uint32_t s = TerrainRenderer::kTexSize; s > 1; s /= 2) {
        const std::uint32_t d = s / 2;
        for (std::uint32_t y = 0; y < d; ++y) {
            for (std::uint32_t x = 0; x < d; ++x) {
                for (std::uint32_t c = 0; c < 4; ++c) {
                    const auto at = [&](std::uint32_t xx, std::uint32_t yy) {
                        return static_cast<unsigned>(
                            texels[src + (std::size_t{yy} * s + xx) * 4 + c]);
                    };
                    const unsigned sum = at(2 * x, 2 * y) + at(2 * x + 1, 2 * y) +
                                         at(2 * x, 2 * y + 1) + at(2 * x + 1, 2 * y + 1);
                    texels[dst + (std::size_t{y} * d + x) * 4 + c] =
                        static_cast<std::uint8_t>((sum + 2) / 4);
                }
            }
        }
        src = dst;
        dst += static_cast<std::size_t>(d) * d * 4;
    }
}

}  // namespace

// Theatre-wide height field for the shadow rays (sharp mode): about 40 m
// per texel, heights above the ellipsoid from the sim level, built on a few
// threads at startup.
struct ShadowField {
    std::uint32_t width = 0, height = 0;
    std::vector<float> h;
};

ShadowField build_shadow_field(const std::filesystem::path& dir, double south, double north,
                               double west, double east, std::uint32_t max_dim) {
    constexpr double kTexel = 40.0;
    const double mid = 0.5 * (south + north) * (3.14159265358979323846 / 180.0);
    ShadowField f;
    f.width = std::clamp(
        static_cast<std::uint32_t>((east - west) * kMetresPerDegree * std::cos(mid) / kTexel), 2U,
        max_dim);
    f.height = std::clamp(static_cast<std::uint32_t>((north - south) * kMetresPerDegree / kTexel),
                          2U, max_dim);
    f.h.assign(static_cast<std::size_t>(f.width) * f.height, 0.0F);
    const std::uint32_t threads = std::clamp(std::thread::hardware_concurrency(), 1U, 16U);
    std::vector<std::thread> pool;
    for (std::uint32_t t = 0; t < threads; ++t) {
        pool.emplace_back([&, t] {
            terrain::Theatre th;
            std::string err;
            if (!th.open(dir, err)) {
                return;
            }
            th.set_cache_capacity(512);
            const auto level = static_cast<std::uint32_t>(th.sim_level());
            const std::uint32_t y0 = f.height * t / threads;
            const std::uint32_t y1 = f.height * (t + 1) / threads;
            for (std::uint32_t y = y0; y < y1; ++y) {
                const double lat = north - (y + 0.5) * (north - south) / f.height;
                for (std::uint32_t x = 0; x < f.width; ++x) {
                    const double lon = west + (x + 0.5) * (east - west) / f.width;
                    std::optional<double> s;
                    for (std::uint32_t l = level;; --l) {
                        s = sample_height(th, l, lat, lon);
                        if (s || l == 0) {
                            break;
                        }
                    }
                    f.h[static_cast<std::size_t>(y) * f.width + x] =
                        static_cast<float>(s.value_or(0.0));
                }
            }
        });
    }
    for (std::thread& t : pool) {
        t.join();
    }
    return f;
}

// --- worker ---------------------------------------------------------------------

namespace {

void build_relief(const detail::PostSampler& ps, double north, double west, double span,
                  TerrainRenderer::NodeData& out);

void build_node(const terrain::Theatre& th, const std::vector<TileRect>& image_rects, bool sharp,
                TerrainRenderer::NodeData& out) {
    using V = TerrainRenderer::Vertex;
    const TileKey k = out.key;
    constexpr int G = TerrainRenderer::kGrid;
    constexpr int P = TerrainRenderer::kPosts;
    const double span = span_deg(static_cast<int>(k.z));
    const double west = -180.0 + k.x * span;
    const double north = 90.0 - k.y * span;
    const double step = span / G;

    // Height level: the finest baked level at or above the node.
    std::uint32_t hz = k.z;
    for (;; --hz) {
        const std::uint32_t d = k.z - hz;
        if (th.has_height_tile({hz, k.x >> d, k.y >> d})) {
            break;
        }
        if (hz == 0) {
            return;  // no heights at all
        }
    }

    // Sharp mode: bicubic heights between the posts (smooth slopes instead
    // of bilinear facets when the node is finer than the data).
    std::optional<detail::PostSampler> ps;
    if (sharp) {
        const std::uint32_t d = k.z - hz;
        ps.emplace(th, hz, k.x >> d, k.y >> d);
        if (!ps->ok()) {
            ps.reset();
        }
    }

    // Heights on a (P + 2)^2 grid with a one-post border for the normals.
    constexpr int B = P + 2;
    std::array<double, static_cast<std::size_t>(B) * B> h{};
    std::array<bool, static_cast<std::size_t>(B) * B> have{};
    for (int j = 0; j < B; ++j) {
        for (int i = 0; i < B; ++i) {
            // Outside the theatre box the sim's ground is the ellipsoid
            // (DR-12); the renderer extends the box's edge instead, so the
            // horizon shows no cliff. Only seen when flying beyond the box.
            const double lat = std::clamp(north - (j - 1) * step, th.south(), th.north());
            const double lon = std::clamp(west + (i - 1) * step, th.west(), th.east());
            std::optional<double> s;
            if (ps) {
                s = ps->height(lat, lon);
            }
            for (std::uint32_t l = hz; !s; --l) {
                s = sample_height(th, l, lat, lon);
                if (s || l == 0) {
                    break;
                }
            }
            const auto at = terrain::idx(j, B, i);
            if (s) {
                h[at] = *s;
                have[at] = true;
            }
        }
    }
    // Border posts outside the theatre: copy the nearest inner post.
    for (int j = 0; j < B; ++j) {
        for (int i = 0; i < B; ++i) {
            const auto at = terrain::idx(j, B, i);
            if (!have[at]) {
                const int jj = std::clamp(j, 1, B - 2);
                const int ii = std::clamp(i, 1, B - 2);
                h[at] = h[terrain::idx(jj, B, ii)];
            }
        }
    }

    if (ps) {
        // Erosion detail on steep rock, from the slope of the base surface.
        const double cell_ns = step * kMetresPerDegree;
        std::vector<double> base(h.begin(), h.end());
        for (int j = 0; j < B; ++j) {
            const double lat = north - (j - 1) * step;
            const double cell_ew = cell_ns * std::cos(lat * (3.14159265358979323846 / 180.0));
            for (int i = 0; i < B; ++i) {
                const int i0 = std::max(i - 1, 0);
                const int i1 = std::min(i + 1, B - 1);
                const int j0 = std::max(j - 1, 0);
                const int j1 = std::min(j + 1, B - 1);
                const double gx = (base[terrain::idx(j, B, i1)] - base[terrain::idx(j, B, i0)]) /
                                  ((i1 - i0) * cell_ew);
                const double gy = (base[terrain::idx(j0, B, i)] - base[terrain::idx(j1, B, i)]) /
                                  ((j1 - j0) * cell_ns);
                h[terrain::idx(j, B, i)] +=
                    detail::erosion(lat, west + (i - 1) * step, gx, gy, 2.0 * cell_ns);
            }
        }
    }

    std::vector<sim::Vec3> p(static_cast<std::size_t>(B) * B);
    for (int j = 0; j < B; ++j) {
        for (int i = 0; i < B; ++i) {
            const auto at = terrain::idx(j, B, i);
            p[at] = ecef(north - (j - 1) * step, west + (i - 1) * step, h[at]);
        }
    }
    const auto P_at = [&](int i, int j) -> const sim::Vec3& {
        return p[terrain::idx(j + 1, B, i + 1)];
    };
    out.origin = P_at(G / 2, G / 2);

    out.vertices.resize(TerrainRenderer::kVertices);
    const auto pack_normal = [](const sim::Vec3& n, V& v) {
        v.normal[0] = static_cast<std::int8_t>(std::lround(std::clamp(n.x, -1.0, 1.0) * 127.0));
        v.normal[1] = static_cast<std::int8_t>(std::lround(std::clamp(n.y, -1.0, 1.0) * 127.0));
        v.normal[2] = static_cast<std::int8_t>(std::lround(std::clamp(n.z, -1.0, 1.0) * 127.0));
        v.normal[3] = 0;
    };
    const auto set = [&](V& v, const sim::Vec3& pos, int i, int j) {
        const sim::Vec3 r = pos - out.origin;
        v.pos[0] = static_cast<float>(r.x);
        v.pos[1] = static_cast<float>(r.y);
        v.pos[2] = static_cast<float>(r.z);
        v.uv[0] = static_cast<std::uint16_t>((i * 65535) / G);
        v.uv[1] = static_cast<std::uint16_t>((j * 65535) / G);
    };
    sim::Vec3 lo = P_at(0, 0);
    sim::Vec3 hi = lo;
    for (int j = 0; j < P; ++j) {
        for (int i = 0; i < P; ++i) {
            V& v = out.vertices[terrain::idx(j, P, i)];
            const sim::Vec3& pos = P_at(i, j);
            set(v, pos, i, j);
            const sim::Vec3 east = P_at(i + 1, j) - P_at(i - 1, j);
            const sim::Vec3 north_v = P_at(i, j - 1) - P_at(i, j + 1);
            pack_normal(sim::normalized(sim::cross(east, north_v)), v);
            lo = {std::min(lo.x, pos.x), std::min(lo.y, pos.y), std::min(lo.z, pos.z)};
            hi = {std::max(hi.x, pos.x), std::max(hi.y, pos.y), std::max(hi.z, pos.z)};
        }
    }
    // Skirts: north, south, west, east edges, hanging below the surface.
    const double skirt = std::max(20.0, step * kMetresPerDegree);
    for (int e = 0; e < 4; ++e) {
        for (int s = 0; s < P; ++s) {
            const int i = e < 2 ? s : (e == 2 ? 0 : G);
            const int j = e < 2 ? (e == 0 ? 0 : G) : s;
            const V& top = out.vertices[terrain::idx(j, P, i)];
            V& v = out.vertices[terrain::idx(P + e, P, s)];
            const sim::Vec3 up = geodetic_up(north - j * step, west + i * step);
            set(v, P_at(i, j) - up * skirt, i, j);
            std::copy(std::begin(top.normal), std::end(top.normal), std::begin(v.normal));
        }
    }
    out.center = (lo + hi) * 0.5;
    out.radius = sim::norm(hi - lo) * 0.5 + skirt;

    // Texture: own imagery, else a crop of the nearest ancestor's, else
    // material colours.
    out.texels.assign(kTexelBytes, 255);
    constexpr std::uint32_t S = TerrainRenderer::kTexSize;
    std::vector<std::uint8_t> rgb;
    bool textured = false;
    for (std::uint32_t l = k.z;; --l) {
        const std::uint32_t d = k.z - l;
        const TileKey a{l, k.x >> d, k.y >> d};
        const bool listed = std::any_of(image_rects.begin(), image_rects.end(),
                                        [&](const TileRect& r) { return r.contains(a); });
        if (listed && load_image(th.directory(), a, rgb)) {
            const double scale = static_cast<double>(1U << d);
            for (std::uint32_t y = 0; y < S; ++y) {
                for (std::uint32_t x = 0; x < S; ++x) {
                    std::uint8_t* t = &out.texels[(std::size_t{y} * S + x) * 4];
                    if (d == 0) {
                        const std::uint8_t* s = &rgb[(std::size_t{y} * S + x) * 3];
                        t[0] = s[0];
                        t[1] = s[1];
                        t[2] = s[2];
                        continue;
                    }
                    const double gx = ((k.x * S + x + 0.5) / scale) - a.x * S - 0.5;
                    const double gy = ((k.y * S + y + 0.5) / scale) - a.y * S - 0.5;
                    const int x0 =
                        std::clamp(static_cast<int>(std::floor(gx)), 0, static_cast<int>(S) - 1);
                    const int y0 =
                        std::clamp(static_cast<int>(std::floor(gy)), 0, static_cast<int>(S) - 1);
                    const int x1 = std::min(x0 + 1, static_cast<int>(S) - 1);
                    const int y1 = std::min(y0 + 1, static_cast<int>(S) - 1);
                    const double fx = std::clamp(gx - x0, 0.0, 1.0);
                    const double fy = std::clamp(gy - y0, 0.0, 1.0);
                    for (int c = 0; c < 3; ++c) {
                        const auto px = [&](int xx, int yy) {
                            return static_cast<double>(
                                rgb[(terrain::idx(yy, static_cast<int>(S), xx) * 3) +
                                    static_cast<std::size_t>(c)]);
                        };
                        const double val = (px(x0, y0) * (1 - fx) + px(x1, y0) * fx) * (1 - fy) +
                                           (px(x0, y1) * (1 - fx) + px(x1, y1) * fx) * fy;
                        t[c] = static_cast<std::uint8_t>(std::lround(std::clamp(val, 0.0, 255.0)));
                    }
                }
            }
            textured = true;
            break;
        }
        if (l == 0 || d >= 8) {
            break;
        }
    }
    if (!textured) {
        const std::uint32_t d = k.z - hz;
        const terrain::HeightTile* src = th.height_tile({hz, k.x >> d, k.y >> d});
        const double scale = static_cast<double>(1U << d);
        const std::uint32_t ax = k.x >> d;
        const std::uint32_t ay = k.y >> d;
        for (std::uint32_t y = 0; y < S; ++y) {
            for (std::uint32_t x = 0; x < S; ++x) {
                const int cx = std::clamp(static_cast<int>((k.x * S + x + 0.5) / scale - ax * S), 0,
                                          terrain::kCells - 1);
                const int cy = std::clamp(static_cast<int>((k.y * S + y + 0.5) / scale - ay * S), 0,
                                          terrain::kCells - 1);
                const auto m =
                    src != nullptr ? static_cast<std::size_t>(src->material_at(cy, cx)) : 0U;
                const auto& col = kMaterialColours[m < kMaterialColours.size() ? m : 0];
                std::uint8_t* t = &out.texels[(std::size_t{y} * S + x) * 4];
                t[0] = col[0];
                t[1] = col[1];
                t[2] = col[2];
            }
        }
    }
    build_mips(out.texels);
    if (ps) {
        build_relief(*ps, north, west, span, out);
    }
    out.ok = true;
}

// Per-texel normal (ECEF, rgb) and cavity (a) from bicubic heights plus the
// same erosion detail, at the texture's resolution: ridges light up and
// shade per pixel even where the mesh is coarse.
void build_relief(const detail::PostSampler& ps, double north, double west, double span,
                  TerrainRenderer::NodeData& out) {
    constexpr int S = static_cast<int>(TerrainRenderer::kTexSize);
    // Two texels of border: the detail's slope and then the normal each take
    // central differences, so edge texels match the neighbour node's exactly
    // (a one-sided slope there showed as thin dark lines between nodes).
    constexpr int E = S + 4;
    constexpr double kD2R = 3.14159265358979323846 / 180.0;
    const double step = span / S;
    const double cell_ns = step * kMetresPerDegree;
    std::vector<double> base(static_cast<std::size_t>(E) * E);
    for (int y = 0; y < E; ++y) {
        const double lat = north - (y - 1.5) * step;
        for (int x = 0; x < E; ++x) {
            base[terrain::idx(y, E, x)] = ps.height(lat, west + (x - 1.5) * step);
        }
    }
    std::vector<double> hh(base);
    for (int y = 0; y < E; ++y) {
        const double lat = north - (y - 1.5) * step;
        const double cell_ew = cell_ns * std::cos(lat * kD2R);
        for (int x = 0; x < E; ++x) {
            const int x0 = std::max(x - 1, 0);
            const int x1 = std::min(x + 1, E - 1);
            const int y0 = std::max(y - 1, 0);
            const int y1 = std::min(y + 1, E - 1);
            const double gx = (base[terrain::idx(y, E, x1)] - base[terrain::idx(y, E, x0)]) /
                              ((x1 - x0) * cell_ew);
            const double gy = (base[terrain::idx(y0, E, x)] - base[terrain::idx(y1, E, x)]) /
                              ((y1 - y0) * cell_ns);
            hh[terrain::idx(y, E, x)] +=
                detail::erosion(lat, west + (x - 1.5) * step, gx, gy, 2.0 * cell_ns);
        }
    }
    out.relief.assign(kTexelBytes, 255);
    for (int y = 0; y < S; ++y) {
        const double lat = north - (y + 0.5) * step;
        const double cell_ew = cell_ns * std::cos(lat * kD2R);
        const double sla = std::sin(lat * kD2R);
        const double cla = std::cos(lat * kD2R);
        for (int x = 0; x < S; ++x) {
            const double lon = west + (x + 0.5) * step;
            const double slo = std::sin(lon * kD2R);
            const double clo = std::cos(lon * kD2R);
            const auto at = [&](int xx, int yy) { return hh[terrain::idx(yy + 2, E, xx + 2)]; };
            const double gx = (at(x + 1, y) - at(x - 1, y)) / (2.0 * cell_ew);
            const double gy = (at(x, y - 1) - at(x, y + 1)) / (2.0 * cell_ns);
            const sim::Vec3 east{-slo, clo, 0.0};
            const sim::Vec3 north_v{-sla * clo, -sla * slo, cla};
            const sim::Vec3 up{cla * clo, cla * slo, sla};
            const sim::Vec3 n = sim::normalized(up - east * gx - north_v * gy);
            // Cavity: how far the texel sits below its neighbours' mean, per
            // metre of texel; gullies and creases darken a little.
            const double mean4 = 0.25 * (at(x + 1, y) + at(x - 1, y) + at(x, y - 1) + at(x, y + 1));
            const double crease = (mean4 - at(x, y)) / std::min(cell_ew, cell_ns);
            const double cavity = std::clamp(1.0 - 2.5 * std::max(crease, 0.0), 0.55, 1.0);
            std::uint8_t* t = &out.relief[terrain::idx(y, S, x) * 4];
            t[0] = static_cast<std::uint8_t>(std::lround((n.x * 0.5 + 0.5) * 255.0));
            t[1] = static_cast<std::uint8_t>(std::lround((n.y * 0.5 + 0.5) * 255.0));
            t[2] = static_cast<std::uint8_t>(std::lround((n.z * 0.5 + 0.5) * 255.0));
            t[3] = static_cast<std::uint8_t>(std::lround(cavity * 255.0));
        }
    }
    build_mips(out.relief);
}

}  // namespace

void TerrainRenderer::worker_main(std::uint32_t index) {
    terrain::Theatre th;
    std::string err;
    const bool opened = th.open(options_.theatre, err);
    th.set_cache_capacity(256);
    while (true) {
        TileKey key;
        {
            std::unique_lock lock{mutex_};
            wake_.wait(lock, [&] { return stop_ || !queue_.empty(); });
            if (stop_) {
                return;
            }
            key = queue_.front();
            queue_.pop_front();
            ++in_flight_;
        }
        auto data = std::make_unique<NodeData>();
        data->key = key;
        const std::uint64_t t0 = platform::monotonic_ns();
        if (opened) {
            VIPER_PROFILE_ZONE("terrain.build_node");
            build_node(th, image_rects_, options_.sharp, *data);
        }
        data->build_ms = static_cast<double>(platform::monotonic_ns() - t0) * 1e-6;
        {
            std::lock_guard lock{mutex_};
            --in_flight_;
            done_.push_back(std::move(data));
        }
    }
    (void)index;
}

// --- render thread ----------------------------------------------------------------

TerrainRenderer::TerrainRenderer(Gpu& gpu, const TerrainOptions& options)
    : gpu_(gpu), options_(options) {
    terrain::Theatre th;
    if (!th.open(options_.theatre, error_)) {
        VIPER_LOG_ERROR("render", "terrain: cannot open theatre {}: {}", options_.theatre.string(),
                        error_);
        return;
    }
    height_rects_ = th.height_rects();
    image_rects_ = th.image_rects();
    min_height_ = th.min_height();
    max_height_ = th.max_height();
    std::uint32_t root_level = UINT32_MAX;
    for (const TileRect& r : height_rects_) {
        root_level = std::min(root_level, r.z);
    }
    for (const TileRect& r : height_rects_) {
        if (r.z != root_level) {
            continue;
        }
        for (std::uint32_t y = r.y0; y <= r.y1; ++y) {
            for (std::uint32_t x = r.x0; x <= r.x1; ++x) {
                roots_.push_back({r.z, x, y});
            }
        }
    }

    if (options_.sharp) {
        // The deeper levels near the eye need more resident nodes: at
        // 2560 x 1080 the default 1024 fill up and loading never finishes
        // (about 1300 are used there; 2048 is NVIDIA's array layer limit).
        options_.slots = std::max(options_.slots, 2048U);
    }
    options_.slots = std::min(options_.slots, gpu_.limits().maxImageArrayLayers);
    const VkDeviceSize vbytes = VkDeviceSize{options_.slots} * kVertices * sizeof(Vertex);
    vertices_ = gpu_.create_buffer(
        vbytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false,
        "terrain vertices");

    // Shared index list: cells split north-west to south-east like the sim's
    // surface, then the skirts.
    std::vector<std::uint16_t> idx;
    const auto post = [](int i, int j) { return static_cast<std::uint16_t>(j * kPosts + i); };
    for (int j = 0; j < kGrid; ++j) {
        for (int i = 0; i < kGrid; ++i) {
            const std::uint16_t a = post(i, j);          // NW
            const std::uint16_t b = post(i + 1, j);      // NE
            const std::uint16_t c = post(i, j + 1);      // SW
            const std::uint16_t d = post(i + 1, j + 1);  // SE
            idx.insert(idx.end(), {a, c, d, a, d, b});
        }
    }
    for (int e = 0; e < 4; ++e) {
        for (int s = 0; s < kGrid; ++s) {
            const auto edge = [&](int t) {
                const int i = e < 2 ? t : (e == 2 ? 0 : kGrid);
                const int j = e < 2 ? (e == 0 ? 0 : kGrid) : t;
                return post(i, j);
            };
            const auto skirt = [&](int t) {
                return static_cast<std::uint16_t>(kPosts * kPosts + e * kPosts + t);
            };
            idx.insert(idx.end(),
                       {edge(s), edge(s + 1), skirt(s + 1), edge(s), skirt(s + 1), skirt(s)});
        }
    }
    index_count_ = static_cast<std::uint32_t>(idx.size());
    indices_ =
        gpu_.create_buffer(idx.size() * sizeof(std::uint16_t),
                           VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                           false, "terrain indices");
    Buffer staging = gpu_.create_buffer(idx.size() * sizeof(std::uint16_t),
                                        VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "staging");

    ImageDesc d;
    d.format = VK_FORMAT_R8G8B8A8_SRGB;
    d.extent = {kTexSize, kTexSize, 1};
    d.layers = options_.slots;
    d.mips = kTexMips;
    d.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    d.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    albedo_ = gpu_.create_image(d, "terrain albedo");
    // Sharp mode: normals + cavity per node, and the shadow height field.
    ImageDesc rd = d;
    rd.format = VK_FORMAT_R8G8B8A8_UNORM;
    if (!options_.sharp) {
        rd.extent = {1, 1, 1};
        rd.layers = 1;
        rd.mips = 1;
    }
    relief_ = gpu_.create_image(rd, "terrain relief");
    ImageDesc vd;
    vd.format = VK_FORMAT_R32_SFLOAT;
    vd.extent = options_.sharp ? VkExtent3D{kSunVisSize, kSunVisSize, 1} : VkExtent3D{1, 1, 1};
    vd.layers = options_.sharp ? options_.slots : 1;
    vd.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
    vd.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    sunvis_ = gpu_.create_image(vd, "terrain sun visibility");
    ShadowField field;
    if (options_.sharp) {
        const std::uint64_t t0 = platform::monotonic_ns();
        sh_west_ = th.west();
        sh_east_ = th.east();
        sh_south_ = th.south();
        sh_north_ = th.north();
        field = build_shadow_field(options_.theatre, sh_south_, sh_north_, sh_west_, sh_east_,
                                   std::min(8192U, gpu_.limits().maxImageDimension2D));
        VIPER_LOG_INFO("render", "terrain: shadow height field {} x {} in {:.0f} ms", field.width,
                       field.height, static_cast<double>(platform::monotonic_ns() - t0) * 1e-6);
    } else {
        field.width = 1;
        field.height = 1;
        field.h.assign(1, 0.0F);
    }
    ImageDesc sd;
    sd.format = VK_FORMAT_R32_SFLOAT;
    sd.extent = {field.width, field.height, 1};
    sd.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    shadow_ = gpu_.create_image(sd, "terrain shadow heights");
    const VkDeviceSize field_bytes = field.h.size() * sizeof(float);
    Buffer field_staging =
        gpu_.create_buffer(field_bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "staging");
    if (field_staging.buffer != VK_NULL_HANDLE) {
        std::memcpy(field_staging.mapped, field.h.data(), field_bytes);
    }
    if (vertices_.buffer == VK_NULL_HANDLE || indices_.buffer == VK_NULL_HANDLE ||
        albedo_.image == VK_NULL_HANDLE || staging.buffer == VK_NULL_HANDLE ||
        relief_.image == VK_NULL_HANDLE || shadow_.image == VK_NULL_HANDLE ||
        sunvis_.image == VK_NULL_HANDLE || field_staging.buffer == VK_NULL_HANDLE) {
        error_ = "cannot allocate terrain GPU memory";
        gpu_.destroy(staging);
        gpu_.destroy(field_staging);
        return;
    }
    std::memcpy(staging.mapped, idx.data(), idx.size() * sizeof(std::uint16_t));
    gpu_.submit_now([&](VkCommandBuffer cmd) {
        VkBufferCopy c{0, 0, idx.size() * sizeof(std::uint16_t)};
        vkCmdCopyBuffer(cmd, staging.buffer, indices_.buffer, 1, &c);
        transition(cmd, albedo_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                   VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        transition(cmd, relief_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                   VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        transition(cmd, sunvis_, VK_IMAGE_LAYOUT_GENERAL,
                   VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                   VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT | VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        transition(cmd, shadow_, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT,
                   VK_ACCESS_2_TRANSFER_WRITE_BIT);
        VkBufferImageCopy fc{};
        fc.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        fc.imageExtent = {field.width, field.height, 1};
        vkCmdCopyBufferToImage(cmd, field_staging.buffer, shadow_.image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &fc);
        transition(cmd, shadow_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                   VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                   VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    gpu_.destroy(staging);
    gpu_.destroy(field_staging);
    albedo_.access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;

    free_slots_.reserve(options_.slots);
    for (std::uint32_t s = options_.slots; s > 0; --s) {
        free_slots_.push_back(s - 1);
    }
    slot_owner_.assign(options_.slots, TileKey{});
    if (options_.sharp) {
        // The erosion detail costs about 0.1 s per node: use more threads.
        options_.workers = std::max(options_.workers, std::thread::hardware_concurrency() / 2);
    }
    for (std::uint32_t w = 0; w < std::max(1U, options_.workers); ++w) {
        workers_.emplace_back([this, w] { worker_main(w); });
    }
    ok_ = true;
    VIPER_LOG_INFO("render",
                   "terrain: theatre {} ({} root nodes at level {}), {} node slots "
                   "({:.0f} MB), {} loading threads",
                   th.name(), roots_.size(), root_level, options_.slots,
                   static_cast<double>(vbytes + albedo_.bytes + relief_.bytes + shadow_.bytes +
                                       sunvis_.bytes) /
                       1048576.0,
                   workers_.size());
}

void TerrainRenderer::set_sun(const sim::Vec3& sun_ecef) {
    if (!options_.sharp) {
        sun_step_ = {};
        return;
    }
    constexpr double kD2R = 3.14159265358979323846 / 180.0;
    const double lat = 0.5 * (sh_south_ + sh_north_) * kD2R;
    const double lon = 0.5 * (sh_west_ + sh_east_) * kD2R;
    const sim::Vec3 east{-std::sin(lon), std::cos(lon), 0.0};
    const sim::Vec3 north{-std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon),
                          std::cos(lat)};
    const sim::Vec3 up{std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat)};
    const sim::Vec3 s = sim::normalized(sun_ecef);
    const double e = sim::dot(s, east);
    const double n = sim::dot(s, north);
    const double u = sim::dot(s, up);
    const double hl = std::max(std::hypot(e, n), 1e-6);
    const double w_m = (sh_east_ - sh_west_) * kMetresPerDegree * std::cos(lat);
    const double h_m = (sh_north_ - sh_south_) * kMetresPerDegree;
    sun_step_ = {static_cast<float>(e / hl / w_m), static_cast<float>(-n / hl / h_m),
                 static_cast<float>(u / hl), 1.0F};
    // Recompute the cached visibility once the sun has moved about 0.1 deg
    // (a few seconds of sim time; shadows creep, they do not jump).
    if (sim::dot(s, sun_ref_) < std::cos(0.002)) {
        sun_ref_ = s;
        ++sun_version_;
    }
}

TerrainRenderer::~TerrainRenderer() {
    {
        std::lock_guard lock{mutex_};
        stop_ = true;
    }
    wake_.notify_all();
    for (std::thread& t : workers_) {
        t.join();
    }
    gpu_.destroy(vertices_);
    gpu_.destroy(indices_);
    gpu_.destroy(albedo_);
    gpu_.destroy(relief_);
    gpu_.destroy(shadow_);
    gpu_.destroy(sunvis_);
}

bool TerrainRenderer::can_split(const TileKey& k) const {
    const std::uint32_t c = k.z + 1;
    if (c > 22) {
        return false;
    }
    for (const TileRect& r : image_rects_) {
        if (r.z >= c && intersects(r, k)) {
            return true;
        }
    }
    // Sharp mode refines two levels further (about 1 m cells, 0.3 m
    // relief texels near the eye): the erosion detail fills them in.
    const std::uint32_t below = options_.sharp ? 4U : 2U;
    for (const TileRect& r : height_rects_) {
        if (r.z + below >= c && intersects(r, k)) {
            return true;
        }
    }
    return false;
}

void TerrainRenderer::bounds(const TileKey& k, sim::Vec3& center, double& radius) const {
    const auto it = nodes_.find(k);
    if (it != nodes_.end() && it->second.state == State::Resident) {
        center = it->second.center;
        radius = it->second.radius;
        return;
    }
    const double span = span_deg(static_cast<int>(k.z));
    const double west = -180.0 + k.x * span;
    const double north = 90.0 - k.y * span;
    std::array<sim::Vec3, 18> pts{};
    std::size_t n = 0;
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            const double lat = north - j * span * 0.5;
            const double lon = west + i * span * 0.5;
            pts[n++] = ecef(lat, lon, min_height_);
            pts[n++] = ecef(lat, lon, max_height_);
        }
    }
    sim::Vec3 lo = pts[0];
    sim::Vec3 hi = pts[0];
    for (const sim::Vec3& p : pts) {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
    }
    center = (lo + hi) * 0.5;
    radius = sim::norm(hi - lo) * 0.5;
}

void TerrainRenderer::request(const TileKey& k, double priority) {
    wanted_.emplace_back(priority, k);
}

void TerrainRenderer::select(const TileKey& k, std::span<const CullView> views, int depth) {
    sim::Vec3 c;
    double r = 0.0;
    bounds(k, c, r);
    bool visible = false;
    double error_px = 0.0;
    double nearest = 1e30;
    const double cell = span_deg(static_cast<int>(k.z)) * kMetresPerDegree / kGrid;
    for (const CullView& v : views) {
        const sim::Vec3 rel = c - v.eye;
        const double dist = std::max(sim::norm(rel) - r, 1.0);
        nearest = std::min(nearest, dist);
        error_px = std::max(error_px, cell / dist * v.pixels_per_tangent);
        const sim::Vec3 cam = v.ecef_to_cam * rel;
        // Side planes x <= right * z, -x <= left * z, and the same for y.
        const bool culled =
            cam.z < -r ||
            (cam.x - v.fov.right * cam.z) / std::sqrt(1 + v.fov.right * v.fov.right) > r ||
            (-cam.x - v.fov.left * cam.z) / std::sqrt(1 + v.fov.left * v.fov.left) > r ||
            (cam.y - v.fov.down * cam.z) / std::sqrt(1 + v.fov.down * v.fov.down) > r ||
            (-cam.y - v.fov.up * cam.z) / std::sqrt(1 + v.fov.up * v.fov.up) > r;
        visible = visible || !culled;
    }
    const auto it = nodes_.find(k);
    const bool resident = it != nodes_.end() && it->second.state == State::Resident;
    if (resident) {
        it->second.last_used = frame_;
    }
    if (!visible && depth > 0) {
        return;
    }
    const double priority = static_cast<double>(k.z) * 1e7 + nearest;
    if (error_px > options_.lod_pixels && can_split(k)) {
        bool all = true;
        for (std::uint32_t dy = 0; dy < 2; ++dy) {
            for (std::uint32_t dx = 0; dx < 2; ++dx) {
                const TileKey ch{k.z + 1, k.x * 2 + dx, k.y * 2 + dy};
                const auto ci = nodes_.find(ch);
                if (ci == nodes_.end() || ci->second.state != State::Resident) {
                    all = false;
                    if (ci == nodes_.end()) {
                        request(ch, priority);
                    }
                } else {
                    ci->second.last_used = frame_;
                }
            }
        }
        if (all) {
            for (std::uint32_t dy = 0; dy < 2; ++dy) {
                for (std::uint32_t dx = 0; dx < 2; ++dx) {
                    select({k.z + 1, k.x * 2 + dx, k.y * 2 + dy}, views, depth + 1);
                }
            }
            return;
        }
    }
    if (!visible) {
        return;
    }
    if (resident) {
        draw_list_.push_back(k);
        stats_.deepest_level = std::max(stats_.deepest_level, k.z);
    } else if (it == nodes_.end()) {
        request(k, priority);
    }
}

void TerrainRenderer::update(std::span<const CullView> views) {
    VIPER_PROFILE_ZONE("terrain.update");
    if (!ok_) {
        return;
    }
    ++frame_;
    draw_list_.clear();
    wanted_.clear();
    stats_.deepest_level = 0;
    for (const TileKey& root : roots_) {
        select(root, views, 0);
    }
    std::sort(wanted_.begin(), wanted_.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    {
        std::lock_guard lock{mutex_};
        // Replace the queue: what was queued but not started is forgotten.
        for (const TileKey& k : queue_) {
            nodes_.erase(k);
        }
        queue_.clear();
        const std::size_t max_queued = 8 * workers_.size();
        for (const auto& [prio, k] : wanted_) {
            if (queue_.size() >= max_queued) {
                break;
            }
            if (nodes_.contains(k)) {
                continue;
            }
            nodes_[k] = Node{};
            queue_.push_back(k);
        }
        stats_.pending = static_cast<std::uint32_t>(queue_.size() + in_flight_ + done_.size());
        stats_.loads = loads_;
        stats_.load_ms_mean = loads_ > 0 ? load_ms_sum_ / static_cast<double>(loads_) : 0.0;
    }
    wake_.notify_all();
    stats_.drawn = static_cast<std::uint32_t>(draw_list_.size());
    // Sharp mode: nodes whose sun visibility is missing (all of them, before
    // they are drawn) or stale (a few per frame, nearest first).
    jobs_.clear();
    if (options_.sharp) {
        constexpr std::size_t kStalePerFrame = 32;
        std::size_t stale = 0;
        const double w = sh_east_ - sh_west_;
        const double h = sh_north_ - sh_south_;
        for (const TileKey& k : draw_list_) {
            Node& n = nodes_.at(k);
            if (n.sun_version == sun_version_) {
                continue;
            }
            if (n.sun_version != 0 && stale >= kStalePerFrame) {
                continue;
            }
            stale += n.sun_version != 0 ? 1 : 0;
            n.sun_version = sun_version_;
            const double span = span_deg(static_cast<int>(k.z));
            jobs_.push_back({n.slot,
                             {static_cast<float>((-180.0 + k.x * span - sh_west_) / w),
                              static_cast<float>((sh_north_ - (90.0 - k.y * span)) / h),
                              static_cast<float>(span / w), static_cast<float>(span / h)}});
        }
    }
    stats_.resident = options_.slots - static_cast<std::uint32_t>(free_slots_.size());
}

std::uint32_t TerrainRenderer::take_slot() {
    if (!free_slots_.empty()) {
        const std::uint32_t s = free_slots_.back();
        free_slots_.pop_back();
        return s;
    }
    // Least recently used node not drawn in the last frames in flight.
    auto victim = nodes_.end();
    for (auto it = nodes_.begin(); it != nodes_.end(); ++it) {
        if (it->second.state != State::Resident || it->second.last_used + 3 > frame_) {
            continue;
        }
        if (victim == nodes_.end() || it->second.last_used < victim->second.last_used) {
            victim = it;
        }
    }
    if (victim == nodes_.end()) {
        return UINT32_MAX;
    }
    const std::uint32_t s = victim->second.slot;
    nodes_.erase(victim);
    return s;
}

void TerrainRenderer::upload(VkCommandBuffer cmd, Buffer& staging, VkDeviceSize& offset) {
    VIPER_PROFILE_ZONE("terrain.upload");
    stats_.uploaded_this_frame = 0;
    if (!ok_) {
        return;
    }
    std::vector<std::unique_ptr<NodeData>> ready;
    {
        std::lock_guard lock{mutex_};
        const std::size_t n = std::min<std::size_t>(done_.size(), options_.uploads_per_frame);
        std::move(done_.begin(), done_.begin() + static_cast<std::ptrdiff_t>(n),
                  std::back_inserter(ready));
        done_.erase(done_.begin(), done_.begin() + static_cast<std::ptrdiff_t>(n));
    }
    struct Copy {
        std::uint32_t slot;
        VkDeviceSize vtx;
        VkDeviceSize tex;
    };
    std::vector<Copy> copies;
    std::vector<std::unique_ptr<NodeData>> later;
    const VkDeviceSize vbytes = VkDeviceSize{kVertices} * sizeof(Vertex);
    for (auto& d : ready) {
        auto it = nodes_.find(d->key);
        if (it == nodes_.end() || !d->ok) {
            if (it != nodes_.end()) {
                nodes_.erase(it);
            }
            continue;
        }
        const VkDeviceSize relief_bytes = options_.sharp ? kTexelBytes : 0;
        const VkDeviceSize need = vbytes + kTexelBytes + relief_bytes + 16;
        if (offset + need > staging.size) {
            later.push_back(std::move(d));
            continue;
        }
        const std::uint32_t slot = take_slot();
        it = nodes_.find(d->key);  // take_slot may erase other nodes
        if (slot == UINT32_MAX || it == nodes_.end()) {
            if (it != nodes_.end()) {
                nodes_.erase(it);
            }
            if (slot != UINT32_MAX) {
                free_slots_.push_back(slot);
            }
            continue;
        }
        offset = (offset + 15) & ~VkDeviceSize{15};
        auto* base = static_cast<std::uint8_t*>(staging.mapped);
        std::memcpy(base + offset, d->vertices.data(), vbytes);
        std::memcpy(base + offset + vbytes, d->texels.data(), kTexelBytes);
        if (relief_bytes > 0) {
            if (d->relief.size() == kTexelBytes) {
                std::memcpy(base + offset + vbytes + kTexelBytes, d->relief.data(), kTexelBytes);
            } else {
                // No relief built (no posts): flat up, no cavity.
                std::memset(base + offset + vbytes + kTexelBytes, 0, kTexelBytes);
            }
        }
        copies.push_back({slot, offset, offset + vbytes});
        offset += vbytes + kTexelBytes + relief_bytes;
        Node& n = it->second;
        n.state = State::Resident;
        n.slot = slot;
        n.origin = d->origin;
        n.center = d->center;
        n.radius = d->radius;
        n.last_used = frame_;
        slot_owner_[slot] = d->key;
        std::lock_guard lock{mutex_};
        ++loads_;
        load_ms_sum_ += d->build_ms;
    }
    if (!later.empty()) {
        std::lock_guard lock{mutex_};
        for (auto& d : later) {
            done_.push_back(std::move(d));
        }
    }
    if (copies.empty()) {
        return;
    }
    std::vector<VkImageMemoryBarrier2> to_dst;
    std::vector<VkImageMemoryBarrier2> to_read;
    for (const Copy& c : copies) {
        VkImageMemoryBarrier2 b{};
        b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
        b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = albedo_.image;
        b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, kTexMips, c.slot, 1};
        b.srcStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
        b.srcAccessMask = VK_ACCESS_2_NONE;
        b.dstStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
        b.dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
        b.oldLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        b.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        to_dst.push_back(b);
        b.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
        b.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
        b.dstStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
        b.dstAccessMask = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
        b.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
        b.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        to_read.push_back(b);
        if (options_.sharp) {
            to_dst.push_back(to_dst.back());
            to_dst.back().image = relief_.image;
            to_read.push_back(b);
            to_read.back().image = relief_.image;
        }
    }
    VkMemoryBarrier2 war{};
    war.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
    war.srcStageMask = VK_PIPELINE_STAGE_2_VERTEX_ATTRIBUTE_INPUT_BIT;
    war.dstStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
    war.dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    VkDependencyInfo dep{};
    dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
    dep.memoryBarrierCount = 1;
    dep.pMemoryBarriers = &war;
    dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(to_dst.size());
    dep.pImageMemoryBarriers = to_dst.data();
    vkCmdPipelineBarrier2(cmd, &dep);

    for (const Copy& c : copies) {
        VkBufferCopy vc{c.vtx, VkDeviceSize{c.slot} * vbytes, vbytes};
        vkCmdCopyBuffer(cmd, staging.buffer, vertices_.buffer, 1, &vc);
        std::array<VkBufferImageCopy, kTexMips> regions{};
        VkDeviceSize at = c.tex;
        for (std::uint32_t m = 0; m < kTexMips; ++m) {
            const std::uint32_t s = kTexSize >> m;
            regions[m].bufferOffset = at;
            regions[m].imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m, c.slot, 1};
            regions[m].imageExtent = {s, s, 1};
            at += VkDeviceSize{s} * s * 4;
        }
        vkCmdCopyBufferToImage(cmd, staging.buffer, albedo_.image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, kTexMips, regions.data());
        if (options_.sharp) {
            for (auto& r : regions) {
                r.bufferOffset += kTexelBytes;
            }
            vkCmdCopyBufferToImage(cmd, staging.buffer, relief_.image,
                                   VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, kTexMips, regions.data());
        }
    }

    VkMemoryBarrier2 raw{};
    raw.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
    raw.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
    raw.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    raw.dstStageMask = VK_PIPELINE_STAGE_2_VERTEX_ATTRIBUTE_INPUT_BIT;
    raw.dstAccessMask = VK_ACCESS_2_VERTEX_ATTRIBUTE_READ_BIT;
    dep.pMemoryBarriers = &raw;
    dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(to_read.size());
    dep.pImageMemoryBarriers = to_read.data();
    vkCmdPipelineBarrier2(cmd, &dep);
    stats_.uploaded_this_frame = static_cast<std::uint32_t>(copies.size());
}

void TerrainRenderer::draw(PassContext& ctx, VkPipelineLayout layout,
                           const sim::Vec3& ref_eye) const {
    if (!ok_ || draw_list_.empty()) {
        return;
    }
    const VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(ctx.cmd, 0, 1, &vertices_.buffer, &zero);
    vkCmdBindIndexBuffer(ctx.cmd, indices_.buffer, 0, VK_INDEX_TYPE_UINT16);
    for (const TileKey& k : draw_list_) {
        const Node& n = nodes_.at(k);
        // Origin and texture layer; the node's place in the shadow height
        // field; the sun step (TerrainRenderer::set_sun).
        std::array<float4, 3> push{};
        push[0] = to_float4(n.origin - ref_eye, static_cast<float>(n.slot));
        if (options_.sharp) {
            const double span = span_deg(static_cast<int>(k.z));
            const double w = sh_east_ - sh_west_;
            const double h = sh_north_ - sh_south_;
            push[1] = {static_cast<float>((-180.0 + k.x * span - sh_west_) / w),
                       static_cast<float>((sh_north_ - (90.0 - k.y * span)) / h),
                       static_cast<float>(span / w), static_cast<float>(span / h)};
            push[2] = {sun_step_[0], sun_step_[1], sun_step_[2], sun_step_[3]};
        }
        vkCmdPushConstants(ctx.cmd, layout, VK_SHADER_STAGE_ALL, 0, sizeof(push), push.data());
        vkCmdDrawIndexed(ctx.cmd, index_count_, 1, 0, static_cast<std::int32_t>(n.slot * kVertices),
                         0);
        ++ctx.draws;
        ctx.triangles += index_count_ / 3;
    }
}

bool TerrainRenderer::idle() const {
    std::lock_guard lock{mutex_};
    return queue_.empty() && in_flight_ == 0 && done_.empty();
}

}  // namespace viper::render
