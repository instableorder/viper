#include "shader_types.hpp"

#include <viper/core/log.hpp>
#include <viper/core/profile.hpp>
#include <viper/platform/platform.hpp>
#include <viper/render/terrain_materials.hpp>
#include <viper/render/terrain_renderer.hpp>
#include <viper/sim/geo.hpp>
#include <viper/terrain/surface.hpp>
#include <viper/terrain/theatre.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <format>
#include <fstream>
#include <iterator>
#include <limits>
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
    double top = 0.0;
    terrain_lod::NodeErrors errors{};
    bool detail = false;  // the surface's detail reaches into this node
    gpu::TerrainSlot slot{};
    std::vector<std::uint16_t> heights;  // kHeightSize^2, unorm
    std::vector<std::uint8_t> texels;    // RGBA or BC7 blocks, all mips, largest first
    std::vector<std::uint8_t> classes;   // kClassSize^2 surface classes (detail materials)
    bool own_albedo = true;  // false: draws an ancestor's albedo layer (BC7 mode), texels empty
    std::vector<std::uint8_t> sharp;  // the four children's imagery side by side, or empty
    double build_ms = 0.0;
};

namespace {

constexpr double kMetresPerDegree = 111320.0;
// Levels nodes may refine below the finest heights: the base surface is
// smooth there (bicubic), so ridges keep their curve instead of showing the
// data's cells as a zigzag.
constexpr std::uint32_t kDepthBelowData = 4;
// Finest node level: about 1.2 m mesh cells, 0.3 m height samples. Nodes
// with surface detail (steep rough ground) may refine to it; the rest stop
// kDepthBelowData below their data.
constexpr std::uint32_t kMaxLevel = 18;
// Shortest detail wavelength a node shows, in height samples: shorter
// octaves would alias, and appear as the node's children take over.
constexpr double kSamplesPerWavelength = 4.0;
constexpr std::size_t kTexelBytes = [] {
    std::size_t n = 0;
    for (std::uint32_t s = TerrainRenderer::kTexSize; s >= 1; s /= 2) {
        n += static_cast<std::size_t>(s) * s * 4;
    }
    return n;
}();

constexpr std::size_t kBc7Bytes = terrain::bc7_tile_bytes();
// The largest mip of a tile, and a row of it (of 4 x 4 blocks for BC7).
constexpr std::size_t kTexTopBytes =
    std::size_t{TerrainRenderer::kTexSize} * TerrainRenderer::kTexSize * 4;
constexpr std::size_t kTexRowBytes = std::size_t{TerrainRenderer::kTexSize} * 4;
constexpr std::size_t kBc7TopBytes = kTexTopBytes / 4;
constexpr std::size_t kBc7RowBytes = std::size_t{TerrainRenderer::kTexSize} / 4 * 16;
static_assert(terrain::kBc7TileSize == TerrainRenderer::kTexSize &&
              terrain::kBc7TileMips == TerrainRenderer::kTexMips);

// BC7 for albedo built at run time (material colours, which are flat over
// a block anyway): each 4 x 4 block as one colour, its average, in mode 6
// with both endpoints equal. 7-bit endpoints share one low bit per endpoint
// with alpha (255), so a channel comes out as its value with the low bit set.
void encode_bc7_flat(const std::vector<std::uint8_t>& rgba, std::vector<std::uint8_t>& out) {
    out.assign(kBc7Bytes, 0);
    std::size_t src = 0;
    std::size_t dst = 0;
    for (std::uint32_t s = TerrainRenderer::kTexSize, m = 0; m < TerrainRenderer::kTexMips;
         ++m, s = std::max(1U, s / 2)) {
        const std::uint32_t blocks = std::max(1U, s / 4);
        const std::uint32_t span = std::min(4U, s);
        for (std::uint32_t by = 0; by < blocks; ++by) {
            for (std::uint32_t bx = 0; bx < blocks; ++bx) {
                unsigned sum[3] = {0, 0, 0};
                for (std::uint32_t y = 0; y < span; ++y) {
                    for (std::uint32_t x = 0; x < span; ++x) {
                        const std::uint8_t* t = &rgba[src + ((std::size_t{by} * span + y) * s +
                                                             std::size_t{bx} * span + x) *
                                                                4];
                        for (int c = 0; c < 3; ++c) {
                            sum[c] += t[c];
                        }
                    }
                }
                std::uint64_t lo = 1U << 6U;  // mode 6
                std::uint64_t hi = 0;
                std::uint32_t pos = 7;
                const auto put = [&](std::uint64_t v, std::uint32_t bits) {
                    for (std::uint32_t b = 0; b < bits; ++b, ++pos) {
                        const std::uint64_t bit = (v >> b) & 1U;
                        if (pos < 64) {
                            lo |= bit << pos;
                        } else {
                            hi |= bit << (pos - 64);
                        }
                    }
                };
                const unsigned n = span * span;
                for (int c = 0; c < 4; ++c) {
                    const unsigned v = c < 3 ? (sum[c] + n / 2) / n : 255U;
                    put(v >> 1U, 7);  // endpoint 0
                    put(v >> 1U, 7);  // endpoint 1
                }
                put(1, 1);  // p-bits: alpha 255
                put(1, 1);
                // indices: all 0 (endpoint 0)
                for (int i = 0; i < 8; ++i) {
                    out[dst + static_cast<std::size_t>(i)] =
                        static_cast<std::uint8_t>(lo >> (8 * i));
                    out[dst + 8 + static_cast<std::size_t>(i)] =
                        static_cast<std::uint8_t>(hi >> (8 * i));
                }
                dst += 16;
            }
        }
        src += static_cast<std::size_t>(s) * s * 4;
    }
}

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

// Height of the ground drawn beyond the theatre box: the box's edge height
// `edge` blends into the theatre's backdrop grid (GLO-90, terrain plan PR 5)
// over kBackdropRamp metres outside the box; without a grid the edge height
// stays. Nodes and the backdrop mesh both use it, so they meet. Scenery
// only: the sim's ground there is the ellipsoid (DR-12).
constexpr double kBackdropRamp = 3000.0;
double beyond_box(const terrain::Theatre& th, double lat, double lon, double edge) {
    const terrain::BackdropGrid& g = th.backdrop();
    if (g.empty()) {
        return edge;
    }
    const double dn = std::max({th.south() - lat, lat - th.north(), 0.0}) * kMetresPerDegree;
    const double de = std::max({th.west() - lon, lon - th.east(), 0.0}) * kMetresPerDegree *
                      std::cos(lat * (3.14159265358979323846 / 180.0));
    const double d = std::hypot(dn, de);
    if (d <= 0.0) {
        return edge;
    }
    const double t = std::min(d / kBackdropRamp, 1.0);
    const double w = t * t * (3.0 - 2.0 * t);
    return edge + (g.height_clamped(lat, lon) - edge) * w;
}

// Decoded 256 x 256 RGB imagery tile.
bool load_image(const terrain::Theatre& th, const TileKey& k, std::vector<std::uint8_t>& rgb) {
    std::vector<std::uint8_t> bytes;
    if (!th.image_bytes(k, bytes)) {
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

// --- worker ---------------------------------------------------------------------

namespace {

static_assert(TerrainRenderer::kHorizonSize == VIPER_TERRAIN_HORIZON_SIZE);
static_assert(TerrainRenderer::kHeightSize == VIPER_TERRAIN_HEIGHT_SIZE &&
              terrain_lod::kMeshGrid == VIPER_TERRAIN_MESH_GRID);

constexpr VkDeviceSize kHeightBytes = VkDeviceSize{TerrainRenderer::kHeightSize} *
                                      TerrainRenderer::kHeightSize * sizeof(std::uint16_t);
constexpr VkDeviceSize kClassBytes =
    VkDeviceSize{TerrainRenderer::kClassSize} * TerrainRenderer::kClassSize;
static_assert(TerrainRenderer::kClassSize == VIPER_TERRAIN_CLASS_SIZE);

bool any_contains(const std::vector<TileRect>& rects, const TileKey& k) {
    return std::any_of(rects.begin(), rects.end(),
                       [&](const TileRect& r) { return r.contains(k); });
}

TileKey child_key(const TileKey& k, std::uint32_t q) {
    return {k.z + 1, k.x * 2 + (q & 1U), k.y * 2 + (q >> 1U)};
}

// A tile's decoded imagery: its own, or its four children's at half size. A
// theatre can have a fine region over a coarse base with levels missing
// between them.
bool load_photo(const terrain::Theatre& th, const std::vector<TileRect>& image_rects,
                const TileKey& k, std::vector<std::uint8_t>& rgb) {
    if (any_contains(image_rects, k)) {
        return load_image(th, k, rgb);
    }
    constexpr std::size_t S = TerrainRenderer::kTexSize;
    std::vector<std::uint8_t> both(4 * S * S * 3);
    for (std::uint32_t q = 0; q < 4; ++q) {
        const TileKey c = child_key(k, q);
        if (!any_contains(image_rects, c) || !load_image(th, c, rgb)) {
            return false;
        }
        terrain::place_quarter(rgb, S * 3, q & 1U, q >> 1U, both);
    }
    terrain::halve_rgb(both, S, rgb);
    return true;
}

// Ground metres per pixel of a level's imagery (north-south).
float photo_metres(std::uint32_t level) {
    return static_cast<float>(span_deg(static_cast<int>(level)) * kMetresPerDegree /
                              TerrainRenderer::kTexSize);
}

// Albedo: own imagery, else a crop of the nearest ancestor's, else material
// colours from the heights' level `hz`.
void build_albedo(const terrain::Theatre& th, const std::vector<TileRect>& image_rects,
                  std::uint32_t hz, TerrainRenderer::NodeData& out) {
    const TileKey k = out.key;
    out.texels.assign(kTexelBytes, 255);
    constexpr std::uint32_t S = TerrainRenderer::kTexSize;
    std::vector<std::uint8_t> rgb;
    bool textured = false;
    for (std::uint32_t l = k.z;; --l) {
        const std::uint32_t d = k.z - l;
        const TileKey a{l, k.x >> d, k.y >> d};
        if (load_photo(th, image_rects, a, rgb)) {
            out.slot.frame[0].w = photo_metres(l);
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
}

// Albedo with BC7 imagery: the node's own tile as it is; else, if an
// ancestor that is a node (root level or finer) has imagery, nothing here:
// the node draws that ancestor's layer (TerrainInstance::albedo); else
// material colours, encoded flat.
void build_albedo_bc7(const terrain::Theatre& th, const std::vector<TileRect>& image_rects,
                      std::uint32_t hz, std::uint32_t root_level, TerrainRenderer::NodeData& out) {
    const TileKey k = out.key;
    const auto listed = [&](const TileKey& a) { return any_contains(image_rects, a); };
    if (listed(k)) {
        std::vector<std::uint8_t> bytes;
        std::string err;
        if (th.image_bytes(k, bytes) && terrain::decode_bc7_tile(bytes, out.texels, err)) {
            out.own_albedo = true;
            out.slot.frame[0].w = photo_metres(k.z);
            return;
        }
        VIPER_LOG_WARN("render", "terrain: imagery tile {}/{}/{}: {}", k.z, k.x, k.y,
                       err.empty() ? "cannot read" : err);
    } else {
        for (std::uint32_t l = k.z; l > root_level;) {
            --l;
            const std::uint32_t d = k.z - l;
            if (listed({l, k.x >> d, k.y >> d})) {
                out.own_albedo = false;
                out.texels.clear();
                return;
            }
        }
    }
    build_albedo(th, {}, hz, out);  // material colours only
    std::vector<std::uint8_t> rgba = std::move(out.texels);
    encode_bc7_flat(rgba, out.texels);
    out.own_albedo = true;
}

// The imagery of the node's four children, for a node whose texels are of its
// own level (their mips continue it). Left empty unless all four have it.
void build_sharp(const terrain::Theatre& th, const std::vector<TileRect>& image_rects, bool bc7,
                 TerrainRenderer::NodeData& out) {
    const TileKey k = out.key;
    if (out.slot.frame[0].w != photo_metres(k.z)) {
        return;
    }
    const std::size_t top = bc7 ? kBc7TopBytes : kTexTopBytes;
    std::vector<std::uint8_t> sharp(4 * top);
    std::vector<std::uint8_t> bytes;
    std::vector<std::uint8_t> tile;
    std::string err;
    for (std::uint32_t q = 0; q < 4; ++q) {
        if (bc7) {
            const TileKey c = child_key(k, q);
            if (!any_contains(image_rects, c) || !th.image_bytes(c, bytes) ||
                !terrain::decode_bc7_tile(bytes, tile, err)) {
                return;
            }
        } else {
            if (!load_photo(th, image_rects, child_key(k, q), bytes)) {
                return;
            }
            tile.assign(top, 255);
            for (std::size_t i = 0; i < top / 4; ++i) {
                std::copy_n(&bytes[i * 3], 3, &tile[i * 4]);
            }
        }
        terrain::place_quarter(std::span{tile}.first(top), bc7 ? kBc7RowBytes : kTexRowBytes,
                               q & 1U, q >> 1U, sharp);
    }
    out.sharp = std::move(sharp);
}

// Surface classes for the detail materials: the class of the cell of the
// heights' level `hz` under each texel's centre. Where that tile has no
// classes they stay Unknown.
void build_classes(const terrain::Theatre& th, std::uint32_t hz, TerrainRenderer::NodeData& out) {
    const TileKey k = out.key;
    constexpr std::uint32_t C = TerrainRenderer::kClassSize;
    constexpr double kTexelCells = static_cast<double>(terrain::kCells) / C;
    out.classes.assign(std::size_t{C} * C, 0);
    const std::uint32_t d = k.z - hz;
    const terrain::HeightTile* src = th.height_tile({hz, k.x >> d, k.y >> d});
    if (src == nullptr || src->material.empty()) {
        return;
    }
    const double scale = static_cast<double>(1U << d);
    const double ax = static_cast<double>(k.x >> d) * terrain::kCells;
    const double ay = static_cast<double>(k.y >> d) * terrain::kCells;
    for (std::uint32_t y = 0; y < C; ++y) {
        const int cy = std::clamp(
            static_cast<int>(std::floor(
                (static_cast<double>(k.y) * terrain::kCells + (y + 0.5) * kTexelCells) / scale -
                ay)),
            0, terrain::kCells - 1);
        for (std::uint32_t x = 0; x < C; ++x) {
            const int cx = std::clamp(
                static_cast<int>(std::floor(
                    (static_cast<double>(k.x) * terrain::kCells + (x + 0.5) * kTexelCells) / scale -
                    ax)),
                0, terrain::kCells - 1);
            out.classes[std::size_t{y} * C + x] =
                static_cast<std::uint8_t>(src->material_at(cy, cx));
        }
    }
}

// Ground metres for the detail materials (gpu::TerrainSlot::detail): east
// and south of the theatre's north-west corner on a plane with the
// theatre's middle latitude's scale, so the textures run on across nodes.
float4 detail_frame(const terrain::Theatre& th, const TileKey& k) {
    constexpr double kD2R = 3.14159265358979323846 / 180.0;
    const double kx = kMetresPerDegree * std::cos(0.5 * (th.south() + th.north()) * kD2R);
    const double span = span_deg(static_cast<int>(k.z));
    const double x0 = (-180.0 + k.x * span - th.west()) * kx;
    const double y0 = (th.north() - (90.0 - k.y * span)) * kMetresPerDegree;
    const auto wrap = [](double v) {
        const double p = VIPER_TERRAIN_DETAIL_PERIOD;
        const double r = std::fmod(v, p);
        return r < 0.0 ? r + p : r;
    };
    return {static_cast<float>(wrap(x0)), static_cast<float>(wrap(y0)),
            static_cast<float>(span * kx), static_cast<float>(span * kMetresPerDegree)};
}

// Whether a runway with markings (fill_runways) may touch a sphere (ECEF).
bool runway_near(const terrain::Theatre& th, const sim::Vec3& center, double radius) {
    constexpr double kAround = 200.0;  // m: half its width, what is painted before it, the geoid
    const auto& rws = th.runways();
    const std::size_t n = std::min<std::size_t>(rws.size(), VIPER_TERRAIN_MAX_RUNWAYS);
    return std::any_of(
        rws.begin(), rws.begin() + static_cast<std::ptrdiff_t>(n),
        [&](const terrain::RunwayInfo& r) {
            const sim::Vec3 a = ecef(r.lat[0], r.lon[0], r.elev_ft[0] * 0.3048);
            const sim::Vec3 way = ecef(r.lat[1], r.lon[1], r.elev_ft[1] * 0.3048) - a;
            const double along =
                std::clamp(sim::dot(center - a, way) / std::max(sim::dot(way, way), 1.0), 0.0, 1.0);
            return sim::norm(center - a - way * along) < radius + kAround;
        });
}

void build_node(const terrain::Theatre& th, const std::vector<TileRect>& image_rects, bool bc7,
                bool sharp_photos, std::uint32_t root_level, TerrainRenderer::NodeData& out) {
    const TileKey k = out.key;
    constexpr int H = static_cast<int>(TerrainRenderer::kHeightSize);
    const double span = span_deg(static_cast<int>(k.z));
    const double west = -180.0 + k.x * span;
    const double north = 90.0 - k.y * span;
    const double step = span / (H - 3);  // between height samples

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

    // Heights from the surface function S, the sim's ground: data no finer
    // than the node's own samples and detail octaves at least
    // kSamplesPerWavelength samples long (finer would alias). At the finest
    // levels that is all of S. Outside the theatre box the sim's ground is
    // the ellipsoid (DR-12); the renderer extends the box's edge instead,
    // so the horizon shows no cliff. Only seen when flying beyond the box.
    const terrain::Surface surface(th);
    std::vector<double> lats(static_cast<std::size_t>(H));
    std::vector<double> lons(static_cast<std::size_t>(H));
    for (int j = 0; j < H; ++j) {
        lats[static_cast<std::size_t>(j)] =
            std::clamp(north - (j - 1) * step, th.south(), th.north());
        lons[static_cast<std::size_t>(j)] = std::clamp(west + (j - 1) * step, th.west(), th.east());
    }
    std::vector<double> h(static_cast<std::size_t>(H) * H, 0.0);
    // The mask only decides whether a node may split deeper than
    // kDepthBelowData under the data (can_split), so coarser nodes skip it:
    // over a coarse node it would gather millions of sim-level posts.
    const bool want_mask = k.z + 1 > static_cast<std::uint32_t>(th.sim_level()) + kDepthBelowData;
    std::vector<double> mask(want_mask ? h.size() : 0, 0.0);
    const double min_wavelength = kSamplesPerWavelength * step * kMetresPerDegree;
    surface.grid(lats, lons, static_cast<int>(k.z), min_wavelength, h, mask);
    out.detail = std::any_of(mask.begin(), mask.end(), [](double m) { return m > 0.0; });
    double lo = 1e30;
    double hi = -1e30;
    bool any = false;
    for (const double v : h) {
        if (!std::isnan(v)) {
            lo = std::min(lo, v);
            hi = std::max(hi, v);
            any = true;
        }
    }
    if (!any) {
        return;
    }
    // Samples without data (outside every tile): the node's lowest height.
    for (std::size_t at = 0; at < h.size(); ++at) {
        if (std::isnan(h[at])) {
            h[at] = lo;
        }
    }
    // Beyond the box: the edge blends into the backdrop grid.
    if (!th.backdrop().empty()) {
        for (int j = 0; j < H; ++j) {
            const double lat = north - (j - 1) * step;
            for (int i = 0; i < H; ++i) {
                const double lon = west + (i - 1) * step;
                double& v = h[(static_cast<std::size_t>(j) * static_cast<std::size_t>(H)) +
                              static_cast<std::size_t>(i)];
                v = beyond_box(th, lat, lon, v);
            }
        }
        lo = *std::min_element(h.begin(), h.end());
        hi = *std::max_element(h.begin(), h.end());
    }
    const double range = std::max(hi - lo, 0.01);
    out.heights.resize(h.size());
    for (std::size_t at = 0; at < h.size(); ++at) {
        out.heights[at] = static_cast<std::uint16_t>(
            std::lround(std::clamp((h[at] - lo) / range, 0.0, 1.0) * 65535.0));
    }

    // North-south size, the larger one, for the curvature the cells cut off.
    out.errors = terrain_lod::node_errors(h, span * terrain_lod::kMetresPerDegree);
    out.top = hi;

    const terrain_lod::NodeFrame f = terrain_lod::node_frame(k, 0.5 * (lo + hi));
    out.origin = f.origin;
    for (std::size_t c = 0; c < 9; ++c) {
        out.slot.frame[c] = to_float4(f.points[c], 0.0F);
        out.slot.up[c] = to_float4(f.ups[c], 0.0F);
    }
    const double skirt = std::max(20.0, terrain_lod::cell_m(k.z));
    out.slot.height = {static_cast<float>(lo), static_cast<float>(range), static_cast<float>(skirt),
                       static_cast<float>(k.z)};
    out.slot.detail = detail_frame(th, k);
    build_classes(th, hz, out);

    // Bounding sphere: the frame's points at both height extremes and the
    // skirts' depth.
    sim::Vec3 bl = f.points[0] + f.ups[0] * lo;
    sim::Vec3 bh = bl;
    for (int j = 0; j <= 4; ++j) {
        for (int i = 0; i <= 4; ++i) {
            for (const double hh : {lo - skirt, hi}) {
                const sim::Vec3 p = terrain_lod::evaluate(f, i / 4.0, j / 4.0, hh);
                bl = {std::min(bl.x, p.x), std::min(bl.y, p.y), std::min(bl.z, p.z)};
                bh = {std::max(bh.x, p.x), std::max(bh.y, p.y), std::max(bh.z, p.z)};
            }
        }
    }
    // The surface bulges between the 5 x 5 points by up to the sagitta of a
    // quarter of the node.
    const double quarter = span * terrain_lod::kMetresPerDegree / 4.0;
    out.center = f.origin + (bl + bh) * 0.5;
    out.radius = sim::norm(bh - bl) * 0.5 + quarter * quarter / (8.0 * 6.3e6);
    out.slot.up[0].w = runway_near(th, out.center, out.radius) ? 1.0F : 0.0F;

    if (bc7) {
        build_albedo_bc7(th, image_rects, hz, root_level, out);
    } else {
        build_albedo(th, image_rects, hz, out);
    }
    if (sharp_photos && out.own_albedo) {
        build_sharp(th, image_rects, bc7, out);
    }
    out.ok = true;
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
            build_node(th, image_rects_, bc7_, options_.sharp_photos, root_level_, *data);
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
    root_level_ = root_level;
    ranges_ = terrain_lod::Ranges::from_view(1000.0, options_.lod_pixels, root_level_);

    options_.slots = std::min(options_.slots, gpu_.limits().maxImageArrayLayers);
    slot_table_ =
        gpu_.create_buffer(VkDeviceSize{options_.slots} * sizeof(gpu::TerrainSlot),
                           VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                           false, "terrain slots");
    instances_ = gpu_.create_buffer(
        VkDeviceSize{kFramesInFlight} * options_.slots * sizeof(gpu::TerrainInstance),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "terrain instances");

    // Shared index list over the implicit grid (terrain.vert).
    const terrain_lod::GridMesh mesh = terrain_lod::grid_mesh();
    const std::vector<std::uint16_t>& idx = mesh.indices;
    index_ranges_ = mesh.ranges;
    indices_ =
        gpu_.create_buffer(idx.size() * sizeof(std::uint16_t),
                           VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                           false, "terrain indices");
    Buffer staging = gpu_.create_buffer(idx.size() * sizeof(std::uint16_t),
                                        VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "staging");

    // BC7 imagery is uploaded as baked (a quarter of RGBA8's memory); a
    // theatre with JPEG imagery is decoded to RGBA8.
    bc7_ = th.image_bc7();
    if (bc7_ && !gpu_.texture_bc()) {
        error_ = "the theatre's imagery is BC7, which this GPU cannot sample";
        VIPER_LOG_ERROR("render", "terrain: {}", error_);
        return;
    }
    ImageDesc d;
    d.format = bc7_ ? VK_FORMAT_BC7_SRGB_BLOCK : VK_FORMAT_R8G8B8A8_SRGB;
    d.extent = {kTexSize, kTexSize, 1};
    d.layers = options_.slots;
    d.mips = kTexMips;
    d.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    d.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    albedo_ = gpu_.create_image(d, "terrain albedo");
    if (options_.sharp_photos) {
        d.extent = {kSharpSize, kSharpSize, 1};
        d.mips = kTexMips + 1;
        sharp_albedo_ = gpu_.create_image(d, "terrain sharp albedo");
        if (sharp_albedo_.image == VK_NULL_HANDLE) {
            VIPER_LOG_WARN("render", "terrain: no memory for the sharp photos: ordinary ones only");
            options_.sharp_photos = false;
        }
    }
    if (!options_.sharp_photos) {
        d.extent = {4, 4, 1};
        d.layers = 1;
        d.mips = 1;
        sharp_albedo_ = gpu_.create_image(d, "terrain sharp albedo");
    }
    d.layers = options_.slots;
    // Heights are read unfiltered and filtered in the shaders, in
    // full float precision (hardware filtering quantizes its weights, which
    // shows as banding in the lighting).
    d.format = VK_FORMAT_R16_UNORM;
    d.extent = {kHeightSize, kHeightSize, 1};
    d.mips = 1;
    heights_ = gpu_.create_image(d, "terrain heights");
    // Shadow cache: written by the compute pass where the GPU can store r8
    // images; elsewhere it stays cleared (open sky, no terrain shadows).
    shadows_ = gpu_.storage_image_extended();
    d.format = VK_FORMAT_R8_UNORM;
    d.extent = {kHorizonSize, kHorizonSize, 1};
    d.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT |
              (shadows_ ? VkImageUsageFlags{VK_IMAGE_USAGE_STORAGE_BIT} : VkImageUsageFlags{0});
    horizon_ = gpu_.create_image(d, "terrain horizon");
    d.format = VK_FORMAT_R8_UINT;
    d.extent = {kClassSize, kClassSize, 1};
    d.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    classes_ = gpu_.create_image(d, "terrain classes");
    d.format = VK_FORMAT_R8_UNORM;
    gloss_ = gpu_.create_image(d, "terrain gloss");
    if (!load_materials(th)) {
        error_ = "cannot allocate the terrain detail materials";
        gpu_.destroy(staging);
        return;
    }
    if (indices_.buffer == VK_NULL_HANDLE || slot_table_.buffer == VK_NULL_HANDLE ||
        instances_.buffer == VK_NULL_HANDLE || albedo_.image == VK_NULL_HANDLE ||
        sharp_albedo_.image == VK_NULL_HANDLE || heights_.image == VK_NULL_HANDLE ||
        horizon_.image == VK_NULL_HANDLE || classes_.image == VK_NULL_HANDLE ||
        gloss_.image == VK_NULL_HANDLE || staging.buffer == VK_NULL_HANDLE) {
        error_ = "cannot allocate terrain GPU memory";
        gpu_.destroy(staging);
        return;
    }
    std::memcpy(staging.mapped, idx.data(), idx.size() * sizeof(std::uint16_t));
    gpu_.submit_now([&](VkCommandBuffer cmd) {
        VkBufferCopy c{0, 0, idx.size() * sizeof(std::uint16_t)};
        vkCmdCopyBuffer(cmd, staging.buffer, indices_.buffer, 1, &c);
        for (Image* img : {&albedo_, &sharp_albedo_, &heights_, &classes_, &gloss_}) {
            transition(
                cmd, *img, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        }
        transition(cmd, horizon_, VK_IMAGE_LAYOUT_GENERAL, VK_PIPELINE_STAGE_2_CLEAR_BIT,
                   VK_ACCESS_2_TRANSFER_WRITE_BIT);
        const VkClearColorValue zero{};
        const VkImageSubresourceRange all{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, options_.slots};
        vkCmdClearColorImage(cmd, horizon_.image, VK_IMAGE_LAYOUT_GENERAL, &zero, 1, &all);
        transition(cmd, horizon_, VK_IMAGE_LAYOUT_GENERAL,
                   VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                   VK_ACCESS_2_SHADER_SAMPLED_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    });
    gpu_.destroy(staging);
    albedo_.access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
    sharp_albedo_.access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
    heights_.access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
    classes_.access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
    gloss_.access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
    field_south_ = th.south();
    field_north_ = th.north();
    field_west_ = th.west();
    field_east_ = th.east();
    if (!build_shadow_field(th)) {
        error_ = "cannot build the terrain shadow field";
        return;
    }

    build_backdrop(th, root_level);

    free_slots_.reserve(options_.slots);
    for (std::uint32_t s = options_.slots; s > 0; --s) {
        free_slots_.push_back(s - 1);
    }
    for (std::uint32_t w = 0; w < std::max(1U, options_.workers); ++w) {
        workers_.emplace_back([this, w] { worker_main(w); });
    }
    ok_ = true;
    const double mb = static_cast<double>(slot_table_.size + instances_.size + albedo_.bytes +
                                          sharp_albedo_.bytes + heights_.bytes) /
                      1048576.0;
    VIPER_LOG_INFO("render",
                   "terrain: theatre {} ({} root nodes at level {}), {} node slots "
                   "({:.0f} MB), {} loading threads",
                   th.name(), roots_.size(), root_level, options_.slots, mb, workers_.size());
}

// The theatre-wide height field the shadow rays march through: about 40 m
// per texel, the base surface at the level that is as fine, 16-bit over the
// theatre's height range; built on a few threads at startup.
bool TerrainRenderer::build_shadow_field(const terrain::Theatre& th) {
    std::uint32_t w = 1;
    std::uint32_t h = 1;
    std::vector<std::uint16_t> texels(1, 0);
    const double lo = min_height_ - 1.0;
    const double range = std::max(max_height_ - min_height_ + 2.0, 1.0);
    if (shadows_) {
        constexpr double kTexel = 40.0;
        constexpr double kD2R = 3.14159265358979323846 / 180.0;
        const std::uint32_t max_dim = std::min(gpu_.limits().maxImageDimension2D, 8192U);
        const double cl = std::cos(0.5 * (field_south_ + field_north_) * kD2R);
        w = std::clamp(static_cast<std::uint32_t>((field_east_ - field_west_) * kMetresPerDegree *
                                                  cl / kTexel),
                       2U, max_dim);
        h = std::clamp(
            static_cast<std::uint32_t>((field_north_ - field_south_) * kMetresPerDegree / kTexel),
            2U, max_dim);
        texels.assign(static_cast<std::size_t>(w) * h, 0);
        // More get in each other's way: 16 took twice as long.
        const std::uint32_t threads = std::clamp(std::thread::hardware_concurrency(), 1U, 4U);
        std::vector<std::thread> pool;
        pool.reserve(threads);
        // The finest level has 16 times as many posts to read, and gives the same shadows.
        int level = th.sim_level();
        while (!th.height_rects(level - 1).empty() &&
               terrain::span_deg(level - 1) / terrain::kCells * kMetresPerDegree <= kTexel) {
            --level;
        }
        for (std::uint32_t t = 0; t < threads; ++t) {
            pool.emplace_back([&, t] {
                terrain::Theatre own;
                std::string err;
                if (!own.open(options_.theatre, err)) {
                    return;
                }
                own.set_cache_capacity(512);
                const terrain::BaseSurface surface(own);
                std::vector<double> lons(w);
                for (std::uint32_t x = 0; x < w; ++x) {
                    lons[x] = field_west_ + (x + 0.5) * (field_east_ - field_west_) / w;
                }
                std::vector<double> row(w);
                for (std::uint32_t y = h * t / threads; y < h * (t + 1) / threads; ++y) {
                    const double lat[1] = {field_north_ -
                                           (y + 0.5) * (field_north_ - field_south_) / h};
                    surface.grid(lat, lons, level, row);
                    for (std::uint32_t x = 0; x < w; ++x) {
                        const double v = std::isnan(row[x]) ? 0.0 : (row[x] - lo) / range;
                        texels[static_cast<std::size_t>(y) * w + x] = static_cast<std::uint16_t>(
                            std::lround(std::clamp(v, 0.0, 1.0) * 65535.0));
                    }
                }
            });
        }
        for (std::thread& t : pool) {
            t.join();
        }
    }
    field_scale_ = {static_cast<float>(lo), static_cast<float>(range), 0.0F, 0.0F};

    ImageDesc d;
    d.format = VK_FORMAT_R16_UNORM;
    d.extent = {w, h, 1};
    d.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    field_ = gpu_.create_image(d, "terrain shadow field");
    const VkDeviceSize bytes = texels.size() * sizeof(std::uint16_t);
    Buffer staging = gpu_.create_buffer(bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "staging");
    if (field_.image == VK_NULL_HANDLE || staging.buffer == VK_NULL_HANDLE) {
        gpu_.destroy(staging);
        return false;
    }
    std::memcpy(staging.mapped, texels.data(), bytes);
    gpu_.submit_now([&](VkCommandBuffer cmd) {
        transition(cmd, field_, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT,
                   VK_ACCESS_2_TRANSFER_WRITE_BIT);
        VkBufferImageCopy c{};
        c.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        c.imageExtent = {w, h, 1};
        vkCmdCopyBufferToImage(cmd, staging.buffer, field_.image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &c);
        transition(cmd, field_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                   VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    });
    gpu_.destroy(staging);
    if (shadows_) {
        VIPER_LOG_INFO("render", "terrain: shadow field {} x {} ({:.0f} MB)", w, h,
                       static_cast<double>(bytes) / 1048576.0);
    }
    return true;
}

namespace {

// "03L" -> 3 and 1 (L); "21" -> 21 and 0. Number 0 if there is none.
std::pair<int, int> runway_designator(const std::string& s) {
    int number = 0;
    int letter = 0;
    for (const char c : s) {
        if (c >= '0' && c <= '9') {
            number = (number * 10) + (c - '0');
        } else if (c == 'L') {
            letter = 1;
        } else if (c == 'C') {
            letter = 2;
        } else if (c == 'R') {
            letter = 3;
        }
    }
    return {number, letter};
}

// The theatre's runways for the markings (terrain plan PR 8), relative to
// an anchor at their mean threshold position, which it returns.
sim::Vec3 fill_runways(const terrain::Theatre& th, gpu::TerrainDetail& rec) {
    const auto& rws = th.runways();
    const std::size_t n = std::min<std::size_t>(rws.size(), VIPER_TERRAIN_MAX_RUNWAYS);
    if (rws.size() > n) {
        VIPER_LOG_WARN("render", "terrain: markings on the first {} of {} runways only", n,
                       rws.size());
    }
    std::vector<std::array<sim::Vec3, 2>> ends(n);
    sim::Vec3 sum{};
    for (std::size_t i = 0; i < n; ++i) {
        for (int e = 0; e < 2; ++e) {
            const terrain::RunwayInfo& r = rws[i];
            const double h = (r.elev_ft[e] * 0.3048) + th.geoid().undulation(r.lat[e], r.lon[e]);
            ends[i][static_cast<std::size_t>(e)] = ecef(r.lat[e], r.lon[e], h);
            sum = sum + ends[i][static_cast<std::size_t>(e)];
        }
    }
    const sim::Vec3 anchor = n > 0 ? sum * (1.0 / (2.0 * static_cast<double>(n))) : sim::Vec3{};
    rec.runway_info = {static_cast<float>(n), 0.0F, 0.0F, 0.0F};
    for (std::size_t i = 0; i < n; ++i) {
        const terrain::RunwayInfo& r = rws[i];
        const sim::Vec3 a = ends[i][0];
        const sim::Vec3 b = ends[i][1];
        const sim::Vec3 up = geodetic_up(0.5 * (r.lat[0] + r.lat[1]), 0.5 * (r.lon[0] + r.lon[1]));
        sim::Vec3 along = b - a;
        along = along - up * sim::dot(along, up);  // level: the markings are painted flat
        const double length = sim::norm(along);
        along = along * (1.0 / length);
        const sim::Vec3 across = sim::cross(along, up);
        const auto slash = r.ident.find('/');
        const auto [n0, l0] = runway_designator(r.ident.substr(0, slash));
        const auto [n1, l1] = runway_designator(
            slash == std::string::npos ? std::string{} : r.ident.substr(slash + 1));
        gpu::TerrainRunway& g = rec.runways[i];
        g.origin = to_float4(a - anchor, static_cast<float>(length));
        g.along = to_float4(along, static_cast<float>(r.width_ft * 0.3048));
        g.across = to_float4(across, 0.0F);
        g.ident = {static_cast<float>(n0), static_cast<float>(l0), static_cast<float>(n1),
                   static_cast<float>(l1)};
    }
    return anchor;
}

}  // namespace

// The detail material set (TerrainOptions::materials), or 1-layer
// stand-ins and a record that switches the materials off. False only if GPU
// memory runs out.
bool TerrainRenderer::load_materials(const terrain::Theatre& th) {
    TerrainMaterialSet set;
    if (!options_.materials.empty()) {
        std::string err;
        if (!gpu_.texture_bc()) {
            VIPER_LOG_WARN("render",
                           "terrain: no detail materials: the GPU cannot sample BC "
                           "textures");
        } else if (load_terrain_materials(options_.materials, set, err)) {
            materials_ = true;
        } else {
            VIPER_LOG_WARN("render", "terrain: no detail materials: {}: {}",
                           options_.materials.string(), err);
        }
    }
    const auto n = materials_ ? static_cast<std::uint32_t>(set.entries.size()) : 1U;
    ImageDesc d;
    d.extent = materials_ ? VkExtent3D{set.size, set.size, 1} : VkExtent3D{4, 4, 1};
    d.layers = n;
    d.mips = materials_ ? set.mips : 1;
    d.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    d.view_type = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
    d.format = materials_ ? VK_FORMAT_BC7_SRGB_BLOCK : VK_FORMAT_R8G8B8A8_SRGB;
    detail_albedo_ = gpu_.create_image(d, "terrain detail albedo");
    d.format = materials_ ? VK_FORMAT_BC5_UNORM_BLOCK : VK_FORMAT_R8G8B8A8_UNORM;
    detail_normal_ = gpu_.create_image(d, "terrain detail normal");
    detail_ = gpu_.create_buffer(sizeof(gpu::TerrainDetail), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                                 true, "terrain detail");
    const VkDeviceSize tex = materials_ ? set.texture_bytes() : VkDeviceSize{64};  // 4 x 4 RGBA8
    Buffer staging = gpu_.create_buffer(VkDeviceSize{2} * n * tex, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                                        true, "staging");
    if (detail_albedo_.image == VK_NULL_HANDLE || detail_normal_.image == VK_NULL_HANDLE ||
        detail_.buffer == VK_NULL_HANDLE || staging.buffer == VK_NULL_HANDLE) {
        gpu_.destroy(staging);
        return false;
    }

    gpu::TerrainDetail rec{};
    rec.info = {0.0F, 300.0F, 1500.0F, -1.0F};
    for (gpu::vec4& c : rec.classes) {
        c = {-1.0F, -1.0F, -1.0F, -1.0F};
    }
    auto* bytes = static_cast<std::uint8_t*>(staging.mapped);
    if (materials_) {
        rec.info.x = static_cast<float>(n);
        rec.info.w = set.slope_material == TerrainMaterialSet::kNone
                         ? -1.0F
                         : static_cast<float>(set.slope_material);
        for (std::size_t c = 0; c < set.class_material.size(); ++c) {
            const std::uint8_t m = set.class_material[c];
            float* row = &rec.classes[c / 4].x;
            row[c % 4] = m == TerrainMaterialSet::kNone ? -1.0F : static_cast<float>(m);
            if (m != TerrainMaterialSet::kNone) {
                class_gloss_[c] = static_cast<std::uint8_t>(
                    std::lround(std::clamp(set.entries[m].gloss, 0.0F, 1.0F) * 255.0F));
            }
        }
        for (std::uint32_t i = 0; i < n; ++i) {
            const TerrainMaterialSet::Entry& e = set.entries[i];
            rec.materials[i] = {1.0F / e.repeat_m, e.mean_height, e.gloss, 0.0F};
            rec.mean[i] = {e.mean_albedo[0], e.mean_albedo[1], e.mean_albedo[2], 0.0F};
            std::memcpy(bytes + VkDeviceSize{i} * tex, set.albedo(i), tex);
            std::memcpy(bytes + VkDeviceSize{n + i} * tex, set.normal(i), tex);
        }
    } else {
        std::memset(bytes, 128, 2 * tex);
    }
    runway_anchor_ = fill_runways(th, rec);
    std::memcpy(detail_.mapped, &rec, sizeof rec);

    gpu_.submit_now([&](VkCommandBuffer cmd) {
        for (std::uint32_t which = 0; which < 2; ++which) {
            Image& img = which == 0 ? detail_albedo_ : detail_normal_;
            transition(cmd, img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_COPY_BIT,
                       VK_ACCESS_2_TRANSFER_WRITE_BIT);
            std::vector<VkBufferImageCopy> regions;
            for (std::uint32_t i = 0; i < n; ++i) {
                VkDeviceSize at = VkDeviceSize{which * n + i} * tex;
                for (std::uint32_t m = 0; m < img.mips; ++m) {
                    const std::uint32_t sz = std::max(1U, d.extent.width >> m);
                    VkBufferImageCopy r{};
                    r.bufferOffset = at;
                    r.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m, i, 1};
                    r.imageExtent = {sz, sz, 1};
                    regions.push_back(r);
                    const VkDeviceSize blocks = std::max(1U, sz / 4);
                    at += materials_ ? blocks * blocks * 16 : VkDeviceSize{sz} * sz * 4;
                }
            }
            vkCmdCopyBufferToImage(cmd, staging.buffer, img.image,
                                   VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                                   static_cast<std::uint32_t>(regions.size()), regions.data());
            transition(cmd, img, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                       VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                       VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        }
    });
    gpu_.destroy(staging);
    if (materials_) {
        std::string names;
        for (const TerrainMaterialSet::Entry& e : set.entries) {
            names += (names.empty() ? "" : ", ") + e.name;
        }
        VIPER_LOG_INFO(
            "render", "terrain: {} detail materials ({}), {} texels, {:.0f} MB", n, names, set.size,
            static_cast<double>(detail_albedo_.bytes + detail_normal_.bytes) / 1048576.0);
    }
    return true;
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
    gpu_.destroy(indices_);
    gpu_.destroy(slot_table_);
    gpu_.destroy(instances_);
    gpu_.destroy(heights_);
    gpu_.destroy(albedo_);
    gpu_.destroy(sharp_albedo_);
    gpu_.destroy(horizon_);
    gpu_.destroy(classes_);
    gpu_.destroy(gloss_);
    gpu_.destroy(detail_albedo_);
    gpu_.destroy(detail_normal_);
    gpu_.destroy(detail_);
    gpu_.destroy(field_);
    gpu_.destroy(backdrop_vertices_);
    gpu_.destroy(backdrop_indices_);
}

namespace {

// Grid lines along one axis of the backdrop: the root rectangle [lo, hi]
// split into cells of about `inner` degrees, then lines outwards on both
// sides whose spacing grows by `growth` per line up to `coarsest`, until
// `reach` degrees beyond the rectangle.
std::vector<double> backdrop_lines(double lo, double hi, double inner, double coarsest,
                                   double reach, double growth) {
    const int n = std::clamp(static_cast<int>(std::ceil((hi - lo) / inner)), 4, 512);
    std::vector<double> out;
    double step = (hi - lo) / n;
    std::vector<double> below;
    for (double p = lo, s = step; lo - p < reach;) {
        s = std::min(s * growth, coarsest);
        p -= s;
        below.push_back(p);
    }
    out.assign(below.rbegin(), below.rend());
    for (int i = 0; i <= n; ++i) {
        out.push_back(lo + (hi - lo) * i / n);
    }
    for (double p = hi, s = step; p - hi < reach;) {
        s = std::min(s * growth, coarsest);
        p += s;
        out.push_back(p);
    }
    return out;
}

}  // namespace

void TerrainRenderer::build_backdrop(const terrain::Theatre& th, std::uint32_t root_level) {
    if (roots_.empty()) {
        return;
    }
    // The root tiles' rectangle: the terrain draws all of it (the theatre's
    // edge extended beyond the box), the backdrop everything around it.
    std::uint32_t x0 = UINT32_MAX, x1 = 0, y0 = UINT32_MAX, y1 = 0;
    for (const TileKey& k : roots_) {
        x0 = std::min(x0, k.x);
        x1 = std::max(x1, k.x);
        y0 = std::min(y0, k.y);
        y1 = std::max(y1, k.y);
    }
    const double span = span_deg(static_cast<int>(root_level));
    const double west = -180.0 + x0 * span;
    const double east = -180.0 + (x1 + 1) * span;
    const double north = 90.0 - y0 * span;
    const double south = 90.0 - (y1 + 1) * span;

    // Height at the terrain's edge nearest a point, as the nodes extend it.
    const auto edge_height = [&](double lat, double lon) -> std::optional<double> {
        lat = std::clamp(std::clamp(lat, south, north), th.south(), th.north());
        lon = std::clamp(std::clamp(lon, west, east), th.west(), th.east());
        return sample_height(th, root_level, lat, lon);
    };
    // Mean height around the theatre's border: where the backdrop settles.
    double sum = 0.0;
    int count = 0;
    for (int i = 0; i < 256; ++i) {
        const double f = (i + 0.5) / 256.0;
        for (const auto& [lat, lon] :
             {std::pair{th.south(), th.west() + f * (th.east() - th.west())},
              std::pair{th.north(), th.west() + f * (th.east() - th.west())},
              std::pair{th.south() + f * (th.north() - th.south()), th.west()},
              std::pair{th.south() + f * (th.north() - th.south()), th.east()}}) {
            if (const auto h = edge_height(lat, lon)) {
                sum += *h;
                ++count;
            }
        }
    }
    const double base = count > 0 ? sum / count : 0.0;

    // About one root node cell (64 per root tile) along the rectangle, up to
    // 0.5 deg of latitude far out (the chord then sags under 60 m), and 8 deg
    // (about 900 km) beyond: the horizon from 60,000 ft is under 500 km.
    const double lat_c = 0.5 * (south + north);
    const double coslat = std::max(std::cos(lat_c * (3.14159265358979323846 / 180.0)), 0.2);
    // With a backdrop grid the lines grow more slowly and stop at 0.08 deg
    // (about 9 km), so ranges hundreds of km out keep their shape.
    const terrain::BackdropGrid& grid = th.backdrop();
    constexpr double kReachDeg = 8.0;
    const double coarsest = grid.empty() ? 0.5 : 0.08;
    const double growth = grid.empty() ? 1.35 : 1.06;
    const std::vector<double> lats =
        backdrop_lines(south, north, span / 64.0, coarsest, kReachDeg, growth);
    const std::vector<double> lons =
        backdrop_lines(west, east, span / 64.0, coarsest / coslat, kReachDeg / coslat, growth);
    // Edge heights fade into the mean height with this distance (m).
    constexpr double kSettle = 20000.0;

    backdrop_origin_ = ecef(lat_c, 0.5 * (west + east), base);
    const auto nlat = static_cast<std::uint32_t>(lats.size());
    const auto nlon = static_cast<std::uint32_t>(lons.size());
    std::vector<Vertex> verts(static_cast<std::size_t>(nlat) * nlon);
    std::vector<sim::Vec3> pos(verts.size());
    for (std::uint32_t j = 0; j < nlat; ++j) {
        for (std::uint32_t i = 0; i < nlon; ++i) {
            const double lat = std::clamp(lats[j], -89.0, 89.0);
            const double lon = lons[i];
            const double dn = std::max({south - lat, lat - north, 0.0}) * kMetresPerDegree;
            const double de = std::max({west - lon, lon - east, 0.0}) * kMetresPerDegree * coslat;
            double h = 0.0;
            if (grid.empty()) {
                const double w = std::exp(-std::hypot(dn, de) / kSettle);
                h = base + (edge_height(lat, lon).value_or(base) - base) * w;
            } else {
                // The grid's heights, settling to the mean beyond its edge.
                const double gn =
                    std::max({grid.south() - lat, lat - grid.north, 0.0}) * kMetresPerDegree;
                const double ge =
                    std::max({grid.west - lon, lon - grid.east(), 0.0}) * kMetresPerDegree * coslat;
                const double w = std::exp(-std::hypot(gn, ge) / kSettle);
                h = base +
                    (beyond_box(th, lat, lon, edge_height(lat, lon).value_or(base)) - base) * w;
            }
            pos[(static_cast<std::size_t>(j) * nlon) + i] = ecef(lat, lon, h) - backdrop_origin_;
        }
    }
    // Normals from the neighbouring vertices (flat ground: the geodetic up).
    for (std::uint32_t j = 0; j < nlat; ++j) {
        for (std::uint32_t i = 0; i < nlon; ++i) {
            const auto at = [&](std::uint32_t jj, std::uint32_t ii) {
                return pos[(static_cast<std::size_t>(jj) * nlon) + ii];
            };
            const sim::Vec3 de = at(j, std::min(i + 1, nlon - 1)) - at(j, i > 0 ? i - 1 : 0);
            const sim::Vec3 dn = at(std::min(j + 1, nlat - 1), i) - at(j > 0 ? j - 1 : 0, i);
            sim::Vec3 up = geodetic_up(std::clamp(lats[j], -89.0, 89.0), lons[i]);
            const sim::Vec3 c = sim::cross(de, dn);
            if (sim::norm(c) > 0.0 && sim::dot(c, up) > 0.0) {
                up = c * (1.0 / sim::norm(c));
            }
            const sim::Vec3& r = at(j, i);
            Vertex& v = verts[(static_cast<std::size_t>(j) * nlon) + i];
            v = {};
            v.pos[0] = static_cast<float>(r.x);
            v.pos[1] = static_cast<float>(r.y);
            v.pos[2] = static_cast<float>(r.z);
            v.normal[0] = static_cast<std::int8_t>(std::lround(up.x * 127.0));
            v.normal[1] = static_cast<std::int8_t>(std::lround(up.y * 127.0));
            v.normal[2] = static_cast<std::int8_t>(std::lround(up.z * 127.0));
        }
    }
    std::vector<std::uint32_t> idx;
    for (std::uint32_t j = 0; j + 1 < nlat; ++j) {
        for (std::uint32_t i = 0; i + 1 < nlon; ++i) {
            const double clat = 0.5 * (lats[j] + lats[j + 1]);
            const double clon = 0.5 * (lons[i] + lons[i + 1]);
            if (clat > south && clat < north && clon > west && clon < east) {
                continue;  // the terrain's
            }
            const std::uint32_t a = (j * nlon) + i;
            const std::uint32_t b = a + 1;
            const std::uint32_t c = a + nlon;
            const std::uint32_t d = c + 1;
            idx.insert(idx.end(), {a, b, d, a, d, c});
        }
    }
    const VkDeviceSize vbytes = verts.size() * sizeof(Vertex);
    const VkDeviceSize ibytes = idx.size() * sizeof(std::uint32_t);
    backdrop_vertices_ = gpu_.create_buffer(
        vbytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false,
        "backdrop vertices");
    backdrop_indices_ = gpu_.create_buffer(
        ibytes, VK_BUFFER_USAGE_INDEX_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, false,
        "backdrop indices");
    Buffer staging =
        gpu_.create_buffer(vbytes + ibytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "staging");
    if (backdrop_vertices_.buffer == VK_NULL_HANDLE || backdrop_indices_.buffer == VK_NULL_HANDLE ||
        staging.buffer == VK_NULL_HANDLE) {
        gpu_.destroy(staging);
        return;
    }
    std::memcpy(staging.mapped, verts.data(), vbytes);
    std::memcpy(static_cast<std::uint8_t*>(staging.mapped) + vbytes, idx.data(), ibytes);
    gpu_.submit_now([&](VkCommandBuffer cmd) {
        const VkBufferCopy cv{0, 0, vbytes};
        vkCmdCopyBuffer(cmd, staging.buffer, backdrop_vertices_.buffer, 1, &cv);
        const VkBufferCopy ci{vbytes, 0, ibytes};
        vkCmdCopyBuffer(cmd, staging.buffer, backdrop_indices_.buffer, 1, &ci);
    });
    gpu_.destroy(staging);
    backdrop_index_count_ = static_cast<std::uint32_t>(idx.size());
    VIPER_LOG_INFO("render",
                   "terrain: backdrop {} x {} lines, {} triangles, settles to {:.0f} m around "
                   "the theatre",
                   nlat, nlon, backdrop_index_count_ / 3, base);
}

void TerrainRenderer::draw_backdrop(PassContext& ctx, VkPipelineLayout layout,
                                    const sim::Vec3& ref_eye, std::uint32_t material) const {
    if (backdrop_index_count_ == 0) {
        return;
    }
    const VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(ctx.cmd, 0, 1, &backdrop_vertices_.buffer, &zero);
    vkCmdBindIndexBuffer(ctx.cmd, backdrop_indices_.buffer, 0, VK_INDEX_TYPE_UINT32);
    // w: the material (backdrop.frag), where the nodes put their texture layer.
    const float4 push = to_float4(backdrop_origin_ - ref_eye, static_cast<float>(material));
    vkCmdPushConstants(ctx.cmd, layout, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
    vkCmdDrawIndexed(ctx.cmd, backdrop_index_count_, 1, 0, 0, 0);
    ++ctx.draws;
    ctx.triangles += backdrop_index_count_ / 3;
}

float4 TerrainRenderer::albedo_ref(const TileKey& k) const {
    // The nearest resident node at or above k with an albedo layer of its
    // own. Ancestors of a drawn node are resident (a parent stays resident
    // while its children are drawn).
    for (std::uint32_t d = 0; d <= k.z - root_level_ && d < 32; ++d) {
        const TileKey a{k.z - d, k.x >> d, k.y >> d};
        const auto it = nodes_.find(a);
        if (it == nodes_.end() || it->second.state != State::Resident) {
            break;
        }
        if (it->second.own_albedo) {
            const double scale = 1.0 / static_cast<double>(1U << d);
            const auto off = [&](std::uint32_t c, std::uint32_t ac) {
                return static_cast<float>(static_cast<double>(c - (ac << d)) * scale);
            };
            const auto slot = static_cast<float>(it->second.slot);
            return {it->second.sharp ? -1.0F - slot : slot, static_cast<float>(scale),
                    off(k.x, a.x), off(k.y, a.y)};
        }
    }
    const auto it = nodes_.find(k);
    return {static_cast<float>(it != nodes_.end() ? it->second.slot : 0U), 1.0F, 0.0F, 0.0F};
}

bool TerrainRenderer::can_split(const TileKey& k, bool detail) const {
    const std::uint32_t c = k.z + 1;
    if (c > kMaxLevel) {
        return false;
    }
    if (detail) {
        return true;
    }
    for (const TileRect& r : image_rects_) {
        if (r.z >= c && intersects(r, k)) {
            return true;
        }
    }
    for (const TileRect& r : height_rects_) {
        if (r.z + kDepthBelowData >= c && intersects(r, k)) {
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
    double nearest_view = 1e30;
    for (const CullView& v : views) {
        const sim::Vec3 rel = c - v.eye;
        nearest_view = std::min(nearest_view, std::max(sim::norm(rel) - r, 0.0));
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
    // Distance rings (terrain_lod.hpp), measured from the one LOD eye that
    // every view shares, so both eyes of a headset see the same mesh.
    const double dist = std::max(sim::norm(c - lod_eye_) - r, 0.0);
    const double priority = static_cast<double>(k.z) * 1e7 + std::min(dist, nearest_view);
    if (resident && dist < ranges_.split_distance(k.z) && can_split(k, it->second.detail)) {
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
        const sim::Vec3 to = it->second.center - lod_eye_;
        draw_list_.emplace_back(sim::dot(to, to), k);
        stats_.deepest_level = std::max(stats_.deepest_level, k.z);
    } else if (it == nodes_.end()) {
        request(k, priority);
    }
}

void TerrainRenderer::update(std::span<const CullView> views, const sim::Vec3& lod_eye,
                             double pixels_per_tangent, std::uint32_t frame) {
    VIPER_PROFILE_ZONE("terrain.update");
    if (!ok_) {
        return;
    }
    ++frame_;
    lod_eye_ = lod_eye;
    ranges_ = terrain_lod::Ranges::from_view(pixels_per_tangent, options_.lod_pixels, root_level_);
    stats_.lod_pixels = options_.lod_pixels;
    stats_.range_cells = ranges_.cells;
    stats_.mesh = mesh_;
    stats_.mesh_pixels = mesh_pixels_;
    skirt_per_metre_ =
        mesh_ != TerrainMesh::Fixed
            ? static_cast<float>(terrain_lod::skirt_per_metre(mesh_pixels_, pixels_per_tangent))
            : 0.0F;
    draw_list_.clear();
    wanted_.clear();
    stats_.deepest_level = 0;
    for (const TileKey& root : roots_) {
        select(root, views, 0);
    }
    // Near to far: the depth test rejects what nearer nodes hide, and the
    // shadow caches below are refreshed in the same order.
    std::sort(draw_list_.begin(), draw_list_.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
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

    // The mesh density of every drawn node: the coarsest grid whose error
    // stays under mesh_pixels_ at the node's nearest point.
    const double eye_height = sim::geo::to_geodetic(lod_eye_).height.si();
    const std::size_t finest =
        mesh_ == TerrainMesh::Fine ? terrain_lod::kDensityCount - 1 : terrain_lod::kFixedDensity;
    densities_.clear();
    density_count_ = {};
    for (const auto& [distance2, k] : draw_list_) {
        std::size_t density = terrain_lod::kFixedDensity;
        if (mesh_ != TerrainMesh::Fixed) {
            const Node& node = nodes_.at(k);
            const double to_center = std::sqrt(distance2);
            terrain_lod::GridErrors errors = node.errors.own;
            // Where it morphs, the parent's heights count too.
            if (k.z > root_level_ && to_center + node.radius > ranges_.morph_start(k.z)) {
                const auto p = nodes_.find({k.z - 1, k.x / 2, k.y / 2});
                if (p != nodes_.end() && p->second.state == State::Resident) {
                    errors = terrain_lod::worst(
                        errors, p->second.errors.quadrant[(k.x & 1U) + 2 * (k.y & 1U)]);
                }
            }
            const double nearest =
                terrain_lod::nearest_distance(to_center, node.radius, eye_height, node.top);
            density = terrain_lod::choose_density(
                errors, terrain_lod::allowed_error(mesh_pixels_, nearest, pixels_per_tangent),
                finest);
        }
        densities_.push_back(static_cast<std::uint8_t>(density));
    }
    if (mesh_ == TerrainMesh::Fine) {
        terrain_lod::apply_budget(densities_);  // near to far, as draw_list_
    }
    for (const std::uint8_t density : densities_) {
        ++density_count_[density];
    }

    // This frame's instance list, relative to the LOD eye (the terrain
    // origin): one entry per drawn node with its morph band and parent,
    // grouped by density, the finest first, each group near to far.
    instance_base_ = (frame % kFramesInFlight) * options_.slots;
    auto* inst = static_cast<gpu::TerrainInstance*>(instances_.mapped) + instance_base_;
    std::uint32_t n = 0;
    stats_.triangles = 0;
    for (std::size_t density = terrain_lod::kDensityCount; density-- > 0;) {
        stats_.drawn_by_density[density] = density_count_[density];
        stats_.triangles +=
            std::uint64_t{terrain_lod::triangles(density)} * density_count_[density];
        for (std::size_t at = 0; at < draw_list_.size(); ++at) {
            if (densities_[at] != density) {
                continue;
            }
            const TileKey& k = draw_list_[at].second;
            const Node& node = nodes_.at(k);
            gpu::TerrainInstance& e = inst[n++];
            e.origin = to_float4(node.origin - lod_eye_, static_cast<float>(node.slot));
            std::uint32_t parent_slot = node.slot;
            if (k.z > root_level_) {
                const auto p = nodes_.find({k.z - 1, k.x / 2, k.y / 2});
                if (p != nodes_.end() && p->second.state == State::Resident) {
                    parent_slot = p->second.slot;
                }
            }
            const bool morphs = k.z > root_level_ && parent_slot != node.slot;
            const double start = ranges_.morph_start(k.z);
            const double end = ranges_.morph_end(k.z);
            e.morph = {morphs ? static_cast<float>(start) : 0.0F,
                       morphs ? static_cast<float>(1.0 / (end - start)) : 0.0F,
                       static_cast<float>(parent_slot),
                       static_cast<float>((k.x & 1U) + 2 * (k.y & 1U))};
            e.albedo = albedo_ref(k);
            e.parent_albedo = morphs ? albedo_ref({k.z - 1, k.x / 2, k.y / 2}) : e.albedo;
        }
    }
    stats_.drawn = n;
    stats_.resident = options_.slots - static_cast<std::uint32_t>(free_slots_.size());

    // Shadow caches made for an older sun azimuth, and those of nodes that
    // had to wait. Nodes that arrive this frame are added by prepare_upload().
    // Never-cached nodes (sun_version 0) go first: a stale cache is wrong by
    // half a degree of azimuth, but a new node drawn with another node's
    // shadows (or none) is wrong outright. Both passes are near to far.
    jobs_.clear();
    shadows_deferred_ = false;
    if (shadows_) {
        for (int pass = 0; pass < 2 && jobs_.size() < kMaxShadowJobs; ++pass) {
            for (const auto& [distance2, k] : draw_list_) {
                if (jobs_.size() >= kMaxShadowJobs) {
                    shadows_deferred_ = true;
                    break;
                }
                Node& node = nodes_.at(k);
                if (pass == 0 ? node.sun_version != 0
                              : node.sun_version == 0 || node.sun_version == sun_version_) {
                    continue;
                }
                node.sun_version = sun_version_;
                jobs_.push_back(shadow_job(k, node.slot));
                ++stats_.shadow_updates_total;
            }
        }
    }
    stats_.shadow_updates = static_cast<std::uint32_t>(jobs_.size());
}

void TerrainRenderer::set_sun(const sim::Vec3& sun_ecef) {
    sun_ecef_ = sun_ecef;
    // The sun's compass direction at the middle of the theatre.
    constexpr double kD2R = 3.14159265358979323846 / 180.0;
    const double lat = 0.5 * (field_south_ + field_north_) * kD2R;
    const double lon = 0.5 * (field_west_ + field_east_) * kD2R;
    const sim::Vec3 east{-std::sin(lon), std::cos(lon), 0.0};
    const sim::Vec3 north{-std::sin(lat) * std::cos(lon), -std::sin(lat) * std::sin(lon),
                          std::cos(lat)};
    const double e = sim::dot(sun_ecef, east);
    const double n = sim::dot(sun_ecef, north);
    const double h = std::hypot(e, n);
    if (!(h > 1e-6)) {
        return;  // sun overhead: keep the last azimuth
    }
    // Refresh the caches once the azimuth has drifted half a degree (about
    // two minutes of sun motion): shadows creep, they do not jump. The
    // first sun only sets the reference (no node has a cache yet).
    if (!sun_known_ || (e * sun_east_ + n * sun_north_) / h < std::cos(0.5 * kD2R)) {
        sun_east_ = e / h;
        sun_north_ = n / h;
        sun_version_ += sun_known_ ? 1 : 0;
        sun_known_ = true;
    }
}

TerrainRenderer::ShadowJob TerrainRenderer::shadow_job(const TileKey& k, std::uint32_t slot) const {
    constexpr double kD2R = 3.14159265358979323846 / 180.0;
    const double span = span_deg(static_cast<int>(k.z));
    const double west = -180.0 + k.x * span;
    const double north = 90.0 - k.y * span;
    const double fw = field_east_ - field_west_;
    const double fh = field_north_ - field_south_;
    const double cl = std::cos((north - 0.5 * span) * kD2R);
    const double node_x = span * kMetresPerDegree * cl;  // metres across the node
    const double node_y = span * kMetresPerDegree;
    const double field_x = fw * kMetresPerDegree * cl;
    const double field_y = fh * kMetresPerDegree;
    ShadowJob j;
    j.slot = slot;
    j.rect = {static_cast<float>((west - field_west_) / fw),
              static_cast<float>((field_north_ - north) / fh), static_cast<float>(span / fw),
              static_cast<float>(span / fh)};
    // v and the field's rows run south.
    j.step = {static_cast<float>(sun_east_ / node_x), static_cast<float>(-sun_north_ / node_y),
              static_cast<float>(sun_east_ / field_x), static_cast<float>(-sun_north_ / field_y)};
    return j;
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

bool TerrainRenderer::prepare_upload(Buffer& staging, std::uint64_t max_bytes, double max_ms) {
    VIPER_PROFILE_ZONE("terrain.upload");
    const std::uint64_t started = platform::monotonic_ns();
    stats_.uploaded_this_frame = 0;
    copies_.clear();
    staging_ = &staging;
    if (!ok_) {
        return false;
    }
    VkDeviceSize offset = 0;
    std::vector<std::unique_ptr<NodeData>> ready;
    {
        std::lock_guard lock{mutex_};
        const std::size_t n = std::min<std::size_t>(done_.size(), options_.uploads_per_frame);
        std::move(done_.begin(), done_.begin() + static_cast<std::ptrdiff_t>(n),
                  std::back_inserter(ready));
        done_.erase(done_.begin(), done_.begin() + static_cast<std::ptrdiff_t>(n));
    }
    std::vector<std::unique_ptr<NodeData>> later;
    for (std::size_t i = 0; i < ready.size(); ++i) {
        // The clock is read every fourth node, after the first few: each frame
        // stages something.
        constexpr std::size_t kNodesPerClockRead = 4;
        if (i > 0 && i % kNodesPerClockRead == 0 &&
            static_cast<double>(platform::monotonic_ns() - started) * 1e-6 >= max_ms) {
            std::move(ready.begin() + static_cast<std::ptrdiff_t>(i), ready.end(),
                      std::back_inserter(later));
            break;
        }
        auto& d = ready[i];
        auto it = nodes_.find(d->key);
        if (it == nodes_.end() || !d->ok) {
            if (it != nodes_.end()) {
                nodes_.erase(it);
            }
            continue;
        }
        const VkDeviceSize texel_bytes = d->own_albedo ? (bc7_ ? kBc7Bytes : kTexelBytes) : 0;
        const VkDeviceSize need = sizeof(gpu::TerrainSlot) + kHeightBytes + texel_bytes +
                                  2 * kClassBytes + d->sharp.size() + 96;
        if (offset + need > std::min<VkDeviceSize>(staging.size, max_bytes)) {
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
        auto* base = static_cast<std::uint8_t*>(staging.mapped);
        Copy c{slot, 0, 0, 0, 0, 0, kNoTexels};
        const auto put = [&](const void* src, VkDeviceSize bytes) {
            offset = (offset + 15) & ~VkDeviceSize{15};
            std::memcpy(base + offset, src, bytes);
            const VkDeviceSize at = offset;
            offset += bytes;
            return at;
        };
        c.slot_data = put(&d->slot, sizeof(gpu::TerrainSlot));
        c.heights = put(d->heights.data(), kHeightBytes);
        c.texels = texel_bytes > 0 ? put(d->texels.data(), texel_bytes) : kNoTexels;
        c.classes = put(d->classes.data(), kClassBytes);
        std::transform(d->classes.begin(), d->classes.end(), d->classes.begin(),
                       [&](std::uint8_t of) { return class_gloss_[of]; });
        c.gloss = put(d->classes.data(), kClassBytes);
        if (!d->sharp.empty()) {
            c.sharp = put(d->sharp.data(), d->sharp.size());
        }
        copies_.push_back(c);
        Node& n = it->second;
        n.state = State::Resident;
        n.slot = slot;
        n.origin = d->origin;
        n.center = d->center;
        n.radius = d->radius;
        n.errors = d->errors;
        n.top = d->top;
        n.detail = d->detail;
        n.own_albedo = d->own_albedo;
        n.sharp = !d->sharp.empty();
        n.last_used = frame_;
        if (shadows_ && jobs_.size() < kMaxShadowJobs) {
            n.sun_version = sun_version_;
            jobs_.push_back(shadow_job(d->key, slot));
            stats_.shadow_updates = static_cast<std::uint32_t>(jobs_.size());
            ++stats_.shadow_updates_total;
        } else if (shadows_) {
            shadows_deferred_ = true;  // update()'s stale pass picks it up
        }
        std::lock_guard lock{mutex_};
        ++loads_;
        load_ms_sum_ += d->build_ms;
    }
    if (!later.empty()) {
        // Back to the front: they stay ahead of what finished since.
        std::lock_guard lock{mutex_};
        done_.insert(done_.begin(), std::make_move_iterator(later.begin()),
                     std::make_move_iterator(later.end()));
    }
    stats_.uploaded_this_frame = static_cast<std::uint32_t>(copies_.size());
    return !copies_.empty();
}

void TerrainRenderer::record_upload(VkCommandBuffer cmd) {
    if (copies_.empty() || staging_ == nullptr) {
        return;
    }
    const Buffer& staging = *staging_;
    std::vector<VkImageMemoryBarrier2> to_dst;
    std::vector<VkImageMemoryBarrier2> to_read;
    for (const Copy& c : copies_) {
        for (const Image* img : {&albedo_, &heights_, &classes_, &gloss_, &sharp_albedo_}) {
            if (img == &sharp_albedo_ && c.sharp == kNoTexels) {
                continue;
            }
            VkImageMemoryBarrier2 b{};
            b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
            b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b.image = img->image;
            b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, img->mips, c.slot, 1};
            b.srcStageMask = VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT |
                             VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                             VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
            b.srcAccessMask = VK_ACCESS_2_NONE;
            b.dstStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
            b.dstAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
            b.oldLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            b.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            to_dst.push_back(b);
            b.srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
            b.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT;
            b.dstStageMask = VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT |
                             VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT |
                             VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
            b.dstAccessMask = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
            b.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            b.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            to_read.push_back(b);
        }
    }
    VkDependencyInfo dep{};
    dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
    dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(to_dst.size());
    dep.pImageMemoryBarriers = to_dst.data();
    vkCmdPipelineBarrier2(cmd, &dep);

    for (const Copy& c : copies_) {
        const VkBufferCopy sc{c.slot_data, VkDeviceSize{c.slot} * sizeof(gpu::TerrainSlot),
                              sizeof(gpu::TerrainSlot)};
        vkCmdCopyBuffer(cmd, staging.buffer, slot_table_.buffer, 1, &sc);
        VkBufferImageCopy hc{};
        hc.bufferOffset = c.heights;
        hc.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, c.slot, 1};
        hc.imageExtent = {kHeightSize, kHeightSize, 1};
        vkCmdCopyBufferToImage(cmd, staging.buffer, heights_.image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &hc);
        VkBufferImageCopy cc{};
        cc.bufferOffset = c.classes;
        cc.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, c.slot, 1};
        cc.imageExtent = {kClassSize, kClassSize, 1};
        vkCmdCopyBufferToImage(cmd, staging.buffer, classes_.image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &cc);
        cc.bufferOffset = c.gloss;
        vkCmdCopyBufferToImage(cmd, staging.buffer, gloss_.image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &cc);
        if (c.texels == kNoTexels) {
            continue;  // draws an ancestor's albedo
        }
        std::array<VkBufferImageCopy, kTexMips> regions{};
        VkDeviceSize at = c.texels;
        for (std::uint32_t m = 0; m < kTexMips; ++m) {
            const std::uint32_t s = kTexSize >> m;
            regions[m].bufferOffset = at;
            regions[m].imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m, c.slot, 1};
            regions[m].imageExtent = {s, s, 1};
            const VkDeviceSize blocks = std::max(1U, s / 4);
            at += bc7_ ? blocks * blocks * 16 : VkDeviceSize{s} * s * 4;
        }
        vkCmdCopyBufferToImage(cmd, staging.buffer, albedo_.image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, kTexMips, regions.data());
        if (c.sharp == kNoTexels) {
            continue;
        }
        // The children's imagery, then the node's own as the smaller mips.
        std::array<VkBufferImageCopy, kTexMips + 1> sharp{};
        sharp[0].bufferOffset = c.sharp;
        sharp[0].imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, c.slot, 1};
        sharp[0].imageExtent = {kSharpSize, kSharpSize, 1};
        for (std::uint32_t m = 0; m < kTexMips; ++m) {
            sharp[m + 1] = regions[m];
            sharp[m + 1].imageSubresource.mipLevel = m + 1;
        }
        vkCmdCopyBufferToImage(cmd, staging.buffer, sharp_albedo_.image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, kTexMips + 1, sharp.data());
    }

    dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(to_read.size());
    dep.pImageMemoryBarriers = to_read.data();
    vkCmdPipelineBarrier2(cmd, &dep);
    copies_.clear();
}

void TerrainRenderer::draw(PassContext& ctx, VkPipelineLayout layout,
                           const sim::Vec3& ref_eye) const {
    if (!ok_ || draw_list_.empty()) {
        return;
    }
    vkCmdBindIndexBuffer(ctx.cmd, indices_.buffer, 0, VK_INDEX_TYPE_UINT16);
    std::uint32_t first_instance = instance_base_;
    for (std::size_t d = terrain_lod::kDensityCount; d-- > 0;) {
        const std::uint32_t n = density_count_[d];
        if (n == 0) {
            continue;
        }
        // The ordinary grid morphs by sliding the odd posts onto the parent's, which
        // over rough ground has the same grid: the two then match exactly. A parent
        // with the finer grid matches a child that keeps its posts.
        const bool slides = d == terrain_lod::kFixedDensity && mesh_ != TerrainMesh::Fine;
        const auto slide =
            static_cast<float>(slides ? terrain_lod::kMeshGrid / terrain_lod::kDensities[d] : 0);
        const std::array<float4, 2> push{to_float4(lod_eye_ - ref_eye, skirt_per_metre_),
                                         to_float4(runway_anchor_ - lod_eye_, slide)};
        vkCmdPushConstants(ctx.cmd, layout, VK_SHADER_STAGE_ALL, 0, sizeof(push), push.data());
        vkCmdDrawIndexed(ctx.cmd, index_ranges_[d].count, n, index_ranges_[d].first, 0,
                         first_instance);
        first_instance += n;
        ++ctx.draws;
        ctx.triangles += std::uint64_t{terrain_lod::triangles(d)} * n;
    }
}

std::string_view terrain_mesh_name(TerrainMesh m) noexcept {
    switch (m) {
        case TerrainMesh::Fixed: return "fixed";
        case TerrainMesh::Adaptive: return "adaptive";
        case TerrainMesh::Fine: return "fine";
    }
    return "adaptive";
}

std::optional<TerrainMesh> parse_terrain_mesh(std::string_view name) noexcept {
    for (const TerrainMesh m : {TerrainMesh::Fixed, TerrainMesh::Adaptive, TerrainMesh::Fine}) {
        if (name == terrain_mesh_name(m)) {
            return m;
        }
    }
    return std::nullopt;
}

std::string mesh_summary(const TerrainStats& s) {
    std::string out = "nodes per grid";
    for (std::size_t d = 0; d < terrain_lod::kDensityCount; ++d) {
        out += std::format(" {}: {}", terrain_lod::kDensities[d], s.drawn_by_density[d]);
    }
    return out + std::format(", {} k tris", s.triangles / 1000);
}

bool TerrainRenderer::idle() const {
    std::lock_guard lock{mutex_};
    return !shadows_deferred_ && queue_.empty() && in_flight_ == 0 && done_.empty();
}

}  // namespace viper::render
