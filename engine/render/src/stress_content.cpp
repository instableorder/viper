#include <viper/core/dmath.hpp>
#include <viper/render/stress_content.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <optional>

namespace viper::render::stress {

namespace {

constexpr double dbl(float v) noexcept {
    return static_cast<double>(v);
}

struct P2 {
    double x = 0.0;
    double y = 0.0;
};

double cross2(const P2& o, const P2& a, const P2& b) {
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

double signed_area2(std::span<const P2> p) {
    double a = 0.0;
    for (std::size_t i = 0; i < p.size(); ++i) {
        const P2& u = p[i];
        const P2& v = p[(i + 1) % p.size()];
        a += u.x * v.y - v.x * u.y;
    }
    return a;
}

// Segments ab and cd share a point (touching counts).
bool segments_meet(const P2& a, const P2& b, const P2& c, const P2& d) {
    const double d1 = cross2(a, b, c);
    const double d2 = cross2(a, b, d);
    const double d3 = cross2(c, d, a);
    const double d4 = cross2(c, d, b);
    if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) {
        return true;
    }
    const auto on = [](const P2& p, const P2& q, const P2& r, double cr) {
        return cr == 0.0 && std::min(p.x, q.x) <= r.x && r.x <= std::max(p.x, q.x) &&
               std::min(p.y, q.y) <= r.y && r.y <= std::max(p.y, q.y);
    };
    return on(a, b, c, d1) || on(a, b, d, d2) || on(c, d, a, d3) || on(c, d, b, d4);
}

bool is_simple(std::span<const P2> p) {
    const std::size_t n = p.size();
    for (std::size_t i = 0; i < n; ++i) {
        for (std::size_t j = i + 1; j < n; ++j) {
            const bool adjacent = j == i + 1 || (i == 0 && j == n - 1);
            if (adjacent) {
                continue;
            }
            if (segments_meet(p[i], p[(i + 1) % n], p[j], p[(j + 1) % n])) {
                return false;
            }
        }
    }
    return true;
}

// Counter-clockwise simple polygon into triangles (indices into p), by ear
// clipping. False if no ear is left to clip before the polygon is done.
bool triangulate(std::span<const P2> p, std::vector<std::uint32_t>& out) {
    std::vector<std::uint32_t> idx(p.size());
    std::iota(idx.begin(), idx.end(), 0U);
    while (idx.size() > 3) {
        bool clipped = false;
        const std::size_t n = idx.size();
        for (std::size_t i = 0; i < n && !clipped; ++i) {
            const std::uint32_t ip = idx[(i + n - 1) % n];
            const std::uint32_t ic = idx[i];
            const std::uint32_t in = idx[(i + 1) % n];
            const P2& a = p[ip];
            const P2& b = p[ic];
            const P2& c = p[in];
            const double cr = cross2(a, b, c);
            const double scale =
                std::hypot(b.x - a.x, b.y - a.y) * std::hypot(c.x - b.x, c.y - b.y);
            if (std::abs(cr) <= 1e-9 * scale) {
                idx.erase(idx.begin() + static_cast<std::ptrdiff_t>(i));  // collinear: no area
                clipped = true;
                break;
            }
            if (cr < 0.0) {
                continue;  // reflex
            }
            bool ear = true;
            for (const std::uint32_t j : idx) {
                if (j == ip || j == ic || j == in) {
                    continue;
                }
                const P2& q = p[j];
                if (cross2(a, b, q) >= 0.0 && cross2(b, c, q) >= 0.0 && cross2(c, a, q) >= 0.0) {
                    ear = false;
                    break;
                }
            }
            if (ear) {
                out.insert(out.end(), {ip, ic, in});
                idx.erase(idx.begin() + static_cast<std::ptrdiff_t>(i));
                clipped = true;
            }
        }
        if (!clipped) {
            return false;
        }
    }
    if (idx.size() == 3 && cross2(p[idx[0]], p[idx[1]], p[idx[2]]) > 0.0) {
        out.insert(out.end(), {idx[0], idx[1], idx[2]});
    }
    return true;
}

// The latest vertex at `p` that `accept` takes.
template <typename Accept>
std::optional<std::uint32_t> find_vertex(const MeshData& m, const float3& p, Accept accept) {
    for (std::size_t i = m.vertices.size(); i-- > 0;) {
        const Vertex& v = m.vertices[i];
        if (v.position.x == p.x && v.position.y == p.y && v.position.z == p.z && accept(v)) {
            return static_cast<std::uint32_t>(i);
        }
    }
    return std::nullopt;
}

std::uint32_t add_vertex(MeshData& m, const Vertex& v) {
    m.vertices.push_back(v);
    return static_cast<std::uint32_t>(m.vertices.size() - 1);
}

// A triangle with the face normal from its winding, sharing the mesh's vertices. It
// starts at a corner that carries its normal or can take it, else at a new vertex.
void add_triangle(MeshData& m, float3 a, float3 b, float3 c) {
    constexpr float kSameFace = 1.0F - 1e-6F;  // cosine: under 0.1 degrees apart
    const float3 n = normalize(cross(b - a, c - a));
    const std::array<float3, 3> corners{a, b, c};
    const auto same_face = [&n](const Vertex& v) { return dot(v.normal, n) > kSameFace; };
    const auto faceless = [](const Vertex& v) { return dot(v.normal, v.normal) == 0.0F; };

    std::size_t start = 0;
    std::optional<std::uint32_t> first;
    for (std::size_t k = 0; k < 3 && !first; ++k) {
        start = k;
        first = find_vertex(m, corners[k], same_face);
    }
    for (std::size_t k = 0; k < 3 && !first; ++k) {
        start = k;
        first = find_vertex(m, corners[k], faceless);
        if (first) {
            m.vertices[*first].normal = n;
        }
    }
    if (!first) {
        start = 0;
        first = add_vertex(m, {corners[0], n});
    }
    m.indices.push_back(*first);
    for (std::size_t k = 1; k < 3; ++k) {
        const float3& p = corners[(start + k) % 3];
        const auto shared = find_vertex(m, p, [](const Vertex&) { return true; });
        m.indices.push_back(shared ? *shared : add_vertex(m, {p, {}}));
    }
}

// Rotation about up (z) by yaw.
float3 yaw_rotate(float3 v, float c, float s) {
    return {c * v.x - s * v.y, s * v.x + c * v.y, v.z};
}

}  // namespace

Sphere bounding_sphere(const MeshData& mesh) {
    if (mesh.vertices.empty()) {
        return {};
    }
    float3 lo = mesh.vertices[0].position;
    float3 hi = lo;
    for (const Vertex& v : mesh.vertices) {
        lo = {std::min(lo.x, v.position.x), std::min(lo.y, v.position.y),
              std::min(lo.z, v.position.z)};
        hi = {std::max(hi.x, v.position.x), std::max(hi.y, v.position.y),
              std::max(hi.z, v.position.z)};
    }
    Sphere s;
    s.centre = (lo + hi) * 0.5F;
    for (const Vertex& v : mesh.vertices) {
        const float3 d = v.position - s.centre;
        s.radius = std::max(s.radius, std::sqrt(dot(d, d)));
    }
    return s;
}

MeshData extrude_footprint(std::span<const float2> ring, float z_bottom, float z_top) {
    std::vector<P2> p;
    p.reserve(ring.size());
    for (const float2& r : ring) {
        const P2 q{dbl(r.x), dbl(r.y)};
        if (p.empty() || std::hypot(q.x - p.back().x, q.y - p.back().y) > 1e-3) {
            p.push_back(q);
        }
    }
    while (p.size() > 1 && std::hypot(p.front().x - p.back().x, p.front().y - p.back().y) <= 1e-3) {
        p.pop_back();  // a ring that repeats its first point
    }
    if (p.size() < 3) {
        return {};
    }
    const double area2 = signed_area2(p);
    if (std::abs(area2) < 1e-3 || !is_simple(p)) {
        return {};
    }
    if (area2 < 0.0) {
        std::reverse(p.begin(), p.end());
    }
    std::vector<std::uint32_t> roof;
    if (!triangulate(p, roof) || roof.empty()) {
        return {};
    }
    MeshData m;
    const auto at = [&](std::size_t i, float z) {
        return float3{static_cast<float>(p[i].x), static_cast<float>(p[i].y), z};
    };
    for (std::size_t i = 0; i < p.size(); ++i) {
        const std::size_t j = (i + 1) % p.size();
        add_triangle(m, at(i, z_bottom), at(j, z_bottom), at(j, z_top));
        add_triangle(m, at(i, z_bottom), at(j, z_top), at(i, z_top));
    }
    for (std::size_t t = 0; t + 2 < roof.size(); t += 3) {
        add_triangle(m, at(roof[t], z_top), at(roof[t + 1], z_top), at(roof[t + 2], z_top));
    }
    return m;
}

MeshData ribbon_strip(std::span<const float3> centreline, float width) {
    std::vector<float3> p;
    for (const float3& q : centreline) {
        if (p.empty() || std::hypot(q.x - p.back().x, q.y - p.back().y) > 1e-3F) {
            p.push_back(q);
        }
    }
    if (p.size() < 2) {
        return {};
    }
    const auto left_of = [](float3 a, float3 b) {
        const float dx = b.x - a.x;
        const float dy = b.y - a.y;
        const float len = std::hypot(dx, dy);
        return float2{-dy / len, dx / len};
    };
    std::vector<float3> left(p.size());
    std::vector<float3> right(p.size());
    const float half = 0.5F * width;
    for (std::size_t i = 0; i < p.size(); ++i) {
        const float2 a = i > 0 ? left_of(p[i - 1], p[i]) : left_of(p[0], p[1]);
        const float2 b = i + 1 < p.size() ? left_of(p[i], p[i + 1]) : a;
        float2 m{a.x + b.x, a.y + b.y};
        const float len = std::hypot(m.x, m.y);
        m = len > 1e-6F ? float2{m.x / len, m.y / len} : a;
        // Mitre: longer where the line turns, within a limit.
        const float k = 1.0F / std::max(m.x * b.x + m.y * b.y, 0.5F);
        const float3 off{m.x * half * k, m.y * half * k, 0.0F};
        left[i] = p[i] + off;
        right[i] = p[i] - off;
    }
    MeshData m;
    for (std::size_t i = 0; i + 1 < p.size(); ++i) {
        add_triangle(m, right[i], right[i + 1], left[i + 1]);
        add_triangle(m, right[i], left[i + 1], left[i]);
    }
    return m;
}

MeshData tree_crown() {
    constexpr int kSides = 6;
    constexpr float kTopR = 0.32F;
    constexpr float kTopZ = 0.65F;
    constexpr float kLowR = 0.22F;
    constexpr float kLowZ = 0.22F;
    const float3 apex{0.0F, 0.0F, 1.0F};
    const float3 foot{0.0F, 0.0F, 0.0F};
    std::array<float3, kSides> top{};
    std::array<float3, kSides> low{};
    for (int k = 0; k < kSides; ++k) {
        const double a = core::dm::kTwoPi * k / kSides;
        const auto c = static_cast<float>(core::dm::cos(a));
        const auto s = static_cast<float>(core::dm::sin(a));
        top[static_cast<std::size_t>(k)] = {kTopR * c, kTopR * s, kTopZ};
        low[static_cast<std::size_t>(k)] = {kLowR * c, kLowR * s, kLowZ};
    }
    MeshData m;
    for (std::size_t k = 0; k < kSides; ++k) {
        const std::size_t n = (k + 1) % kSides;
        add_triangle(m, apex, top[k], top[n]);
        add_triangle(m, top[k], low[k], low[n]);
        add_triangle(m, top[k], low[n], top[n]);
        add_triangle(m, foot, low[n], low[k]);
    }
    return m;
}

MeshData tree_far_crown() {
    constexpr std::size_t kSides = 3;
    constexpr float kRadius = 0.45F;
    constexpr float kWidestZ = 0.6F;
    const float3 apex{0.0F, 0.0F, 1.0F};
    const float3 foot{0.0F, 0.0F, 0.0F};
    std::array<float3, kSides> ring{};
    for (std::size_t k = 0; k < kSides; ++k) {
        const double a = core::dm::kTwoPi * static_cast<double>(k) / static_cast<double>(kSides);
        ring[k] = {kRadius * static_cast<float>(core::dm::cos(a)),
                   kRadius * static_cast<float>(core::dm::sin(a)), kWidestZ};
    }
    MeshData m;
    for (std::size_t k = 0; k < kSides; ++k) {
        const std::size_t n = (k + 1) % kSides;
        add_triangle(m, apex, ring[k], ring[n]);
        add_triangle(m, foot, ring[n], ring[k]);
    }
    return m;
}

SceneFrame make_frame(const Anchor& anchor) {
    const sim::geo::Geodetic g{sim::degrees(anchor.latitude_deg),
                               sim::degrees(anchor.longitude_deg), sim::metres(anchor.height_m)};
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
    SceneFrame f;
    f.origin_ecef = sim::geo::to_ecef(g);
    f.to_ecef = Mat3d{{ned.east, ned.north, -ned.down}}.transposed();
    return f;
}

sim::Vec3 scene_to_ecef(const SceneFrame& frame, const float3& p) {
    return frame.origin_ecef + frame.to_ecef * sim::Vec3{static_cast<double>(p.x),
                                                         static_cast<double>(p.y),
                                                         static_cast<double>(p.z)};
}

float3 scene_position(const SceneFrame& frame, double latitude_deg, double longitude_deg,
                      double height_m) {
    const sim::Vec3 p = sim::geo::to_ecef(
        {sim::degrees(latitude_deg), sim::degrees(longitude_deg), sim::metres(height_m)});
    return to_float(frame.to_ecef.transposed() * (p - frame.origin_ecef));
}

std::int32_t StressContent::add_mesh(MeshData data, MeshMode mode, std::int32_t far_mesh) {
    Mesh m;
    m.bounds = bounding_sphere(data);
    m.data = std::move(data);
    m.mode = mode;
    m.far_mesh = far_mesh;
    meshes_.push_back(std::move(m));
    return static_cast<std::int32_t>(meshes_.size() - 1);
}

std::int32_t StressContent::add_material(float3 albedo) {
    materials_.push_back(albedo);
    return static_cast<std::int32_t>(materials_.size() - 1);
}

void StressContent::add_instance(std::int32_t mesh, std::int32_t material, float3 position,
                                 float scale, float yaw, float size, std::int32_t sinks,
                                 float height) {
    const Sphere& b = meshes_[static_cast<std::size_t>(mesh)].bounds;
    Instance i;
    i.position = position;
    i.scale = scale;
    i.yaw = yaw;
    i.mesh = mesh;
    i.material = material;
    i.size = size;
    i.sinks = sinks;
    i.height = height;
    i.sphere.centre =
        position + yaw_rotate(b.centre * scale, static_cast<float>(core::dm::cos(dbl(yaw))),
                              static_cast<float>(core::dm::sin(dbl(yaw))));
    i.sphere.radius = b.radius * scale;
    instances_.push_back(i);
}

std::size_t StressContent::instance_count(MeshMode mode) const noexcept {
    return static_cast<std::size_t>(std::count_if(
        instances_.begin(), instances_.end(),
        [&](const Instance& i) { return meshes_[static_cast<std::size_t>(i.mesh)].mode == mode; }));
}

std::size_t StressContent::vertex_count() const noexcept {
    std::size_t n = 0;
    for (const Mesh& m : meshes_) {
        n += m.data.vertices.size();
    }
    return n;
}

std::size_t StressContent::index_count() const noexcept {
    std::size_t n = 0;
    for (const Mesh& m : meshes_) {
        n += m.data.indices.size();
    }
    return n;
}

StressContent build_content(const SceneFile& scene, const HeightFn& ground,
                            const BuildOptions& options, BuildStats& stats) {
    stats = {};
    const Anchor& a = scene.anchor;
    StressContent content{make_frame(a)};
    const SceneFrame& frame = content.frame();
    const auto lat_of = [&](double north) { return a.latitude_deg + north / a.m_per_deg_lat; };
    const auto lon_of = [&](double east) { return a.longitude_deg + east / a.m_per_deg_lon; };

    content.add_material({0.55F, 0.52F, 0.47F});
    content.add_material({0.42F, 0.42F, 0.44F});
    content.add_material({0.62F, 0.55F, 0.45F});
    content.add_material({0.50F, 0.46F, 0.40F});
    content.add_material({0.12F, 0.12F, 0.13F});
    content.add_material({0.10F, 0.18F, 0.28F});
    content.add_material({0.08F, 0.20F, 0.06F});

    for (std::size_t i = 0; i < scene.buildings.size(); ++i) {
        const Building& b = scene.buildings[i];
        MeshData mesh = extrude_footprint(b.ring, -options.foundation_m, b.height_m);
        if (mesh.indices.empty()) {
            ++stats.buildings_skipped_ring;
            continue;
        }
        // The lowest ground under the footprint; the walls reach below it.
        std::optional<double> base = ground(lat_of(dbl(b.north)), lon_of(dbl(b.east)));
        for (const float2& r : b.ring) {
            const std::optional<double> h =
                ground(lat_of(dbl(b.north) + dbl(r.y)), lon_of(dbl(b.east) + dbl(r.x)));
            if (!h) {
                base.reset();
                break;
            }
            base = base ? std::min(*base, *h) : h;
        }
        if (!base) {
            ++stats.buildings_skipped_ground;
            continue;
        }
        const std::int32_t id = content.add_mesh(std::move(mesh), MeshMode::Unique);
        const auto shade = static_cast<std::int32_t>(
            (i * 2654435761ULL >> 13) % static_cast<std::uint64_t>(kBuildingMaterials));
        content.add_instance(
            id, shade, scene_position(frame, lat_of(dbl(b.north)), lon_of(dbl(b.east)), *base),
            1.0F, 0.0F,
            std::max(b.height_m,
                     0.35F * content.meshes()[static_cast<std::size_t>(id)].bounds.radius),
            1, b.height_m);
        ++stats.buildings;
    }

    for (const Ribbon& r : scene.ribbons) {
        const bool road = r.kind == RibbonKind::Road;
        const float lift = road ? options.road_lift_m : options.waterway_lift_m;
        // Resample, then place each point on the ground.
        std::vector<float3> line;
        const auto flush = [&] {
            // Pieces of about ribbon_chunk_points points that share their end
            // points, each a mesh around its own middle.
            for (std::size_t first = 0; first + 1 < line.size();
                 first += std::max<std::size_t>(2, options.ribbon_chunk_points) - 1) {
                const std::size_t last = std::min(first + options.ribbon_chunk_points, line.size());
                const float3 origin = line[first + (last - first) / 2];
                std::vector<float3> local;
                for (std::size_t k = first; k < last; ++k) {
                    local.push_back(line[k] - origin);
                }
                MeshData mesh = ribbon_strip(local, r.width_m);
                if (!mesh.indices.empty()) {
                    const std::int32_t id = content.add_mesh(std::move(mesh), MeshMode::Unique);
                    content.add_instance(id, road ? kRoadMaterial : kWaterwayMaterial, origin, 1.0F,
                                         0.0F, r.width_m);
                    ++stats.ribbon_chunks;
                }
            }
            line.clear();
        };
        const auto place = [&](double east, double north) {
            const std::optional<double> h = ground(lat_of(north), lon_of(east));
            if (!h) {
                flush();  // the ribbon leaves the theatre: end this piece
                return;
            }
            line.push_back(scene_position(frame, lat_of(north), lon_of(east), *h + dbl(lift)));
        };
        for (std::size_t k = 0; k < r.points.size(); ++k) {
            const float2 q = r.points[k];
            if (k > 0) {
                const float2 p = r.points[k - 1];
                const double len =
                    std::hypot(static_cast<double>(q.x - p.x), static_cast<double>(q.y - p.y));
                const auto steps = static_cast<int>(std::ceil(len / dbl(options.ribbon_step_m)));
                for (int s = 1; s < steps; ++s) {
                    const double t = static_cast<double>(s) / steps;
                    place(dbl(p.x) + dbl(q.x - p.x) * t, dbl(p.y) + dbl(q.y - p.y) * t);
                }
            }
            place(dbl(q.x), dbl(q.y));
        }
        flush();
    }

    if (!scene.trees.empty()) {
        const std::int32_t far_crown = content.add_mesh(tree_far_crown(), MeshMode::Instanced);
        const std::int32_t crown = content.add_mesh(tree_crown(), MeshMode::Instanced, far_crown);
        for (const TreeRecord& t : scene.trees) {
            const double lat = lat_of(dbl(t.north));
            const double lon = lon_of(dbl(t.east));
            const std::optional<double> h = ground(lat, lon);
            if (!h) {
                ++stats.trees_skipped_ground;
                continue;
            }
            content.add_instance(crown, kTreeMaterial, scene_position(frame, lat, lon, *h),
                                 t.scale * options.tree_height_m, t.yaw, 0.0F);
            ++stats.trees;
        }
    }
    stats.vertices = content.vertex_count();
    stats.indices = content.index_count();
    return content;
}

}  // namespace viper::render::stress
