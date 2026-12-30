// The stress scene (PR 1): the scene file, the meshes and instances built
// from it, and the cull's CPU reference. No GPU, no OpenStreetMap data: the
// scenes here are generated or written by hand.
#include "test_harness.hpp"

#include <viper/core/binary_io.hpp>
#include <viper/core/dmath.hpp>
#include <viper/core/pcg.hpp>
#include <viper/render/stress_blocks.hpp>
#include <viper/render/stress_content.hpp>
#include <viper/render/stress_cull.hpp>
#include <viper/render/stress_scene.hpp>
#include <viper/render/stress_shadow.hpp>
#include <viper/terrain/surface.hpp>
#include <viper/terrain/theatre.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <optional>
#include <span>

using namespace viper;
using namespace viper::render;
using namespace viper::render::stress;

namespace {

template <typename A, typename B>
bool near(A a, B b, double eps = 1e-4) {
    return std::abs(static_cast<double>(a) - static_cast<double>(b)) <= eps;
}

SceneFile small_scene() {
    SceneFile s = make_test_scene(test_scene_anchor(), 7);
    s.trees.resize(300);
    return s;
}

// Triangle t of a mesh: its vertices, area-weighted normal (length 2 x area).
struct Tri {
    float3 a, b, c, n;
};
Tri triangle(const MeshData& m, std::size_t t) {
    Tri r;
    r.a = m.vertices[m.indices[3 * t]].position;
    r.b = m.vertices[m.indices[3 * t + 1]].position;
    r.c = m.vertices[m.indices[3 * t + 2]].position;
    r.n = cross(r.b - r.a, r.c - r.a);
    return r;
}
float3 centroid(const Tri& t) {
    return (t.a + t.b + t.c) * (1.0F / 3.0F);
}
double area(const Tri& t) {
    return 0.5 * std::sqrt(static_cast<double>(dot(t.n, t.n)));
}

bool first_vertices_carry_the_face_normals(const MeshData& m) {
    bool all = !m.indices.empty();
    for (std::size_t t = 0; t < m.indices.size() / 3; ++t) {
        all =
            all && dot(m.vertices[m.indices[3 * t]].normal, normalize(triangle(m, t).n)) > 0.99999F;
    }
    return all;
}

bool inside_polygon(const std::vector<float2>& ring, float x, float y) {
    bool in = false;
    for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
        if (((ring[i].y > y) != (ring[j].y > y)) &&
            (x < (ring[j].x - ring[i].x) * (y - ring[i].y) / (ring[j].y - ring[i].y) + ring[i].x)) {
            in = !in;
        }
    }
    return in;
}

double polygon_area(const std::vector<float2>& ring) {
    double a = 0.0;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const float2& p = ring[i];
        const float2& q = ring[(i + 1) % ring.size()];
        a += static_cast<double>(p.x) * static_cast<double>(q.y) -
             static_cast<double>(q.x) * static_cast<double>(p.y);
    }
    return std::abs(a) * 0.5;
}

// Walls and roof of an extruded ring: wall normals horizontal and out of the
// polygon, the roof up, roof area the polygon's, wall area perimeter x height.
void check_extrusion(const std::vector<float2>& ring, float zb, float zt) {
    const MeshData m = extrude_footprint(ring, zb, zt);
    CHECK(!m.indices.empty());
    double roof = 0.0;
    double walls = 0.0;
    bool outward = true;
    for (std::size_t t = 0; t < m.indices.size() / 3; ++t) {
        const Tri tri = triangle(m, t);
        const float3 n = normalize(tri.n);
        const Vertex& v = m.vertices[m.indices[3 * t]];
        outward =
            outward && near(n.x, v.normal.x) && near(n.y, v.normal.y) && near(n.z, v.normal.z);
        if (n.z > 0.99F) {
            roof += area(tri);
            outward = outward && near(tri.a.z, zt) && near(tri.b.z, zt) && near(tri.c.z, zt);
        } else {
            walls += area(tri);
            const float3 c = centroid(tri);
            // Stepping out along the normal leaves the footprint; stepping back in enters it.
            outward = outward && std::abs(n.z) < 1e-4F &&
                      !inside_polygon(ring, c.x + 0.05F * n.x, c.y + 0.05F * n.y) &&
                      inside_polygon(ring, c.x - 0.05F * n.x, c.y - 0.05F * n.y);
        }
    }
    double perimeter = 0.0;
    for (std::size_t i = 0; i < ring.size(); ++i) {
        const float2& p = ring[i];
        const float2& q = ring[(i + 1) % ring.size()];
        perimeter += std::hypot(static_cast<double>(q.x - p.x), static_cast<double>(q.y - p.y));
    }
    CHECK(outward);
    CHECK(near(roof, polygon_area(ring), 1e-3));
    CHECK(near(walls, perimeter * static_cast<double>(zt - zb), 1e-2));
}

}  // namespace

// --- the scene file ---------------------------------------------------------------------

VIPER_TEST("stress scene: write then read gives back the same scene, byte for byte again") {
    const SceneFile a = make_test_scene(test_scene_anchor(), 42);
    CHECK(a.buildings.size() == 100 && a.trees.size() == 4000 && a.ribbons.size() == 2);
    const std::vector<std::uint8_t> bytes = write_scene(a);
    SceneFile b;
    std::string error;
    CHECK(read_scene(bytes, b, error));
    CHECK(a.anchor == b.anchor && a.seed == b.seed);
    CHECK(a.buildings == b.buildings && a.ribbons == b.ribbons && a.trees == b.trees);
    CHECK(write_scene(b) == bytes);
    // The generator is seeded: the same seed, the same scene; another seed, another.
    CHECK(write_scene(make_test_scene(test_scene_anchor(), 42)) == bytes);
    CHECK(write_scene(make_test_scene(test_scene_anchor(), 43)) != bytes);
    CHECK(scene_hash(bytes) == scene_hash(write_scene(a)));
}

VIPER_TEST("stress scene: an empty scene round trips") {
    SceneFile a;
    a.anchor = test_scene_anchor();
    SceneFile b;
    std::string error;
    CHECK(read_scene(write_scene(a), b, error));
    CHECK(b.buildings.empty() && b.ribbons.empty() && b.trees.empty());
}

VIPER_TEST("stress scene: damaged files are refused, each with its reason") {
    const std::vector<std::uint8_t> good = write_scene(small_scene());
    SceneFile out;
    std::string error;

    CHECK(!read_scene({}, out, error) && !error.empty());

    std::vector<std::uint8_t> bad = good;
    bad[0] = 'X';
    CHECK(!read_scene(bad, out, error) && error.find("magic") != std::string::npos);

    bad = good;
    bad[good.size() / 2] ^= 0x40;
    CHECK(!read_scene(bad, out, error) && error.find("checksum") != std::string::npos);

    bad.assign(good.begin(), good.end() - 20);
    CHECK(!read_scene(bad, out, error));

    // A version this build does not read, with a checksum that matches.
    bad = good;
    bad[8] = 99;
    const std::uint64_t h = scene_hash(std::span{bad}.first(bad.size() - 8));
    for (int i = 0; i < 8; ++i) {
        bad[bad.size() - 8 + static_cast<std::size_t>(i)] = static_cast<std::uint8_t>(h >> (8 * i));
    }
    CHECK(!read_scene(bad, out, error) && error.find("version") != std::string::npos);

    // Counts that cannot fit the file (checksum fixed up again): refused, not allocated.
    bad = good;
    bad[64] = bad[65] = bad[66] = bad[67] = 0xFF;  // building count
    const std::uint64_t h2 = scene_hash(std::span{bad}.first(bad.size() - 8));
    for (int i = 0; i < 8; ++i) {
        bad[bad.size() - 8 + static_cast<std::size_t>(i)] =
            static_cast<std::uint8_t>(h2 >> (8 * i));
    }
    CHECK(!read_scene(bad, out, error));
}

VIPER_TEST("stress scene: the file the Python tool wrote reads as the tool's test scene") {
    // tests/stress/golden.vscene is written by tools/stress/scenefile.py from the scene
    // that tools/stress/test_stress_tools.py calls golden_scene(): the two writers and the
    // two readers agree on the layout.
    SceneFile s;
    std::string error;
    CHECK(load_scene(std::string{VIPER_SOURCE_DIR} + "/tests/stress/golden.vscene", s, error));
    CHECK(error.empty());
    CHECK(s.anchor.latitude_deg == 36.25 && s.anchor.longitude_deg == -115.5);
    CHECK(s.anchor.height_m == 600.0 && s.anchor.m_per_deg_lat == 110992.0 &&
          s.anchor.m_per_deg_lon == 90000.0);
    CHECK(s.seed == 0x0123456789ABCDEFULL);
    CHECK(s.buildings.size() == 2 && s.ribbons.size() == 2 && s.trees.size() == 3);
    if (s.buildings.size() == 2 && s.ribbons.size() == 2 && s.trees.size() == 3) {
        const Building b0{10.5F, -20.25F, 12.5F, {{-4, -3}, {4, -3}, {4, 3}, {-4, 3}}};
        const Building b1{
            -100.0F, 200.0F, 30.0F, {{-5, -5}, {5, -5}, {5, 0}, {0, 0}, {0, 5}, {-5, 5}}};
        CHECK(s.buildings[0] == b0 && s.buildings[1] == b1);
        CHECK(s.ribbons[0] == (Ribbon{RibbonKind::Road, 8.0F, {{0, 0}, {50, 0}, {100, 25}}}));
        CHECK(s.ribbons[1] == (Ribbon{RibbonKind::Waterway, 3.5F, {{-10, -10}, {10, 10}}}));
        CHECK(s.trees[0] == (TreeRecord{1.0F, 2.0F, 1.0F, 0.5F}));
        CHECK(s.trees[1] == (TreeRecord{-3.5F, 4.25F, 0.75F, 3.0F}));
        CHECK(s.trees[2] == (TreeRecord{100.0F, -100.0F, 1.25F, 6.0F}));
    }
    // Written again by the C++ writer: the same bytes the Python one wrote.
    std::vector<std::uint8_t> bytes;
    CHECK(core::read_file(std::string{VIPER_SOURCE_DIR} + "/tests/stress/golden.vscene", bytes));
    CHECK(write_scene(s) == bytes);
}

VIPER_TEST(
    "stress pcg: viper::core::Pcg32 gives the PCG reference numbers the Python scatter uses") {
    // The same vector as tools/stress/test_stress_tools.py (seed 42, stream 54).
    core::Pcg32 r{42, 54};
    const std::uint32_t want[] = {0xA15C02B7U, 0x7B47F409U, 0xBA1D3330U,
                                  0x83D2F293U, 0xBFA4784BU, 0xCBED606EU};
    for (const std::uint32_t w : want) {
        CHECK(r.next() == w);
    }
}

// --- meshes -----------------------------------------------------------------------------

VIPER_TEST(
    "stress mesh: a box, either winding, has outward walls, an up roof and the right areas") {
    const std::vector<float2> ccw{{-10, -5}, {10, -5}, {10, 5}, {-10, 5}};
    check_extrusion(ccw, -3.0F, 30.0F);
    check_extrusion({ccw.rbegin(), ccw.rend()}, -3.0F, 30.0F);
    const MeshData m = extrude_footprint(ccw, 0.0F, 10.0F);
    CHECK(m.indices.size() ==
          std::size_t{3} * (8 + 2));  // four walls of two triangles, a roof of two
    // A ring that repeats its first point is the same ring.
    std::vector<float2> closed = ccw;
    closed.push_back(ccw[0]);
    CHECK(extrude_footprint(closed, 0.0F, 10.0F).indices.size() == m.indices.size());
}

VIPER_TEST("stress mesh: concave footprints triangulate to exactly their area") {
    check_extrusion({{-20, -10}, {20, -10}, {20, 0}, {0, 0}, {0, 15}, {-20, 15}}, 0.0F,
                    12.0F);  // L
    // A comb: three teeth, 16 vertices of ear clipping.
    check_extrusion({{0, 0},
                     {30, 0},
                     {30, 10},
                     {25, 10},
                     {25, 4},
                     {20, 4},
                     {20, 10},
                     {15, 10},
                     {15, 4},
                     {10, 4},
                     {10, 10},
                     {5, 10},
                     {5, 4},
                     {0, 4}},
                    0.0F, 8.0F);
    // A collinear vertex on a wall adds no triangle and costs no area.
    check_extrusion({{0, 0}, {10, 0}, {20, 0}, {20, 10}, {0, 10}}, 0.0F, 5.0F);
}

VIPER_TEST("stress mesh: rings that are not footprints give no mesh") {
    CHECK(extrude_footprint({}, 0.0F, 5.0F).indices.empty());
    CHECK(extrude_footprint(std::vector<float2>{{0, 0}, {1, 0}}, 0.0F, 5.0F).indices.empty());
    CHECK(extrude_footprint(std::vector<float2>{{0, 0}, {5, 0}, {10, 0}}, 0.0F, 5.0F)
              .indices.empty());  // no area
    // A bow tie crosses itself.
    CHECK(extrude_footprint(std::vector<float2>{{0, 0}, {10, 10}, {10, 0}, {0, 10}}, 0.0F, 5.0F)
              .indices.empty());
}

VIPER_TEST("stress mesh: a ribbon faces up, covers length x width, and mitres a corner") {
    const std::vector<float3> straight{{0, 0, 5}, {50, 0, 5}, {100, 0, 5}};
    const MeshData m = ribbon_strip(straight, 10.0F);
    CHECK(m.indices.size() == std::size_t{3} * 4);
    double total = 0.0;
    bool up = true;
    for (std::size_t t = 0; t < m.indices.size() / 3; ++t) {
        const Tri tri = triangle(m, t);
        total += area(tri);
        up = up && normalize(tri.n).z > 0.999F;
    }
    CHECK(up);
    CHECK(near(total, 1000.0, 1e-2));
    for (const Vertex& v : m.vertices) {
        CHECK(near(v.position.z, 5.0) && near(std::abs(v.position.y), 5.0));
    }
    // A right-angle turn: the outer corner is mitred, so the bend has no gap.
    const std::vector<float3> bend{{0, 0, 0}, {50, 0, 0}, {50, 50, 0}};
    const MeshData b = ribbon_strip(bend, 10.0F);
    float xmax = -1e9F;
    for (const Vertex& v : b.vertices) {
        xmax = std::max(xmax, v.position.x);
    }
    CHECK(first_vertices_carry_the_face_normals(b));
    CHECK(near(xmax, 55.0, 1e-3));
    CHECK(ribbon_strip(std::vector<float3>{{0, 0, 0}, {0, 0, 1}}, 4.0F)
              .indices.empty());  // no length
    CHECK(ribbon_strip(std::vector<float3>{{0, 0, 0}}, 4.0F).indices.empty());
}

VIPER_TEST("stress mesh: the tree crown is a closed convex shape, one metre tall") {
    const MeshData m = tree_crown();
    CHECK(m.indices.size() == std::size_t{3} * 24);
    const Sphere s = bounding_sphere(m);
    CHECK(near(s.centre.x, 0.0, 1e-5) && near(s.centre.y, 0.0, 1e-5) && near(s.centre.z, 0.5));
    float zmin = 1e9F;
    float zmax = -1e9F;
    for (const Vertex& v : m.vertices) {
        zmin = std::min(zmin, v.position.z);
        zmax = std::max(zmax, v.position.z);
    }
    CHECK(near(zmin, 0.0) && near(zmax, 1.0));
    // Convex about its middle: every face looks away from it.
    bool outward = true;
    for (std::size_t t = 0; t < m.indices.size() / 3; ++t) {
        const Tri tri = triangle(m, t);
        outward = outward && dot(normalize(tri.n), centroid(tri) - s.centre) > 0.0F;
    }
    CHECK(outward);
}

VIPER_TEST("stress mesh: triangles share vertices and still have a flat normal each") {
    const std::vector<float2> box{{-5, -5}, {5, -5}, {5, 5}, {-5, 5}};
    const MeshData house = extrude_footprint(box, -3.0F, 6.0F);
    CHECK(house.vertices.size() == 8 && house.indices.size() == std::size_t{3} * 10);
    CHECK(first_vertices_carry_the_face_normals(house));
    const std::vector<float2> ell{{0, 0}, {20, 0}, {20, 10}, {10, 10}, {10, 20}, {0, 20}};
    const MeshData block = extrude_footprint(ell, -3.0F, 6.0F);
    CHECK(block.vertices.size() == 12);
    CHECK(first_vertices_carry_the_face_normals(block));
    // A road over a crest: the two triangles of a piece need not lie in one plane.
    const MeshData road =
        ribbon_strip(std::vector<float3>{{0, 0, 0}, {20, 0, 2}, {40, 15, 3}, {60, 15, 0}}, 8.0F);
    CHECK(road.vertices.size() == 8);
    CHECK(first_vertices_carry_the_face_normals(road));
    // The crown has 18 flat faces, each with a vertex that starts it (72 unshared).
    CHECK(tree_crown().vertices.size() == 19);
    CHECK(first_vertices_carry_the_face_normals(tree_crown()));
}

VIPER_TEST("stress mesh: the far crown stands in for the crown at the same size") {
    const MeshData crown = tree_crown();
    const MeshData simple = tree_far_crown();
    CHECK(simple.indices.size() == std::size_t{3} * 6 && simple.vertices.size() == 6);
    CHECK(first_vertices_carry_the_face_normals(simple));
    const Sphere s = bounding_sphere(crown);
    for (const Vertex& v : simple.vertices) {
        const float3 d = v.position - s.centre;
        CHECK(std::sqrt(dot(d, d)) <= s.radius + 1e-5F);  // the cull uses the crown's sphere
    }
    bool outward = true;
    for (std::size_t t = 0; t < simple.indices.size() / 3; ++t) {
        const Tri tri = triangle(simple, t);
        outward = outward && dot(normalize(tri.n), centroid(tri) - s.centre) > 0.0F;
    }
    CHECK(outward);
    // Seen along `d`, a closed convex shape covers half the sum of its faces' projections.
    const auto covers = [](const MeshData& m, float3 d) {
        double sum = 0.0;
        for (std::size_t t = 0; t < m.indices.size() / 3; ++t) {
            sum += 0.25 * std::abs(static_cast<double>(dot(triangle(m, t).n, d)));
        }
        return sum;
    };
    const auto from_the_side = [&](const MeshData& m) {  // the mean over all yaws
        double sum = 0.0;
        for (int k = 0; k < 360; ++k) {
            const double a = core::dm::kTwoPi * k / 360.0;
            sum += covers(m, {static_cast<float>(core::dm::cos(a)),
                              static_cast<float>(core::dm::sin(a)), 0.0F});
        }
        return sum / 360.0;
    };
    CHECK(near(from_the_side(simple) / from_the_side(crown), 1.0, 0.05));
    CHECK(near(covers(simple, {0, 0, 1}) / covers(crown, {0, 0, 1}), 1.0, 0.05));
}

// --- content ----------------------------------------------------------------------------

namespace {

// Flat ground 50 m above the ellipsoid, none east of the cut-off.
HeightFn flat_ground(double cut_lon = 1e9) {
    return [cut_lon](double, double lon) -> std::optional<double> {
        return lon < cut_lon ? std::optional<double>{50.0} : std::nullopt;
    };
}

}  // namespace

VIPER_TEST("stress content: every building, ribbon piece and tree of a scene becomes an instance") {
    const SceneFile s = make_test_scene(test_scene_anchor(), 3);
    BuildStats st;
    const StressContent c = build_content(s, flat_ground(), {}, st);
    CHECK(st.buildings == 100 && st.buildings_skipped_ring == 0 &&
          st.buildings_skipped_ground == 0);
    CHECK(st.trees == 4000 && st.trees_skipped_ground == 0);
    // Two ribbons of about 900 and 1,100 m: 20 m steps make 46 and 55 points, and
    // pieces of 40 points that share an end point cut each in two.
    CHECK(st.ribbon_chunks == 4);
    CHECK(c.instance_count(MeshMode::Instanced) == 4000);
    CHECK(c.instance_count(MeshMode::Unique) == 100 + st.ribbon_chunks);
    CHECK(c.instances().size() == 4000 + 100 + st.ribbon_chunks);
    // One crown mesh for all trees and its far mesh; one mesh per building and ribbon piece.
    CHECK(c.meshes().size() == 100 + st.ribbon_chunks + 2);
    const std::int32_t crown = c.instances().back().mesh;
    const std::int32_t simple = c.meshes()[static_cast<std::size_t>(crown)].far_mesh;
    CHECK(simple >= 0 && simple != crown);
    CHECK(std::none_of(c.instances().begin(), c.instances().end(),
                       [simple](const Instance& i) { return i.mesh == simple; }));
    CHECK(c.vertex_count() == st.vertices && c.index_count() == st.indices);
    CHECK(c.materials().size() == 7);
    // Only buildings have a height for the sun maps: ribbons lie flat.
    CHECK(std::count_if(c.instances().begin(), c.instances().end(),
                        [](const Instance& i) { return i.height > 0.0F; }) == 100);
}

VIPER_TEST("stress content: a tree stands where the file says, on the ground, at its scale") {
    SceneFile s;
    s.anchor = test_scene_anchor();
    s.trees.push_back({120.0F, -80.0F, 1.5F, 0.7F});
    BuildStats st;
    BuildOptions o;
    o.tree_height_m = 8.0F;
    const StressContent c = build_content(s, flat_ground(), o, st);
    CHECK(c.instances().size() == 1);
    const Instance& t = c.instances()[0];
    // Within a few cm of the tangent plane's east and north, and the ground
    // 50 m up on the ellipsoid, which falls away from the plane by x^2 / 2R.
    CHECK(near(t.position.x, 120.0, 0.05) && near(t.position.y, -80.0, 0.05));
    CHECK(near(t.position.z, 50.0 - (120.0 * 120.0 + 80.0 * 80.0) / (2 * 6.37e6), 0.05));
    CHECK(near(t.scale, 12.0) && near(t.yaw, 0.7));
    // The sphere holds the crown at that scale and yaw.
    const MeshData crown = tree_crown();
    bool holds = true;
    for (const Vertex& v : crown.vertices) {
        const float c_ = std::cos(t.yaw);
        const float s_ = std::sin(t.yaw);
        const float3 w{t.position.x + t.scale * (c_ * v.position.x - s_ * v.position.y),
                       t.position.y + t.scale * (s_ * v.position.x + c_ * v.position.y),
                       t.position.z + t.scale * v.position.z};
        const float3 d = w - t.sphere.centre;
        holds = holds && std::sqrt(dot(d, d)) <= t.sphere.radius + 1e-3F;
    }
    CHECK(holds);
}

VIPER_TEST("stress content: objects off the theatre's heights are skipped and counted") {
    const SceneFile s = small_scene();
    BuildStats all;
    (void)build_content(s, flat_ground(), {}, all);
    BuildStats cut;
    // Cut the scene in half at the anchor's longitude.
    const StressContent c = build_content(s, flat_ground(s.anchor.longitude_deg), {}, cut);
    CHECK(cut.buildings < all.buildings && cut.buildings > 0);
    CHECK(cut.buildings + cut.buildings_skipped_ground == all.buildings);
    CHECK(cut.trees + cut.trees_skipped_ground == all.trees);
    CHECK(cut.trees < all.trees && cut.trees > 0);
    CHECK(c.instances().size() == cut.buildings + cut.ribbon_chunks + cut.trees);
}

VIPER_TEST("stress content: a bad footprint is skipped, the rest still stands") {
    SceneFile s;
    s.anchor = test_scene_anchor();
    s.buildings.push_back({0, 0, 20, {{-5, -5}, {5, -5}, {5, 5}, {-5, 5}}});
    s.buildings.push_back({30, 0, 20, {{0, 0}, {10, 10}, {10, 0}, {0, 10}}});  // bow tie
    s.buildings.push_back({60, 0, 20, {{0, 0}, {10, 0}}});
    BuildStats st;
    const StressContent c = build_content(s, flat_ground(), {}, st);
    CHECK(st.buildings == 1 && st.buildings_skipped_ring == 2);
    CHECK(c.instances().size() == 1);
}

VIPER_TEST("stress content: building the same scene twice gives identical content") {
    const SceneFile s = make_test_scene(test_scene_anchor(), 11);
    BuildStats a;
    BuildStats b;
    const StressContent x = build_content(s, flat_ground(), {}, a);
    const StressContent y = build_content(s, flat_ground(), {}, b);
    CHECK(a.vertices == b.vertices && a.indices == b.indices && a.trees == b.trees);
    CHECK(x.instances().size() == y.instances().size());
    CHECK(std::memcmp(x.instances().data(), y.instances().data(),
                      x.instances().size() * sizeof(Instance)) == 0);
}

// --- the cull ---------------------------------------------------------------------------

namespace {

// A camera at `at` (scene frame) looking along scene north, level, with the
// scene frame's axes as the camera's (x east = right, y -up = down, z north).
CullView camera(const SceneFrame& f, float3 at, Fov fov = {1.0, 1.0, 0.6, 0.6}) {
    CullView v;
    v.eye = scene_to_ecef(f, at);
    const sim::Vec3 east = f.to_ecef * sim::Vec3{1, 0, 0};
    const sim::Vec3 north = f.to_ecef * sim::Vec3{0, 1, 0};
    const sim::Vec3 up = f.to_ecef * sim::Vec3{0, 0, 1};
    v.ecef_to_cam = Mat3d{{east, -up, north}};
    v.fov = fov;
    return v;
}

}  // namespace

VIPER_TEST("stress cull: a point is kept exactly when it projects into the view") {
    const SceneFrame f = make_frame(test_scene_anchor());
    const Fov fov{0.8, 1.2, 0.5, 0.7};
    const float3 eye{10.0F, -40.0F, 30.0F};
    const CullView view = camera(f, eye, fov);
    const CullParams p = make_cull_params(std::span{&view, 1}, f, 0.0F, 0.2F);
    CHECK(p.eyes == 1);
    core::Pcg32 rng{5, 5};
    int kept = 0;
    int checked = 0;
    for (int i = 0; i < 20000; ++i) {
        const float3 q{static_cast<float>(rng.next_double(-300, 300)),
                       static_cast<float>(rng.next_double(-300, 300)),
                       static_cast<float>(rng.next_double(-100, 100))};
        const double x = static_cast<double>(q.x - eye.x);
        const double y = -static_cast<double>(q.z - eye.z);  // camera y is down
        const double z = static_cast<double>(q.y - eye.y);
        // Margin to the nearest edge, in the units of the plane test (skip the
        // points a rounding error away).
        const double m =
            std::min({x + fov.left * z, -x + fov.right * z, y + fov.up * z, -y + fov.down * z, z});
        if (std::abs(m) < 1e-2) {
            continue;
        }
        ++checked;
        const bool expected = m > 0.0;
        kept += expected ? 1 : 0;
        CHECK(in_frusta(p, Sphere{q, 0.0F}) == expected);
    }
    CHECK(checked > 19000 && kept > 500 && kept < checked - 500);
}

VIPER_TEST("stress cull: a sphere is kept if any part reaches into the view") {
    const SceneFrame f = make_frame(test_scene_anchor());
    const CullView view = camera(f, {0, 0, 0}, {1.0, 1.0, 1.0, 1.0});  // 90 degrees both ways
    const CullParams p = make_cull_params(std::span{&view, 1}, f, 0.0F, 0.2F);
    // Straight ahead, behind, and to the side: 45 degrees is the edge, so a
    // sphere at (100, 100) (due north-east) touches it only with a radius of 0.
    CHECK(in_frusta(p, Sphere{{0, 100, 0}, 1.0F}));
    CHECK(!in_frusta(p, Sphere{{0, -100, 0}, 1.0F}));
    CHECK(in_frusta(p, Sphere{{0, -5, 0}, 6.0F}));  // behind the eye but around it
    CHECK(!in_frusta(p, Sphere{{200, 100, 0}, 10.0F}));
    CHECK(in_frusta(p, Sphere{{200, 100, 0}, 80.0F}));  // 200/100 is 63 deg: the radius reaches 45
    CHECK(!in_frusta(p, Sphere{{0, 100, 200}, 10.0F}));
}

VIPER_TEST("stress cull: both eyes' frusta are united, one cull for the main view") {
    const SceneFrame f = make_frame(test_scene_anchor());
    // Two eyes 1 km apart, narrow views: what only one sees is kept.
    const std::array<CullView, 2> eyes{camera(f, {-500, 0, 0}, {0.2, 0.2, 0.2, 0.2}),
                                       camera(f, {500, 0, 0}, {0.2, 0.2, 0.2, 0.2})};
    const CullParams both = make_cull_params(eyes, f, 0.0F, 0.2F);
    const CullParams left = make_cull_params(std::span{eyes.data(), 1}, f, 0.0F, 0.2F);
    CHECK(both.eyes == 2 && left.eyes == 1);
    const Sphere only_left{{-500, 300, 0}, 5.0F};
    const Sphere only_right{{500, 300, 0}, 5.0F};
    const Sphere neither{{0, 300, 0}, 5.0F};
    CHECK(in_frusta(both, only_left) && in_frusta(both, only_right) && !in_frusta(both, neither));
    CHECK(in_frusta(left, only_left) && !in_frusta(left, only_right));
    // The distance limit measures from the middle of the eyes.
    CHECK(near(both.eye.x, 0.0, 1e-3) && near(both.eye.y, 0.0, 1e-3));
}

VIPER_TEST(
    "stress cull: the distance limit drops what is too far, and fades the instances near it") {
    const SceneFrame f = make_frame(test_scene_anchor());
    const CullView view =
        camera(f, {0, 0, 0}, {5.0, 5.0, 5.0, 5.0});  // sees almost everything ahead
    const CullParams p = make_cull_params(std::span{&view, 1}, f, 1000.0F, 0.2F);
    const Sphere near_s{{0, 500, 0}, 3.0F};
    const Sphere far_s{{0, 1200, 0}, 3.0F};
    CHECK(visible(p, MeshMode::Instanced, near_s, 7.0F));
    CHECK(!visible(p, MeshMode::Instanced, far_s, 7.0F));
    CHECK(visible(p, MeshMode::Unique, far_s, 7.0F));  // no limit on the unique meshes
    CHECK(near(distance_fade(p, MeshMode::Instanced, near_s), 1.0));
    CHECK(near(distance_fade(p, MeshMode::Instanced, {{0, 900, 0}, 3.0F}), 0.5));
    CHECK(near(distance_fade(p, MeshMode::Instanced, {{0, 1000, 0}, 3.0F}), 0.0));
    CHECK(near(distance_fade(p, MeshMode::Unique, far_s), 1.0));
    // Nothing is visible at fade 0: the cull drops it at the same distance.
    CHECK(!visible(p, MeshMode::Instanced, {{0, 1000, 0}, 3.0F}, 7.0F));
    CHECK(visible(p, MeshMode::Instanced, {{0, 999, 0}, 3.0F}, 7.0F));
}

VIPER_TEST("stress cull: an instance too small on screen is dropped, a tall one further out") {
    const SceneFrame f = make_frame(test_scene_anchor());
    CullView view = camera(f, {0, 0, 0}, {5.0, 5.0, 5.0, 5.0});
    view.pixels_per_tangent = 1000.0;
    // 2 pixels at 1000 pixels per tangent: 500 m of distance per metre of size.
    const CullParams p = make_cull_params(std::span{&view, 1}, f, 0.0F, 0.2F, 2.0F);
    const auto at = [](float north) { return Sphere{{0, north, 0}, 3.0F}; };
    const auto kept = [&](float north, float size) {
        return visible(p, MeshMode::Unique, at(north), size);
    };
    CHECK(kept(4999.0F, 10.0F) && !kept(5000.0F, 10.0F) && !kept(5001.0F, 10.0F));
    CHECK(!kept(6000.0F, 9.0F) && kept(6000.0F, 100.0F));
    CHECK(kept(0.0F, 9.0F));  // at the eye itself
    CHECK(near(size_fade(p, at(0.0F), 9.0F), 1.0));
    CHECK(near(size_fade(p, at(3750.0F), 10.0F), 1.0));
    float last = 1.0F;
    for (int step = 0; step < 12; ++step) {
        const float north = 3850.0F + 100.0F * static_cast<float>(step);
        const float fade = size_fade(p, at(north), 10.0F);
        CHECK(fade < last && fade > 0.0F);
        last = fade;
    }
    CHECK(near(size_fade(p, at(4375.0F), 10.0F), 0.5));
    CHECK(near(size_fade(p, at(5000.0F), 10.0F), 0.0));

    const CullParams off = make_cull_params(std::span{&view, 1}, f, 0.0F, 0.2F, 0.0F);
    CHECK(visible(off, MeshMode::Unique, at(1e6F), 0.1F));
    CHECK(near(size_fade(off, at(1e6F), 0.1F), 1.0));
    // Without a size (trees) there is no size limit.
    CHECK(kept(1e6F, 0.0F) && near(size_fade(p, at(1e6F), 0.0F), 1.0));
}

VIPER_TEST("stress cull: the size limit counts the sharpest eye, from the middle of both") {
    const SceneFrame f = make_frame(test_scene_anchor());
    std::array<CullView, 2> eyes{camera(f, {-500, 0, 0}, {5.0, 5.0, 5.0, 5.0}),
                                 camera(f, {500, 0, 0}, {5.0, 5.0, 5.0, 5.0})};
    eyes[0].pixels_per_tangent = 700.0;
    eyes[1].pixels_per_tangent = 2000.0;
    const CullParams p = make_cull_params(eyes, f, 0.0F, 0.2F, 2.0F);
    CHECK(near(p.size_reach, 1000.0));
    CHECK(visible(p, MeshMode::Unique, {{0, 9990, 0}, 3.0F}, 10.0F));
    CHECK(!visible(p, MeshMode::Unique, {{0, 10010, 0}, 3.0F}, 10.0F));
}

VIPER_TEST("stress cull: a tree short on screen takes the far mesh, a tall one further out") {
    const SceneFrame f = make_frame(test_scene_anchor());
    CullView view = camera(f, {0, 0, 0}, {5.0, 5.0, 5.0, 5.0});
    view.pixels_per_tangent = 1600.0;
    // 8 pixels at 1600 pixels per tangent: 200 m of distance per metre of height.
    const CullParams p = make_cull_params(std::span{&view, 1}, f, 0.0F, 0.2F, 0.0F, 8.0F);
    const auto tree = [](float north, float height) {
        return Sphere{{0, north, 0}, 0.5F * height};
    };
    CHECK(!takes_far_mesh(p, tree(1390.0F, 7.0F)) && takes_far_mesh(p, tree(1410.0F, 7.0F)));
    CHECK(!takes_far_mesh(p, tree(1410.0F, 10.0F)) && takes_far_mesh(p, tree(2010.0F, 10.0F)));
    const CullParams never = make_cull_params(std::span{&view, 1}, f, 0.0F, 0.2F);
    CHECK(!takes_far_mesh(never, tree(1e6F, 7.0F)));

    // The reference counts them among the kept trees; what has no far mesh never counts.
    const SceneFile s = make_test_scene(test_scene_anchor(), 21);
    BuildStats st;
    const StressContent c = build_content(s, flat_ground(), {}, st);
    CullView over = camera(c.frame(), {0, -700, 60}, {0.5, 0.5, 0.4, 0.4});
    over.pixels_per_tangent = 1000.0;
    const auto far_count = [&](float pixels) {
        return cull_reference(
            c, make_cull_params(std::span{&over, 1}, c.frame(), 0.0F, 0.2F, 0.0F, pixels));
    };
    const CullResult some = far_count(8.0F);
    CHECK(some.far_count > 0 && some.far_count < some.instanced.size());
    CHECK(far_count(0.0F).far_count == 0);
    CHECK(far_count(1e6F).far_count == some.instanced.size());
}

VIPER_TEST("stress cull: the reference splits a scene's instances, in order, with no repeats") {
    const SceneFile s = make_test_scene(test_scene_anchor(), 21);
    BuildStats st;
    const StressContent c = build_content(s, flat_ground(), {}, st);
    // Looking north over the middle of the scene from the south edge.
    const CullView view = camera(c.frame(), {0, -700, 60}, {0.5, 0.5, 0.4, 0.4});
    const CullParams p = make_cull_params(std::span{&view, 1}, c.frame(), 400.0F, 0.2F);
    const CullResult r = cull_reference(c, p);
    CHECK(!r.unique.empty() && !r.instanced.empty());
    CHECK(r.unique.size() < c.instance_count(MeshMode::Unique) + 1);
    CHECK(r.instanced.size() < c.instance_count(MeshMode::Instanced));
    CHECK(std::is_sorted(r.unique.begin(), r.unique.end()));
    CHECK(std::is_sorted(r.instanced.begin(), r.instanced.end()));
    for (const std::uint32_t i : r.instanced) {
        CHECK(c.meshes()[static_cast<std::size_t>(c.instances()[i].mesh)].mode ==
              MeshMode::Instanced);
    }
    // The same cull twice: identical (the count a run reports is repeatable).
    const CullResult again = cull_reference(c, p);
    CHECK(again.unique == r.unique && again.instanced == r.instanced);
    // A wider limit keeps at least as many.
    const CullParams wide = make_cull_params(std::span{&view, 1}, c.frame(), 4000.0F, 0.2F);
    CHECK(cull_reference(c, wide).instanced.size() >= r.instanced.size());
}

// --- blocks -----------------------------------------------------------------------------

namespace {

// 2,000 houses of two sizes and 500 pieces of road, all over 8 x 8 km, and a few trees.
StressContent town(std::uint64_t seed) {
    StressContent c{make_frame(test_scene_anchor())};
    const std::int32_t grey = c.add_material({0.5F, 0.5F, 0.5F});
    const std::int32_t tree = c.add_mesh(tree_crown(), MeshMode::Instanced);
    core::Pcg32 rng{seed, 9};
    const auto anywhere = [&rng] {
        return float3{static_cast<float>(rng.next_double(-4000, 4000)),
                      static_cast<float>(rng.next_double(-4000, 4000)),
                      static_cast<float>(rng.next_double(0, 30))};
    };
    const std::vector<float2> box{{-5, -5}, {5, -5}, {5, 5}, {-5, 5}};
    for (int k = 0; k < 2500; ++k) {
        const bool road = k % 5 == 0;
        const float height = k % 5 == 1 ? 40.0F : 6.0F;
        const std::int32_t mesh =
            c.add_mesh(road ? ribbon_strip(std::vector<float3>{{0, 0, 0}, {60, 0, 1}}, 6.0F)
                            : extrude_footprint(box, -3.0F, height),
                       MeshMode::Unique);
        c.add_instance(mesh, grey, anywhere(), 1.0F, 0.0F, road ? 6.0F : height, road ? 0 : 1,
                       road ? 0.0F : height);
        if (k % 100 == 0) {
            c.add_instance(tree, grey, anywhere(), 7.0F, 0.0F, 0.0F);
        }
    }
    return c;
}

}  // namespace

VIPER_TEST("stress blocks: each house and piece of road is in one, beside its neighbours") {
    const StressContent c = town(1);
    const std::vector<Block> blocks = make_blocks(c);
    std::vector<int> times(c.instances().size(), 0);
    double widest = 0.0;
    for (const Block& b : blocks) {
        CHECK(!b.members.empty() && b.members.size() <= kBlockMembers);
        const Instance& first = c.instances()[b.members.front()];
        for (const std::uint32_t m : b.members) {
            const Instance& i = c.instances()[m];
            ++times[m];
            const float3 d = i.sphere.centre - b.sphere.centre;
            CHECK(std::sqrt(dot(d, d)) + i.sphere.radius <= b.sphere.radius + 1e-2F);
            CHECK(near(i.size, b.size) && near(i.height, b.height));  // houses, towers or road
            CHECK(i.sinks == first.sinks);
        }
        widest = std::max(widest, static_cast<double>(b.sphere.radius));
    }
    for (std::size_t k = 0; k < times.size(); ++k) {
        const MeshMode mode = c.meshes()[static_cast<std::size_t>(c.instances()[k].mesh)].mode;
        CHECK(times[k] == (mode == MeshMode::Unique ? 1 : 0));
    }
    // 1,500 houses, 500 towers and 500 pieces of road, halved until 64 or fewer are left.
    CHECK(blocks.size() == 32 + 8 + 8);
    // Of the last two each block has an eighth of 8 x 8 km.
    CHECK(widest < 2500.0);

    const std::vector<Block> again = make_blocks(town(1));
    CHECK(again.size() == blocks.size());
    CHECK(std::equal(blocks.begin(), blocks.end(), again.begin(),
                     [](const Block& a, const Block& b) { return a.members == b.members; }));
}

VIPER_TEST("stress blocks: what has no size limit is not in one with what has") {
    StressContent c{make_frame(test_scene_anchor())};
    const std::int32_t grey = c.add_material({0.5F, 0.5F, 0.5F});
    const std::vector<float2> box{{-5, -5}, {5, -5}, {5, 5}, {-5, 5}};
    for (int k = 0; k < 3; ++k) {
        c.add_instance(c.add_mesh(extrude_footprint(box, 0.0F, 6.0F), MeshMode::Unique), grey,
                       {20.0F * static_cast<float>(k), 0, 0}, 1.0F, 0.0F, k == 1 ? 0.0F : 6.0F);
    }
    const std::vector<Block> blocks = make_blocks(c);
    CHECK(blocks.size() == 2);
    for (const Block& b : blocks) {
        CHECK(near(b.size, b.members.front() == 1 ? 0.0 : 6.0));
    }
    CHECK(make_blocks(StressContent{}).empty());
}

VIPER_TEST("stress blocks: the cull keeps the block of all that is visible") {
    const StressContent c = town(2);
    const std::vector<Block> blocks = make_blocks(c);
    core::Pcg32 rng{3, 4};
    std::size_t visible_members = 0;
    std::size_t kept = 0;
    for (int look = 0; look < 200; ++look) {
        const auto side = [&rng] { return rng.next_double(0.2, 1.2); };
        CullView view = camera(c.frame(),
                               {static_cast<float>(rng.next_double(-6000, 6000)),
                                static_cast<float>(rng.next_double(-6000, 6000)),
                                static_cast<float>(rng.next_double(20, 3000))},
                               {side(), side(), side(), side()});
        view.pixels_per_tangent = 1600.0;
        const CullParams p = make_cull_params(std::span{&view, 1}, c.frame(), 0.0F, 0.2F,
                                              static_cast<float>(rng.next_double(0.5, 12.0)));
        for (const Block& b : blocks) {
            const auto seen = static_cast<std::size_t>(
                std::count_if(b.members.begin(), b.members.end(), [&](std::uint32_t m) {
                    const Instance& i = c.instances()[m];
                    return visible(p, MeshMode::Unique, i.sphere, i.size);
                }));
            CHECK(seen == 0 || keeps(p, b));
            visible_members += seen;
            kept += keeps(p, b) ? 1U : 0U;
        }
    }
    // It drops most of them, and what it keeps is seldom empty.
    CHECK(kept < 200 * blocks.size() / 5 && visible_members > 10 * kept);
}

VIPER_TEST("stress blocks: the sun maps' cull keeps the block of all that casts") {
    const StressContent c = town(3);
    const std::vector<Block> blocks = make_blocks(c);
    const float3 eye{500, -300, 400};
    SunMapsInput in;
    in.sun = sim::normalized(sim::Vec3{0.4, -0.5, 0.6});
    in.eye = {500, -300, 400};
    in.height_agl = 400.0;
    in.z_max = 80.0;
    const SunMaps maps = make_sun_maps(in);
    const CullView view = camera(c.frame(), eye, {0.6, 0.6, 0.6, 0.6});
    const CullParams seen = make_cull_params(std::span{&view, 1}, c.frame(), 0.0F, 0.2F);
    std::size_t casting = 0;
    for (int level = 0; level < kSunLevels; ++level) {
        const CasterParams p = make_caster_params(maps, level, false, &seen);
        for (const Block& b : blocks) {
            const bool kept = casts(p, MeshMode::Unique, b.sphere, b.height);
            CHECK(b.height > 0.0F || !kept);  // roads
            for (const std::uint32_t m : b.members) {
                const Instance& i = c.instances()[m];
                const bool one = casts(p, MeshMode::Unique, i.sphere, i.height);
                CHECK(!one || kept);
                casting += one ? 1 : 0;
            }
        }
    }
    CHECK(casting > 1000);
}

VIPER_TEST("stress content: the generated scene stands entirely on the test theatre's ground") {
    // What the CI smoke run (viper --stress generated, over data/terrain/nellis-test)
    // relies on: nothing is skipped for lack of heights, and the ground it takes is the
    // theatre's (the airfield is about 560 m above the ellipsoid).
    terrain::Theatre theatre;
    std::string err;
    CHECK(theatre.open(std::filesystem::path(VIPER_DATA_DIR) / "terrain" / "nellis-test", err));
    const terrain::Surface surface{theatre};
    const HeightFn ground = [&surface](double lat, double lon) {
        return surface.height(lat, lon, 31, 16.0);
    };
    const SceneFile s = make_test_scene(test_scene_anchor(), 1);
    BuildStats st;
    const StressContent c = build_content(s, ground, {}, st);
    CHECK(st.buildings == 100 && st.buildings_skipped_ground == 0 &&
          st.buildings_skipped_ring == 0);
    CHECK(st.trees == 4000 && st.trees_skipped_ground == 0);
    CHECK(st.ribbon_chunks == 4);
    CHECK(c.instance_count(MeshMode::Instanced) == 4000);
    float lo = 1e9F;
    float hi = -1e9F;
    for (const Instance& i : c.instances()) {
        lo = std::min(lo, i.position.z);
        hi = std::max(hi, i.position.z);
    }
    // The scene's frame sits at the ellipsoid (height 0): the ground is above it.
    CHECK(lo > 400.0F && hi < 700.0F && hi - lo < 60.0F);

    // The smoke run draws some of each kind: camera final-03l,
    // 1600x900 at render scale 0.25, its --stress-min-pixels.
    const double heading = core::dm::kPi / 6.0;
    const double sh = core::dm::sin(heading);
    const double ch = core::dm::cos(heading);
    const auto axis = [&](double east, double north, double up) {
        return c.frame().to_ecef * sim::Vec3{east, north, up};
    };
    CullView view;
    view.eye = scene_to_ecef(c.frame(), scene_position(c.frame(), 36.2236, -115.0490, 746.8));
    view.ecef_to_cam = Mat3d{{axis(ch, -sh, 0), axis(0, 0, -1), axis(sh, ch, 0)}};
    const double up = core::dm::tan(35.0 * core::dm::kPi / 180.0);
    view.fov = {up * 16.0 / 9.0, up * 16.0 / 9.0, up, up};
    view.pixels_per_tangent = 225.0 / (2.0 * up);
    const CullParams p =
        make_cull_params(std::span{&view, 1}, c.frame(), 5000.0F, 0.2F, 0.5F, 8.0F);
    const CullResult r = cull_reference(c, p);
    std::size_t buildings = 0;
    std::size_t ribbons = 0;
    for (const std::uint32_t i : r.unique) {
        (c.instances()[i].sinks != 0 ? buildings : ribbons) += 1;
    }
    CHECK(buildings > 0 && ribbons > 0 && !r.instanced.empty());
    CHECK(r.far_count > 0);
}
