// M4 terrain tests against the committed Nellis test theatre
// (data/terrain/nellis-test, baked by tools/terrain from USGS 3DEP, GEOID18,
// ESA WorldCover and FAA runway data).
#include "../fm/pilot.hpp"
#include "test_harness.hpp"

#include <viper/core/binary_io.hpp>
#include <viper/fm/f16.hpp>
#include <viper/terrain/service.hpp>
#include <viper/terrain/surface.hpp>
#include <viper/terrain/theatre.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

using namespace viper;
namespace geo = sim::geo;

namespace {

const terrain::Theatre& theatre() {
    static terrain::Theatre t;
    static bool opened = [] {
        std::string err;
        const bool ok =
            t.open(std::filesystem::path(VIPER_DATA_DIR) / "terrain" / "nellis-test", err);
        if (!ok) {
            std::fprintf(stderr, "terrain: %s\n", err.c_str());
        }
        return ok;
    }();
    (void)opened;
    return t;
}

sim::Angle deg(double d) {
    return sim::degrees(d);
}

// Degrees and decimal minutes as published by the FAA.
double dm_deg(int d, double m, bool negative) {
    const double v = d + m / 60.0;
    return negative ? -v : v;
}

struct Threshold {
    const char* name;
    double lat, lon, elev_ft;
};

// FAA 5010 data for KLSV (effective 2026-11-26), as in tools/terrain/theatres.
const Threshold kNellis[] = {
    {"03L", dm_deg(36, 13.601667, false), dm_deg(115, 2.808167, true), 1833.6},
    {"21R", dm_deg(36, 14.854833, false), dm_deg(115, 1.450000, true), 1869.1},
    {"03R", dm_deg(36, 13.493000, false), dm_deg(115, 2.655333, true), 1825.9},
    {"21L", dm_deg(36, 14.737667, false), dm_deg(115, 1.306333, true), 1865.1},
};

}  // namespace

VIPER_TEST("terrain: test theatre opens with sources and levels") {
    const auto& t = theatre();
    CHECK(t.name() == "nellis-test");
    CHECK(t.sim_level() == 12);
    CHECK(t.sim_levels().size() == 2);
    CHECK(!t.sim_levels().empty() && t.sim_levels().front() == 15);
    CHECK(t.sources().size() == 7);
    CHECK(t.geoid().rows > 2);
}

VIPER_TEST("terrain: heights match the bake's reader within the interpolation difference") {
    // The bake's reader interpolates linearly on triangles, the sim uses the
    // Catmull-Rom base surface through the same posts (detail off here): on
    // the gentle ground of the reference points they differ by centimetres.
    terrain::DetailParams no_detail;
    no_detail.amplitude_m = 0.0;
    terrain::EnvironmentService env(theatre(), no_detail);
    env.use_runway_surfaces(false);  // the stored heights, as the bake wrote them
    std::ifstream in(std::filesystem::path(VIPER_SOURCE_DIR) / "tests" / "terrain" /
                     "nellis_expected.csv");
    CHECK(in.good());
    std::string line;
    int n = 0;
    double worst = 0.0;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::istringstream ls(line);
        double lat = 0, lon = 0, h = 0, n_geoid = 0;
        int level = 0;
        char c = 0;
        ls >> lat >> c >> lon >> c >> h >> c >> level >> c >> n_geoid;
        const auto s = env.ground(deg(lat), deg(lon));
        // Points exactly on the edge of the detail area may resolve to either
        // level; the detail surface meets the base surface there within one
        // height step.
        const double tol = s.level == level ? 0.1 : 0.2;
        const double err = std::abs(s.height - h);
        worst = std::max(worst, s.level == level ? err : 0.0);
        CHECK(err <= tol);
        CHECK(std::abs(env.geoid_undulation(deg(lat), deg(lon)) - n_geoid) <= 1e-9);
        ++n;
    }
    std::printf("  %d reference points, worst same-level difference %.3g m\n", n, worst);
    CHECK(n > 200);
}

VIPER_TEST("terrain: Nellis thresholds within 2 ft of FAA elevations") {
    const terrain::EnvironmentService env(theatre());
    for (const auto& th : kNellis) {
        const double msl_ft = env.elevation_msl(deg(th.lat), deg(th.lon)) / 0.3048;
        std::printf("  %s: %.2f ft (FAA %.1f)\n", th.name, msl_ft, th.elev_ft);
        CHECK(std::abs(msl_ft - th.elev_ft) <= 2.0);
        const auto s = env.ground(deg(th.lat), deg(th.lon));
        CHECK(s.level == 15);
    }
}

VIPER_TEST("terrain: runways are smooth and match the stored heights within a step") {
    const terrain::EnvironmentService env(theatre());
    terrain::EnvironmentService raw(theatre());
    raw.use_runway_surfaces(false);
    CHECK(env.runway_count() == 2);
    // Along the 03L/21R centre line every 2 m: the surface is a straight
    // line (no 1/16 m steps), within half a height step and a few
    // centimetres of geoid interpolation of what the bake stored.
    double worst_kink = 0.0, worst_diff = 0.0;
    double prev = 0.0, prev2 = 0.0;
    constexpr int kSamples = 1500;
    for (int i = 0; i <= kSamples; ++i) {
        const double t = 0.02 + 0.96 * i / kSamples;
        const double lat = kNellis[0].lat + t * (kNellis[1].lat - kNellis[0].lat);
        const double lon = kNellis[0].lon + t * (kNellis[1].lon - kNellis[0].lon);
        const double h = env.height(deg(lat), deg(lon));
        worst_diff = std::max(worst_diff, std::abs(h - raw.height(deg(lat), deg(lon))));
        if (i >= 2) {
            worst_kink = std::max(worst_kink, std::abs(h - 2.0 * prev + prev2));
        }
        prev2 = prev;
        prev = h;
        // ground() agrees with height().
        CHECK(std::abs(env.ground(deg(lat), deg(lon)).height - h) < 1e-9);
    }
    std::printf("  03L: worst second difference %.2g m, worst difference to stored %.3f m\n",
                worst_kink, worst_diff);
    CHECK(worst_kink < 1e-6);
    CHECK(worst_diff < 0.06);
}

VIPER_TEST("terrain: runway normal points up, off-runway material is natural") {
    const terrain::EnvironmentService env(theatre());
    // Mid-point of 03L/21R.
    const double lat = 0.5 * (kNellis[0].lat + kNellis[1].lat);
    const double lon = 0.5 * (kNellis[0].lon + kNellis[1].lon);
    const auto s = env.ground(deg(lat), deg(lon));
    const auto f = geo::ned_frame(deg(lat), deg(lon));
    const double cos_tilt = -sim::dot(s.normal, f.down);
    CHECK(cos_tilt > std::cos(1.0 * 3.141592653589793 / 180.0));  // runway slope < 1 deg
    CHECK(std::abs(sim::norm(s.normal) - 1.0) < 1e-12);
    CHECK(s.material == terrain::Material::Runway);
    const auto r2 = env.ground(deg(0.5 * (kNellis[2].lat + kNellis[3].lat)),
                               deg(0.5 * (kNellis[2].lon + kNellis[3].lon)));
    CHECK(r2.material == terrain::Material::Runway);
    // Desert a kilometre north-west of the runways is not paved.
    const auto d = env.ground(deg(36.2440), deg(-115.0480));
    CHECK(d.material != terrain::Material::Runway);
    CHECK(d.material != terrain::Material::Unknown);
    // Outside the theatre: ellipsoid, level -1.
    const auto o = env.ground(deg(40.0), deg(-100.0));
    CHECK(!o.in_theatre());
    CHECK(o.height == 0.0);
}

VIPER_TEST("terrain: height_above agrees with ground() and rays hit where heights say") {
    const terrain::EnvironmentService env(theatre());
    const double lat = 36.2360, lon = -115.0350;
    const double hg = env.height(deg(lat), deg(lon));
    const sim::Vec3 p = geo::to_ecef({deg(lat), deg(lon), sim::metres(hg + 100.0)});
    sim::Vec3 up;
    const double above = env.height_above(p, up);
    CHECK(std::abs(above - 100.0) < 1e-6);

    // Straight down from 1,000 m: hit at about 1,000 m minus terrain relief.
    const auto f = geo::ned_frame(deg(lat), deg(lon));
    const sim::Vec3 top = geo::to_ecef({deg(lat), deg(lon), sim::metres(hg + 1000.0)});
    const auto hit = env.raycast(top, f.down, 5000.0);
    CHECK(hit.hit);
    CHECK(std::abs(hit.distance - 1000.0) < 0.05);

    // A shallow descending ray from 300 m: the hit point lies on the surface.
    const sim::Vec3 dir = f.north * 0.995 + f.down * 0.0998;
    const sim::Vec3 start = geo::to_ecef({deg(36.2240), deg(-115.0480), sim::metres(hg + 300.0)});
    const auto h2 = env.raycast(start, dir, 20000.0);
    if (h2.hit) {
        sim::Vec3 n;
        CHECK(std::abs(env.height_above(h2.point, n)) < 0.05);
    }
    // Line of sight: two points 50 m above the runway see each other, and a
    // ray aimed into the ground does not reach its target.
    const auto a =
        geo::to_ecef({deg(kNellis[0].lat), deg(kNellis[0].lon),
                      sim::metres(env.height(deg(kNellis[0].lat), deg(kNellis[0].lon)) + 50.0)});
    const auto b =
        geo::to_ecef({deg(kNellis[1].lat), deg(kNellis[1].lon),
                      sim::metres(env.height(deg(kNellis[1].lat), deg(kNellis[1].lon)) + 50.0)});
    CHECK(env.line_of_sight(a, b));
    const auto below =
        geo::to_ecef({deg(kNellis[1].lat), deg(kNellis[1].lon),
                      sim::metres(env.height(deg(kNellis[1].lat), deg(kNellis[1].lon)) - 20.0)});
    CHECK(!env.line_of_sight(a, below));
}

VIPER_TEST("terrain: results do not depend on what is cached") {
    terrain::Theatre cold;
    std::string err;
    CHECK(cold.open(std::filesystem::path(VIPER_DATA_DIR) / "terrain" / "nellis-test", err));
    cold.set_cache_capacity(16);  // forces evictions on the way
    const terrain::EnvironmentService a(theatre());
    const terrain::EnvironmentService b(cold);
    a.prefetch(deg(36.236), deg(-115.035), 5000.0);
    bool same = true;
    for (int i = 0; i < 400; ++i) {
        const double lat = 36.2225 + 0.000068 * i;
        const double lon = -115.0495 + 0.000071 * ((i * 37) % 400);
        const auto sa = a.ground(deg(lat), deg(lon));
        const auto sb = b.ground(deg(lat), deg(lon));
        same =
            same && sa.height == sb.height && sa.normal == sb.normal && sa.material == sb.material;
    }
    CHECK(same);
}

VIPER_TEST("terrain: F-16 on runway 03L reads field elevation at standard pressure") {
    const terrain::EnvironmentService env(theatre());
    fm::F16 jet{fmtest::data_fm()};
    const double lat = kNellis[0].lat, lon = kNellis[0].lon;
    fm::Atmosphere atm{};
    atm.geoid_undulation = env.geoid_undulation(deg(lat), deg(lon));
    jet.place_on_ground(deg(lat).si(), deg(lon).si(), deg(41.0).si(), env, 0.0, 0.5);
    const auto fd = jet.flight_data(atm);
    CHECK(fd.weight_on_wheels);
    // Altitude is the body reference point; the ground under it is what an
    // altimeter at the static port sees, less the port height.
    const double ground_ft =
        env.elevation_msl(sim::radians(fd.latitude), sim::radians(fd.longitude)) / 0.3048;
    const double ref_above_ground_ft = fd.altitude / 0.3048 - ground_ft;
    std::printf("  03L: ground %.2f ft MSL (FAA 1833.6), reference point %.2f ft above it\n",
                ground_ft, ref_above_ground_ft);
    CHECK(std::abs(ground_ft - 1833.6) <= 2.0);
    CHECK(ref_above_ground_ft > 0.0 && ref_above_ground_ft < 15.0);
}

VIPER_TEST("terrain: base surface passes through the posts and is smooth between them") {
    const terrain::Theatre& th = theatre();
    const terrain::BaseSurface surface(th);
    const terrain::EnvironmentService raw = [&] {
        terrain::EnvironmentService e(th);
        e.use_runway_surfaces(false);
        return e;
    }();
    // On posts of the finest level: the stored heights exactly.
    const double span = terrain::span_deg(15) / terrain::kCells;
    int on_post = 0;
    for (int j = 0; j < 40; ++j) {
        for (int i = 0; i < 40; ++i) {
            // Post coordinates inside the Nellis box, away from its edge.
            const double lon = std::floor((-115.045 + 180.0) / span + i * 7) * span - 180.0;
            const double lat = 90.0 - std::floor((90.0 - 36.245) / span + j * 7) * span;
            const auto h = surface.height(lat, lon);
            CHECK(h.has_value());
            if (h && std::abs(*h - raw.height(deg(lat), deg(lon))) < 1e-9) {
                ++on_post;
            }
        }
    }
    CHECK(on_post == 1600);
    // Between posts: close to the triangle surface, and continuous (no
    // jump larger than the slope allows over a centimetre).
    double worst = 0.0;
    double jump = 0.0;
    for (int n = 0; n < 4000; ++n) {
        const double lat = 36.2225 + 0.027 * ((n * 7919) % 4000) / 4000.0;
        const double lon = -115.0495 + 0.029 * ((n * 104729) % 4000) / 4000.0;
        const double a = surface.height(lat, lon).value_or(-1e9);
        worst = std::max(worst, std::abs(a - raw.height(deg(lat), deg(lon))));
        jump = std::max(jump, std::abs(surface.height(lat + 1e-7, lon).value_or(1e9) - a));
    }
    CHECK(worst < 1.0);
    CHECK(jump < 0.05);
    // Outside every tile: nothing.
    CHECK(!surface.height(10.0, 10.0).has_value());
    // Coarser data on request: a level-12 post equals the level-12 tile.
    const double s12 = terrain::span_deg(12) / terrain::kCells;
    const double lat12 = 90.0 - std::floor((90.0 - 36.24) / s12) * s12;
    const double lon12 = std::floor((-115.04 + 180.0) / s12) * s12 - 180.0;
    const auto h12 = surface.height(lat12, lon12, 12);
    const auto t12 = surface.height_at_level(12, lat12, lon12);
    CHECK(h12 && t12 && *h12 == *t12);
}

VIPER_TEST("terrain: base surface on a grid matches it point by point, bit for bit") {
    const terrain::BaseSurface surface(theatre());
    // Grids inside the level-15 area, across its edge into level 12, and
    // partly outside the theatre, at several sample spacings.
    const double starts[][2] = {
        {36.248, -115.048}, {36.2265, -115.0335}, {36.256, -115.056}, {36.2401, -115.0249}};
    for (const auto& st : starts) {
        for (const double step : {1e-5, 7.3e-5, 4e-4}) {
            for (const int max_level : {15, 13, 12, 11}) {
                std::vector<double> lats(37);
                std::vector<double> lons(41);
                for (std::size_t j = 0; j < lats.size(); ++j) {
                    lats[j] = st[0] - static_cast<double>(j) * step;
                }
                for (std::size_t i = 0; i < lons.size(); ++i) {
                    lons[i] = st[1] + static_cast<double>(i) * step;
                }
                std::vector<double> out(lats.size() * lons.size());
                surface.grid(lats, lons, max_level, out);
                int same = 0;
                for (std::size_t j = 0; j < lats.size(); ++j) {
                    for (std::size_t i = 0; i < lons.size(); ++i) {
                        const auto h = surface.height(lats[j], lons[i], max_level);
                        const double g = out[j * lons.size() + i];
                        if (h ? (g == *h) : std::isnan(g)) {
                            ++same;
                        }
                    }
                }
                CHECK(same == static_cast<int>(lats.size() * lons.size()));
            }
        }
    }
}

namespace {

// Detail everywhere in the gentle test theatre: the slope mask opens at a
// fraction of a degree and every material counts.
terrain::DetailParams everywhere() {
    terrain::DetailParams p;
    p.slope_start_deg = 0.0;
    p.slope_full_deg = 0.5;
    p.material.fill(1.0);
    return p;
}

}  // namespace

VIPER_TEST("terrain: surface on a grid matches it point by point, bit for bit") {
    const terrain::Surface surface(theatre(), everywhere());
    const double starts[][2] = {
        {36.248, -115.048}, {36.2265, -115.0335}, {36.256, -115.056}, {36.2401, -115.0249}};
    int with_detail = 0;
    for (const auto& st : starts) {
        for (const double step : {3e-6, 7.3e-5, 4e-4}) {
            for (const int max_level : {15, 12}) {
                for (const double min_wl : {0.0, 10.0}) {
                    std::vector<double> lats(23);
                    std::vector<double> lons(29);
                    for (std::size_t j = 0; j < lats.size(); ++j) {
                        lats[j] = st[0] - static_cast<double>(j) * step;
                    }
                    for (std::size_t i = 0; i < lons.size(); ++i) {
                        lons[i] = st[1] + static_cast<double>(i) * step;
                    }
                    std::vector<double> out(lats.size() * lons.size());
                    std::vector<double> mask(out.size());
                    surface.grid(lats, lons, max_level, min_wl, out, mask);
                    int same = 0;
                    for (std::size_t j = 0; j < lats.size(); ++j) {
                        for (std::size_t i = 0; i < lons.size(); ++i) {
                            const auto h = surface.height(lats[j], lons[i], max_level, min_wl);
                            const double g = out[j * lons.size() + i];
                            const double m = surface.mask(lats[j], lons[i]);
                            if ((h ? (g == *h) : std::isnan(g)) && m == mask[j * lons.size() + i]) {
                                ++same;
                            }
                            with_detail += surface.detail(lats[j], lons[i], min_wl) != 0.0 ? 1 : 0;
                        }
                    }
                    CHECK(same == static_cast<int>(lats.size() * lons.size()));
                }
            }
        }
    }
    CHECK(with_detail > 1000);
}

VIPER_TEST("terrain: point queries match one-point grids next to tile edges, bit for bit") {
    // height() and mask() read a point's posts straight from its tile when
    // they all lie inside it, and post by post otherwise; a one-point grid
    // always goes post by post. Points on every post offset near a tile's
    // edges (and in its middle) on each level must agree exactly.
    const terrain::Surface surface(theatre(), everywhere());
    const terrain::Theatre& th = theatre();
    int checked = 0;
    for (const terrain::TileRect& r : th.height_rects()) {
        const double span = terrain::span_deg(static_cast<int>(r.z));
        const double post = span / terrain::kCells;
        for (const int c :
             {0, 1, 2, 128, terrain::kCells - 3, terrain::kCells - 2, terrain::kCells - 1}) {
            for (const double f : {0.0, 0.37, 0.999}) {
                // Along the tile range's first row of tiles and first column.
                const double lon = (r.x0 + 1) * span - 180.0 + (c + f) * post;
                const double lat = 90.0 - r.y0 * span - (c + 0.61 * f + 0.2) * post;
                for (const int max_level : {31, static_cast<int>(r.z)}) {
                    const std::array<double, 1> la{lat};
                    const std::array<double, 1> lo{lon};
                    std::array<double, 1> g{};
                    std::array<double, 1> m{};
                    surface.grid(la, lo, max_level, 0.0, g, m);
                    const auto h = surface.height(lat, lon, max_level);
                    CHECK(h ? (*h == g[0]) : std::isnan(g[0]));
                    CHECK(surface.mask(lat, lon) == m[0]);
                    std::array<double, 1> b{};
                    surface.base().grid(la, lo, max_level, b);
                    const auto hb = surface.base().height(lat, lon, max_level);
                    CHECK(hb ? (*hb == b[0]) : std::isnan(b[0]));
                    ++checked;
                }
            }
        }
    }
    CHECK(checked > 100);
}

VIPER_TEST("terrain: detail is bounded, averages out and stays off runways") {
    const terrain::Surface surface(theatre(), everywhere());
    double sum = 0.0;
    double worst = 0.0;
    int n = 0;
    for (int j = 0; j < 200; ++j) {
        for (int i = 0; i < 200; ++i) {
            const double lat = 36.2300 - j * 1.1e-4;
            const double lon = -115.0700 + i * 1.3e-4;
            const double d = surface.detail(lat, lon);
            const double m = surface.mask(lat, lon);
            CHECK(m >= 0.0 && m <= 1.0);
            CHECK(std::abs(d) <= surface.params().amplitude_m * m + 1e-12);
            sum += d;
            worst = std::max(worst, std::abs(d));
            ++n;
        }
    }
    std::printf("  detail: mean %.3f m, largest %.2f m over %d points\n", sum / n, worst, n);
    CHECK(std::abs(sum / n) < 0.1 * surface.params().amplitude_m);
    CHECK(worst > 0.3 * surface.params().amplitude_m);

    // With the shipped rules the runway and the gentle ground around Nellis
    // get no detail at all.
    const terrain::Surface shipped(theatre());
    int zero = 0;
    for (int i = 0; i <= 100; ++i) {
        const double t = i / 100.0;
        const double lat = 36.2267 + t * (36.2476 - 36.2267);
        const double lon = -115.0468 + t * (-115.0242 + 115.0468);
        zero += shipped.detail(lat, lon) == 0.0 ? 1 : 0;
    }
    CHECK(zero == 101);
}

VIPER_TEST("terrain: drawn heights meet the sim's ground within 0.25 m") {
    // The renderer's finest nodes sample S every 0.3 m (level 18) and
    // interpolate bilinearly between samples; the sim evaluates S exactly.
    terrain::EnvironmentService env(theatre(), everywhere());
    env.use_runway_surfaces(false);
    const terrain::Surface& s = env.surface();
    const double step = terrain::span_deg(18) / 256.0;
    std::uint64_t state = 12345;
    const auto rnd = [&] {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(state >> 11U) * 0x1.0p-53;
    };
    double worst = 0.0;
    int n = 0;
    for (int k = 0; k < 10000; ++k) {
        const terrain::Theatre& th = theatre();
        const double lat0 = th.south() + 1e-3 + rnd() * (th.north() - th.south() - 2e-3);
        const double lon0 = th.west() + 1e-3 + rnd() * (th.east() - th.west() - 2e-3);
        // The sample cell around the point, on the renderer's global grid.
        const double gx = std::floor((lon0 + 180.0) / step);
        const double gy = std::floor((90.0 - lat0) / step);
        const double fu = (lon0 + 180.0) / step - gx;
        const double fv = (90.0 - lat0) / step - gy;
        const double w = -180.0 + gx * step;
        const double nn = 90.0 - gy * step;
        const std::vector<double> lats = {nn, nn - step};
        const std::vector<double> lons = {w, w + step};
        std::vector<double> q(4);
        s.grid(lats, lons, 31, 0.0, q);
        const double drawn =
            (1 - fv) * ((1 - fu) * q[0] + fu * q[1]) + fv * ((1 - fu) * q[2] + fu * q[3]);
        const double sim = env.height(deg(lat0), deg(lon0));
        worst = std::max(worst, std::abs(drawn - sim));
        ++n;
    }
    std::printf("  %d points, worst drawn-to-sim difference %.3f m\n", n, worst);
    CHECK(worst <= 0.25);
}

namespace {

// Writes a format-2 copy of a format-1 theatre (what tools/terrain/pack.py
// does): one pack per height level, the index header set to version 2.
bool pack_copy(const std::filesystem::path& src, const std::filesystem::path& dst) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::remove_all(dst, ec);
    if (!fs::create_directories(dst / "height", ec)) {
        return false;
    }
    for (const char* f : {"geoid.vgd", "manifest.json"}) {
        if (!fs::copy_file(src / f, dst / f, ec)) {
            return false;
        }
    }
    std::ifstream in(src / "theatre.vtx");
    std::ofstream out(dst / "theatre.vtx");
    std::string line;
    while (std::getline(in, line)) {
        out << (line.rfind("viper-theatre ", 0) == 0 ? "viper-theatre 2" : line) << '\n';
    }
    for (const auto& zdir : fs::directory_iterator(src / "height")) {
        if (!zdir.is_directory()) {
            continue;
        }
        const auto z = static_cast<std::uint32_t>(std::stoul(zdir.path().filename().string()));
        struct Tile {
            std::uint32_t x, y;
            std::vector<std::uint8_t> bytes;
        };
        std::vector<Tile> tiles;
        for (const auto& f : fs::recursive_directory_iterator(zdir.path())) {
            if (f.is_regular_file() && f.path().extension() == ".vht") {
                Tile t{static_cast<std::uint32_t>(
                           std::stoul(f.path().parent_path().filename().string())),
                       static_cast<std::uint32_t>(std::stoul(f.path().stem().string())),
                       {}};
                if (!core::read_file(f.path(), t.bytes)) {
                    return false;
                }
                tiles.push_back(std::move(t));
            }
        }
        std::sort(tiles.begin(), tiles.end(),
                  [](const Tile& a, const Tile& b) { return a.x != b.x ? a.x < b.x : a.y < b.y; });
        core::ByteWriter w;
        for (const char c : {'V', 'P', 'K', '1'}) {
            w.put(static_cast<std::uint8_t>(c));
        }
        w.put(z);
        w.put(static_cast<std::uint32_t>(tiles.size()));
        w.put(std::uint32_t{0});
        std::uint64_t offset = 16 + 24 * tiles.size();
        for (const Tile& t : tiles) {
            w.put(t.x);
            w.put(t.y);
            w.put(offset);
            w.put(static_cast<std::uint64_t>(t.bytes.size()));
            offset += t.bytes.size();
        }
        for (const Tile& t : tiles) {
            w.put_bytes(t.bytes);
        }
        if (!core::write_file(dst / "height" / (std::to_string(z) + ".vpk"), w.bytes())) {
            return false;
        }
    }
    return true;
}

}  // namespace

VIPER_TEST("terrain: a packed theatre (format 2) reads the same tiles as format 1") {
    const auto src = std::filesystem::path(VIPER_DATA_DIR) / "terrain" / "nellis-test";
    const auto dst = std::filesystem::temp_directory_path() / "viper-test-packed-theatre";
    CHECK(pack_copy(src, dst));
    {  // closed before the copy is removed (Windows cannot delete open files)
        terrain::Theatre packed;
        std::string err;
        CHECK(packed.open(dst, err));
        CHECK(packed.format() == 2);
        const terrain::Theatre& loose = theatre();
        CHECK(loose.format() == 1);
        int tiles = 0;
        int same = 0;
        for (const terrain::TileRect& r : loose.height_rects()) {
            for (std::uint32_t y = r.y0; y <= r.y1; ++y) {
                for (std::uint32_t x = r.x0; x <= r.x1; ++x) {
                    const terrain::TileKey k{r.z, x, y};
                    const terrain::HeightTile* a = loose.height_tile(k);
                    const terrain::HeightTile* b = packed.height_tile(k);
                    ++tiles;
                    if (a != nullptr && b != nullptr && a->base == b->base &&
                        a->posts == b->posts && a->material == b->material) {
                        ++same;
                    }
                }
            }
        }
        std::printf("  %d of %d tiles identical\n", same, tiles);
        CHECK(tiles > 0 && same == tiles);
        // A tile outside the pack reads as missing, not as garbage.
        std::vector<std::uint8_t> bytes;
        CHECK(!packed.image_bytes({12, 0, 0}, bytes));
    }
    std::error_code ec;
    std::filesystem::remove_all(dst, ec);
}

VIPER_TEST("terrain: four tiles side by side keep their places, west to east and north to south") {
    // Tiles of 2 rows of 3 bytes: tile q's bytes are 10 q + 0..5.
    std::array<std::uint8_t, 24> out{};
    for (std::uint8_t q = 0; q < 4; ++q) {
        std::array<std::uint8_t, 6> tile{};
        for (std::uint8_t i = 0; i < 6; ++i) {
            tile[i] = static_cast<std::uint8_t>(10 * q + i);
        }
        terrain::place_quarter(tile, 3, q & 1U, q >> 1U, out);
    }
    const std::array<std::uint8_t, 24> want{0,  1,  2,  10, 11, 12, 3,  4,  5,  13, 14, 15,
                                            20, 21, 22, 30, 31, 32, 23, 24, 25, 33, 34, 35};
    CHECK(out == want);
}

VIPER_TEST("terrain: an image at half size is the mean of each four pixels, per channel") {
    // 4 x 4 pixels: red is the column, green ten times the row, blue 7.
    std::array<std::uint8_t, 48> image{};
    for (std::size_t i = 0; i < 16; ++i) {
        image[i * 3] = static_cast<std::uint8_t>(2 * (i % 4));
        image[(i * 3) + 1] = static_cast<std::uint8_t>(20 * (i / 4));
        image[(i * 3) + 2] = 7;
    }
    std::vector<std::uint8_t> half;
    terrain::halve_rgb(image, 2, half);
    CHECK((half == std::vector<std::uint8_t>{1, 10, 7, 5, 10, 7, 1, 50, 7, 5, 50, 7}));
}
