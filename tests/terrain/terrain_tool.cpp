// viper_terrain (target viper_terrain_tool): inspect a baked theatre, time the queries, check
// survey points.
//
//   viper_terrain <theatre-dir> info
//   viper_terrain <theatre-dir> at <lat_deg> <lon_deg>
//   viper_terrain <theatre-dir> bench
//   viper_terrain <theatre-dir> survey <points.csv>
//
// The survey file has lines "name,lat_deg,lon_deg,elevation_ft,tolerance_m";
// the check passes when every point's terrain height above mean sea level is
// within its tolerance (Phase 1 M4 acceptance: 3 m near Nellis, 10 m elsewhere).
// This tool may read the wall clock: it times the sim queries from outside.
#include <viper/sim/geo.hpp>
#include <viper/terrain/service.hpp>
#include <viper/terrain/surface.hpp>
#include <viper/terrain/theatre.hpp>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <span>
#include <sstream>
#include <string>
#include <vector>

using namespace viper;
namespace geo = sim::geo;

namespace {

int info(const terrain::Theatre& t) {
    std::printf("theatre %s: %.4f..%.4f N, %.4f..%.4f E, sim level %d, heights %.1f..%.1f m\n",
                t.name().c_str(), t.south(), t.north(), t.west(), t.east(), t.sim_level(),
                t.min_height(), t.max_height());
    for (const auto& r : t.height_rects()) {
        std::printf("  level %2u: x %u..%u, y %u..%u (%u tiles)\n", r.z, r.x0, r.x1, r.y0, r.y1,
                    (r.x1 - r.x0 + 1) * (r.y1 - r.y0 + 1));
    }
    for (const auto& s : t.sources()) {
        std::printf("  source %d: %s (%s)\n", s.id, s.title.c_str(), s.licence.c_str());
    }
    return 0;
}

int at(const terrain::EnvironmentService& env, double lat, double lon) {
    const auto s = env.ground(sim::degrees(lat), sim::degrees(lon));
    const double n = env.geoid_undulation(sim::degrees(lat), sim::degrees(lon));
    std::printf("%.7f %.7f: ellipsoid %.3f m, geoid %.3f m, MSL %.3f m (%.1f ft), level %d, %s\n",
                lat, lon, s.height, n, s.height - n, (s.height - n) / 0.3048, s.level,
                std::string(terrain::material_name(s.material)).c_str());
    return s.in_theatre() ? 0 : 1;
}

int bench(terrain::Theatre& t, const terrain::EnvironmentService& env) {
    using clock = std::chrono::steady_clock;
    t.set_cache_capacity(16384);  // hold every tile the runs touch
    const double lat0 = 0.5 * (t.south() + t.north());
    const double lon0 = 0.5 * (t.west() + t.east());
    const double dlat = 0.4 * (t.north() - t.south());
    const double dlon = 0.4 * (t.east() - t.west());
    // Points along a flight path (sim-like locality), tiles warmed first.
    constexpr int kN = 200000;
    std::vector<sim::Vec3> pts;
    std::vector<std::pair<double, double>> ll;
    for (int i = 0; i < kN; ++i) {
        const double a = static_cast<double>(i) / kN;
        const double lat = lat0 + dlat * std::sin(6.2831853 * a);
        const double lon = lon0 + dlon * std::sin(4.0 * 6.2831853 * a);
        ll.emplace_back(lat, lon);
        pts.push_back(geo::to_ecef({sim::degrees(lat), sim::degrees(lon), sim::metres(1500.0)}));
    }
    double sink = 0.0;
    for (const auto& [la, lo] : ll) {
        sink += env.height(sim::degrees(la), sim::degrees(lo));
    }
    auto t0 = clock::now();
    for (const auto& [la, lo] : ll) {
        sink += env.height(sim::degrees(la), sim::degrees(lo));
    }
    auto t1 = clock::now();
    sim::Vec3 up;
    for (const auto& p : pts) {
        sink += env.height_above(p, up);
    }
    auto t2 = clock::now();
    const double ns_ll = std::chrono::duration<double, std::nano>(t1 - t0).count() / kN;
    const double ns_ecef = std::chrono::duration<double, std::nano>(t2 - t1).count() / kN;

    // 20 km rays: level at 300 m above the start point, and 3 degrees down.
    // The first pass loads the tiles (as the sim's prefetch would), the
    // second is timed.
    constexpr int kRays = 2000;
    const auto rays = [&] {
        int n = 0;
        for (int i = 0; i < kRays; ++i) {
            const auto& [la, lo] = ll[static_cast<std::size_t>(i) * (kN / kRays)];
            const double h = env.height(sim::degrees(la), sim::degrees(lo));
            const auto f = geo::ned_frame(sim::degrees(la), sim::degrees(lo));
            const sim::Vec3 o =
                geo::to_ecef({sim::degrees(la), sim::degrees(lo), sim::metres(h + 300.0)});
            const double az = 0.1 * i;
            const sim::Vec3 horiz = f.north * std::cos(az) + f.east * std::sin(az);
            const sim::Vec3 dir = (i % 2 == 0) ? horiz : horiz + f.down * 0.0524;
            n += env.raycast(o, dir, 20000.0).hit ? 1 : 0;
        }
        return n;
    };
    const std::uint64_t loaded0 = t.tiles_loaded();
    const auto tc = clock::now();
    const int cold_hits = rays();
    const auto tc1 = clock::now();
    const std::uint64_t cold = t.tiles_loaded() - loaded0;
    auto t3 = clock::now();
    const int hits = rays();
    auto t4 = clock::now();
    const double us_ray = std::chrono::duration<double, std::micro>(t4 - t3).count() / kRays;
    std::printf("height(lat, lon):      %8.1f ns per query\n", ns_ll);
    std::printf("height_above(ECEF):    %8.1f ns per query (with normal)\n", ns_ecef);
    std::printf("raycast 20 km:         %8.2f us per ray (%d of %d hit)\n", us_ray, hits, kRays);
    if (cold_hits != hits) {
        std::fprintf(stderr, "cold and warm passes disagree: %d vs %d hits\n", cold_hits, hits);
        return 1;
    }
    if (cold > 0) {
        std::printf(
            "tile load (cold pass): %8.2f ms per tile, %llu tiles\n",
            std::chrono::duration<double, std::milli>(tc1 - tc).count() / static_cast<double>(cold),
            static_cast<unsigned long long>(cold));
    }
    // Renderer node grids (259 x 259 samples of S, as build_node asks for
    // them) at the theatre's middle, per level: the cost of a node's heights.
    {
        const terrain::Surface& surface = env.surface();
        constexpr std::size_t kH = 259;
        std::vector<double> lats(kH);
        std::vector<double> lons(kH);
        std::vector<double> h(kH * kH);
        std::vector<double> m(kH * kH);
        for (int z = 8; z <= 18; z += 2) {
            const double span = 360.0 / static_cast<double>(1U << static_cast<unsigned>(z));
            const double step = span / static_cast<double>(kH - 3);
            for (std::size_t j = 0; j < kH; ++j) {
                lats[j] = lat0 - static_cast<double>(j) * step;
                lons[j] = lon0 + static_cast<double>(j) * step;
            }
            const bool with_mask = z >= t.sim_level();
            const double min_wl = 4.0 * step * 111320.0;
            surface.grid(lats, lons, z, min_wl, h,
                         with_mask ? std::span<double>{m} : std::span<double>{});
            const auto g0 = clock::now();
            surface.grid(lats, lons, z, min_wl, h,
                         with_mask ? std::span<double>{m} : std::span<double>{});
            const auto g1 = clock::now();
            surface.base().grid(lats, lons, z, h);
            const auto g2 = clock::now();
            sink += h[kH * kH / 2];
            std::printf("node grid level %2d:    %8.2f ms (base alone %.2f ms)%s\n", z,
                        std::chrono::duration<double, std::milli>(g1 - g0).count(),
                        std::chrono::duration<double, std::milli>(g2 - g1).count(),
                        with_mask ? ", with mask" : "");
        }
    }
    std::printf("tiles loaded: %llu (sink %.1f)\n",
                static_cast<unsigned long long>(t.tiles_loaded()), sink * 0.0);
    return 0;
}

int survey(const terrain::EnvironmentService& env, const char* path) {
    std::ifstream in(path);
    if (!in) {
        std::fprintf(stderr, "cannot read %s\n", path);
        return 2;
    }
    std::string line;
    int n = 0, bad = 0;
    std::printf("%-22s %12s %12s %9s %7s  %s\n", "point", "published ft", "terrain ft", "error m",
                "tol m", "level");
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::istringstream ls(line);
        std::string name, f;
        std::vector<double> v;
        std::getline(ls, name, ',');
        while (std::getline(ls, f, ',')) {
            v.push_back(std::stod(f));
        }
        if (v.size() < 4) {
            continue;
        }
        const auto lat = sim::degrees(v[0]);
        const auto lon = sim::degrees(v[1]);
        const auto s = env.ground(lat, lon);
        const double msl = env.elevation_msl(lat, lon);
        const double err = msl - v[2] * 0.3048;
        const bool ok = s.in_theatre() && std::abs(err) <= v[3];
        std::printf("%-22s %12.1f %12.1f %+9.2f %7.1f  %d %s\n", name.c_str(), v[2], msl / 0.3048,
                    err, v[3], s.level, ok ? "" : "FAIL");
        ++n;
        bad += ok ? 0 : 1;
    }
    std::printf("%d points, %d outside tolerance\n", n, bad);
    return bad == 0 && n > 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr, "usage: %s <theatre-dir> info|at <lat> <lon>|bench|survey <csv>\n",
                     argv[0]);
        return 2;
    }
    terrain::Theatre t;
    std::string err;
    if (!t.open(argv[1], err)) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 2;
    }
    const terrain::EnvironmentService env(t);
    const std::string cmd = argv[2];
    if (cmd == "info") {
        return info(t);
    }
    if (cmd == "at" && argc >= 5) {
        return at(env, std::stod(argv[3]), std::stod(argv[4]));
    }
    if (cmd == "bench") {
        return bench(t, env);
    }
    if (cmd == "survey" && argc >= 4) {
        return survey(env, argv[3]);
    }
    std::fprintf(stderr, "unknown command\n");
    return 2;
}
