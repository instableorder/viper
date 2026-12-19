#include <viper/core/dmath.hpp>
#include <viper/terrain/service.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace viper::terrain {

namespace dm = core::dm;
namespace geo = sim::geo;

namespace {

constexpr double kRadToDeg = 180.0 / dm::kPi;
constexpr double kDegToRad = dm::kPi / 180.0;

constexpr double kFt = 0.3048;

}  // namespace

EnvironmentService::EnvironmentService(const Theatre& theatre, const DetailParams& detail)
    : theatre_(&theatre), surface_(theatre, detail) {
    // Catmull-Rom on a 4x4 patch can exceed its highest post by at most
    // 0.28 of the patch's height range (the negative weights peak at the
    // cell middle: 2 * 0.125 * 1.125). On slopes up to 70 degrees the range
    // over three post spacings is about 2.75 spacings, so 0.77 spacings of
    // the coarsest sim level covers every level; plus the detail amplitude
    // and a quarter metre for rounding.
    {
        constexpr double kMinRadius = geo::kSemiMajor * (1.0 - geo::kE2);
        const double spacing = span_deg(theatre.sim_level()) / kCells * kDegToRad * kMinRadius;
        bound_margin_ = 0.25 + std::max(detail.amplitude_m, 0.0) + 0.77 * spacing;
    }
    // The same construction as tools/terrain/viper_terrain/airfields.py.
    for (const RunwayInfo& r : theatre.runways()) {
        RunwaySurface rs;
        rs.lat_m = 0.5 * (r.lat[0] + r.lat[1]);
        rs.lon_m = 0.5 * (r.lon[0] + r.lon[1]);
        const double sl = dm::sin(rs.lat_m * kDegToRad);
        const double w = std::sqrt(1.0 - geo::kE2 * sl * sl);
        rs.m_lat = kDegToRad * geo::kSemiMajor * (1.0 - geo::kE2) / (w * w * w);
        rs.m_lon = kDegToRad * geo::kSemiMajor / w * dm::cos(rs.lat_m * kDegToRad);
        rs.e1 = (r.lon[0] - rs.lon_m) * rs.m_lon;
        rs.n1 = (r.lat[0] - rs.lat_m) * rs.m_lat;
        const double e2 = (r.lon[1] - rs.lon_m) * rs.m_lon;
        const double n2 = (r.lat[1] - rs.lat_m) * rs.m_lat;
        rs.length = std::sqrt((e2 - rs.e1) * (e2 - rs.e1) + (n2 - rs.n1) * (n2 - rs.n1));
        if (!(rs.length > 1.0) || !(r.width_ft > 0.0)) {
            continue;
        }
        rs.ue = (e2 - rs.e1) / rs.length;
        rs.un = (n2 - rs.n1) / rs.length;
        rs.h1 = r.elev_ft[0] * kFt + theatre.geoid().undulation(r.lat[0], r.lon[0]);
        rs.h2 = r.elev_ft[1] * kFt + theatre.geoid().undulation(r.lat[1], r.lon[1]);
        rs.half = 0.5 * r.width_ft * kFt;
        rs.shoulder = r.shoulder_m;
        rs.overrun = r.overrun_m;
        rs.blend = std::max(r.blend_m, 0.0);
        // Bounding box of the blend zone, with a metre to spare.
        const double reach = rs.overrun + rs.half + rs.shoulder + rs.blend + 1.0;
        rs.south = std::min(r.lat[0], r.lat[1]) - reach / rs.m_lat;
        rs.north = std::max(r.lat[0], r.lat[1]) + reach / rs.m_lat;
        rs.west = std::min(r.lon[0], r.lon[1]) - reach / rs.m_lon;
        rs.east = std::max(r.lon[0], r.lon[1]) + reach / rs.m_lon;
        runways_.push_back(rs);
    }
}

double EnvironmentService::apply_runways(double lat_deg, double lon_deg, double h,
                                         sim::Vec3* normal, const geo::NedFrame* frame) const {
    if (!runways_on_) {
        return h;
    }
    for (const RunwaySurface& r : runways_) {
        if (lat_deg < r.south || lat_deg > r.north || lon_deg < r.west || lon_deg > r.east) {
            continue;
        }
        const double e = (lon_deg - r.lon_m) * r.m_lon - r.e1;
        const double n = (lat_deg - r.lat_m) * r.m_lat - r.n1;
        const double along = e * r.ue + n * r.un;
        const double across = -e * r.un + n * r.ue;
        const double da =
            std::max(std::max(-r.overrun - along, along - (r.length + r.overrun)), 0.0);
        const double dc = std::max(std::abs(across) - (r.half + r.shoulder), 0.0);
        const double d = std::sqrt(da * da + dc * dc);
        const double x =
            r.blend > 0.0 ? std::clamp(1.0 - d / r.blend, 0.0, 1.0) : (d > 0.0 ? 0.0 : 1.0);
        const double w = x * x * (3.0 - 2.0 * x);
        if (!(w > 0.0)) {
            continue;
        }
        const double t = std::clamp(along / r.length, 0.0, 1.0);
        const double hs = r.h1 + t * (r.h2 - r.h1);
        h = w * hs + (1.0 - w) * h;
        if (normal != nullptr && frame != nullptr) {
            // Slope along the runway between the thresholds, level beyond them.
            const double slope = (along > 0.0 && along < r.length) ? (r.h2 - r.h1) / r.length : 0.0;
            const sim::Vec3 nr = sim::normalized(frame->north * (-slope * r.un) +
                                                 frame->east * (-slope * r.ue) - frame->down);
            *normal = sim::normalized(nr * w + *normal * (1.0 - w));
        }
    }
    return h;
}

bool EnvironmentService::locate(double lat_deg, double lon_deg, Cell& c) const {
    for (const int z : theatre_->sim_levels()) {
        const double span = span_deg(z);
        const double tx = (lon_deg + 180.0) / span;
        const double ty = (90.0 - lat_deg) / span;
        if (!(tx >= 0.0) || !(ty >= 0.0)) {
            continue;
        }
        const double fx = std::floor(tx);
        const double fy = std::floor(ty);
        const TileKey k{static_cast<std::uint32_t>(z), static_cast<std::uint32_t>(fx),
                        static_cast<std::uint32_t>(fy)};
        const HeightTile* t = theatre_->height_tile(k);
        if (t == nullptr) {
            continue;
        }
        const double u = (tx - fx) * kCells;
        const double v = (ty - fy) * kCells;
        const double cu = std::min(std::floor(u), static_cast<double>(kCells - 1));
        const double cv = std::min(std::floor(v), static_cast<double>(kCells - 1));
        c.tile = t;
        c.level = z;
        c.col = static_cast<int>(cu);
        c.row = static_cast<int>(cv);
        c.fu = u - cu;
        c.fv = v - cv;
        return true;
    }
    return false;
}

double EnvironmentService::surface_deg(double lat_deg, double lon_deg) const {
    return surface_.height(lat_deg, lon_deg).value_or(0.0);
}

double EnvironmentService::height(sim::Angle latitude, sim::Angle longitude) const {
    Cell c;
    const double lat_deg = latitude.si() * kRadToDeg;
    const double lon_deg = longitude.si() * kRadToDeg;
    if (!locate(lat_deg, lon_deg, c)) {
        return 0.0;
    }
    return apply_runways(lat_deg, lon_deg, surface_deg(lat_deg, lon_deg), nullptr, nullptr);
}

GroundSample EnvironmentService::ground(sim::Angle latitude, sim::Angle longitude) const {
    GroundSample s;
    const geo::NedFrame f = geo::ned_frame(latitude, longitude);
    Cell c;
    if (!locate(latitude.si() * kRadToDeg, longitude.si() * kRadToDeg, c)) {
        s.normal = -f.down;
        return s;
    }
    const double lat_deg = latitude.si() * kRadToDeg;
    const double lon_deg = longitude.si() * kRadToDeg;
    s.height = surface_deg(lat_deg, lon_deg);
    s.level = c.level;
    s.material = c.tile->material_at(c.row, c.col);

    // Normal from central differences of S half a metre to each side (the
    // shortest detail wavelength is several metres).
    const double sl = dm::sin(latitude.si());
    const double cl = dm::cos(latitude.si());
    const double w = std::sqrt(1.0 - geo::kE2 * sl * sl);
    const double n_radius = geo::kSemiMajor / w;
    const double m_radius = geo::kSemiMajor * (1.0 - geo::kE2) / (w * w * w);
    constexpr double kStep = 0.5;  // metres
    const double dlat = kStep / m_radius * kRadToDeg;
    const double dlon = kStep / (n_radius * std::max(cl, 1e-6)) * kRadToDeg;
    const double dh_dn =
        (surface_deg(lat_deg + dlat, lon_deg) - surface_deg(lat_deg - dlat, lon_deg)) /
        (2.0 * kStep);
    const double dh_de =
        (surface_deg(lat_deg, lon_deg + dlon) - surface_deg(lat_deg, lon_deg - dlon)) /
        (2.0 * kStep);
    s.normal = sim::normalized(f.north * (-dh_dn) + f.east * (-dh_de) - f.down);
    s.height = apply_runways(lat_deg, lon_deg, s.height, &s.normal, &f);
    return s;
}

double EnvironmentService::height_above(const Vec3& ecef, Vec3& up_ecef) const {
    const geo::Geodetic g = geo::to_geodetic(ecef);
    const GroundSample s = ground(g.latitude, g.longitude);
    up_ecef = s.normal;
    return g.height.si() - s.height;
}

double EnvironmentService::geoid_undulation(sim::Angle latitude, sim::Angle longitude) const {
    return theatre_->geoid().undulation(latitude.si() * kRadToDeg, longitude.si() * kRadToDeg);
}

double EnvironmentService::elevation_msl(sim::Angle latitude, sim::Angle longitude) const {
    return height(latitude, longitude) - geoid_undulation(latitude, longitude);
}

namespace {

// Geodetic position along a ray: Bowring's closed form with one step, which
// is within a millimetre of the iterative inverse for heights below 50 km,
// at a fraction of the cost (two atan2, no sin or cos). Also gives the
// local vertical without more trig.
struct RayPoint {
    double lat_deg, lon_deg, h;
    sim::Vec3 down;
};

RayPoint ray_point(const sim::Vec3& p) noexcept {
    constexpr double a = geo::kSemiMajor;
    constexpr double b = geo::kSemiMinor;
    constexpr double e2 = geo::kE2;
    constexpr double ep2 = e2 / (1.0 - e2);
    RayPoint r{};
    const double rho = std::sqrt(p.x * p.x + p.y * p.y);
    double cl = 0.0, sl = 0.0, co = 1.0, so = 0.0;
    if (rho < 1e-3) {
        sl = p.z >= 0.0 ? 1.0 : -1.0;
        r.lat_deg = 90.0 * sl;
        r.lon_deg = 0.0;
        r.h = std::abs(p.z) - b;
    } else {
        const double t = (p.z * a) / (rho * b);
        const double c = 1.0 / std::sqrt(1.0 + t * t);
        const double sn = t * c;
        const double num = p.z + ep2 * b * sn * sn * sn;
        const double den = rho - e2 * a * c * c * c;
        const double len = std::sqrt(num * num + den * den);
        sl = num / len;
        cl = den / len;
        co = p.x / rho;
        so = p.y / rho;
        r.lat_deg = dm::atan2(num, den) * kRadToDeg;
        r.lon_deg = dm::atan2(p.y, p.x) * kRadToDeg;
        r.h = rho * cl + p.z * sl - a * std::sqrt(1.0 - e2 * sl * sl);
    }
    r.down = {-cl * co, -cl * so, -sl};
    return r;
}

}  // namespace

TileKey EnvironmentService::key_at(int z, double lat_deg, double lon_deg) noexcept {
    const double span = span_deg(z);
    const double tx = std::max((lon_deg + 180.0) / span, 0.0);
    const double ty = std::max((90.0 - lat_deg) / span, 0.0);
    return {static_cast<std::uint32_t>(z), static_cast<std::uint32_t>(std::floor(tx)),
            static_cast<std::uint32_t>(std::floor(ty))};
}

const HeightTile* EnvironmentService::tile_at(int z, double lat_deg, double lon_deg, double& fx,
                                              double& fy) const {
    const double span = span_deg(z);
    const double tx = (lon_deg + 180.0) / span;
    const double ty = (90.0 - lat_deg) / span;
    if (!(tx >= 0.0) || !(ty >= 0.0)) {
        return nullptr;
    }
    const double x = std::floor(tx);
    const double y = std::floor(ty);
    const TileKey k{static_cast<std::uint32_t>(z), static_cast<std::uint32_t>(x),
                    static_cast<std::uint32_t>(y)};
    fx = tx - x;
    fy = ty - y;
    return theatre_->height_tile(k);
}

double EnvironmentService::height_deg(double lat_deg, double lon_deg) const {
    Cell c;
    return locate(lat_deg, lon_deg, c)
               ? apply_runways(lat_deg, lon_deg, surface_deg(lat_deg, lon_deg), nullptr, nullptr)
               : 0.0;
}

RayHit EnvironmentService::raycast(const Vec3& origin, const Vec3& direction,
                                   double max_distance) const {
    RayHit result;
    const double len = sim::norm(direction);
    if (!(len > 0.0) || !(max_distance > 0.0)) {
        return result;
    }
    const Vec3 d = direction / len;
    // Coarse to fine height bounds: the whole theatre, then for each sim
    // level a tile and a 16-cell block. Tile and block maxima are dilated by
    // one region on every side (and include finer levels), so a skip of at
    // most one region keeps the ray inside the area its bound covers. Region
    // sizes use lower bounds for the meridian radius and east-west extent.
    constexpr double kMinRadius = geo::kSemiMajor * (1.0 - geo::kE2);
    const double margin = bound_margin_;  // see the constructor
    std::vector<int> levels(theatre_->sim_levels().rbegin(), theatre_->sim_levels().rend());

    double t = 0.0;
    double prev_t = 0.0;  // last sample known to be above the ground
    bool at_end = false;
    const auto advance = [&](double step) {
        prev_t = t;
        t += step;
        if (t >= max_distance) {
            if (at_end) {
                return false;
            }
            t = max_distance;
            at_end = true;
        }
        return true;
    };
    for (;;) {
        const RayPoint rp = ray_point(origin + d * t);
        // The height of a straight line over the ellipsoid is convex in t, so
        // its current rate of climb bounds it from below further on.
        const double climb = -sim::dot(d, rp.down);
        const double cos_lat =
            std::max(std::sqrt(rp.down.x * rp.down.x + rp.down.y * rp.down.y), 1e-3);
        const auto skip = [&](double clear, double region) {
            return climb < 0.0 ? std::min(region, clear / -climb) : region;
        };

        double step = 0.0;
        const double theatre_clear = rp.h - theatre_->max_height() - margin;
        if (theatre_clear > 0.0) {
            if (climb >= 0.0) {
                return result;  // above all terrain and not descending
            }
            step = theatre_clear / -climb;
        }
        double fine_step =
            0.5 * span_deg(theatre_->sim_level()) / kCells * kDegToRad * kMinRadius * cos_lat;
        for (const int z : levels) {
            if (step > 0.0) {
                break;
            }
            double fx = 0.0, fy = 0.0;
            const HeightTile* tile = tile_at(z, rp.lat_deg, rp.lon_deg, fx, fy);
            if (tile == nullptr) {
                continue;
            }
            const double cell_m = span_deg(z) / kCells * kDegToRad * kMinRadius * cos_lat;
            fine_step = 0.5 * cell_m;
            const double tile_clear =
                rp.h - static_cast<double>(tile->tile_max) * kQuantum - margin;
            if (tile_clear > 0.0 && skip(tile_clear, cell_m * kCells) >= cell_m * kBlock) {
                step = skip(tile_clear, cell_m * kCells);
                break;
            }
            const int bc = std::min(static_cast<int>(fx * kBlocks), kBlocks - 1);
            const int br = std::min(static_cast<int>(fy * kBlocks), kBlocks - 1);
            const double block_clear = rp.h - tile->block_max_m(br, bc) - margin;
            if (block_clear > 0.0 && skip(block_clear, cell_m * kBlock) >= cell_m) {
                step = skip(block_clear, cell_m * kBlock);
                break;
            }
        }
        if (step == 0.0) {
            // Finer bounds inside the tile that supplies the surface here:
            // max over the 3x3 neighbourhood of 8-, 4- and 2-cell groups.
            Cell c;
            if (locate(rp.lat_deg, rp.lon_deg, c)) {
                const double cell_m = span_deg(c.level) / kCells * kDegToRad * kMinRadius * cos_lat;
                fine_step = 0.5 * cell_m;
                for (int m = 3; m >= 1 && step == 0.0; --m) {
                    const int n = kCells >> m;
                    const int gr = c.row >> m;
                    const int gc = c.col >> m;
                    if (gr == 0 || gc == 0 || gr == n - 1 || gc == n - 1) {
                        continue;  // the neighbourhood crosses the tile edge
                    }
                    double mx = -1e30;
                    for (int dr = -1; dr <= 1; ++dr) {
                        for (int dc = -1; dc <= 1; ++dc) {
                            mx = std::max(mx, c.tile->mip_max_m(m, gr + dr, gc + dc));
                        }
                    }
                    const double clear = rp.h - mx - margin;
                    const double region = cell_m * static_cast<double>(1 << m);
                    if (clear > 0.0 && skip(clear, region) >= fine_step) {
                        step = skip(clear, region);
                    }
                }
            }
        }
        if (step == 0.0 &&
            !theatre_->has_height_tile(key_at(theatre_->sim_level(), rp.lat_deg, rp.lon_deg))) {
            // Outside the theatre the ground is the ellipsoid; within one
            // base tile of it, the theatre's terrain may still be in reach.
            const TileKey k = key_at(theatre_->sim_level(), rp.lat_deg, rp.lon_deg);
            bool near_theatre = false;
            for (int dy = -1; dy <= 1 && !near_theatre; ++dy) {
                for (int dx = -1; dx <= 1 && !near_theatre; ++dx) {
                    const TileKey n{
                        k.z, static_cast<std::uint32_t>(static_cast<std::int64_t>(k.x) + dx),
                        static_cast<std::uint32_t>(static_cast<std::int64_t>(k.y) + dy)};
                    near_theatre = theatre_->has_height_tile(n);
                }
            }
            const double cell_m =
                span_deg(theatre_->sim_level()) / kCells * kDegToRad * kMinRadius * cos_lat;
            const double clear = rp.h - (near_theatre ? theatre_->max_height() : 0.0) - margin;
            if (clear > 0.0) {
                step = skip(clear, cell_m * kCells);
            }
        }
        if (step > 0.0) {
            if (!advance(std::max(step, fine_step))) {
                return result;
            }
            continue;
        }
        // Close to the ground: march at half a post spacing, then bisect.
        if (rp.h - height_deg(rp.lat_deg, rp.lon_deg) <= 0.0) {
            double lo = prev_t;
            double hi = t;
            for (int i = 0; i < 30 && hi - lo > 1e-3; ++i) {
                const double mid = 0.5 * (lo + hi);
                const RayPoint m = ray_point(origin + d * mid);
                if (m.h - height_deg(m.lat_deg, m.lon_deg) <= 0.0) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            result.hit = true;
            result.distance = hi;
            result.point = origin + d * hi;
            const RayPoint h = ray_point(result.point);
            const GroundSample s = ground(sim::degrees(h.lat_deg), sim::degrees(h.lon_deg));
            result.normal = s.normal;
            result.material = s.material;
            return result;
        }
        if (!advance(fine_step)) {
            return result;
        }
    }
}

bool EnvironmentService::line_of_sight(const Vec3& a, const Vec3& b) const {
    const Vec3 d = b - a;
    const double len = sim::norm(d);
    if (!(len > 0.0)) {
        return true;
    }
    return !raycast(a, d, len).hit;
}

sim::SurfaceKind EnvironmentService::surface_kind(const Vec3& ecef) const {
    const geo::Geodetic g = geo::to_geodetic(ecef);
    switch (ground(g.latitude, g.longitude).material) {
        case Material::Water:
        case Material::Wetland: return sim::SurfaceKind::Water;
        case Material::Runway:
        case Material::Paved: return sim::SurfaceKind::Paved;
        case Material::Built: return sim::SurfaceKind::Urban;
        case Material::Bare: return sim::SurfaceKind::Bare;
        case Material::Shrub:
        case Material::Grass:
        case Material::Crop:
        case Material::Trees: return sim::SurfaceKind::Vegetation;
        case Material::Snow: return sim::SurfaceKind::Snow;
        case Material::Unknown: break;
    }
    return sim::SurfaceKind::Unknown;
}

void EnvironmentService::prefetch(sim::Angle latitude, sim::Angle longitude,
                                  double radius_m) const {
    const double lat = latitude.si() * kRadToDeg;
    const double lon = longitude.si() * kRadToDeg;
    const double dlat = radius_m / (geo::kSemiMinor * kDegToRad);
    const double cl = std::max(dm::cos(latitude.si()), 0.01);
    const double dlon = dlat / cl;
    for (const int z : theatre_->sim_levels()) {
        const TileKey lo = key_at(z, lat + dlat, lon - dlon);
        const TileKey hi = key_at(z, lat - dlat, lon + dlon);
        for (std::uint32_t y = lo.y; y <= hi.y; ++y) {
            for (std::uint32_t x = lo.x; x <= hi.x; ++x) {
                const TileKey k{static_cast<std::uint32_t>(z), x, y};
                if (theatre_->has_height_tile(k)) {
                    (void)theatre_->height_tile(k);
                }
            }
        }
    }
}

}  // namespace viper::terrain
