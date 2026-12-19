// The environment service (DR-12): every sim query against the ground goes
// through here, never through the renderer.
//
// The ground is the surface function S = B + D (terrain::Surface): a
// Catmull-Rom surface through the posts of the finest sim level baked at a
// point (the level-12 theatre grid, or a finer detail level such as the
// 1 m-sourced Nellis area), plus bounded detail on steep rough ground. The
// renderer draws the same function. All arithmetic is IEEE double with
// core::dm trig, so results are bit-identical for the same theatre files on
// the same build.
#pragma once

#include <viper/sim/geo.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/vec.hpp>
#include <viper/terrain/material.hpp>
#include <viper/terrain/surface.hpp>
#include <viper/terrain/theatre.hpp>

#include <vector>

namespace viper::terrain {

using sim::Vec3;

struct GroundSample {
    double height = 0.0;  // metres above the WGS-84 ellipsoid
    Vec3 normal;          // ECEF unit vector, up out of the ground
    Material material = Material::Unknown;
    int level = -1;  // tile level used; -1 outside the theatre
    [[nodiscard]] bool in_theatre() const noexcept { return level >= 0; }
};

struct RayHit {
    bool hit = false;
    double distance = 0.0;  // metres along the ray
    Vec3 point;             // ECEF
    Vec3 normal;            // ECEF
    Material material = Material::Unknown;
};

class EnvironmentService final : public sim::Ground {
public:
    // Rebuilds the theatre's runway surfaces (Theatre::runways()) exactly.
    explicit EnvironmentService(const Theatre& theatre, const DetailParams& detail = {});

    // Runway surfaces on (default) or off: off gives the stored, quantized
    // heights everywhere (for checks against the bake's own reader).
    void use_runway_surfaces(bool on) noexcept { runways_on_ = on; }
    [[nodiscard]] std::size_t runway_count() const noexcept { return runways_.size(); }

    // sim::Ground: height of an ECEF point above the terrain (vertical, along
    // the ellipsoid normal) and the terrain normal under it. Outside the
    // theatre the ground is the ellipsoid itself.
    [[nodiscard]] double height_above(const Vec3& ecef, Vec3& up_ecef) const override;

    // Ground at a geodetic position: height, normal, material.
    [[nodiscard]] GroundSample ground(sim::Angle latitude, sim::Angle longitude) const;
    // Height only (cheapest query), metres above the ellipsoid; 0 outside.
    [[nodiscard]] double height(sim::Angle latitude, sim::Angle longitude) const;
    // Mean sea level above the ellipsoid (geoid undulation N), metres.
    [[nodiscard]] double geoid_undulation(sim::Angle latitude, sim::Angle longitude) const;
    // Terrain height above mean sea level, metres.
    [[nodiscard]] double elevation_msl(sim::Angle latitude, sim::Angle longitude) const;

    // First intersection of a straight ECEF ray with the terrain within
    // max_distance metres. direction need not be normalized. Features
    // narrower than half a post spacing (the finer detail octaves among
    // them) can be stepped over.
    [[nodiscard]] RayHit raycast(const Vec3& origin, const Vec3& direction,
                                 double max_distance) const;
    // True if the straight segment between two ECEF points clears the
    // terrain (no curvature bending: sensors add refraction on top, DR-03).
    [[nodiscard]] bool line_of_sight(const Vec3& a, const Vec3& b) const override;
    // The material under an ECEF point, as the sim's coarser surface kind.
    [[nodiscard]] sim::SurfaceKind surface_kind(const Vec3& ecef) const override;

    // Load every sim tile within radius_m of a point (saves time, changes no
    // result).
    void prefetch(sim::Angle latitude, sim::Angle longitude, double radius_m) const;

    [[nodiscard]] const Theatre& theatre() const noexcept { return *theatre_; }
    [[nodiscard]] const Surface& surface() const noexcept { return surface_; }

private:
    struct Cell {
        const HeightTile* tile = nullptr;
        int level = -1;
        int row = 0, col = 0;   // cell
        double fu = 0, fv = 0;  // position in the cell: east, south, 0..1
    };
    [[nodiscard]] bool locate(double lat_deg, double lon_deg, Cell& c) const;
    // S at a point known to be in the theatre (locate() succeeded).
    [[nodiscard]] double surface_deg(double lat_deg, double lon_deg) const;
    // The tile at level z under a point (nullptr if not baked), and the
    // point's position in it (0..1 east and south).
    [[nodiscard]] const HeightTile* tile_at(int z, double lat_deg, double lon_deg, double& fx,
                                            double& fy) const;
    [[nodiscard]] static TileKey key_at(int z, double lat_deg, double lon_deg) noexcept;
    [[nodiscard]] double height_deg(double lat_deg, double lon_deg) const;

    // A runway surface as the bake built it, in a local tangent plane at the
    // runway midpoint (see RunwayInfo).
    struct RunwaySurface {
        double lat_m = 0, lon_m = 0;  // midpoint, degrees
        double m_lat = 0, m_lon = 0;  // metres per degree
        double e1 = 0, n1 = 0;        // threshold 1, metres from the midpoint
        double ue = 0, un = 0;        // unit vector along the runway
        double length = 0;
        double h1 = 0, h2 = 0;  // threshold heights above the ellipsoid
        double half = 0, shoulder = 0, overrun = 0, blend = 0;
        double south = 0, north = 0, west = 0, east = 0;  // where the weight can be > 0
    };
    // Blends the runway surfaces into a terrain height (and normal, if given)
    // at a point; returns the new height.
    double apply_runways(double lat_deg, double lon_deg, double h, sim::Vec3* normal,
                         const sim::geo::NedFrame* frame) const;

    const Theatre* theatre_;
    Surface surface_;
    // Metres a height bound must be raised by to bound S: the detail
    // amplitude plus the Catmull-Rom overshoot over the posts.
    double bound_margin_ = 0.0;
    std::vector<RunwaySurface> runways_;
    bool runways_on_ = true;
};

}  // namespace viper::terrain
