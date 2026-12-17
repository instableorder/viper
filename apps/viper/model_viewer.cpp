#include "model_viewer.hpp"

#include <viper/sim/geo.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>

namespace viper::app {
namespace {

constexpr double kDeg = 0.017453292519943295;
// Where the model hangs: over southern Nevada, 3 km above the ellipsoid
// (no terrain is loaded, so there is only sky around it).
constexpr double kLatDeg = 36.236;
constexpr double kLonDeg = -115.034;
constexpr double kHeightM = 3000.0;

constexpr double kStartAzimuthDeg = -35.0;  // front left, like --place-model
constexpr double kStartElevationDeg = 12.0;

// World matrix of every node (column-major, glTF-style) is needed only for the
// bounds, so a small helper over Model::world_matrix suffices.
void grow(std::array<double, 3>& lo, std::array<double, 3>& hi, const double p[3]) {
    for (int k = 0; k < 3; ++k) {
        lo[k] = std::min(lo[k], p[k]);
        hi[k] = std::max(hi[k], p[k]);
    }
}

}  // namespace

ModelViewer::ModelViewer(const asset::Model& model, render::ModelId id) : id_(id) {
    constexpr double kBig = std::numeric_limits<double>::max();
    std::array<double, 3> lo{kBig, kBig, kBig};
    std::array<double, 3> hi{-kBig, -kBig, -kBig};
    std::size_t drawn_nodes = 0;
    for (std::size_t i = 0; i < model.nodes.size(); ++i) {
        const asset::Node& n = model.nodes[i];
        if (n.role == asset::NodeRole::hinge || n.role == asset::NodeRole::slide) {
            parts_.push_back(
                {static_cast<std::uint32_t>(i), n.name, n.role == asset::NodeRole::slide, 0.0});
        }
        if (n.mesh < 0 || n.lod > 0) {
            continue;
        }
        ++drawn_nodes;
        const auto m = model.world_matrix(static_cast<int>(i));
        for (const asset::Primitive& prim :
             model.meshes[static_cast<std::size_t>(n.mesh)].primitives) {
            // Bounds over the vertices of every primitive (cheap enough at load).
            for (std::size_t v = 0; v + 2 < prim.positions.size(); v += 3) {
                const double x = prim.positions[v], y = prim.positions[v + 1],
                             z = prim.positions[v + 2];
                const double p[3] = {m[0] * x + m[4] * y + m[8] * z + m[12],
                                     m[1] * x + m[5] * y + m[9] * z + m[13],
                                     m[2] * x + m[6] * y + m[10] * z + m[14]};
                grow(lo, hi, p);
            }
        }
    }
    if (drawn_nodes == 0) {
        lo = {-5.0, -5.0, -2.0};
        hi = {5.0, 5.0, 2.0};
    }
    double diag = 0.0;
    for (int k = 0; k < 3; ++k) {
        centre_[static_cast<std::size_t>(k)] =
            0.5 * (lo[static_cast<std::size_t>(k)] + hi[static_cast<std::size_t>(k)]);
        const double e = hi[static_cast<std::size_t>(k)] - lo[static_cast<std::size_t>(k)];
        diag += e * e;
    }
    extent_ = std::max(std::sqrt(diag), 0.1);
    summary_ = std::format(
        "{} nodes, {} meshes, {} materials, {} triangles; extent x {:.2f}..{:.2f} y {:.2f}..{:.2f} "
        "z {:.2f}..{:.2f} m (body axes); {} moving parts",
        model.nodes.size(), model.meshes.size(), model.materials.size(), model.triangle_count(),
        lo[0], hi[0], lo[1], hi[1], lo[2], hi[2], parts_.size());
    home();
}

void ModelViewer::home() {
    azimuth_ = kStartAzimuthDeg;
    elevation_ = kStartElevationDeg;
    distance_ = 1.1 * extent_;
}

void ModelViewer::orbit(double dx_px, double dy_px) {
    azimuth_ += dx_px * 0.3;
    elevation_ = std::clamp(elevation_ + dy_px * 0.3, -89.0, 89.0);
    azimuth_ = std::remainder(azimuth_, 360.0);
}

void ModelViewer::zoom(double steps) {
    distance_ = std::clamp(distance_ * std::pow(0.85, steps), 0.05 * extent_, 40.0 * extent_);
}

void ModelViewer::select(int direction) {
    if (parts_.empty()) {
        return;
    }
    const auto n = static_cast<int>(parts_.size());
    selected_ = static_cast<std::size_t>((static_cast<int>(selected_) + direction % n + n) % n);
}

void ModelViewer::nudge(double steps) {
    if (parts_.empty()) {
        return;
    }
    Part& p = parts_[selected_];
    p.value = std::clamp(p.value + steps * (p.slide ? 0.01 : 1.0), p.slide ? -2.0 : -180.0,
                         p.slide ? 2.0 : 180.0);
}

void ModelViewer::reset_poses() {
    for (Part& p : parts_) {
        p.value = 0.0;
    }
}

FreeCamera ModelViewer::camera() const {
    const sim::geo::Geodetic g0{sim::degrees(kLatDeg), sim::degrees(kLonDeg),
                                sim::metres(kHeightM)};
    const sim::Vec3 origin = sim::geo::to_ecef(g0);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g0.latitude, g0.longitude);
    // Body axes are NED here (nose north). Direction from the target to the
    // camera: azimuth from the nose (right wing positive), elevation up.
    const double az = azimuth_ * kDeg, el = elevation_ * kDeg;
    const std::array<double, 3> dir{std::cos(el) * std::cos(az), std::cos(el) * std::sin(az),
                                    -std::sin(el)};
    const std::array<double, 3> at{centre_[0] + dir[0] * distance_, centre_[1] + dir[1] * distance_,
                                   centre_[2] + dir[2] * distance_};
    const sim::Vec3 eye = origin + ned.north * at[0] + ned.east * at[1] + ned.down * at[2];
    const sim::geo::Geodetic g = sim::geo::to_geodetic(eye);
    FreeCamera c;
    c.lat_deg = g.latitude.si() / kDeg;
    c.lon_deg = g.longitude.si() / kDeg;
    c.alt_ft = (g.height.si() + 30.0) / 0.3048;  // view.cpp subtracts 30 m
    // Look back at the target; the NED frame at the camera differs from the
    // one at the model by well under a degree at these distances.
    c.heading_deg = std::atan2(-dir[1], -dir[0]) / kDeg;
    c.pitch_deg = -elevation_;
    return c;
}

render::ModelInstance ModelViewer::instance() const {
    const sim::geo::Geodetic g0{sim::degrees(kLatDeg), sim::degrees(kLonDeg),
                                sim::metres(kHeightM)};
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g0.latitude, g0.longitude);
    render::ModelInstance inst;
    inst.model = id_;
    inst.position = sim::geo::to_ecef(g0);
    inst.body_to_ecef = render::Mat3d{{ned.north, ned.east, ned.down}}.transposed();
    for (const Part& p : parts_) {
        if (p.value != 0.0) {
            inst.poses.push_back({p.node, static_cast<float>(p.slide ? p.value : p.value * kDeg)});
        }
    }
    return inst;
}

std::string ModelViewer::selected_text() const {
    if (parts_.empty()) {
        return {};
    }
    const Part& p = parts_[selected_];
    return std::format("{} ({}/{})  {:.2f} {}", p.name, selected_ + 1, parts_.size(), p.value,
                       p.slide ? "m" : "deg");
}

}  // namespace viper::app
