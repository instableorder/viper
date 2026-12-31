#include "view.hpp"

#include <viper/displays/displays.hpp>
#include <viper/hud/hud.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <string>
#include <string_view>
#include <utility>

namespace viper::app {
namespace {

constexpr double kD2R = 0.017453292519943295;
// Of a height over the ellipsoid, what is below sea level (m; Nevada).
constexpr double kSeaLevel = -30.0;

// Camera axes (right, down, forward) for a look direction given by yaw
// (right +), pitch (up +) and roll about the line of sight, in a frame with
// x forward, y right, z down.
render::Mat3d look_axes(double yaw_deg, double pitch_deg, double roll_deg) {
    const double cy = std::cos(yaw_deg * kD2R), sy = std::sin(yaw_deg * kD2R);
    const double cp = std::cos(pitch_deg * kD2R), sp = std::sin(pitch_deg * kD2R);
    const double cr = std::cos(roll_deg * kD2R), sr = std::sin(roll_deg * kD2R);
    const sim::Vec3 fwd{cp * cy, cp * sy, -sp};
    const sim::Vec3 right0{-sy, cy, 0.0};
    const sim::Vec3 down0 = sim::cross(fwd, right0);
    const sim::Vec3 right = right0 * cr + down0 * sr;
    const sim::Vec3 down = down0 * cr - right0 * sr;
    return render::Mat3d{{right, down, fwd}};
}

// Rotate v by the unit quaternion q (x, y, z, w).
sim::Vec3 rotate(const std::array<double, 4>& q, const sim::Vec3& v) {
    const sim::Vec3 u{q[0], q[1], q[2]};
    const double w = q[3];
    const sim::Vec3 t = sim::cross(u, v) * 2.0;
    return v + t * w + sim::cross(u, t);
}

// OpenXR axes (x right, y up, z back) to body axes (x forward, y right, z down).
sim::Vec3 xr_to_body(const sim::Vec3& v) {
    return {-v.z, v.x, -v.y};
}

// Turn by -yaw about OpenXR's up axis (undo the seated origin's heading).
sim::Vec3 unyaw(const sim::Vec3& v, double yaw) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return {v.x * c - v.z * s, v.y, v.x * s + v.z * c};
}

sim::Vec3 vec(const std::array<double, 3>& a) {
    return {a[0], a[1], a[2]};
}

// The point between the eyes, facing where the left eye does, about OpenXR's up axis only.
xr::Pose level_head(const std::array<xr::EyeView, 2>& eyes) {
    xr::Pose head;
    for (std::size_t i = 0; i < 3; ++i) {
        head.position[i] = 0.5 * (eyes[0].pose.position[i] + eyes[1].pose.position[i]);
    }
    const sim::Vec3 fwd = rotate(eyes[0].pose.orientation, {0.0, 0.0, -1.0});
    const double yaw = std::atan2(-fwd.x, -fwd.z);
    head.orientation = {0.0, std::sin(yaw * 0.5), 0.0, std::cos(yaw * 0.5)};
    return head;
}

render::DisplayPicture picture(std::string name, const displays::Picture& p, VkExtent2D pixels,
                               float line_px, float luminance) {
    render::DisplayPicture out;
    out.name = std::move(name);
    out.pixels = pixels;
    out.extent = {static_cast<float>(p.width), static_cast<float>(p.height)};
    out.line_px = line_px;
    out.luminance = luminance;
    out.lines.reserve(p.lines.size());
    for (const displays::Line& l : p.lines) {
        out.lines.push_back({{static_cast<float>(l.x0), static_cast<float>(l.y0)},
                             {static_cast<float>(l.x1), static_cast<float>(l.y1)},
                             {l.colour.r, l.colour.g, l.colour.b}});
    }
    return out;
}

}  // namespace

void build_displays(double utc_days, const flight::JetView& jet, bool in_game,
                    const std::optional<avionics::Destination>& destination, bool about_it,
                    double ev100, render::Scene& scene) {
    scene.displays.clear();
    if (!scene.cockpit) {
        return;
    }
    // The left MFD: in game, the FCR page — the radar's Track as a blip when
    // it holds one, the search state while it scans (the slice's radar is
    // always on in game, review 189 m1). The testbed (no game) keeps the
    // placeholder until the real pages come. The right MFD stays a
    // placeholder until the real pages come.
    // Brightness as a share of the brightest the picture shows at this exposure
    // (tonemapping's white): the panel's own dimmer and the pilot's eye keep the
    // symbols readable in sunlight and at night. The "displays" brightness
    // setting scales it while flying.
    const auto white = static_cast<float>(1.2 * std::exp2(ev100));  // cd/m2
    const float mfd_luminance = 0.5F * white;
    const float ded_luminance = 0.5F * white;
    displays::Picture mfd_l;
    if (in_game) {
        // The track as the FCR shows it: the relative bearing and the slant
        // range from the jet's pose to the Designation's point — the same
        // computation the HUD's target picture uses (review 189 m3).
        displays::FcrInput fcr;
        fcr.has_track = jet.has_target;
        if (jet.has_target) {
            const hud::TargetBearingRange tgt =
                hud::target_bearing_range(jet.ecef, jet.attitude, jet.target_ecef);
            fcr.range_nm = tgt.range_nm;
            fcr.bearing_deg = hud::angles(tgt.body).az;
        }
        mfd_l = displays::fcr_page(fcr);
    } else {
        mfd_l = displays::mfd_placeholder({"FCR", "TEST", "DTE"}, 0, "STBY");
    }
    scene.displays.push_back(picture("mfd_l", mfd_l, {512, 512}, 1.6F, mfd_luminance));
    scene.displays.push_back(picture("mfd_r",
                                     displays::mfd_placeholder({"SMS", "HSD", "TEST"}, 0, "SMS"),
                                     {512, 512}, 1.6F, mfd_luminance));
    displays::CniInput cni;
    // Days since J2000.0 start at noon.
    cni.seconds_of_day = std::fmod(utc_days + 0.5, 1.0) * 86400.0;
    if (destination) {
        cni.steerpoint = destination->number;
    }
    const displays::DedText ded =
        destination && about_it
            ? displays::steerpoint_page(destination->number, destination->steerpoint)
            : displays::cni_page(cni);
    scene.displays.push_back(picture("ded", displays::ded(ded), {512, 180}, 2.0F, ded_luminance));
}

FreeCamera free_camera(const render::SceneView& v) {
    const sim::geo::Geodetic g = sim::geo::to_geodetic(v.eye);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
    const sim::Vec3& right = v.ecef_to_cam.r[0];
    const sim::Vec3& forward = v.ecef_to_cam.r[2];
    const double heading = std::atan2(sim::dot(forward, ned.east), sim::dot(forward, ned.north));
    // look_axes backwards: what `right` and `down` are without any roll.
    const sim::Vec3 level_right = ned.east * std::cos(heading) - ned.north * std::sin(heading);
    const sim::Vec3 level_down = sim::cross(forward, level_right);
    const double degrees = std::fmod(heading / kD2R + 360.0, 360.0);
    return {
        .lat_deg = sim::to_degrees(g.latitude),
        .lon_deg = sim::to_degrees(g.longitude),
        .alt_ft = (g.height.si() - kSeaLevel) / 0.3048,
        .heading_deg = degrees,
        .pitch_deg = std::asin(std::clamp(-sim::dot(forward, ned.down), -1.0, 1.0)) / kD2R,
        .roll_deg = std::atan2(sim::dot(right, level_down), sim::dot(right, level_right)) / kD2R};
}

render::ModelInstance ahead_of(const render::SceneView& v, render::ModelId model, double metres,
                               double up_deg) {
    const sim::Vec3 forward = v.ecef_to_cam.r[2];
    const sim::Vec3 up = v.ecef_to_cam.r[1] * -1.0;
    render::ModelInstance placed;
    placed.model = model;
    placed.position = v.eye + (forward + up * std::tan(up_deg * kD2R)) * metres;
    const sim::geo::Geodetic g = sim::geo::to_geodetic(placed.position);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
    const double heading =
        std::atan2(sim::dot(forward, ned.east), sim::dot(forward, ned.north)) + 135.0 * kD2R;
    const sim::Vec3 nose = ned.north * std::cos(heading) + ned.east * std::sin(heading);
    const sim::Vec3 right = sim::cross(ned.down, nose);
    placed.body_to_ecef = render::Mat3d{{nose, right, ned.down}}.transposed();
    return placed;
}

void ViewControl::look(double dx_px, double dy_px) {
    const double k = 0.12 * vfov_deg / 70.0;  // deg per pixel, slower when zoomed in
    head.yaw_deg = std::clamp(head.yaw_deg + dx_px * k, -170.0, 170.0);
    head.pitch_deg = std::clamp(head.pitch_deg - dy_px * k, -60.0, 89.0);
}

void ViewControl::zoom(double steps) {
    vfov_deg = std::clamp(vfov_deg * std::pow(0.9, steps), 15.0, 110.0);
}

void ViewControl::slew(double dx, double dy, double dt) {
    head.yaw_deg = std::clamp(head.yaw_deg + dx * 90.0 * dt, -170.0, 170.0);
    head.pitch_deg = std::clamp(head.pitch_deg + dy * 60.0 * dt, -60.0, 89.0);
}

void ViewControl::centre() {
    head = Head{};
    vfov_deg = default_vfov_deg;
    vr_origin.reset();  // VR: recentre on the next frame's head pose
}

void ViewControl::set_vr_origin(const std::array<xr::EyeView, 2>& eyes) {
    vr_origin = level_head(eyes);
}

std::array<xr::EyeView, 2> headset_eyes(double pitch_deg, double roll_deg) {
    constexpr double kApart = 0.064;                           // m
    constexpr double kOut = 1.28, kIn = 0.90, kUpDown = 1.11;  // tangents
    const double p = 0.5 * pitch_deg * kD2R;
    const double r = 0.5 * roll_deg * kD2R;
    // OpenXR's axes: up about x, then to the right about the line of sight, -z.
    const sim::Quat q = sim::Quat{.w = std::cos(p), .x = std::sin(p), .y = 0.0, .z = 0.0} *
                        sim::Quat{.w = std::cos(r), .x = 0.0, .y = 0.0, .z = -std::sin(r)};
    std::array<xr::EyeView, 2> eyes;
    for (std::size_t i = 0; i < 2; ++i) {
        const bool left = i == 0;
        const sim::Vec3 at = sim::rotate(q, {(left ? -0.5 : 0.5) * kApart, 0.0, 0.0});
        eyes[i].pose = {{q.x, q.y, q.z, q.w}, {at.x, at.y, at.z}};
        eyes[i].fov = {left ? kOut : kIn, left ? kIn : kOut, kUpDown, kUpDown};
    }
    return eyes;
}

std::array<xr::EyeView, 2> level_eyes(std::array<xr::EyeView, 2> eyes) {
    const xr::Pose head = level_head(eyes);
    const auto quat = [](const std::array<double, 4>& q) {
        return sim::Quat{.w = q[3], .x = q[0], .y = q[1], .z = q[2]};
    };
    const sim::Quat turn = quat(head.orientation) * sim::conjugate(quat(eyes[0].pose.orientation));
    for (xr::EyeView& e : eyes) {
        const sim::Quat q = turn * quat(e.pose.orientation);
        e.pose.orientation = {q.x, q.y, q.z, q.w};
        const sim::Vec3 at =
            vec(head.position) + sim::rotate(turn, vec(e.pose.position) - vec(head.position));
        e.pose.position = {at.x, at.y, at.z};
    }
    return eyes;
}

void ViewControl::build(const flight::JetView& jet,
                        const std::optional<avionics::Destination>& destination, double aspect,
                        render::Scene& scene, const std::array<xr::EyeView, 2>* eyes) const {
    scene.views.clear();
    scene.hud.clear();
    render::SceneView v;
    v.fov = render::Fov::symmetric(vfov_deg * kD2R, aspect);

    // VR: the eyes relative to the seated origin, in a frame with x forward,
    // y right, z down whose axes in ECEF are the columns of `base`, placed
    // at `at`.
    const auto add_eyes = [&](const render::Mat3d& base, const sim::Vec3& at) {
        const xr::Pose o = vr_origin.value_or(xr::Pose{});
        const double yaw = 2.0 * std::atan2(o.orientation[1], o.orientation[3]);
        for (const xr::EyeView& e : *eyes) {
            render::SceneView ev;
            ev.fov = {e.fov.left, e.fov.right, e.fov.up, e.fov.down};
            const auto axis = [&](const sim::Vec3& a) {
                return base * xr_to_body(unyaw(rotate(e.pose.orientation, a), yaw));
            };
            ev.ecef_to_cam.r[0] = axis({1.0, 0.0, 0.0});   // right
            ev.ecef_to_cam.r[1] = axis({0.0, -1.0, 0.0});  // down
            ev.ecef_to_cam.r[2] = axis({0.0, 0.0, -1.0});  // forward
            const sim::Vec3 from_seat =
                (vec(e.pose.position) - vec(o.position)) * (100.0 / seat.vr_world_percent);
            ev.eye = at + base * xr_to_body(unyaw(from_seat, yaw));
            scene.views.push_back(ev);
        }
    };

    if (free) {
        const sim::geo::Geodetic g{sim::degrees(free->lat_deg), sim::degrees(free->lon_deg),
                                   sim::metres(free->alt_ft * 0.3048 + kSeaLevel)};
        v.eye = sim::geo::to_ecef(g);
        const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
        // Look axes in NED (x north, y east, z down) with heading as yaw.
        const render::Mat3d local =
            look_axes(free->heading_deg + head.yaw_deg, free->pitch_deg + head.pitch_deg,
                      free->roll_deg + head.roll_deg);
        const render::Mat3d ned_to_ecef =
            render::Mat3d{{ned.north, ned.east, ned.down}}.transposed();
        for (std::size_t i = 0; i < 3; ++i) {
            v.ecef_to_cam.r[i] = ned_to_ecef * local.r[i];
        }
        scene.cockpit = false;
        if (eyes != nullptr) {
            // Level, facing the camera's heading.
            const render::Mat3d h = look_axes(free->heading_deg, 0.0, 0.0);
            add_eyes(ned_to_ecef * render::Mat3d{{h.r[2], h.r[0], h.r[1]}}.transposed(), v.eye);
        } else {
            scene.views.push_back(v);
        }
        return;
    }

    const render::Mat3d b2e = render::to_matrix(sim::normalized(jet.attitude));
    double yaw = head.yaw_deg;
    double pitch = head.pitch_deg;
    double roll = head.roll_deg;
    sim::Vec3 offset = head.offset;
    if (tracking) {
        yaw += track.yaw_deg;
        pitch += track.pitch_deg;
        roll += track.roll_deg;
        // OpenTrack: x right, y up, z back (cm) -> body x forward, y right, z down (m).
        offset = offset + sim::Vec3{-track.z_cm, track.x_cm, -track.y_cm} * 0.01;
    }
    const render::Mat3d cam = look_axes(yaw, pitch, roll);  // body axes
    scene.design_eye = jet.ecef + b2e * design_eye;
    const sim::Vec3 seated =
        scene.design_eye + b2e * (sim::Vec3{seat.forward_cm, 0.0, -seat.up_cm} * 0.01);
    if (eyes != nullptr) {
        add_eyes(b2e, seated);
    } else {
        v.eye = seated + b2e * offset;
        for (std::size_t i = 0; i < 3; ++i) {
            v.ecef_to_cam.r[i] = b2e * cam.r[i];
        }
        scene.views.push_back(v);
    }
    scene.cockpit = true;
    scene.body_to_ecef = b2e;

    hud::Input in;
    in.ecef = jet.ecef;
    in.attitude = jet.attitude;
    in.velocity = jet.velocity;
    in.cas = jet.data.cas;
    in.mach = jet.data.mach;
    in.altitude = jet.data.altitude;
    in.nz = jet.data.nz;
    in.alpha_deg = jet.data.alpha_deg;
    in.heading = jet.data.heading;
    in.gear_down = jet.gear > 0.5;
    in.seeker_locked = jet.seeker_locked;
    in.has_target = jet.has_target;
    in.target_ecef = jet.target_ecef;
    in.shoot_cue = jet.shoot_cue;
    if (destination) {
        in.steerpoint = destination->number;
        in.steering = mission::steer_to(destination->steerpoint, {.ecef = jet.ecef,
                                                                  .velocity = jet.velocity,
                                                                  .attitude = jet.attitude,
                                                                  .altitude = jet.data.altitude});
    }
    const hud::Frame f = hud::build(in);
    scene.hud_field = {f.field.az_min, f.field.az_max, f.field.el_min, f.field.el_max};
    scene.hud.reserve(f.lines.size());
    for (const hud::Segment& s : f.lines) {
        scene.hud.emplace_back(render::to_float(hud::direction(s.a)),
                               render::to_float(hud::direction(s.b)));
    }
}

std::optional<double> parse_utc(std::string_view t) {
    return sim::parse_utc_days(t);
}

}  // namespace viper::app
