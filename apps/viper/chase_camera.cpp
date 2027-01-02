#include "chase_camera.hpp"

#include <viper/flight/flight.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <utility>

namespace viper::app {

namespace {

constexpr double kDegree = std::numbers::pi / 180.0;

const sim::EntityPose* find(std::span<const sim::EntityPose> entities, std::uint64_t id) {
    const auto it = std::ranges::find(entities, id, &sim::EntityPose::id);
    return it != entities.end() ? &*it : nullptr;
}

}  // namespace

void ChaseCamera::next(std::span<const sim::EntityPose> entities, std::uint64_t player) {
    // Wingmen first, then bandits, each by id.
    const auto order = [](const sim::EntityPose& e) {
        return std::pair{e.kind == flight::kind::kBandit, e.id};
    };
    const sim::EntityPose* const now = find(entities, target_);
    const sim::EntityPose* following = nullptr;
    for (const sim::EntityPose& e : entities) {
        const bool aircraft = e.kind == flight::kind::kF16 || e.kind == flight::kind::kBandit;
        const bool later = now == nullptr || order(e) > order(*now);
        const bool nearest = following == nullptr || order(e) < order(*following);
        if (aircraft && e.id != player && later && nearest) {
            following = &e;
        }
    }
    target_ = following != nullptr ? following->id : 0;
    settled_ = false;
    home();
}

void ChaseCamera::orbit(double dx_px, double dy_px) {
    constexpr double kPerPixel = 0.3 * kDegree;
    around_ = std::remainder(around_ - dx_px * kPerPixel, 2.0 * std::numbers::pi);
    above_ = std::clamp(above_ + dy_px * kPerPixel, -85.0 * kDegree, 85.0 * kDegree);
}

void ChaseCamera::zoom(double steps) {
    distance_ = std::clamp(distance_ * std::pow(0.85, steps), 15.0, 5000.0);
}

void ChaseCamera::home() {
    around_ = 0.0;
    above_ = 10.0 * kDegree;
    distance_ = 40.0;
}

void ChaseCamera::follow(std::span<const sim::EntityPose> entities, double dt) {
    const sim::EntityPose* const it = find(entities, target_);
    if (it == nullptr) {
        stop();
        return;
    }
    const sim::geo::Geodetic at = sim::geo::to_geodetic(it->ecef);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
    const sim::Vec3 nose = sim::rotate(it->attitude, {1.0, 0.0, 0.0});
    const double heading = std::atan2(sim::dot(nose, ned.east), sim::dot(nose, ned.north));
    // Late, so that the camera swings round when the nose goes through the vertical.
    constexpr double kLate = 0.4;  // s
    const double part = settled_ ? 1.0 - std::exp(-dt / kLate) : 1.0;
    heading_ += std::remainder(heading - heading_, 2.0 * std::numbers::pi) * part;
    settled_ = true;

    const double looks = heading_ - around_;
    const double level = std::cos(above_) * distance_;
    const sim::Vec3 eye = it->ecef -
                          (ned.north * std::cos(looks) + ned.east * std::sin(looks)) * level -
                          ned.down * (std::sin(above_) * distance_);
    const sim::geo::Geodetic g = sim::geo::to_geodetic(eye);
    constexpr double kSeaLevel = -30.0;  // as view.cpp
    camera_ = {.lat_deg = sim::to_degrees(g.latitude),
               .lon_deg = sim::to_degrees(g.longitude),
               .alt_ft = (g.height.si() - kSeaLevel) / 0.3048,
               .heading_deg = looks / kDegree,
               .pitch_deg = -above_ / kDegree};
}

}  // namespace viper::app
