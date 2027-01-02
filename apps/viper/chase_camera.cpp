#include "chase_camera.hpp"

#include <viper/flight/flight.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/units.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <vector>

namespace viper::app {

namespace {

constexpr double kDegree = std::numbers::pi / 180.0;

const sim::EntityPose* find(std::span<const sim::EntityPose> entities, std::uint64_t id) {
    const auto it = std::ranges::find(entities, id, &sim::EntityPose::id);
    return it != entities.end() ? &*it : nullptr;
}

}  // namespace

void ChaseCamera::step(std::span<const sim::EntityPose> entities, std::uint64_t player, Step to) {
    // The round: the cockpit, the wingmen, the bandits.
    std::vector<std::uint64_t> round{0};
    for (const std::uint32_t kind : {flight::kind::kF16, flight::kind::kBandit}) {
        for (const sim::EntityPose& e : entities) {  // sorted by id
            if (e.kind == kind && e.id != player) {
                round.push_back(e.id);
            }
        }
    }
    const auto now = std::ranges::find(round, target_);
    const std::size_t at = now != round.end() ? static_cast<std::size_t>(now - round.begin()) : 0;
    const std::size_t by = to == Step::Next ? 1 : round.size() - 1;
    target_ = round[(at + by) % round.size()];
    settled_ = false;
    home();
}

void ChaseCamera::watch(std::uint64_t who) {
    constexpr double kAway = 120.0;  // m, for the smoke
    target_ = who;
    settled_ = false;
    home();
    distance_ = kAway;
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
