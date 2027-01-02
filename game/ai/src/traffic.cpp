#include <viper/ai/traffic.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/fm/table.hpp>

#include <algorithm>
#include <cmath>

namespace viper::ai {

namespace {

constexpr double kStep = 0.1;   // s
constexpr double kTurns = 1.0;  // s: so long both are taken to go on turning as they do

struct Pass {
    double distance = 0.0;  // m, the least
    double after = 0.0;     // s
    sim::Vec3 where{};      // the other then, from me
};

Pass nearest_pass(const Motion& me, const Motion& other, double look) {
    const sim::Vec3 away = other.ecef - me.ecef;
    const sim::Vec3 velocity = other.velocity - me.velocity;
    const sim::Vec3 turning = other.acceleration - me.acceleration;
    Pass pass{sim::norm(away), 0.0, away};
    const int steps = static_cast<int>(look / kStep);
    for (int i = 1; i <= steps; ++i) {
        const double t = kStep * i;
        const double turned = std::min(t, kTurns);
        const sim::Vec3 where = away + velocity * t + turning * (turned * (t - 0.5 * turned));
        const double distance = sim::norm(where);
        if (distance < pass.distance) {
            pass = {distance, t, where};
        }
    }
    return pass;
}

}  // namespace

TrafficData TrafficData::load(const std::map<std::string, double>& pilot) {
    constexpr double kFoot = 0.3048;  // m
    TrafficData d;
    d.look = fm::constant(pilot, "traffic_look");
    d.near = fm::constant(pilot, "traffic_near") * kFoot;
    d.by_closure = fm::constant(pilot, "traffic_by_closure");
    d.most = fm::constant(pilot, "traffic_most") * kFoot;
    d.pull = fm::constant(pilot, "traffic_pull");
    return d;
}

bool keep_apart(flight::Manoeuvre& m, const Motion& me, std::span<const Motion> others,
                const sim::Vec3& up, const TrafficData& d) {
    const sim::Vec3 path = sim::normalized(me.velocity);
    const auto across = [&path](const sim::Vec3& v) { return v - path * sim::dot(v, path); };
    double most = 0.0;  // m/s^2
    sim::Vec3 away{};
    for (const Motion& other : others) {
        const double closure = sim::norm(other.velocity - me.velocity);
        const double enough = std::min(d.near + d.by_closure * closure, d.most);
        if (sim::norm(other.ecef - me.ecef) > closure * d.look + 2.0 * d.most) {
            continue;
        }
        const Pass pass = nearest_pass(me, other, d.look);
        if (pass.distance >= enough) {
            continue;
        }
        // Straight at each other there is no away: everybody to their right and up.
        constexpr double kNowhere = 3.0;  // m
        constexpr double kSoonest = 0.4;  // s
        sim::Vec3 from = across(-pass.where);
        if (sim::norm(from) < kNowhere) {
            from = sim::cross(path, up) + across(up) * 0.5;
        }
        const double time = std::max(pass.after, kSoonest);
        const double needed = 2.0 * (enough - pass.distance) / (time * time);
        if (needed > most && sim::norm(from) > 1e-6) {
            most = needed;
            away = sim::normalized(from);
        }
    }
    if (most <= 0.0) {
        return false;
    }
    const sim::Vec3 lift = away * std::min(most, d.pull * fm::kG0) + across(up) * fm::kG0;
    const double size = sim::norm(lift);
    if (size < 1e-6) {
        return false;
    }
    m.lift = lift / size;
    m.load = std::min(size / fm::kG0, d.pull);
    m.upright = false;
    return true;
}

}  // namespace viper::ai
