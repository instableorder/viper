#include "f16_internal.hpp"

#include <viper/fm/f16_gear.hpp>

namespace viper::fm {

using namespace detail;

namespace {

// Bump stop beyond full strut travel, times the strut spring rate.
constexpr double kBumpStop = 20.0;

}  // namespace

GearForces gear_forces(const F16GearData& data, const GearInput& in, const sim::Ground& terrain) {
    GearForces out{};
    for (std::size_t i = 0; i < data.wheels.size(); ++i) {
        const F16GearData::Wheel& w = data.wheels[i];
        const Vec3 r_b{w.x + in.cg_aft, w.y, w.z};
        const Vec3 p = in.position + to_ecef(in.attitude, r_b);
        Vec3 up;
        const double h = terrain.height_above(p, up);
        if (h >= 0.0) {
            continue;
        }
        const double comp = -h;
        const Vec3 v_p = in.velocity + to_ecef(in.attitude, sim::cross(in.w_rel, r_b));
        const double comp_rate = -sim::dot(v_p, up);
        double n = w.k * comp + w.c * comp_rate;
        if (comp > data.stroke) {
            n += kBumpStop * w.k * (comp - data.stroke);
        }
        n = std::max(n, 0.0);
        if (n <= 0.0) {
            continue;
        }
        // Wheel plane on the ground: body x turned by the steering angle.
        const double st = w.steered ? in.steer_deg * kRad : 0.0;
        const Vec3 fwd_b{dm::cos(st), dm::sin(st), 0.0};
        Vec3 fwd = to_ecef(in.attitude, fwd_b);
        fwd = sim::normalized(fwd - up * sim::dot(fwd, up));
        const Vec3 side = sim::cross(up, fwd) * -1.0;  // to the right of the wheel
        const double v_long = sim::dot(v_p, fwd);
        const double v_lat = sim::dot(v_p, side);
        double mu_long = data.mu_roll;
        if (w.braked) {
            const double brake = w.y < 0.0 ? in.brake_left : in.brake_right;
            mu_long += std::clamp(brake, 0.0, 1.0) * (data.mu_brake - data.mu_roll);
        }
        const double f_long = -mu_long * n * std::clamp(v_long / data.slip, -1.0, 1.0);
        const double f_lat = -data.mu_side * n * std::clamp(v_lat / data.slip, -1.0, 1.0);
        const Vec3 f_ecef = up * n + fwd * f_long + side * f_lat;
        const Vec3 f_b = to_body(in.attitude, f_ecef);
        out[i].contact = true;
        out[i].force = f_b;
        out[i].moment = sim::cross(r_b, f_b);
    }
    return out;
}

}  // namespace viper::fm
