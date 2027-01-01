#include <viper/ai/steer.hpp>
#include <viper/core/dmath.hpp>
#include <viper/fm/atmosphere.hpp>

#include <algorithm>
#include <cmath>

namespace viper::ai {

Lift turn_towards(const sim::Vec3& velocity, const sim::Vec3& wanted, const sim::Vec3& up,
                  const TurnLimits& limits) noexcept {
    const double speed = std::max(sim::norm(velocity), 1.0);
    const sim::Vec3 path = velocity / speed;
    sim::Vec3 right = sim::cross(path, up);
    if (sim::norm(right) < 1e-6) {  // straight up or down: any side will do
        const sim::Vec3 other =
            std::abs(path.x) < 0.9 ? sim::Vec3{1.0, 0.0, 0.0} : sim::Vec3{0.0, 1.0, 0.0};
        right = sim::cross(path, other);
    }
    right = sim::normalized(right);
    const sim::Vec3 above = sim::cross(right, path);

    const sim::Vec3 across = wanted - path * sim::dot(wanted, path);
    const double off = sim::norm(across);
    const double angle = core::dm::atan2(off, sim::dot(wanted, path));
    const sim::Vec3 towards = off > 1e-9 ? across / off : right;
    const sim::Vec3 turn = towards * (angle * speed / limits.time);

    const double side = std::clamp(sim::dot(turn, right), -limits.side, limits.side);
    const double vertical = std::clamp(sim::dot(turn, above), -limits.vertical, limits.vertical) +
                            fm::kG0 * sim::dot(up, above);
    const sim::Vec3 lift = right * side + above * vertical;
    const double size = sim::norm(lift);
    return size > 1e-9 ? Lift{lift / size, size / fm::kG0} : Lift{above, 0.0};
}

double climb_to(double above, double time, double deceleration) noexcept {
    const double far = std::abs(above);
    const double near = deceleration * time * time;
    const double rate =
        far <= near ? far / time : std::sqrt(2.0 * deceleration * (far - 0.5 * near));
    return above < 0.0 ? -rate : rate;
}

}  // namespace viper::ai
