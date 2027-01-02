#include <viper/flight/crash.hpp>
#include <viper/fm/table.hpp>

#include <algorithm>

namespace viper::flight {

CrashData CrashData::load(const std::filesystem::path& csv) {
    const auto c = fm::load_constants(csv);
    const auto get = [&c](const char* key) { return fm::constant(c, key); };
    CrashData d;
    d.sink = get("sink");
    d.depth = get("depth");
    d.near = get("near");
    d.hull = {{{get("nose_x"), 0.0, get("nose_z")},
               {get("belly_x"), 0.0, get("belly_z")},
               {get("tail_x"), 0.0, get("tail_z")},
               {get("wing_x"), get("wing_y"), get("wing_z")},
               {get("wing_x"), -get("wing_y"), get("wing_z")},
               {get("fin_x"), 0.0, get("fin_z")},
               {get("canopy_x"), 0.0, get("canopy_z")}}};
    return d;
}

double depth_of(const sim::Vec3& position, const sim::Quat& attitude, const sim::Ground& ground,
                const CrashData& d) {
    double deepest = -1e9;
    for (const sim::Vec3& point : d.hull) {
        sim::Vec3 up;
        deepest =
            std::max(deepest, -ground.height_above(position + sim::rotate(attitude, point), up));
    }
    return deepest;
}

bool crashes(const sim::Vec3& position, const sim::Vec3& velocity, const sim::Quat& attitude,
             bool gear_down, bool touches_down, const sim::Ground& ground, const CrashData& d) {
    sim::Vec3 up;
    if (ground.height_above(position, up) > d.near) {
        return false;
    }
    if (touches_down && -sim::dot(velocity, up) > d.sink) {
        return true;
    }
    return depth_of(position, attitude, ground, d) > (gear_down ? d.depth : 0.0);
}

}  // namespace viper::flight
