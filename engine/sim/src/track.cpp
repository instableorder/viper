#include <viper/sim/track.hpp>
#include <viper/sim/world.hpp>

#include <algorithm>

namespace viper::sim {

void register_tracks(Ecs& ecs) {
    if (!ecs.is_registered(Track::kComponentId)) {
        ecs.register_component<Track>();
    }
}

std::vector<Track> tracks_of(const World& world, SimId platform) {
    std::vector<Track> out;
    const Ecs& ecs = world.ecs();
    if (!ecs.is_registered(Track::kComponentId)) {
        return out;
    }
    ecs.each_chunk<Track>([&](std::uint32_t n, const Entity*, const Track* rows) {
        for (std::uint32_t i = 0; i < n; ++i) {
            if (rows[i].platform == platform) {
                out.push_back(rows[i]);
            }
        }
    });
    std::sort(out.begin(), out.end(), [](const Track& a, const Track& b) { return a.id < b.id; });
    return out;
}

std::optional<Track> find_track(const World& world, SimId platform, std::uint32_t id) {
    const Ecs& ecs = world.ecs();
    if (!ecs.is_registered(Track::kComponentId)) {
        return std::nullopt;
    }
    std::optional<Track> found;
    ecs.each_chunk<Track>([&](std::uint32_t n, const Entity*, const Track* rows) {
        for (std::uint32_t i = 0; i < n; ++i) {
            if (rows[i].platform == platform && rows[i].id == id) {
                found = rows[i];
            }
        }
    });
    return found;
}

Entity find_track_entity(const Ecs& ecs, SimId platform, SensorKind sensor, SimId truth) {
    Entity found;
    if (!ecs.is_registered(Track::kComponentId)) {
        return found;
    }
    ecs.each_chunk<Track>([&](std::uint32_t n, const Entity* es, const Track* rows) {
        for (std::uint32_t i = 0; i < n; ++i) {
            const Track& t = rows[i];
            if (t.platform == platform && t.sensor == sensor && t.truth == truth) {
                found = es[i];
            }
        }
    });
    return found;
}

Entity create_track(Ecs& ecs, const Track& track) {
    const Entity e = ecs.create<Track>();
    ecs.get<Track>(e) = track;
    return e;
}

}  // namespace viper::sim
