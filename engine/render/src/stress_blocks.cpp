#include <viper/render/stress_blocks.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <span>
#include <utility>

namespace viper::render::stress {

namespace {

// Whether it casts sun shadows, and its size in half octaves: what shares a block has the same.
std::pair<bool, int> kind_of(const Instance& i) {
    return {i.height > 0.0F, i.size > 0.0F ? static_cast<int>(std::floor(2.0F * std::log2(i.size)))
                                           : std::numeric_limits<int>::max()};
}

struct Box {
    float3 lo;
    float3 hi;
};

Box box_around(std::span<const Instance> instances, std::span<const std::uint32_t> members) {
    constexpr float kFar = std::numeric_limits<float>::max();
    Box b{{kFar, kFar, kFar}, {-kFar, -kFar, -kFar}};
    for (const std::uint32_t m : members) {
        const Sphere& s = instances[m].sphere;
        b.lo = {std::min(b.lo.x, s.centre.x - s.radius), std::min(b.lo.y, s.centre.y - s.radius),
                std::min(b.lo.z, s.centre.z - s.radius)};
        b.hi = {std::max(b.hi.x, s.centre.x + s.radius), std::max(b.hi.y, s.centre.y + s.radius),
                std::max(b.hi.z, s.centre.z + s.radius)};
    }
    return b;
}

Block make_block(std::span<const Instance> instances, std::span<const std::uint32_t> members) {
    Block b;
    b.members.assign(members.begin(), members.end());
    std::sort(b.members.begin(), b.members.end());
    const Box box = box_around(instances, members);
    b.sphere.centre = (box.lo + box.hi) * 0.5F;
    for (const std::uint32_t m : members) {
        const Instance& i = instances[m];
        const float3 d = i.sphere.centre - b.sphere.centre;
        b.sphere.radius = std::max(b.sphere.radius, std::sqrt(dot(d, d)) + i.sphere.radius);
        b.size = std::max(b.size, i.size);
        b.height = std::max(b.height, i.height);
    }
    return b;
}

}  // namespace

std::vector<Block> make_blocks(const StressContent& content) {
    const std::span<const Instance> instances = content.instances();
    // The large first, roads last: what hides much before what it hides.
    std::map<std::pair<bool, int>, std::vector<std::uint32_t>, std::greater<>> kinds;
    for (std::size_t k = 0; k < instances.size(); ++k) {
        const Instance& i = instances[k];
        if (content.meshes()[static_cast<std::size_t>(i.mesh)].mode == MeshMode::Unique) {
            kinds[kind_of(i)].push_back(static_cast<std::uint32_t>(k));
        }
    }
    std::vector<Block> blocks;
    for (auto& [kind, all] : kinds) {
        // Halved across the longer side of the ground they stand on, until each part is a block.
        std::vector<std::span<std::uint32_t>> parts{all};
        while (!parts.empty()) {
            const std::span<std::uint32_t> part = parts.back();
            parts.pop_back();
            if (part.size() <= kBlockMembers) {
                blocks.push_back(make_block(instances, part));
                continue;
            }
            const Box box = box_around(instances, part);
            const bool eastward = box.hi.x - box.lo.x > box.hi.y - box.lo.y;
            const auto along = [&](std::uint32_t m) {
                const float3& at = instances[m].sphere.centre;
                return std::pair{eastward ? at.x : at.y, m};
            };
            const std::size_t half = part.size() / 2;
            std::nth_element(part.begin(), part.begin() + static_cast<std::ptrdiff_t>(half),
                             part.end(),
                             [&](std::uint32_t a, std::uint32_t b) { return along(a) < along(b); });
            parts.push_back(part.subspan(half));
            parts.push_back(part.first(half));
        }
    }
    return blocks;
}

}  // namespace viper::render::stress
