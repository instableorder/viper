// The instances of unique meshes (buildings, ribbons) in blocks that are culled and drawn as one. A
// city has some 200,000 of them in view, and the GPU spends far more time on so many draws than on
// what they draw.
#pragma once

#include <viper/render/stress_content.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace viper::render::stress {

struct Block {
    Sphere sphere;                       // holds those of its members
    float size = 0.0F;                   // Instance::size of the largest; 0: no size limit
    float height = 0.0F;                 // Instance::height of the tallest
    std::vector<std::uint32_t> members;  // instance indices
};

inline constexpr std::size_t kBlockMembers = 64;

// Every instance of a unique mesh in one block with its neighbours, kBlockMembers at most. They are
// of like size, or a block of small houses would stay for the tower among them; and those that cast
// sun shadows are apart from those that do not.
[[nodiscard]] std::vector<Block> make_blocks(const StressContent& content);

}  // namespace viper::render::stress
