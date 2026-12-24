// What one rendered frame cost and did, for the bench series and the spike log.
#pragma once

#include <viper/bench/bench.hpp>
#include <viper/render/gpu.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

namespace viper::render {
class Renderer;
}

namespace viper::app {

// The renderer's GPU times are those of the frame kFramesInFlight before the one
// just submitted, as is what it reads back from the stress cull. The terrain
// counters are the CPU's, of the frame just submitted: held back here, so a
// record is about one frame.
class FrameRecords {
public:
    // Call once after every Renderer::end_frame().
    [[nodiscard]] bench::FrameRecord next(const render::Renderer& renderer);

private:
    struct TerrainWork {
        std::uint32_t uploaded = 0;
        std::uint32_t shadow_updates = 0;
    };
    std::array<TerrainWork, render::kFramesInFlight> pending_{};
    std::size_t at_ = 0;
};

}  // namespace viper::app
