// What one rendered frame cost and did, for the bench series and the spike log.
#pragma once

#include <viper/bench/bench.hpp>
#include <viper/render/gpu.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <utility>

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

// The flight recorder's file: the seconds around late frames and around those the pilot marks,
// frame by frame (tools/bench/README.md).
class FlightRecording {
public:
    explicit FlightRecording(std::filesystem::path file) : file_(std::move(file)) {}

    // After every frame. `record`: FrameRecords::next().
    void after_frame(bench::FlownFrame now, bench::FrameRecord record);
    void keep() { recorder_.keep(); }

private:
    static constexpr std::size_t kMostLines = 20'000;  // some 25 MB
    std::filesystem::path file_;
    std::ofstream out_;  // open from the first line on
    std::size_t lines_ = 0;
    bench::FlightRecorder recorder_{render::kFramesInFlight};
};

}  // namespace viper::app
