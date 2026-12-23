// A benchmark run inside the windowed app (--bench): settles the terrain,
// warms up, samples the renderer's raw per-pass GPU times for N frames and
// appends one result row. The logic is in viper::bench; this is the glue to
// the renderer and the headset.
#pragma once

#include <viper/bench/bench.hpp>

#include <filesystem>
#include <string>

namespace viper::render {
class Renderer;
}
namespace viper::xr {
struct Frame;
}

namespace viper::app {

class BenchRun {
public:
    BenchRun(bench::RunInfo info, const bench::RunPlan& plan, std::filesystem::path out);

    // One frame has been submitted. `xr_frame`: the headset frame it was
    // drawn for, if any.
    void after_frame(const render::Renderer& renderer, const xr::Frame* xr_frame);

    [[nodiscard]] bool finished() const noexcept { return steps_.finished(); }
    [[nodiscard]] bool failed() const noexcept { return steps_.phase() == bench::Phase::Failed; }

    // Appends the row to the output file. False if it cannot be written.
    // `sim_paused`: the sim clock's state when the run ended (the row states
    // what the run actually was, not what it asked to be).
    [[nodiscard]] bool write(const render::Renderer& renderer, std::uint32_t validation_warnings,
                             std::uint32_t validation_errors, bool sim_paused);

private:
    bench::RunInfo info_;
    bench::RunSteps steps_;
    bench::FrameSamples samples_;
    bench::LateFrames late_;
    std::int64_t period_ns_ = 0;
    std::filesystem::path out_;
};

}  // namespace viper::app
