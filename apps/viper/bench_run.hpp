// A benchmark run inside the windowed app (--bench): settles the terrain,
// warms up, samples the renderer's raw per-pass GPU times for N frames and
// appends one result row. The logic is in viper::bench; this is the glue to
// the renderer and the headset.
#pragma once

#include <viper/bench/bench.hpp>

#include <filesystem>
#include <fstream>
#include <optional>
#include <string>

namespace viper::render {
class Renderer;
struct RenderSettings;
}  // namespace viper::render
namespace viper::xr {
struct Frame;
}

namespace viper::app {

class BenchRun {
public:
    // `series`: a file for one line per sampled frame (bench::format_frame,
    // replaced, not appended to); empty: none.
    BenchRun(bench::RunInfo info, const bench::RunPlan& plan, std::filesystem::path out,
             std::filesystem::path series);

    // One frame has been submitted. `record`: its FrameRecords::next().
    // `xr_frame`: the headset frame it was drawn for, if any.
    void after_frame(const render::Renderer& renderer, const bench::FrameRecord& record,
                     const xr::Frame* xr_frame);

    // Where a sweep run's view is for the next frame; empty for a static run.
    [[nodiscard]] std::optional<bench::Camera> sweep_view() const;

    [[nodiscard]] bool finished() const noexcept { return steps_.finished(); }
    [[nodiscard]] bool failed() const noexcept { return steps_.phase() == bench::Phase::Failed; }

    // Appends the row to the output file. False if the row cannot be written;
    // a series failure is logged and the row still goes out.
    // `settings`, `sim_paused`: as they were when the run ended (the row states
    // what the run actually was, not what it asked to be).
    [[nodiscard]] bool write(const render::Renderer& renderer,
                             const render::RenderSettings& settings,
                             std::uint32_t validation_warnings, std::uint32_t validation_errors,
                             bool sim_paused);

private:
    bench::RunInfo info_;
    bench::RunSteps steps_;
    bench::FrameSamples samples_;
    bench::LateFrames late_;
    std::int64_t period_ns_ = 0;
    std::filesystem::path out_;
    std::uint32_t sample_frames_ = 0;
    std::filesystem::path series_path_;
    std::ofstream series_;
    bool series_open_failed_ = false;
};

}  // namespace viper::app
