#include "bench_run.hpp"

#include <viper/core/log.hpp>
#include <viper/render/renderer.hpp>
#include <viper/xr/xr.hpp>

#include <fstream>
#include <vector>

namespace viper::app {

BenchRun::BenchRun(bench::RunInfo info, const bench::RunPlan& plan, std::filesystem::path out)
    : info_(std::move(info)), steps_(plan), out_(std::move(out)) {
    info_.warmup_frames = plan.warmup_frames;
}

void BenchRun::after_frame(const render::Renderer& renderer, const xr::Frame* xr_frame) {
    const bench::Phase was = steps_.finish_frame(renderer.terrain_idle());
    if (was != bench::Phase::Sampling) {
        info_.settle_frames = steps_.settle_frames();
        return;
    }
    std::vector<bench::PassSample> passes;
    passes.reserve(renderer.pass_stats().size());
    for (const render::PassStats& ps : renderer.pass_stats()) {
        passes.push_back({ps.name, ps.raw_ms, ps.draws, ps.triangles, ps.dispatch_groups});
    }
    samples_.add_frame(passes);
    if (xr_frame != nullptr && xr_frame->period_ns > 0) {
        period_ns_ = xr_frame->period_ns;
        late_.on_frame(xr_frame->display_time, xr_frame->period_ns);
    }
}

bool BenchRun::write(const render::Renderer& renderer, std::uint32_t validation_warnings,
                     std::uint32_t validation_errors) {
    if (const render::TerrainStats* ts = renderer.terrain_stats()) {
        info_.terrain = {ts->drawn, ts->resident, ts->pending};
    }
    info_.validation_warnings = validation_warnings;
    info_.validation_errors = validation_errors;
    if (info_.vr) {
        info_.vr->runtime_period_ms = static_cast<double>(period_ns_) * 1e-6;
        info_.vr->frames = late_.frames();
        info_.vr->late_frames = late_.late();
        info_.vr->missed_periods = late_.missed_periods();
    }
    const std::string row = bench::format_row(info_, samples_);
    std::ofstream file(out_, std::ios::app);
    file << row << '\n';
    file.flush();
    if (!file) {
        VIPER_LOG_ERROR("bench", "cannot write {}", out_.string());
        return false;
    }
    VIPER_LOG_INFO("bench", "{}", row);
    return true;
}

}  // namespace viper::app
