#include "frame_record.hpp"

#include <viper/core/log.hpp>
#include <viper/render/renderer.hpp>

#include <utility>

namespace viper::app {

bench::FrameRecord FrameRecords::next(const render::Renderer& renderer) {
    TerrainWork now;
    if (const render::TerrainStats* ts = renderer.terrain_stats()) {
        now = {ts->uploaded_this_frame, ts->shadow_updates};
    }
    const TerrainWork then = std::exchange(pending_[at_], now);
    at_ = (at_ + 1) % pending_.size();

    bench::FrameRecord r;
    r.passes.reserve(renderer.pass_stats().size());
    for (const render::PassStats& ps : renderer.pass_stats()) {
        r.passes.push_back({ps.name, ps.raw_ms, ps.draws, ps.triangles, ps.dispatch_groups});
    }
    r.span_ms = renderer.gpu_span_ms();
    r.uploaded_this_frame = then.uploaded;
    r.shadow_updates = then.shadow_updates;
    if (const render::StressStats* ss = renderer.stress_stats()) {
        r.blocks_visible = ss->blocks_visible;
    }
    return r;
}

void FlightRecording::after_frame(bench::FlownFrame now, bench::FrameRecord record) {
    recorder_.add(std::move(now), std::move(record));
    for (const std::string& line : recorder_.due()) {
        if (lines_ == kMostLines) {
            return;
        }
        if (lines_++ == 0) {
            out_.open(file_, std::ios::binary);
            VIPER_LOG_INFO("app", "frames around late and marked ones: {}", file_.string());
        }
        out_ << line << '\n';
    }
    out_.flush();
}

}  // namespace viper::app
