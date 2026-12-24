#include "frame_record.hpp"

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
        r.unique_visible = ss->unique_visible;
    }
    return r;
}

}  // namespace viper::app
