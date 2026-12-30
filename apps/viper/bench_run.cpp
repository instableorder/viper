#include "bench_run.hpp"

#include <viper/core/log.hpp>
#include <viper/render/renderer.hpp>
#include <viper/xr/xr.hpp>

#include <algorithm>
#include <cstdint>
#include <vector>

namespace viper::app {

BenchRun::BenchRun(bench::RunInfo info, const bench::RunPlan& plan, std::filesystem::path out,
                   std::filesystem::path series)
    : info_(std::move(info)),
      steps_(plan),
      out_(std::move(out)),
      sample_frames_(plan.sample_frames),
      series_path_(std::move(series)) {
    info_.warmup_frames = plan.warmup_frames;
    if (!series_path_.empty()) {
        series_.open(series_path_, std::ios::trunc);
        if (!series_.is_open()) {
            // Found before the run starts, but the row still gets written:
            // only the series is lost.
            VIPER_LOG_ERROR("bench", "cannot write series {}", series_path_.string());
            series_open_failed_ = true;
        }
    }
}

std::optional<bench::Camera> BenchRun::sweep_view() const {
    if (!info_.sweep_to) {
        return std::nullopt;
    }
    return bench::sweep_camera(info_.camera, *info_.sweep_to, steps_.sample_index(),
                               sample_frames_);
}

void BenchRun::after_frame(const render::Renderer& renderer, const bench::FrameRecord& record,
                           const xr::Frame* xr_frame) {
    // In VR a frame that drew no eyes is not a bench frame: counting it would
    // advance settle and warm-up, and sample costs, before the headset shows
    // anything.
    if (info_.vr && xr_frame == nullptr) {
        return;
    }
    const bench::Phase was = steps_.finish_frame(renderer.terrain_idle() && renderer.sky_settled());
    if (was != bench::Phase::Sampling) {
        info_.settle_frames = steps_.settle_frames();
        return;
    }
    if (series_.is_open()) {
        series_ << bench::format_frame(samples_.frames(), record) << '\n';
    }
    samples_.add_frame(record.passes, record.span_ms);
    const render::MemoryBudget mem = renderer.gpu_memory_budget();
    const std::int64_t left_mb = mem.left() / (1 << 20);
    info_.memory =
        bench::MemoryInfo{static_cast<std::int64_t>(mem.used >> 20),
                          info_.memory ? std::min(info_.memory->least_left_mb, left_mb) : left_mb};
    if (xr_frame != nullptr && xr_frame->period_ns > 0) {
        period_ns_ = xr_frame->period_ns;
        late_.on_frame(xr_frame->display_time, xr_frame->period_ns);
    }
}

bool BenchRun::write(const render::Renderer& renderer, const render::RenderSettings& settings,
                     std::uint32_t validation_warnings, std::uint32_t validation_errors,
                     bool sim_paused) {
    info_.msaa = settings.msaa;
    info_.render_scale = settings.render_scale;
    info_.exposure_ev100 = settings.fixed_ev100;
    if (const render::TerrainStats* ts = renderer.terrain_stats()) {
        info_.terrain = {.drawn = ts->drawn,
                         .resident = ts->resident,
                         .pending = ts->pending,
                         .lod_pixels = ts->lod_pixels,
                         .range_cells = ts->range_cells,
                         .mesh = std::string(render::terrain_mesh_name(ts->mesh)),
                         .mesh_pixels = ts->mesh_pixels,
                         .triangles = ts->triangles};
    }
    info_.counts.clear();
    for (const render::DrawCounts& c : renderer.draw_counts()) {
        info_.counts.push_back({c.name, c.triangles, c.in_view, c.pixels});
    }
    const std::optional<VkExtent2D> march = renderer.clouds_march_extent();
    const render::clouds::Weather* sky = renderer.sky();
    std::string rays;
    for (const render::clouds::RayCounts& c : renderer.cloud_rays()) {
        rays += (rays.empty() ? "" : "; ") + render::clouds::ray_text(c);
    }
    if (march && sky != nullptr && settings.clouds_on) {
        info_.clouds = bench::CloudsInfo{
            .quality = std::string{render::clouds::quality_name(settings.clouds_quality)},
            .march_scale = render::clouds::effective_scale(settings.clouds_march_scale,
                                                           settings.clouds_quality),
            .max_samples =
                render::clouds::effective_steps(settings.clouds_steps, settings.clouds_quality),
            .sky = render::clouds::weather_text(*sky),
            .march_width = march->width,
            .march_height = march->height,
            .rays = rays};
    }
    if (info_.stress) {
        if (const render::StressStats* st = renderer.stress_stats()) {
            info_.stress->blocks_visible = st->blocks_visible;
            info_.stress->instanced_visible = st->instanced_visible;
            info_.stress->tree_distance_m = st->tree_distance_m;
            info_.stress->min_pixels = st->min_pixels;
            info_.stress->tree_far_pixels = st->tree_far_pixels;
            info_.stress->instanced_far = st->instanced_far;
            info_.stress->indirect_count = st->indirect_count;
            if (const render::StressShadowStats& sh = st->shadows; sh.enabled) {
                const auto per_level = [&sh](const auto& counts) {
                    return std::vector<std::uint32_t>(counts.begin(), counts.begin() + sh.levels);
                };
                info_.stress->shadows =
                    bench::ShadowInfo{.trees = sh.trees,
                                      .freeze = sh.freeze,
                                      .size = sh.size,
                                      .levels = sh.levels,
                                      .strength = sh.strength,
                                      .view_cull = sh.view_cull,
                                      .far_texels = sh.far_texels,
                                      .sun_elevation_deg = sh.sun_elevation_deg,
                                      .format = sh.d32 ? "D32" : "D16",
                                      .block_casters = per_level(sh.blocks),
                                      .tree_casters = per_level(sh.trees_drawn)};
            }
        }
    }
    info_.validation_warnings = validation_warnings;
    info_.validation_errors = validation_errors;
    info_.busy_frames = steps_.busy_frames();
    info_.untimed_frames = renderer.untimed_frames();
    info_.sim_paused = sim_paused;
    info_.vsync = renderer.swapchain_vsync();
    if (info_.vr) {
        info_.vr->runtime_period_ms = static_cast<double>(period_ns_) * 1e-6;
        info_.vr->frames = late_.frames();
        info_.vr->late_frames = late_.late();
        info_.vr->missed_periods = late_.missed_periods();
        info_.vr->frame_interval_ms = late_.mean_interval_ms();
    }
    const std::string row = bench::format_row(info_, samples_);
    std::ofstream file(out_, std::ios::app);
    file << row << '\n';
    file.flush();
    if (!file) {
        VIPER_LOG_ERROR("bench", "cannot write {}", out_.string());
        return false;
    }
    if (!series_path_.empty() && !series_.flush()) {
        VIPER_LOG_ERROR("bench", "cannot write {}", series_path_.string());
    }
    if (series_open_failed_) {
        VIPER_LOG_ERROR("bench", "series {} was not written", series_path_.string());
    }
    VIPER_LOG_INFO("bench", "{}", row);
    return true;
}

}  // namespace viper::app
