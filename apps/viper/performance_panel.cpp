#include "performance_panel.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <imgui.h>
#include <string>

namespace viper::app {

namespace {

bool slider(const char* label, double& value, double lo, double hi, const char* format) {
    return ImGui::SliderScalar(label, ImGuiDataType_Double, &value, &lo, &hi, format,
                               ImGuiSliderFlags_AlwaysClamp);
}

// A slider whose value reaches `applied` when it is let go.
void slider_on_release(const char* label, double& dragged, double& applied, double lo, double hi) {
    slider(label, dragged, lo, hi, "%.2f");
    if (ImGui::IsItemDeactivatedAfterEdit()) {
        applied = dragged;
    } else if (!ImGui::IsItemActive()) {
        dragged = applied;  // the console may have changed it
    }
}

void line(const std::string& text) {
    ImGui::TextUnformatted(text.c_str());
}

bool section(const char* label) {
    return ImGui::CollapsingHeader(label, ImGuiTreeNodeFlags_DefaultOpen);
}

}  // namespace

PerformancePanel::PerformancePanel(render::RenderSettings& settings)
    : settings_(settings),
      start_(settings),
      render_scale_(settings.render_scale),
      clouds_march_scale_(settings.clouds_march_scale) {}

void PerformancePanel::draw(const render::Renderer& renderer) {
    if (!open_) {
        return;
    }
    ImGui::SetNextWindowSize(ImVec2{520.0F, 560.0F}, ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Performance (F5)", &open_)) {
        line(std::format("GPU time {:.2f} ms", renderer.gpu_ms()));
        ImGui::SameLine();
        if (ImGui::SmallButton("Reset")) {
            reset();
        }
        ImGui::PushItemWidth(220.0F);
        draw_picture();
        if (const render::TerrainStats* ts = renderer.terrain_stats()) {
            draw_terrain(*ts);
        }
        if (const render::StressStats* ss = renderer.stress_stats()) {
            draw_city(*ss);
        }
        if (renderer.clouds_march_extent()) {
            draw_clouds(renderer);
        }
        ImGui::PopItemWidth();
    }
    ImGui::End();
}

void PerformancePanel::draw_picture() {
    if (!section("Picture")) {
        return;
    }
    slider_on_release("render scale", render_scale_, settings_.render_scale, 0.25, 2.0);
    ImGui::TextUnformatted("anti-aliasing");
    for (const std::uint32_t samples : {1U, 2U, 4U, 8U}) {
        ImGui::SameLine();
        const std::string label = samples == 1 ? "off" : std::format("{}x", samples);
        if (ImGui::RadioButton(label.c_str(), settings_.msaa == samples)) {
            settings_.msaa = samples;
        }
    }
}

void PerformancePanel::draw_terrain(const render::TerrainStats& stats) {
    if (!section("Terrain")) {
        return;
    }
    line(std::format("{} k triangles", stats.triangles / 1000));
    slider("detail distance: pixels per mesh cell", settings_.terrain_lod_pixels, 1.0, 16.0,
           "%.1f px");
    ImGui::TextUnformatted("mesh");
    for (const render::TerrainMesh mesh :
         {render::TerrainMesh::Fixed, render::TerrainMesh::Adaptive, render::TerrainMesh::Fine}) {
        ImGui::SameLine();
        const std::string label{render::terrain_mesh_name(mesh)};
        if (ImGui::RadioButton(label.c_str(), settings_.terrain_mesh == mesh)) {
            settings_.terrain_mesh = mesh;
        }
    }
    ImGui::BeginDisabled(settings_.terrain_mesh == render::TerrainMesh::Fixed);
    slider("height error of flat ground", settings_.terrain_mesh_pixels, 0.25, 8.0, "%.2f px");
    ImGui::EndDisabled();
}

void PerformancePanel::draw_city(const render::StressStats& stats) {
    if (!section("City and trees")) {
        return;
    }
    line(std::format("{} houses and roads, {} trees ({} simple)", stats.unique_visible,
                     stats.instanced_visible, stats.instanced_far));
    slider("smallest house or road", settings_.stress_min_pixels, 0.0, 10.0, "%.1f px");
    slider("simple trees below", settings_.stress_tree_far_pixels, 0.0, 60.0, "%.0f px");
    slider("tree distance (0: no limit)", settings_.stress_tree_distance_m, 0.0, 20000.0, "%.0f m");
    ImGui::Checkbox("sun shadows", &settings_.stress_shadows);
    ImGui::BeginDisabled(!settings_.stress_shadows);
    ImGui::SameLine();
    ImGui::Checkbox("of trees too", &settings_.stress_shadow_trees);
    slider("shortest far shadow", settings_.stress_shadow_far_texels, 1.0, 8.0, "%.1f texels");
    ImGui::EndDisabled();
}

void PerformancePanel::draw_clouds(const render::Renderer& renderer) {
    using render::clouds::Quality;
    if (!section("Clouds")) {
        return;
    }
    for (const Quality q :
         {Quality::Film, Quality::Reference, Quality::High, Quality::Target, Quality::Low}) {
        const std::string label{render::clouds::quality_name(q)};
        if (ImGui::RadioButton(label.c_str(), settings_.clouds_quality == q)) {
            settings_.clouds_quality = q;
            settings_.clouds_tuned.reset();
            settings_.clouds_march_scale = 0.0;
        }
        ImGui::SameLine();
    }
    ImGui::NewLine();
    const auto extent = renderer.clouds_march_extent();
    line(std::format("{} x {} rays{}", extent->width, extent->height,
                     settings_.clouds_tuned ? ", own numbers" : ""));
    double shown = render::clouds::effective_scale(clouds_march_scale_, settings_.clouds_quality);
    slider("cloud resolution", shown, 0.25, 1.0, "%.2f");
    if (ImGui::IsItemActive()) {
        clouds_march_scale_ = shown;
    } else if (ImGui::IsItemDeactivatedAfterEdit()) {
        settings_.clouds_march_scale = clouds_march_scale_;
    } else {
        clouds_march_scale_ = settings_.clouds_march_scale;  // the console may have changed it
    }
    render::clouds::QualityNumbers n =
        settings_.clouds_tuned.value_or(render::clouds::quality_numbers(settings_.clouds_quality));
    bool changed = ImGui::SliderFloat("sharpening", &n.sharpen, 0.0F, 1.5F, "%.2f");
    changed |= ImGui::SliderFloat("softening (calm)", &n.calm, 0.0F, 1.0F, "%.2f");
    changed |= ImGui::SliderFloat("step length", &n.step, 0.5F, 4.0F, "%.1f");
    changed |= ImGui::SliderInt("looks towards the sun", &n.sun_samples, 1, 6);
    if (changed) {
        settings_.clouds_tuned = n;
    }
    ImGui::Checkbox("far clouds once for both eyes", &settings_.clouds_far_view);
    slider("far clouds: kept from last frames", settings_.clouds_keep, 0.0, 0.98, "%.2f");
    slider("light soaking in", settings_.clouds_scatter, 0.0, 1.0, "%.2f");
    double& stratocumulus =
        settings_.clouds_sheets[static_cast<std::size_t>(render::clouds::Sheet::Stratocumulus)];
    double cover = render::clouds::cover_of({settings_.clouds_coverage, stratocumulus});
    slider("low clouds: clear to overcast", cover, 0.0, 1.0, "%.2f");
    if (ImGui::IsItemEdited()) {
        const render::clouds::LowClouds low = render::clouds::low_clouds(cover);
        settings_.clouds_coverage = std::min(low.coverage, renderer.greatest_cloud_coverage());
        stratocumulus = low.stratocumulus;
    }
    slider("cumulus: share of the sky", settings_.clouds_coverage, 0.0,
           renderer.greatest_cloud_coverage(), "%.2f");
    for (std::size_t i = render::clouds::kSheets; i-- > 0;) {
        const auto sheet = static_cast<render::clouds::Sheet>(i);
        const std::string label =
            std::format("{} (from {:.0f} ft)", render::clouds::sheet_name(sheet),
                        std::round(render::clouds::sheet_base(sheet) / 0.3048 / 100.0) * 100.0);
        slider(label.c_str(), settings_.clouds_sheets[i], 0.0, 1.0, "%.2f");
    }
}

void PerformancePanel::reset() {
    settings_.render_scale = start_.render_scale;
    settings_.msaa = start_.msaa;
    settings_.terrain_lod_pixels = start_.terrain_lod_pixels;
    settings_.terrain_mesh = start_.terrain_mesh;
    settings_.terrain_mesh_pixels = start_.terrain_mesh_pixels;
    settings_.stress_min_pixels = start_.stress_min_pixels;
    settings_.stress_tree_far_pixels = start_.stress_tree_far_pixels;
    settings_.stress_tree_distance_m = start_.stress_tree_distance_m;
    settings_.stress_shadows = start_.stress_shadows;
    settings_.stress_shadow_trees = start_.stress_shadow_trees;
    settings_.stress_shadow_far_texels = start_.stress_shadow_far_texels;
    settings_.clouds_march_scale = start_.clouds_march_scale;
    settings_.clouds_quality = start_.clouds_quality;
    settings_.clouds_tuned = start_.clouds_tuned;
    settings_.clouds_scatter = start_.clouds_scatter;
    settings_.clouds_keep = start_.clouds_keep;
    settings_.clouds_far_view = start_.clouds_far_view;
    settings_.clouds_coverage = start_.clouds_coverage;
    settings_.clouds_sheets = start_.clouds_sheets;
}

}  // namespace viper::app
