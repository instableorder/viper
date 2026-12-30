// The performance panel (F5): the render settings that trade picture for GPU
// time, as sliders, beside the GPU time and what is drawn. The console's
// `render NAME VALUE` sets the same values. In VR it is on the monitor's window.
#pragma once

#include <viper/render/renderer.hpp>

namespace viper::app {

class PerformancePanel {
public:
    // The settings and the sky (render::Renderer::set_sky) as they are now are what "Reset" goes
    // back to.
    PerformancePanel(render::RenderSettings& settings, render::clouds::Weather& sky);

    void toggle() noexcept { open_ = !open_; }
    // Draw (when open), main thread.
    void draw(const render::Renderer& renderer);

private:
    void draw_picture();
    void draw_terrain(const render::TerrainStats& stats);
    void draw_city(const render::StressStats& stats);
    void draw_clouds(const render::Renderer& renderer);
    void draw_triangles(const render::Renderer& renderer);
    void draw_rays(const render::Renderer& renderer);
    void reset();

    render::RenderSettings& settings_;
    render::RenderSettings start_;
    render::clouds::Weather& sky_;
    render::clouds::Weather start_sky_;
    bool open_ = false;
    // Dragged values that take effect on release: each new one remakes images.
    double render_scale_;
    double sharp_to_;
    double clouds_march_scale_;
    double clouds_close_scale_ = 1.0;
};

}  // namespace viper::app
