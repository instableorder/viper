// `viper --model FILE`: a viewer for glTF models (row 16, S6). The model
// hangs in the sky at a fixed place, nose north, and the camera orbits it.
// Hinge and slide nodes can be moved by hand to check the pivots and the
// arrow directions of the modelling guide.
//
// Presentation only: it owns a camera and a list of poses, never sim state.
#pragma once

#include "view.hpp"

#include <viper/asset/model.hpp>
#include <viper/render/renderer.hpp>

#include <string>
#include <vector>

namespace viper::app {

class ModelViewer {
public:
    // The model's origin is put at a fixed geodetic point; `id` is what
    // Renderer::add_model() returned for `model`.
    ModelViewer(const asset::Model& model, render::ModelId id);

    // Camera: drag (pixels), wheel steps; home resets it. Distance is metres
    // from the orbit target, which starts at the model's bounding-box centre.
    void orbit(double dx_px, double dy_px);
    void zoom(double steps);
    void home();

    // Moving parts: select the next or previous, nudge its value by `steps`
    // (1 degree or 1 cm each), clear all.
    void select(int direction);
    void nudge(double steps);
    void reset_poses();

    [[nodiscard]] FreeCamera camera() const;
    [[nodiscard]] render::ModelInstance instance() const;

    // "part: hinge_flaperon_l  12.0 deg" for the overlay, empty without parts.
    [[nodiscard]] std::string selected_text() const;
    [[nodiscard]] std::size_t part_count() const noexcept { return parts_.size(); }
    [[nodiscard]] const std::string& summary() const noexcept { return summary_; }

private:
    struct Part {
        std::uint32_t node = 0;
        std::string name;
        bool slide = false;
        double value = 0.0;  // degrees or metres
    };
    render::ModelId id_ = 0;
    std::vector<Part> parts_;
    std::size_t selected_ = 0;
    std::array<double, 3> centre_{};  // orbit target, body axes (x fwd, y right, z down)
    double extent_ = 20.0;            // bounding-box diagonal, metres
    double azimuth_ = 0.0, elevation_ = 0.0, distance_ = 20.0;
    std::string summary_;
};

}  // namespace viper::app
