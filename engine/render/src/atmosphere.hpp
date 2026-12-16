// Atmosphere (Hillaire 2020): the transmittance and multiple-scattering
// tables (rebuilt when the haze changes), the sky-view table, the sky's
// irradiance (spherical harmonics, for ambient light) and the haze volume
// (aerial perspective, one for all views, aligned with the sky) every frame,
// and the sky drawn where nothing else was.
// The tables are bound for every pipeline through the frame set.
#pragma once

#include "context.hpp"

#include <viper/render/graph.hpp>

#include <vector>

namespace viper::render {

class Atmosphere {
public:
    static constexpr double kBottomRadiusKm = 6360.0;
    static constexpr double kTopRadiusKm = 6460.0;

    // Depth of the haze volume (frame.atmo.w) for an eye at this height
    // above the ellipsoid: past the horizon and the summits beyond it.
    [[nodiscard]] static double aerial_range_km(double eye_height_m);

    explicit Atmosphere(RenderContext& ctx);
    Atmosphere(const Atmosphere&) = delete;
    Atmosphere& operator=(const Atmosphere&) = delete;
    Atmosphere(Atmosphere&&) = delete;
    Atmosphere& operator=(Atmosphere&&) = delete;
    ~Atmosphere();

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    [[nodiscard]] const Image& transmittance() const noexcept { return transmittance_; }
    [[nodiscard]] const Image& multiscatter() const noexcept { return multiscatter_; }
    [[nodiscard]] const Image& skyview() const noexcept { return skyview_; }
    [[nodiscard]] const Image& aerial() const noexcept { return aerial_; }
    // Sky irradiance at the eye, second-order spherical harmonics (9 x vec4).
    [[nodiscard]] const Buffer& sky_irradiance() const noexcept { return irradiance_; }

    // The compute passes for this frame. `mie` is the haze scale the frame
    // uniforms carry; the static tables are rebuilt when it changes.
    void add_passes(RenderGraph& graph, VkDescriptorSet frame_set, double mie);
    // The tables as read by the scene pass.
    [[nodiscard]] std::vector<ImageUse> scene_uses();
    [[nodiscard]] std::vector<BufferAccess> scene_buffers();

    // False (logged) if a pipeline cannot be built.

    [[nodiscard]] bool create_pipelines(const TargetFormat& format);
    void draw_sky(PassContext& ctx, VkDescriptorSet frame_set) const;

private:
    RenderContext& ctx_;
    bool ok_ = false;
    Image transmittance_;
    Image multiscatter_;
    Image skyview_;
    Image aerial_;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet set_ = VK_NULL_HANDLE;  // storage views of the tables
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkPipeline transmittance_pipe_ = VK_NULL_HANDLE;
    VkPipeline multiscatter_pipe_ = VK_NULL_HANDLE;
    VkPipeline skyview_pipe_ = VK_NULL_HANDLE;
    VkPipeline aerial_pipe_ = VK_NULL_HANDLE;
    VkPipeline irradiance_pipe_ = VK_NULL_HANDLE;
    Buffer irradiance_;
    VkPipeline sky_pipe_ = VK_NULL_HANDLE;
    double tables_mie_ = -1.0;  // haze scale the static tables were built for
};

}  // namespace viper::render
