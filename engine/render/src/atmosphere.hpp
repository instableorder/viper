// Atmosphere (Hillaire 2020): the transmittance and multiple-scattering
// tables (rebuilt when the haze changes), the sky-view table, the sky's
// irradiance (spherical harmonics, for ambient light) and the haze volume
// (aerial perspective, one for all views, aligned with the sky) every frame,
// and the sky drawn where nothing else was.
// The tables are bound for every pipeline through the frame set.
//
// A feature (feature.hpp, kSky): prepare runs the table passes once for
// all views, and views that ask for the sky get it drawn. The tables
// themselves are frame data: every view's scene pass reads them
// (table_uses), whatever it draws.
#pragma once

#include "context.hpp"
#include "feature.hpp"
#include "shader_types.hpp"

#include <viper/render/graph.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

namespace viper::render {

class Atmosphere final : public Feature {
public:
    static constexpr double kBottomRadiusKm = 6360.0;
    static constexpr double kTopRadiusKm = 6460.0;

    // Depth of the haze volume (frame.atmo.w) for an eye at this height
    // above the ellipsoid: past the horizon and the summits beyond it.
    [[nodiscard]] static double aerial_range_km(double eye_height_m);

    explicit Atmosphere(RenderContext& ctx);
    ~Atmosphere() override;

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    [[nodiscard]] const Image& transmittance() const noexcept { return transmittance_; }
    [[nodiscard]] const Image& multiscatter() const noexcept { return multiscatter_; }
    [[nodiscard]] const Image& skyview() const noexcept { return skyview_; }
    [[nodiscard]] const Image& aerial() const noexcept { return aerial_; }
    // Sky irradiance at the eye, second-order spherical harmonics (9 x vec4).
    // What clouds leave the air from place to place (shaders/air_places.glsl), read if
    // FrameUniforms::cloud_look says so. For the frame of a slot: VIPER_PLACES squared of them.
    void set_air_places(std::span<const gpu::AirPlace> places, std::uint32_t slot);
    [[nodiscard]] Image& air_places() noexcept { return air_places_; }
    [[nodiscard]] VkSampler repeating() const noexcept { return repeating_; }
    [[nodiscard]] const Buffer& sky_irradiance() const noexcept { return irradiance_; }
    // For a compute pass that reads it.
    [[nodiscard]] BufferAccess sky_irradiance_in_compute() noexcept {
        return {&irradiance_, BufferUse::StorageReadCompute};
    }

    // The mist of the frame uniforms.
    void set_mist(const float4& mist) noexcept { mist_ = mist; }

    [[nodiscard]] std::string_view name() const override { return "sky"; }
    [[nodiscard]] FeatureMask bit() const override { return features::kSky; }
    // The haze scale the frame uniforms carry; the static tables are
    // rebuilt when it changes.
    void extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) override;
    // The table passes, once for all views.
    void prepare(PrepareContext& ctx) override;
    // The tables and the sky irradiance as every scene pass reads them.
    void table_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& buffers);
    [[nodiscard]] bool create_pipelines(const TargetFormat& format) override;
    void retain_pipelines(std::span<const TargetFormat> used) override;
    // The sky, where the terrain left depth cleared.
    void draw_scene(PassContext& pass, const ViewContext& view) const override;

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
    Image air_places_;
    std::array<Buffer, kFramesInFlight> air_staging_{};
    std::optional<std::uint32_t> new_air_;  // the slot whose places are to be taken over
    VkSampler repeating_ = VK_NULL_HANDLE;
    Buffer irradiance_;
    struct Pipes {
        VkPipeline sky = VK_NULL_HANDLE;
        void destroy(Gpu& gpu) { gpu.destroy_later(sky); }
    };
    FormatCache<Pipes> pipes_;
    double mie_ = 1.0;
    double tables_mie_ = -1.0;  // haze scale the static tables were built for,
    float4 mist_{};
    float4 tables_mist_{};  // and the mist
};

}  // namespace viper::render
