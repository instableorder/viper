// Automatic exposure. Shading is in physical units (luminance, cd/m2; the
// sun is about 120,000 lux) and every shader multiplies its result by the
// pre-exposure before writing the scene target, so the HDR target holds
// values near display range and half floats do not overflow.
//
// Each frame a compute pass builds a histogram of the scene's luminance
// (log2, centre-weighted), averages the middle of it (30th to 95th
// percentile), turns that into an EV100 the way a camera meters (average
// luminance times 100 / 12.5) and moves the exposure towards it smoothly.
// The result stays on the GPU: the next frame's shaders read it from the
// frame set (binding 5), so nothing waits for a readback.
#pragma once

#include "context.hpp"
#include "view_target.hpp"

namespace viper::render {

// Mirrors Exposure in shaders/common.glsl (std430).
struct ExposureGpu {
    float pre_exposure;       // scene target value per cd/m2
    float ev100;              // exposure value the pre-exposure was made from
    float average_luminance;  // metered, cd/m2
    float initialised;        // 0 until the first metering: the next one snaps
};

struct ExposureControl {
    double dt = 1.0 / 60.0;     // s since the last frame
    double fixed_ev100 = 0.0;   // 0: automatic
    double compensation = 0.0;  // EV; positive is brighter
};

class AutoExposure {
public:
    explicit AutoExposure(RenderContext& ctx);
    AutoExposure(const AutoExposure&) = delete;
    AutoExposure& operator=(const AutoExposure&) = delete;
    AutoExposure(AutoExposure&&) = delete;
    AutoExposure& operator=(AutoExposure&&) = delete;
    ~AutoExposure();

    [[nodiscard]] bool ok() const noexcept { return ok_; }
    [[nodiscard]] const Buffer& buffer() const noexcept { return buffer_; }
    // The last value the GPU wrote (a frame or two old): for the overlay.
    [[nodiscard]] ExposureGpu last() const noexcept;

    // Read from this target from now on (only while the GPU is idle).
    void set_source(const ViewTarget& target);
    // Meter the scene target (view 0) and update the exposure for the next frame.
    void add_pass(RenderGraph& graph, VkDescriptorSet frame_set, ViewTarget& source,
                  const ExposureControl& control);

private:
    RenderContext& ctx_;
    bool ok_ = false;
    Buffer buffer_;  // host-visible: initialised from the CPU, read for the overlay
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkDescriptorSet set_ = VK_NULL_HANDLE;
    VkPipelineLayout layout_ = VK_NULL_HANDLE;
    VkPipeline pipe_ = VK_NULL_HANDLE;
};

}  // namespace viper::render
