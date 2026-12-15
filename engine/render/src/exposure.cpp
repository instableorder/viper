#include "exposure.hpp"

#include <cmath>
#include <cstring>

namespace viper::render {

namespace {

// Push constants of exposure.comp.
struct ExposurePush {
    float dt;
    float fixed_ev100;
    float compensation;
    float pad;
};

constexpr double kStartEv100 = 14.0;  // a sunny day, until the first metering

}  // namespace

AutoExposure::AutoExposure(RenderContext& ctx) : ctx_(ctx) {
    Gpu& g = ctx_.gpu();
    buffer_ =
        g.create_buffer(sizeof(ExposureGpu), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "exposure");
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_COMPUTE_BIT},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_COMPUTE_BIT},
    };
    set_layout_ = create_set_layout(g, bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    set_ = ctx_.allocate(set_layout_);
    if (buffer_.buffer == VK_NULL_HANDLE || set_ == VK_NULL_HANDLE) {
        return;
    }
    const ExposureGpu start{static_cast<float>(1.0 / (1.2 * std::exp2(kStartEv100))),
                            static_cast<float>(kStartEv100), 0.0F, 0.0F};
    std::memcpy(buffer_.mapped, &start, sizeof(start));
    pipe_ = create_compute_pipeline(g, "exposure.comp", layout_);
    ok_ = pipe_ != VK_NULL_HANDLE;
}

AutoExposure::~AutoExposure() {
    const VkDevice d = ctx_.device();
    destroy_pipeline(d, pipe_);
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    ctx_.gpu().destroy(buffer_);
}

ExposureGpu AutoExposure::last() const noexcept {
    ExposureGpu e{};
    if (buffer_.mapped != nullptr) {
        std::memcpy(&e, buffer_.mapped, sizeof(e));
    }
    return e;
}

void AutoExposure::set_source(const ViewTarget& target) {
    if (!ok_ || !target.valid()) {
        return;
    }
    DescriptorWriter()
        .image(0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, target.color.view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, ctx_.linear_clamp())
        .buffer(1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, buffer_)
        .write(ctx_.device(), set_);
}

void AutoExposure::add_pass(RenderGraph& graph, VkDescriptorSet frame_set, ViewTarget& source,
                            const ExposureControl& control) {
    const ExposurePush push{static_cast<float>(control.dt), static_cast<float>(control.fixed_ev100),
                            static_cast<float>(control.compensation), 0.0F};
    graph.add_pass(
        "exposure", {{&source.color, Use::SampledCompute}},
        [this, frame_set, push](PassContext& c) {
            // Every earlier read of the exposure (this frame's and the frames
            // before, in submission order) happens before the write.
            memory_barrier(
                c.cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_NONE,
                VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
            const VkDescriptorSet sets[] = {frame_set, set_};
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipe_);
            vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0, 2, sets, 0,
                                    nullptr);
            vkCmdPushConstants(c.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
            vkCmdDispatch(c.cmd, 1, 1, 1);
            c.dispatch_groups += 1;
            // The write is visible to every later shader and to the host.
            memory_barrier(c.cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                           VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                           VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT | VK_PIPELINE_STAGE_2_HOST_BIT,
                           VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_HOST_READ_BIT);
        });
}

}  // namespace viper::render
