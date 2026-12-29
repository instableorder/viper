#include "exposure.hpp"

#include <cmath>
#include <cstring>

namespace viper::render {

namespace {

// Push constants of exposure.comp.

constexpr double kStartEv100 = 14.0;  // a sunny day, until the first metering

}  // namespace

AutoExposure::AutoExposure(RenderContext& ctx) : ctx_(ctx) {
    Gpu& g = ctx_.gpu();
    buffer_ =
        g.create_buffer(sizeof(ExposureData), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, true, "exposure");
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_COMPUTE_BIT},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_COMPUTE_BIT},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_SHADER_STAGE_COMPUTE_BIT},
    };
    set_layout_ = create_set_layout(g, bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    set_ = ctx_.allocate(set_layout_);
    if (buffer_.buffer == VK_NULL_HANDLE || set_ == VK_NULL_HANDLE) {
        return;
    }
    const ExposureData start{static_cast<float>(1.0 / (1.2 * std::exp2(kStartEv100))),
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

ExposureData AutoExposure::last() const noexcept {
    ExposureData e{};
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
        .image(2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, target.resolved_depth().view,
               VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, ctx_.linear_clamp())
        .write(ctx_.device(), set_);
}

void AutoExposure::add_pass(RenderGraph& graph, VkDescriptorSet frame_set, ViewTarget& source,
                            BufferAccess sky, const ExposureControl& control) {
    const gpu::ExposurePush push{static_cast<float>(control.dt),
                                 static_cast<float>(control.fixed_ev100),
                                 static_cast<float>(control.compensation), 0.0F};
    // Every shader reads the exposure (pre-exposure), the next frames' too,
    // and the CPU reads it back for the overlay: the graph orders this
    // frame's write after all of those and before the next ones.
    graph.add_pass(
        "exposure",
        {{&source.color, Use::SampledCompute}, {&source.resolved_depth(), Use::SampledCompute}},
        {{&buffer_, BufferUse::StorageReadWriteCompute}, sky},
        [this, frame_set, push](PassContext& c) {
            const VkDescriptorSet sets[] = {frame_set, set_};
            vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipe_);
            vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_, 0, 2, sets, 0,
                                    nullptr);
            vkCmdPushConstants(c.cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
            vkCmdDispatch(c.cmd, 1, 1, 1);
            c.dispatch_groups += 1;
        });
    graph.add_pass("exposure out", {},
                   {{&buffer_, BufferUse::StorageReadAll}, {&buffer_, BufferUse::HostRead}}, {});
}

}  // namespace viper::render
