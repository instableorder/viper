#include <viper/core/profile.hpp>
#include <viper/render/graph.hpp>

#include <algorithm>
#include <format>

namespace viper::render {

namespace {

struct State {
    VkImageLayout layout;
    VkPipelineStageFlags2 stage;
    VkAccessFlags2 access;
};

constexpr VkAccessFlags2 kWrites = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT |
                                   VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
                                   VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
                                   VK_ACCESS_2_TRANSFER_WRITE_BIT | VK_ACCESS_2_SHADER_WRITE_BIT;

State required(Use use, VkImageAspectFlags aspect) {
    const bool depth = (aspect & VK_IMAGE_ASPECT_DEPTH_BIT) != 0;
    switch (use) {
        case Use::ResolveWrite:
            // Resolves happen in the colour attachment output stage, also for
            // depth; the depth stages are added so either reading holds.
            return {depth ? VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL
                          : VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                    VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT |
                        (depth ? VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT
                               : VK_PIPELINE_STAGE_2_NONE),
                    VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT |
                        (depth ? VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT
                               : VK_ACCESS_2_NONE)};
        case Use::ColorWrite:
            return {VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                    VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                    VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT};
        case Use::DepthWrite:
            return {VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                    VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                        VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                    VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
                        VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT};
        case Use::DepthTest:
            return {VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                        VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                    VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT};
        case Use::SampledGraphics:
            return {VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                    VK_ACCESS_2_SHADER_SAMPLED_READ_BIT};
        case Use::SampledCompute:
            return {VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT};
        case Use::StorageWrite:
            return {VK_IMAGE_LAYOUT_GENERAL, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                    VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT};
        case Use::TransferSrc:
            // All transfer commands: copies (screenshots) and blits (the VR mirror).
            return {VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT,
                    VK_ACCESS_2_TRANSFER_READ_BIT};
        case Use::TransferDst:
            return {VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT,
                    VK_ACCESS_2_TRANSFER_WRITE_BIT};
        case Use::Present:
            return {VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_PIPELINE_STAGE_2_NONE, VK_ACCESS_2_NONE};
    }
    return {VK_IMAGE_LAYOUT_GENERAL, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
            VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT};
}

}  // namespace

RenderGraph::RenderGraph(Gpu& gpu) : gpu_(gpu) {
    if (gpu_.timestamps()) {
        VkQueryPoolCreateInfo ci{};
        ci.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
        ci.queryType = VK_QUERY_TYPE_TIMESTAMP;
        ci.queryCount = kSlots * kMaxPasses * 2;
        vkCreateQueryPool(gpu_.device(), &ci, nullptr, &queries_);
    }
}

RenderGraph::~RenderGraph() {
    if (queries_ != VK_NULL_HANDLE) {
        vkDestroyQueryPool(gpu_.device(), queries_, nullptr);
    }
}

void RenderGraph::begin(std::uint32_t slot) {
    slot_ = slot % kSlots;
    passes_.clear();
    const std::vector<std::string>& names = slot_names_[slot_];
    if (names.empty()) {
        return;
    }
    std::vector<std::uint64_t> ts(names.size() * 2, 0);
    bool have_times = false;
    if (queries_ != VK_NULL_HANDLE) {
        have_times = vkGetQueryPoolResults(
                         gpu_.device(), queries_, slot_ * kMaxPasses * 2,
                         static_cast<std::uint32_t>(ts.size()), ts.size() * sizeof(std::uint64_t),
                         ts.data(), sizeof(std::uint64_t), VK_QUERY_RESULT_64_BIT) == VK_SUCCESS;
    }
    std::vector<PassStats> next(names.size());
    for (std::size_t i = 0; i < names.size(); ++i) {
        next[i].name = names[i];
        const PassContext& c = slot_counts_[slot_][i];
        next[i].draws = c.draws;
        next[i].triangles = c.triangles;
        next[i].dispatch_groups = c.dispatch_groups;
        double ms = 0.0;
        if (have_times && ts[2 * i + 1] >= ts[2 * i]) {
            ms = static_cast<double>(ts[2 * i + 1] - ts[2 * i]) *
                 static_cast<double>(gpu_.timestamp_period_ns()) * 1e-6;
        }
        // Smooth against the previous value of the same pass, if it existed.
        const auto prev = std::find_if(stats_.begin(), stats_.end(),
                                       [&](const PassStats& s) { return s.name == names[i]; });
        next[i].gpu_ms = prev != stats_.end() ? prev->gpu_ms + (ms - prev->gpu_ms) * 0.1 : ms;
    }
    stats_ = std::move(next);
}

void RenderGraph::add_pass(std::string_view name, std::vector<ImageUse> uses,
                           std::function<void(PassContext&)> record) {
    passes_.push_back({std::string{name}, std::move(uses), std::move(record)});
}

void RenderGraph::execute(VkCommandBuffer cmd) {
    VIPER_PROFILE_ZONE("render.graph");
    const auto count =
        static_cast<std::uint32_t>(std::min<std::size_t>(passes_.size(), kMaxPasses));
    if (queries_ != VK_NULL_HANDLE) {
        vkCmdResetQueryPool(cmd, queries_, slot_ * kMaxPasses * 2, kMaxPasses * 2);
    }
    slot_names_[slot_].clear();
    slot_counts_[slot_].assign(count, PassContext{});
    std::vector<VkImageMemoryBarrier2> barriers;
    described_.clear();
    for (std::uint32_t p = 0; p < passes_.size(); ++p) {
        Pass& pass = passes_[p];
        barriers.clear();
        std::string line = std::format("{:2} {}:", p, pass.name);
        for (const ImageUse& u : pass.uses) {
            line += std::format(" {} ({})", u.image->name.empty() ? "?" : u.image->name,
                                use_name(u.use));
        }
        described_.push_back(std::move(line));
        for (const ImageUse& u : pass.uses) {
            Image& img = *u.image;
            const State want = required(u.use, img.aspect);
            const bool prior_write = (img.access & kWrites) != 0;
            const bool now_write = (want.access & kWrites) != 0;
            if (img.layout == want.layout && !prior_write && !now_write) {
                img.stage |= want.stage;  // read after read: no barrier, widen the readers
                img.access |= want.access;
                continue;
            }
            VkImageMemoryBarrier2 b{};
            b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
            b.srcStageMask = img.stage == VK_PIPELINE_STAGE_2_NONE
                                 ? VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT
                                 : img.stage;
            b.srcAccessMask = img.access & kWrites;
            b.dstStageMask = want.stage == VK_PIPELINE_STAGE_2_NONE
                                 ? VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT
                                 : want.stage;
            b.dstAccessMask = want.access;
            b.oldLayout = img.layout;
            b.newLayout = want.layout;
            b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            b.image = img.image;
            b.subresourceRange = {img.aspect, 0, VK_REMAINING_MIP_LEVELS, 0,
                                  VK_REMAINING_ARRAY_LAYERS};
            barriers.push_back(b);
            img.layout = want.layout;
            img.stage = want.stage;
            img.access = want.access;
        }
        if (!barriers.empty()) {
            VkDependencyInfo dep{};
            dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
            dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(barriers.size());
            dep.pImageMemoryBarriers = barriers.data();
            vkCmdPipelineBarrier2(cmd, &dep);
        }
        const bool timed = queries_ != VK_NULL_HANDLE && p < count;
        if (timed) {
            vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, queries_,
                                 slot_ * kMaxPasses * 2 + p * 2);
        }
        const bool label = vkCmdBeginDebugUtilsLabelEXT != nullptr;
        if (label) {
            VkDebugUtilsLabelEXT l{};
            l.sType = VK_STRUCTURE_TYPE_DEBUG_UTILS_LABEL_EXT;
            l.pLabelName = pass.name.c_str();
            vkCmdBeginDebugUtilsLabelEXT(cmd, &l);
        }
        PassContext ctx;
        ctx.cmd = cmd;
        if (pass.record) {
            pass.record(ctx);
        }
        if (label) {
            vkCmdEndDebugUtilsLabelEXT(cmd);
        }
        if (timed) {
            vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT, queries_,
                                 slot_ * kMaxPasses * 2 + p * 2 + 1);
        }
        if (p < count) {
            slot_names_[slot_].push_back(pass.name);
            slot_counts_[slot_][p] = ctx;
        }
    }
    passes_.clear();
}

std::string_view use_name(Use use) noexcept {
    switch (use) {
        case Use::ColorWrite: return "colour write";
        case Use::DepthWrite: return "depth write";
        case Use::DepthTest: return "depth test";
        case Use::ResolveWrite: return "resolve";
        case Use::SampledGraphics: return "sampled";
        case Use::SampledCompute: return "sampled, compute";
        case Use::StorageWrite: return "storage write";
        case Use::TransferSrc: return "copy from";
        case Use::TransferDst: return "copy to";
        case Use::Present: return "present";
    }
    return "?";
}

double RenderGraph::gpu_total_ms() const noexcept {
    double t = 0.0;
    for (const PassStats& s : stats_) {
        t += s.gpu_ms;
    }
    return t;
}

}  // namespace viper::render
