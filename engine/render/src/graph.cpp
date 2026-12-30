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
            return {
                depth ? VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL
                      : VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT |
                    (depth ? VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT
                           : VK_PIPELINE_STAGE_2_NONE),
                VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT |
                    (depth ? VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT : VK_ACCESS_2_NONE)};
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
        case Use::StorageReadWrite:
            return {VK_IMAGE_LAYOUT_GENERAL, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                    VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT};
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

State required(BufferUse use) {
    constexpr VkPipelineStageFlags2 kGraphics =
        VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
    constexpr VkPipelineStageFlags2 kShaders = kGraphics | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    const auto s = [](VkPipelineStageFlags2 stage, VkAccessFlags2 access) {
        return State{VK_IMAGE_LAYOUT_UNDEFINED, stage, access};
    };
    switch (use) {
        case BufferUse::TransferSrc:
            return s(VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);
        case BufferUse::TransferDst:
            return s(VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
        case BufferUse::Vertex:
            return s(VK_PIPELINE_STAGE_2_VERTEX_ATTRIBUTE_INPUT_BIT,
                     VK_ACCESS_2_VERTEX_ATTRIBUTE_READ_BIT);
        case BufferUse::Index:
            return s(VK_PIPELINE_STAGE_2_INDEX_INPUT_BIT, VK_ACCESS_2_INDEX_READ_BIT);
        case BufferUse::Indirect:
            return s(VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT, VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);
        case BufferUse::Uniform: return s(kShaders, VK_ACCESS_2_UNIFORM_READ_BIT);
        case BufferUse::StorageReadGraphics:
            return s(kGraphics, VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
        case BufferUse::StorageReadWriteFragment:
            return s(VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                     VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        case BufferUse::StorageReadCompute:
            return s(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
        case BufferUse::StorageWriteCompute:
            return s(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        case BufferUse::StorageReadWriteCompute:
            return s(VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                     VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        case BufferUse::StorageReadAll: return s(kShaders, VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
        case BufferUse::HostRead: return s(VK_PIPELINE_STAGE_2_HOST_BIT, VK_ACCESS_2_HOST_READ_BIT);
    }
    return s(VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
             VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT);
}

// The tracked state of an image or a buffer (buffers have no layout).
struct Tracked {
    VkImageLayout* layout;  // null for buffers
    VkPipelineStageFlags2& stage;
    VkAccessFlags2& access;
    VkPipelineStageFlags2& write_stage;
    VkAccessFlags2& write_access;
};

struct Dependency {
    VkPipelineStageFlags2 src_stage;
    VkAccessFlags2 src_access;
    VkPipelineStageFlags2 dst_stage;
    VkAccessFlags2 dst_access;
    VkImageLayout old_layout;
    VkImageLayout new_layout;
};

// One use after the tracked state: the dependency it needs, if any.
bool step(const Tracked& t, const State& want, Dependency& out) {
    const VkImageLayout layout = t.layout != nullptr ? *t.layout : VK_IMAGE_LAYOUT_UNDEFINED;
    const bool prior_write = (t.access & kWrites) != 0;
    const bool now_write = (want.access & kWrites) != 0;
    if (layout == want.layout && !prior_write && !now_write) {
        // Read after read: no barrier between the readers, but a new kind
        // of reader must wait for the last write like the first ones did.
        const bool covered = (want.stage & ~t.stage) == 0 && (want.access & ~t.access) == 0;
        t.stage |= want.stage;
        t.access |= want.access;
        if (covered || t.write_stage == VK_PIPELINE_STAGE_2_NONE) {
            return false;
        }
        out = {t.write_stage, t.write_access, want.stage, want.access, layout, layout};
        return true;
    }
    out = {t.stage == VK_PIPELINE_STAGE_2_NONE ? VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT : t.stage,
           t.access & kWrites,
           want.stage == VK_PIPELINE_STAGE_2_NONE ? VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT
                                                  : want.stage,
           want.access,
           layout,
           want.layout};
    if (now_write) {
        t.write_stage = VK_PIPELINE_STAGE_2_NONE;  // the state itself is the write
        t.write_access = VK_ACCESS_2_NONE;
    } else if (prior_write) {
        t.write_stage = t.stage;  // readers from now on wait for this write
        t.write_access = t.access & kWrites;
    }
    if (t.layout != nullptr) {
        *t.layout = want.layout;
    }
    t.stage = want.stage;
    t.access = want.access;
    return true;
}

}  // namespace

PassBarriers derive_barriers(std::span<const ImageUse> images,
                             std::span<const BufferAccess> buffers) {
    PassBarriers out;
    Dependency d{};
    for (const ImageUse& u : images) {
        Image& img = *u.image;
        const Tracked t{&img.layout, img.stage, img.access, img.write_stage, img.write_access};
        if (!step(t, required(u.use, img.aspect), d)) {
            continue;
        }
        VkImageMemoryBarrier2 b{};
        b.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
        b.srcStageMask = d.src_stage;
        b.srcAccessMask = d.src_access;
        b.dstStageMask = d.dst_stage;
        b.dstAccessMask = d.dst_access;
        b.oldLayout = d.old_layout;
        b.newLayout = d.new_layout;
        b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = img.image;
        b.subresourceRange = {img.aspect, 0, VK_REMAINING_MIP_LEVELS, 0, VK_REMAINING_ARRAY_LAYERS};
        out.images.push_back(b);
    }
    for (const BufferAccess& u : buffers) {
        Buffer& buf = *u.buffer;
        const Tracked t{nullptr, buf.stage, buf.access, buf.write_stage, buf.write_access};
        if (!step(t, required(u.use), d)) {
            continue;
        }
        VkBufferMemoryBarrier2 b{};
        b.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2;
        b.srcStageMask = d.src_stage;
        b.srcAccessMask = d.src_access;
        b.dstStageMask = d.dst_stage;
        b.dstAccessMask = d.dst_access;
        b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.buffer = buf.buffer;
        b.offset = 0;
        b.size = VK_WHOLE_SIZE;
        out.buffers.push_back(b);
    }
    return out;
}

RenderGraph::RenderGraph(Gpu& gpu) : gpu_(gpu) {
    create_queries(32);
}

RenderGraph::~RenderGraph() {
    if (queries_ != VK_NULL_HANDLE) {
        vkDestroyQueryPool(gpu_.device(), queries_, nullptr);
    }
    if (counters_ != VK_NULL_HANDLE) {
        vkDestroyQueryPool(gpu_.device(), counters_, nullptr);
    }
}

std::vector<DrawCounts> sum_draw_counts(std::span<const std::string> names,
                                        std::span<const std::uint64_t> numbers) {
    std::vector<DrawCounts> all;
    for (std::size_t i = 0; i < names.size(); ++i) {
        const auto of = numbers.subspan(3 * i, 3);
        if (of[0] == 0) {
            continue;
        }
        auto at = std::ranges::find(all, names[i], &DrawCounts::name);
        if (at == all.end()) {
            at = all.insert(all.end(), DrawCounts{.name = names[i]});
        }
        at->triangles += of[0];
        at->in_view += of[1];
        at->pixels += of[2];
    }
    return all;
}

std::string draw_counts_text(const DrawCounts& c) {
    const auto millions = [](std::uint64_t n) { return static_cast<double>(n) * 1.0e-6; };
    return std::format(
        "{}: {:.2f} M triangles, {:.2f} M in view of all eyes, {:.1f} M pixels, {:.1f} each",
        c.name, millions(c.triangles), millions(c.in_view), millions(c.pixels),
        c.in_view > 0 ? millions(c.pixels) / millions(c.in_view) : 0.0);
}

DrawCount::DrawCount(VkCommandBuffer cmd, VkQueryPool pool, std::uint32_t query)
    : cmd_(cmd), pool_(pool), query_(query) {
    vkCmdBeginQuery(cmd_, pool_, query_, 0);
}

DrawCount::~DrawCount() {
    if (pool_ != VK_NULL_HANDLE) {
        vkCmdEndQuery(cmd_, pool_, query_);
    }
}

DrawCount RenderGraph::count(VkCommandBuffer cmd, std::string_view name, std::uint32_t views) {
    std::vector<std::string>& counted = counted_[slot_];
    if (!counting_ || views == 0 || counters_ == VK_NULL_HANDLE ||
        counted.size() + views > kMostCounted) {
        return {};
    }
    const auto query = slot_ * kMostCounted + static_cast<std::uint32_t>(counted.size());
    // In rendering for several views a query takes as many, and the GPU may put the counts into
    // any.
    counted.insert(counted.end(), views, std::string{name});
    return {cmd, counters_, query};
}

void RenderGraph::read_counts() {
    counts_.clear();
    std::vector<std::string>& names = counted_[slot_];
    if (names.empty()) {
        return;
    }
    std::vector<std::uint64_t> numbers(3 * names.size());
    if (vkGetQueryPoolResults(gpu_.device(), counters_, slot_ * kMostCounted,
                              static_cast<std::uint32_t>(names.size()),
                              numbers.size() * sizeof(std::uint64_t), numbers.data(),
                              3 * sizeof(std::uint64_t), VK_QUERY_RESULT_64_BIT) == VK_SUCCESS) {
        counts_ = sum_draw_counts(names, numbers);
    }
    names.clear();
}

void RenderGraph::create_queries(std::uint32_t passes) {
    if (!gpu_.timestamps()) {
        return;
    }
    if (queries_ != VK_NULL_HANDLE) {
        // Frames in flight may still write the old pool.
        gpu_.defer([d = gpu_.device(), q = queries_] { vkDestroyQueryPool(d, q, nullptr); });
        queries_ = VK_NULL_HANDLE;
    }
    VkQueryPoolCreateInfo ci{};
    ci.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
    ci.queryType = VK_QUERY_TYPE_TIMESTAMP;
    ci.queryCount = kSlots * stamps_per_slot(passes);
    if (vkCreateQueryPool(gpu_.device(), &ci, nullptr, &queries_) != VK_SUCCESS) {
        queries_ = VK_NULL_HANDLE;
        capacity_ = 0;
        return;
    }
    capacity_ = passes;
    for (std::uint32_t i = 0; i < kSlots; ++i) {
        slot_names_[i].clear();  // their timestamps were in the old pool
        slot_counts_[i].clear();
    }
}

void RenderGraph::write_stamp(VkCommandBuffer cmd, std::uint32_t boundary) const {
    // One stage for every boundary. Each interval is this pass's finish minus the
    // previous pass's finish, not the pass's own execution time: a stamp waits for
    // earlier work but does not hold back later work, so overlapped work is charged
    // to the earlier pass.
    vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT, queries_,
                         first_stamp(slot_, capacity_) + boundary);
}

BoundaryTimes boundary_times(std::span<const std::uint64_t> stamps, double period_ns) {
    BoundaryTimes out;
    if (stamps.size() < 2) {
        return out;
    }
    const double to_ms = period_ns * 1e-6;
    out.pass_ms.reserve(stamps.size() - 1);
    for (std::size_t i = 0; i + 1 < stamps.size(); ++i) {
        out.pass_ms.push_back(stamps[i + 1] >= stamps[i]
                                  ? static_cast<double>(stamps[i + 1] - stamps[i]) * to_ms
                                  : 0.0);
    }
    if (stamps.back() >= stamps.front()) {
        out.span_ms = static_cast<double>(stamps.back() - stamps.front()) * to_ms;
    }
    return out;
}

void RenderGraph::begin(std::uint32_t slot) {
    slot_ = slot % kSlots;
    passes_.clear();
    read_counts();
    const std::vector<std::string>& names = slot_names_[slot_];
    if (names.empty()) {
        return;
    }
    std::vector<std::uint64_t> ts(stamps_per_slot(static_cast<std::uint32_t>(names.size())), 0);
    bool have_times = false;
    if (queries_ != VK_NULL_HANDLE) {
        have_times = vkGetQueryPoolResults(
                         gpu_.device(), queries_, first_stamp(slot_, capacity_),
                         static_cast<std::uint32_t>(ts.size()), ts.size() * sizeof(std::uint64_t),
                         ts.data(), sizeof(std::uint64_t), VK_QUERY_RESULT_64_BIT) == VK_SUCCESS;
    }
    if (!have_times) {
        ++untimed_frames_;  // every raw time below stays 0; the row must show it
    }
    const BoundaryTimes times =
        have_times ? boundary_times(ts, static_cast<double>(gpu_.timestamp_period_ns()))
                   : BoundaryTimes{std::vector<double>(names.size(), 0.0), 0.0};
    frame_span_ms_ = times.span_ms;
    std::vector<PassStats> next(names.size());
    for (std::size_t i = 0; i < names.size(); ++i) {
        next[i].name = names[i];
        const PassContext& c = slot_counts_[slot_][i];
        next[i].draws = c.draws;
        next[i].triangles = c.triangles;
        next[i].dispatch_groups = c.dispatch_groups;
        const double ms = times.pass_ms[i];
        next[i].raw_ms = ms;
        // Smooth against the previous value of the same pass, if it existed.
        const auto prev = std::find_if(stats_.begin(), stats_.end(),
                                       [&](const PassStats& s) { return s.name == names[i]; });
        next[i].gpu_ms = prev != stats_.end() ? prev->gpu_ms + (ms - prev->gpu_ms) * 0.1 : ms;
    }
    stats_ = std::move(next);
}

void RenderGraph::add_pass(std::string_view name, std::vector<ImageUse> uses,
                           std::function<void(PassContext&)> record) {
    passes_.push_back({std::string{name}, std::move(uses), {}, std::move(record)});
}

void RenderGraph::add_pass(std::string_view name, std::vector<ImageUse> uses,
                           std::vector<BufferAccess> buffers,
                           std::function<void(PassContext&)> record) {
    passes_.push_back({std::string{name}, std::move(uses), std::move(buffers), std::move(record)});
}

void RenderGraph::execute(VkCommandBuffer cmd) {
    VIPER_PROFILE_ZONE("render.graph");
    if (queries_ != VK_NULL_HANDLE && passes_.size() > capacity_) {
        create_queries(std::max(capacity_ * 2, static_cast<std::uint32_t>(passes_.size())));
    }
    const auto count = static_cast<std::uint32_t>(passes_.size());
    if (queries_ != VK_NULL_HANDLE) {
        vkCmdResetQueryPool(cmd, queries_, first_stamp(slot_, capacity_),
                            stamps_per_slot(capacity_));
    }
    if (counting_ && counters_ == VK_NULL_HANDLE) {
        VkQueryPoolCreateInfo ci{};
        ci.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
        ci.queryType = VK_QUERY_TYPE_PIPELINE_STATISTICS;
        ci.queryCount = kSlots * kMostCounted;
        ci.pipelineStatistics = VK_QUERY_PIPELINE_STATISTIC_INPUT_ASSEMBLY_PRIMITIVES_BIT |
                                VK_QUERY_PIPELINE_STATISTIC_CLIPPING_PRIMITIVES_BIT |
                                VK_QUERY_PIPELINE_STATISTIC_FRAGMENT_SHADER_INVOCATIONS_BIT;
        if (vkCreateQueryPool(gpu_.device(), &ci, nullptr, &counters_) != VK_SUCCESS) {
            counters_ = VK_NULL_HANDLE;
        }
    }
    if (counting_ && counters_ != VK_NULL_HANDLE) {
        vkCmdResetQueryPool(cmd, counters_, slot_ * kMostCounted, kMostCounted);
    }
    slot_names_[slot_].clear();
    slot_counts_[slot_].assign(count, PassContext{});
    described_.clear();
    executed_.resize(count);
    for (std::uint32_t p = 0; p < passes_.size(); ++p) {
        Pass& pass = passes_[p];
        Executed& done = executed_[p];
        done.uses.resize(pass.uses.size() + pass.buffers.size());
        std::size_t n = 0;
        for (const ImageUse& u : pass.uses) {
            done.uses[n].first = u.image->name;
            done.uses[n++].second = use_name(u.use);
        }
        for (const BufferAccess& u : pass.buffers) {
            done.uses[n].first = u.buffer->name;
            done.uses[n++].second = use_name(u.use);
        }
        const bool timed = queries_ != VK_NULL_HANDLE;
        if (timed) {
            // The boundary before this pass, ahead of its barriers: the barrier and layout
            // transition work belongs to the pass it prepares, not to a gap before it.
            write_stamp(cmd, p);
        }
        const PassBarriers barriers = derive_barriers(pass.uses, pass.buffers);
        if (!barriers.images.empty() || !barriers.buffers.empty()) {
            VkDependencyInfo dep{};
            dep.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
            dep.imageMemoryBarrierCount = static_cast<std::uint32_t>(barriers.images.size());
            dep.pImageMemoryBarriers = barriers.images.data();
            dep.bufferMemoryBarrierCount = static_cast<std::uint32_t>(barriers.buffers.size());
            dep.pBufferMemoryBarriers = barriers.buffers.data();
            vkCmdPipelineBarrier2(cmd, &dep);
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
        ctx.graph = this;
        if (pass.record) {
            pass.record(ctx);
        }
        if (label) {
            vkCmdEndDebugUtilsLabelEXT(cmd);
        }
        slot_names_[slot_].push_back(pass.name);
        slot_counts_[slot_][p] = ctx;
        done.name = std::move(pass.name);
    }
    if (queries_ != VK_NULL_HANDLE) {
        write_stamp(cmd, count);  // the end of the last pass: the frame's closing boundary
    }
    passes_.clear();
}

const std::vector<std::string>& RenderGraph::describe() const {
    if (described_.empty()) {
        for (std::size_t p = 0; p < executed_.size(); ++p) {
            std::string line = std::format("{:2} {}:", p, executed_[p].name);
            for (const auto& [resource, use] : executed_[p].uses) {
                line += std::format(" {} ({})", resource.empty() ? "?" : resource, use);
            }
            described_.push_back(std::move(line));
        }
    }
    return described_;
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
        case Use::StorageReadWrite: return "storage read/write";
        case Use::TransferSrc: return "copy from";
        case Use::TransferDst: return "copy to";
        case Use::Present: return "present";
    }
    return "?";
}

std::string_view use_name(BufferUse use) noexcept {
    switch (use) {
        case BufferUse::TransferSrc: return "copy from";
        case BufferUse::TransferDst: return "copy to";
        case BufferUse::Vertex: return "vertices";
        case BufferUse::Index: return "indices";
        case BufferUse::Indirect: return "indirect draw arguments";
        case BufferUse::Uniform: return "uniform";
        case BufferUse::StorageReadGraphics: return "storage read";
        case BufferUse::StorageReadWriteFragment: return "storage read/write";
        case BufferUse::StorageReadCompute: return "storage read, compute";
        case BufferUse::StorageWriteCompute: return "storage write";
        case BufferUse::StorageReadWriteCompute: return "storage read/write";
        case BufferUse::StorageReadAll: return "read by all shaders";
        case BufferUse::HostRead: return "host read";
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
