// Render graph barrier derivation (R4): which barriers a sequence of declared
// uses gets. No GPU: derive_barriers only reads and updates the state that
// images and buffers carry.
#include "test_harness.hpp"

#include <viper/render/graph.hpp>

#include <bit>
#include <cstdint>
#include <string>
#include <vector>

using namespace viper::render;

namespace {

// Distinct fake handles; nothing dereferences them.
template <typename T>
T fake(std::uintptr_t n) {
    return std::bit_cast<T>(n);
}

Image color_image() {
    Image img;
    img.image = fake<VkImage>(0x1000);
    img.name = "colour";
    return img;
}

Buffer buffer() {
    Buffer b;
    b.buffer = fake<VkBuffer>(0x2000);
    b.name = "data";
    return b;
}

bool has(VkFlags64 mask, VkFlags64 bits) {
    return (mask & bits) == bits;
}

}  // namespace

VIPER_TEST("render graph: first write transitions from undefined, a read then waits for it") {
    Image img = color_image();
    PassBarriers b = derive_barriers(std::vector<ImageUse>{{&img, Use::ColorWrite}}, {});
    CHECK(b.images.size() == 1);
    CHECK(b.images[0].oldLayout == VK_IMAGE_LAYOUT_UNDEFINED);
    CHECK(b.images[0].newLayout == VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
    CHECK(b.images[0].srcAccessMask == VK_ACCESS_2_NONE);

    b = derive_barriers(std::vector<ImageUse>{{&img, Use::SampledGraphics}}, {});
    CHECK(b.images.size() == 1);
    CHECK(b.images[0].srcStageMask == VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT);
    CHECK(has(b.images[0].srcAccessMask, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT));
    CHECK(has(b.images[0].dstStageMask, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT));
    CHECK(b.images[0].newLayout == VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
}

VIPER_TEST("render graph: a pass that reads and writes a storage image waits for the one before") {
    Image img = color_image();
    (void)derive_barriers(std::vector<ImageUse>{{&img, Use::StorageReadWrite}}, {});
    PassBarriers b = derive_barriers(std::vector<ImageUse>{{&img, Use::StorageReadWrite}}, {});
    CHECK(b.images.size() == 1);
    CHECK(b.images[0].oldLayout == VK_IMAGE_LAYOUT_GENERAL);
    CHECK(b.images[0].newLayout == VK_IMAGE_LAYOUT_GENERAL);
    CHECK(has(b.images[0].srcAccessMask, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT));
    CHECK(has(b.images[0].dstAccessMask,
              VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT));

    b = derive_barriers(std::vector<ImageUse>{{&img, Use::SampledGraphics}}, {});
    CHECK(b.images.size() == 1);
    CHECK(has(b.images[0].srcAccessMask, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT));
}

VIPER_TEST("render graph: the same read twice needs no barrier") {
    Image img = color_image();
    (void)derive_barriers(std::vector<ImageUse>{{&img, Use::ColorWrite}}, {});
    (void)derive_barriers(std::vector<ImageUse>{{&img, Use::SampledGraphics}}, {});
    const PassBarriers b = derive_barriers(std::vector<ImageUse>{{&img, Use::SampledGraphics}}, {});
    CHECK(b.images.empty());
}

VIPER_TEST("render graph: a new kind of reader waits for the last write, not the readers") {
    // Colour attachment write, sampled by a fragment shader, then by compute
    // (the exposure meter): compute must still see the attachment write.
    Image img = color_image();
    (void)derive_barriers(std::vector<ImageUse>{{&img, Use::ColorWrite}}, {});
    (void)derive_barriers(std::vector<ImageUse>{{&img, Use::SampledGraphics}}, {});
    const PassBarriers b = derive_barriers(std::vector<ImageUse>{{&img, Use::SampledCompute}}, {});
    CHECK(b.images.size() == 1);
    CHECK(b.images[0].srcStageMask == VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT);
    CHECK(has(b.images[0].srcAccessMask, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT));
    CHECK(b.images[0].dstStageMask == VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT);
    CHECK(b.images[0].oldLayout == b.images[0].newLayout);
}

VIPER_TEST("render graph: a write after reads waits for every reader, without access") {
    Image img = color_image();
    (void)derive_barriers(std::vector<ImageUse>{{&img, Use::ColorWrite}}, {});
    (void)derive_barriers(std::vector<ImageUse>{{&img, Use::SampledGraphics}}, {});
    (void)derive_barriers(std::vector<ImageUse>{{&img, Use::SampledCompute}}, {});
    const PassBarriers b = derive_barriers(std::vector<ImageUse>{{&img, Use::ColorWrite}}, {});
    CHECK(b.images.size() == 1);
    CHECK(has(b.images[0].srcStageMask,
              VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT));
    CHECK(b.images[0].srcAccessMask == VK_ACCESS_2_NONE);
}

VIPER_TEST("render graph: buffers get barriers like images, without layouts") {
    // The terrain vertex buffer: copied to, drawn from, copied to again the
    // next frame (write after read across frames).
    Buffer vb = buffer();
    PassBarriers b = derive_barriers({}, std::vector<BufferAccess>{{&vb, BufferUse::TransferDst}});
    CHECK(b.buffers.size() == 1);
    CHECK(b.buffers[0].srcAccessMask == VK_ACCESS_2_NONE);

    b = derive_barriers({}, std::vector<BufferAccess>{{&vb, BufferUse::Vertex}});
    CHECK(b.buffers.size() == 1);
    CHECK(b.buffers[0].srcStageMask == VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT);
    CHECK(b.buffers[0].srcAccessMask == VK_ACCESS_2_TRANSFER_WRITE_BIT);
    CHECK(b.buffers[0].dstStageMask == VK_PIPELINE_STAGE_2_VERTEX_ATTRIBUTE_INPUT_BIT);
    CHECK(b.buffers[0].dstAccessMask == VK_ACCESS_2_VERTEX_ATTRIBUTE_READ_BIT);
    CHECK(b.buffers[0].buffer == vb.buffer && b.buffers[0].size == VK_WHOLE_SIZE);

    b = derive_barriers({}, std::vector<BufferAccess>{{&vb, BufferUse::Vertex}});
    CHECK(b.buffers.empty());

    b = derive_barriers({}, std::vector<BufferAccess>{{&vb, BufferUse::TransferDst}});
    CHECK(b.buffers.size() == 1);
    CHECK(b.buffers[0].srcStageMask == VK_PIPELINE_STAGE_2_VERTEX_ATTRIBUTE_INPUT_BIT);
    CHECK(b.buffers[0].srcAccessMask == VK_ACCESS_2_NONE);
}

VIPER_TEST("render graph: the exposure buffer is written once, then read by shaders and the host") {
    Buffer e = buffer();
    (void)derive_barriers({}, std::vector<BufferAccess>{{&e, BufferUse::StorageReadWriteCompute}});
    const PassBarriers b = derive_barriers(
        {}, std::vector<BufferAccess>{{&e, BufferUse::StorageReadAll}, {&e, BufferUse::HostRead}});
    CHECK(b.buffers.size() == 2);
    // Both readers wait for the compute write.
    for (const VkBufferMemoryBarrier2& x : b.buffers) {
        CHECK(x.srcStageMask == VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT);
        CHECK(has(x.srcAccessMask, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT));
    }
    CHECK(b.buffers[1].dstStageMask == VK_PIPELINE_STAGE_2_HOST_BIT);
    // The next frame's write waits for every reader.
    const PassBarriers next =
        derive_barriers({}, std::vector<BufferAccess>{{&e, BufferUse::StorageReadWriteCompute}});
    CHECK(next.buffers.size() == 1);
    CHECK(has(next.buffers[0].srcStageMask,
              VK_PIPELINE_STAGE_2_HOST_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT));
}

VIPER_TEST("render graph: present ends in the present layout") {
    Image img = color_image();
    (void)derive_barriers(std::vector<ImageUse>{{&img, Use::ColorWrite}}, {});
    const PassBarriers b = derive_barriers(std::vector<ImageUse>{{&img, Use::Present}}, {});
    CHECK(b.images.size() == 1);
    CHECK(b.images[0].newLayout == VK_IMAGE_LAYOUT_PRESENT_SRC_KHR);
    CHECK(b.images[0].dstStageMask == VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT);
}

VIPER_TEST(
    "render graph: GPU-culled indirect arguments, cleared, written by compute, read, cleared") {
    Buffer cmds = buffer();
    // Frame 1: cleared by a copy, filled by the cull pass, read by the draw.
    (void)derive_barriers({}, std::vector<BufferAccess>{{&cmds, BufferUse::TransferDst}});
    PassBarriers b =
        derive_barriers({}, std::vector<BufferAccess>{{&cmds, BufferUse::StorageReadWriteCompute}});
    CHECK(b.buffers.size() == 1);
    CHECK(b.buffers[0].srcStageMask == VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT);
    CHECK(has(b.buffers[0].srcAccessMask, VK_ACCESS_2_TRANSFER_WRITE_BIT));
    CHECK(b.buffers[0].dstStageMask == VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT);

    b = derive_barriers({}, std::vector<BufferAccess>{{&cmds, BufferUse::Indirect}});
    CHECK(b.buffers.size() == 1);
    CHECK(b.buffers[0].srcStageMask == VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT);
    CHECK(has(b.buffers[0].srcAccessMask, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT));
    CHECK(b.buffers[0].dstStageMask == VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT);
    CHECK(b.buffers[0].dstAccessMask == VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT);

    // Frame 2's clear waits for the indirect read of frame 1.
    b = derive_barriers({}, std::vector<BufferAccess>{{&cmds, BufferUse::TransferDst}});
    CHECK(b.buffers.size() == 1);
    CHECK(has(b.buffers[0].srcStageMask, VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT));
    CHECK(b.buffers[0].dstStageMask == VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT);
    CHECK(use_name(BufferUse::Indirect) == "indirect draw arguments");
}

VIPER_TEST("render graph: N passes use N + 1 boundary stamps, slots do not overlap") {
    CHECK(stamps_per_slot(0) == 1);
    CHECK(stamps_per_slot(5) == 6);
    CHECK(first_stamp(0, 32) == 0);
    CHECK(first_stamp(1, 32) == 33);  // slot 1 starts right after slot 0's last boundary
    CHECK(first_stamp(1, 32) + 32 == 2 * stamps_per_slot(32) - 1);
}

VIPER_TEST("render graph: a pass is the difference of the two stamps around it") {
    // Boundaries: frame begin, after pass 0, after pass 1, after pass 2. 1000 ticks of 1000 ns.
    const std::vector<std::uint64_t> stamps{1000, 3000, 3500, 9000};
    const BoundaryTimes t = boundary_times(stamps, 1000.0);
    CHECK(t.pass_ms.size() == 3);
    CHECK(t.pass_ms[0] == 2.0);
    CHECK(t.pass_ms[1] == 0.5);
    CHECK(t.pass_ms[2] == 5.5);
    CHECK(t.span_ms == 8.0);  // the passes partition the span
}

VIPER_TEST("render graph: a stamp that runs backwards costs 0 and shows in the span") {
    const std::vector<std::uint64_t> stamps{1000, 4000, 3000, 6000};
    const BoundaryTimes t = boundary_times(stamps, 1000.0);
    CHECK(t.pass_ms[1] == 0.0);
    CHECK(t.span_ms == 5.0);
    CHECK(t.pass_ms[0] + t.pass_ms[1] + t.pass_ms[2] == 6.0);
    CHECK(boundary_times(std::vector<std::uint64_t>{7}, 1000.0).pass_ms.empty());
}

VIPER_TEST("render graph: what the GPU counted is added up by name") {
    // The ground is drawn for two eyes: two queries, of which the GPU may fill in one or both.
    const std::vector<std::string> names{"ground", "ground", "sky", "fires", "fires", "ground"};
    const std::vector<std::uint64_t> numbers{100, 60, 3000, 0, 0, 0, 1, 1, 9000,
                                             0,   0,  0,    0, 0, 0, 5, 4, 200};
    const std::vector<DrawCounts> all = sum_draw_counts(names, numbers);
    CHECK(all.size() == 2);
    CHECK(all[0].name == "ground" && all[0].triangles == 105);
    CHECK(all[0].in_view == 64 && all[0].pixels == 3200);
    CHECK(all[1].name == "sky" && all[1].pixels == 9000);
    CHECK(draw_counts_text({"ground", 5'100'000, 2'300'000, 25'070'000}) ==
          "ground: 5.10 M triangles, 2.30 M in view of all eyes, 25.1 M pixels, 10.9 each");
}
