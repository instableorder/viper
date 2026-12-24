#include "eye_mask_pass.hpp"

#include "eye_mask.h"
#include "shader_types.hpp"

#include <viper/core/log.hpp>
#include <viper/render/eye_mask.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace viper::render {

namespace {

struct Vertex {
    float x, y, eye;
};

constexpr double dbl(float v) noexcept {
    return static_cast<double>(v);
}

// A triangle cut by four edges has at most seven corners; rounding may add some.
using Polygon = std::array<float2, 16>;

// Keeps the part of a convex polygon where a x + b y <= c.
std::size_t clip(const Polygon& in, std::size_t n, Polygon& out, double a, double b, double c) {
    std::size_t m = 0;
    for (std::size_t i = 0; i < n && m + 2 <= out.size(); ++i) {
        const float2 p = in[i];
        const float2 q = in[(i + 1) % n];
        const double dp = a * dbl(p.x) + b * dbl(p.y) - c;
        const double dq = a * dbl(q.x) + b * dbl(q.y) - c;
        if (dp <= 0.0) {
            out[m++] = p;
        }
        if ((dp < 0.0 && dq > 0.0) || (dp > 0.0 && dq < 0.0)) {
            const auto t = static_cast<float>(dp / (dp - dq));
            out[m++] = {p.x + t * (q.x - p.x), p.y + t * (q.y - p.y)};
        }
    }
    return m;
}

}  // namespace

float2 eye_mask_position(const Fov& fov, float2 vertex) noexcept {
    const gpu::vec2 ndc =
        gpu::eye_mask_ndc({static_cast<float>(fov.left), static_cast<float>(fov.right),
                           static_cast<float>(fov.up), static_cast<float>(fov.down)},
                          {vertex.x, vertex.y});
    return {ndc.x, ndc.y};
}

double eye_mask_hidden_share(std::span<const float2> triangles, const Fov& fov) noexcept {
    double area = 0.0;
    for (std::size_t t = 0; t + 2 < triangles.size(); t += 3) {
        Polygon a{triangles[t], triangles[t + 1], triangles[t + 2]};
        Polygon b{};
        std::size_t n = clip(a, 3, b, -1.0, 0.0, fov.left);
        n = clip(b, n, a, 1.0, 0.0, fov.right);
        n = clip(a, n, b, 0.0, 1.0, fov.up);
        n = clip(b, n, a, 0.0, -1.0, fov.down);
        double twice = 0.0;
        for (std::size_t i = 0; i < n; ++i) {
            const float2 p = a[i];
            const float2 q = a[(i + 1) % n];
            twice += dbl(p.x) * dbl(q.y) - dbl(q.x) * dbl(p.y);
        }
        area += 0.5 * std::abs(twice);
    }
    return area / ((fov.left + fov.right) * (fov.up + fov.down));
}

EyeMaskPass::EyeMaskPass(RenderContext& ctx)
    : ctx_(ctx), layout_(ctx.pipeline_layout(VK_NULL_HANDLE)) {}

EyeMaskPass::~EyeMaskPass() {
    pipes_.destroy_all(ctx_.gpu());
    ctx_.gpu().destroy(vertices_);
    destroy_layout(ctx_.device(), layout_);
}

void EyeMaskPass::set_mesh(std::span<const float2> left, std::span<const float2> right) {
    Gpu& g = ctx_.gpu();
    g.destroy_later(vertices_);  // frames in flight may still draw it
    counts_ = {};
    log_share_ = false;
    const std::size_t n = left.size() + right.size();
    if (n == 0) {
        return;
    }
    vertices_ = g.create_buffer(sizeof(Vertex) * n, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, true,
                                "eye mask vertices");
    if (vertices_.buffer == VK_NULL_HANDLE) {
        return;  // logged: the scene draws without a mask
    }
    auto* out = static_cast<Vertex*>(vertices_.mapped);
    for (const float2 v : left) {
        *out++ = {v.x, v.y, 0.0F};
    }
    for (const float2 v : right) {
        *out++ = {v.x, v.y, 1.0F};
    }
    counts_ = {static_cast<std::uint32_t>(left.size()), static_cast<std::uint32_t>(right.size())};
    log_share_ = true;
}

bool EyeMaskPass::create_pipelines(const TargetFormat& format) {
    if (pipes_.contains(format)) {
        return true;
    }
    GraphicsPipelineDesc d;
    d.vertex = "eye_mask.vert";
    d.fragment = "eye_mask.frag";
    d.layout = layout_;
    d.bindings = {{0, sizeof(Vertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    d.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0}};
    d.cull = VK_CULL_MODE_NONE;
    d.color_formats = format.color_formats();
    d.write_masks.assign(d.color_formats.size(), 0U);
    d.depth_format = format.depth;
    d.view_mask = format.view_mask();
    d.samples = format.samples;
    const VkPipeline pipe = create_graphics_pipeline(ctx_.gpu(), d);
    if (pipe == VK_NULL_HANDLE) {
        return false;
    }
    pipes_.add(format, {pipe});
    return true;
}

void EyeMaskPass::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
}

void EyeMaskPass::extract(const Scene& scene, std::span<const CullView> /*cull*/,
                          std::uint32_t /*slot*/) {
    if (!log_share_ || scene.views.size() < 2) {
        return;
    }
    log_share_ = false;
    const auto* v = static_cast<const Vertex*>(vertices_.mapped);
    std::array<double, 2> share{};
    for (std::size_t eye = 0; eye < 2; ++eye) {
        std::vector<float2> mesh(counts_[eye]);
        std::transform(v, v + counts_[eye], mesh.begin(),
                       [](const Vertex& p) { return float2{p.x, p.y}; });
        v += counts_[eye];
        share[eye] = eye_mask_hidden_share(mesh, scene.views[eye].fov);
    }
    VIPER_LOG_INFO("render",
                   "eye mask: {} and {} vertices, hiding {:.1f} % of the left eye's image and "
                   "{:.1f} % of the right's",
                   counts_[0], counts_[1], share[0] * 100.0, share[1] * 100.0);
    constexpr double kPlausible = 0.4;
    if (std::max(share[0], share[1]) > kPlausible) {
        VIPER_LOG_WARN("render", "eye mask: that is a lot; --no-eye-mask turns it off");
    }
}

void EyeMaskPass::draw_scene(PassContext& pass, const ViewContext& view) const {
    const Pipes* p = pipes_.find(view.target.format);
    const std::uint32_t n = counts_[0] + counts_[1];
    if (p == nullptr || n == 0) {
        return;
    }
    const VkDeviceSize offset = 0;
    vkCmdBindPipeline(pass.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->pipe);
    vkCmdBindDescriptorSets(pass.cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 1,
                            &view.frame_set, 0, nullptr);
    vkCmdBindVertexBuffers(pass.cmd, 0, 1, &vertices_.buffer, &offset);
    vkCmdDraw(pass.cmd, n, 1, 0, 0);
    ++pass.draws;
    pass.triangles += n / 3;
}

}  // namespace viper::render
