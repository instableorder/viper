#include "stress_pass.hpp"

#include "shader_types.hpp"

#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

namespace viper::render {

namespace {

static_assert(VIPER_STRESS_MAX_EYES == stress::kMaxEyes &&
              VIPER_STRESS_PLANES == stress::kPlanesPerEye);
static_assert(static_cast<float>(VIPER_STRESS_SIZE_FADE) == stress::kSizeFadeFraction);
constexpr std::uint32_t kSlots = VIPER_STRESS_INSTANCED_SLOTS;
constexpr VkDeviceSize kCommandBytes = sizeof(VkDrawIndexedIndirectCommand);
static_assert(kCommandBytes == 20);
// The instanced meshes' draws come first in the commands buffer, the unique ones after.
constexpr VkDeviceSize kUniqueOffset = kSlots * kCommandBytes;
// The readback: the unique count, then the instanced draws' commands.
constexpr VkDeviceSize kReadbackCommands = 16;
constexpr VkDeviceSize kReadbackBytes = kReadbackCommands + kUniqueOffset;

constexpr VkBufferUsageFlags kStorage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
constexpr VkBufferUsageFlags kUpload = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
constexpr VkBufferUsageFlags kRoundTrip =
    VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT |
    VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT;

std::uint32_t read32(const void* base, VkDeviceSize offset) {
    std::uint32_t v = 0;
    std::memcpy(&v, static_cast<const std::uint8_t*>(base) + offset, sizeof(v));
    return v;
}

}  // namespace

StressPass::StressPass(RenderContext& ctx) : ctx_(ctx) {}

StressPass::~StressPass() {
    Gpu& g = ctx_.gpu();
    sun_maps_.reset();
    pipes_.destroy_all(g);
    const VkDevice d = ctx_.device();
    destroy_pipeline(d, cull_pipe_);
    destroy_layout(d, layout_);
    destroy_layout(d, set_layout_);
    for (VkDescriptorSet& s : sets_) {
        ctx_.free_later(s);
    }
    for (Buffer* b : {&vertices_, &indices_, &instances_, &meshes_, &materials_, &commands_,
                      &counters_, &visible_}) {
        g.destroy_later(*b);
    }
    for (Buffer& b : cull_params_) {
        g.destroy_later(b);
    }
    for (Buffer& b : readback_) {
        g.destroy_later(b);
    }
}

bool StressPass::load(const stress::StressContent& content, bool verify) {
    Gpu& g = ctx_.gpu();
    const auto meshes = content.meshes();
    const auto instances = content.instances();
    const auto materials = content.materials();
    if (loaded_ || meshes.empty() || instances.empty() || materials.empty()) {
        VIPER_LOG_ERROR("render", "stress scene: {}",
                        loaded_ ? "already loaded" : "nothing to draw");
        return false;
    }
    unique_total_ = static_cast<std::uint32_t>(content.instance_count(stress::MeshMode::Unique));
    instanced_total_ =
        static_cast<std::uint32_t>(content.instance_count(stress::MeshMode::Instanced));
    // Required where used: unique meshes draw through firstInstance (the instance's
    // index) and need several draws in one call; the count form is optional.
    if (unique_total_ > 0 && (!g.multi_draw_indirect() || !g.draw_indirect_first_instance())) {
        VIPER_LOG_ERROR(
            "render",
            "stress scene: this GPU lacks {}: the buildings cannot be drawn "
            "with indirect draws (not started)",
            !g.multi_draw_indirect() ? "multiDrawIndirect" : "drawIndirectFirstInstance");
        return false;
    }
    count_draw_ = g.draw_indirect_count();
    verify_ = verify;
    frame_ = content.frame();

    // Mesh table: where each mesh sits in the shared buffers, and the draw slot
    // and visible list of each instanced one.
    std::vector<gpu::StressMesh> table(meshes.size());
    std::vector<std::uint32_t> per_mesh(meshes.size(), 0);
    for (const stress::Instance& i : instances) {
        ++per_mesh[static_cast<std::size_t>(i.mesh)];
    }
    std::uint32_t vertex_base = 0;
    std::uint32_t index_base = 0;
    std::uint32_t list_base = 0;
    for (std::size_t m = 0; m < meshes.size(); ++m) {
        gpu::StressMesh& t = table[m];
        t.first_index = static_cast<int>(index_base);
        t.index_count = static_cast<int>(meshes[m].data.indices.size());
        t.vertex_offset = static_cast<int>(vertex_base);
        t.slot = -1;
        t.far_slot = -1;
        if (meshes[m].mode == stress::MeshMode::Instanced) {
            if (instanced_slots_ >= kSlots) {
                VIPER_LOG_ERROR("render", "stress scene: more than {} instanced meshes", kSlots);
                return false;
            }
            t.slot = static_cast<int>(instanced_slots_++);
            t.list_base = static_cast<int>(list_base);
            instanced_list_base_.push_back(t.list_base);
            list_base += per_mesh[m];
        }
        vertex_base += static_cast<std::uint32_t>(meshes[m].data.vertices.size());
        index_base += static_cast<std::uint32_t>(meshes[m].data.indices.size());
    }

    // The far meshes' lists come after all others: the sun maps' lists hold only those.
    for (std::size_t m = 0; m < meshes.size(); ++m) {
        if (meshes[m].far_mesh < 0) {
            continue;
        }
        gpu::StressMesh& simple = table[static_cast<std::size_t>(meshes[m].far_mesh)];
        simple.list_base = static_cast<int>(list_base);
        instanced_list_base_[static_cast<std::size_t>(simple.slot)] = simple.list_base;
        far_slots_ |= 1U << static_cast<std::uint32_t>(simple.slot);
        table[m].far_slot = simple.slot;
        table[m].far_list_base = simple.list_base;
        list_base += per_mesh[m];
    }

    const VkDeviceSize vbytes = VkDeviceSize{vertex_base} * sizeof(stress::Vertex);
    const VkDeviceSize ibytes = VkDeviceSize{index_base} * sizeof(std::uint32_t);
    const VkDeviceSize inst_bytes = instances.size() * sizeof(gpu::StressInstance);
    const VkDeviceSize mesh_bytes = table.size() * sizeof(gpu::StressMesh);
    const VkDeviceSize mat_bytes = materials.size() * sizeof(gpu::vec4);
    const VkDeviceSize cmd_bytes = kUniqueOffset + std::max(1U, unique_total_) * kCommandBytes;
    const VkDeviceSize vis_bytes = std::max(1U, list_base) * sizeof(std::uint32_t);
    if (unique_total_ > g.limits().maxDrawIndirectCount) {
        VIPER_LOG_ERROR(
            "render",
            "stress scene: {} unique instances are more indirect draws than this GPU takes ({})",
            unique_total_, g.limits().maxDrawIndirectCount);
        return false;
    }
    const VkDeviceSize range = g.limits().maxStorageBufferRange;
    if (inst_bytes > range || mesh_bytes > range || cmd_bytes > range) {
        VIPER_LOG_ERROR("render",
                        "stress scene: {} instances and {} meshes do not fit one storage "
                        "buffer on this GPU (maxStorageBufferRange {} MB)",
                        instances.size(), meshes.size(), range >> 20);
        return false;
    }

    vertices_ = g.create_buffer(vbytes, VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | kUpload, false,
                                "stress vertices");
    indices_ = g.create_buffer(ibytes, VK_BUFFER_USAGE_INDEX_BUFFER_BIT | kUpload, false,
                               "stress indices");
    instances_ = g.create_buffer(inst_bytes, kStorage | kUpload, false, "stress instances");
    meshes_ = g.create_buffer(mesh_bytes, kStorage | kUpload, false, "stress meshes");
    materials_ = g.create_buffer(mat_bytes, kStorage | kUpload, false, "stress materials");
    commands_ = g.create_buffer(cmd_bytes, kRoundTrip, false, "stress commands");
    counters_ = g.create_buffer(16, kRoundTrip, false, "stress counters");
    visible_ = g.create_buffer(vis_bytes, kStorage, false, "stress visible");
    for (std::size_t s = 0; s < kFramesInFlight; ++s) {
        cull_params_[s] = g.create_buffer(sizeof(gpu::StressCull), kStorage, true, "stress cull");
        readback_[s] = g.create_buffer(kReadbackBytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true,
                                       "stress readback");
        if (cull_params_[s].mapped == nullptr || readback_[s].mapped == nullptr) {
            return false;
        }
        std::memset(cull_params_[s].mapped, 0, sizeof(gpu::StressCull));
        std::memset(readback_[s].mapped, 0, kReadbackBytes);
    }
    for (const Buffer* b : {&vertices_, &indices_, &instances_, &meshes_, &materials_, &commands_,
                            &counters_, &visible_}) {
        if (b->buffer == VK_NULL_HANDLE) {
            return false;
        }
    }

    // One staging buffer for the whole upload, filled in place.
    const VkDeviceSize v_at = 0;
    const VkDeviceSize i_at = v_at + vbytes;
    const VkDeviceSize n_at = i_at + ibytes;
    const VkDeviceSize m_at = n_at + inst_bytes;
    const VkDeviceSize c_at = m_at + mesh_bytes;
    const VkDeviceSize t_at = c_at + cmd_bytes;
    Buffer staging =
        g.create_buffer(t_at + mat_bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "stress staging");
    if (staging.mapped == nullptr) {
        g.destroy(staging);
        return false;
    }
    auto* base = static_cast<std::uint8_t*>(staging.mapped);
    for (std::size_t m = 0, v = 0, i = 0; m < meshes.size(); ++m) {
        const stress::MeshData& d = meshes[m].data;
        std::memcpy(base + v_at + v, d.vertices.data(), d.vertices.size() * sizeof(stress::Vertex));
        std::memcpy(base + i_at + i, d.indices.data(), d.indices.size() * sizeof(std::uint32_t));
        v += d.vertices.size() * sizeof(stress::Vertex);
        i += d.indices.size() * sizeof(std::uint32_t);
    }
    for (std::size_t k = 0; k < instances.size(); ++k) {
        const stress::Instance& s = instances[k];
        gpu::StressInstance gi{};
        gi.position = {s.position.x, s.position.y, s.position.z, s.scale};
        gi.sphere = {s.sphere.centre.x, s.sphere.centre.y, s.sphere.centre.z, s.sphere.radius};
        const double yaw = static_cast<double>(s.yaw);
        gi.orient = {static_cast<float>(core::dm::cos(yaw)), static_cast<float>(core::dm::sin(yaw)),
                     s.size, static_cast<float>(s.sinks)};
        gi.mesh = s.mesh;
        gi.material = s.material;
        gi.instanced = table[static_cast<std::size_t>(s.mesh)].slot >= 0 ? 1 : 0;
        gi.height = s.height;
        const double z = static_cast<double>(s.sphere.centre.z);
        const double r = static_cast<double>(s.sphere.radius);
        caster_z_min_ = k == 0 ? z - r : std::min(caster_z_min_, z - r);
        caster_z_max_ = k == 0 ? z + r : std::max(caster_z_max_, z + r);
        std::memcpy(base + n_at + k * sizeof(gi), &gi, sizeof(gi));
    }
    std::memcpy(base + m_at, table.data(), mesh_bytes);
    // The commands: the instanced meshes' draws, fixed but for the instance count
    // the cull writes; the unique ones are written by the cull each frame.
    std::memset(base + c_at, 0, cmd_bytes);
    instanced_commands_.resize(instanced_slots_);
    for (std::size_t m = 0; m < meshes.size(); ++m) {
        if (table[m].slot >= 0) {
            VkDrawIndexedIndirectCommand c{};
            c.indexCount = static_cast<std::uint32_t>(table[m].index_count);
            c.firstIndex = static_cast<std::uint32_t>(table[m].first_index);
            c.vertexOffset = table[m].vertex_offset;
            std::memcpy(base + c_at + static_cast<VkDeviceSize>(table[m].slot) * kCommandBytes, &c,
                        sizeof(c));
            instanced_commands_[static_cast<std::size_t>(table[m].slot)] = c;
        }
    }
    for (std::size_t k = 0; k < materials.size(); ++k) {
        const gpu::vec4 a{materials[k].x, materials[k].y, materials[k].z, 1.0F};
        std::memcpy(base + t_at + k * sizeof(a), &a, sizeof(a));
    }
    g.submit_now([&](VkCommandBuffer cmd) {
        const auto copy = [&](const Buffer& dst, VkDeviceSize at, VkDeviceSize size) {
            if (size > 0) {
                const VkBufferCopy r{at, 0, size};
                vkCmdCopyBuffer(cmd, staging.buffer, dst.buffer, 1, &r);
            }
        };
        copy(vertices_, v_at, vbytes);
        copy(indices_, i_at, ibytes);
        copy(instances_, n_at, inst_bytes);
        copy(meshes_, m_at, mesh_bytes);
        copy(commands_, c_at, cmd_bytes);
        copy(materials_, t_at, mat_bytes);
    });
    g.destroy(staging);
    // submit_now waited for the copies; the graph's first barrier per buffer
    // starts from them.
    for (Buffer* b : {&vertices_, &indices_, &instances_, &meshes_, &materials_, &commands_}) {
        b->stage = b->write_stage = VK_PIPELINE_STAGE_2_COPY_BIT;
        b->access = b->write_access = VK_ACCESS_2_TRANSFER_WRITE_BIT;
    }

    constexpr VkShaderStageFlags kComputeVertex =
        VK_SHADER_STAGE_COMPUTE_BIT | VK_SHADER_STAGE_VERTEX_BIT;
    const BindingDesc bindings[] = {
        {0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kComputeVertex},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_COMPUTE_BIT},
        {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kComputeVertex},
        {3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_COMPUTE_BIT},
        {4, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_COMPUTE_BIT},
        {5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kComputeVertex},
        {6, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_SHADER_STAGE_FRAGMENT_BIT},
    };
    set_layout_ = create_set_layout(g, bindings);
    layout_ = ctx_.pipeline_layout(set_layout_);
    if (layout_ == VK_NULL_HANDLE) {
        return false;
    }
    for (std::size_t s = 0; s < kFramesInFlight; ++s) {
        sets_[s] = ctx_.allocate(set_layout_);
        if (sets_[s] == VK_NULL_HANDLE) {
            return false;
        }
        DescriptorWriter()
            .buffer(0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, instances_)
            .buffer(1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, meshes_)
            .buffer(2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, cull_params_[s])
            .buffer(3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, commands_)
            .buffer(4, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, counters_)
            .buffer(5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, visible_)
            .buffer(6, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, materials_)
            .write(ctx_.device(), sets_[s]);
    }
    cull_pipe_ = create_compute_pipeline(g, "stress_cull.comp", layout_);
    if (cull_pipe_ == VK_NULL_HANDLE) {
        return false;
    }
    cull_groups_ = static_cast<std::uint32_t>((instances.size() + 63) / 64);
    if (cull_groups_ > g.limits().maxComputeWorkGroupCount[0]) {
        VIPER_LOG_ERROR("render",
                        "stress scene: {} instances need more cull groups than this GPU runs",
                        instances.size());
        return false;
    }

    if (verify_) {
        ref_instances_.assign(instances.begin(), instances.end());
        ref_meshes_ = stress::mesh_traits(content);
    }
    stats_.unique_total = unique_total_;
    stats_.instanced_total = instanced_total_;
    stats_.indirect_count = count_draw_;
    loaded_ = true;
    VIPER_LOG_INFO("render",
                   "stress scene: {} unique and {} instanced instances, {} meshes, {:.1f} MB "
                   "geometry, {:.1f} MB instances; {}",
                   unique_total_, instanced_total_, meshes.size(),
                   static_cast<double>(vbytes + ibytes) / 1048576.0,
                   static_cast<double>(inst_bytes) / 1048576.0,
                   count_draw_
                       ? "vkCmdDrawIndexedIndirectCount"
                       : "no drawIndirectCount: fixed-size indirect draw, unused slots empty");
    return true;
}

bool StressPass::create_pipelines(const TargetFormat& format) {
    if (!loaded_ || pipes_.contains(format)) {
        return true;
    }
    Pipes pipes;
    GraphicsPipelineDesc p;
    p.vertex = "stress.vert";
    p.fragment = "stress.frag";
    p.layout = layout_;
    p.front = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    p.color_formats = format.color_formats();
    p.write_masks = format.write_masks(false);  // the static world: no velocity
    p.depth_format = format.depth;
    p.view_mask = format.view_mask();
    p.samples = format.samples;
    p.bindings = {{0, sizeof(stress::Vertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    p.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0}, {1, 0, VK_FORMAT_R32G32B32_SFLOAT, 12}};
    pipes.draw = create_graphics_pipeline(ctx_.gpu(), p);
    p.fragment = "stress.frag+SUN_SHADOWS";
    pipes.draw_shadowed = create_graphics_pipeline(ctx_.gpu(), p);
    const bool ok = pipes.draw != VK_NULL_HANDLE && pipes.draw_shadowed != VK_NULL_HANDLE;
    pipes_.add(format, pipes);
    return ok;
}

void StressPass::retain_pipelines(std::span<const TargetFormat> used) {
    pipes_.retain(ctx_.gpu(), used);
}

void StressPass::read_back(std::uint32_t slot) {
    if (!readback_pending_[slot]) {
        return;
    }
    readback_pending_[slot] = false;
    const void* mem = readback_[slot].mapped;
    stats_.unique_visible = read32(mem, 0);
    std::uint32_t instanced = 0;
    std::uint32_t far_count = 0;
    for (std::uint32_t s = 0; s < instanced_slots_; ++s) {
        const std::uint32_t n = read32(mem, kReadbackCommands + s * kCommandBytes + 4);
        instanced += n;
        far_count += ((far_slots_ >> s) & 1U) != 0 ? n : 0;
    }
    stats_.instanced_visible = instanced;
    stats_.instanced_far = far_count;
    const Expected& e = expected_[slot];
    if (verify_ && e.valid) {
        // Rounding may flip a sphere that sits on a plane: a few of them are not a mismatch.
        const auto differs = [](std::uint32_t got, std::uint32_t want) {
            return (got > want ? got - want : want - got) > std::max(2U, want / 500U);
        };
        ++stats_.checked_frames;
        if (differs(stats_.unique_visible, e.unique) ||
            differs(stats_.instanced_visible, e.instanced) ||
            differs(stats_.instanced_far, e.far_count)) {
            if (++stats_.mismatched_frames <= 3) {
                VIPER_LOG_ERROR("render",
                                "stress cull: the GPU kept {} unique and {} instanced instances "
                                "({} far), the CPU reference {} and {} ({} far)",
                                stats_.unique_visible, stats_.instanced_visible,
                                stats_.instanced_far, e.unique, e.instanced, e.far_count);
            }
        }
    }
}

void StressPass::extract(const Scene& scene, std::span<const CullView> cull, std::uint32_t slot) {
    active_ = false;
    if (!loaded_) {
        return;
    }
    slot %= kFramesInFlight;
    sun_active_ = false;
    sun_redraw_ = false;
    read_back(slot);  // this slot's last frame is done: its fence was waited for
    read_back_shadows(slot);
    // One cull for the main view: its eyes are the first cameras (the VR view's two,
    // or the flat screen's one); the extra views' cameras follow and are not culled for.
    const std::size_t eyes = std::min({scene.views.size(), cull.size(), stress::kMaxEyes});
    if (eyes == 0) {
        return;
    }
    const RenderSettings& rs = scene.settings;
    const auto limit = static_cast<float>(std::max(rs.stress_tree_distance_m, 0.0));
    const auto min_pixels = static_cast<float>(std::max(rs.stress_min_pixels, 0.0));
    const auto far_pixels = static_cast<float>(std::max(rs.stress_tree_far_pixels, 0.0));
    const stress::CullParams params = stress::make_cull_params(
        cull.first(eyes), frame_, {0.0F, limit}, static_cast<float>(rs.stress_fade_fraction),
        min_pixels, far_pixels);
    stats_.tree_distance_m = static_cast<double>(limit);
    stats_.min_pixels = static_cast<double>(min_pixels);
    stats_.tree_far_pixels = static_cast<double>(far_pixels);

    gpu::StressCull u{};
    static_assert(sizeof(u.planes) == sizeof(params.planes),
                  "the CPU and GPU cull plane arrays must match for the copy below");
    std::memcpy(u.planes.data(), params.planes.data(), sizeof(u.planes));
    u.eye = {params.eye.x, params.eye.y, params.eye.z, params.full_mesh_reach};
    u.limits = {params.max_distance[0], params.max_distance[1], params.fade_fraction,
                params.size_reach};
    u.instances = static_cast<int>(unique_total_ + instanced_total_);
    u.eyes = static_cast<int>(params.eyes);
    std::memcpy(cull_params_[slot].mapped, &u, sizeof(u));

    if (verify_) {
        const stress::CullResult r = stress::cull_reference(ref_instances_, ref_meshes_, params);
        expected_[slot] = {static_cast<std::uint32_t>(r.unique.size()),
                           static_cast<std::uint32_t>(r.instanced.size()), r.far_count, true};
    }
    slot_ = slot;
    active_ = true;
    extract_shadows(scene, cull.first(eyes), params);
}

void StressPass::read_back_shadows(std::uint32_t slot) {
    StressSunMaps::Counts c;
    if (!sun_maps_ || !sun_maps_->read_back(slot, c)) {
        return;
    }
    stats_.shadows.buildings = c.buildings;
    stats_.shadows.trees_drawn = c.trees;
    const std::optional<StressSunMaps::Counts> expected =
        std::exchange(expected_casters_[slot], std::nullopt);
    if (!expected) {
        return;
    }
    // As for the scene's cull, rounding may flip a few.
    const auto differs = [](std::uint32_t got, std::uint32_t want) {
        return (got > want ? got - want : want - got) > std::max(2U, want / 500U);
    };
    bool mismatch = false;
    for (std::size_t i = 0; i < c.buildings.size(); ++i) {
        mismatch = mismatch || differs(c.buildings[i], expected->buildings[i]) ||
                   differs(c.trees[i], expected->trees[i]);
    }
    if (mismatch && ++stats_.mismatched_frames <= 3) {
        VIPER_LOG_ERROR("render", "sun maps: the GPU's casters differ from the CPU reference's");
    }
}

void StressPass::extract_shadows(const Scene& scene, std::span<const CullView> eyes,
                                 const stress::CullParams& view) {
    const RenderSettings& rs = scene.settings;
    StressShadowStats& st = stats_.shadows;
    st.enabled = false;
    if (!rs.stress_shadows || sun_failed_) {
        frozen_.reset();
        return;
    }
    if (!sun_maps_) {
        auto maps = std::make_unique<StressSunMaps>(ctx_);
        const StressGeometry geometry{.vertices = &vertices_,
                                      .indices = &indices_,
                                      .instances = &instances_,
                                      .meshes = &meshes_,
                                      .materials = &materials_,
                                      .unique_total = unique_total_,
                                      .instanced_total = instanced_total_,
                                      .cull_groups = cull_groups_,
                                      .instanced_commands = instanced_commands_,
                                      .instanced_list_base = instanced_list_base_,
                                      .set_layout = set_layout_,
                                      .layout = layout_,
                                      .count_draw = count_draw_};
        if (!maps->create(geometry, rs.stress_shadow_size, rs.stress_shadow_levels)) {
            VIPER_LOG_ERROR("render", "sun shadows: cannot make the maps (left off)");
            sun_failed_ = true;
            return;
        }
        sun_maps_ = std::move(maps);
    }
    sim::Vec3 middle{};
    for (const CullView& eye : eyes) {
        middle = middle + eye.eye;
    }
    middle = middle * (1.0 / static_cast<double>(eyes.size()));
    const Mat3d from_ecef = frame_.to_ecef.transposed();

    // A frozen map stays until freezing ends or what casts changes.
    if (!rs.stress_shadow_freeze || rs.stress_shadow_trees != sun_trees_ ||
        rs.stress_shadow_far_texels != sun_.far_texels) {
        frozen_.reset();
    }
    sun_trees_ = rs.stress_shadow_trees;
    // Maps that are kept must hold what a turned head will see.
    sun_view_.reset();
    if (rs.stress_shadow_view_cull && !rs.stress_shadow_freeze) {
        sun_view_ = view;
    }
    if (frozen_) {
        sun_ = *frozen_;
    } else {
        stress::SunMapsInput in;
        in.sun = from_ecef * sim::normalized(scene.sun_dir);
        in.eye = from_ecef * (middle - frame_.origin_ecef);
        in.height_agl = scene.height_agl_m.value_or(in.eye.z);
        in.z_min = caster_z_min_ - 1.0;
        in.z_max = caster_z_max_ + 1.0;
        in.size = sun_maps_->size();
        in.levels = static_cast<int>(sun_maps_->levels());
        in.far_texels = rs.stress_shadow_far_texels;
        sun_ = stress::make_sun_maps(in);
        sun_redraw_ = sun_.active();
        if (rs.stress_shadow_freeze && settled_ && sun_redraw_) {
            frozen_ = sun_;
            VIPER_LOG_INFO("render",
                           "sun shadows frozen: sun {:.1f} degrees up, levels {} to {}, eye "
                           "{:.0f} m above ground",
                           sun_.elevation_deg, sun_.first, sun_.count - 1, in.height_agl);
        }
    }
    sun_active_ = sun_.active();

    st.enabled = true;
    st.trees = rs.stress_shadow_trees;
    st.freeze = rs.stress_shadow_freeze;
    st.size = sun_maps_->size();
    st.levels = sun_maps_->levels();
    st.strength = rs.stress_shadow_strength;
    st.far_texels = sun_.far_texels;
    st.view_cull = sun_view_.has_value();
    st.sun_elevation_deg = sun_.elevation_deg;
    st.d32 = sun_maps_->d32();
    if (!sun_active_) {
        st.buildings = {};
        st.trees_drawn = {};
        return;
    }
    // The casters of levels that are now off are gone from the counts.
    for (int i = 0; i < sun_.first; ++i) {
        st.buildings[static_cast<std::size_t>(i)] = 0;
        st.trees_drawn[static_cast<std::size_t>(i)] = 0;
    }
    sun_maps_->set_receiver(
        slot_, stress::make_sun_receiver(sun_, frame_, eyes[0].eye,
                                         static_cast<float>(rs.stress_shadow_strength)));

    expected_casters_[slot_].reset();
    if (verify_ && sun_redraw_) {
        StressSunMaps::Counts want;
        for (int level = sun_.first; level < sun_.count; ++level) {
            const stress::CasterParams p = stress::make_caster_params(
                sun_, level, sun_trees_, sun_view_ ? &*sun_view_ : nullptr);
            const auto l = static_cast<std::size_t>(level);
            for (const stress::Instance& i : ref_instances_) {
                const stress::MeshMode mode = ref_meshes_[static_cast<std::size_t>(i.mesh)].mode;
                if (stress::casts(p, mode, i.sphere, i.height)) {
                    ++(mode == stress::MeshMode::Unique ? want.buildings : want.trees)[l];
                }
            }
        }
        expected_casters_[slot_] = want;
    }
}

void StressPass::prepare(PrepareContext& ctx) {
    if (!active_) {
        return;
    }
    const std::uint32_t slot = slot_;
    ctx.graph.add_pass("stress clear", {},
                       {{&counters_, BufferUse::TransferDst}, {&commands_, BufferUse::TransferDst}},
                       [this](PassContext& c) {
                           vkCmdFillBuffer(c.cmd, counters_.buffer, 0, VK_WHOLE_SIZE, 0);
                           for (std::uint32_t s = 0; s < instanced_slots_; ++s) {
                               // The instance count of each instanced draw (its second word).
                               vkCmdFillBuffer(c.cmd, commands_.buffer, s * kCommandBytes + 4, 4,
                                               0);
                           }
                           if (!count_draw_ && unique_total_ > 0) {
                               // The draw takes every slot: the ones the cull does not fill
                               // must draw nothing.
                               vkCmdFillBuffer(c.cmd, commands_.buffer, kUniqueOffset,
                                               VkDeviceSize{unique_total_} * kCommandBytes, 0);
                           }
                       });
    ctx.graph.add_pass("stress cull", {},
                       {{&instances_, BufferUse::StorageReadCompute},
                        {&meshes_, BufferUse::StorageReadCompute},
                        {&cull_params_[slot], BufferUse::StorageReadCompute},
                        {&commands_, BufferUse::StorageReadWriteCompute},
                        {&counters_, BufferUse::StorageReadWriteCompute},
                        {&visible_, BufferUse::StorageWriteCompute}},
                       [this, slot, frame_set = ctx.frame_set](PassContext& c) {
                           const VkDescriptorSet sets[] = {frame_set, sets_[slot]};
                           vkCmdBindPipeline(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, cull_pipe_);
                           vkCmdBindDescriptorSets(c.cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout_,
                                                   0, 2, sets, 0, nullptr);
                           vkCmdDispatch(c.cmd, cull_groups_, 1, 1);
                           c.dispatch_groups += cull_groups_;
                       });
    ctx.graph.add_pass(
        "stress readback", {},
        {{&counters_, BufferUse::TransferSrc},
         {&commands_, BufferUse::TransferSrc},
         {&readback_[slot], BufferUse::TransferDst}},
        [this, slot](PassContext& c) {
            const VkBufferCopy count{0, 0, 4};
            vkCmdCopyBuffer(c.cmd, counters_.buffer, readback_[slot].buffer, 1, &count);
            const VkBufferCopy slots{0, kReadbackCommands, kUniqueOffset};
            vkCmdCopyBuffer(c.cmd, commands_.buffer, readback_[slot].buffer, 1, &slots);
        });
    // The fence covers device access only; this transitions the copy to host-readable
    // for read_back(), the same way the exposure readback does.
    ctx.graph.add_pass("stress readback out", {}, {{&readback_[slot], BufferUse::HostRead}}, {});
    readback_pending_[slot] = true;
    if (sun_redraw_) {
        sun_maps_->add_passes(ctx, sun_, sun_trees_, sun_view_ ? &*sun_view_ : nullptr);
    }
}

void StressPass::scene_uses(std::vector<ImageUse>& images, std::vector<BufferAccess>& buffers) {
    if (!active_) {
        return;
    }
    if (sun_active_) {
        images.push_back({&sun_maps_->image(), Use::SampledGraphics});
    }
    buffers.push_back({&vertices_, BufferUse::Vertex});
    buffers.push_back({&indices_, BufferUse::Index});
    buffers.push_back({&instances_, BufferUse::StorageReadGraphics});
    buffers.push_back({&cull_params_[slot_], BufferUse::StorageReadGraphics});
    buffers.push_back({&visible_, BufferUse::StorageReadGraphics});
    buffers.push_back({&materials_, BufferUse::StorageReadGraphics});
    buffers.push_back({&commands_, BufferUse::Indirect});
    buffers.push_back({&counters_, BufferUse::Indirect});
}

void StressPass::draw_scene(PassContext& pass, const ViewContext& view) const {
    const Pipes* p = pipes_.find(view.target.format);
    if (!active_ || p == nullptr) {
        return;
    }
    const VkCommandBuffer cmd = pass.cmd;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                      view.sun_shadows ? p->draw_shadowed : p->draw);
    const VkDescriptorSet sets[] = {view.frame_set, sets_[slot_]};
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 0, 2, sets, 0, nullptr);
    const VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &vertices_.buffer, &zero);
    vkCmdBindIndexBuffer(cmd, indices_.buffer, 0, VK_INDEX_TYPE_UINT32);

    // The scene frame's rotation to ECEF and its place relative to this view's eye.
    const sim::Vec3 t = frame_.origin_ecef - view.ref_eye;
    gpu::StressPush push{};
    const auto row = [&](std::size_t i, double w) {
        const sim::Vec3& r = frame_.to_ecef.r[i];
        return gpu::vec4{static_cast<float>(r.x), static_cast<float>(r.y), static_cast<float>(r.z),
                         static_cast<float>(w)};
    };
    push.row0 = row(0, t.x);
    push.row1 = row(1, t.y);
    push.row2 = row(2, t.z);

    if (unique_total_ > 0) {
        push.instanced = 0;
        vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
        if (count_draw_) {
            vkCmdDrawIndexedIndirectCount(cmd, commands_.buffer, kUniqueOffset, counters_.buffer, 0,
                                          unique_total_, static_cast<std::uint32_t>(kCommandBytes));
        } else {
            vkCmdDrawIndexedIndirect(cmd, commands_.buffer, kUniqueOffset, unique_total_,
                                     static_cast<std::uint32_t>(kCommandBytes));
        }
        ++pass.draws;
    }
    if (instanced_slots_ > 0) {
        push.instanced = 1;
        // Trees receive nothing: per pixel on their few facets it would only be noise.
        if (view.sun_shadows) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p->draw);
        }
        for (std::uint32_t s = 0; s < instanced_slots_; ++s) {
            // Each instanced mesh's kept instances live at its own section of the
            // visible list; the draw reads from there, not from the list's start.
            push.list_base = instanced_list_base_[s];
            vkCmdPushConstants(cmd, layout_, VK_SHADER_STAGE_ALL, 0, sizeof(push), &push);
            vkCmdDrawIndexedIndirect(cmd, commands_.buffer, s * kCommandBytes, 1,
                                     static_cast<std::uint32_t>(kCommandBytes));
            ++pass.draws;
        }
    }
}

}  // namespace viper::render
