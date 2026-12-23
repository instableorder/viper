#include "stress_load.hpp"

#include <viper/core/binary_io.hpp>
#include <viper/core/log.hpp>
#include <viper/platform/platform.hpp>
#include <viper/render/renderer.hpp>
#include <viper/render/stress_content.hpp>
#include <viper/render/stress_scene.hpp>
#include <viper/terrain/service.hpp>

#include <filesystem>
#include <format>

namespace viper::app {

namespace {

// The octaves of the surface function the drawn terrain shows: its nodes
// sample at about this wavelength near the ground (stress scene objects float
// or sink a little where a coarser node is drawn, accepted).
constexpr double kGroundWavelengthM = 16.0;

}  // namespace

StressLoad load_stress_scene(render::Renderer& renderer,
                             const terrain::EnvironmentService* environment, const std::string& id,
                             bool verify) {
    namespace stress = render::stress;
    StressLoad out;
    out.exit_code = 2;
    stress::SceneFile scene;
    std::vector<std::uint8_t> bytes;
    std::string error;
    if (id == "generated") {
        scene = stress::make_test_scene(stress::test_scene_anchor(), 1);
        bytes = stress::write_scene(scene);
    } else {
        std::filesystem::path path{id};
        if (id.find('/') == std::string::npos && id.find('\\') == std::string::npos &&
            path.extension() != ".vscene") {
            path = platform::cache_dir() / "stress" / (id + ".vscene");
        }
        if (!core::read_file(path, bytes) || !stress::read_scene(bytes, scene, error)) {
            VIPER_LOG_ERROR("app", "--stress {}: {}", id,
                            error.empty() ? std::format("cannot read {}", path.string()) : error);
            return out;
        }
        VIPER_LOG_INFO("app", "stress scene {} from {}", id, path.string());
    }

    const stress::HeightFn ground = [environment](double lat, double lon) -> std::optional<double> {
        if (environment == nullptr) {
            return 0.0;
        }
        return environment->surface().height(lat, lon, 31, kGroundWavelengthM);
    };
    stress::BuildStats st;
    const stress::StressContent content = stress::build_content(scene, ground, {}, st);
    VIPER_LOG_INFO("app",
                   "stress scene {}: {} buildings, {} ribbon pieces, {} trees ({} footprints "
                   "unusable, {} buildings and {} trees off the theatre's heights); {} vertices",
                   id, st.buildings, st.ribbon_chunks, st.trees, st.buildings_skipped_ring,
                   st.buildings_skipped_ground, st.trees_skipped_ground, st.vertices);
    if (content.instances().empty()) {
        VIPER_LOG_ERROR("app", "--stress {}: nothing of it lies on this theatre's heights", id);
        return out;
    }
    if (!renderer.add_stress_scene(content, verify)) {
        out.exit_code = 5;
        return out;
    }
    out.ok = true;
    out.info.scene = id;
    out.info.scene_hash = std::format("{:016x}", stress::scene_hash(bytes));
    out.info.buildings = static_cast<std::uint32_t>(st.buildings);
    out.info.ribbon_chunks = static_cast<std::uint32_t>(st.ribbon_chunks);
    out.info.trees = static_cast<std::uint32_t>(st.trees);
    return out;
}

}  // namespace viper::app
