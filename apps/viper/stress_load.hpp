// --stress ID: load a stress scene into the renderer (features::kStress,
// DR-56). "generated" is a tiny scene made in code (no OpenStreetMap data),
// what the CI smoke run draws; any other id is the file
// <cache dir>/stress/<id>.vscene that tools/stress/extract_osm.py wrote on this
// machine (a path, or a name ending in .vscene, is used as given).
#pragma once

#include <viper/bench/bench.hpp>

#include <string>

namespace viper::render {
class Renderer;
}
namespace viper::terrain {
class EnvironmentService;
}

namespace viper::app {

struct StressLoad {
    bool ok = false;
    int exit_code = 0;       // when not ok: 2 the scene cannot be read, 5 the GPU cannot take it
    bench::StressInfo info;  // what the bench row states about the scene
};

// Builds the scene's meshes and instances on the theatre's ground (objects off
// the theatre's heights are skipped and counted), and gives them to the renderer.
// `environment` null: flat ground at the ellipsoid.
[[nodiscard]] StressLoad load_stress_scene(render::Renderer& renderer,
                                           const terrain::EnvironmentService* environment,
                                           const std::string& id, bool verify);

}  // namespace viper::app
