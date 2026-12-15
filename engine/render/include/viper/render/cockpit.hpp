// Placeholder cockpit (M5): glareshield, instrument panel with blank
// displays, HUD combiner frame, canopy sills and the canopy's aft arch,
// built in code at roughly F-16 proportions around the design eye. It shows
// where things are and limits the view like the real cockpit; the detailed
// cockpit is a later art milestone (Blender, glTF).
#pragma once

#include <cstdint>
#include <vector>

namespace viper::render {

struct CockpitVertex {
    float pos[3];           // body axes (x forward, y right, z down), metres from the design eye
    float normal[3];        // body axes
    std::uint8_t color[4];  // linear albedo (0..255), alpha < 255 for glass
};

struct CockpitMesh {
    std::vector<CockpitVertex> opaque;  // triangle list
    std::vector<CockpitVertex> glass;   // triangle list, alpha blended
};

// hud_az/el: the combiner's field (deg), so the frame surrounds it.
[[nodiscard]] CockpitMesh build_cockpit(double hud_az_max, double hud_el_min, double hud_el_max);

}  // namespace viper::render
