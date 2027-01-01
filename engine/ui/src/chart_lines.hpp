// The lines and signs of a route, on the map and from the side.
#pragma once

#include <viper/ui/map_element.hpp>

#include <RmlUi/Core/Mesh.h>
#include <RmlUi/Core/Types.h>

namespace viper::ui {

inline constexpr float kRouteWidth = 1.8F;  // dp

[[nodiscard]] Rml::Colourb route_colour(bool selected, bool bad);

// A line whose edges fade out over a pixel: smooth without multisampling. The ends must not be
// the same.
void add_line(Rml::Mesh& mesh, Rml::Vector2f a, Rml::Vector2f b, float width, Rml::Colourb colour);

// A closed shape around a point, of a colour within its outline. `dp`: in pixels.
void add_sign(Rml::Mesh& mesh, Rml::Vector2f at, MapWaypoint::Sign sign, bool selected, float dp);

}  // namespace viper::ui
