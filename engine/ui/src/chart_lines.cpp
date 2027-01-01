#include "chart_lines.hpp"

#include <RmlUi/Core/Math.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace viper::ui {

namespace {

const Rml::Colourb kRouteColour{245, 242, 234};
const Rml::Colourb kSelectedColour{242, 163, 27};
const Rml::Colourb kBadColour{255, 107, 87};
const Rml::Colourb kSignColour{11, 15, 36};  // within its outline
constexpr float kSignRadius = 5.5F;          // dp

}  // namespace

Rml::Colourb route_colour(bool selected, bool bad) {
    if (bad) {
        return kBadColour;
    }
    return selected ? kSelectedColour : kRouteColour;
}

void add_line(Rml::Mesh& mesh, Rml::Vector2f a, Rml::Vector2f b, float width, Rml::Colourb colour) {
    const Rml::Vector2f along = (b - a).Normalise();
    const Rml::Vector2f across{-along.y, along.x};
    const float inner = std::max(0.0F, width * 0.5F - 0.5F);
    const float outer = width * 0.5F + 0.5F;
    const Rml::ColourbPremultiplied nothing{0, 0, 0, 0};
    const std::array<std::pair<float, Rml::ColourbPremultiplied>, 4> edges{{
        {-outer, nothing},
        {-inner, colour.ToPremultiplied()},
        {inner, colour.ToPremultiplied()},
        {outer, nothing},
    }};
    const auto first = static_cast<int>(mesh.vertices.size());
    for (const auto& [offset, shade] : edges) {
        for (const Rml::Vector2f end : {a, b}) {
            mesh.vertices.push_back({end + across * offset, shade, {}});
        }
    }
    for (int strip = first; strip < first + 6; strip += 2) {
        for (const int corner : {0, 1, 2, 2, 1, 3}) {
            mesh.indices.push_back(strip + corner);
        }
    }
}

void add_sign(Rml::Mesh& mesh, Rml::Vector2f at, MapWaypoint::Sign sign, bool selected, float dp) {
    const Rml::ColourbPremultiplied within =
        (selected ? kSelectedColour : kSignColour).ToPremultiplied();
    int corners = 20;
    float radius = kSignRadius;
    float turned = 0.0F;  // of the first corner, clockwise from up
    if (sign == MapWaypoint::Sign::Square) {
        corners = 4;
        radius *= 1.3F;
        turned = Rml::Math::RMLUI_PI * 0.25F;
    } else if (sign == MapWaypoint::Sign::Triangle) {
        corners = 3;
        radius *= 1.5F;
    }
    std::vector<Rml::Vector2f> outline;
    for (int i = 0; i <= corners; ++i) {
        const float angle = turned + 2.0F * Rml::Math::RMLUI_PI * static_cast<float>(i) /
                                         static_cast<float>(corners);
        outline.push_back(at + Rml::Vector2f{std::sin(angle), -std::cos(angle)} * (radius * dp));
    }
    const auto middle = static_cast<int>(mesh.vertices.size());
    mesh.vertices.push_back({at, within, {}});
    for (const Rml::Vector2f corner : outline) {
        mesh.vertices.push_back({corner, within, {}});
    }
    for (int i = 1; i <= corners; ++i) {
        mesh.indices.insert(mesh.indices.end(), {middle, middle + i, middle + i + 1});
    }
    for (std::size_t i = 1; i < outline.size(); ++i) {
        add_line(mesh, outline[i - 1], outline[i], kRouteWidth * dp, kRouteColour);
    }
}

}  // namespace viper::ui
