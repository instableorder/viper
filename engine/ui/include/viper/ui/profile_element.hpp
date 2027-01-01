// <profile>: a route from the side, with the ground below it. It draws the numbers it is given.
//
// Its labels are elements <mark> with the class `number` (of a steerpoint, with `on` for the
// selected one), `feet` or `miles`; their style must place them absolutely.
#pragma once

#include <viper/ui/map_element.hpp>

#include <RmlUi/Core/Element.h>
#include <RmlUi/Core/Geometry.h>
#include <string>
#include <vector>

namespace viper::ui {

struct ProfilePoint {
    double along_nm = 0.0;  // the way to here
    double altitude_ft = 0.0;
    MapWaypoint::Sign sign = MapWaypoint::Sign::Circle;
    std::string label;
    bool selected = false;
    bool leg_is_bad = false;  // the one that leads here
};

struct ProfileGround {
    double along_nm = 0.0;
    double height_ft = 0.0;
};

struct ProfileContent {
    std::vector<ProfilePoint> points;
    std::vector<ProfileGround> ground;  // may be empty
};

class ProfileElement final : public Rml::Element {
public:
    using Rml::Element::Element;

    void show(ProfileContent content);

private:
    void OnUpdate() override;
    void OnRender() override;
    void build();
    void label(const char* kind, const std::string& text, float x, float y);

    ProfileContent content_;
    Rml::Geometry geometry_;
    Rml::Vector2f built_size_{0.0F, 0.0F};  // none: to be built
    std::vector<Rml::Element*> marks_;      // children; those past labels_ are hidden
    std::size_t labels_ = 0;
};

}  // namespace viper::ui
