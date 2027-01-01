#include "chart_lines.hpp"

#include <viper/ui/profile_element.hpp>

#include <RmlUi/Core.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <format>
#include <utility>

namespace viper::ui {

namespace {

const Rml::Colourb kGroundColour{43, 50, 108};
const Rml::Colourb kGroundEdge{143, 155, 255};
const Rml::Colourb kHeightColour{143, 155, 255, 60};

// dp, all of these. The labels have their room around the picture.
constexpr float kLeft = 78.0F;
constexpr float kRight = 28.0F;
constexpr float kTop = 30.0F;
constexpr float kBottom = 26.0F;
constexpr float kLetter = 10.0F;
constexpr double kBetweenHeights = 34.0;
constexpr double kBetweenMiles = 110.0;

// The smallest of these that gives the lines so much room.
template <std::size_t N>
double step_for(const std::array<int, N>& steps, double per_unit, double room) {
    for (const int step : steps) {
        if (step * per_unit >= room) {
            return step;
        }
    }
    return steps.back();
}

std::string thousands(int value) {
    return value < 1000 ? std::format("{}", value)
                        : std::format("{},{:03}", value / 1000, value % 1000);
}

}  // namespace

void ProfileElement::show(ProfileContent content) {
    content_ = std::move(content);
    built_size_ = {};
}

void ProfileElement::OnUpdate() {
    const Rml::Vector2f size = GetBox().GetSize();
    if (IsVisible(true) && size != built_size_ && size.x >= 1.0F && size.y >= 1.0F) {
        built_size_ = size;
        build();
    }
}

void ProfileElement::OnRender() {
    if (geometry_) {
        geometry_.Render(GetAbsoluteOffset(Rml::BoxArea::Content));
    }
}

void ProfileElement::label(const char* kind, const std::string& text, float x, float y) {
    if (labels_ == marks_.size()) {
        marks_.push_back(AppendChild(GetOwnerDocument()->CreateElement("mark")));
    }
    Rml::Element& mark = *marks_[labels_++];
    mark.RemoveProperty(Rml::PropertyId::Display);
    mark.SetClassNames(kind);
    mark.SetInnerRML(Rml::StringUtilities::EncodeRml(text));
    mark.SetProperty(Rml::PropertyId::Left, Rml::Property{std::round(x), Rml::Unit::PX});
    mark.SetProperty(Rml::PropertyId::Top, Rml::Property{std::round(y), Rml::Unit::PX});
}

void ProfileElement::build() {
    labels_ = 0;
    geometry_ = {};
    const std::vector<ProfilePoint>& points = content_.points;
    const float dp = GetContext()->GetDensityIndependentPixelRatio();
    const Rml::Vector2f origin{kLeft * dp, built_size_.y - kBottom * dp};
    const Rml::Vector2f room{built_size_.x - (kLeft + kRight) * dp,
                             built_size_.y - (kTop + kBottom) * dp};
    const double miles = points.empty() ? 0.0 : points.back().along_nm;
    if (miles > 0.0 && room.x > 0.0F && room.y > 0.0F) {
        constexpr double kLeastTop = 10'000.0;  // feet
        double top = kLeastTop;
        for (const ProfilePoint& p : points) {
            top = std::max(top, p.altitude_ft);
        }
        for (const ProfileGround& g : content_.ground) {
            top = std::max(top, g.height_ft);
        }
        const double per_foot = static_cast<double>(room.y) / (top * 1.08);
        const double per_mile = static_cast<double>(room.x) / miles;
        const auto at = [&](double along_nm, double feet) {
            return origin + Rml::Vector2f{static_cast<float>(along_nm * per_mile),
                                          -static_cast<float>(std::max(feet, 0.0) * per_foot)};
        };
        Rml::Mesh mesh;
        const double feet_step = step_for(std::array{2000, 5000, 10'000, 20'000}, per_foot,
                                          kBetweenHeights * static_cast<double>(dp));
        for (int i = 0; i * feet_step <= top; ++i) {
            const double feet = i * feet_step;
            add_line(mesh, at(0.0, feet), at(miles, feet), 1.0F, kHeightColour);
            label("feet", i == 0 ? "FT 0" : thousands(static_cast<int>(feet)), 0.0F,
                  at(0.0, feet).y);
        }
        for (std::size_t i = 1; i < content_.ground.size(); ++i) {
            const Rml::Vector2f a =
                at(content_.ground[i - 1].along_nm, content_.ground[i - 1].height_ft);
            const Rml::Vector2f b = at(content_.ground[i].along_nm, content_.ground[i].height_ft);
            const auto first = static_cast<int>(mesh.vertices.size());
            for (const Rml::Vector2f corner : {a, b, {b.x, origin.y}, {a.x, origin.y}}) {
                mesh.vertices.push_back({corner, kGroundColour.ToPremultiplied(), {}});
            }
            for (const int corner : {0, 1, 2, 0, 2, 3}) {
                mesh.indices.push_back(first + corner);
            }
        }
        for (std::size_t i = 1; i < content_.ground.size(); ++i) {
            const Rml::Vector2f a =
                at(content_.ground[i - 1].along_nm, content_.ground[i - 1].height_ft);
            const Rml::Vector2f b = at(content_.ground[i].along_nm, content_.ground[i].height_ft);
            if (a != b) {
                add_line(mesh, a, b, 1.2F * dp, kGroundEdge);
            }
        }
        for (std::size_t i = 1; i < points.size(); ++i) {
            const Rml::Vector2f a = at(points[i - 1].along_nm, points[i - 1].altitude_ft);
            const Rml::Vector2f b = at(points[i].along_nm, points[i].altitude_ft);
            if (a != b) {
                add_line(mesh, a, b, kRouteWidth * dp,
                         route_colour(points[i].selected, points[i].leg_is_bad));
            }
        }
        for (const ProfilePoint& p : points) {
            add_sign(mesh, at(p.along_nm, p.altitude_ft), p.sign, p.selected, dp * 0.8F);
        }
        geometry_ = GetRenderManager()->MakeGeometry(std::move(mesh));

        // A number that has no room goes, but never that of the selected one.
        const auto x_of = [&](const ProfilePoint& p) { return at(p.along_nm, 0.0).x; };
        const auto half = [&](const ProfilePoint& p) {
            return static_cast<float>(p.label.size()) * kLetter * 0.5F * dp;
        };
        const auto selected = std::ranges::find(points, true, &ProfilePoint::selected);
        float free_from = 0.0F;
        for (const ProfilePoint& p : points) {
            const bool hides_selected =
                selected != points.end() && !p.selected &&
                std::abs(x_of(p) - x_of(*selected)) < half(p) + half(*selected) + 4.0F * dp;
            if (!hides_selected && (p.selected || x_of(p) - half(p) >= free_from)) {
                label(p.selected ? "number on" : "number", p.label, x_of(p), 4.0F * dp);
                free_from = x_of(p) + half(p) + 4.0F * dp;
            }
        }
        const double miles_step = step_for(std::array{1, 2, 5, 10, 20, 50, 100, 200}, per_mile,
                                           kBetweenMiles * static_cast<double>(dp));
        for (int i = 1; i * miles_step <= miles; ++i) {
            label("miles", std::format("{:.0f} NM", i * miles_step), at(i * miles_step, 0.0).x,
                  origin.y + 3.0F * dp);
        }
    }
    for (std::size_t i = labels_; i < marks_.size(); ++i) {
        marks_[i]->SetProperty(Rml::PropertyId::Display, Rml::Style::Display::None);
    }
}

}  // namespace viper::ui
