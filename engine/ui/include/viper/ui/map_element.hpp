// <map>: the map of a theatre (engine/map) in a screen. It draws the relief, a grid
// with its degrees, and the runways.
//
// Drag pans and the wheel zooms, if its style has `drag: drag`; with the focus, the
// arrows pan, and + and - zoom. Its labels are elements <mark> with the class `lat`,
// `lon` or `runway`; their style must place them absolutely and let the mouse through.
#pragma once

#include <viper/map/projection.hpp>
#include <viper/map/relief.hpp>

#include <RmlUi/Core/CallbackTexture.h>
#include <RmlUi/Core/Element.h>
#include <RmlUi/Core/ElementInstancer.h>
#include <RmlUi/Core/EventListener.h>
#include <RmlUi/Core/Geometry.h>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace viper::ui {

class MapElement final : public Rml::Element, private Rml::EventListener {
public:
    MapElement(const Rml::String& name, map::Relief& relief);
    MapElement(const MapElement&) = delete;
    MapElement& operator=(const MapElement&) = delete;
    MapElement(MapElement&&) = delete;
    MapElement& operator=(MapElement&&) = delete;
    ~MapElement() override;

    [[nodiscard]] const map::View& view() const noexcept { return view_; }
    // Nothing while the mouse is elsewhere, or outside of the theatre.
    [[nodiscard]] std::optional<map::Position> under_mouse() const;

private:
    struct Ground {
        Rml::CallbackTexture texture;
        std::uint64_t last_used = 0;  // the update that did
    };
    // A tile's place on the screen, with the ground of its own picture or a part of a coarser one.
    struct Placed {
        map::Tile ground;
        Rml::Geometry quad;
    };
    struct Label {
        const char* kind = "";  // its class
        Rml::String text;
        Rml::Vector2f at;  // pixels in the element

        friend bool operator==(const Label&, const Label&) = default;
    };

    void OnUpdate() override;
    void OnRender() override;
    void ProcessEvent(Rml::Event& event) override;
    [[nodiscard]] bool key(int identifier);

    void take_pictures();
    void forget_old_pictures();
    void place_tiles();
    void draw_lines();
    void place_labels();
    void show_labels(std::vector<Label> labels);
    [[nodiscard]] double dp() const;  // in pixels
    [[nodiscard]] int grid_minutes() const;
    // The upper left corner of a point on the map, in whole pixels from the map's own origin.
    [[nodiscard]] Rml::Vector2f on_screen(map::Point corner) const;

    map::Relief& relief_;
    map::View view_;
    std::vector<map::Tile> overview_;  // always kept, to fill in for what is not painted yet
    std::vector<map::Tile> visible_;
    std::vector<map::Tile> requested_;
    std::map<map::Tile, Ground> grounds_;
    std::map<map::Tile, Placed> placed_;
    Rml::Geometry lines_;
    double built_scale_ = 0.0;  // that placed_ and lines_ are made for
    std::uint64_t updates_ = 0;

    std::vector<Label> labels_;
    std::vector<Rml::Element*> marks_;  // children; more than labels_ if some are hidden

    std::optional<map::Point> mouse_;  // pixels in the element
    map::Point dragged_from_;
};

// Makes the <map> elements. Must outlive them.
class MapInstancer final : public Rml::ElementInstancer {
public:
    explicit MapInstancer(map::Relief& relief) : relief_(relief) {}
    Rml::ElementPtr InstanceElement(Rml::Element* parent, const Rml::String& tag,
                                    const Rml::XMLAttributes& attributes) override;
    void ReleaseElement(Rml::Element* element) override;

private:
    map::Relief& relief_;
};

}  // namespace viper::ui
