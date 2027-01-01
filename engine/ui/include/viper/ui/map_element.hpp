// <map>: the map of a theatre (engine/map) in a screen. It draws the ground, a grid
// with its degrees, the runways, and the marks, courses and route it is given. The ground is
// photographs with relief, or with `look="night"` relief alone in the colours of the night.
//
// It draws beyond its edges: what is around it has to clip (`overflow: hidden; clip:
// always`), unless it fills the window.
//
// Drag pans and the wheel zooms, if its style has `drag: drag`; with the focus, the
// arrows pan, and + and - zoom. Its labels are elements <mark> with the class `lat`,
// `lon`, `runway` or `waypoint`, or that of a MapMark; their style must place them absolutely and
// let the mouse through.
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
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace viper::ui {

// A sign at a place, turned to its heading, with a label on the side with more room:
//   <mark class="KIND"><div class="sign"/><div class="side"><div class="tag">
//     <b>NAME</b><span>VALUE</span></div></div></mark>
// with the class `left` as well if the label belongs on the left.
struct MapMark {
    std::string kind;
    map::Position at;
    double heading_deg = 0.0;
    std::string name;
    std::string value;
};

// A dashed line between two marks.
struct MapCourse {
    map::Position from;
    map::Position to;
};

// A place on a route, with its sign on a line that joins it to the next. Its label is beside it:
// <mark class="waypoint">LABEL</mark>, with the class `on` as well for the selected one, and a
// common one for those that are too close together to tell apart; none under a MapMark. Along the
// leg to it there can be another one: <mark class="leg"><div>LABEL</div></mark>.
struct MapWaypoint {
    enum class Sign : std::uint8_t { Circle, Square, Triangle };

    map::Position at;
    Sign sign = Sign::Circle;
    std::string label;
    bool selected = false;
    // The leg that leads here.
    std::string leg;
    double leg_miles = 0.0;  // it gets a tick every ten of them
    bool leg_is_bad = false;
};

// What is at a place on the map.
struct MapSpot {
    map::Position at;                     // on the leg, if there is one
    std::optional<std::size_t> waypoint;  // of MapContent::route, by its index
    std::optional<std::size_t> leg;       // from this one to the next
};

// Hears what one does to the route with the mouse.
class MapListener {
public:
    virtual ~MapListener() = default;
    // The ground, inside of the theatre.
    virtual void ground_clicked(const map::Position& at) = 0;
    // A click on a leg, or the beginning of a drag there. True if there is a new waypoint after
    // that one now, which goes with the mouse.
    virtual bool leg_pulled(std::size_t from, const map::Position& at) = 0;
    // The right button, inside of the theatre.
    virtual void menu_wanted(const MapSpot& spot) = 0;
    // One of MapContent::route, by its index. It may be dragged then, and is dropped after that.
    virtual void waypoint_pressed(std::size_t i) = 0;
    virtual void waypoint_dragged(std::size_t i, const map::Position& to) = 0;
    virtual void waypoint_dropped() = 0;

protected:
    MapListener() = default;
    MapListener(const MapListener&) = default;
    MapListener& operator=(const MapListener&) = default;
    MapListener(MapListener&&) = default;
    MapListener& operator=(MapListener&&) = default;
};

struct MapContent {
    std::optional<map::Box> part;  // of the map, to show at first; nullopt: as it is
    std::vector<MapMark> marks;
    std::vector<MapCourse> courses;
    std::vector<MapWaypoint> route;
};

class MapElement final : public Rml::Element, private Rml::EventListener {
public:
    MapElement(const Rml::String& name, map::Relief& relief);
    MapElement(const MapElement&) = delete;
    MapElement& operator=(const MapElement&) = delete;
    MapElement(MapElement&&) = delete;
    MapElement& operator=(MapElement&&) = delete;
    ~MapElement() override;

    void show(MapContent content);
    // Null: the mouse only moves the map. Must outlive the element, or be taken away before.
    void tell(MapListener* listener) noexcept { listener_ = listener; }
    // All that shows is painted, as of the last update.
    [[nodiscard]] bool complete() const noexcept { return requested_.empty(); }

    [[nodiscard]] const map::View& view() const noexcept { return view_; }
    // Of the theatre.
    [[nodiscard]] const map::Box& box() const noexcept { return relief_.box(); }
    // Closer, or farther away if less than 1, about the middle.
    void zoom(double factor);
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
        Rml::String kind;  // its classes
        Rml::String rml;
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
    void draw_route(Rml::Mesh& mesh, const std::vector<Rml::Vector2f>& at) const;
    void label_route(std::vector<Label>& labels);
    void find_room_for_labels(const std::vector<map::Point>& at);
    void mouse_pressed(map::Point mouse);
    void mouse_dragged(map::Point mouse);
    [[nodiscard]] std::optional<std::size_t> waypoint_at(map::Point mouse) const;
    [[nodiscard]] std::optional<MapSpot> leg_at(map::Point mouse) const;
    void mouse_clicked();
    [[nodiscard]] bool marked(map::Point pixel) const;
    void show_labels(std::vector<Label> labels);
    [[nodiscard]] double dp() const;  // in pixels
    [[nodiscard]] int grid_minutes() const;
    // The upper left corner of a point on the map, in whole pixels from the map's own origin.
    [[nodiscard]] Rml::Vector2f on_screen(map::Point corner) const;

    map::Relief& relief_;
    map::View view_;
    MapContent content_;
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

    // Of the route, with their places from the first steerpoint. They only change with the scale.
    std::vector<Label> route_labels_;
    double labelled_scale_ = 0.0;

    MapListener* listener_ = nullptr;
    std::optional<map::Point> mouse_;  // pixels in the element
    map::Point pressed_at_;
    map::Point dragged_from_;
    bool pressed_ = false;  // and not kept from the map
    bool dragging_ = false;
    std::optional<std::size_t> grabbed_;  // of the route
    std::optional<MapSpot> pulled_;       // the leg
};

// Makes the <map> elements of a theatre. Must outlive them.
class MapInstancer final : public Rml::ElementInstancer {
public:
    explicit MapInstancer(std::filesystem::path theatre) : theatre_(std::move(theatre)) {}
    Rml::ElementPtr InstanceElement(Rml::Element* parent, const Rml::String& tag,
                                    const Rml::XMLAttributes& attributes) override;
    void ReleaseElement(Rml::Element* element) override;

private:
    std::filesystem::path theatre_;
    // Each paints on a thread of its own, from when the first element asks for it.
    std::map<map::Look, std::unique_ptr<map::Relief>> reliefs_;
};

}  // namespace viper::ui
