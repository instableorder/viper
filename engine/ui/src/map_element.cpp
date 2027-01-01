#include <viper/core/log.hpp>
#include <viper/map/route_labels.hpp>
#include <viper/ui/map_element.hpp>

#include <RmlUi/Core.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <format>
#include <utility>

namespace viper::ui {

namespace {

constexpr std::size_t kMostPictures = 128;  // 1 MB each; a 4K window shows up to 90
constexpr std::size_t kPicturesPerFrame = 4;
constexpr double kKeyZoom = 1.5;
constexpr double kWheelZoom = 1.25;  // per notch
constexpr double kKeyPan = 0.125;    // of the map's size

constexpr float kGridWidth = 1.0F;    // px
constexpr float kRunwayWidth = 3.0F;  // dp
const Rml::Colourb kGridAtNight{109, 118, 196, 95};
const Rml::Colourb kGridOnPhotos{245, 242, 234, 72};
const Rml::Colourb kRunwayColour{245, 242, 234};
const Rml::Colourb kRunwayEdge{11, 15, 36, 200};  // keeps it apart from bright ground
constexpr float kRunwayEdgeWidth = 7.0F;          // dp

const Rml::Colourb kCourseColour{242, 163, 27};
constexpr float kCourseWidth = 2.0F;  // dp, as all of these
constexpr float kDash = 7.0F;
constexpr float kDashStep = 13.0F;
constexpr float kFromMark = 18.0F;  // so far the course stays away from the signs at its ends
constexpr float kToMark = 22.0F;
constexpr double kMarkReach = 30.0;

const Rml::Colourb kRouteColour{245, 242, 234};
const Rml::Colourb kSignColour{11, 15, 36};  // within its outline
constexpr float kRouteWidth = 1.8F;          // dp, as all of these
constexpr float kRouteEdgeWidth = 4.0F;
constexpr float kSignRadius = 5.5F;
constexpr float kTickWidth = 1.4F;
constexpr float kTickHalf = 4.5F;
constexpr double kTickMiles = 10.0;  // not dp
constexpr double kTickFree = 3.5;    // miles, before the steerpoint
const Rml::Colourb kSelectedColour{242, 163, 27};
const Rml::Colourb kBadColour{255, 107, 87};
constexpr double kSameSign = 10.0;   // closer together they have one label
constexpr double kLetter = 9.5;      // wide
constexpr double kLine = 16.0;       // high
constexpr double kSignReach = 13.0;  // for the mouse
constexpr double kHold = 4.0;        // so far the mouse may slip in a click

constexpr std::array kEvents{Rml::EventId::Mousemove,   Rml::EventId::Mouseout,
                             Rml::EventId::Mousedown,   Rml::EventId::Click,
                             Rml::EventId::Drag,        Rml::EventId::Dragend,
                             Rml::EventId::Mousescroll, Rml::EventId::Keydown};

// A line whose edges fade out over a pixel: smooth without multisampling.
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

// A closed shape around a point, of a colour within its outline.
void add_sign(Rml::Mesh& mesh, Rml::Vector2f at, const MapWaypoint& w, float dp) {
    const MapWaypoint::Sign sign = w.sign;
    const Rml::ColourbPremultiplied within =
        (w.selected ? kSelectedColour : kSignColour).ToPremultiplied();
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

map::Point point(Rml::Vector2f v) {
    return {static_cast<double>(v.x), static_cast<double>(v.y)};
}

void add_dashes(Rml::Mesh& mesh, Rml::Vector2f from, Rml::Vector2f to, float dp) {
    const float end = (to - from).Magnitude() - kToMark * dp;
    const Rml::Vector2f along = (to - from).Normalise();
    const auto dashes = static_cast<int>(std::ceil((end - kFromMark * dp) / (kDashStep * dp)));
    for (int i = 0; i < dashes; ++i) {
        const float at = (kFromMark + static_cast<float>(i) * kDashStep) * dp;
        add_line(mesh, from + along * at, from + along * std::min(at + kDash * dp, end),
                 kCourseWidth * dp, kCourseColour);
    }
}

Rml::String mark_rml(const MapMark& mark) {
    return std::format(R"(<div class="sign" style="transform: rotate({:.1f}deg);"/>)"
                       R"(<div class="side"><div class="tag"><b>{}</b><span>{}</span></div></div>)",
                       mark.heading_deg, Rml::StringUtilities::EncodeRml(mark.name),
                       Rml::StringUtilities::EncodeRml(mark.value));
}

// 36 deg 30' N.
Rml::String degrees_text(int minutes, char positive, char negative) {
    const int size = std::abs(minutes);
    return std::format("{}\u00b0{:02}'{}", size / 60, size % 60, minutes < 0 ? negative : positive);
}

// The whole multiples of `step` between two angles in degrees, all in minutes.
std::vector<int> grid_lines(double low_deg, double high_deg, int step) {
    std::vector<int> lines;
    const auto last = static_cast<int>(std::floor(high_deg * 60.0 / step));
    for (auto n = static_cast<int>(std::ceil(low_deg * 60.0 / step)); n <= last; ++n) {
        lines.push_back(n * step);
    }
    return lines;
}

}  // namespace

MapElement::MapElement(const Rml::String& name, map::Relief& relief)
    : Rml::Element(name),
      relief_(relief),
      view_(relief.box()),
      overview_(map::overview_tiles(relief.box())) {
    for (const Rml::EventId event : kEvents) {
        AddEventListener(event, this);
    }
}

MapElement::~MapElement() {
    for (const Rml::EventId event : kEvents) {
        RemoveEventListener(event, this);
    }
}

void MapElement::show(MapContent content) {
    content_ = std::move(content);
    if (content_.part) {
        view_.fit(*content_.part);
    }
    built_scale_ = 0.0;  // the lines are other ones, even at the same scale
    labelled_scale_ = 0.0;
}

std::optional<map::Position> MapElement::under_mouse() const {
    if (!mouse_) {
        return std::nullopt;
    }
    const map::Position at = view_.position(*mouse_);
    const map::Box& box = relief_.box();
    const bool inside = at.lat_deg >= box.south && at.lat_deg <= box.north &&
                        at.lon_deg >= box.west && at.lon_deg <= box.east;
    return inside ? std::optional{at} : std::nullopt;
}

void MapElement::ProcessEvent(Rml::Event& event) {
    const map::Point mouse = point(
        Rml::Vector2f{event.GetParameter("mouse_x", 0.0F), event.GetParameter("mouse_y", 0.0F)} -
        GetAbsoluteOffset(Rml::BoxArea::Content));
    switch (event.GetId()) {
        case Rml::EventId::Mousemove: mouse_ = mouse; break;
        case Rml::EventId::Mouseout: mouse_.reset(); break;
        case Rml::EventId::Mousedown:
            if (event.GetParameter("button", 0) == 0) {
                mouse_pressed(mouse);
            }
            break;
        case Rml::EventId::Drag: mouse_dragged(mouse); break;
        case Rml::EventId::Dragend:
            if (listener_ != nullptr && grabbed_ && dragging_) {
                listener_->waypoint_dropped();
            }
            break;
        case Rml::EventId::Click:
            if (listener_ != nullptr && !grabbed_ && !dragging_) {
                const std::optional<map::Position> at = under_mouse();
                if (at) {
                    listener_->ground_clicked(*at);
                }
            }
            break;
        case Rml::EventId::Mousescroll:
            view_.zoom(std::pow(kWheelZoom, -event.GetParameter("wheel_delta_y", 0.0)), mouse);
            event.StopPropagation();
            break;
        case Rml::EventId::Keydown:
            if (key(event.GetParameter("key_identifier", 0))) {
                event.StopPropagation();
            }
            break;
        default: break;
    }
}

void MapElement::mouse_pressed(map::Point mouse) {
    pressed_at_ = dragged_from_ = mouse;
    dragging_ = false;
    grabbed_ = listener_ != nullptr ? waypoint_at(mouse) : std::nullopt;
    if (grabbed_) {
        listener_->waypoint_pressed(*grabbed_);
    }
}

void MapElement::mouse_dragged(map::Point mouse) {
    const double slipped = std::hypot(mouse.x - pressed_at_.x, mouse.y - pressed_at_.y);
    dragging_ = dragging_ || slipped > kHold * dp();
    if (!dragging_) {
        return;
    }
    if (grabbed_ && listener_ != nullptr) {
        const map::Box& box = relief_.box();
        const map::Position to = view_.position(mouse);
        listener_->waypoint_dragged(*grabbed_, {std::clamp(to.lat_deg, box.south, box.north),
                                                std::clamp(to.lon_deg, box.west, box.east)});
    } else {
        view_.pan(mouse.x - dragged_from_.x, mouse.y - dragged_from_.y);
        dragged_from_ = mouse;
    }
}

// Of several at one place the selected one, or the last.
std::optional<std::size_t> MapElement::waypoint_at(map::Point mouse) const {
    std::optional<std::size_t> found;
    for (std::size_t i = 0; i < content_.route.size(); ++i) {
        const map::Point at = view_.pixel(content_.route[i].at);
        const bool there = std::hypot(at.x - mouse.x, at.y - mouse.y) < kSignReach * dp();
        if (there && !(found && content_.route[*found].selected)) {
            found = i;
        }
    }
    return found;
}

void MapElement::zoom(double factor) {
    const map::Point size = view_.size();
    view_.zoom(factor, {size.x * 0.5, size.y * 0.5});
}

bool MapElement::key(int identifier) {
    const map::Point size = view_.size();
    switch (identifier) {
        case Rml::Input::KI_LEFT: view_.pan(size.x * kKeyPan, 0.0); return true;
        case Rml::Input::KI_RIGHT: view_.pan(-size.x * kKeyPan, 0.0); return true;
        case Rml::Input::KI_UP: view_.pan(0.0, size.y * kKeyPan); return true;
        case Rml::Input::KI_DOWN: view_.pan(0.0, -size.y * kKeyPan); return true;
        case Rml::Input::KI_ADD:
        case Rml::Input::KI_OEM_PLUS: zoom(kKeyZoom); return true;
        case Rml::Input::KI_SUBTRACT:
        case Rml::Input::KI_OEM_MINUS: zoom(1.0 / kKeyZoom); return true;
        default: return false;
    }
}

void MapElement::OnUpdate() {
    if (!IsVisible(true)) {
        return;  // also while one flies
    }
    ++updates_;
    const map::Point size = point(GetBox().GetSize());
    const bool sized = size.x >= 1.0 && size.y >= 1.0;
    if (sized) {
        if (view_.size() != size) {
            view_.resize(size.x, size.y);
        }
        visible_ = view_.tiles();
    }
    take_pictures();
    if (sized) {
        place_labels();
    }
}

void MapElement::take_pictures() {
    for (map::Picture& p : relief_.take(kPicturesPerFrame)) {
        grounds_[p.tile] = {
            GetRenderManager()->MakeCallbackTexture(
                [rgba = std::move(p.rgba)](const Rml::CallbackTextureInterface& texture) {
                    return texture.GenerateTexture(rgba, {map::Tile::kPixels, map::Tile::kPixels});
                }),
            updates_};
    }
    std::vector<map::Tile> missing;
    for (const std::vector<map::Tile>* tiles : {&overview_, &visible_}) {
        for (const map::Tile& t : *tiles) {
            const auto found = grounds_.find(t);
            if (found == grounds_.end()) {
                missing.push_back(t);
            } else {
                found->second.last_used = updates_;
            }
        }
    }
    forget_old_pictures();
    if (missing != requested_) {
        requested_ = missing;
        relief_.request(std::move(missing));
    }
}

void MapElement::forget_old_pictures() {
    while (grounds_.size() > kMostPictures) {
        const auto oldest = std::ranges::min_element(
            grounds_, {}, [](const auto& entry) { return entry.second.last_used; });
        if (oldest->second.last_used == updates_) {
            return;  // all of them are needed
        }
        grounds_.erase(oldest);
    }
}

Rml::Vector2f MapElement::on_screen(map::Point corner) const {
    const double scale = view_.pixels_per_degree();
    const map::Point origin = view_.origin();
    return {static_cast<float>(std::round(corner.x * scale) - std::round(origin.x)),
            static_cast<float>(std::round(corner.y * scale) - std::round(origin.y))};
}

void MapElement::place_tiles() {
    std::erase_if(placed_, [this](const auto& entry) {
        return std::ranges::find(visible_, entry.first) == visible_.end();
    });
    for (const map::Tile& tile : visible_) {
        map::Tile ground = tile;
        while (ground.z > 0 && !grounds_.contains(ground)) {
            ground = ground.parent();
        }
        const auto before = placed_.find(tile);
        if (!grounds_.contains(ground)) {
            placed_.erase(tile);
        } else if (before == placed_.end() || before->second.ground != ground) {
            const Rml::Vector2f size =
                on_screen(map::tile_corner({tile.z, tile.x + 1, tile.y + 1})) -
                on_screen(map::tile_corner(tile));
            // The part of the coarser picture that this tile is.
            const std::int64_t parts = std::int64_t{1} << (tile.z - ground.z);
            const float part = 1.0F / static_cast<float>(parts);
            const Rml::Vector2f from{static_cast<float>(tile.x - ground.x * parts) * part,
                                     static_cast<float>(tile.y - ground.y * parts) * part};
            Rml::Mesh mesh;
            Rml::MeshUtilities::GenerateQuad(mesh, {}, size,
                                             Rml::Colourb{255, 255, 255}.ToPremultiplied(), from,
                                             from + Rml::Vector2f{part, part});
            placed_[tile] = {ground, GetRenderManager()->MakeGeometry(std::move(mesh))};
        }
    }
}

double MapElement::dp() const {
    return static_cast<double>(GetContext()->GetDensityIndependentPixelRatio());
}

int MapElement::grid_minutes() const {
    const double closest = 130.0 * dp();
    for (const int minutes : {1, 2, 5, 10, 30}) {
        if (view_.pixels_per_degree() * minutes / 60.0 >= closest) {
            return minutes;
        }
    }
    return 60;
}

void MapElement::draw_lines() {
    const map::Box& box = relief_.box();
    const map::Point corner = map::project({box.north, box.west});
    const auto at = [&](double lat_deg, double lon_deg) {
        const map::Point p = map::project({lat_deg, lon_deg});
        return Rml::Vector2f{static_cast<float>((p.x - corner.x) * view_.pixels_per_degree()),
                             static_cast<float>((p.y - corner.y) * view_.pixels_per_degree())};
    };
    const Rml::Colourb grid = relief_.look() == map::Look::Photos ? kGridOnPhotos : kGridAtNight;
    Rml::Mesh mesh;
    for (const int lat : grid_lines(box.south, box.north, grid_minutes())) {
        add_line(mesh, at(lat / 60.0, box.west), at(lat / 60.0, box.east), kGridWidth, grid);
    }
    for (const int lon : grid_lines(box.west, box.east, grid_minutes())) {
        add_line(mesh, at(box.north, lon / 60.0), at(box.south, lon / 60.0), kGridWidth, grid);
    }
    for (const MapCourse& c : content_.courses) {
        add_dashes(mesh, at(c.from.lat_deg, c.from.lon_deg), at(c.to.lat_deg, c.to.lon_deg),
                   static_cast<float>(dp()));
    }
    for (const auto& [width, colour] :
         {std::pair{kRunwayEdgeWidth, kRunwayEdge}, std::pair{kRunwayWidth, kRunwayColour}}) {
        for (const terrain::RunwayInfo& r : relief_.runways()) {
            add_line(mesh, at(r.lat[0], r.lon[0]), at(r.lat[1], r.lon[1]),
                     width * static_cast<float>(dp()), colour);
        }
    }
    std::vector<Rml::Vector2f> route;
    route.reserve(content_.route.size());
    for (const MapWaypoint& w : content_.route) {
        route.push_back(at(w.at.lat_deg, w.at.lon_deg));
    }
    draw_route(mesh, route);
    lines_ = GetRenderManager()->MakeGeometry(std::move(mesh));
}

void MapElement::draw_route(Rml::Mesh& mesh, const std::vector<Rml::Vector2f>& at) const {
    const auto pixels = static_cast<float>(dp());
    for (const bool edge : {true, false}) {
        for (std::size_t i = 1; i < at.size(); ++i) {
            if (at[i] == at[i - 1]) {
                continue;
            }
            const MapWaypoint& to = content_.route[i];
            const Rml::Colourb colour = edge            ? kRunwayEdge
                                        : to.leg_is_bad ? kBadColour
                                        : to.selected   ? kSelectedColour
                                                        : kRouteColour;
            const float wider = edge ? kRouteEdgeWidth - kRouteWidth : 0.0F;
            add_line(mesh, at[i - 1], at[i], (kRouteWidth + wider) * pixels, colour);
            const Rml::Vector2f leg = at[i] - at[i - 1];
            const Rml::Vector2f across = Rml::Vector2f{-leg.y, leg.x}.Normalise() * pixels;
            const auto ticks = static_cast<int>((to.leg_miles - kTickFree) / kTickMiles);
            for (int n = 1; n <= ticks; ++n) {
                const Rml::Vector2f tick =
                    at[i - 1] + leg * static_cast<float>(n * kTickMiles / to.leg_miles);
                add_line(mesh, tick - across * kTickHalf, tick + across * kTickHalf,
                         (kTickWidth + wider) * pixels, colour);
            }
        }
    }
    for (std::size_t i = 0; i < at.size(); ++i) {
        add_sign(mesh, at[i], content_.route[i], pixels);
    }
}

void MapElement::find_room_for_labels(const std::vector<map::Point>& at) {
    const std::vector<MapWaypoint>& route = content_.route;
    const auto size_of = [this](const std::string& text) {
        return map::Point{static_cast<double>(text.size()) * kLetter * dp(),
                          text.empty() ? 0.0 : kLine * dp()};
    };
    std::vector<std::string> texts(route.size());
    std::vector<bool> named(route.size(), false);
    for (std::size_t i = 0; i < route.size(); ++i) {
        if (named[i] || marked(at[i])) {
            continue;
        }
        for (std::size_t k = i; k < route.size(); ++k) {
            if (!named[k] && std::hypot(at[k].x - at[i].x, at[k].y - at[i].y) < kSameSign * dp()) {
                named[k] = true;
                texts[i] += (texts[i].empty() ? "" : " / ") + route[k].label;
            }
        }
    }
    std::vector<map::Point> point_sizes;
    std::vector<map::Point> leg_sizes;
    point_sizes.reserve(route.size());
    leg_sizes.reserve(route.size());
    for (std::size_t i = 0; i < route.size(); ++i) {
        point_sizes.push_back(size_of(texts[i]));
        if (i > 0) {
            leg_sizes.push_back(size_of(route[i].leg));
        }
    }
    std::vector<map::Taken> taken;
    for (const terrain::RunwayInfo& r : relief_.runways()) {
        const map::Point runway =
            view_.pixel({(r.lat[0] + r.lat[1]) * 0.5, (r.lon[0] + r.lon[1]) * 0.5});
        taken.push_back({{runway.x + 48.0 * dp(), runway.y}, {72.0 * dp(), 32.0 * dp()}});
    }
    const map::RouteLabels places =
        map::place_route_labels(at, point_sizes, leg_sizes, taken, dp());

    route_labels_.clear();
    const auto add = [&](const char* kind, Rml::String rml, map::Point middle) {
        route_labels_.push_back(
            {kind,
             std::move(rml),
             {static_cast<float>(middle.x - at[0].x), static_cast<float>(middle.y - at[0].y)}});
    };
    for (std::size_t i = 0; i < places.legs.size(); ++i) {
        const std::optional<map::Slanted>& place = places.legs[i];
        if (place) {
            add("leg",
                std::format(R"(<div style="transform: rotate({:.1f}deg);">{}</div>)",
                            place->turn_deg, Rml::StringUtilities::EncodeRml(route[i + 1].leg)),
                place->middle);
        }
    }
    for (std::size_t i = 0; i < places.points.size(); ++i) {
        const std::optional<map::Point>& place = places.points[i];
        if (place) {
            add(route[i].selected ? "waypoint on" : "waypoint",
                Rml::StringUtilities::EncodeRml(texts[i]), *place);
        }
    }
}

void MapElement::label_route(std::vector<Label>& labels) {
    if (content_.route.empty()) {
        return;
    }
    if (labelled_scale_ != view_.pixels_per_degree()) {
        labelled_scale_ = view_.pixels_per_degree();
        std::vector<map::Point> at;
        at.reserve(content_.route.size());
        for (const MapWaypoint& w : content_.route) {
            at.push_back(view_.pixel(w.at));
        }
        find_room_for_labels(at);
    }
    const map::Point first = view_.pixel(content_.route.front().at);
    for (Label label : route_labels_) {
        label.at += Rml::Vector2f{static_cast<float>(first.x), static_cast<float>(first.y)};
        labels.push_back(std::move(label));
    }
}

void MapElement::place_labels() {
    const map::Box& box = relief_.box();
    const map::Point size = view_.size();
    // Beside the upper left corner, where the two rows of labels would meet.
    const double free_x = 90.0 * dp();
    const double free_y = 36.0 * dp();
    std::vector<Label> labels;
    for (const int lat : grid_lines(box.south, box.north, grid_minutes())) {
        const double y = view_.pixel({lat / 60.0, box.west}).y;
        if (y > free_y && y < size.y) {
            labels.push_back({"lat", degrees_text(lat, 'N', 'S'), {0.0F, static_cast<float>(y)}});
        }
    }
    for (const int lon : grid_lines(box.west, box.east, grid_minutes())) {
        const double x = view_.pixel({box.north, lon / 60.0}).x;
        if (x > free_x && x < size.x) {
            labels.push_back({"lon", degrees_text(lon, 'E', 'W'), {static_cast<float>(x), 0.0F}});
        }
    }
    const std::string* airport = nullptr;
    for (const terrain::RunwayInfo& r : relief_.runways()) {
        if (airport == nullptr || *airport != r.airport) {
            const map::Point at =
                view_.pixel({(r.lat[0] + r.lat[1]) * 0.5, (r.lon[0] + r.lon[1]) * 0.5});
            if (!marked(at)) {
                labels.push_back(
                    {"runway", r.airport, {static_cast<float>(at.x), static_cast<float>(at.y)}});
            }
        }
        airport = &r.airport;
    }
    label_route(labels);
    for (const MapMark& m : content_.marks) {
        const map::Point at = view_.pixel(m.at);
        labels.push_back({m.kind + (at.x > size.x * 0.5 ? " left" : ""),
                          mark_rml(m),
                          {static_cast<float>(at.x), static_cast<float>(at.y)}});
    }
    show_labels(std::move(labels));
}

// Whether one of the marks is there already.
bool MapElement::marked(map::Point pixel) const {
    return std::ranges::any_of(content_.marks, [&](const MapMark& m) {
        const map::Point at = view_.pixel(m.at);
        return std::hypot(at.x - pixel.x, at.y - pixel.y) < kMarkReach * dp();
    });
}

void MapElement::show_labels(std::vector<Label> labels) {
    if (labels == labels_) {
        return;
    }
    while (marks_.size() < labels.size()) {
        marks_.push_back(AppendChild(GetOwnerDocument()->CreateElement("mark")));
    }
    for (std::size_t i = 0; i < marks_.size(); ++i) {
        Rml::Element& mark = *marks_[i];
        if (i >= labels.size()) {
            mark.SetProperty(Rml::PropertyId::Display, Rml::Style::Display::None);
            continue;
        }
        const Label& label = labels[i];
        if (i >= labels_.size() || labels_[i].rml != label.rml || labels_[i].kind != label.kind) {
            mark.RemoveProperty(Rml::PropertyId::Display);
            mark.SetClassNames(label.kind);
            mark.SetInnerRML(label.rml);
        }
        mark.SetProperty(Rml::PropertyId::Left, Rml::Property{label.at.x, Rml::Unit::PX});
        mark.SetProperty(Rml::PropertyId::Top, Rml::Property{label.at.y, Rml::Unit::PX});
    }
    labels_ = std::move(labels);
}

void MapElement::OnRender() {
    if (view_.pixels_per_degree() <= 0.0) {
        return;
    }
    if (built_scale_ != view_.pixels_per_degree()) {
        built_scale_ = view_.pixels_per_degree();
        placed_.clear();
        draw_lines();
    }
    place_tiles();
    const Rml::Vector2f corner = GetAbsoluteOffset(Rml::BoxArea::Content);
    for (const auto& [tile, placed] : placed_) {
        placed.quad.Render(corner + on_screen(map::tile_corner(tile)),
                           grounds_.at(placed.ground).texture);
    }
    const map::Box& box = relief_.box();
    lines_.Render(corner + on_screen(map::project({box.north, box.west})));
}

Rml::ElementPtr MapInstancer::InstanceElement(Rml::Element* /*parent*/, const Rml::String& tag,
                                              const Rml::XMLAttributes& attributes) {
    const map::Look look = Rml::Get<Rml::String>(attributes, "look", "") == "night"
                               ? map::Look::Night
                               : map::Look::Photos;
    std::unique_ptr<map::Relief>& relief = reliefs_[look];
    if (!relief) {
        std::string error;
        relief = map::Relief::open(theatre_, look, error);
        if (!relief) {
            VIPER_LOG_WARN("ui", "no map: {}", error);
            return Rml::ElementPtr{new Rml::Element{tag}};
        }
    }
    return Rml::ElementPtr{new MapElement{tag, *relief}};
}

void MapInstancer::ReleaseElement(Rml::Element* element) {
    delete element;
}

}  // namespace viper::ui
