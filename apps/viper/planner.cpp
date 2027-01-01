#include "planner.hpp"

#include "departures.hpp"

#include <viper/core/log.hpp>
#include <viper/flight/route_check.hpp>
#include <viper/fm/f16_stores.hpp>
#include <viper/mission/timetable.hpp>
#include <viper/sim/sun.hpp>

#include <RmlUi/Core.h>
#include <RmlUi/Core/Elements/ElementFormControlInput.h>
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <format>
#include <fstream>
#include <numbers>
#include <numeric>
#include <system_error>
#include <utility>

namespace viper::app {

namespace {

using Kind = mission::Steerpoint::Kind;

constexpr char kModel[] = "planner";  // <body data-model="planner">

// The values of a line that one can type, as Tab goes through them, and their classes.
struct Value {
    const char* name;
    const char* cell;
};
constexpr std::array<Value, 4> kValues{
    {{"name", ".who"}, {"alt", ".alt"}, {"speed", ".speed"}, {"time", ".time"}}};

// The rows of the stores.
struct Hangable {
    fm::Store store;
    const char* name;
};
constexpr std::array<Hangable, 3> kHangable{{{fm::Store::kKestrel, "Kestrel"},
                                             {fm::Store::kMerlin, "Merlin"},
                                             {fm::Store::kTank370, "Tank 370 gal"}}};

bool of_the_flight(std::string_view what) {
    return what == "takeoff" || what == "wind";
}

std::string too_many() {
    return std::format("A route has at most {} steerpoints.", mission::kMostSteerpoints);
}

constexpr const char* kLastFlown = "Last flown";
constexpr const char* kEnding = ".route";

// Without what a file name cannot have somewhere.
std::string file_name(std::string text) {
    constexpr std::size_t kLongest = 40;
    std::erase_if(text, [](char c) {
        return std::isalnum(static_cast<unsigned char>(c)) == 0 && c != ' ' && c != '-' && c != '_';
    });
    text.erase(0, text.find_first_not_of(' '));
    text.resize(std::min(text.size(), kLongest));
    while (!text.empty() && text.back() == ' ') {
        text.pop_back();
    }
    return text;
}

const char* kind_name(Kind kind) {
    switch (kind) {
        case Kind::Turn: break;
        case Kind::Initial: return "initial";
        case Kind::Target: return "target";
    }
    return "turn";
}

// 14,000.
std::string thousands(double value) {
    const long long all = std::llround(value);
    const long long size = std::abs(all);
    const char* const sign = all < 0 ? "-" : "";
    return size < 1000 ? std::format("{}{}", sign, size)
                       : std::format("{}{},{:03}", sign, size / 1000, size % 1000);
}

std::string course_text(double degrees) {
    return std::format("{:03.0f}\u00b0", std::fmod(std::round(degrees), 360.0));
}

// "15 OCT 26" of "2026-10-15T18:30:00Z".
std::string date_text(const std::string& utc) {
    constexpr std::array<const char*, 12> kMonths{"JAN", "FEB", "MAR", "APR", "MAY", "JUN",
                                                  "JUL", "AUG", "SEP", "OCT", "NOV", "DEC"};
    const auto month = static_cast<std::size_t>((utc[5] - '0') * 10 + utc[6] - '0');
    return std::format("{} {} {}", utc.substr(8, 2), kMonths.at(month - 1), utc.substr(2, 2));
}

// As the route file has it: 14000 for 14,000, 18:50 for 1850, 310/20 for 31020, TARGET for target.
std::string as_in_the_file(const std::string& what, std::string text) {
    std::erase_if(text, [&](char c) { return c == ',' && what != "name"; });
    while (!text.empty() && text.back() == ' ') {
        text.pop_back();
    }
    text.erase(0, text.find_first_not_of(' '));
    if (what == "name") {
        std::ranges::transform(text, text.begin(), [](char c) {
            return static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
        });
    } else if (what == "wind") {
        std::ranges::transform(text, text.begin(), [](char c) {
            return static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        });
        const bool digits = text.find_first_not_of("0123456789") == std::string::npos;
        if (digits && text.size() > 3) {
            text.insert(3, "/");
        }
    } else if ((what == "time" || what == "takeoff") && (text.size() == 4 || text.size() == 6) &&
               text.find(':') == std::string::npos) {
        for (std::size_t at = text.size() - 2; at > 0; at -= 2) {
            text.insert(at, ":");
        }
    }
    return text;
}

int key_of(const Rml::Event& event) {
    return event.GetParameter("key_identifier", 0);
}

}  // namespace

Planner::Planner(Rml::Context& context, const std::filesystem::path& data,
                 const std::filesystem::path& theatre, const std::filesystem::path& plans,
                 const fight::Start& common, std::function<void(std::string_view)> choose)
    : context_(context),
      choose_(std::move(choose)),
      examples_(data / "routes"),
      plans_(plans),
      spawn_(common.spawn),
      editor_(first_plan(common)),
      check_(data, theatre),
      asked_(editor_.revision() - 1),
      can_save_(!plans.empty()) {
    bind();
}

Planner::~Planner() {
    context_.RemoveDataModel(kModel);
}

void Planner::bind() {
    Rml::DataModelConstructor model = context_.CreateDataModel(kModel);
    Rml::StructHandle<Line> line = model.RegisterStruct<Line>();
    line.RegisterMember("number", &Line::number);
    line.RegisterMember("name", &Line::name);
    line.RegisterMember("altitude", &Line::altitude);
    line.RegisterMember("speed", &Line::speed);
    line.RegisterMember("course", &Line::course);
    line.RegisterMember("miles", &Line::miles);
    line.RegisterMember("time", &Line::time);
    line.RegisterMember("kind", &Line::kind);
    line.RegisterMember("own_speed", &Line::own_speed);
    line.RegisterMember("own_time", &Line::own_time);
    line.RegisterMember("bad", &Line::bad);
    line.RegisterMember("low", &Line::low);
    model.RegisterArray<std::vector<Line>>();
    Rml::StructHandle<Remark> remark = model.RegisterStruct<Remark>();
    remark.RegisterMember("warning", &Remark::warning);
    remark.RegisterMember("text", &Remark::text);
    model.RegisterArray<std::vector<Remark>>();
    model.RegisterArray<std::vector<std::string>>();
    Rml::StructHandle<Slot> slot = model.RegisterStruct<Slot>();
    slot.RegisterMember("possible", &Slot::possible);
    slot.RegisterMember("on", &Slot::on);
    model.RegisterArray<std::vector<Slot>>();
    Rml::StructHandle<StoreRow> row = model.RegisterStruct<StoreRow>();
    row.RegisterMember("name", &StoreRow::name);
    row.RegisterMember("slots", &StoreRow::slots);
    model.RegisterArray<std::vector<StoreRow>>();
    Rml::StructHandle<Action> action = model.RegisterStruct<Action>();
    action.RegisterMember("text", &Action::text);
    action.RegisterMember("sign", &Action::sign);
    action.RegisterMember("on", &Action::on);
    action.RegisterMember("apart", &Action::apart);
    model.RegisterArray<std::vector<Action>>();
    model.Bind("choosing_stores", &choosing_stores_);
    model.Bind("store_rows", &store_rows_);
    model.Bind("actions", &actions_);
    model.Bind("choices", &choices_);
    model.Bind("chosen", &chosen_);
    model.Bind("lines", &lines_);
    model.Bind("selected", &selected_);
    model.Bind("remarks", &remarks_);
    model.Bind("has_warning", &has_warning_);
    model.Bind("message", &message_);
    model.Bind("title", &title_);
    model.Bind("can_save", &can_save_);
    model.Bind("selected_number", &selected_number_);
    model.Bind("selected_name", &selected_name_);
    model.Bind("position", &position_);
    model.Bind("leg", &leg_);
    model.Bind("highest", &highest_);
    model.Bind("clearance", &clearance_);
    model.Bind("date", &date_);
    model.Bind("takeoff", &takeoff_);
    model.Bind("wind", &wind_);
    model.Bind("stores", &stores_);
    model.Bind("total_miles", &total_miles_);
    model.Bind("total_time", &total_time_);
    model.Bind("cursor", &cursor_);
    model.Bind("cursor_elevation", &cursor_elevation_);
    model.Bind("cursor_from", &cursor_from_);
    model.Bind("scale_miles", &scale_miles_);
    model.Bind("can_undo", &can_undo_);
    model.Bind("in_the_air", &in_the_air_);

    const auto on = [&model](const char* name, auto&& act) {
        model.BindEventCallback(name, [act](Rml::DataModelHandle, Rml::Event&,
                                            const Rml::VariantList& with) { act(with); });
    };
    const auto index = [](const Rml::VariantList& with) {
        return static_cast<std::size_t>(with.at(0).Get<int>());
    };
    on("choose", [this](const Rml::VariantList& with) { choose_(with.at(0).Get<Rml::String>()); });
    on("key", [this](const Rml::VariantList& with) {
        key(with.at(0).Get<int>(), with.at(1).Get<bool>());
    });
    on("select", [this, index](const Rml::VariantList& with) { select(index(with)); });
    on("edit", [this, index](const Rml::VariantList& with) {
        type(index(with), with.at(1).Get<Rml::String>());
    });
    // Not at once: with Enter its line break would follow into the field.
    on("edit_flight",
       [this](const Rml::VariantList& with) { type_wanted_ = with.at(0).Get<Rml::String>(); });
    on("choose_stores", [this](const Rml::VariantList&) {
        choose_from(choosing_ == Choosing::Stores ? Choosing::Nothing : Choosing::Stores);
    });
    on("choose_plan", [this](const Rml::VariantList&) {
        choose_from(choosing_ == Choosing::Plan ? Choosing::Nothing : Choosing::Plan);
    });
    on("pick", [this, index](const Rml::VariantList& with) { pick(index(with)); });
    on("hang", [this, index](const Rml::VariantList& with) {
        hang(index(with), static_cast<std::size_t>(with.at(1).Get<int>()));
    });
    on("no_stores", [this](const Rml::VariantList&) {
        message_ = editor_.change_flight("stores", fm::format_loadout({}));
        changed_ = true;
    });
    on("stores_done", [this](const Rml::VariantList&) {
        choose_from(Choosing::Nothing);
        focus_ = true;
    });
    on("act", [this, index](const Rml::VariantList& with) { act(index(with)); });
    on("next_kind", [this, index](const Rml::VariantList& with) {
        select(index(with));
        next_kind();
    });
    on("insert", [this](const Rml::VariantList&) { insert_ahead(); });
    on("remove", [this](const Rml::VariantList&) { done(editor_.remove()); });
    on("land", [this](const Rml::VariantList&) { done(editor_.insert_landing()); });
    on("undo", [this](const Rml::VariantList&) { done(editor_.undo()); });
    on("start_in_the_air", [this](const Rml::VariantList& with) {
        air_wanted_ = with.at(0).Get<bool>();
        changed_ = true;
    });
    model_ = model.GetModelHandle();
}

void Planner::attach(Rml::ElementDocument* document) {
    if (document_ != nullptr) {
        document_->RemoveEventListener(Rml::EventId::Keydown, this, true);
        document_->RemoveEventListener(Rml::EventId::Mousedown, this, true);
        if (field() != nullptr) {
            field()->RemoveEventListener(Rml::EventId::Blur, this);
        }
        if (map() != nullptr) {
            map()->tell(nullptr);
        }
        typed_.clear();
    }
    document_ = document;
    if (document_ != nullptr) {
        document_->AddEventListener(Rml::EventId::Keydown, this, true);
        document_->AddEventListener(Rml::EventId::Mousedown, this, true);
        if (field() != nullptr) {
            field()->AddEventListener(Rml::EventId::Blur, this);
        }
        if (map() != nullptr) {
            map()->tell(this);
        }
        changed_ = true;
        fit_ = true;
    }
}

void Planner::opened(std::string problem) {
    message_ = problem.empty() ? "" : "No start: " + problem;
    choose_from(Choosing::Nothing);
    close_menu();
    changed_ = true;
    reveal_ = true;
    focus_ = true;
}

std::optional<std::size_t> Planner::in_the_air_at() const noexcept {
    return air_wanted_ && editor_.selected() > 0 ? std::optional{editor_.selected()} : std::nullopt;
}

// --- what one does ------------------------------------------------------------------------------

void Planner::ground_clicked(const map::Position& at) {
    choose_from(Choosing::Nothing);
    insert({at.lat_deg, at.lon_deg});
}

bool Planner::leg_pulled(std::size_t from, const map::Position& at) {
    return insert_between(from, {at.lat_deg, at.lon_deg});
}

void Planner::menu_wanted(const ui::MapSpot& spot) {
    if (spot.waypoint) {
        select(*spot.waypoint);
    }
    open_menu(spot.waypoint ? actions_for(*spot.waypoint) : actions_at(spot), mouse_, false);
}

void Planner::waypoint_pressed(std::size_t i) {
    choose_from(Choosing::Nothing);
    select(i);
}

void Planner::waypoint_dragged(std::size_t i, const map::Position& to) {
    changed_ = editor_.move(i, {to.lat_deg, to.lon_deg}) || changed_;
}

void Planner::waypoint_dropped() {
    editor_.drop();
}

void Planner::key(int identifier, bool ctrl) {
    if (typing()) {
        return;
    }
    if (!actions_.empty()) {
        if (identifier == Rml::Input::KI_ESCAPE) {
            close_menu();
            focus_ = true;
        }
        return;
    }
    if (choosing_ != Choosing::Nothing) {
        if (identifier == Rml::Input::KI_ESCAPE) {
            choose_from(Choosing::Nothing);
            focus_ = true;
        }
        return;
    }
    constexpr double kZoom = 1.5;
    switch (identifier) {
        case Rml::Input::KI_ESCAPE: choose_("back"); break;
        case Rml::Input::KI_INSERT: insert_ahead(); break;
        case Rml::Input::KI_DELETE: done(editor_.remove()); break;
        case Rml::Input::KI_SPACE: {
            Rml::Element* const row = this->line(editor_.selected());
            if (row != nullptr) {
                constexpr float kIn = 60.0F;  // dp, from the left edge of the line
                open_line_menu(editor_.selected(),
                               row->GetAbsoluteOffset(Rml::BoxArea::Border) +
                                   Rml::Vector2f{kIn * context_.GetDensityIndependentPixelRatio(),
                                                 row->GetBox().GetSize().y},
                               true);
            }
            break;
        }
        case Rml::Input::KI_Z:
            if (ctrl) {
                done(editor_.undo());
            }
            break;
        case Rml::Input::KI_Y:
            if (ctrl) {
                done(editor_.redo());
            }
            break;
        case Rml::Input::KI_RETURN:
        case Rml::Input::KI_NUMPADENTER:
            // Not at once: RmlUi clicks what has the keys after this, and that would be the field.
            if (const Rml::Element* const focus = context_.GetFocusElement();
                focus != nullptr && focus->GetTagName() == "stpt") {
                type_wanted_ = editor_.selected() == 0 ? "name" : "alt";
            }
            break;
        case Rml::Input::KI_ADD:
        case Rml::Input::KI_OEM_PLUS:
            if (map() != nullptr) {
                map()->zoom(kZoom);
            }
            break;
        case Rml::Input::KI_SUBTRACT:
        case Rml::Input::KI_OEM_MINUS:
            if (map() != nullptr) {
                map()->zoom(1.0 / kZoom);
            }
            break;
        default: break;
    }
}

void Planner::select(std::size_t i) {
    if (i != editor_.selected()) {
        editor_.select(i);
        changed_ = true;
        reveal_ = true;
    }
}

void Planner::done(bool changed) {
    if (changed) {
        message_.clear();
        changed_ = true;
        reveal_ = true;
        focus_ = true;
    }
}

void Planner::insert(const mission::Place& at) {
    const bool inserted = editor_.insert(at);
    message_ = inserted ? "" : too_many();
    changed_ = true;
    reveal_ = true;
}

// Halfway to the next one; after the last one 20 miles straight on.
void Planner::insert_ahead() {
    const mission::Route& route = plan().route;
    const std::size_t i = editor_.selected();
    const mission::Steerpoint& here = route[i];
    if (i + 1 < route.size()) {
        insert_halfway(i);
        return;
    }
    constexpr double kAhead = 20.0 / 60.0;  // degrees of latitude
    const double course =
        i > 0 ? mission::way_between(route[i - 1], here).course_deg * std::numbers::pi / 180.0
              : 0.0;
    const double narrower = std::cos(here.lat_deg * std::numbers::pi / 180.0);
    mission::Place at{here.lat_deg + kAhead * std::cos(course),
                      here.lon_deg + kAhead * std::sin(course) / narrower};
    if (map() != nullptr) {
        constexpr double kEdge = 0.02;  // of the theatre
        const map::Box& box = map()->box();
        const double tall = (box.north - box.south) * kEdge;
        const double wide = (box.east - box.west) * kEdge;
        at.lat_deg = std::clamp(at.lat_deg, box.south + tall, box.north - tall);
        at.lon_deg = std::clamp(at.lon_deg, box.west + wide, box.east - wide);
    }
    insert(at);
    focus_ = true;
}

bool Planner::insert_between(std::size_t from, const mission::Place& at) {
    const bool inserted = editor_.insert_between(from, at);
    message_ = inserted ? "" : too_many();
    changed_ = true;
    reveal_ = true;
    return inserted;
}

void Planner::insert_halfway(std::size_t from) {
    const mission::Steerpoint& a = plan().route.at(from);
    const mission::Steerpoint& b = plan().route.at(from + 1);
    if (insert_between(
            from, {std::midpoint(a.lat_deg, b.lat_deg), std::midpoint(a.lon_deg, b.lon_deg)})) {
        editor_.drop();
    }
    focus_ = true;
}

void Planner::set_kind(Kind kind) {
    message_ = editor_.change("kind", kind_name(kind));
    changed_ = true;
}

void Planner::next_kind() {
    const Kind now = editor_.steerpoint().kind;
    const Kind next = now == Kind::Turn      ? Kind::Initial
                      : now == Kind::Initial ? Kind::Target
                                             : Kind::Turn;
    set_kind(next);
}

// --- picking from a list -------------------------------------------------------------------------

void Planner::choose_from(Choosing what) {
    if (what == Choosing::Nothing && choosing_ == what) {
        return;
    }
    choosing_ = what;
    choices_.clear();
    chosen_ = -1;
    choosing_stores_ = what == Choosing::Stores;
    if (what == Choosing::Plan) {
        list_plans();
    }
    focus_choice_ = what != Choosing::Nothing;
    changed_ = true;
}

void Planner::pick(std::size_t i) {
    const Choosing from = choosing_;
    choose_from(Choosing::Nothing);
    if (from == Choosing::Plan && i < files_.size()) {
        load(files_[i]);
    }
    focus_ = true;
}

void Planner::hang(std::size_t row, std::size_t station) {
    std::array<fm::Store, fm::kStations> loadout = spawn_.loadout;
    if (row >= kHangable.size() || !fm::can_carry(station, kHangable.at(row).store)) {
        return;
    }
    fm::Store& there = loadout.at(station);
    const fm::Store wanted = kHangable.at(row).store;
    there = there == wanted ? fm::Store::kNone : wanted;
    message_ = editor_.change_flight("stores", fm::format_loadout(loadout));
    changed_ = true;
}

void Planner::show_stores() {
    store_rows_.resize(kHangable.size());
    for (std::size_t r = 0; r < kHangable.size(); ++r) {
        store_rows_[r].name = kHangable.at(r).name;
        store_rows_[r].slots.resize(fm::kStations);
        for (std::size_t k = 0; k < fm::kStations; ++k) {
            const fm::Store store = kHangable.at(r).store;
            store_rows_[r].slots[k] = {fm::can_carry(k, store), spawn_.loadout.at(k) == store};
        }
    }
}

// --- the menu of the right button ----------------------------------------------------------------

std::vector<Planner::Action> Planner::actions_for(std::size_t i) {
    std::vector<Action> out;
    const auto add = [&out](std::string text, std::function<void()> act) -> Action& {
        return out.emplace_back(Action{std::move(text), "", false, false, std::move(act)});
    };
    const auto type_it = [this](const char* what) { return [this, what] { type_wanted_ = what; }; };
    const mission::Steerpoint& s = plan().route.at(i);
    const bool last = i + 1 == plan().route.size();
    if (i == 0) {
        add("Name", type_it("name"));
        add(last ? "Add the next one" : "Insert after", [this] { insert_ahead(); }).apart = true;
        add("Land here at the end", [this] { done(editor_.insert_landing()); });
        return out;
    }
    for (const auto& [kind, text] :
         {std::pair{Kind::Turn, "Turn point"}, std::pair{Kind::Initial, "Initial point"},
          std::pair{Kind::Target, "Target"}}) {
        Action& a = add(text, [this, kind] { set_kind(kind); });
        a.sign = kind_name(kind);
        a.on = s.kind == kind;
    }
    add("Name", type_it("name")).apart = true;
    add("Altitude", type_it("alt"));
    add("Speed", type_it("speed"));
    add("Time", type_it("time"));
    if (s.speed_kt || s.time_s) {
        add(s.speed_kt ? "Clear the speed" : "Clear the time", [this] {
            message_ = editor_.change("speed", "");
            changed_ = true;
        });
    }
    add("Insert before", [this, i] { insert_halfway(i - 1); }).apart = true;
    add(last ? "Add the next one" : "Insert after", [this] { insert_ahead(); });
    add("Start in the air here", [this] {
        air_wanted_ = true;
        changed_ = true;
    });
    add(std::format("Delete {}", i + 1), [this] { done(editor_.remove()); }).apart = true;
    return out;
}

std::vector<Planner::Action> Planner::actions_at(const ui::MapSpot& spot) {
    std::vector<Action> out;
    const auto add = [&out](std::string text, std::function<void()> act) {
        out.push_back({std::move(text), "", false, false, std::move(act)});
    };
    const mission::Place at{spot.at.lat_deg, spot.at.lon_deg};
    const std::size_t selected = editor_.selected();
    const std::size_t last = plan().route.size() - 1;
    if (spot.leg) {
        const std::size_t from = *spot.leg;
        add(std::format("Insert between {} and {}", from + 1, from + 2), [this, from, at] {
            if (insert_between(from, at)) {
                editor_.drop();
            }
        });
    }
    if (!spot.leg || *spot.leg != selected) {
        add(std::format("Add after {}", selected + 1), [this, at] { insert(at); });
    }
    if (selected != last) {
        add("Add at the end", [this, at, last] {
            select(last);
            insert(at);
        });
    }
    if (selected > 0) {
        add(std::format("Move {} here", selected + 1), [this, at, selected] {
            changed_ = editor_.move(selected, at) || changed_;
            editor_.drop();
        });
    }
    return out;
}

void Planner::open_line_menu(std::size_t i, Rml::Vector2f at, bool with_keys) {
    select(i);
    open_menu(actions_for(i), at, with_keys);
}

void Planner::open_menu(std::vector<Action> actions, Rml::Vector2f at, bool with_keys) {
    if (typing()) {
        (void)typed(false);
    }
    choose_from(Choosing::Nothing);
    actions_ = std::move(actions);
    Rml::Element* const menu = document_->GetElementById("actions");
    if (menu != nullptr) {
        menu->SetClass("placed", false);
    }
    mouse_ = at;
    menu_wanted_ = true;
    menu_keys_ = with_keys;
    changed_ = true;
}

void Planner::close_menu() {
    if (!actions_.empty()) {
        actions_.clear();
        changed_ = true;
    }
}

void Planner::act(std::size_t i) {
    if (i < actions_.size()) {
        const std::function<void()> chosen = actions_[i].act;
        close_menu();
        focus_ = true;
        chosen();
    }
}

// Beside the mouse, where there is room for all of it.
void Planner::place_menu() {
    Rml::Element* const menu = document_->GetElementById("actions");
    if (menu == nullptr) {
        return;
    }
    const Rml::Vector2f size = menu->GetBox().GetSize(Rml::BoxArea::Border);
    const Rml::Vector2f window{context_.GetDimensions()};
    menu->SetProperty(Rml::PropertyId::Left,
                      Rml::Property{std::clamp(mouse_.x, 0.0F, std::max(0.0F, window.x - size.x)),
                                    Rml::Unit::PX});
    menu->SetProperty(Rml::PropertyId::Top,
                      Rml::Property{std::clamp(mouse_.y, 0.0F, std::max(0.0F, window.y - size.y)),
                                    Rml::Unit::PX});
    menu->SetClass("placed", true);
    Rml::Element* const first = menu->QuerySelector("item");
    if (first != nullptr) {
        (void)first->Focus(menu_keys_);
    }
}

// Before anything else hears of it. A press beside what is open closes that, and on the map does
// nothing else.
void Planner::mouse_pressed(Rml::Event& event) {
    mouse_ = {event.GetParameter("mouse_x", 0.0F), event.GetParameter("mouse_y", 0.0F)};
    const int button = event.GetParameter("button", 0);
    Rml::Element* const target = event.GetTargetElement();
    const Rml::Element* const menu = document_->GetElementById("actions");
    Rml::Element* const view = document_->GetElementById("view");
    const bool open = !actions_.empty() || choosing_ != Choosing::Nothing;
    if (!actions_.empty() && menu != nullptr && menu->Contains(target)) {
        return;
    }
    close_menu();
    if (open && view != nullptr && view->Contains(target)) {
        choose_from(Choosing::Nothing);
        if (button == 0) {
            event.StopPropagation();
        }
    }
    if (button != 1) {
        return;
    }
    for (std::size_t i = 0; i < plan().route.size(); ++i) {
        const Rml::Element* const row = line(i);
        if (row != nullptr && row->Contains(target)) {
            open_line_menu(i, mouse_, false);
        }
    }
}

// --- files ---------------------------------------------------------------------------------------

// One's own, then the examples.
void Planner::list_plans() {
    files_.clear();
    for (const std::filesystem::path& folder : {plans_, examples_}) {
        std::vector<std::filesystem::path> found;
        std::error_code none;  // no folder yet: no files
        for (std::filesystem::directory_iterator at{folder, none}, end; !none && at != end;
             at.increment(none)) {
            if (at->path().extension() == kEnding) {
                found.push_back(at->path());
            }
        }
        std::ranges::sort(found);
        for (const std::filesystem::path& file : found) {
            const std::string name = file.stem().string();
            if (folder == plans_ && name == name_) {
                chosen_ = static_cast<int>(choices_.size());
            }
            choices_.push_back(folder == plans_ ? name : name + " (example)");
            files_.push_back(file);
        }
    }
}

void Planner::load(const std::filesystem::path& file) {
    std::string problem;
    std::optional<mission::Plan> loaded = mission::load_plan(file, problem);
    flight::Spawn spawn = spawn_;
    if (loaded) {
        problem = flight::set_conditions(spawn, loaded->flight);
    }
    if (!loaded || !problem.empty()) {
        message_ = problem;
        return;
    }
    loaded->flight = flight::conditions(spawn);  // also what the file does not say
    editor_.replace(*loaded);
    const std::string name = file.stem().string();
    name_ = file.parent_path() == plans_ && name != kLastFlown ? name : "";
    saved_ = std::move(*loaded);
    message_.clear();
    air_wanted_ = false;
    fit_ = true;
    changed_ = true;
}

bool Planner::write(const std::filesystem::path& file) const {
    std::error_code ignored;  // the file cannot be opened then
    std::filesystem::create_directories(plans_, ignored);
    std::ofstream out{file, std::ios::binary};
    out << mission::format_plan(plan());
    return out.flush().good();
}

std::string Planner::save(const std::string& text) {
    const std::string name = file_name(text);
    if (name.empty()) {
        return "A name has letters and digits.";
    }
    const std::filesystem::path file = plans_ / (name + kEnding);
    std::error_code unknown;
    if (name != name_ && name != write_over_ && std::filesystem::exists(file, unknown)) {
        write_over_ = name;
        return std::format("There is a plan {} already. Enter once more to write over it.", name);
    }
    if (!write(file)) {
        return std::format("Cannot write {}", file.string());
    }
    name_ = name;
    saved_ = plan();
    return "";
}

void Planner::keep_as_last_flown() {
    if (can_save_) {
        const std::filesystem::path file = plans_ / (std::string{kLastFlown} + kEnding);
        if (!write(file)) {
            VIPER_LOG_WARN("app", "cannot keep the plan in {}", file.string());
        }
    }
}

// --- typing --------------------------------------------------------------------------------------

Rml::Element* Planner::line(std::size_t i) const {
    Rml::ElementList lines;
    document_->GetElementsByTagName(lines, "stpt");
    return i < lines.size() ? lines[i] : nullptr;
}

Rml::ElementFormControlInput* Planner::field() const {
    return dynamic_cast<Rml::ElementFormControlInput*>(document_->GetElementById("field"));
}

ui::MapElement* Planner::map() const {
    return document_ != nullptr ? dynamic_cast<ui::MapElement*>(document_->GetElementById("map"))
                                : nullptr;
}

void Planner::type(std::size_t i, const std::string& what) {
    if (typing()) {
        (void)typed(false);
    }
    select(i);
    const auto value = std::ranges::find(kValues, what, &Value::name);
    Rml::Element* const row = line(i);
    Rml::Element* const cell =
        value != kValues.end() && row != nullptr ? row->QuerySelector(value->cell) : nullptr;
    if (cell == nullptr || (i == 0 && what != "name")) {
        return;
    }
    row->ScrollIntoView({Rml::ScrollAlignment::Nearest, Rml::ScrollAlignment::Nearest});
    const mission::Steerpoint& s = editor_.steerpoint();
    std::string text = s.name;
    if (what == "alt") {
        text = std::format("{:.0f}", s.altitude_ft);
    } else if (what == "speed") {
        text = s.speed_kt ? std::format("{:.0f}", *s.speed_kt) : "";
    } else if (what == "time") {
        text = s.time_s ? mission::clock_text(*s.time_s) : "";
    }
    open_field(*cell, what, text);
}

void Planner::type_flight(const std::string& what) {
    if (typing()) {
        (void)typed(false);
    }
    Rml::Element* const cell = document_->GetElementById(what);
    if (cell != nullptr) {
        if (what == "plan") {
            write_over_.clear();
            open_field(*cell, what, name_);
            return;
        }
        open_field(*cell, what,
                   what == "takeoff"
                       ? mission::clock_text(flight::seconds_of_day(spawn_)).substr(0, 5)
                       : std::format("{:03.0f}/{:.0f}", spawn_.wind_from_deg, spawn_.wind_kt));
    }
}

// Over the value, which has the class `left` if it stands on the left.
void Planner::open_field(Rml::Element& cell, const std::string& what, const std::string& text) {
    Rml::Element* const dock = document_->GetElementById("dock");
    if (dock == nullptr || field() == nullptr) {
        return;
    }
    choose_from(Choosing::Nothing);
    const Rml::Vector2f at = cell.GetAbsoluteOffset(Rml::BoxArea::Border) -
                             dock->GetAbsoluteOffset(Rml::BoxArea::Padding);
    const Rml::Vector2f size = cell.GetBox().GetSize(Rml::BoxArea::Border);
    const float taller = std::round(3.0F * context_.GetDensityIndependentPixelRatio());
    Rml::ElementFormControlInput& input = *field();
    const auto set = [&input](Rml::PropertyId id, float pixels) {
        input.SetProperty(id, Rml::Property{pixels, Rml::Unit::PX});
    };
    set(Rml::PropertyId::Left, at.x);
    set(Rml::PropertyId::Top, at.y - taller);
    set(Rml::PropertyId::Width, size.x);
    set(Rml::PropertyId::Height, size.y + 2.0F * taller);
    input.SetProperty(Rml::PropertyId::Display, Rml::Style::Display::Block);
    input.SetClass("left", cell.IsClassSet("left"));
    input.SetClass("wrong", false);
    input.SetValue(text);
    typed_ = what;
    (void)input.Focus();
    input.Select();
}

// Takes over what was typed. False if it was wrong; the field stays then, or the value is as it
// was.
bool Planner::typed(bool keep_if_wrong) {
    if (typed_ == "plan" && !keep_if_wrong) {
        leave_field();  // one went elsewhere: that is no wish to save
        return true;
    }
    const std::string value = typed_ == "plan" ? std::string{field()->GetValue()}
                                               : as_in_the_file(typed_, field()->GetValue());
    const std::string problem = typed_ == "plan"        ? save(value)
                                : of_the_flight(typed_) ? editor_.change_flight(typed_, value)
                                                        : editor_.change(typed_, value);
    message_ = problem;
    changed_ = true;
    if (!problem.empty() && keep_if_wrong) {
        field()->SetClass("wrong", true);
        return false;
    }
    leave_field();
    return problem.empty();
}

void Planner::leave_field() {
    typed_.clear();  // first: the field hears that it loses the keys
    field()->SetProperty(Rml::PropertyId::Display, Rml::Style::Display::None);
}

void Planner::type_next(int identifier) {
    const std::string what = typed_;
    const std::size_t i = editor_.selected();
    if (!typed(true)) {
        return;
    }
    if (of_the_flight(what) || what == "plan") {
        if (identifier == Rml::Input::KI_TAB && what == "takeoff") {
            type_flight("wind");
        } else {
            focus_ = true;
        }
        return;
    }
    const std::size_t last = plan().route.size() - 1;
    const auto value =
        static_cast<std::size_t>(std::ranges::find(kValues, what, &Value::name) - kValues.begin());
    if (identifier == Rml::Input::KI_TAB) {
        if (i > 0 && value + 1 < kValues.size()) {
            type(i, kValues[value + 1].name);
        } else if (i < last) {
            type(i + 1, kValues[0].name);
        } else {
            focus_ = true;
        }
    } else if (identifier == Rml::Input::KI_UP && i > 0) {
        type(i - 1, i == 1 ? "name" : what);
    } else if (identifier == Rml::Input::KI_DOWN && i < last) {
        type(i + 1, what);
    } else {
        focus_ = true;
    }
}

void Planner::ProcessEvent(Rml::Event& event) {
    if (event.GetId() == Rml::EventId::Mousedown) {
        mouse_pressed(event);
        return;
    }
    if (!typing()) {
        return;
    }
    if (event.GetId() == Rml::EventId::Blur) {
        (void)typed(false);
        return;
    }
    switch (key_of(event)) {
        case Rml::Input::KI_RETURN:
        case Rml::Input::KI_NUMPADENTER:
            if (typed(true)) {
                focus_ = true;
            }
            break;
        case Rml::Input::KI_ESCAPE:
            message_.clear();
            changed_ = true;
            leave_field();
            focus_ = true;
            break;
        case Rml::Input::KI_TAB:
        case Rml::Input::KI_UP:
        case Rml::Input::KI_DOWN: type_next(key_of(event)); break;
        default: return;  // for the field
    }
    event.StopPropagation();
}

// --- what one sees -------------------------------------------------------------------------------

void Planner::update() {
    if (document_ == nullptr) {
        return;
    }
    // The lines are as of the last update of the context.
    if (reveal_ || focus_) {
        Rml::Element* const row = line(editor_.selected());
        if (row != nullptr && !changed_) {
            row->ScrollIntoView({Rml::ScrollAlignment::Nearest, Rml::ScrollAlignment::Nearest});
            if (focus_ && !typing()) {
                (void)row->Focus(true);
            }
            reveal_ = focus_ = false;
        }
    }
    if (!type_wanted_.empty()) {
        const std::string what = std::exchange(type_wanted_, {});
        if (of_the_flight(what) || what == "plan") {
            type_flight(what);
        } else {
            type(editor_.selected(), what);
        }
    }
    if (focus_choice_ && !changed_) {
        focus_choice_ = false;
        Rml::Element* choice = nullptr;
        for (const char* const which :
             {"#loadout .slot.on", "#loadout .slot.possible", "#choices key.on", "#choices key"}) {
            const bool stores = std::string_view{which}.starts_with("#loadout");
            if (choice == nullptr && stores == choosing_stores_) {
                choice = document_->QuerySelector(which);
            }
        }
        if (choice != nullptr) {
            (void)choice->Focus(true);
        }
    }
    if (menu_wanted_ && !changed_) {
        menu_wanted_ = false;
        place_menu();
    }
    std::optional<PlanCheck::Answer> answer = check_.take();
    if (answer && answer->number == editor_.revision()) {
        answered_ = answer->number;
        ground_ = std::move(answer->ground);
        legs_ = std::move(answer->legs);
        bad_.clear();
        for (const fm::Needs needs : answer->check.needs) {
            bad_.push_back(needs > fm::Needs::Afterburner);
        }
        remarks_.clear();
        has_warning_ = false;
        for (flight::Remark& r : answer->check.remarks) {
            r.text.front() =
                static_cast<char>(std::toupper(static_cast<unsigned char>(r.text.front())));
            remarks_.push_back({r.warning, std::move(r.text)});
            has_warning_ = has_warning_ || r.warning;
        }
        changed_ = true;
    }
    if (changed_) {
        refresh();
    }
    show_scale();
}

void Planner::refresh() {
    changed_ = false;
    (void)flight::set_conditions(spawn_, plan().flight);
    const mission::Route& route = plan().route;
    const double begin = flight::seconds_of_day(spawn_);
    const mission::Timetable table = mission::timetable(route, begin);
    if (asked_ != editor_.revision()) {
        asked_ = editor_.revision();
        check_.ask({asked_, route, spawn_});
    }
    show_stores();
    lines_.clear();
    double miles = 0.0;
    for (std::size_t i = 0; i < route.size(); ++i) {
        const mission::Steerpoint& s = route[i];
        Line l;
        l.number = std::format("{}", i + 1);
        l.name = s.name;
        l.altitude = thousands(s.altitude_ft);
        l.kind = kind_name(s.kind);
        l.time = mission::clock_text(begin);
        if (i > 0) {
            const mission::Leg& leg = table.legs[i - 1];
            l.speed = std::format("{:.0f}", leg.speed_kt);
            l.course = course_text(leg.way.course_deg);
            l.miles = std::format("{:.1f}", leg.way.distance_nm);
            l.time = mission::clock_text(begin + leg.arrival_s);
            l.own_speed = s.speed_kt.has_value();
            l.own_time = s.time_s.has_value();
            l.bad = i - 1 < bad_.size() && bad_[i - 1];
            l.low = i - 1 < legs_.size() && legs_[i - 1].clearance_ft < 0.0;
            miles += leg.way.distance_nm;
        }
        lines_.push_back(std::move(l));
    }
    const mission::Steerpoint& s = editor_.steerpoint();
    selected_ = static_cast<int>(editor_.selected());
    selected_number_ = lines_[editor_.selected()].number;
    selected_name_ = s.name;
    position_ = map::position_text({s.lat_deg, s.lon_deg});
    leg_ = highest_ = clearance_ = "-";
    if (editor_.selected() > 0) {
        const std::size_t leg = editor_.selected() - 1;
        leg_ = std::format("{} to {}", leg + 1, leg + 2);
        if (answered_ == editor_.revision() && leg < legs_.size()) {
            highest_ = thousands(std::round(legs_[leg].highest_ft / 10.0) * 10.0) + " FT";
            clearance_ = thousands(std::floor(legs_[leg].clearance_ft / 10.0) * 10.0) + " FT";
        }
    }
    const std::string utc = sim::utc_text(spawn_.epoch_days);
    date_ = date_text(utc);
    takeoff_ = utc.substr(11, 5) + " Z";
    wind_ = wind_text(spawn_);
    stores_ = stores_text(spawn_.loadout);
    total_miles_ = std::format("{:.0f}", miles);
    const auto seconds =
        table.legs.empty() ? 0 : static_cast<int>(std::lround(table.legs.back().arrival_s));
    total_time_ = std::format("{}:{:02}", seconds / 60, seconds % 60);
    title_ = name_.empty() ? "Mission planner" : name_ + (plan() == saved_ ? "" : " *");
    can_undo_ = editor_.can_undo();
    in_the_air_ = in_the_air_at().has_value();
    show_on_map(table);
    if (answered_ == editor_.revision()) {
        show_from_the_side(table);  // while one drags, as it was
    }
    model_.DirtyAllVariables();
}

void Planner::show_on_map(const mission::Timetable& table) {
    if (map() == nullptr) {
        return;
    }
    ui::MapContent content;
    content.route = waypoints(plan().route);
    for (std::size_t i = 0; i < content.route.size(); ++i) {
        ui::MapWaypoint& w = content.route[i];
        w.selected = i == editor_.selected();
        if (i > 0) {
            const mission::Way& way = table.legs[i - 1].way;
            w.leg = std::format("{}/{:.0f}", course_text(way.course_deg), way.distance_nm);
            w.leg_miles = way.distance_nm;
            w.leg_is_bad = lines_[i].bad || lines_[i].low;
        }
    }
    if (std::exchange(fit_, false)) {
        const map::Box part = part_around(content.route);
        const map::Box& all = map()->box();
        content.part = {std::max(part.south, all.south), std::min(part.north, all.north),
                        std::max(part.west, all.west), std::min(part.east, all.east)};
    }
    map()->show(std::move(content));
}

void Planner::show_from_the_side(const mission::Timetable& table) {
    auto* const strip = dynamic_cast<ui::ProfileElement*>(document_->GetElementById("strip"));
    if (strip == nullptr) {
        return;
    }
    ui::ProfileContent content;
    content.ground = ground_;
    const std::vector<ui::MapWaypoint> signs = waypoints(plan().route);
    double along = 0.0;
    for (std::size_t i = 0; i < signs.size(); ++i) {
        along += i > 0 ? table.legs[i - 1].way.distance_nm : 0.0;
        content.points.push_back({.along_nm = along,
                                  .altitude_ft = plan().route[i].altitude_ft,
                                  .sign = signs[i].sign,
                                  .label = lines_[i].number,
                                  .selected = i == editor_.selected(),
                                  .leg_is_bad = lines_[i].bad || lines_[i].low});
    }
    strip->show(std::move(content));
}

// As long as a round number of miles in the middle of the map.
void Planner::show_scale() {
    Rml::Element* const scale = document_->GetElementById("scale");
    if (map() == nullptr || scale == nullptr || map()->view().pixels_per_degree() <= 0.0) {
        return;
    }
    const map::View& view = map()->view();
    const map::Point size = view.size();
    const double lat = view.position({size.x * 0.5, size.y * 0.5}).lat_deg;
    const double per_mile =
        view.pixels_per_degree() / 60.0 / std::cos(lat * std::numbers::pi / 180.0);
    const double longest = 200.0 * static_cast<double>(context_.GetDensityIndependentPixelRatio());
    int miles = 1;
    for (const int more : {2, 5, 10, 20, 50, 100}) {
        miles = more * per_mile <= longest ? more : miles;
    }
    const Rml::Property width{static_cast<float>(std::round(miles * per_mile)), Rml::Unit::PX};
    const Rml::Property* const now = scale->GetLocalProperty(Rml::PropertyId::Width);
    if (now == nullptr || *now != width) {
        scale->SetProperty(Rml::PropertyId::Width, width);
    }
    if (miles != scale_miles_) {
        scale_miles_ = miles;
        model_.DirtyVariable("scale_miles");
    }
}

void Planner::show_cursor(const std::optional<map::Position>& at, double elevation_m) {
    std::string cursor;
    std::string elevation;
    std::string from;
    if (at) {
        mission::Steerpoint there;
        there.lat_deg = at->lat_deg;
        there.lon_deg = at->lon_deg;
        const mission::Way way = mission::way_between(editor_.steerpoint(), there);
        cursor = map::position_text(*at);
        elevation = thousands(elevation_m / 0.3048);
        from = std::format("{} / {:.0f} NM", course_text(way.course_deg), way.distance_nm);
    }
    if (cursor != cursor_ || elevation != cursor_elevation_ || from != cursor_from_) {
        cursor_ = std::move(cursor);
        cursor_elevation_ = std::move(elevation);
        cursor_from_ = std::move(from);
        for (const char* const name : {"cursor", "cursor_elevation", "cursor_from"}) {
            model_.DirtyVariable(name);
        }
    }
}

void Planner::wait_for_check() {
    update();  // asks
    check_.wait();
    update();
}

}  // namespace viper::app
