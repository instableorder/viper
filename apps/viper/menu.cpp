#include "menu.hpp"

#include <viper/core/log.hpp>

#include <RmlUi/Core.h>
#include <algorithm>
#include <cmath>
#include <format>
#include <string_view>
#include <utility>

namespace viper::app {

namespace {

constexpr char kModel[] = "menu";  // <body data-model="menu">

constexpr std::array<const char*, 6> kDocuments{nullptr,     "main_menu.rml", "pause.rml",
                                                "cover.rml", "map.rml",       "planner.rml"};

bool needs_map(Menu::Screen screen) {
    return screen == Menu::Screen::Map || screen == Menu::Screen::Planner;
}

// choose('fly') in a screen.
constexpr std::array<std::pair<std::string_view, Menu::Choice>, 10> kChoices{{
    {"fly", Menu::Choice::Fly},
    {"resume", Menu::Choice::Resume},
    {"again", Menu::Choice::Again},
    {"end", Menu::Choice::End},
    {"controls", Menu::Choice::Controls},
    {"exit", Menu::Choice::Exit},
    {"map", Menu::Choice::Map},
    {"plan", Menu::Choice::Plan},
    {"fly-plan", Menu::Choice::FlyPlan},
    {"back", Menu::Choice::Back},
}};

}  // namespace

Menu::Menu(Rml::Context& context, const std::filesystem::path& data,
           std::vector<ScheduledFlight> schedule, const std::filesystem::path& theatre,
           const fight::Start& common, const std::filesystem::path& plans)
    : context_(context),
      folder_(data / "ui"),
      schedule_(std::move(schedule)),
      has_map_(!theatre.empty()) {
    if (has_map_) {
        maps_.emplace(theatre);
        Rml::Factory::RegisterElementInstancer("map", &*maps_);
        Rml::Factory::RegisterElementInstancer("profile", &profiles_);
    }
    Rml::DataModelConstructor model = context_.CreateDataModel(kModel);
    Rml::StructHandle<ScheduledFlight> flight = model.RegisterStruct<ScheduledFlight>();
    flight.RegisterMember("icon", &ScheduledFlight::icon);
    flight.RegisterMember("time", &ScheduledFlight::time);
    flight.RegisterMember("callsign", &ScheduledFlight::callsign);
    flight.RegisterMember("mission", &ScheduledFlight::mission);
    flight.RegisterMember("place", &ScheduledFlight::place);
    flight.RegisterMember("detail", &ScheduledFlight::detail);
    flight.RegisterMember("stores", &ScheduledFlight::stores);
    flight.RegisterMember("wind", &ScheduledFlight::wind);
    flight.RegisterMember("brief", &ScheduledFlight::brief);
    model.RegisterArray<std::vector<ScheduledFlight>>();
    model.Bind("schedule", &schedule_);
    model.Bind("selected", &selected_);
    model.Bind("problem", &problem_);
    model.Bind("time", &time_);
    model.Bind("flown", &flown_);
    model.Bind("crashed", &crashed_);
    model.Bind("loading", &loading_);
    model.Bind("loading_about", &loading_about_);
    model.Bind("has_map", &has_map_);
    model.Bind("position", &position_);
    model.Bind("elevation", &elevation_);
    model.BindEventCallback(
        "select", [this](Rml::DataModelHandle handle, Rml::Event&, const Rml::VariantList& line) {
            selected_ = line.at(0).Get<int>();
            handle.DirtyVariable("selected");
            show_selected_on_map();
        });
    model.BindEventCallback(
        "choose", [this](Rml::DataModelHandle, Rml::Event&, const Rml::VariantList& what) {
            choose(what.at(0).Get<Rml::String>());
        });
    model.BindEventCallback(
        "key", [this](Rml::DataModelHandle, Rml::Event&, const Rml::VariantList& pressed) {
            key(pressed.at(0).Get<int>());
        });
    if (has_map_) {
        planner_.emplace(context_, data, theatre, plans, common,
                         [this](std::string_view name) { choose(name); });
    }
    load();
}

Menu::~Menu() {
    unload();
    context_.RemoveDataModel(kModel);
}

void Menu::choose(std::string_view name) {
    choice_ = Choice::None;
    for (const auto& [said, choice] : kChoices) {
        if (said == name) {
            choice_ = choice;
        }
    }
}

void Menu::load() {
    for (std::size_t i = 0; i < documents_.size(); ++i) {
        if (kDocuments[i] != nullptr && (has_map_ || !needs_map(static_cast<Screen>(i)))) {
            documents_[i] = context_.LoadDocument((folder_ / kDocuments[i]).string());
        }
    }
    if (!ok()) {
        VIPER_LOG_ERROR("ui", "cannot load the menus from {}", folder_.string());
    }
    if (planner_) {
        planner_->attach(documents_[static_cast<std::size_t>(Screen::Planner)]);
    }
    context_.Update();  // fills in the schedule's lines, so that one can be focused
    show_selected_on_map();
}

void Menu::show_selected_on_map() {
    Rml::ElementDocument* const main = documents_[static_cast<std::size_t>(Screen::Main)];
    auto* const map =
        main != nullptr ? dynamic_cast<viper::ui::MapElement*>(main->GetElementById("mission-map"))
                        : nullptr;
    if (map != nullptr && selected() < schedule_.size()) {
        map->show(schedule_[selected()].on_the_map);
    }
}

void Menu::unload() {
    if (planner_) {
        planner_->attach(nullptr);
    }
    for (Rml::ElementDocument*& d : documents_) {
        if (d != nullptr) {
            d->Close();
            d = nullptr;
        }
    }
    context_.Update();  // closed documents go with the next update
}

void Menu::reload() {
    unload();
    Rml::Factory::ClearStyleSheetCache();
    load();
    show();
}

bool Menu::ok() const noexcept {
    const int without = has_map_ ? 1 : 3;  // Screen::None has none
    return std::ranges::count(documents_, nullptr) == without;
}

Rml::ElementDocument* Menu::document() const noexcept {
    return documents_[static_cast<std::size_t>(screen_)];
}

void Menu::show_main(std::string problem) {
    problem_ = std::move(problem);
    open(Screen::Main);
}

void Menu::show_pause(std::string time, std::string flown, bool crashed) {
    crashed_ = crashed;
    time_ = std::move(time);
    flown_ = std::move(flown);
    open(Screen::Pause);
}

void Menu::show_cover(const ScheduledFlight* flight) {
    loading_ = flight != nullptr ? flight->callsign : "";
    loading_about_ = flight != nullptr ? std::format("{} \u00b7 {}, {}", flight->mission,
                                                     flight->place, flight->detail)
                                       : "";
    open(Screen::Cover);
}

void Menu::show_map(std::vector<viper::ui::MapWaypoint> route) {
    if (has_map_ && screen_ != Screen::Map) {
        auto* const map = dynamic_cast<viper::ui::MapElement*>(
            documents_[static_cast<std::size_t>(Screen::Map)]->GetElementById("map"));
        if (map != nullptr) {
            viper::ui::MapContent content;
            content.route = std::move(route);
            map->show(std::move(content));
        }
        below_map_ = screen_;
        open(Screen::Map);
    }
}

void Menu::show_planner(std::string problem) {
    if (planner_) {
        open(Screen::Planner);
        planner_->opened(std::move(problem));
    }
}

void Menu::go_back() {
    if (screen_ == Screen::Map) {
        open(below_map_);
    } else if (screen_ == Screen::Planner) {
        show_main();
    }
}

void Menu::update() {
    if (screen_ == Screen::Planner && !hidden_) {
        planner_->update();
    }
}

std::optional<viper::map::Position> Menu::under_mouse() const {
    if (!needs_map(screen_)) {
        return std::nullopt;
    }
    const auto* const map =
        dynamic_cast<const viper::ui::MapElement*>(document()->GetElementById("map"));
    return map != nullptr ? map->under_mouse() : std::nullopt;
}

void Menu::show_position(std::optional<viper::map::Position> at, double elevation_m) {
    if (screen_ == Screen::Planner) {
        planner_->show_cursor(at, elevation_m);
        return;
    }
    std::string position;
    std::string elevation;
    if (at) {
        constexpr double kFeet = 1.0 / 0.3048;
        position = viper::map::position_text(*at);
        elevation = std::format("{}", std::lround(elevation_m * kFeet));
    }
    if (position != position_ || elevation != elevation_) {
        position_ = std::move(position);
        elevation_ = std::move(elevation);
        Rml::DataModelHandle model = context_.GetDataModel(kModel).GetModelHandle();
        model.DirtyVariable("position");
        model.DirtyVariable("elevation");
    }
}

void Menu::close() {
    open(Screen::None);
}

void Menu::open(Screen screen) {
    if (document() != nullptr) {
        document()->Hide();
    }
    screen_ = screen;
    choice_ = Choice::None;
    context_.GetDataModel(kModel).GetModelHandle().DirtyAllVariables();
    show();
}

void Menu::set_hidden(bool hidden) {
    if (hidden != hidden_) {
        hidden_ = hidden;
        show();
    }
}

void Menu::show() {
    if (document() == nullptr) {
        return;
    }
    if (hidden_) {
        document()->Hide();
        return;
    }
    document()->Show();  // focuses what has `autofocus`
    Rml::ElementList lines;
    document()->GetElementsByTagName(lines, "row");
    if (selected() < lines.size()) {
        lines[selected()]->Focus(true);
    }
}

Menu::Choice Menu::take_choice() noexcept {
    return std::exchange(choice_, Choice::None);
}

// The keys that RmlUi does not know what to do with: it moves the focus with
// the arrows, and Enter clicks what has it.
void Menu::key(int identifier) {
    if (identifier == Rml::Input::KI_ESCAPE && screen_ == Screen::Pause) {
        choice_ = Choice::Resume;
        return;
    }
    if (identifier == Rml::Input::KI_ESCAPE && screen_ == Screen::Map) {
        choice_ = Choice::Back;
        return;
    }
    const bool enter =
        identifier == Rml::Input::KI_RETURN || identifier == Rml::Input::KI_NUMPADENTER;
    const Rml::Element* const focus = context_.GetFocusElement();
    if (enter && focus != nullptr && focus->GetTagName() == "row") {
        choice_ = Choice::Fly;
    }
}

}  // namespace viper::app
