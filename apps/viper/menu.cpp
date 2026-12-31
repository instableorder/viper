#include "menu.hpp"

#include <viper/core/log.hpp>

#include <RmlUi/Core.h>
#include <algorithm>
#include <string_view>
#include <utility>

namespace viper::app {

namespace {

constexpr char kModel[] = "menu";  // <body data-model="menu">

constexpr std::array<const char*, 4> kDocuments{nullptr, "main_menu.rml", "pause.rml", "cover.rml"};

// choose('fly') in a screen.
constexpr std::array<std::pair<std::string_view, Menu::Choice>, 6> kChoices{{
    {"fly", Menu::Choice::Fly},
    {"resume", Menu::Choice::Resume},
    {"again", Menu::Choice::Again},
    {"end", Menu::Choice::End},
    {"controls", Menu::Choice::Controls},
    {"exit", Menu::Choice::Exit},
}};

}  // namespace

Menu::Menu(Rml::Context& context, const std::filesystem::path& data,
           std::vector<ScheduledFlight> schedule)
    : context_(context), folder_(data / "ui"), schedule_(std::move(schedule)) {
    Rml::DataModelConstructor model = context_.CreateDataModel(kModel);
    Rml::StructHandle<ScheduledFlight> flight = model.RegisterStruct<ScheduledFlight>();
    flight.RegisterMember("time", &ScheduledFlight::time);
    flight.RegisterMember("callsign", &ScheduledFlight::callsign);
    flight.RegisterMember("mission", &ScheduledFlight::mission);
    flight.RegisterMember("start", &ScheduledFlight::start);
    flight.RegisterMember("stores", &ScheduledFlight::stores);
    model.RegisterArray<std::vector<ScheduledFlight>>();
    model.Bind("schedule", &schedule_);
    model.Bind("selected", &selected_);
    model.Bind("problem", &problem_);
    model.Bind("time", &time_);
    model.Bind("flown", &flown_);
    model.BindEventCallback(
        "select", [this](Rml::DataModelHandle handle, Rml::Event&, const Rml::VariantList& line) {
            selected_ = line.at(0).Get<int>();
            handle.DirtyVariable("selected");
        });
    model.BindEventCallback(
        "choose", [this](Rml::DataModelHandle, Rml::Event&, const Rml::VariantList& what) {
            const auto name = what.at(0).Get<Rml::String>();
            const auto* const found =
                std::ranges::find(kChoices, name, &std::pair<std::string_view, Choice>::first);
            choice_ = found != kChoices.end() ? found->second : Choice::None;
        });
    model.BindEventCallback(
        "key", [this](Rml::DataModelHandle, Rml::Event&, const Rml::VariantList& pressed) {
            key(pressed.at(0).Get<int>());
        });
    load();
}

Menu::~Menu() {
    unload();
    context_.RemoveDataModel(kModel);
}

void Menu::load() {
    for (std::size_t i = 0; i < documents_.size(); ++i) {
        if (kDocuments[i] != nullptr) {
            documents_[i] = context_.LoadDocument((folder_ / kDocuments[i]).string());
        }
    }
    if (!ok()) {
        VIPER_LOG_ERROR("ui", "cannot load the menus from {}", folder_.string());
    }
    context_.Update();  // fills in the schedule's lines, so that one can be focused
}

void Menu::unload() {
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
    return std::ranges::count(documents_, nullptr) == 1;  // Screen::None has none
}

Rml::ElementDocument* Menu::document() const noexcept {
    return documents_[static_cast<std::size_t>(screen_)];
}

void Menu::show_main(std::string problem) {
    problem_ = std::move(problem);
    open(Screen::Main);
}

void Menu::show_pause(std::string time, std::string flown) {
    time_ = std::move(time);
    flown_ = std::move(flown);
    open(Screen::Pause);
}

void Menu::show_cover() {
    open(Screen::Cover);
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
    const bool enter =
        identifier == Rml::Input::KI_RETURN || identifier == Rml::Input::KI_NUMPADENTER;
    const Rml::Element* const focus = context_.GetFocusElement();
    if (enter && focus != nullptr && focus->GetTagName() == "row") {
        choice_ = Choice::Fly;
    }
}

}  // namespace viper::app
