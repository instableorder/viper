// viper_ui_shot: the UI's screens as pictures, without a GPU or a window.
//
//   viper_ui_shot DATA_DIR THEATRE_DIR OUT_DIR [DOCUMENT.rml...]
//
// Draws the game's menus, the map of the theatre and the documents named to OUT_DIR/ui-<name>.png,
// 1920 x 1080, and to ui-<name>-small.png as in a window of 960 x 600. Fails (exit 1) if RmlUi
// complains about anything, if a document has text that RmlUi drops without a word, if one needs
// what the game's renderer cannot draw (soft_render.hpp), or if a document in
// DATA_DIR/ui has no picture.
#include "departures.hpp"
#include "menu.hpp"
#include "soft_render.hpp"

#include <viper/fight/flight_world.hpp>
#include <viper/mission/route.hpp>
#include <viper/ui/map_element.hpp>
#include <viper/ui/ui.hpp>

#include <RmlUi/Core.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <format>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

namespace {

constexpr int kChannels = 3;

class Complaints final : public Rml::SystemInterface {
public:
    bool LogMessage(Rml::Log::Type type, const Rml::String& message) override {
        if (type == Rml::Log::LT_ERROR || type == Rml::Log::LT_ASSERT ||
            type == Rml::Log::LT_WARNING) {
            ++count_;
            std::fprintf(stderr, "RmlUi: %s\n", message.c_str());
        }
        return true;
    }
    [[nodiscard]] int count() const noexcept { return count_; }

private:
    int count_ = 0;
};

// RmlUi lays out only the elements in a flex container, and says nothing about
// text that stands beside them. False (printed) if there is any.
bool all_text_shows(Rml::ElementDocument& document) {
    Rml::ElementList texts;
    Rml::ElementUtilities::GetElementsByTagName(texts, &document, "#text");
    bool all = true;
    for (Rml::Element* e : texts) {
        const auto* text = rmlui_dynamic_cast<Rml::ElementText*>(e);
        const Rml::Element* parent = e->GetParentNode();
        const bool blank =
            text == nullptr || Rml::StringUtilities::StripWhitespace(text->GetText()).empty();
        if (!blank && parent != nullptr &&
            parent->GetComputedValues().display() == Rml::Style::Display::Flex) {
            std::fprintf(stderr,
                         "%s: \"%s\" stands directly in a flex container and is not drawn\n",
                         document.GetSourceURL().c_str(), text->GetText().c_str());
            all = false;
        }
    }
    return all;
}

// Pictures of what the context shows.
class Camera {
public:
    Camera(Rml::Context& context, viper::tests::SoftRender& render, std::filesystem::path folder,
           std::string suffix)
        : context_(context),
          render_(render),
          folder_(std::move(folder)),
          suffix_(std::move(suffix)) {}

    void shoot(const std::string& name) {
        const Rml::Colourb world{92, 108, 132};  // where a screen lets it show through
        render_.begin(world);
        paint_maps(name);
        for (int i = 0; i < context_.GetNumDocuments(); ++i) {
            Rml::ElementDocument* const document = context_.GetDocument(i);
            if (document->IsVisible()) {
                ok_ = all_text_shows(*document) && ok_;
                shown_.insert(std::filesystem::path{document->GetSourceURL()}.filename().string());
            }
        }
        context_.Render();
        const std::filesystem::path png = folder_ / std::format("ui-{}{}.png", name, suffix_);
        const std::vector<std::uint8_t> picture = render_.picture();
        const Rml::Vector2i size = context_.GetDimensions();
        const int row_bytes = size.x * kChannels;
        if (stbi_write_png(png.string().c_str(), size.x, size.y, kChannels, picture.data(),
                           row_bytes) == 0) {
            fail("cannot write " + png.string());
        }
        for (const std::string& feature : render_.unsupported()) {
            fail(std::format("{}: the game cannot draw {}", name, feature));
        }
        std::printf("%s\n", png.string().c_str());
    }

    void fail(const std::string& why) {
        std::fprintf(stderr, "%s\n", why.c_str());
        ok_ = false;
    }

    [[nodiscard]] bool ok() const noexcept { return ok_; }
    [[nodiscard]] bool has_shown(const std::string& document) const {
        return shown_.contains(document);
    }

private:
    // They are painted in the background, and taken over a few tiles per update.
    void paint_maps(const std::string& name) {
        constexpr int kMostUpdates = 20'000;
        for (int i = 0; i < kMostUpdates; ++i) {
            context_.Update();
            if (maps_complete()) {
                return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds{1});
        }
        fail(name + ": the map is not painted");
    }

    [[nodiscard]] bool maps_complete() const {
        Rml::ElementList maps;
        for (int i = 0; i < context_.GetNumDocuments(); ++i) {
            if (context_.GetDocument(i)->IsVisible()) {
                context_.GetDocument(i)->GetElementsByTagName(maps, "map");
            }
        }
        return std::ranges::all_of(maps, [](Rml::Element* e) {
            const auto* const map = dynamic_cast<const viper::ui::MapElement*>(e);
            return map == nullptr || map->complete();
        });
    }

    Rml::Context& context_;
    viper::tests::SoftRender& render_;
    std::filesystem::path folder_;
    std::string suffix_;
    std::set<std::string> shown_;  // file names
    bool ok_ = true;
};

void press(Rml::Context& context, Rml::Input::KeyIdentifier key) {
    context.ProcessKeyDown(key, 0);
    context.ProcessKeyUp(key, 0);
    context.Update();
}

void shoot_menus(Rml::Context& context, Camera& camera, const std::filesystem::path& data,
                 const std::filesystem::path& theatre, const viper::mission::Route& route) {
    std::vector<viper::app::ScheduledFlight> schedule;
    for (viper::app::Departure& d : viper::app::departures({}, {}, nullptr)) {
        schedule.push_back(std::move(d.line));
    }
    viper::fight::Start common;
    common.route = route;
    common.spawn.loadout[1] = common.spawn.loadout[7] = viper::fm::Store::kKestrel;
    // Only to look at: nothing is saved here.
    viper::app::Menu menu{context, data, schedule, theatre, common, data / "routes"};
    menu.show_main();
    camera.shoot("main_menu");
    press(context, Rml::Input::KI_DOWN);
    camera.shoot("main_menu-air");
    press(context, Rml::Input::KI_DOWN);
    camera.shoot("main_menu-intercept");
    menu.show_main("data/fm/stores/kestrel.csv cannot be read");
    press(context, Rml::Input::KI_LEFT);
    camera.shoot("main_menu-problem");
    menu.show_pause("18:42", "12:27");
    camera.shoot("pause");
    menu.show_pause("18:44", "14:03", true);
    camera.shoot("crashed");
    menu.show_cover(&schedule.back());
    camera.shoot("cover");
    menu.show_cover(nullptr);
    camera.shoot("cover-unnamed");
    menu.show_main();
    menu.show_map({});
    const Rml::Vector2i size = context.GetDimensions();
    context.ProcessMouseMove(size.x / 3, size.y / 3, 0);
    context.Update();
    menu.show_position(menu.under_mouse(), 1091.0);
    camera.shoot("map");
    context.ProcessMouseWheel(-6.0F, 0);
    camera.shoot("map-closer");
    menu.show_main();
    menu.show_map(viper::app::waypoints(route));
    context.ProcessMouseWheel(6.0F, 0);  // back again
    camera.shoot("map-route");

    menu.show_planner();
    viper::app::Planner& planner = *menu.planner();
    const auto settle = [&] {  // what one frame after the other does in the game
        for (int i = 0; i < 3; ++i) {
            menu.update();
            context.Update();
        }
        planner.wait_for_check();
    };
    settle();
    for (int i = 0; i < 8; ++i) {
        press(context, Rml::Input::KI_DOWN);
    }
    menu.show_position(menu.under_mouse(), 1091.0);
    settle();
    camera.shoot("planner");
    press(context, Rml::Input::KI_RETURN);
    settle();
    press(context, Rml::Input::KI_TAB);
    press(context, Rml::Input::KI_TAB);
    context.ProcessTextInput("184100");
    context.Update();
    camera.shoot("planner-typing");
    press(context, Rml::Input::KI_RETURN);
    settle();
    camera.shoot("planner-too-fast");
    Rml::ElementDocument* const document = context.GetFocusElement()->GetOwnerDocument();
    document->GetElementById("stores")->Click();
    settle();
    camera.shoot("planner-stores");
    press(context, Rml::Input::KI_ESCAPE);
    settle();
    const auto right_click = [&](int x, int y) {
        context.ProcessMouseMove(x, y, 0);
        context.ProcessMouseButtonDown(1, 0);
        context.ProcessMouseButtonUp(1, 0);
        settle();
    };
    Rml::Element* const row = document->GetElementById("selected");
    const Rml::Vector2f line = row->GetAbsoluteOffset();
    right_click(static_cast<int>(line.x) + size.x / 20, static_cast<int>(line.y) + 8);
    camera.shoot("planner-menu");
    right_click(size.x * 7 / 10, size.y / 3);
    camera.shoot("planner-menu-map");
    press(context, Rml::Input::KI_ESCAPE);
    settle();
}

struct Window {
    int width;
    int height;
    const char* suffix;  // of the pictures' names
};
constexpr std::array<Window, 2> kWindows{{{1920, 1080, ""}, {960, 600, "-small"}}};

// Null if there cannot be one.
Rml::Context* open_context(const char* name, const Window& window) {
    Rml::Context* const context = Rml::CreateContext(name, {window.width, window.height});
    if (context != nullptr) {
        context->SetDensityIndependentPixelRatio(viper::ui::scale_for(window.width, window.height));
    }
    return context;
}

// The main menu with a route loaded; in a context of its own, as each takes one menu.
bool shoot_route_in_menu(const Window& window, viper::tests::SoftRender& render,
                         const std::filesystem::path& data, const std::filesystem::path& theatre,
                         const std::filesystem::path& out, const viper::mission::Route& route) {
    Rml::Context* const context = open_context("route", window);
    if (context == nullptr) {
        return false;
    }
    viper::fight::Start common;
    common.route = route;
    std::vector<viper::app::ScheduledFlight> schedule;
    for (viper::app::Departure& d : viper::app::departures(common, {}, nullptr)) {
        schedule.push_back(std::move(d.line));
    }
    Camera camera{*context, render, out, window.suffix};
    viper::app::Menu menu{*context, data, schedule, theatre};
    menu.show_main();
    camera.shoot("main_menu-route");
    return camera.ok();
}

bool shoot_all(const Window& window, const std::filesystem::path& data,
               const std::filesystem::path& theatre, const std::filesystem::path& out,
               const std::vector<std::filesystem::path>& documents) {
    // Both outlive RmlUi.
    Complaints complaints;
    viper::tests::SoftRender render{window.width, window.height};
    Rml::SetSystemInterface(&complaints);
    Rml::SetRenderInterface(&render);
    if (!Rml::Initialise()) {
        return false;
    }
    viper::ui::load_fonts(data);
    bool ok = false;
    Rml::Context* const context = open_context("shot", window);
    if (context != nullptr) {
        Camera camera{*context, render, out, window.suffix};
        std::string error;
        const auto plan = viper::mission::load_plan(data / "routes" / "ranges.route", error);
        if (plan) {
            shoot_menus(*context, camera, data, theatre, plan->route);
        } else {
            camera.fail(error);
        }
        for (const std::filesystem::path& d : documents) {
            Rml::ElementDocument* const document = context->LoadDocument(d.string());
            if (document == nullptr) {
                camera.fail("cannot load " + d.string());
                continue;
            }
            document->Show();
            camera.shoot(d.stem().string());
            document->Close();
        }
        for (const std::filesystem::directory_entry& f :
             std::filesystem::directory_iterator(data / "ui")) {
            const std::string name = f.path().filename().string();
            if (f.path().extension() == ".rml" && !camera.has_shown(name)) {
                camera.fail("no picture of " + name);
            }
        }
        ok = camera.ok() && plan &&
             shoot_route_in_menu(window, render, data, theatre, out, plan->route);
    }
    Rml::Shutdown();
    return ok && complaints.count() == 0;
}

int run(const std::filesystem::path& data, const std::filesystem::path& theatre,
        const std::filesystem::path& out, const std::vector<std::filesystem::path>& documents) {
    std::filesystem::create_directories(out);
    bool ok = true;
    for (const Window& window : kWindows) {
        ok = shoot_all(window, data, theatre, out, documents) && ok;
    }
    return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 4) {
        std::fprintf(stderr, "usage: %s DATA_DIR THEATRE_DIR OUT_DIR [DOCUMENT.rml...]\n", argv[0]);
        return 2;
    }
    try {
        return run(argv[1], argv[2], argv[3], {argv + 4, argv + argc});
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 2;
    }
}
