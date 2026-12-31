// The menus as they are used: keys and the mouse go in, choices come out. The
// screens are the game's own (data/ui).
#include "departures.hpp"
#include "menu.hpp"
#include "test_harness.hpp"

#include <viper/ui/ui.hpp>

#include <RmlUi/Core.h>
#include <cmath>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

using viper::app::Menu;
using Choice = viper::app::Menu::Choice;
using Screen = viper::app::Menu::Screen;

namespace {

// RmlUi wants one; nobody looks at the pictures here (tests/ui does).
class NoPictures final : public Rml::RenderInterface {
public:
    Rml::CompiledGeometryHandle CompileGeometry(Rml::Span<const Rml::Vertex> /*vertices*/,
                                                Rml::Span<const int> /*indices*/) override {
        return 1;
    }
    void RenderGeometry(Rml::CompiledGeometryHandle /*geometry*/, Rml::Vector2f /*translation*/,
                        Rml::TextureHandle /*texture*/) override {}
    void ReleaseGeometry(Rml::CompiledGeometryHandle /*geometry*/) override {}
    Rml::TextureHandle LoadTexture(Rml::Vector2i& /*dimensions*/,
                                   const Rml::String& /*source*/) override {
        return 1;
    }
    Rml::TextureHandle GenerateTexture(Rml::Span<const Rml::byte> /*source*/,
                                       Rml::Vector2i /*dimensions*/) override {
        return 1;
    }
    void ReleaseTexture(Rml::TextureHandle /*texture*/) override {}
    void EnableScissorRegion(bool /*enable*/) override {}
    void SetScissorRegion(Rml::Rectanglei /*region*/) override {}
};

struct RmlUi {
    NoPictures render;
    Rml::Context* context = nullptr;

    RmlUi() {
        Rml::SetRenderInterface(&render);
        CHECK(Rml::Initialise());
        viper::ui::load_fonts(VIPER_DATA_DIR);
        context = Rml::CreateContext("test", {1920, 1080});
    }
    RmlUi(const RmlUi&) = delete;
    RmlUi& operator=(const RmlUi&) = delete;
    RmlUi(RmlUi&&) = delete;
    RmlUi& operator=(RmlUi&&) = delete;
    ~RmlUi() { Rml::Shutdown(); }
};

const std::filesystem::path kTheatre =
    std::filesystem::path{VIPER_DATA_DIR} / "terrain" / "nellis-test";

struct Window {
    int width;
    int height;
};
constexpr Window kUsual{1920, 1080};
constexpr Window kSmall{960, 600};  // that of CI's menu tour

struct Rig {
    RmlUi ui;
    Menu menu{*ui.context, VIPER_DATA_DIR, offered(), kTheatre};

    explicit Rig(const Window& window = kUsual) {
        ui.context->SetDimensions({window.width, window.height});
        ui.context->SetDensityIndependentPixelRatio(
            viper::ui::scale_for(window.width, window.height));
    }

    static std::vector<viper::app::ScheduledFlight> offered() {
        std::vector<viper::app::ScheduledFlight> schedule;
        for (viper::app::Departure& d : viper::app::departures({}, {}, nullptr)) {
            schedule.push_back(std::move(d.line));
        }
        return schedule;
    }

    // The choice after these keys, one frame each.
    Choice press(const std::vector<Rml::Input::KeyIdentifier>& keys) {
        for (const Rml::Input::KeyIdentifier k : keys) {
            (void)ui.context->ProcessKeyDown(k, 0);
            (void)ui.context->ProcessKeyUp(k, 0);
            (void)ui.context->Update();
        }
        return menu.take_choice();
    }

    void click(const Rml::Vector2f& at) {
        (void)ui.context->ProcessMouseMove(static_cast<int>(at.x), static_cast<int>(at.y), 0);
        (void)ui.context->ProcessMouseButtonDown(0, 0);
        (void)ui.context->ProcessMouseButtonUp(0, 0);
        (void)ui.context->Update();
    }

    [[nodiscard]] bool visible() const {
        for (int i = 0; i < ui.context->GetNumDocuments(); ++i) {
            if (ui.context->GetDocument(i)->IsVisible()) {
                return true;
            }
        }
        return false;
    }

    // On the visible screen, in the order they are written.
    [[nodiscard]] Rml::ElementList find(const char* selector) const {
        Rml::ElementList found;
        for (int i = 0; i < ui.context->GetNumDocuments(); ++i) {
            if (ui.context->GetDocument(i)->IsVisible()) {
                ui.context->GetDocument(i)->QuerySelectorAll(found, selector);
            }
        }
        std::erase_if(found, [](const Rml::Element* e) { return !e->IsVisible(true); });
        return found;
    }

    [[nodiscard]] Rml::String text_of(const char* selector) const {
        const Rml::ElementList found = find(selector);
        CHECK(found.size() == 1);
        return found.empty() ? "" : found.front()->GetInnerRML();
    }

    [[nodiscard]] Rml::Vector2f middle_of(const char* selector, std::size_t n) const {
        const Rml::ElementList found = find(selector);
        CHECK(n < found.size());
        return n < found.size() ? found[n]->GetAbsoluteOffset(Rml::BoxArea::Border) +
                                      found[n]->GetBox().GetSize(Rml::BoxArea::Border) * 0.5F
                                : Rml::Vector2f{};
    }
};

constexpr auto kUp = Rml::Input::KI_UP;
constexpr auto kDown = Rml::Input::KI_DOWN;
constexpr auto kLeft = Rml::Input::KI_LEFT;
constexpr auto kRight = Rml::Input::KI_RIGHT;
constexpr auto kEnter = Rml::Input::KI_RETURN;
constexpr auto kEsc = Rml::Input::KI_ESCAPE;

}  // namespace

VIPER_TEST("menu: arrows pick a flight, Enter flies it") {
    Rig rig;
    CHECK(rig.menu.ok());
    CHECK(rig.menu.screen() == Screen::None);
    rig.menu.show_main();
    CHECK(rig.menu.screen() == Screen::Main);
    CHECK(rig.menu.selected() == 0);
    CHECK(rig.press({kDown, kDown}) == Choice::None);
    CHECK(rig.menu.selected() == 2);
    CHECK(rig.press({kUp}) == Choice::None);
    CHECK(rig.menu.selected() == 1);
    CHECK(rig.press({kEnter}) == Choice::Fly);
    CHECK(rig.menu.take_choice() == Choice::None);  // once
    CHECK(rig.press({kEsc}) == Choice::None);       // nowhere to go back to
}

VIPER_TEST("menu: the arrows lead the same way in every window, and keep the flight") {
    for (const Window& window : {kUsual, kSmall}) {
        Rig rig{window};
        rig.menu.show_main();
        CHECK(rig.press({kDown, kRight, kEnter}) == Choice::Fly);
        CHECK(rig.press({kLeft, kLeft, kEnter}) == Choice::Controls);
        CHECK(rig.press({kUp, kEnter}) == Choice::Map);
        CHECK(rig.press({kDown, kDown, kEnter}) == Choice::Exit);
        CHECK(rig.press({kRight, kEnter}) == Choice::Fly);
        CHECK(rig.menu.selected() == 1);
        // Shown again, the same flight is selected and has the keys.
        rig.menu.close();
        rig.menu.show_main("no reason");
        CHECK(rig.press({kEnter}) == Choice::Fly);
        CHECK(rig.menu.selected() == 1);
    }
}

VIPER_TEST("menu: the window shows the flight that is selected") {
    Rig rig;
    rig.menu.show_main();
    (void)rig.press({kDown});
    CHECK(rig.text_of("h1") == "Viper 21");
    CHECK(rig.find("mark.start").size() == 1);
    CHECK(rig.find("mark.bandit").empty());
    (void)rig.press({kDown});
    CHECK(rig.text_of("h1") == "Viper 31");
    CHECK(rig.text_of("mark.bandit span") == "000\u00b0 / 25 NM");
    CHECK(rig.find("mark.runway").size() == 1);
    // On the runway the jet stands where the airfield's own label would be.
    (void)rig.press({kUp, kUp});
    CHECK(rig.text_of("mark.start span") == "RWY 03L");
    CHECK(rig.find("mark.runway").empty());
}

VIPER_TEST("menu: a flight that could not begin says why") {
    Rig rig;
    rig.menu.show_main("no such <file>");
    (void)rig.ui.context->Update();
    CHECK(rig.text_of(".problem") == "No start: no such &lt;file&gt;");
    CHECK(rig.find(".brief").size() == 1);
}

VIPER_TEST("menu: a click selects, a second one flies") {
    Rig rig;
    rig.menu.show_main();
    const Rml::Vector2f third = rig.middle_of("row", 2);
    rig.click(third);
    CHECK(rig.menu.selected() == 2);
    CHECK(rig.menu.take_choice() == Choice::None);
    rig.click(third);
    CHECK(rig.menu.take_choice() == Choice::Fly);
    rig.click(rig.middle_of("go", 0));
    CHECK(rig.menu.take_choice() == Choice::Fly);
    rig.click(rig.middle_of("entry", 0));
    CHECK(rig.menu.take_choice() == Choice::Exit);
}

VIPER_TEST("menu: a click counts where the mouse went before the menu opened") {
    Rig rig;
    rig.menu.show_main();
    const Rml::Vector2f exit = rig.middle_of("entry", 0);
    rig.menu.close();
    (void)rig.ui.context->ProcessMouseMove(static_cast<int>(exit.x), static_cast<int>(exit.y), 0);
    rig.menu.show_main();
    (void)rig.ui.context->Update();
    (void)rig.ui.context->ProcessMouseButtonDown(0, 0);
    (void)rig.ui.context->ProcessMouseButtonUp(0, 0);
    CHECK(rig.menu.take_choice() == Choice::Exit);
}

VIPER_TEST("menu: the pause menu begins at Resume, and Esc is Resume") {
    Rig rig;
    rig.menu.show_pause("18:42", "12:27");
    CHECK(rig.press({kEnter}) == Choice::Resume);
    CHECK(rig.press({kEsc}) == Choice::Resume);
    CHECK(rig.press({kDown, kEnter}) == Choice::Map);
    CHECK(rig.press({kDown, kEnter}) == Choice::Controls);
    CHECK(rig.press({kDown, kEnter}) == Choice::Again);
    CHECK(rig.press({kDown, kEnter}) == Choice::End);
    rig.menu.close();
    rig.menu.show_pause("18:43", "13:00");
    CHECK(rig.press({kEnter}) == Choice::Resume);
}

VIPER_TEST("menu: under the cover there is nothing to choose") {
    Rig rig;
    const viper::app::ScheduledFlight flight = Rig::offered()[2];
    rig.menu.show_cover(&flight);
    CHECK(rig.visible());
    CHECK(rig.press({kEnter, kEsc, kDown, kEnter}) == Choice::None);
}

VIPER_TEST("menu: the cover names the flight if it is one of the menu's") {
    Rig rig;
    const viper::app::ScheduledFlight flight = Rig::offered()[2];
    rig.menu.show_cover(&flight);
    (void)rig.ui.context->Update();
    CHECK(rig.text_of("h1") == "Viper 31");
    rig.menu.show_cover(nullptr);
    (void)rig.ui.context->Update();
    CHECK(rig.find("h1").empty());
}

VIPER_TEST("menu: out of sight, a menu stays open") {
    Rig rig;
    rig.menu.show_pause("18:42", "12:27");
    rig.menu.set_hidden(true);
    CHECK(!rig.visible());
    CHECK(rig.menu.screen() == Screen::Pause);
    rig.menu.set_hidden(false);
    CHECK(rig.visible());
    CHECK(rig.press({kEsc}) == Choice::Resume);
    rig.menu.close();
    CHECK(!rig.visible());
}

VIPER_TEST("menu: read again, the screens work as before") {
    Rig rig;
    rig.menu.show_main();
    CHECK(rig.press({kDown}) == Choice::None);
    rig.menu.reload();
    CHECK(rig.menu.ok());
    CHECK(rig.menu.screen() == Screen::Main);
    CHECK(rig.menu.selected() == 1);
    CHECK(rig.press({kDown, kEnter}) == Choice::Fly);
    CHECK(rig.menu.selected() == 2);
}

VIPER_TEST("menu: the map goes back to the screen it was opened from") {
    Rig rig;
    rig.menu.show_main();
    CHECK(rig.press({kLeft, kUp, kEnter}) == Choice::Map);
    rig.menu.show_map({});
    CHECK(rig.menu.screen() == Screen::Map);
    CHECK(rig.press({kEsc}) == Choice::Back);
    rig.menu.leave_map();
    CHECK(rig.menu.screen() == Screen::Main);

    rig.menu.show_pause("18:42", "12:27");
    rig.menu.show_map({});
    rig.menu.show_map({});  // is open already
    rig.click(rig.middle_of("key", 0));
    CHECK(rig.menu.take_choice() == Choice::Back);
    rig.menu.leave_map();
    CHECK(rig.menu.screen() == Screen::Pause);
}

VIPER_TEST("menu: the map is moved with the mouse and with keys") {
    Rig rig;
    rig.menu.show_main();
    rig.menu.show_map({});
    Rml::Context& context = *rig.ui.context;
    (void)context.Update();
    (void)context.Update();
    CHECK(!rig.menu.under_mouse());
    const auto at_mouse = [&] {
        (void)context.Update();
        const auto at = rig.menu.under_mouse();
        CHECK(at.has_value());
        return at.value_or(viper::map::Position{});
    };
    const auto same = [](viper::map::Position a, viper::map::Position b) {
        return std::hypot(a.lat_deg - b.lat_deg, a.lon_deg - b.lon_deg) < 1e-7;
    };
    (void)context.ProcessMouseMove(960, 540, 0);
    const viper::map::Position middle = at_mouse();
    CHECK(std::abs(middle.lon_deg + 115.035) < 1e-3);

    // The wheel keeps the place under the mouse, and dragging takes it along.
    (void)context.ProcessMouseMove(1000, 500, 0);
    const viper::map::Position place = at_mouse();
    (void)context.ProcessMouseWheel(-2.0F, 0);
    CHECK(same(at_mouse(), place));
    (void)context.ProcessMouseButtonDown(0, 0);
    (void)context.ProcessMouseMove(1100, 450, 0);
    (void)context.ProcessMouseMove(1150, 420, 0);
    (void)context.ProcessMouseButtonUp(0, 0);
    CHECK(same(at_mouse(), place));

    // To the east and back; the map keeps these keys to itself.
    CHECK(rig.press({kRight}) == Choice::None);
    CHECK(at_mouse().lon_deg > place.lon_deg);
    CHECK(rig.press({kLeft}) == Choice::None);
    CHECK(same(at_mouse(), place));
    const viper::map::Position before = at_mouse();
    CHECK(rig.press({Rml::Input::KI_ADD, Rml::Input::KI_SUBTRACT}) == Choice::None);
    CHECK(same(at_mouse(), before));
}
