// The menus as they are used: keys and the mouse go in, choices come out. The
// screens are the game's own (data/ui).
#include "menu.hpp"
#include "test_harness.hpp"

#include <viper/ui/ui.hpp>

#include <RmlUi/Core.h>
#include <filesystem>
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

struct Rig {
    RmlUi ui;
    Menu menu{*ui.context,
              VIPER_DATA_DIR,
              {{"18:30", "VIPER 11", "LOCAL", "RUNWAY 03L", "CLEAN"},
               {"18:30", "VIPER 21", "NORTH RANGES", "AIR, 20,000 FT", "CLEAN"},
               {"18:30", "VIPER 31", "INTERCEPT, 1 V 1", "AIR, 20,000 FT", "2 KESTREL"}}};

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

    // The middle of the n-th <tag> on the visible screen.
    [[nodiscard]] Rml::Vector2f middle_of(const char* tag, std::size_t n) const {
        for (int i = 0; i < ui.context->GetNumDocuments(); ++i) {
            Rml::ElementDocument* const document = ui.context->GetDocument(i);
            Rml::ElementList found;
            document->GetElementsByTagName(found, tag);
            if (document->IsVisible() && n < found.size()) {
                return found[n]->GetAbsoluteOffset(Rml::BoxArea::Border) +
                       found[n]->GetBox().GetSize(Rml::BoxArea::Border) * 0.5F;
            }
        }
        CHECK(false);
        return {};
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

VIPER_TEST("menu: the keys beside the schedule keep the flight that is selected") {
    Rig rig;
    rig.menu.show_main();
    CHECK(rig.press({kDown, kRight, kEnter}) == Choice::Fly);
    CHECK(rig.press({kDown, kEnter}) == Choice::Controls);
    CHECK(rig.press({kRight, kEnter}) == Choice::Exit);
    CHECK(rig.menu.selected() == 1);
    CHECK(rig.press({kLeft, kLeft, kUp}) == Choice::None);
    // Shown again, the same flight is selected and has the keys.
    rig.menu.close();
    rig.menu.show_main("no reason");
    const std::size_t before = rig.menu.selected();
    CHECK(rig.press({kEnter}) == Choice::Fly);
    CHECK(rig.menu.selected() == before);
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
    rig.click(rig.middle_of("plate", 0));
    CHECK(rig.menu.take_choice() == Choice::Fly);
    rig.click(rig.middle_of("key", 1));
    CHECK(rig.menu.take_choice() == Choice::Exit);
}

VIPER_TEST("menu: a click counts where the mouse went before the menu opened") {
    Rig rig;
    rig.menu.show_main();
    const Rml::Vector2f exit = rig.middle_of("key", 1);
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
    CHECK(rig.press({kDown, kEnter}) == Choice::Controls);
    CHECK(rig.press({kDown, kEnter}) == Choice::Again);
    CHECK(rig.press({kDown, kEnter}) == Choice::End);
    rig.menu.close();
    rig.menu.show_pause("18:43", "13:00");
    CHECK(rig.press({kEnter}) == Choice::Resume);
}

VIPER_TEST("menu: under the cover there is nothing to choose") {
    Rig rig;
    rig.menu.show_cover();
    CHECK(rig.visible());
    CHECK(rig.press({kEnter, kEsc, kDown, kEnter}) == Choice::None);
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
