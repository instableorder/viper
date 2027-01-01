// The menus as they are used in tests: keys and the mouse go in, choices come out. The screens are
// the game's own (data/ui).
#pragma once

#include "departures.hpp"
#include "menu.hpp"
#include "test_harness.hpp"

#include <viper/ui/ui.hpp>

#include <RmlUi/Core.h>
#include <cstdio>
#include <filesystem>
#include <utility>
#include <vector>

namespace viper::menutest {

using app::Menu;
using Choice = app::Menu::Choice;
using Screen = app::Menu::Screen;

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

// The game's screens give RmlUi nothing to complain about.
class NoComplaints final : public Rml::SystemInterface {
public:
    bool LogMessage(Rml::Log::Type type, const Rml::String& message) override {
        if (type == Rml::Log::LT_ERROR || type == Rml::Log::LT_ASSERT ||
            type == Rml::Log::LT_WARNING) {
            std::fprintf(stderr, "RmlUi: %s\n", message.c_str());
            CHECK(type == Rml::Log::LT_MAX);  // never
        }
        return true;
    }
};

struct RmlUi {
    NoComplaints system;
    NoPictures render;
    Rml::Context* context = nullptr;

    RmlUi() {
        Rml::SetSystemInterface(&system);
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

inline const std::filesystem::path kTheatre =
    std::filesystem::path{VIPER_DATA_DIR} / "terrain" / "nellis-test";

struct Window {
    int width;
    int height;
};
inline constexpr Window kUsual{1920, 1080};
inline constexpr Window kSmall{960, 600};  // that of CI's menu tour

struct Rig {
    RmlUi ui;
    Menu menu;

    explicit Rig(const Window& window = kUsual, const fight::Start& common = {},
                 const std::filesystem::path& plans = {})
        : menu(*ui.context, VIPER_DATA_DIR, offered(), kTheatre, common, plans) {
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
            frame();
        }
        return menu.take_choice();
    }

    void click(const Rml::Vector2f& at) {
        (void)ui.context->ProcessMouseMove(static_cast<int>(at.x), static_cast<int>(at.y), 0);
        (void)ui.context->ProcessMouseButtonDown(0, 0);
        (void)ui.context->ProcessMouseButtonUp(0, 0);
        frame();
    }

    void frame() {
        menu.update();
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

inline constexpr auto kUp = Rml::Input::KI_UP;
inline constexpr auto kDown = Rml::Input::KI_DOWN;
inline constexpr auto kLeft = Rml::Input::KI_LEFT;
inline constexpr auto kRight = Rml::Input::KI_RIGHT;
inline constexpr auto kEnter = Rml::Input::KI_RETURN;
inline constexpr auto kEsc = Rml::Input::KI_ESCAPE;

}  // namespace viper::menutest
