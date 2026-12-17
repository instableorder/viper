// The product UI (Plan F): menus, settings and later briefing screens as
// RmlUi documents (RML markup + RCSS style sheets, close to HTML and CSS),
// laid out by RmlUi and drawn by the renderer (Renderer::ui_render_interface).
// Dear ImGui stays for the developer tools (console, overlay, tuning).
//
// One Ui per process (RmlUi has global state). It owns RmlUi's lifetime:
// create it after the renderer and destroy it before, since shutting RmlUi
// down releases its textures and geometry through the render interface.
//
// Each frame: handle_event() for every SDL event, then update() and
// render() between the renderer's begin_frame() and end_frame().
#pragma once

#include <filesystem>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <string_view>

struct SDL_Window;
union SDL_Event;

namespace Rml {
class Context;
class ElementDocument;
class RenderInterface;
}  // namespace Rml

namespace viper::ui {

class Ui {
public:
    // `fonts`: font files (TTF, OTF) to load; the first is also the fallback
    // for glyphs the others lack.
    Ui(SDL_Window* window, Rml::RenderInterface& render,
       std::span<const std::filesystem::path> fonts);
    Ui(const Ui&) = delete;
    Ui& operator=(const Ui&) = delete;
    Ui(Ui&&) = delete;
    Ui& operator=(Ui&&) = delete;
    ~Ui();

    [[nodiscard]] bool ok() const noexcept { return context_ != nullptr; }

    // Load a document and show it. Clicks on its elements call on_click
    // with the element's id. Null on failure (logged).
    Rml::ElementDocument* show(const std::filesystem::path& rml);
    void hide(Rml::ElementDocument* doc);
    // Called with the id of any clicked element that has one.
    void on_click(std::function<void(std::string_view id)> handler) {
        on_click_ = std::move(handler);
    }
    // True while a document is shown: input goes to the UI first.
    [[nodiscard]] bool visible() const;

    // Feed an SDL event. True if the UI used it (do not pass it on).
    bool handle_event(SDL_Event& event);
    // Lay out for the window's size in pixels; `scale` = density-independent
    // pixels to pixels (1 at 1080 lines is a good start).
    void update(int width, int height, float scale);
    // Hand this frame's geometry to the render interface.
    void render();

    [[nodiscard]] Rml::Context* context() const noexcept { return context_; }

private:
    class System;
    class Clicks;
    SDL_Window* window_ = nullptr;
    std::unique_ptr<System> system_;
    std::unique_ptr<Clicks> clicks_;
    Rml::Context* context_ = nullptr;
    std::function<void(std::string_view)> on_click_;
};

}  // namespace viper::ui
