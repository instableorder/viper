// The product UI (Plan F): menus, settings and later briefing screens as
// RmlUi documents (RML markup + RCSS style sheets, close to HTML and CSS),
// laid out by RmlUi and drawn by the renderer (Renderer::ui_render_interface).
// The app loads its screens into context(). Dear ImGui stays for the developer
// tools (console, overlay, tuning).
//
// One Ui per process (RmlUi has global state). It owns RmlUi's lifetime:
// create it after the renderer and destroy it before, since shutting RmlUi
// down releases its textures and geometry through the render interface.
//
// Each frame: handle_event() for every mouse motion and for the SDL events
// that nothing in front has taken, then update() and render() between the
// renderer's begin_frame() and end_frame().
#pragma once

#include <filesystem>
#include <memory>

struct SDL_Window;
union SDL_Event;

namespace Rml {
class Context;
class RenderInterface;
}  // namespace Rml

namespace viper::ui {

// Load the fonts that the styles in data/ui name, after Rml::Initialise().
// `data` is the data directory. RmlUi logs what it cannot load.
void load_fonts(const std::filesystem::path& data);

// Pixels per dp in a window of this size. Screens are made for 1920 x 1080 and scale
// with whichever side has less room, but not below three quarters, where the text
// would get too small.
[[nodiscard]] float scale_for(int width, int height) noexcept;

class Ui {
public:
    Ui(SDL_Window* window, Rml::RenderInterface& render, const std::filesystem::path& data);
    Ui(const Ui&) = delete;
    Ui& operator=(const Ui&) = delete;
    Ui(Ui&&) = delete;
    Ui& operator=(Ui&&) = delete;
    ~Ui();

    [[nodiscard]] bool ok() const noexcept { return context_ != nullptr; }

    // True while a document is shown.
    [[nodiscard]] bool visible() const;

    // Feed an SDL event. While no document is shown, only the mouse's position
    // counts.
    void handle_event(SDL_Event& event);
    // Lay out for a picture of this size in pixels, with scale_for() it.
    void update(int width, int height);
    // Hand this frame's geometry to the render interface.
    void render();

    [[nodiscard]] Rml::Context* context() const noexcept { return context_; }

private:
    class System;
    SDL_Window* window_ = nullptr;
    std::unique_ptr<System> system_;
    Rml::Context* context_ = nullptr;
};

}  // namespace viper::ui
