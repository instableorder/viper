#include "menu_tour.hpp"

#include <viper/core/log.hpp>

#include <SDL3/SDL.h>
#include <iterator>

namespace viper::app {

namespace {

using Screen = Menu::Screen;

struct Key {
    Screen on = Screen::None;
    SDL_Keycode key = SDLK_UNKNOWN;
    SDL_Keymod with = SDL_KMOD_NONE;
};

constexpr SDL_Keycode kEsc = SDLK_ESCAPE;
constexpr SDL_Keycode kEnter = SDLK_RETURN;
constexpr SDL_Keycode kUp = SDLK_UP;
constexpr SDL_Keycode kDown = SDLK_DOWN;
constexpr SDL_Keycode kLeft = SDLK_LEFT;
constexpr SDL_Keycode kRight = SDLK_RIGHT;

constexpr Key kKeys[] = {
    // Fullscreen and back, which must not start a flight. Then the one from the runway.
    {Screen::Main, kEnter, SDL_KMOD_LALT},
    {Screen::Main, kEnter, SDL_KMOD_LALT},
    {Screen::Main, kEnter},
    // Controls, back, the map, back, resume.
    {Screen::None, kEsc},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kEnter},
    {Screen::Pause, kEsc},
    {Screen::Pause, kDown},
    {Screen::Pause, kEnter},
    {Screen::Map, kEsc},
    {Screen::Pause, kEsc},
    // End the flight.
    {Screen::None, kEsc},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kEnter},
    // The one in the air. A developer's panel has the keys until the pause menu opens, and must not
    // get them back after the controls. End the flight.
    {Screen::Main, kDown},
    {Screen::Main, kEnter},
    {Screen::None, SDLK_F5},
    {Screen::None, kEsc},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kEnter},
    {Screen::Pause, kEsc},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kEnter},
    // The intercept, once more from its beginning, and its end.
    {Screen::Main, kDown},
    {Screen::Main, kEnter},
    {Screen::None, kEsc},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kEnter},
    {Screen::None, kEsc},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kEnter},
    // The planner: two steerpoints, one deleted, the map closer and back, into a field and out
    // of it. Fly the plan, end it, which leads back to the planner, and leave that.
    {Screen::Main, kLeft},
    {Screen::Main, kUp},
    {Screen::Main, kEnter},
    {Screen::Planner, SDLK_INSERT},
    {Screen::Planner, SDLK_INSERT},
    {Screen::Planner, SDLK_DELETE},
    {Screen::Planner, SDLK_KP_PLUS},
    {Screen::Planner, SDLK_KP_MINUS},
    {Screen::Planner, kEnter},
    {Screen::Planner, kEsc},
    {Screen::Planner, kRight},
    {Screen::Planner, kEnter},
    {Screen::None, kEsc},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kDown},
    {Screen::Pause, kEnter},
    {Screen::Planner, kEsc},
    // Exit.
    {Screen::Main, kLeft},
    {Screen::Main, kDown},
    {Screen::Main, kEnter},
};

void press(SDL_Window* window, const Key& k) {
    SDL_Event ev{};
    ev.key.windowID = SDL_GetWindowID(window);
    ev.key.key = k.key;
    ev.key.scancode = SDL_GetScancodeFromKey(k.key, nullptr);
    ev.key.mod = k.with;
    for (const bool down : {true, false}) {
        ev.type = down ? SDL_EVENT_KEY_DOWN : SDL_EVENT_KEY_UP;
        ev.key.down = down;
        (void)SDL_PushEvent(&ev);
    }
}

}  // namespace

bool MenuTour::finished() const noexcept {
    return next_ == std::size(kKeys);
}

void MenuTour::step(SDL_Window* window, Screen screen, double now_s, std::uint64_t frame) {
    const auto begin_waiting = [&] {
        screen_ = screen;
        since_s_ = now_s;
        since_frame_ = frame;
    };
    if (screen != screen_) {
        begin_waiting();
    }
    // A flight goes on for long enough to have something to replay. Three frames, because Dear
    // ImGui lets go of the keys a frame after its window has closed.
    const double wait_s = screen == Screen::None ? 1.5 : 0.3;
    const bool ready = now_s - since_s_ >= wait_s && frame - since_frame_ >= 3;
    if (!finished() && ready && screen == kKeys[next_].on) {
        VIPER_LOG_INFO("selftest", "key {}: {}", next_, SDL_GetKeyName(kKeys[next_].key));
        press(window, kKeys[next_]);
        ++next_;
        begin_waiting();
    }
    constexpr double kLongestWait = 60.0;  // s
    stuck_ = now_s - since_s_ >= kLongestWait;
}

}  // namespace viper::app
