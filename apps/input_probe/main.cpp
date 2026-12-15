// viper_input_probe: list game controllers and print what they send.
//
//   viper_input_probe [--seconds S] [--step X]
//
// Prints every connected joystick (name, vendor and product id, serial,
// path, axis/button/hat counts) and the `device` line a bindings file would
// use for it, then every button, hat and axis change until S seconds have
// passed (default 60) or Ctrl+C. An axis is printed when it moved by more
// than X (default 0.05) since it was last printed. Needs no window.
#include <viper/input/bindings.hpp>
#include <viper/input/sdl_input.hpp>

#include <SDL3/SDL.h>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

namespace input = viper::input;

const char* hat_text(std::uint8_t v) {
    switch (v) {
        case SDL_HAT_CENTERED: return "centre";
        case SDL_HAT_UP: return "up";
        case SDL_HAT_RIGHT: return "right";
        case SDL_HAT_DOWN: return "down";
        case SDL_HAT_LEFT: return "left";
        case SDL_HAT_RIGHTUP: return "up+right";
        case SDL_HAT_RIGHTDOWN: return "down+right";
        case SDL_HAT_LEFTUP: return "up+left";
        case SDL_HAT_LEFTDOWN: return "down+left";
        default: return "?";
    }
}

void print_devices(const input::SdlInput& in) {
    std::printf("%zu device(s)\n", in.devices().size());
    input::Bindings b;
    for (const auto& d : in.devices()) {
        std::printf(
            "  [%u] \"%s\" vid=0x%04x pid=0x%04x serial=\"%s\" path=\"%s\": %d axes, %d buttons, "
            "%d hats\n",
            d.id, d.info.name.c_str(), d.info.vendor, d.info.product, d.info.serial.c_str(),
            d.info.path.c_str(), d.info.axes, d.info.buttons, d.info.hats);
        (void)b.add_device(in.reference_for(d));
    }
    if (!b.devices.empty()) {
        std::printf("bindings device lines:\n%s", input::format_bindings(b).c_str());
    }
    std::fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
    double seconds = 60.0;
    double step = 0.05;
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        double* target = a == "--seconds" ? &seconds : a == "--step" ? &step : nullptr;
        if (target == nullptr || i + 1 >= argc) {
            std::fprintf(stderr, "usage: viper_input_probe [--seconds S] [--step X]\n");
            return 2;
        }
        const std::string_view v = argv[++i];
        const auto [ptr, ec] = std::from_chars(v.data(), v.data() + v.size(), *target);
        if (ec != std::errc{} || ptr != v.data() + v.size()) {
            std::fprintf(stderr, "bad value %s\n", argv[i]);
            return 2;
        }
    }

    if (!SDL_Init(SDL_INIT_EVENTS)) {
        std::fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }
    {
        input::SdlInput in;
        if (!in.ok()) {
            return 1;
        }
        print_devices(in);
        std::printf("move axes, press buttons and hats (%.0f s)...\n", seconds);
        std::fflush(stdout);

        std::map<std::pair<std::uint32_t, int>, double> printed;
        const std::uint64_t end = SDL_GetTicksNS() + static_cast<std::uint64_t>(seconds * 1e9);
        std::uint64_t generation = in.generation();
        while (SDL_GetTicksNS() < end) {
            SDL_Event ev;
            if (!SDL_WaitEventTimeout(&ev, 100)) {
                continue;
            }
            if (ev.type == SDL_EVENT_QUIT) {
                break;
            }
            in.handle_event(ev, false);
            if (in.generation() != generation) {
                generation = in.generation();
                print_devices(in);
            }
            const auto name = [&](std::uint32_t id) {
                for (const auto& d : in.devices()) {
                    if (d.id == id) {
                        return d.info.name;
                    }
                }
                return std::string{"?"};
            };
            switch (ev.type) {
                case SDL_EVENT_JOYSTICK_AXIS_MOTION: {
                    const double v = input::normalise_axis(ev.jaxis.value);
                    auto [it, fresh] = printed.try_emplace({ev.jaxis.which, ev.jaxis.axis}, v);
                    if (fresh || std::abs(v - it->second) >= step) {
                        it->second = v;
                        std::printf("[%u] %s: axis %d = %+.3f\n", ev.jaxis.which,
                                    name(ev.jaxis.which).c_str(), ev.jaxis.axis, v);
                    }
                    break;
                }
                case SDL_EVENT_JOYSTICK_BUTTON_DOWN:
                case SDL_EVENT_JOYSTICK_BUTTON_UP:
                    std::printf("[%u] %s: button %d %s\n", ev.jbutton.which,
                                name(ev.jbutton.which).c_str(), ev.jbutton.button,
                                ev.jbutton.down ? "down" : "up");
                    break;
                case SDL_EVENT_JOYSTICK_HAT_MOTION:
                    std::printf("[%u] %s: hat %d %s\n", ev.jhat.which, name(ev.jhat.which).c_str(),
                                ev.jhat.hat, hat_text(ev.jhat.value));
                    break;
                default: break;
            }
            std::fflush(stdout);
        }
    }
    SDL_Quit();
    return 0;
}
