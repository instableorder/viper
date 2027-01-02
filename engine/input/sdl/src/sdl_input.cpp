#include <viper/core/log.hpp>
#include <viper/input/sdl_input.hpp>

#include <SDL3/SDL.h>
#include <algorithm>
#include <string>

namespace viper::input {

namespace {

SDL_Joystick* js(void* p) {
    return static_cast<SDL_Joystick*>(p);
}

std::string or_empty(const char* s) {
    return s != nullptr ? std::string{s} : std::string{};
}

}  // namespace

SdlInput::SdlInput() {
    // Keep reading the HOTAS while another window has focus.
    SDL_SetHint(SDL_HINT_JOYSTICK_ALLOW_BACKGROUND_EVENTS, "1");
    if (!SDL_InitSubSystem(SDL_INIT_JOYSTICK)) {
        VIPER_LOG_ERROR("input", "SDL joystick init failed: {}", SDL_GetError());
        return;
    }
    ok_ = true;
    int count = 0;
    SDL_JoystickID* ids = SDL_GetJoysticks(&count);
    for (int i = 0; i < count && ids != nullptr; ++i) {
        add(ids[i]);
    }
    SDL_free(ids);
    VIPER_LOG_INFO("input", "SDL {}.{}.{} joystick input, {} device(s) at start",
                   SDL_VERSIONNUM_MAJOR(SDL_GetVersion()), SDL_VERSIONNUM_MINOR(SDL_GetVersion()),
                   SDL_VERSIONNUM_MICRO(SDL_GetVersion()), devices_.size());
}

SdlInput::~SdlInput() {
    for (void* h : handles_) {
        SDL_CloseJoystick(js(h));
    }
    if (ok_) {
        SDL_QuitSubSystem(SDL_INIT_JOYSTICK);
    }
}

SdlInput::Device* SdlInput::find(std::uint32_t id) {
    for (Device& d : devices_) {
        if (d.id == id) {
            return &d;
        }
    }
    return nullptr;
}

void SdlInput::add(std::uint32_t id) {
    if (find(id) != nullptr) {
        return;  // SDL also reports devices present at start as added
    }
    SDL_Joystick* j = SDL_OpenJoystick(id);
    if (j == nullptr) {
        VIPER_LOG_WARN("input", "cannot open joystick {}: {}", id, SDL_GetError());
        return;
    }
    Device d;
    d.id = id;
    d.info.name = or_empty(SDL_GetJoystickName(j));
    d.info.vendor = SDL_GetJoystickVendor(j);
    d.info.product = SDL_GetJoystickProduct(j);
    d.info.serial = or_empty(SDL_GetJoystickSerial(j));
    d.info.path = or_empty(SDL_GetJoystickPath(j));
    d.info.axes = std::max(0, SDL_GetNumJoystickAxes(j));
    d.info.buttons = std::max(0, SDL_GetNumJoystickButtons(j));
    d.info.hats = std::max(0, SDL_GetNumJoystickHats(j));
    d.state.axes.resize(static_cast<std::size_t>(d.info.axes));
    d.state.buttons.resize(static_cast<std::size_t>(d.info.buttons));
    d.state.hats.resize(static_cast<std::size_t>(d.info.hats));
    for (int i = 0; i < d.info.axes; ++i) {
        d.state.axes[static_cast<std::size_t>(i)] = normalise_axis(SDL_GetJoystickAxis(j, i));
    }
    for (int i = 0; i < d.info.buttons; ++i) {
        d.state.buttons[static_cast<std::size_t>(i)] = SDL_GetJoystickButton(j, i) ? 1 : 0;
    }
    for (int i = 0; i < d.info.hats; ++i) {
        d.state.hats[static_cast<std::size_t>(i)] = SDL_GetJoystickHat(j, i);
    }
    VIPER_LOG_INFO("input",
                   "connected: \"{}\" vid 0x{:04x} pid 0x{:04x} serial \"{}\" path \"{}\": "
                   "{} axes, {} buttons, {} hats",
                   d.info.name, d.info.vendor, d.info.product, d.info.serial, d.info.path,
                   d.info.axes, d.info.buttons, d.info.hats);
    devices_.push_back(std::move(d));
    handles_.push_back(j);
    ++generation_;
}

void SdlInput::remove(std::uint32_t id) {
    for (std::size_t i = 0; i < devices_.size(); ++i) {
        if (devices_[i].id == id) {
            VIPER_LOG_INFO("input", "disconnected: \"{}\"", devices_[i].info.name);
            SDL_CloseJoystick(js(handles_[i]));
            devices_.erase(devices_.begin() + static_cast<std::ptrdiff_t>(i));
            handles_.erase(handles_.begin() + static_cast<std::ptrdiff_t>(i));
            ++generation_;
            return;
        }
    }
}

void SdlInput::note_event(std::uint64_t ns) noexcept {
    if (oldest_event_ns_ == 0 || ns < oldest_event_ns_) {
        oldest_event_ns_ = ns;
    }
}

std::uint64_t SdlInput::take_oldest_event_ns() noexcept {
    const std::uint64_t t = oldest_event_ns_;
    oldest_event_ns_ = 0;
    return t;
}

void SdlInput::handle_event(const SDL_Event& ev, bool keyboard_to_ui) {
    switch (ev.type) {
        case SDL_EVENT_JOYSTICK_ADDED: add(ev.jdevice.which); break;
        case SDL_EVENT_JOYSTICK_REMOVED: remove(ev.jdevice.which); break;
        case SDL_EVENT_JOYSTICK_AXIS_MOTION:
            if (Device* d = find(ev.jaxis.which);
                d != nullptr && ev.jaxis.axis < d->state.axes.size()) {
                d->state.axes[ev.jaxis.axis] = normalise_axis(ev.jaxis.value);
                note_event(ev.jaxis.timestamp);
            }
            break;
        case SDL_EVENT_JOYSTICK_BUTTON_DOWN:
        case SDL_EVENT_JOYSTICK_BUTTON_UP:
            if (Device* d = find(ev.jbutton.which);
                d != nullptr && ev.jbutton.button < d->state.buttons.size()) {
                d->state.buttons[ev.jbutton.button] = ev.jbutton.down ? 1 : 0;
                note_event(ev.jbutton.timestamp);
            }
            break;
        case SDL_EVENT_JOYSTICK_HAT_MOTION:
            if (Device* d = find(ev.jhat.which);
                d != nullptr && ev.jhat.hat < d->state.hats.size()) {
                d->state.hats[ev.jhat.hat] = ev.jhat.value;
                note_event(ev.jhat.timestamp);
            }
            break;
        case SDL_EVENT_KEY_DOWN:
        case SDL_EVENT_KEY_UP: {
            const auto sc = static_cast<std::size_t>(ev.key.scancode);
            if (sc >= static_cast<std::size_t>(kScancodeCount)) {
                break;
            }
            if (!ev.key.down) {
                keyboard_.release(sc);  // releases always count
            } else if (!keyboard_to_ui && !ev.key.repeat) {
                keyboard_.press(sc);
                note_event(ev.key.timestamp);
            }
            break;
        }
        case SDL_EVENT_WINDOW_FOCUS_LOST: keyboard_ = {}; break;
        default: break;
    }
}

std::vector<ConnectedDevice> SdlInput::connected() const {
    std::vector<ConnectedDevice> out;
    out.reserve(devices_.size());
    for (const Device& d : devices_) {
        out.push_back({&d.info, &d.state});
    }
    return out;
}

int SdlInput::scancode_from_name(std::string_view name) {
    const std::string s{name};
    const SDL_Scancode sc = SDL_GetScancodeFromName(s.c_str());
    return sc == SDL_SCANCODE_UNKNOWN ? -1 : static_cast<int>(sc);
}

std::string SdlInput::scancode_name(int scancode) {
    return or_empty(SDL_GetScancodeName(static_cast<SDL_Scancode>(scancode)));
}

DeviceRef SdlInput::reference_for(const Device& d) const {
    DeviceRef r;
    r.vendor = d.info.vendor;
    r.product = d.info.product;
    r.serial = d.info.serial;
    r.name = d.info.name;
    if (r.serial.empty()) {
        // Position among identical devices by path (Mapper::match does the same).
        for (const Device& o : devices_) {
            if (&o != &d && o.info.vendor == d.info.vendor && o.info.product == d.info.product &&
                (d.info.vendor != 0 || d.info.product != 0 || o.info.name == d.info.name) &&
                o.info.path < d.info.path) {
                ++r.instance;
            }
        }
    }
    return r;
}

}  // namespace viper::input
