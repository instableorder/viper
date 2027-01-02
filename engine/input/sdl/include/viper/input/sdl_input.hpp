// SDL3 device layer (M6): joysticks with hot-plug, and the keyboard.
//
// SDL reads evdev on Linux and RawInput/DirectInput/XInput on Windows. Raw
// joysticks are used (not SDL's gamepad mapping), so every axis, button and
// hat of a HOTAS shows up as the device reports it, including devices with
// more than 32 buttons (the WinWing Orion 2 grips and throttle, which the
// Linux hid-winwing driver exposes beyond the kernel's usual 80-key range).
//
// Feed every SDL event to handle_event(). Joystick events are taken even
// when the window has no focus, so the jet stays controllable while another
// window is in front.
#pragma once

#include <viper/input/device.hpp>
#include <viper/input/mapper.hpp>

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

union SDL_Event;

namespace viper::input {

class SdlInput {
public:
    struct Device {
        std::uint32_t id = 0;  // SDL_JoystickID (unique per connection)
        DeviceInfo info;
        DeviceState state;
    };

    // Initialises SDL's joystick subsystem (SDL_Init may or may not have run).
    SdlInput();
    SdlInput(const SdlInput&) = delete;
    SdlInput& operator=(const SdlInput&) = delete;
    SdlInput(SdlInput&&) = delete;
    SdlInput& operator=(SdlInput&&) = delete;
    ~SdlInput();

    [[nodiscard]] bool ok() const noexcept { return ok_; }

    // keyboard_to_ui: the UI has keyboard focus, so keys do not reach the
    // bindings (key releases always do).
    void handle_event(const SDL_Event& event, bool keyboard_to_ui);

    [[nodiscard]] const std::vector<Device>& devices() const noexcept { return devices_; }
    // For Mapper::attach. Valid until the next hot-plug event.
    [[nodiscard]] std::vector<ConnectedDevice> connected() const;
    // For Mapper::update, once each time: it lets go of the keys tapped since the last call.
    [[nodiscard]] KeyboardState read_keyboard() noexcept { return keyboard_.read(); }
    // Increments on every device added or removed; re-attach when it changes.
    [[nodiscard]] std::uint64_t generation() const noexcept { return generation_; }

    // SDL timestamp (ns, SDL_GetTicksNS clock) of the oldest joystick or key
    // event since the last call, or 0 if none. For input-to-tick latency.
    [[nodiscard]] std::uint64_t take_oldest_event_ns() noexcept;

    // SDL scancode for a key name ("G", "Page Up", "Left Ctrl"), -1 if unknown.
    [[nodiscard]] static int scancode_from_name(std::string_view name);
    [[nodiscard]] static std::string scancode_name(int scancode);
    // DeviceRef for a connected device (serial when it has one, else the
    // instance among identical devices).
    [[nodiscard]] DeviceRef reference_for(const Device& d) const;

private:
    void add(std::uint32_t id);
    void remove(std::uint32_t id);
    Device* find(std::uint32_t id);
    void note_event(std::uint64_t ns) noexcept;

    bool ok_ = false;
    std::vector<Device> devices_;
    std::vector<void*> handles_;  // SDL_Joystick*, parallel to devices_
    Keyboard keyboard_;
    std::uint64_t generation_ = 0;
    std::uint64_t oldest_event_ns_ = 0;
};

}  // namespace viper::input
