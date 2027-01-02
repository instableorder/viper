// Input devices as the mapper sees them (M6): identity and current state,
// independent of SDL so that the mapping is testable without hardware.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace viper::input {

// Identity of a game controller. Bindings find a device again by vendor and
// product id plus serial number, or, for devices without a serial, by their
// position among identical devices ordered by system path, so they survive
// a change of USB order or of the joystick numbering.
struct DeviceInfo {
    std::string name;
    std::uint16_t vendor = 0;
    std::uint16_t product = 0;
    std::string serial;  // empty if the device reports none
    std::string path;    // /dev/input/eventN, a HID path on Windows; may change between runs
    int axes = 0;
    int buttons = 0;
    int hats = 0;
};

// Hat directions as a bit mask (SDL's values).
namespace hat {
inline constexpr std::uint8_t kUp = 0x01;
inline constexpr std::uint8_t kRight = 0x02;
inline constexpr std::uint8_t kDown = 0x04;
inline constexpr std::uint8_t kLeft = 0x08;
}  // namespace hat

struct DeviceState {
    std::vector<double> axes;           // -1 .. +1
    std::vector<std::uint8_t> buttons;  // 0 or 1
    std::vector<std::uint8_t> hats;     // hat:: bit mask
};

// Normalise a raw 16-bit axis value to -1 .. +1 (both ends reached exactly).
[[nodiscard]] constexpr double normalise_axis(std::int16_t raw) noexcept {
    return (static_cast<double>(raw) + 32768.0) / 65535.0 * 2.0 - 1.0;
}

// Keyboard by scancode (SDL scancodes, which follow the USB HID usage table).
inline constexpr int kScancodeCount = 512;
struct KeyboardState {
    std::array<std::uint8_t, kScancodeCount> down{};
};

// Between the window, which hears of keys once a frame, and the sim, which reads them every tick:
// a key pressed and released within one frame is still down the next time it is read.
class Keyboard {
public:
    void press(std::size_t scancode) noexcept {
        state_.down[scancode] = 1;
        unread_[scancode] = 1;
        released_[scancode] = 0;
    }
    void release(std::size_t scancode) noexcept {
        if (unread_[scancode] != 0) {
            released_[scancode] = 1;
        } else {
            state_.down[scancode] = 0;
        }
    }
    [[nodiscard]] KeyboardState read() noexcept {
        const KeyboardState now = state_;
        for (std::size_t i = 0; i < released_.size(); ++i) {
            if (released_[i] != 0) {
                state_.down[i] = 0;
            }
        }
        unread_ = {};
        released_ = {};
        return now;
    }

private:
    KeyboardState state_;
    std::array<std::uint8_t, kScancodeCount> unread_{};    // pressed since the last read
    std::array<std::uint8_t, kScancodeCount> released_{};  // and released again
};

}  // namespace viper::input
