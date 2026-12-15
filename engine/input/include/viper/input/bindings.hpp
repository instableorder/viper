// Bindings (M6): which device input drives which control, in a plain text
// file the pilot can edit by hand or from the binding screen.
//
//   # Viper bindings, format 1
//   device stick vid=4098 pid=48879 serial="ABC123" name="WINWING ORION STICK"
//   axis    pitch    stick axis=1 deadzone=0.02 curve=0.3
//   axis    throttle throttle axis=2 invert map=0:0,0.8:0.77,1:1
//   button  gear_toggle throttle button=12
//   button  trim_nose_down stick hat=0:up
//   button  gear_toggle keyboard key=G
//   keyaxis pitch keyboard minus=Up plus=Down rate=2 return=4
//   keyaxis throttle keyboard minus=PageDown plus=PageUp rate=0.4 hold
//
// `device` names a device: vendor and product id (decimal or 0x hex), and
// either the serial number or, without one, `instance=N` among identical
// devices. `name` is informational unless vid and pid are both 0. The alias
// `keyboard` is built in. Values with spaces are quoted with "".
//
// `axis` shaping, applied in this order to the raw -1..1 value:
//   invert            flip the direction
//   (unipolar controls map -1..1 to 0..1 here)
//   deadzone=D        around the centre (bipolar) or at the low end (unipolar)
//   saturation=S      raw value (after the deadzone) that gives full output
//   curve=C           0 linear .. 1 cubic: y = (1-C) x + C x^3
//   map=x:y,...       piecewise-linear table on the 0..1 magnitude, e.g. to put
//                     a throttle's afterburner detent at military power
//
// `keyaxis` drives an axis from two keys: it moves at `rate` per second while
// a key is held and returns to the centre at `return` per second when none
// is, or stays where it is with `hold`.
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace viper::input {

inline constexpr std::string_view kKeyboardAlias = "keyboard";

struct DeviceRef {
    std::string alias;
    std::uint16_t vendor = 0;
    std::uint16_t product = 0;
    std::string serial;
    int instance = 0;
    std::string name;

    friend bool operator==(const DeviceRef&, const DeviceRef&) = default;
};

struct AxisShape {
    bool invert = false;
    double deadzone = 0.0;
    double saturation = 1.0;
    double curve = 0.0;
    std::vector<std::pair<double, double>> map;  // sorted by x, both 0..1

    friend bool operator==(const AxisShape&, const AxisShape&) = default;
};

enum class SourceKind : std::uint8_t { Button, Hat, Key };

struct ButtonSource {
    std::string device;
    SourceKind kind = SourceKind::Button;
    int index = 0;             // button or hat number
    std::uint8_t hat_dir = 0;  // hat:: bit for SourceKind::Hat
    std::string key;           // key name for SourceKind::Key (SDL scancode name)

    friend bool operator==(const ButtonSource&, const ButtonSource&) = default;
};

struct AxisBinding {
    std::string control;
    std::string device;
    int axis = 0;
    AxisShape shape;

    friend bool operator==(const AxisBinding&, const AxisBinding&) = default;
};

struct KeyAxisBinding {
    std::string control;
    std::string minus;  // key names
    std::string plus;
    double rate = 2.0;         // per second while held
    double return_rate = 4.0;  // per second towards 0 when no key is held
    bool hold = false;         // stay put instead of returning

    friend bool operator==(const KeyAxisBinding&, const KeyAxisBinding&) = default;
};

struct ButtonBinding {
    std::string action;
    ButtonSource source;

    friend bool operator==(const ButtonBinding&, const ButtonBinding&) = default;
};

struct Bindings {
    std::vector<DeviceRef> devices;
    std::vector<AxisBinding> axes;
    std::vector<KeyAxisBinding> key_axes;
    std::vector<ButtonBinding> buttons;

    [[nodiscard]] const DeviceRef* device(std::string_view alias) const;
    // Remove every binding of a control or action (before assigning a new one).
    void unbind_axis(std::string_view control, bool keep_keyboard);
    void unbind_action(std::string_view action, bool keep_keyboard);
    // Add a device reference (or return the alias of an equal one) and return its alias.
    std::string add_device(DeviceRef ref);

    friend bool operator==(const Bindings&, const Bindings&) = default;
};

struct ParseError {
    int line = 0;
    std::string message;
};

// Parse a bindings file. Lines with errors are skipped and reported; the
// rest still load. Returns true if there were no errors.
bool parse_bindings(std::string_view text, Bindings& out, std::vector<ParseError>& errors);

// Write bindings in the file format (parse_bindings(format_bindings(b)) == b).
[[nodiscard]] std::string format_bindings(const Bindings& b);

// The value of one shaped axis, in -1..1 (bipolar) or 0..1 (unipolar).
[[nodiscard]] double shape_axis(double raw, const AxisShape& shape, bool unipolar) noexcept;

}  // namespace viper::input
