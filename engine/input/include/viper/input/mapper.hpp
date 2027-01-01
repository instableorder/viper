// From device state to control values and sim commands (M6, DR-02).
//
// Mapper: once per sim tick, reads the attached devices and the keyboard
// through the bindings and produces a value for every axis control and a
// held flag (plus press/release edges) for every action.
//
// Several sources may drive one axis (a stick and two keys, say); the one
// that moved last wins, so the keyboard can take over from a HOTAS and back.
// When the device behind an axis goes away, the axis returns to neutral or
// holds its value (AxisDef::on_loss) until the device is back; a returning
// device takes over at once, so re-plugging restores its bindings without
// a restart.
//
// CommandEmitter: turns those values into sim commands for one tick, only
// when something changed. Axis values are quantised to 1/4096 (about the
// noise floor of a 12-bit hall sensor; the 16-bit devices report finer
// steps that are mostly noise), which keeps recordings small; actions send
// 1 on press and 0 on release. Local actions (app functions) are never
// sent. Recording the commands (DR-08) is what makes a replay independent
// of the devices.
#pragma once

#include <viper/input/bindings.hpp>
#include <viper/input/controls.hpp>
#include <viper/input/device.hpp>
#include <viper/sim/command.hpp>

#include <cstdint>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace viper::input {

struct ConnectedDevice {
    const DeviceInfo* info = nullptr;
    const DeviceState* state = nullptr;
};

struct ActionEdge {
    std::size_t action = 0;
    bool pressed = false;
};

struct ControlFrame {
    std::vector<double> axes;        // one per ControlSet axis
    std::vector<std::uint8_t> held;  // one per ControlSet action
    std::vector<ActionEdge> edges;   // since the previous update
};

class Mapper {
public:
    // Key name to scancode, or -1 if unknown (the SDL backend provides it).
    using KeyLookup = std::function<int(std::string_view)>;

    explicit Mapper(const ControlSet& controls);

    // Install bindings. Returns warnings (unknown controls, actions or keys;
    // those bindings are ignored). Call attach() afterwards.
    std::vector<std::string> set_bindings(const Bindings& bindings, const KeyLookup& keys);
    [[nodiscard]] const Bindings& bindings() const noexcept { return bindings_; }
    [[nodiscard]] const ControlSet& controls() const noexcept { return controls_; }

    // Find the bound devices among the connected ones. Call after every
    // hot-plug event and after set_bindings(). The pointers must stay valid
    // until the next attach().
    void attach(std::span<const ConnectedDevice> devices);
    // The connected device a binding alias resolved to, if any.
    [[nodiscard]] const ConnectedDevice* attached(std::string_view alias) const;

    // Advance one sim tick of dt seconds.
    void update(double dt, const KeyboardState& keyboard, ControlFrame& out);

    // Move the axes that no device drives to these positions, one per control:
    // the keyboard goes on from there.
    void place_axes(std::span<const double> positions);

    // Which source drives an axis now: an alias, "keyboard", or "" for none.
    [[nodiscard]] std::string_view axis_source(std::size_t axis) const;

    // Find the connected device a DeviceRef names (also used by the binding
    // screen to tell whether a reference matches a device).
    [[nodiscard]] static std::optional<std::size_t> match(const DeviceRef& ref,
                                                          std::span<const ConnectedDevice> devices);

private:
    struct AxisSource {
        std::size_t control = 0;
        std::size_t binding = 0;  // index into bindings_.axes
        std::size_t alias = 0;    // index into aliases_
        std::optional<double> last;
    };
    struct KeySource {
        std::size_t control = 0;
        int minus = -1;
        int plus = -1;
        double rate = 0.0;
        double return_rate = 0.0;
        bool hold = false;
        double value = 0.0;
    };
    struct ButtonSrc {
        std::size_t action = 0;
        SourceKind kind = SourceKind::Button;
        std::size_t alias = 0;
        int index = 0;
        std::uint8_t hat_dir = 0;
        int scancode = -1;
    };
    // Active source of an axis: kNone, an index into axis_sources_, or
    // kKeyBase + an index into key_sources_.
    static constexpr std::size_t kNone = static_cast<std::size_t>(-1);
    static constexpr std::size_t kKeyBase = 1U << 20U;

    ControlSet controls_;
    Bindings bindings_;
    std::vector<std::string> aliases_;
    std::vector<ConnectedDevice> attached_;  // per alias; info == nullptr: not attached
    std::vector<AxisSource> axis_sources_;
    std::vector<KeySource> key_sources_;
    std::vector<ButtonSrc> button_sources_;
    std::vector<std::size_t> active_;  // per axis control
    std::vector<double> value_;        // per axis control
    std::vector<std::uint8_t> held_;   // per action
};

class CommandEmitter {
public:
    static constexpr double kQuantum = 1.0 / 4096.0;

    CommandEmitter(const ControlSet& controls, sim::CommandType axis_type,
                   sim::CommandType action_type);

    // Append the commands for `tick`: changed axes (target = axis index,
    // value = quantised value) and action edges (target = action index,
    // value 1 or 0; for an action with a command of its own, that at the press).
    void emit(const ControlFrame& frame, sim::Tick tick, std::vector<sim::Command>& out);
    // Send every axis again at the next emit (after loading a snapshot).
    void resend_all();
    // Append the release of every action held (when a menu takes the controls).
    void release_held(const ControlFrame& frame, sim::Tick tick,
                      std::vector<sim::Command>& out) const;

    [[nodiscard]] static double quantise(double v) noexcept;

private:
    std::vector<ActionDef> actions_;
    sim::CommandType axis_type_;
    sim::CommandType action_type_;
    std::vector<double> sent_;
    std::vector<std::uint8_t> sent_valid_;
};

}  // namespace viper::input
