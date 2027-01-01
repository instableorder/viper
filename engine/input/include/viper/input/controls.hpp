// Named controls (M6): what the game lets devices drive.
//
// The engine's input layer is generic: it knows devices, bindings and axis
// shaping, but not what "pitch" or "gear" means. A game module describes its
// controls in a ControlSet (axes with a value range, and actions); bindings
// refer to them by name, and the command emitter turns them into commands
// whose target is the control's index. Indices end up in recordings, so a
// ControlSet may only grow at the end. An action can name a command of its own
// instead (ActionDef::command).
#pragma once

#include <viper/sim/command.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

namespace viper::input {

enum class AxisRange : std::uint8_t {
    Bipolar,   // -1 .. +1, centre 0 (stick, pedals)
    Unipolar,  //  0 .. 1 (throttle, toe brakes)
};

// What an axis does when the device that drives it goes away.
enum class OnLoss : std::uint8_t {
    Neutral,  // return to 0 (stick and pedals centre, brakes off)
    Hold,     // keep the last value (throttle)
};

struct AxisDef {
    std::string_view name;
    AxisRange range = AxisRange::Bipolar;
    OnLoss on_loss = OnLoss::Neutral;
    std::string_view help;
};

// What a press sends, with the value 1.
struct OwnCommand {
    sim::CommandType type = 0;
    std::uint32_t target = 0;
};

struct ActionDef {
    std::string_view name;
    // Local actions are handled by the app (pause, console, binding screen)
    // and never become sim commands.
    bool local = false;
    std::string_view help;
    // In place of the command that all actions share. Letting go then sends nothing.
    std::optional<OwnCommand> command = std::nullopt;
};

struct ControlSet {
    std::vector<AxisDef> axes;
    std::vector<ActionDef> actions;

    [[nodiscard]] std::optional<std::size_t> axis_index(std::string_view name) const {
        for (std::size_t i = 0; i < axes.size(); ++i) {
            if (axes[i].name == name) {
                return i;
            }
        }
        return std::nullopt;
    }
    [[nodiscard]] std::optional<std::size_t> action_index(std::string_view name) const {
        for (std::size_t i = 0; i < actions.size(); ++i) {
            if (actions[i].name == name) {
                return i;
            }
        }
        return std::nullopt;
    }
};

}  // namespace viper::input
