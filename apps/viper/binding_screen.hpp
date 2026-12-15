// The binding screen (M6): connected devices with live axis bars, buttons
// and hats, and every control with its bindings. "Assign" listens for the
// next axis moved (or button or hat pressed) on any joystick and binds it;
// axis shaping (invert, deadzone, saturation, curve) is edited in place.
// Keyboard bindings are edited in the bindings file.
#pragma once

#include <viper/input/bindings.hpp>
#include <viper/input/mapper.hpp>
#include <viper/input/sdl_input.hpp>

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace viper::app {

class BindingScreen {
public:
    BindingScreen(input::Mapper& mapper, input::SdlInput& devices, std::filesystem::path file);

    void toggle() noexcept { open_ = !open_; }
    [[nodiscard]] bool open() const noexcept { return open_; }

    // Install the bindings from the file, or the defaults if there is none.
    void load();
    // Draw (when open). `frame` is the mapper's latest output.
    void draw(const input::ControlFrame& frame);

    [[nodiscard]] const std::filesystem::path& file() const noexcept { return file_; }

private:
    enum class Listen { None, Axis, Action };

    void install(const input::Bindings& b);
    void draw_devices();
    void draw_axes(const input::ControlFrame& frame);
    void draw_actions(const input::ControlFrame& frame);
    void start_listening(Listen what, std::size_t index);
    void poll_listening();
    std::string describe(const input::ButtonSource& s) const;

    input::Mapper& mapper_;
    input::SdlInput& devices_;
    std::filesystem::path file_;
    input::Bindings bindings_;
    bool open_ = false;
    bool dirty_ = false;
    std::string status_;

    Listen listen_ = Listen::None;
    std::size_t listen_index_ = 0;
    std::uint64_t listen_generation_ = 0;
    std::vector<input::DeviceState> baseline_;  // per devices_.devices() at listen start
};

}  // namespace viper::app
