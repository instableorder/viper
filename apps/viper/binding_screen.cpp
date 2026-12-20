#include "binding_screen.hpp"

#include <viper/core/log.hpp>
#include <viper/flight/flight.hpp>

#include <cmath>
#include <format>
#include <fstream>
#include <imgui.h>
#include <sstream>

namespace viper::app {

namespace {

// An axis counts as "moved" for assignment when it travels this far from
// where it was when listening started; a smaller move would pick up noise
// or a bumped neighbour axis.
constexpr double kAssignTravel = 0.5;

void bar(double v, bool unipolar, const char* text = nullptr) {
    const float f = static_cast<float>(unipolar ? v : 0.5 * (v + 1.0));
    const std::string label = text != nullptr ? std::string{text} : std::format("{:+.3f}", v);
    ImGui::ProgressBar(f, ImVec2{180.0F, 0.0F}, label.c_str());
}

std::string hat_dir(std::uint8_t d) {
    std::string s;
    if ((d & input::hat::kUp) != 0) {
        s += "up ";
    }
    if ((d & input::hat::kDown) != 0) {
        s += "down ";
    }
    if ((d & input::hat::kLeft) != 0) {
        s += "left ";
    }
    if ((d & input::hat::kRight) != 0) {
        s += "right ";
    }
    return s.empty() ? std::string{"centre"} : s;
}

}  // namespace

BindingScreen::BindingScreen(input::Mapper& mapper, input::SdlInput& devices,
                             std::filesystem::path file)
    : mapper_(mapper), devices_(devices), file_(std::move(file)) {}

void BindingScreen::install(const input::Bindings& b) {
    bindings_ = b;
    for (const std::string& w :
         mapper_.set_bindings(bindings_, &input::SdlInput::scancode_from_name)) {
        VIPER_LOG_WARN("input", "bindings: {}", w);
    }
    const auto connected = devices_.connected();
    mapper_.attach(connected);
}

void BindingScreen::load() {
    std::string text;
    std::string source;
    bool from_file = false;
    if (std::ifstream in{file_, std::ios::binary}; in) {
        from_file = true;
        std::ostringstream ss;
        ss << in.rdbuf();
        text = ss.str();
        source = file_.string();
    } else {
        text = std::string{flight::default_bindings_text()};
        source = "built-in defaults (no " + file_.string() + " yet)";
    }
    input::Bindings b;
    std::vector<input::ParseError> errors;
    (void)input::parse_bindings(text, b, errors);
    for (const input::ParseError& e : errors) {
        VIPER_LOG_WARN("input", "{}:{}: {}", source, e.line, e.message);
    }
    // A file from before the stores has no release keys: add the defaults
    // (not saved until the pilot saves; the screen shows them as changed).
    const std::size_t added = from_file ? flight::add_missing_default_bindings(b) : 0;
    install(b);
    dirty_ = added > 0;
    if (added > 0) {
        VIPER_LOG_INFO("input", "{}: added {} default bindings for master arm, station and release",
                       source, added);
    }
    VIPER_LOG_INFO("input", "bindings from {}: {} devices, {} axes, {} key axes, {} buttons",
                   source, b.devices.size(), b.axes.size(), b.key_axes.size(), b.buttons.size());
}

void BindingScreen::start_listening(Listen what, std::size_t index) {
    listen_ = what;
    listen_index_ = index;
    listen_generation_ = devices_.generation();
    baseline_.clear();
    for (const auto& d : devices_.devices()) {
        baseline_.push_back(d.state);
    }
}

void BindingScreen::poll_listening() {
    if (listen_ == Listen::None) {
        return;
    }
    if (devices_.generation() != listen_generation_) {
        start_listening(listen_, listen_index_);  // a device came or went: new baseline
        return;
    }
    const input::ControlSet& cs = mapper_.controls();
    const auto& devs = devices_.devices();
    for (std::size_t di = 0; di < devs.size() && di < baseline_.size(); ++di) {
        const auto& d = devs[di];
        const input::DeviceState& base = baseline_[di];
        if (listen_ == Listen::Axis) {
            for (std::size_t a = 0; a < d.state.axes.size() && a < base.axes.size(); ++a) {
                if (std::abs(d.state.axes[a] - base.axes[a]) < kAssignTravel) {
                    continue;
                }
                const std::string control{cs.axes[listen_index_].name};
                const std::string alias = bindings_.add_device(devices_.reference_for(d));
                bindings_.unbind_axis(control, true);
                input::AxisBinding ab;
                ab.control = control;
                ab.device = alias;
                ab.axis = static_cast<int>(a);
                // Pushing the stick forward gives a negative raw value on
                // almost every stick, which is what "pitch" wants; a throttle
                // usually reads -1 at full forward, so start it inverted.
                ab.shape.invert = cs.axes[listen_index_].range == input::AxisRange::Unipolar &&
                                  d.state.axes[a] < base.axes[a];
                bindings_.axes.push_back(ab);
                status_ = std::format("{} -> {} axis {}", control, d.info.name, a);
                listen_ = Listen::None;
                install(bindings_);
                dirty_ = true;
                return;
            }
        } else {
            const std::string action{cs.actions[listen_index_].name};
            const auto bind = [&](input::ButtonSource src, std::string what) {
                src.device = bindings_.add_device(devices_.reference_for(d));
                bindings_.unbind_action(action, true);
                bindings_.buttons.push_back({action, src});
                status_ = std::format("{} -> {} {}", action, d.info.name, what);
                listen_ = Listen::None;
                install(bindings_);
                dirty_ = true;
            };
            for (std::size_t b = 0; b < d.state.buttons.size() && b < base.buttons.size(); ++b) {
                if (d.state.buttons[b] != 0 && base.buttons[b] == 0) {
                    input::ButtonSource src;
                    src.kind = input::SourceKind::Button;
                    src.index = static_cast<int>(b);
                    bind(src, std::format("button {}", b));
                    return;
                }
            }
            for (std::size_t h = 0; h < d.state.hats.size() && h < base.hats.size(); ++h) {
                const std::uint8_t now = d.state.hats[h];
                for (const std::uint8_t dir :
                     {input::hat::kUp, input::hat::kRight, input::hat::kDown, input::hat::kLeft}) {
                    if ((now & dir) != 0 && (base.hats[h] & dir) == 0) {
                        input::ButtonSource src;
                        src.kind = input::SourceKind::Hat;
                        src.index = static_cast<int>(h);
                        src.hat_dir = dir;
                        bind(src, std::format("hat {} {}", h, hat_dir(dir)));
                        return;
                    }
                }
            }
        }
    }
}

std::string BindingScreen::describe(const input::ButtonSource& s) const {
    switch (s.kind) {
        case input::SourceKind::Button: return std::format("{} button {}", s.device, s.index);
        case input::SourceKind::Hat:
            return std::format("{} hat {} {}", s.device, s.index, hat_dir(s.hat_dir));
        case input::SourceKind::Key: return std::format("key {}", s.key);
    }
    return {};
}

void BindingScreen::draw_devices() {
    const auto& devs = devices_.devices();
    if (devs.empty()) {
        ImGui::TextDisabled(
            "No joysticks connected. (Linux: is your user allowed to read "
            "/dev/input/event*? Try viper_input_probe.)");
        return;
    }
    for (const auto& d : devs) {
        ImGui::PushID(static_cast<int>(d.id));
        const std::string title =
            std::format("{}  [{:04x}:{:04x}{}{}]  {} axes, {} buttons, {} hats###dev", d.info.name,
                        d.info.vendor, d.info.product, d.info.serial.empty() ? "" : ", serial ",
                        d.info.serial, d.info.axes, d.info.buttons, d.info.hats);
        if (ImGui::CollapsingHeader(title.c_str(), ImGuiTreeNodeFlags_DefaultOpen)) {
            for (std::size_t a = 0; a < d.state.axes.size(); ++a) {
                ImGui::Text("axis %2zu", a);
                ImGui::SameLine();
                bar(d.state.axes[a], false);
                if (a % 2 == 0 && a + 1 < d.state.axes.size()) {
                    ImGui::SameLine(320.0F);
                }
            }
            std::string pressed;
            for (std::size_t b = 0; b < d.state.buttons.size(); ++b) {
                if (d.state.buttons[b] != 0) {
                    pressed += std::format("{} ", b);
                }
            }
            ImGui::Text("buttons down: %s", pressed.empty() ? "-" : pressed.c_str());
            for (std::size_t h = 0; h < d.state.hats.size(); ++h) {
                ImGui::Text("hat %zu: %s", h, hat_dir(d.state.hats[h]).c_str());
            }
        }
        ImGui::PopID();
    }
}

void BindingScreen::draw_axes(const input::ControlFrame& frame) {
    const input::ControlSet& cs = mapper_.controls();
    if (!ImGui::BeginTable("##axes", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
        return;
    }
    for (std::size_t i = 0; i < cs.axes.size(); ++i) {
        const input::AxisDef& def = cs.axes[i];
        const bool unipolar = def.range == input::AxisRange::Unipolar;
        ImGui::PushID(static_cast<int>(i));
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::TextUnformatted(std::string{def.name}.c_str());
        ImGui::TableNextColumn();
        bar(i < frame.axes.size() ? frame.axes[i] : 0.0, unipolar);
        ImGui::TableNextColumn();
        const std::string_view src = mapper_.axis_source(i);
        ImGui::TextDisabled("%s", src.empty() ? "(none)" : std::string{src}.c_str());
        ImGui::TableNextColumn();
        if (listen_ == Listen::Axis && listen_index_ == i) {
            ImGui::TextColored({1.0F, 0.8F, 0.3F, 1.0F}, "move an axis fully...");
            ImGui::SameLine();
            if (ImGui::SmallButton("cancel")) {
                listen_ = Listen::None;
            }
        } else {
            if (ImGui::SmallButton("assign")) {
                start_listening(Listen::Axis, i);
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("clear")) {
                bindings_.unbind_axis(def.name, true);
                install(bindings_);
                dirty_ = true;
            }
        }
        // Shaping of each device binding of this axis.
        for (input::AxisBinding& b : bindings_.axes) {
            if (b.control != def.name) {
                continue;
            }
            ImGui::PushID(&b);
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TableNextColumn();
            ImGui::TextDisabled("%s axis %d", b.device.c_str(), b.axis);
            ImGui::TableNextColumn();
            bool changed = ImGui::Checkbox("invert", &b.shape.invert);
            ImGui::TableNextColumn();
            auto dz = static_cast<float>(b.shape.deadzone);
            auto sat = static_cast<float>(b.shape.saturation);
            auto curve = static_cast<float>(b.shape.curve);
            ImGui::SetNextItemWidth(90.0F);
            changed |= ImGui::SliderFloat("deadzone", &dz, 0.0F, 0.3F, "%.2f");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(90.0F);
            changed |= ImGui::SliderFloat("saturation", &sat, 0.5F, 1.0F, "%.2f");
            ImGui::SameLine();
            ImGui::SetNextItemWidth(90.0F);
            changed |= ImGui::SliderFloat("curve", &curve, 0.0F, 1.0F, "%.2f");
            if (changed) {
                // Round to 0.01 so the file stays readable.
                b.shape.deadzone = std::round(static_cast<double>(dz) * 100.0) / 100.0;
                b.shape.saturation = std::max(b.shape.deadzone + 0.05,
                                              std::round(static_cast<double>(sat) * 100.0) / 100.0);
                b.shape.curve = std::round(static_cast<double>(curve) * 100.0) / 100.0;
                install(bindings_);
                dirty_ = true;
            }
            ImGui::PopID();
        }
        ImGui::PopID();
    }
    ImGui::EndTable();
}

void BindingScreen::draw_actions(const input::ControlFrame& frame) {
    const input::ControlSet& cs = mapper_.controls();
    if (!ImGui::BeginTable("##actions", 4,
                           ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit)) {
        return;
    }
    for (std::size_t i = 0; i < cs.actions.size(); ++i) {
        const input::ActionDef& def = cs.actions[i];
        ImGui::PushID(static_cast<int>(1000 + i));
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        const bool held = i < frame.held.size() && frame.held[i] != 0;
        if (held) {
            ImGui::TextColored({0.4F, 1.0F, 0.5F, 1.0F}, "%s", std::string{def.name}.c_str());
        } else {
            ImGui::TextUnformatted(std::string{def.name}.c_str());
        }
        ImGui::TableNextColumn();
        std::string bound;
        for (const input::ButtonBinding& b : bindings_.buttons) {
            if (b.action == def.name) {
                bound += (bound.empty() ? "" : ", ") + describe(b.source);
            }
        }
        ImGui::TextDisabled("%s", bound.empty() ? "-" : bound.c_str());
        ImGui::TableNextColumn();
        ImGui::TextDisabled("%s", std::string{def.help}.c_str());
        ImGui::TableNextColumn();
        if (listen_ == Listen::Action && listen_index_ == i) {
            ImGui::TextColored({1.0F, 0.8F, 0.3F, 1.0F}, "press a button or hat...");
            ImGui::SameLine();
            if (ImGui::SmallButton("cancel")) {
                listen_ = Listen::None;
            }
        } else {
            if (ImGui::SmallButton("assign")) {
                start_listening(Listen::Action, i);
            }
            ImGui::SameLine();
            if (ImGui::SmallButton("clear")) {
                bindings_.unbind_action(def.name, true);
                install(bindings_);
                dirty_ = true;
            }
        }
        ImGui::PopID();
    }
    ImGui::EndTable();
}

void BindingScreen::draw(const input::ControlFrame& frame) {
    if (!open_) {
        listen_ = Listen::None;
        return;
    }
    poll_listening();
    ImGui::SetNextWindowSize({980.0F, 720.0F}, ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Bindings (F2)", &open_)) {
        if (ImGui::Button("Save")) {
            std::error_code ec;
            std::filesystem::create_directories(file_.parent_path(), ec);
            std::ofstream out{file_, std::ios::binary};
            out << input::format_bindings(bindings_);
            status_ = out ? std::format("saved {}", file_.string())
                          : std::format("cannot write {}", file_.string());
            dirty_ = !out;
            VIPER_LOG_INFO("input", "{}", status_);
        }
        ImGui::SameLine();
        if (ImGui::Button("Revert")) {
            load();
            status_ = "reloaded";
        }
        ImGui::SameLine();
        ImGui::TextDisabled("%s%s", file_.string().c_str(), dirty_ ? "  (unsaved changes)" : "");
        if (!status_.empty()) {
            ImGui::TextUnformatted(status_.c_str());
        }
        if (ImGui::CollapsingHeader("Devices", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_devices();
        }
        if (ImGui::CollapsingHeader("Axes", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_axes(frame);
        }
        if (ImGui::CollapsingHeader("Buttons", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_actions(frame);
        }
    }
    ImGui::End();
}

}  // namespace viper::app
