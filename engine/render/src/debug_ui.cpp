#include <viper/render/renderer.hpp>

#include <algorithm>
#include <cstring>
#include <imgui.h>
#include <string_view>

namespace viper::render {

namespace {

ImVec4 level_colour(core::LogLevel level) {
    switch (level) {
        case core::LogLevel::Error: return {1.0F, 0.45F, 0.4F, 1.0F};
        case core::LogLevel::Warn: return {1.0F, 0.8F, 0.35F, 1.0F};
        case core::LogLevel::Debug:
        case core::LogLevel::Trace: return {0.6F, 0.6F, 0.6F, 1.0F};
        default: return {0.9F, 0.9F, 0.9F, 1.0F};
    }
}

constexpr std::size_t kMaxLines = 1000;

}  // namespace

DebugUi::DebugUi(sim::Console& console, std::shared_ptr<core::RingSink> log_ring)
    : console_(console), ring_(std::move(log_ring)) {}

void DebugUi::draw(const std::vector<std::pair<std::string, std::string>>& overlay) {
    // Overlay: top-left, no decoration, does not take input.
    ImGui::SetNextWindowPos({8.0F, 8.0F}, ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.55F);
    const ImGuiWindowFlags overlay_flags =
        ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
        ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing |
        ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoInputs;
    if (!overlay_open_) {
        // hidden (F3)
    } else if (ImGui::Begin("##overlay", nullptr, overlay_flags)) {
        if (ImGui::BeginTable("##stats", 2)) {
            for (const auto& [label, value] : overlay) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(label.c_str());
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(value.c_str());
            }
            ImGui::EndTable();
        }
        ImGui::TextDisabled(
            "` or F1: console   F3: this overlay   F5: performance   F11 or Alt+Enter: fullscreen");
        ImGui::End();
    } else {
        ImGui::End();
    }

    if (console_open_) {
        draw_console();
    }
}

void DebugUi::draw_console() {
    if (ring_) {
        const std::uint64_t before = seen_;
        seen_ = ring_->copy_since(seen_, lines_);
        if (seen_ != before) {
            scroll_to_bottom_ = true;
        }
        if (lines_.size() > kMaxLines) {
            lines_.erase(lines_.begin(),
                         lines_.begin() + static_cast<std::ptrdiff_t>(lines_.size() - kMaxLines));
        }
    }

    const ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos({vp->WorkPos.x, vp->WorkPos.y + vp->WorkSize.y * 0.55F},
                            ImGuiCond_Appearing);
    ImGui::SetNextWindowSize({vp->WorkSize.x, vp->WorkSize.y * 0.45F}, ImGuiCond_Appearing);
    if (!ImGui::Begin("Console", &console_open_, ImGuiWindowFlags_NoSavedSettings)) {
        ImGui::End();
        return;
    }
    const float footer = ImGui::GetStyle().ItemSpacing.y + ImGui::GetFrameHeightWithSpacing();
    if (ImGui::BeginChild("##log", {0.0F, -footer}, ImGuiChildFlags_None,
                          ImGuiWindowFlags_HorizontalScrollbar)) {
        for (const core::RingSink::Line& line : lines_) {
            ImGui::PushStyleColor(ImGuiCol_Text, level_colour(line.level));
            ImGui::TextUnformatted(line.text.c_str());
            ImGui::PopStyleColor();
        }
        if (scroll_to_bottom_) {
            ImGui::SetScrollHereY(1.0F);
            scroll_to_bottom_ = false;
        }
    }
    ImGui::EndChild();

    const ImGuiInputTextFlags flags = ImGuiInputTextFlags_EnterReturnsTrue |
                                      ImGuiInputTextFlags_CallbackCompletion |
                                      ImGuiInputTextFlags_CallbackHistory;
    const auto callback = [](ImGuiInputTextCallbackData* data) -> int {
        auto* self = static_cast<DebugUi*>(data->UserData);
        if (data->EventFlag == ImGuiInputTextFlags_CallbackCompletion) {
            const std::string_view text{data->Buf, static_cast<std::size_t>(data->BufTextLen)};
            const auto space = text.rfind(' ');
            const std::size_t start = space == std::string_view::npos ? 0 : space + 1;
            const std::vector<std::string> options = self->console_.complete(text.substr(start));
            if (options.size() == 1) {
                data->DeleteChars(static_cast<int>(start),
                                  data->BufTextLen - static_cast<int>(start));
                data->InsertChars(data->CursorPos, options.front().c_str());
                data->InsertChars(data->CursorPos, " ");
            } else if (options.size() > 1) {
                std::string all;
                for (const std::string& o : options) {
                    all += o;
                    all += "  ";
                }
                VIPER_LOG_INFO("console", "{}", all);
            }
        } else if (data->EventFlag == ImGuiInputTextFlags_CallbackHistory) {
            const auto& history = self->console_.history();
            const int count = static_cast<int>(history.size());
            if (count == 0) {
                return 0;
            }
            if (data->EventKey == ImGuiKey_UpArrow) {
                self->history_pos_ =
                    self->history_pos_ < 0 ? count - 1 : std::max(0, self->history_pos_ - 1);
            } else if (data->EventKey == ImGuiKey_DownArrow && self->history_pos_ >= 0) {
                self->history_pos_ = self->history_pos_ + 1 >= count ? -1 : self->history_pos_ + 1;
            }
            data->DeleteChars(0, data->BufTextLen);
            if (self->history_pos_ >= 0) {
                data->InsertChars(0, history[static_cast<std::size_t>(self->history_pos_)].c_str());
            }
        }
        return 0;
    };
    ImGui::SetNextItemWidth(-1.0F);
    if (ImGui::IsWindowAppearing()) {
        focus_input_ = true;
    }
    if (focus_input_) {
        ImGui::SetKeyboardFocusHere();
        focus_input_ = false;
    }
    if (ImGui::InputText("##input", input_.data(), input_.size(), flags, callback, this)) {
        const std::string_view line{input_.data()};
        if (!line.empty()) {
            // Output is logged under "console" by Console::execute and shows up above.
            (void)console_.execute(line);
        }
        input_.fill('\0');
        history_pos_ = -1;
        focus_input_ = true;
        scroll_to_bottom_ = true;
    }
    ImGui::End();
}

}  // namespace viper::render
