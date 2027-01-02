#include "radio_lines.hpp"

#include <viper/ai/radio.hpp>
#include <viper/sim/tick.hpp>

#include <imgui.h>

namespace viper::app {

std::vector<std::string> radio_lines(const sim::World& world) {
    constexpr sim::Tick kShown = sim::Tick{6} * sim::kBaseRateHz;
    const sim::Tick now = world.tick();
    std::vector<std::string> lines;
    for (const ai::Call& call : ai::calls_since(world.ecs(), now > kShown ? now - kShown : 0)) {
        lines.push_back(ai::text_of(call));
    }
    return lines;
}

void draw_radio(const std::vector<std::string>& lines) {
    constexpr float kFromTop = 0.06F;  // of the window
    constexpr float kLarger = 1.6F;
    constexpr ImU32 kText = IM_COL32(235, 235, 220, 255);
    constexpr ImU32 kShadow = IM_COL32(0, 0, 0, 200);
    ImDrawList* const draw = ImGui::GetForegroundDrawList();
    const ImVec2 window = ImGui::GetIO().DisplaySize;
    const float size = ImGui::GetFontSize() * kLarger;
    float y = window.y * kFromTop;
    for (const std::string& line : lines) {
        const float width = ImGui::CalcTextSize(line.c_str()).x * kLarger;
        const float x = 0.5F * (window.x - width);
        draw->AddText(ImGui::GetFont(), size, ImVec2{x + 1.5F, y + 1.5F}, kShadow, line.c_str());
        draw->AddText(ImGui::GetFont(), size, ImVec2{x, y}, kText, line.c_str());
        y += 1.2F * size;
    }
}

}  // namespace viper::app
