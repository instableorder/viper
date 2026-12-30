#include "seat_panel.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <array>
#include <fstream>
#include <imgui.h>
#include <string>
#include <utility>

namespace viper::app {

namespace {

struct Slider {
    const char* key;  // in the file
    const char* label;
    const char* format;
    double lo, hi;
    double Seat::* value;
};

constexpr std::array kSliders{
    Slider{"forward_cm", "forward", "%+.0f cm", -20.0, 30.0, &Seat::forward_cm},
    Slider{"up_cm", "up", "%+.0f cm", -15.0, 15.0, &Seat::up_cm},
    Slider{"vr_world_percent", "headset: size of the world", "%.0f %%", 70.0, 150.0,
           &Seat::vr_world_percent},
};

}  // namespace

SeatPanel::SeatPanel(Seat& seat, std::filesystem::path file) : seat_(seat), file_(std::move(file)) {
    load();
}

void SeatPanel::load() {
    std::ifstream in(file_);
    std::string key;
    double value = 0.0;
    while (in >> key >> value) {
        const auto* s = std::ranges::find(kSliders, key, &Slider::key);
        if (s != kSliders.end()) {
            seat_.*(s->value) = std::clamp(value, s->lo, s->hi);
        }
    }
}

void SeatPanel::save() const {
    std::error_code ec;
    std::filesystem::create_directories(file_.parent_path(), ec);
    std::ofstream out(file_);
    for (const Slider& s : kSliders) {
        out << s.key << ' ' << seat_.*(s.value) << '\n';
    }
    if (!out.flush()) {
        VIPER_LOG_WARN("app", "cannot save the seat to {}", file_.string());
    }
}

void SeatPanel::draw() {
    if (!open_) {
        return;
    }
    ImGui::SetNextWindowSize(ImVec2{460.0F, 0.0F}, ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Seat (F6)", &open_)) {
        bool changed = false;
        ImGui::PushItemWidth(220.0F);
        for (const Slider& s : kSliders) {
            ImGui::SliderScalar(s.label, ImGuiDataType_Double, &(seat_.*(s.value)), &s.lo, &s.hi,
                                s.format, ImGuiSliderFlags_AlwaysClamp);
            changed |= ImGui::IsItemDeactivatedAfterEdit();
        }
        ImGui::PopItemWidth();
        if (ImGui::Button("Reset")) {
            seat_ = {};
            changed = true;
        }
        if (changed) {
            save();
        }
    }
    ImGui::End();
}

}  // namespace viper::app
