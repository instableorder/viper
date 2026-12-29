#include "sound_panel.hpp"

#include <viper/core/log.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <imgui.h>
#include <string_view>
#include <utility>

namespace viper::app {

namespace {

// A level in dBFS as a bar from -60 to 0.
void level_bar(std::string_view name, float db) {
    const float f = std::clamp((db + 60.0F) / 60.0F, 0.0F, 1.0F);
    const std::string label = db > -100.0F ? std::format("{:.0f} dB", db) : std::string{"-"};
    ImGui::ProgressBar(f, ImVec2{200.0F, 0.0F}, label.c_str());
    ImGui::SameLine();
    ImGui::TextUnformatted(name.data(), name.data() + name.size());
}

}  // namespace

SoundPanel::SoundPanel(sound::CockpitSound& cockpit, audio::Mixer& mixer,
                       const audio::Device& device, std::filesystem::path tuning_file)
    : cockpit_(cockpit), mixer_(mixer), device_(device), file_(std::move(tuning_file)) {}

void SoundPanel::load() {
    std::error_code ec;
    if (std::filesystem::exists(file_, ec)) {
        if (sound::load_tuning(file_, tuning_)) {
            VIPER_LOG_INFO("sound", "tuning from {}", file_.string());
        }
    }
    cockpit_.set_tuning(tuning_);
}

void SoundPanel::open_bench() {
    open_ = true;
    bench_ = true;
    cockpit_.set_bench_enabled(true);
}

void SoundPanel::draw() {
    // The meter runs while the panel is closed too, so its window stays short.
    const audio::Mixer::Meter m = mixer_.meter();
    const float now_db = audio::gain_to_db(m.peak);
    peak_db_ = std::max(now_db, peak_db_ - 0.5F);  // falls ~30 dB/s at 60 fps
    if (!open_) {
        return;
    }
    ImGui::SetNextWindowSize(ImVec2{460.0F, 640.0F}, ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Sound (F4)", &open_)) {
        if (device_.ok()) {
            ImGui::Text("%s: %d Hz, %d frames", device_.name().c_str(), device_.device_rate(),
                        device_.device_frames());
        } else {
            ImGui::TextUnformatted("no audio device (silent)");
        }
        float vol_db = audio::gain_to_db(mixer_.volume());
        if (ImGui::SliderFloat("volume", &vol_db, -40.0F, 6.0F, "%.1f dB")) {
            mixer_.set_volume(audio::db_to_gain(vol_db));
        }
        draw_helmet();
        level_bar("peak", peak_db_);
        if (m.limiting < -0.5F) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4{1.0F, 0.5F, 0.2F, 1.0F}, " limiting %.1f dB",
                               static_cast<double>(m.limiting));
        }
        if (ImGui::CollapsingHeader("Layers (before the helmet)", ImGuiTreeNodeFlags_DefaultOpen)) {
            for (std::size_t l = 0; l < sound::CockpitSound::kLayerCount; ++l) {
                level_bar(sound::CockpitSound::kLayerNames[l],
                          cockpit_.layer_db(static_cast<sound::CockpitSound::Layer>(l)));
            }
        }
        if (ImGui::Checkbox("bench: drive the sound from sliders", &bench_)) {
            cockpit_.set_bench_enabled(bench_);
        }
        if (bench_) {
            draw_bench();
        }
        draw_tuning();
    }
    ImGui::End();
    if (!open_ && bench_) {
        bench_ = false;  // closing the panel hands the sound back to the jet
        cockpit_.set_bench_enabled(false);
    }
}

// The player's choice between the cockpit as cockpit videos have it and the
// quiet of a flight helmet. Remembered when the slider is let go, without the
// tuning values that are only being tried out.
void SoundPanel::draw_helmet() {
    float percent = tuning_.helmet * 100.0F;
    if (ImGui::SliderFloat("helmet", &percent, 0.0F, 100.0F, "%.0f %%",
                           ImGuiSliderFlags_AlwaysClamp)) {
        tuning_.helmet = percent / 100.0F;
        cockpit_.set_tuning(tuning_);
    }
    if (ImGui::IsItemDeactivatedAfterEdit()) {
        sound::CockpitTuning saved;
        std::error_code ec;
        if (std::filesystem::exists(file_, ec)) {
            sound::load_tuning(file_, saved);
        }
        saved.helmet = tuning_.helmet;
        save(saved);
    }
    ImGui::TextDisabled("0 %%: open cockpit, as in videos. 100 %%: under a helmet.");
}

void SoundPanel::draw_bench() {
    ImGui::SliderFloat("engine power", &power_, 0.0F, 100.0F, "%.0f %% (50 MIL)");
    ImGui::SliderFloat("airspeed", &kcas_, 0.0F, 800.0F, "%.0f KCAS");
    ImGui::SliderFloat("alpha", &alpha_, -5.0F, 30.0F, "%.1f deg");
    ImGui::SliderFloat("gear", &gear_, 0.0F, 1.0F, "%.2f (1 down)");
    ImGui::Checkbox("on the ground", &on_ground_);
    ImGui::SameLine();
    ImGui::Checkbox("speed brakes", &speed_brake_);
    ImGui::Checkbox("seeker locked", &seeker_locked_);

    sound::CockpitInput in;
    in.power = power_;
    // Calibrated airspeed gives the sea-level dynamic pressure; below Mach 1
    // and at sea level that is the true dynamic pressure, near enough here.
    const float v = kcas_ * 0.514444F;
    in.qbar = 0.5F * 1.225F * v * v;
    in.mach = v / 340.3F;
    in.alpha_deg = alpha_;
    in.gear = gear_;
    in.on_ground = on_ground_;
    in.ground_speed = on_ground_ ? v : 0.0F;
    in.speed_brake = speed_brake_;
    in.seeker_locked = seeker_locked_;
    cockpit_.set_bench(in);
}

void SoundPanel::draw_tuning() {
    if (!ImGui::CollapsingHeader("Tuning")) {
        return;
    }
    bool changed = false;
    sound::CockpitTuning::visit(tuning_, [&](std::string_view name, float& f, float lo, float hi) {
        if (name == "helmet") {
            return;  // has its slider at the top
        }
        const std::string label{name};
        const bool hz = name.ends_with("_hz") || name == "q_ref";
        changed |= ImGui::SliderFloat(label.c_str(), &f, lo, hi, hz ? "%.0f" : "%.3g",
                                      hz ? ImGuiSliderFlags_Logarithmic : ImGuiSliderFlags_None);
    });
    if (changed) {
        cockpit_.set_tuning(tuning_);
    }
    if (ImGui::Button("Save")) {
        save(tuning_);
    }
    ImGui::SameLine();
    if (ImGui::Button("Reload")) {
        tuning_ = {};
        load();
        status_ = "reloaded";
    }
    ImGui::SameLine();
    if (ImGui::Button("Defaults")) {
        tuning_ = {};
        cockpit_.set_tuning(tuning_);
        status_ = "defaults (not saved)";
    }
    if (!status_.empty()) {
        ImGui::TextUnformatted(status_.c_str());
    }
}

void SoundPanel::save(const sound::CockpitTuning& tuning) {
    std::error_code ec;
    std::filesystem::create_directories(file_.parent_path(), ec);
    status_ = sound::save_tuning(file_, tuning) ? std::format("saved {}", file_.string())
                                                : std::format("cannot write {}", file_.string());
    VIPER_LOG_INFO("sound", "{}", status_);
}

}  // namespace viper::app
