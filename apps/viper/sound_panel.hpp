// The sound panel (F4): the audio device, the volume and how much helmet to
// hear through, the mix's peak, each cockpit sound layer's level, every tuning
// value as a slider (saved to a file), and a bench that drives the sound from
// sliders instead of the jet, so the sound can be judged without flying
// (`--sound-bench` opens it with the bench on).
#pragma once

#include <viper/audio/device.hpp>
#include <viper/audio/mixer.hpp>
#include <viper/sound/cockpit_sound.hpp>

#include <filesystem>
#include <string>

namespace viper::app {

class SoundPanel {
public:
    SoundPanel(sound::CockpitSound& cockpit, audio::Mixer& mixer, const audio::Device& device,
               std::filesystem::path tuning_file);

    void toggle() noexcept { open_ = !open_; }
    [[nodiscard]] bool open() const noexcept { return open_; }
    void open_bench();

    // Read the tuning file (if any) and send it to the sound.
    void load();
    // Draw (when open), main thread.
    void draw();

private:
    void draw_helmet();
    void draw_bench();
    void draw_tuning();
    void save(const sound::CockpitTuning& tuning);

    sound::CockpitSound& cockpit_;
    audio::Mixer& mixer_;
    const audio::Device& device_;
    std::filesystem::path file_;
    sound::CockpitTuning tuning_;
    bool open_ = false;
    bool bench_ = false;
    std::string status_;
    float peak_db_ = -90.0F;

    // Bench state.
    float power_ = 0.0F;
    float kcas_ = 0.0F;
    float alpha_ = 3.0F;
    float gear_ = 1.0F;
    bool on_ground_ = true;
    bool speed_brake_ = false;
    bool seeker_locked_ = false;
};

}  // namespace viper::app
