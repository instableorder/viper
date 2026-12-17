// The audio output device (plan B), through SDL3. SDL runs the device on its
// own thread and asks for samples through a callback; the callback renders
// the Mixer there. That is the audio thread: it never touches the sim, only
// what sources read from their mailboxes.
//
// The stream is always 48 kHz float stereo; SDL converts to whatever the
// device runs at (PipeWire, PulseAudio, ALSA, WASAPI). Opening fails softly:
// no device (CI, a headless box) leaves ok() false and the app runs silent.
#pragma once

#include <viper/audio/mixer.hpp>

#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

struct SDL_AudioStream;

namespace viper::audio {

class Device {
public:
    struct Options {
        std::string name;                   // device name (substring match); empty: system default
        std::uint32_t buffer_frames = 256;  // device buffer hint: 5.3 ms at 48 kHz
    };

    // Initialises SDL's audio subsystem if needed; opens and starts the device.
    Device(Mixer& mixer, const Options& options);
    Device(const Device&) = delete;
    Device& operator=(const Device&) = delete;
    Device(Device&&) = delete;
    Device& operator=(Device&&) = delete;
    ~Device();

    [[nodiscard]] bool ok() const noexcept { return stream_ != nullptr; }
    // The device's name and its own rate and buffer as SDL reports them.
    [[nodiscard]] const std::string& name() const noexcept { return name_; }
    [[nodiscard]] int device_rate() const noexcept { return device_rate_; }
    [[nodiscard]] int device_frames() const noexcept { return device_frames_; }
    // Callback calls since start (any thread).
    [[nodiscard]] std::uint64_t callbacks() const noexcept {
        return callbacks_.load(std::memory_order_relaxed);
    }

    // Names of the playback devices SDL sees (initialises the audio subsystem).
    [[nodiscard]] static std::vector<std::string> playback_devices();

private:
    static void callback(void* user, SDL_AudioStream* stream, int additional, int total);

    Mixer& mixer_;
    SDL_AudioStream* stream_ = nullptr;
    std::string name_;
    int device_rate_ = 0;
    int device_frames_ = 0;
    std::vector<float> scratch_;
    std::atomic<std::uint64_t> callbacks_{0};
    bool owns_subsystem_ = false;
};

}  // namespace viper::audio
