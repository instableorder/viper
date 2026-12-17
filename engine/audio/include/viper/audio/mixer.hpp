// The audio mix (plan B): sources render into one stereo bus at a fixed
// 48 kHz, then a master gain, a pause fade and a soft limiter. The device
// (SDL3, sdl/) calls render() from its own audio thread; offline renders
// (WAV files, tests) call it directly. Nothing here locks.
//
// Thread rules: add() before rendering starts; render() on one thread (the
// audio thread); set_volume(), set_active() and meter() from any thread.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace viper::audio {

inline constexpr double kSampleRate = 48000.0;
inline constexpr int kChannels = 2;

// One thing that makes sound. render() runs on the audio thread and must add
// (not write) `frames` interleaved stereo frames into out, at kSampleRate.
class Source {
public:
    Source() = default;
    Source(const Source&) = delete;
    Source& operator=(const Source&) = delete;
    Source(Source&&) = delete;
    Source& operator=(Source&&) = delete;
    virtual ~Source() = default;

    virtual void render(float* out, std::size_t frames) noexcept = 0;
};

class Mixer {
public:
    static constexpr std::size_t kMaxBlock = 512;  // frames per internal pass

    Mixer();

    // Before rendering starts. The source must outlive the mixer's use.
    void add(Source& source);

    // Master gain, linear (any thread). Default 1.
    void set_volume(float gain) noexcept { volume_.store(gain, std::memory_order_relaxed); }
    [[nodiscard]] float volume() const noexcept { return volume_.load(std::memory_order_relaxed); }
    // Fade everything out (paused sim) or back in, over about 80 ms (any thread).
    void set_active(bool active) noexcept { active_.store(active, std::memory_order_relaxed); }

    // Audio thread: write `frames` interleaved stereo frames to out.
    void render(float* out, std::size_t frames) noexcept;
    void render(std::span<float> out) noexcept { render(out.data(), out.size() / kChannels); }

    struct Meter {
        float peak = 0.0F;         // largest |sample| after the limiter since the last call
        float limiting = 0.0F;     // largest gain reduction of the limiter, dB (<= 0)
        std::uint64_t frames = 0;  // frames rendered so far
    };
    // Any thread; starts a new peak window.
    [[nodiscard]] Meter meter() noexcept;

private:
    std::vector<Source*> sources_;
    std::atomic<float> volume_{1.0F};
    std::atomic<bool> active_{true};
    float fade_ = 1.0F;
    float vol_smooth_ = 1.0F;
    std::atomic<float> peak_{0.0F};
    std::atomic<float> limiting_{0.0F};
    std::atomic<std::uint64_t> frames_{0};
};

// The limiter's curve: unity below 0.5, then bending smoothly to never pass 1.
[[nodiscard]] float soft_limit(float x) noexcept;

}  // namespace viper::audio
