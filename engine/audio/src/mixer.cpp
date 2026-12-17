#include <viper/audio/mixer.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace viper::audio {

float soft_limit(float x) noexcept {
    const float a = std::abs(x);
    if (a <= 0.5F) {
        return x;
    }
    // 0.5 + 0.5 * tanh((a - 0.5) / 0.5): continuous slope 1 at the knee, < 1 always.
    const float y = 0.5F + 0.5F * std::tanh((a - 0.5F) * 2.0F);
    return x < 0.0F ? -y : y;
}

Mixer::Mixer() {
    sources_.reserve(8);
}

void Mixer::add(Source& source) {
    sources_.push_back(&source);
}

void Mixer::render(float* out, std::size_t frames) noexcept {
    // Per-sample steps for the pause fade (~80 ms) and volume glide (~20 ms).
    constexpr float kFadeStep = 1.0F / (0.08F * static_cast<float>(kSampleRate));
    const float kVolK = 1.0F - std::exp(-1.0F / (0.02F * static_cast<float>(kSampleRate)));
    const float target_vol = std::max(volume_.load(std::memory_order_relaxed), 0.0F);
    const bool active = active_.load(std::memory_order_relaxed);
    float peak = 0.0F;
    float min_ratio = 1.0F;

    std::size_t done = 0;
    while (done < frames) {
        const std::size_t n = std::min(kMaxBlock, frames - done);
        float* block = out + done * kChannels;
        std::memset(block, 0, n * kChannels * sizeof(float));
        // A silent, faded-out mix skips the sources (they keep their state).
        if (active || fade_ > 0.0F) {
            for (Source* s : sources_) {
                s->render(block, n);
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            fade_ = active ? std::min(1.0F, fade_ + kFadeStep) : std::max(0.0F, fade_ - kFadeStep);
            vol_smooth_ += (target_vol - vol_smooth_) * kVolK;
            const float g = fade_ * vol_smooth_;
            for (int c = 0; c < kChannels; ++c) {
                float& x = block[i * kChannels + static_cast<std::size_t>(c)];
                const float in = x * g;
                const float y = soft_limit(in);
                if (std::abs(in) > 1e-6F) {
                    min_ratio = std::min(min_ratio, std::abs(y / in));
                }
                peak = std::max(peak, std::abs(y));
                x = y;
            }
        }
        done += n;
    }

    // Publish meters (max since the last meter() call).
    float p = peak_.load(std::memory_order_relaxed);
    while (peak > p && !peak_.compare_exchange_weak(p, peak, std::memory_order_relaxed)) {
    }
    const float red = 20.0F * std::log10(std::max(min_ratio, 1e-6F));
    float l = limiting_.load(std::memory_order_relaxed);
    while (red < l && !limiting_.compare_exchange_weak(l, red, std::memory_order_relaxed)) {
    }
    frames_.fetch_add(frames, std::memory_order_relaxed);
}

Mixer::Meter Mixer::meter() noexcept {
    Meter m;
    m.peak = peak_.exchange(0.0F, std::memory_order_relaxed);
    m.limiting = limiting_.exchange(0.0F, std::memory_order_relaxed);
    m.frames = frames_.load(std::memory_order_relaxed);
    return m;
}

}  // namespace viper::audio
