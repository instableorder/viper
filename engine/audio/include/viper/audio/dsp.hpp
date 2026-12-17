// Small signal-processing blocks for synthesised sound (plan B, DR-31):
// a seeded noise source, white/pink/brown noise, parameter smoothing,
// RBJ biquad filters, a sine oscillator and a decaying "thump".
//
// All of it is plain float arithmetic with no allocation, safe to run on the
// audio thread. Nothing here is part of the deterministic sim, but the noise is
// seeded, so an offline render of the same input is identical run to run on
// one build.
#pragma once

#include <cmath>
#include <cstdint>

namespace viper::audio {

inline constexpr double kPi = 3.14159265358979323846;
inline constexpr float kTwoPiF = 6.28318530717958647692F;

[[nodiscard]] inline float db_to_gain(float db) noexcept {
    return std::pow(10.0F, db / 20.0F);
}
[[nodiscard]] inline float gain_to_db(float g) noexcept {
    return g > 1e-9F ? 20.0F * std::log10(g) : -180.0F;
}

// xorshift64*: a fast seeded generator (DR-02: no global random sources).
class Rng {
public:
    explicit Rng(std::uint64_t seed = 1) noexcept : s_(seed != 0 ? seed : 0x9E3779B97F4A7C15ULL) {}

    [[nodiscard]] std::uint64_t next() noexcept {
        s_ ^= s_ >> 12;
        s_ ^= s_ << 25;
        s_ ^= s_ >> 27;
        return s_ * 0x2545F4914F6CDD1DULL;
    }
    // Uniform in [-1, 1).
    [[nodiscard]] float white() noexcept {
        return static_cast<float>(static_cast<std::int64_t>(next() >> 40) - (1LL << 23)) *
               (1.0F / static_cast<float>(1LL << 23));
    }
    // Uniform in [0, 1).
    [[nodiscard]] float unit() noexcept {
        return static_cast<float>(next() >> 40) * (1.0F / static_cast<float>(1LL << 24));
    }

private:
    std::uint64_t s_;
};

// Pink noise (-3 dB/octave), Paul Kellet's economy filter over white noise.
// Output RMS about 0.3 for white input in [-1, 1).
class PinkNoise {
public:
    [[nodiscard]] float next(Rng& rng) noexcept {
        const float w = rng.white();
        b0_ = 0.99765F * b0_ + w * 0.0990460F;
        b1_ = 0.96300F * b1_ + w * 0.2965164F;
        b2_ = 0.57000F * b2_ + w * 1.0526913F;
        return (b0_ + b1_ + b2_ + w * 0.1848F) * 0.25F;
    }

private:
    float b0_ = 0.0F, b1_ = 0.0F, b2_ = 0.0F;
};

// Brown (red) noise (-6 dB/octave): leaky integrated white noise.
class BrownNoise {
public:
    [[nodiscard]] float next(Rng& rng) noexcept {
        y_ = 0.995F * y_ + 0.0998F * rng.white();
        return y_;
    }

private:
    float y_ = 0.0F;
};

// One-pole smoothing towards a target, for gains and frequencies that the
// control side changes in steps (400 Hz sim ticks, block-rate updates).
class Smoother {
public:
    // Time constant in seconds at the given sample rate (per call to step()).
    void set_time(double seconds, double rate) noexcept {
        k_ = seconds <= 0.0 ? 1.0F : static_cast<float>(1.0 - std::exp(-1.0 / (seconds * rate)));
    }
    void reset(float value) noexcept { y_ = value; }
    [[nodiscard]] float step(float target) noexcept {
        y_ += (target - y_) * k_;
        return y_;
    }
    [[nodiscard]] float value() const noexcept { return y_; }

private:
    float k_ = 1.0F;
    float y_ = 0.0F;
};

// Second-order IIR filter (Robert Bristow-Johnson's audio EQ cookbook),
// transposed direct form II.
class Biquad {
public:
    enum class Type : std::uint8_t { LowPass, HighPass, BandPass, Peak, LowShelf, HighShelf };

    // freq in Hz, clamped below Nyquist; q > 0; gain_db for Peak and shelves.
    void set(Type type, double rate, double freq, double q, double gain_db = 0.0) noexcept;
    void reset() noexcept { z1_ = z2_ = 0.0F; }

    [[nodiscard]] float process(float x) noexcept {
        const float y = b0_ * x + z1_;
        z1_ = b1_ * x - a1_ * y + z2_;
        z2_ = b2_ * x - a2_ * y;
        return y;
    }

    // Magnitude response at freq (Hz), for tests and meters.
    [[nodiscard]] double magnitude(double rate, double freq) const noexcept;

private:
    float b0_ = 1.0F, b1_ = 0.0F, b2_ = 0.0F, a1_ = 0.0F, a2_ = 0.0F;
    float z1_ = 0.0F, z2_ = 0.0F;
};

// Sine oscillator with a running phase, so its frequency can glide without clicks.
class Oscillator {
public:
    [[nodiscard]] float next(float freq, double rate) noexcept {
        const float s = std::sin(phase_ * kTwoPiF);
        phase_ += static_cast<float>(static_cast<double>(freq) / rate);
        phase_ -= std::floor(phase_);
        return s;
    }
    void set_phase(float p) noexcept { phase_ = p - std::floor(p); }

private:
    float phase_ = 0.0F;
};

// A low decaying sine burst with a falling pitch: a clunk, a thump over a
// runway joint, an afterburner light-off. Retriggering adds to what rings.
class Thump {
public:
    void trigger(float amplitude, float freq, float decay_s, double rate) noexcept {
        amp_ += amplitude;
        freq_ = freq;
        decay_ = static_cast<float>(std::exp(-1.0 / (static_cast<double>(decay_s) * rate)));
        osc_.set_phase(0.0F);
    }
    [[nodiscard]] float next(double rate) noexcept {
        if (amp_ < 1e-5F) {
            amp_ = 0.0F;
            return 0.0F;
        }
        const float y = amp_ * osc_.next(freq_, rate);
        amp_ *= decay_;
        freq_ *= 0.99997F;  // the pitch sags as it rings
        return y;
    }

private:
    Oscillator osc_;
    float amp_ = 0.0F;
    float freq_ = 40.0F;
    float decay_ = 0.0F;
};

}  // namespace viper::audio
