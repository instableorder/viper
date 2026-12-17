// Latest-value mailbox between one writer thread and one reader thread
// (a triple buffer). The writer never waits and never sees the reader; the
// reader gets the newest complete value, skipping any it missed. No locks, so
// the audio callback can read sim-published state without ever blocking on
// the sim mutex (plan B: "the audio thread reads published sim state").
//
// T must be cheap to copy-assign (a small struct of numbers).
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

namespace viper::audio {

template <typename T>
class Mailbox {
public:
    Mailbox() = default;
    explicit Mailbox(const T& initial) : buf_{initial, initial, initial} {}

    // Writer thread only.
    void write(const T& value) noexcept {
        buf_[back_] = value;
        back_ = latest_.exchange(back_ | kFresh, std::memory_order_acq_rel) & kIndex;
    }

    // Reader thread only. Copies the newest value into out and returns true
    // if one arrived since the last read; otherwise leaves out alone.
    bool read(T& out) noexcept {
        if ((latest_.load(std::memory_order_acquire) & kFresh) == 0) {
            return false;
        }
        front_ = latest_.exchange(front_, std::memory_order_acq_rel) & kIndex;
        out = buf_[front_];
        return true;
    }

private:
    static constexpr std::uint32_t kIndex = 3;
    static constexpr std::uint32_t kFresh = 4;

    std::array<T, 3> buf_{};
    std::atomic<std::uint32_t> latest_{1};  // index of the newest value, plus kFresh
    std::uint32_t back_ = 0;                // writer's slot
    std::uint32_t front_ = 2;               // reader's slot
};

}  // namespace viper::audio
