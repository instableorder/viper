// Presentation snapshots (DR-02: rendering and audio).
//
// After each sim tick the app publishes what the renderer needs (positions,
// attitudes, HUD values) into a double buffer; the renderer interpolates
// between the last two states with the render clock's alpha. The renderer
// never reads or writes sim state directly, so it can run at any frame rate.
//
// T provides a static `lerp(const T& a, const T& b, double alpha)`.
#pragma once

#include <utility>

namespace viper::sim {

template <typename T>
class PresentationBuffer {
public:
    // Publish the state after a tick; the previous "current" becomes "previous".
    void publish(const T& state) {
        previous_ = std::move(current_);
        current_ = state;
        if (!primed_) {
            previous_ = current_;
            primed_ = true;
        }
    }

    // Reset both states (after a load or a jump), so nothing interpolates across it.
    void reset(const T& state) {
        previous_ = state;
        current_ = state;
        primed_ = true;
    }

    // alpha in [0, 1): 0 = previous tick, 1 = current tick.
    [[nodiscard]] T interpolated(double alpha) const { return T::lerp(previous_, current_, alpha); }

    [[nodiscard]] const T& current() const noexcept { return current_; }
    [[nodiscard]] const T& previous() const noexcept { return previous_; }

private:
    T previous_{};
    T current_{};
    bool primed_ = false;
};

}  // namespace viper::sim
