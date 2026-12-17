// Saving and restoring the dynamic state of the F-16.
#include "f16_internal.hpp"

#include <type_traits>

namespace viper::fm {

// Every value step() changes, with a group and a name; the order is the
// state layout (state_names(), state_layout()).
template <typename Self, typename V>
void F16::visit_state(Self& self, V&& v) {
    const auto vec = [&](std::string_view name, auto& x) {
        v(name, "x", x.x);
        v(name, "y", x.y);
        v(name, "z", x.z);
    };
    vec("body.position", self.s_.position);
    vec("body.velocity", self.s_.velocity);
    v("body.attitude", "w", self.s_.attitude.w);
    v("body.attitude", "x", self.s_.attitude.x);
    v("body.attitude", "y", self.s_.attitude.y);
    v("body.attitude", "z", self.s_.attitude.z);
    vec("body.omega", self.s_.omega);
    v("mass", "fuel", self.fuel_);
    v("gear", "position", self.gear_pos_);
    v("speedbrake", "position", self.sb_pos_);
    v("trim", "throttle", self.trim_throttle_);
    v("body", "time", self.time_);
    vec("body.specific_force", self.specific_force_);
    v("gear", "on_ground", self.on_ground_);
    v("body", "failed", self.failed_);
    static constexpr std::string_view kStation[kStations] = {"1", "2", "3", "4", "5",
                                                             "6", "7", "8", "9"};
    for (std::size_t i = 0; i < kStations; ++i) {
        v("stores.store", kStation[i], self.stores_.store[i]);
        v("stores.fuel", kStation[i], self.stores_.fuel[i]);
    }
    F16Engine::visit_state(self.engine_, v);
    F16Flcs::visit_state(self.flcs_, v);
}

std::size_t F16::state_size() const {
    std::size_t n = 0;
    visit_state(*this, [&n](std::string_view, std::string_view, const auto&) { ++n; });
    return n;
}

std::vector<std::string> F16::state_names() const {
    std::vector<std::string> names;
    visit_state(*this, [&](std::string_view group, std::string_view name, const auto&) {
        names.push_back(std::string(group) + "." + std::string(name));
    });
    return names;
}

std::uint64_t F16::state_layout() const {
    std::uint64_t h = 14695981039346656037ULL;  // FNV-1a
    const auto mix = [&h](std::string_view text) {
        for (const char ch : text) {
            h ^= static_cast<unsigned char>(ch);
            h *= 1099511628211ULL;
        }
        h ^= 0xffU;  // separator
        h *= 1099511628211ULL;
    };
    visit_state(*this, [&](std::string_view group, std::string_view name, const auto&) {
        mix(group);
        mix(name);
    });
    return h;
}

std::size_t F16::save_state(std::span<double> out) const {
    const std::size_t n = state_size();
    if (out.size() < n) {
        return 0;
    }
    std::size_t i = 0;
    visit_state(*this, [&](std::string_view, std::string_view, const auto& x) {
        if constexpr (std::is_same_v<std::remove_cvref_t<decltype(x)>, bool>) {
            out[i++] = x ? 1.0 : 0.0;
        } else if constexpr (std::is_same_v<std::remove_cvref_t<decltype(x)>, Store>) {
            out[i++] = static_cast<double>(static_cast<std::uint8_t>(x));
        } else {
            out[i++] = x;
        }
    });
    return n;
}

bool F16::load_state(std::span<const double> in) {
    if (in.size() != state_size()) {
        return false;
    }
    std::size_t i = 0;
    visit_state(*this, [&](std::string_view, std::string_view, auto& x) {
        if constexpr (std::is_same_v<std::remove_cvref_t<decltype(x)>, bool>) {
            x = in[i++] != 0.0;
        } else if constexpr (std::is_same_v<std::remove_cvref_t<decltype(x)>, Store>) {
            const double kind = in[i++];
            x = kind >= 1.0 && kind < static_cast<double>(kStoreKinds)
                    ? static_cast<Store>(static_cast<std::uint8_t>(kind))
                    : Store::kNone;
        } else {
            x = in[i++];
        }
    });
    return true;
}

}  // namespace viper::fm
