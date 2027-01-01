#include <viper/input/mapper.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <numeric>

namespace viper::input {

namespace {

// A joystick source takes an axis over from another source when it moves by
// more than this (sensor noise must not steal the axis from the keyboard).
constexpr double kTakeOver = 0.02;

}  // namespace

Mapper::Mapper(const ControlSet& controls)
    : controls_(controls),
      active_(controls.axes.size(), kNone),
      value_(controls.axes.size(), 0.0),
      held_(controls.actions.size(), 0) {}

std::vector<std::string> Mapper::set_bindings(const Bindings& bindings, const KeyLookup& keys) {
    std::vector<std::string> warnings;
    bindings_ = bindings;
    aliases_.clear();
    attached_.clear();
    axis_sources_.clear();
    key_sources_.clear();
    button_sources_.clear();
    std::fill(active_.begin(), active_.end(), kNone);

    const auto alias_index = [&](const std::string& alias) {
        const auto it = std::find(aliases_.begin(), aliases_.end(), alias);
        if (it != aliases_.end()) {
            return static_cast<std::size_t>(it - aliases_.begin());
        }
        aliases_.push_back(alias);
        attached_.emplace_back();
        return aliases_.size() - 1;
    };
    const auto key = [&](const std::string& name) {
        const int sc = name.empty() || !keys ? -1 : keys(name);
        if (!name.empty() && (sc < 0 || sc >= kScancodeCount)) {
            warnings.push_back(std::format("unknown key '{}'", name));
            return -1;
        }
        return sc;
    };

    for (std::size_t i = 0; i < bindings_.axes.size(); ++i) {
        const AxisBinding& b = bindings_.axes[i];
        const auto c = controls_.axis_index(b.control);
        if (!c) {
            warnings.push_back(std::format("unknown axis control '{}'", b.control));
            continue;
        }
        axis_sources_.push_back({*c, i, alias_index(b.device), std::nullopt});
    }
    for (const KeyAxisBinding& b : bindings_.key_axes) {
        const auto c = controls_.axis_index(b.control);
        if (!c) {
            warnings.push_back(std::format("unknown axis control '{}'", b.control));
            continue;
        }
        key_sources_.push_back(
            {*c, key(b.minus), key(b.plus), b.rate, b.return_rate, b.hold, value_[*c]});
    }
    for (const ButtonBinding& b : bindings_.buttons) {
        const auto a = controls_.action_index(b.action);
        if (!a) {
            warnings.push_back(std::format("unknown action '{}'", b.action));
            continue;
        }
        ButtonSrc s;
        s.action = *a;
        s.kind = b.source.kind;
        s.index = b.source.index;
        s.hat_dir = b.source.hat_dir;
        if (b.source.kind == SourceKind::Key) {
            s.scancode = key(b.source.key);
            if (s.scancode < 0) {
                continue;
            }
        } else {
            s.alias = alias_index(b.source.device);
        }
        button_sources_.push_back(s);
    }
    return warnings;
}

std::optional<std::size_t> Mapper::match(const DeviceRef& ref,
                                         std::span<const ConnectedDevice> devices) {
    // Candidates: same vendor and product (or, when both are 0, same name).
    std::vector<std::size_t> candidates;
    for (std::size_t i = 0; i < devices.size(); ++i) {
        const DeviceInfo& d = *devices[i].info;
        const bool ids = ref.vendor != 0 || ref.product != 0;
        if (ids ? (d.vendor == ref.vendor && d.product == ref.product) : d.name == ref.name) {
            candidates.push_back(i);
        }
    }
    if (!ref.serial.empty()) {
        for (const std::size_t i : candidates) {
            if (devices[i].info->serial == ref.serial) {
                return i;
            }
        }
        return std::nullopt;
    }
    // No serial: the instance-th identical device by system path.
    std::sort(candidates.begin(), candidates.end(), [&](std::size_t a, std::size_t b) {
        return devices[a].info->path < devices[b].info->path;
    });
    if (static_cast<std::size_t>(ref.instance) < candidates.size()) {
        return candidates[static_cast<std::size_t>(ref.instance)];
    }
    return std::nullopt;
}

void Mapper::attach(std::span<const ConnectedDevice> devices) {
    for (std::size_t a = 0; a < aliases_.size(); ++a) {
        attached_[a] = {};
        if (const DeviceRef* ref = bindings_.device(aliases_[a])) {
            if (const auto i = match(*ref, devices)) {
                attached_[a] = devices[*i];
            }
        }
    }
}

const ConnectedDevice* Mapper::attached(std::string_view alias) const {
    for (std::size_t a = 0; a < aliases_.size(); ++a) {
        if (aliases_[a] == alias && attached_[a].info != nullptr) {
            return &attached_[a];
        }
    }
    return nullptr;
}

void Mapper::place_axes(std::span<const double> positions) {
    for (std::size_t c = 0; c < value_.size() && c < positions.size(); ++c) {
        if (active_[c] == kNone || active_[c] >= kKeyBase) {
            value_[c] = positions[c];
        }
    }
    for (KeySource& ks : key_sources_) {
        ks.value = value_[ks.control];
    }
}

std::string_view Mapper::axis_source(std::size_t axis) const {
    const std::size_t s = active_[axis];
    if (s == kNone) {
        return {};
    }
    if (s >= kKeyBase) {
        return kKeyboardAlias;
    }
    return aliases_[axis_sources_[s].alias];
}

void Mapper::update(double dt, const KeyboardState& keyboard, ControlFrame& out) {
    const std::size_t n_axes = controls_.axes.size();
    const auto unipolar = [&](std::size_t c) {
        return controls_.axes[c].range == AxisRange::Unipolar;
    };

    // Device axes.
    for (std::size_t s = 0; s < axis_sources_.size(); ++s) {
        AxisSource& src = axis_sources_[s];
        const ConnectedDevice& dev = attached_[src.alias];
        const AxisBinding& b = bindings_.axes[src.binding];
        if (dev.info == nullptr || b.axis >= static_cast<int>(dev.state->axes.size())) {
            src.last.reset();
            if (active_[src.control] == s) {
                // Lost: neutral or hold, until a source claims the axis again.
                if (controls_.axes[src.control].on_loss == OnLoss::Neutral) {
                    value_[src.control] = 0.0;
                }
                active_[src.control] = kNone;
            }
            continue;
        }
        const double v = shape_axis(dev.state->axes[static_cast<std::size_t>(b.axis)], b.shape,
                                    unipolar(src.control));
        const bool fresh = !src.last.has_value();
        const bool moved = !fresh && std::abs(v - *src.last) > kTakeOver;
        // Claim the axis when this source moves, or when nothing drives it
        // (start-up, or the previous source's device went away).
        if (moved || active_[src.control] == kNone) {
            active_[src.control] = s;
        }
        if (fresh || moved || active_[src.control] == s) {
            src.last = v;
        }
        if (active_[src.control] == s) {
            value_[src.control] = v;
        }
    }

    // Key axes.
    for (std::size_t k = 0; k < key_sources_.size(); ++k) {
        KeySource& ks = key_sources_[k];
        const std::size_t self = kKeyBase + k;
        const bool minus = ks.minus >= 0 && keyboard.down[static_cast<std::size_t>(ks.minus)] != 0;
        const bool plus = ks.plus >= 0 && keyboard.down[static_cast<std::size_t>(ks.plus)] != 0;
        const double lo = unipolar(ks.control) ? 0.0 : -1.0;
        if (active_[ks.control] != self) {
            ks.value = value_[ks.control];  // start from wherever the axis is
            if (minus == plus) {
                continue;
            }
            active_[ks.control] = self;
        }
        if (minus != plus) {
            ks.value += (plus ? 1.0 : -1.0) * ks.rate * dt;
        } else if (!ks.hold) {
            const double step = ks.return_rate * dt;
            ks.value =
                ks.value > 0.0 ? std::max(0.0, ks.value - step) : std::min(0.0, ks.value + step);
        }
        ks.value = std::clamp(ks.value, lo, 1.0);
        value_[ks.control] = ks.value;
    }

    // Buttons, hats and keys.
    std::vector<std::uint8_t> held(controls_.actions.size(), 0);
    for (const ButtonSrc& b : button_sources_) {
        bool down = false;
        if (b.kind == SourceKind::Key) {
            down = keyboard.down[static_cast<std::size_t>(b.scancode)] != 0;
        } else if (const ConnectedDevice& dev = attached_[b.alias]; dev.info != nullptr) {
            const DeviceState& st = *dev.state;
            const auto i = static_cast<std::size_t>(b.index);
            if (b.kind == SourceKind::Button) {
                down = i < st.buttons.size() && st.buttons[i] != 0;
            } else {
                down = i < st.hats.size() && (st.hats[i] & b.hat_dir) != 0;
            }
        }
        if (down) {
            held[b.action] = 1;
        }
    }

    out.axes.assign(value_.begin(), value_.end());
    out.axes.resize(n_axes);
    out.edges.clear();
    for (std::size_t a = 0; a < held.size(); ++a) {
        if (held[a] != held_[a]) {
            out.edges.push_back({a, held[a] != 0});
        }
    }
    held_ = held;
    out.held = held;
}

// --- CommandEmitter ---------------------------------------------------------------

CommandEmitter::CommandEmitter(const ControlSet& controls, sim::CommandType axis_type,
                               sim::CommandType action_type)
    : actions_(controls.actions),
      axis_type_(axis_type),
      action_type_(action_type),
      sent_(controls.axes.size(), 0.0),
      sent_valid_(controls.axes.size(), 0) {}

double CommandEmitter::quantise(double v) noexcept {
    return std::round(v / kQuantum) * kQuantum;
}

void CommandEmitter::resend_all() {
    std::fill(sent_valid_.begin(), sent_valid_.end(), 0);
}

void CommandEmitter::release_held(const ControlFrame& frame, sim::Tick tick,
                                  std::vector<sim::Command>& out) const {
    for (std::size_t a = 0; a < frame.held.size(); ++a) {
        if (frame.held[a] != 0 && !actions_[a].local && !actions_[a].command) {
            out.push_back({.tick = tick,
                           .type = action_type_,
                           .target = static_cast<std::uint32_t>(a),
                           .value = 0.0});
        }
    }
}

void CommandEmitter::emit(const ControlFrame& frame, sim::Tick tick,
                          std::vector<sim::Command>& out) {
    for (std::size_t i = 0; i < sent_.size() && i < frame.axes.size(); ++i) {
        const double q = quantise(frame.axes[i]);
        if (sent_valid_[i] == 0 || sent_[i] != q) {
            sent_[i] = q;
            sent_valid_[i] = 1;
            out.push_back({.tick = tick,
                           .type = axis_type_,
                           .target = static_cast<std::uint32_t>(i),
                           .value = q});
        }
    }
    for (const ActionEdge& e : frame.edges) {
        if (e.action >= actions_.size() || actions_[e.action].local) {
            continue;
        }
        const std::optional<OwnCommand>& own = actions_[e.action].command;
        if (!own) {
            out.push_back({.tick = tick,
                           .type = action_type_,
                           .target = static_cast<std::uint32_t>(e.action),
                           .value = e.pressed ? 1.0 : 0.0});
        } else if (e.pressed) {
            out.push_back({.tick = tick, .type = own->type, .target = own->target, .value = 1.0});
        }
    }
}

}  // namespace viper::input
