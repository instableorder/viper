#include <viper/sim/tunables.hpp>

#include <cassert>
#include <cmath>
#include <format>

namespace viper::sim {

TunableHandle Tunables::add(TunableSpec spec) {
    assert(!find(spec.name) && "tunable registered twice");
    assert(spec.min <= spec.default_value && spec.default_value <= spec.max);
    const auto index = static_cast<std::uint32_t>(specs_.size());
    values_.push_back(spec.default_value);
    specs_.push_back(std::move(spec));
    return TunableHandle{index};
}

void Tunables::set(std::uint32_t index, double value) {
    if (index >= specs_.size() || std::isnan(value)) {
        return;
    }
    const TunableSpec& s = specs_[index];
    values_[index] = value < s.min ? s.min : (value > s.max ? s.max : value);
}

std::optional<std::uint32_t> Tunables::find(std::string_view name) const {
    for (std::size_t i = 0; i < specs_.size(); ++i) {
        if (specs_[i].name == name) {
            return static_cast<std::uint32_t>(i);
        }
    }
    return std::nullopt;
}

void Tunables::hash_into(core::StateHasher& h) const {
    h.add(static_cast<std::uint64_t>(values_.size()));
    for (std::size_t i = 0; i < specs_.size(); ++i) {
        h.add(std::string_view{specs_[i].name});
        h.add(values_[i]);
    }
}

void Tunables::write(core::ByteWriter& w) const {
    w.put(static_cast<std::uint32_t>(specs_.size()));
    for (std::size_t i = 0; i < specs_.size(); ++i) {
        w.put_string(specs_[i].name);
        w.put(values_[i]);
    }
}

bool Tunables::read(core::ByteReader& r, std::vector<std::string>& warnings) {
    reset_all();
    const auto n = r.get<std::uint32_t>();
    for (std::uint32_t i = 0; i < n && r.ok(); ++i) {
        const std::string name = r.get_string(256);
        const auto value = r.get<double>();
        if (!r.ok()) {
            break;
        }
        if (const auto index = find(name)) {
            values_[*index] = value;  // exact saved bits, no clamping
        } else {
            warnings.push_back(std::format("tunable '{}' in the file is unknown; ignored", name));
        }
    }
    return r.ok();
}

void Tunables::reset_all() {
    for (std::size_t i = 0; i < specs_.size(); ++i) {
        values_[i] = specs_[i].default_value;
    }
}

}  // namespace viper::sim
