// Named tunable values (M2 tuning console).
//
// A tunable is a double that sim code reads every tick through a handle
// (never by name), with a default, a range, a unit and a description. Values
// are sim state: hashed, saved in snapshots, and changed only by SetTunable
// commands, so a change made from the console mid-run is in the command log
// and the replay stays deterministic.
//
//   const TunableHandle gain = world.tunables().add({
//       .name = "testbed.climb_gain", .default_value = 0.02, .min = 0.0, .max = 1.0,
//       .unit = "1/s", .description = "altitude error to climb acceleration"});
//   ...
//   const double k = world.tunables().get(gain);
#pragma once

#include <viper/core/binary_io.hpp>
#include <viper/core/hash.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace viper::sim {

struct TunableSpec {
    std::string name;  // dotted, lower case: "<module>.<value>"
    double default_value = 0.0;
    double min = 0.0;
    double max = 0.0;
    std::string unit;
    std::string description;
};

struct TunableHandle {
    std::uint32_t index = 0;
};

class Tunables {
public:
    // Register at setup time, before the first tick. Names must be unique.
    TunableHandle add(TunableSpec spec);

    [[nodiscard]] double get(TunableHandle h) const noexcept { return values_[h.index]; }

    // Clamp to [min, max] and store. Only the World calls this, when it
    // applies a SetTunable command.
    void set(std::uint32_t index, double value);
    void reset(std::uint32_t index) { set(index, specs_[index].default_value); }

    // Lookups by name: console and snapshot loading only.
    [[nodiscard]] std::optional<std::uint32_t> find(std::string_view name) const;

    [[nodiscard]] std::size_t size() const noexcept { return specs_.size(); }
    [[nodiscard]] const TunableSpec& spec(std::uint32_t index) const { return specs_[index]; }
    [[nodiscard]] double value(std::uint32_t index) const { return values_[index]; }

    void hash_into(core::StateHasher& h) const;
    void write(core::ByteWriter& w) const;
    // Values are matched by name; a saved name this build lacks is reported
    // and skipped, a tunable missing from the file keeps its default.
    [[nodiscard]] bool read(core::ByteReader& r, std::vector<std::string>& warnings);
    void reset_all();

private:
    std::vector<TunableSpec> specs_;
    std::vector<double> values_;
};

}  // namespace viper::sim
