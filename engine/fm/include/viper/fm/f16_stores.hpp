// External stores of the F-16: what hangs on the nine stations, and what it
// weighs. Weights and dimensions are read from data/fm/stores: the fuel tank
// from public documents (USAF fact sheet, NASA reports), the two missile
// stores invented for the game (tuning values, no real-world source); the
// station butt lines from NASA TM 4646. Stores change the mass, the centre
// of gravity (also sideways, for an uneven load), the inertia and
// the fuel on board. Their drag is not measured in any public source: it is
// estimated by a textbook method (tools/fm_stores/store_drag.py, DR-53).
#pragma once

#include <viper/fm/table.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>

namespace viper::fm {

enum class Store : std::uint8_t { kNone, kKestrel, kMerlin, kTank370, kCount };

inline constexpr std::size_t kStations = 9;
inline constexpr std::size_t kStoreKinds = static_cast<std::size_t>(Store::kCount);

// "none", "kestrel", "merlin" or "tank370": its name in the data.
[[nodiscard]] std::string_view store_name(Store store) noexcept;

// Whether this can hang on a station, counted from 0. Missiles go on the six outer stations
// and the 370 gallon tank on the inboard wing stations 4 and 6, as in the certified loadings of
// NASA CR-172354 table 11 and NASA TM 4646. Every station can be empty.
[[nodiscard]] bool can_carry(std::size_t station, Store store) noexcept;

// A loadout written as nine names for stations 1 to 9, separated by commas: "-" or "none",
// "kestrel", "merlin", "tank370". No value if a station cannot carry what it has.
[[nodiscard]] std::optional<std::array<Store, kStations>> parse_loadout(std::string_view text);
// parse_loadout(format_loadout(l)) gives l, if it is one that can be.
[[nodiscard]] std::string format_loadout(const std::array<Store, kStations>& loadout);

// One kind of store (data/fm/stores/<name>.csv).
struct StoreData {
    double mass = 0.0;           // kg, without fuel
    double fuel_capacity = 0.0;  // kg
    double length = 0.0;         // m
    double diameter = 0.0;       // m
    double span = 0.0;           // m
    // Codename of the weapon this store launches (data/weapons), empty for a
    // tank. Only the text: fm does not depend on the weapons module, the
    // flight game resolves it at start-up.
    std::string weapon;
    // Drag area D/q over Mach, m2 (data/fm/estimated/store_drag_<name>.csv).
    Table1 drag;
};

struct F16StoresData {
    explicit F16StoresData(const std::filesystem::path& data_fm);
    F16StoresData() = default;

    std::array<StoreData, kStoreKinds> store{};
    // Centre of gravity of a store on each station, m from the 0.35 c
    // reference point, body axes (x forward, y right, z down). Index 0 is
    // station 1, the left wing tip.
    struct Position {
        double x = 0.0, y = 0.0, z = 0.0;
    };
    std::array<Position, kStations> station{};

    [[nodiscard]] const StoreData& operator[](Store s) const noexcept {
        return store[static_cast<std::size_t>(s)];
    }
};

struct StoresState;

// Drag area D/q of everything loaded, m2, and its first moment about the
// plane of symmetry (m3, positive when the drag sits on the right wing).
struct StoreDrag {
    double area = 0.0;
    double area_right = 0.0;
};
[[nodiscard]] StoreDrag store_drag(const F16StoresData& data, const StoresState& loaded,
                                   double mach) noexcept;

// What is loaded, and the fuel in each external tank: part of the aircraft
// state. Index 0 is station 1.
struct StoresState {
    std::array<Store, kStations> store{};
    std::array<double, kStations> fuel{};  // kg

    [[nodiscard]] double fuel_total() const noexcept {
        double sum = 0.0;
        for (const double f : fuel) {
            sum += f;
        }
        return sum;
    }
};

// Takes dm kg of fuel out of the external tanks, the same amount from every
// tank that has fuel left (assumption: the real transfer order is not in a
// public source). Returns what could not be taken (to come from the
// internal tanks).
[[nodiscard]] double burn_external(StoresState& s, double dm) noexcept;

}  // namespace viper::fm
