#include <viper/fm/f16_stores.hpp>
#include <viper/fm/table.hpp>

#include <algorithm>
#include <array>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>

namespace viper::fm {

F16StoresData::F16StoresData(const std::filesystem::path& data_fm) {
    const auto dir = data_fm / "stores";
    const auto read = [&](Store s) {
        const std::string name{store_name(s)};
        const auto k = load_constants(dir / (name + ".csv"));
        StoreData& d = store[static_cast<std::size_t>(s)];
        d.mass = constant(k, "mass");
        d.fuel_capacity = constant(k, "fuel_capacity");
        d.length = constant(k, "length");
        d.diameter = constant(k, "diameter");
        d.span = constant(k, "span");
        const auto text = load_text(dir / (name + ".csv"));
        const auto w = text.find("weapon");
        if (w == text.end()) {
            throw std::runtime_error((dir / (name + ".csv")).generic_string() +
                                     ": no 'weapon' row (unit text; empty for a tank)");
        }
        d.weapon = w->second;
        d.drag = load_table1(data_fm / "estimated" / ("store_drag_" + name + ".csv"));
    };
    read(Store::kKestrel);
    read(Store::kMerlin);
    read(Store::kTank370);

    const auto k = load_constants(dir / "stations.csv");
    const double x = constant(k, "x_store");
    const double y[] = {constant(k, "y_tip"), constant(k, "y_outboard"), constant(k, "y_mid"),
                        constant(k, "y_inboard")};
    const double z_wing = constant(k, "z_wing");
    for (std::size_t i = 0; i < 4; ++i) {
        const double z = i == 0 ? constant(k, "z_tip") : z_wing;
        station[i] = {x, -y[i], z};     // stations 1 to 4, left wing
        station[8 - i] = {x, y[i], z};  // stations 9 to 6, right wing
    }
    station[4] = {x, 0.0, constant(k, "z_centre")};
}

std::string_view store_name(Store store) noexcept {
    constexpr std::array<std::string_view, kStoreKinds> kNames{"none", "kestrel", "merlin",
                                                               "tank370"};
    static_assert(!kNames.back().empty());  // one for each kind
    return kNames[static_cast<std::size_t>(store)];
}

bool can_carry(std::size_t station, Store store) noexcept {
    switch (store) {
        case Store::kNone: return station < kStations;
        case Store::kKestrel:
        case Store::kMerlin: return station <= 2 || (station >= 6 && station < kStations);
        case Store::kTank370: return station == 3 || station == 5;
        case Store::kCount: break;
    }
    return false;
}

std::optional<std::array<Store, kStations>> parse_loadout(std::string_view text) {
    std::array<Store, kStations> out{};
    for (std::size_t i = 0; i < kStations; ++i) {
        const std::size_t comma = text.find(',');
        if ((comma == std::string_view::npos) != (i + 1 == kStations)) {
            return std::nullopt;  // not nine names
        }
        const std::string_view name = text.substr(0, comma);
        text.remove_prefix(comma == std::string_view::npos ? text.size() : comma + 1);
        const std::string_view wanted = name == "-" ? store_name(Store::kNone) : name;
        bool found = false;
        for (std::size_t k = 0; k < kStoreKinds; ++k) {
            const auto store = static_cast<Store>(k);
            if (store_name(store) == wanted && can_carry(i, store)) {
                out[i] = store;
                found = true;
            }
        }
        if (!found) {
            return std::nullopt;
        }
    }
    return out;
}

std::string format_loadout(const std::array<Store, kStations>& loadout) {
    std::string text;
    for (const Store store : loadout) {
        text += text.empty() ? "" : ",";
        text += store == Store::kNone ? "-" : store_name(store);
    }
    return text;
}

StoreDrag store_drag(const F16StoresData& data, const StoresState& loaded, double mach) noexcept {
    StoreDrag out;
    for (std::size_t i = 0; i < kStations; ++i) {
        if (loaded.store[i] == Store::kNone) {
            continue;
        }
        const double area = data[loaded.store[i]].drag(mach);
        out.area += area;
        out.area_right += area * data.station[i].y;
    }
    return out;
}

double burn_external(StoresState& s, double dm) noexcept {
    // Equal shares from the tanks that still have fuel; a tank that runs dry
    // within the step leaves its rest to the next pass.
    for (int pass = 0; pass < 2 && dm > 0.0; ++pass) {
        int tanks = 0;
        for (const double f : s.fuel) {
            tanks += f > 0.0 ? 1 : 0;
        }
        if (tanks == 0) {
            break;
        }
        const double share = dm / tanks;
        for (double& f : s.fuel) {
            if (f > 0.0) {
                const double take = std::min(f, share);
                f -= take;
                dm -= take;
            }
        }
    }
    return std::max(dm, 0.0);
}

}  // namespace viper::fm
