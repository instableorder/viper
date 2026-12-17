#include <viper/fm/f16_stores.hpp>
#include <viper/fm/table.hpp>

#include <algorithm>

namespace viper::fm {

F16StoresData::F16StoresData(const std::filesystem::path& data_fm) {
    const auto dir = data_fm / "stores";
    const auto read = [&](Store s, const char* file) {
        const auto k = load_constants(dir / file);
        StoreData& d = store[static_cast<std::size_t>(s)];
        d.mass = constant(k, "mass");
        d.fuel_capacity = constant(k, "fuel_capacity");
        d.length = constant(k, "length");
        d.diameter = constant(k, "diameter");
        d.span = constant(k, "span");
    };
    read(Store::kAim9, "aim9.csv");
    read(Store::kAim120, "aim120.csv");
    read(Store::kTank370, "tank370.csv");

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
