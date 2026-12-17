// Everything about the F-16 that never changes in flight: the aerodynamic
// tables, control-system gains and schedules, engine deck, landing gear and
// mass constants of data/fm. Read once and shared, read-only, by every F16
// built from it, so a second aircraft costs only its own state.
#pragma once

#include <viper/fm/f16_aero.hpp>
#include <viper/fm/f16_engine.hpp>
#include <viper/fm/f16_flcs.hpp>
#include <viper/fm/f16_stores.hpp>

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>

namespace viper::fm {

// Landing gear (data/fm/estimated/f16_gear.csv).
struct F16GearData {
    struct Wheel {
        double x, y, z;  // m from the reference point, body axes
        double k, c;     // strut spring N/m and damper N s/m
        bool braked;
        bool steered;
    };
    std::array<Wheel, 3> wheels{};  // nose, left main, right main
    double stroke = 0.3;            // m
    double mu_roll = 0.02, mu_brake = 0.45, mu_side = 0.6;
    double slip = 0.3;      // m/s, speed at which tyre friction saturates
    double nws_max = 32.0;  // deg
    double transit = 4.0;   // s, gear retraction
};

// Mass, centre of gravity and inertia constants
// (data/fm/estimated/f16_block50_mass.csv, TP-1538 Table I).
struct F16MassData {
    double empty_mass = 0.0;                            // kg, with pilot
    double fuel_max = 0.0;                              // kg internal
    double ref_mass = 0.0;                              // kg, mass the Table I inertias belong to
    double cg_full = 0.35, cg_empty = 0.36;             // fraction of mac
    double ixx = 0.0, iyy = 0.0, izz = 0.0, ixz = 0.0;  // kg m^2 at ref_mass
};

struct F16Data {
    // Reads data_fm (the data/fm directory). Throws like the loaders do if
    // a file or a value is missing.
    [[nodiscard]] static std::shared_ptr<const F16Data> load(const std::filesystem::path& data_fm);

    std::shared_ptr<const F16Aero> aero;
    std::shared_ptr<const F16FlcsData> flcs;
    std::shared_ptr<const F16EngineData> engine;
    F16GearData gear;
    F16MassData mass;
    F16StoresData stores;
    // FNV-1a over the name and contents of every CSV under data_fm (line
    // endings ignored): two builds with the same fingerprint fly the same
    // data, so a saved state can say which data it belongs to.
    std::uint64_t fingerprint = 0;
};

}  // namespace viper::fm
