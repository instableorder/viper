// One weapon type as the engine uses it (docs/plans/W04-weapon-definitions.md):
// the parameter blocks of params.hpp (Airframe, Motor, Guidance, Seeker, Fuze,
// Limits and the kind enums live there, because the loader fills them), plus
// the codename, the library index and a fingerprint of every loaded number.
#pragma once

#include <viper/weapons/params.hpp>

#include <cstdint>
#include <string>

namespace viper::weapons {

struct WeaponDefinition {
    std::string codename;
    std::uint16_t type = 0;  // index in the library (sorted codename order)
    Airframe airframe;
    Motor motor;
    Guidance guidance;
    Seeker seeker;
    Fuze fuze;
    Limits limits;
    std::uint64_t fingerprint = 0;  // hash of the codename and every loaded number
};

// The fingerprint of loaded parameters: FNV-1a (core::StateHasher) over the
// codename, every enum, every number (by IEEE bits) and every table (length,
// breakpoints, values). A new parameter must be added here with the loader.
[[nodiscard]] std::uint64_t fingerprint_of(const WeaponParams& params) noexcept;

// Builds a definition from loaded parameters (type is the library's to set).
[[nodiscard]] WeaponDefinition make_definition(WeaponParams params, std::uint16_t type);

}  // namespace viper::weapons
