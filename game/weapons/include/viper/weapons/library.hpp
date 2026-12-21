// The weapon library: every directory of data/weapons loaded into a
// WeaponDefinition, numbered in sorted directory-name order, so adding a
// weapon can shift the numbers. Snapshots therefore carry the library
// fingerprint (WeaponsData) and are refused when it differs.
//
// Failure behaviour, all of it exceptions or nullopt, never a default:
//   * the constructor throws std::runtime_error (naming file and key, from
//     the loader) if the directory is missing, holds no weapon, or any weapon
//     fails to load;
//   * operator[] throws std::out_of_range for a type index >= size();
//   * find() returns std::nullopt for an unknown codename.
#pragma once

#include <viper/sim/command.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/weapons/definition.hpp>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string_view>
#include <vector>

namespace viper::weapons {

class WeaponLibrary {
public:
    // Loads every subdirectory of `data_weapons` (plain files, such as the
    // README, are ignored).
    explicit WeaponLibrary(const std::filesystem::path& data_weapons);

    [[nodiscard]] const WeaponDefinition& operator[](std::uint16_t type) const;
    [[nodiscard]] std::optional<std::uint16_t> find(std::string_view codename) const;
    [[nodiscard]] std::size_t size() const noexcept { return defs_.size(); }
    // Over the definitions' fingerprints in type order, and their count.
    [[nodiscard]] std::uint64_t fingerprint() const noexcept { return fingerprint_; }

private:
    std::vector<WeaponDefinition> defs_;  // sorted by codename
    std::uint64_t fingerprint_ = 0;
};

// Singleton, Saved: the fingerprint of the library the world was built with.
// Component id 36 is world::component::kWeaponsData (game/world/ids.hpp
// reserves 32-39 for weapons and nothing else uses 36).
struct WeaponsData {
    static constexpr sim::ComponentId kComponentId = 36;
    static constexpr std::string_view kComponentName = "weapons.WeaponsData";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::uint64_t fingerprint = 0;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("fingerprint", s.fingerprint);
    }
};

// Register the weapons' saved components with a world's ECS: WeaponsData and
// MunitionBody (munition.hpp), plus MunitionGuidance, MunitionSeeker, MunitionFuze and DamageLog.
// Registering twice is fine. Flight::arm and the MunitionSystem constructor both call it, so a
// world that can spawn a round can also save and load one.
void register_components(sim::Ecs& ecs);

// Create the WeaponsData singleton if the world has none, and set its
// fingerprint to the library's. Returns its entity.
sim::Entity ensure_weapons_data(sim::Ecs& ecs, const WeaponLibrary& library);

// load_snapshot (sim/snapshot.hpp) that also refuses a snapshot saved with a
// different weapon library: the snapshot's WeaponsData must exist and carry
// library.fingerprint(). On refusal (or any load error) the world is put back
// as it was before the call and the result has ok == false. An exception from
// the snapshot machinery is reported as a load error the same way, after the
// restore; if the restore itself fails, the process aborts, because the world
// can no longer be trusted.
[[nodiscard]] sim::LoadResult load_snapshot_checked(sim::World& world,
                                                    std::span<const std::uint8_t> bytes,
                                                    const WeaponLibrary& library);

}  // namespace viper::weapons
