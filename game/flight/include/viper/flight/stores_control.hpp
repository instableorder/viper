// Stores control (W06): the master arm switch, the selected station, the
// release interlocks and the ripple, as a saved component on the jet.
//
// What hangs on the jet is the flight model's (fm::StoresState); this is what
// the pilot has done about it. The release rule lives in F16Vehicle::release
// (f16_vehicle.cpp); the numbers it checks are here.
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/tick.hpp>
#include <viper/world/ids.hpp>

#include <cstdint>
#include <string_view>

namespace viper::flight {

// StoresControl::selected for "no station". Stations are 0..8 (station 1..9).
inline constexpr std::uint8_t kNoStation = 255;

// Why a release was refused (StoresControl::last_refusal, JetView::refusal).
// The numbers are part of the saved state: add at the end.
namespace refusal {
inline constexpr std::uint8_t kNone = 0;         // the last release went out (or none was tried)
inline constexpr std::uint8_t kSafe = 1;         // master arm is safe
inline constexpr std::uint8_t kNoSelection = 2;  // no station selected
inline constexpr std::uint8_t kEmpty = 3;        // nothing on the selected station
inline constexpr std::uint8_t kOnGround = 4;     // weight on wheels
inline constexpr std::uint8_t kTooSoon = 5;      // less than kMinReleaseTicks since the last one
inline constexpr std::uint8_t kNoWeapon = 6;  // the store launches nothing (a tank), or no armament
inline constexpr std::uint8_t kLoadFactor = 7;  // outside the launch load factor limits
inline constexpr std::uint8_t kNoLock = 8;      // the weapon needs a designated target
}  // namespace refusal

// The refusal code as a word, for logs and cues.
inline constexpr std::string_view refusal_name(std::uint8_t code) {
    switch (code) {
        case refusal::kNone: return "none";
        case refusal::kSafe: return "safe";
        case refusal::kNoSelection: return "no station selected";
        case refusal::kEmpty: return "station empty";
        case refusal::kOnGround: return "weight on wheels";
        case refusal::kTooSoon: return "too soon";
        case refusal::kNoWeapon: return "no weapon";
        case refusal::kLoadFactor: return "outside the launch load factor";
        case refusal::kNoLock: return "no lock";
        default: return "unknown";
    }
}

// Release interlocks. Placeholders: the weapon data has no launch limits yet
// (W10b brings the pre-launch seeker, W18 tunes).
inline constexpr std::uint32_t kMinReleaseTicks = sim::kBaseRateHz / 5;  // 0.2 s between releases
inline constexpr double kReleaseNzMin = 0.5;                             // g
inline constexpr double kReleaseNzMax = 4.0;                             // g
// Ripple: the interval between the stores of one press (never below the
// minimum interval, which the release rule enforces for every release).
inline constexpr std::uint32_t kRippleTicks = sim::kBaseRateHz / 4;  // 0.25 s

// Component 18, Saved, on the jet entity.
struct StoresControl {
    static constexpr sim::ComponentId kComponentId = world::component::kStoresControl;
    static constexpr std::string_view kComponentName = "flight.StoresControl";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    std::uint8_t master_arm = 0;          // 0 safe, 1 armed
    std::uint8_t selected = kNoStation;   // station index 0..8, 255 none
    std::uint32_t last_release_tick = 0;  // world tick (mod 2^32) of the last release
    // Not in the plan's struct: why the last attempt was refused, for a
    // cockpit cue and for tests. A saved field, so a snapshot or a replay
    // shows the same cue as the live run. Deliberately sticky: it stays until
    // the next successful release (arming, selecting and trigger-up do not
    // clear it); whoever consumes it (a cockpit cue) may clear it on their
    // side.
    std::uint8_t last_refusal = refusal::kNone;
    std::uint8_t ripple_count = 0;      // stores still to go in this press (after the one just out)
    std::uint32_t ripple_interval = 0;  // ticks between them
    std::uint32_t ripple_next_tick = 0;  // world tick (mod 2^32) of the next one

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("master_arm", s.master_arm);
        v("selected", s.selected);
        v("last_release_tick", s.last_release_tick);
        v("last_refusal", s.last_refusal);
        v("ripple_count", s.ripple_count);
        v("ripple_interval", s.ripple_interval);
        v("ripple_next_tick", s.ripple_next_tick);
    }
};

}  // namespace viper::flight
