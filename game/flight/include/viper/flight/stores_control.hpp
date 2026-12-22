// Stores control (W06): the master arm switch, the selected station, the
// release interlocks and the ripple, as a saved component on the jet.
//
// What hangs on the jet is the flight model's (fm::StoresState); this is what
// the pilot has done about it. The release rule lives in F16Vehicle::release
// (f16_vehicle.cpp); the numbers it checks are here.
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/vec.hpp>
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
inline constexpr std::uint8_t kNoLock = 8;      // the weapon needs the rail seeker in Track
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

// The pre-launch (rail) seeker state (W10b P4): one per jet, the selected
// station's — the plan puts it with the stores control ("pre-launch seeker
// state lives in StoresControl"), but as a derived runtime cache, not saved
// fields: F16Vehicle recomputes it from the jet's state and the jet's
// Designation — on the Systems-due steps, at every release and on a snapshot
// load (review 160 m2/m6) — so a snapshot carries nothing here, the state
// hash does not see it and StoresControl::kVersion stays 1. It is
// not an ECS component; F16Vehicle holds one and Flight::view() copies the
// three display fields into JetView.
//
// Alive when its station is selected and armed and the station's weapon
// carries an infrared seeker — the only kind with a rail model (W10b P4; the
// other lock-before-launch kinds keep the release rule's designation gate
// until W13/W16 give them one, review 160 m1). The head's axis (axis) is
// slaved to the designated target while it is within the weapon's
// max_off_boresight of the jet's boresight and its category passes the
// weapon's target_categories mask (the in-flight candidate filter's own
// predicate, seeker.hpp — review 160 M1). With no valid designation inside
// that cone the seeker self-acquires (W10b P4b): it scans every other
// entity with Kinematics and Signature, keeps those inside the cone whose
// category the mask admits and that have line of sight, and slaves to the
// strongest lockable one. The lockability test is the in-flight seeker's —
// sensors::ir_signal (the jet as the sensor) strictly above the threshold
// the ground behind the source sets (sensors::ir_threshold) — without the
// in-flight state machine (a stable carrier and no flight time leave
// centroid, sun, Memory and re-acquisition nothing to do). The pick is named
// in target, like the designation: the release hands it to the round, which
// inherits Track on it (the in-flight field of view is far narrower than the
// slaving cone, so a round launched without a named target would never see
// one that far off the nose). locked is the Track the release rule asks
// for; signal and threshold are what the cockpit tone and symbol read;
// threshold is the weapon's plain sensitivity until a source has a signal,
// as the in-flight evaluation reports it.
struct RailSeeker {
    bool alive = false;   // the station is selected, armed and carries such a weapon
    bool locked = false;  // Track: the target is lockable now
    sim::SimId target{};  // the entity the head is on: the designation, or the
                          // self-acquisition's pick (invalid when none)
    sim::Vec3 axis{};     // where the head points, ECEF unit: boresight or the target
    double signal = 0.0;
    double threshold = 0.0;
    // Whether the target came from the self-acquisition scan rather than the
    // designation (W10b P5): the scan's hysteresis holds its own previous pick
    // (target) while it stays a valid lockable candidate, so two near-equal
    // sources cannot make the pick hop (review 163 m2). A designation lock is
    // the pilot's — not the scan's memory — and dropping the designation
    // releases the head to re-acquire on strength (the P4b priority test pins
    // that).
    bool from_scan = false;
};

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
