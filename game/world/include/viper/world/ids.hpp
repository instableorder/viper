// Id allocation for the combat modules: one place, so two modules never take
// the same number. Component ids 8 to 15 belong to the testbed; the ECS holds
// 64 (ecs.hpp), and 60 to 63 are free until the component space is widened.
#pragma once

#include <viper/sim/command.hpp>
#include <viper/sim/ecs.hpp>

#include <cstdint>

namespace viper::world {

namespace component {
// flight 16-23
inline constexpr sim::ComponentId kPilotControls = 16;
inline constexpr sim::ComponentId kFmState = 17;
inline constexpr sim::ComponentId kStoresControl = 18;
inline constexpr sim::ComponentId kDispenser = 19;
inline constexpr sim::ComponentId kManoeuvre = 20;
inline constexpr sim::ComponentId kCrashed = 21;
// world 24-31
inline constexpr sim::ComponentId kKinematics = 24;
inline constexpr sim::ComponentId kSignature = 25;
inline constexpr sim::ComponentId kEmitter = 26;
inline constexpr sim::ComponentId kDesignation = 27;
inline constexpr sim::ComponentId kHealth = 28;
inline constexpr sim::ComponentId kClock = 29;
inline constexpr sim::ComponentId kDecoy = 30;
inline constexpr sim::ComponentId kRunway = 31;
// weapons 32-39
inline constexpr sim::ComponentId kMunitionBody = 32;
inline constexpr sim::ComponentId kMunitionGuidance = 33;
inline constexpr sim::ComponentId kMunitionSeeker = 34;
inline constexpr sim::ComponentId kMunitionFuze = 35;
inline constexpr sim::ComponentId kWeaponsData = 36;
inline constexpr sim::ComponentId kDamageLog = 37;  // the fuze's ring of damage events (W11)
// 38: the munition's per-tick telemetry counters (W08 P4). 39 stays free:
// component ids are append-only — never reuse or renumber a released id.
inline constexpr sim::ComponentId kMunitionDebug = 38;
// targets 40-43
inline constexpr sim::ComponentId kDrone = 40;
// sites 44-47
inline constexpr sim::ComponentId kSite = 44;
// avionics 48-51 (the track table is the engine's, id 1)
inline constexpr sim::ComponentId kRadarState = 48;
inline constexpr sim::ComponentId kNavigation = 49;
// ai 52-55 (the L1 bandit, flight/bandit.hpp; the pilots, ai/pilot.hpp and formation.hpp)
inline constexpr sim::ComponentId kBandit = 52;
inline constexpr sim::ComponentId kBanditAi = 53;
inline constexpr sim::ComponentId kPilot = 54;
inline constexpr sim::ComponentId kFollowing = 55;
// ai again, 56-59
inline constexpr sim::ComponentId kSenses = 56;
inline constexpr sim::ComponentId kRadio = 57;
}  // namespace component

// Game command types are kFirstGameCommand plus an offset. Flight owns
// +16 to +31 (+16 axis, +17 action, +18 master arm, +19 select station,
// +20 release, +21 dispense); the world module takes +32 to +39, avionics +64 to
// +71 (+64 radar, avionics/radar.hpp).
namespace command {
inline constexpr sim::CommandType kSetEpoch = sim::kFirstGameCommand + 32;  // value = epoch_days
// The steerpoint the jet guides to: target one of steerpoint::k*.
inline constexpr sim::CommandType kSteerpoint = sim::kFirstGameCommand + 65;
namespace steerpoint {
inline constexpr std::uint32_t kNext = 0;      // after the last one the first
inline constexpr std::uint32_t kPrevious = 1;  // before the first one the last
inline constexpr std::uint32_t kNumber = 2;    // the one of this number: value, from 1
}  // namespace steerpoint
}  // namespace command

// Entity kinds (sim::EntityPose::kind); munitions are 100 plus their type.
namespace kind {
inline constexpr std::uint32_t kJet = 1;
inline constexpr std::uint32_t kDrone = 2;
inline constexpr std::uint32_t kBandit = 3;  // the L1 AI fighter (flight/bandit.hpp)
inline constexpr std::uint32_t kSite = 10;
inline constexpr std::uint32_t kFlare = 20;
inline constexpr std::uint32_t kChaff = 21;
inline constexpr std::uint32_t kMunitionBase = 100;
}  // namespace kind

// RNG purposes (World::make_stream): one constant per consumer, added here
// together with the consumer.
namespace rng {
inline constexpr std::uint64_t kPurposeMunition = 0x4D554E49;  // weapons: a munition's stream
inline constexpr std::uint64_t kPurposeNotice = 0x45594553;    // ai: what a pilot notices
}  // namespace rng

}  // namespace viper::world
