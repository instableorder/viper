// The composition root: builds a world from the game modules. Apps and tests
// construct a Session instead of a bare Flight, for every world, also for one
// about to load a snapshot or replay a recording.
//
// Components and systems are registered in a fixed order: world first
// (components, commands), then flight, whose systems run in registration
// order within a rate group, then the munitions (W06): they step after the
// jet, so a store a ripple spawns inside the jet's step is stepped in its
// spawn tick, like one a command spawns. world.decoys steps after the vehicles
// that dispense them and before the munitions. The seeker system (W10) comes
// before the guidance system: weapons.seekers writes MunitionSeeker at 100 Hz
// (the Systems group) and weapons.guidance reads it at 400 Hz (Physics), and
// the Systems group runs before Physics, so a track the seekers write on a
// tick is the one guidance reads in that same tick; the declaration order
// reads like that data flow. The guidance system (W09) comes between the
// seekers and the munitions: weapons.guidance runs before weapons.dynamics,
// so the command it writes is the one the dynamics system reads in the same
// tick. The fuze system (W11) is last: weapons.fuze runs after weapons.dynamics
// (it finishes the ground contact the dynamics defers to it) and after the
// movers of everything it tests (the flight; later the drones and sites), since
// it recovers each entity's start-of-tick position from its end-of-tick one
// and a mover that stepped after it would be a tick behind. Later modules
// (targets, sites) are added BEFORE the fuze member, in the order that keeps
// seekers reading the positions of the previous tick and munitions stepping
// after their targets.
//
// The session owns what the weapons need for the world's lifetime: the weapon
// library (the constructor throws if data/weapons is missing) and the
// presentation event buffer. It connects the jet to both (Flight::arm), so
// every world, also one that only loads a snapshot, has them.
#pragma once

#include <viper/flight/flight.hpp>
#include <viper/sim/console.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/threats/threat_feed.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/weapons/seeker.hpp>
#include <viper/weapons/support.hpp>
#include <viper/world/decoys.hpp>
#include <viper/world/environment.hpp>

#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <vector>

namespace viper::session {

struct Session {
    // `data` is the data directory; `ground` the terrain service, or null
    // for the flat plane at the spawn elevation (flight.use_ground can still
    // change it before populate). The ground must outlive the session.
    // `replace` is Flight::arm's store -> weapon override: test and tool
    // setup the recordings do not carry (the apps pass none). Throws if the
    // weapon library cannot be loaded, a store names a weapon it lacks, or
    // `replace` has a bad entry.
    Session(sim::World& world, const std::filesystem::path& data, const sim::Ground* ground,
            std::span<const flight::StoreWeapon> replace = {});
    // Non-copyable and non-movable (declaring the copy operations suppresses
    // the moves): the session owns the weapon library and the event buffer,
    // and the vehicle holds pointers into both (Flight::arm stores &library
    // and &events); moving the session would dangle them.
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;

    // Every entity to show: the flight's vehicles, the decoys and the munitions
    // (kind world::kMunitionBase + type), sorted by id.
    [[nodiscard]] std::vector<sim::EntityPose> entities(const sim::World& world) const;

    // What the tick just stepped publishes: entities, the jet's view and the
    // events of ticks up to world.tick() drained from the buffer (once). Call
    // it once per tick after the step, from whoever publishes; the consumer
    // checks PresentationBuffer::events_lost for its own gaps.
    [[nodiscard]] sim::Published<flight::JetView> published(const sim::World& world);
    // Only the events (a publisher with no poses to build, a headless run):
    // appended to `out`, in drain order. Both log when the buffer has
    // overflowed (EventBuffer::dropped), once per growth.
    void drain_events(const sim::World& world, std::vector<sim::PresentationEvent>& out);

    // Forget pending events: after a load or restart, with a reset of the
    // presentation buffer (load_snapshot does it itself).
    void clear_events() noexcept { events.clear(); }

    // sim::load_snapshot that also refuses a snapshot saved with another
    // weapon library, with the reason (a snapshot from
    // before the stores' controls says which component version it has). A
    // refusal leaves the world as it was; a load clears the events.
    [[nodiscard]] sim::LoadResult load_snapshot(sim::World& world,
                                                std::span<const std::uint8_t> bytes);
    [[nodiscard]] sim::LoadResult load_snapshot_file(sim::World& world,
                                                     const std::filesystem::path& path);

    // Console commands for the stores (they submit the same commands the
    // controls do, so a recording holds them): arm on|off, station N|next,
    // release [COUNT]|up. The
    // headless script and the app's console use them.
    void add_console_commands(sim::Console& console, sim::World& world);

    world::Environment environment;
    weapons::WeaponLibrary library;
    sim::EventBuffer events;
    flight::Flight flight;
    world::DecoySystem decoys;               // after flight: decoys step after the dispensers
    weapons::SeekerSystem seekers;           // before guidance: seekers write, guidance reads
    weapons::LauncherSupportSystem support;  // after seekers, before guidance (within Systems)
    threats::ThreatFeed threat_feed;         // after support (radar.scan registers later)
    weapons::GuidanceSystem guidance;        // before munitions: weapons.guidance first
    weapons::MunitionSystem munitions;       // after flight: see the order above
    // Targets and sites (movers of anything the fuze tests) are added ABOVE
    // the fuze, as they are built: the fuze must stay the last mover-reading
    // system of the Physics group (test_fuze checks the order).
    weapons::FuzeSystem fuze;  // after munitions and after whatever moves the candidates

private:
    std::uint64_t dropped_logged_ = 0;
};

// weapons.reload for the apps: loads data/weapons again and reports what it
// holds. It swaps nothing into a running world: a world's library is fixed
// when its session is built (snapshots and recordings carry its fingerprint),
// so a reload only tells whether the data on disk is the one the world runs
// (`running`, null in a world without a session) and that a restart is needed.
// Failures are reported in the output, not thrown.
void weapons_reload(const std::filesystem::path& data, const weapons::WeaponLibrary* running,
                    sim::Console::Output& out);

}  // namespace viper::session
