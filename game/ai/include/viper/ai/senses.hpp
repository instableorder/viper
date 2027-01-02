// What an AI pilot knows of others, and how they come to know it. Tasks read `Known` and never the
// world: who wants to know more has to sense it here first.
//
// Eyes: an aircraft is seen if it looks large enough, if neither the ground nor the own jet hides
// it, and if the pilot has noticed it. Those of the same flight are noticed at once, also below the
// own jet: one knows where to look and dips a wing. In the dark only their lights are seen. Clouds
// hide nobody: the sim does not know them.
//
// Datalink: those of the same flight send where they are, every few seconds, until they are dead.
//
// What the flight tells each other is in implied_radio.hpp. Who sees one of them go down, or has
// heard nothing of them for as long as one remembers a contact, knows that they are down, and with
// that so does the whole flight.
//
// Eyes and datalink keep what they found in the jet's track table (sim/track.hpp), as the radar
// does. Known is made of it anew at each decision, with each aircraft once, from what was sensed
// last. What is seen at the moment is known exactly, the rest as it would be by now if it had flown
// straight on.
#pragma once

#include <viper/ai/implied_radio.hpp>
#include <viper/ai/motion.hpp>
#include <viper/core/pcg.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/ids.hpp>

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace viper::ai {

// Another aircraft, once, whatever it is known from.
struct Contact {
    sim::SimId who;
    Motion motion;
    bool seen = false;          // at this moment, by eye
    bool just_noticed = false;  // for the first time in a while
    bool enemy = false;         // of another side
    bool friendly = false;      // of the same flight
    // Seen shot down or crashed, or standing on the ground: nobody to follow.
    bool out = false;
    bool dead = false;  // seen shot down or crashed
};

struct Known {
    std::vector<Contact> aircraft;
    HeardOfFlight flight;
    Downed down{};        // of the flight
    Downed found_down{};  // the same, but found out at this moment and by themselves
    // From the tower, in a world with a runway.
    std::vector<Motion> near_field;  // the aircraft near the runway
    std::optional<Motion> before;    // who takes off before them
    int waiting = 0;                 // how many land before them, and have not begun the final

    [[nodiscard]] const Contact* find(sim::SimId who) const noexcept;
    // Null if nothing was heard of them.
    [[nodiscard]] const Said* said_by(sim::SimId who) const noexcept;
    // Known to be shot down or crashed.
    [[nodiscard]] bool is_down(sim::SimId who) const noexcept;
    // Somebody of the flight, by number: null if they are gone or not there.
    [[nodiscard]] const Contact* mate(int number) const noexcept;
};

// On the jet's entity, beside ai.Pilot.
struct Senses {
    static constexpr sim::ComponentId kComponentId = world::component::kSenses;
    static constexpr std::string_view kComponentName = "ai.Senses";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 3;  // 3: down

    core::Pcg32 notice;            // one draw for each look at somebody not noticed yet
    std::uint32_t next_track = 1;  // in the jet's track table
    HeardOfFlight heard;
    Downed down{};

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("notice", s.notice);
        v("next_track", s.next_track);
        for (auto& h : s.heard) {
            v("from", h.from);
            v("tick", h.tick);
            v("number", h.said.number);
            v("lands", h.said.lands);
            v("gear_down", h.said.gear_down);
            v("steerpoint", h.said.steerpoint);
            v("lat_deg", h.said.place.lat_deg);
            v("lon_deg", h.said.place.lon_deg);
            for (auto& down : h.said.down) {
                v("said_down", down);
            }
        }
        for (auto& down : s.down) {
            v("down", down);
        }
    }
};

struct SensesData {          // data/ai/f16_pilot.csv, the keys that begin with eyes_ and datalink_
    double side = 0.0;       // m, from where one sees an aircraft of `size` from the side,
    double nose = 0.0;       // and from ahead or behind
    double size = 0.0;       // m
    double watched = 0.0;    // so much farther one still sees whom one has noticed
    double lights = 0.0;     // m, a friend in the dark
    double dusk = 0.0;       // rad, the sun so far below the horizon: dark
    double down_nose = 0.0;  // rad below the jet's own plane that one sees ahead,
    double down_side = 0.0;  // to the side
    double down_tail = 0.0;  // and straight behind; negative: only what is above
    double notice = 0.0;     // s, to notice somebody near and ahead
    double remember = 0.0;   // s, what is no longer sensed, by eye or datalink
    double datalink = 0.0;   // s, from one report to the next

    static SensesData load(const std::map<std::string, double>& pilot);
};

// From how far away one sees an aircraft of this size, whose nose is `aspect` (rad) off the line to
// the eye. `daylight`: 0 in the dark to 1.
[[nodiscard]] double seen_from(double size, double aspect, bool friendly, double daylight,
                               const SensesData& d) noexcept;

// Whether the own jet hides what is in this direction, a unit vector in body axes.
[[nodiscard]] bool behind_own_jet(const sim::Vec3& body, const SensesData& d) noexcept;

}  // namespace viper::ai
