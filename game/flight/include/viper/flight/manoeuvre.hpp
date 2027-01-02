// What an AI pilot asks of its F-16, and the hands that do it: a lift direction, a load
// factor and a throttle become stick and throttle, as the HOTAS gives them.
//
// The lift direction is a direction in the world, square to the flight path, and not a bank angle:
// bank has no meaning straight up or down.
//
// An F-16 with this component is flown by it and does not hear the HOTAS; the one without is the
// player's. F16Vehicle follows it on every tick, however seldom it is written.
#pragma once

#include <viper/fm/f16.hpp>
#include <viper/fm/f16_flcs.hpp>
#include <viper/fm/table.hpp>
#include <viper/sim/ecs.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/ids.hpp>

#include <cstdint>
#include <filesystem>
#include <string_view>

namespace viper::flight {

// How the hands take a Manoeuvre: as a lift direction and a load factor, or, with the gear down and
// on the wheels, where the flight controls obey differently, as a bank and a climb rate or pitch.
enum class Way : std::uint8_t { Lift = 0, Runway = 1 };

struct Manoeuvre {
    static constexpr sim::ComponentId kComponentId = world::component::kManoeuvre;
    static constexpr std::string_view kComponentName = "flight.Manoeuvre";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 2;  // 2: way, and what Way::Runway needs

    sim::Vec3 lift{};       // ECEF, unit; what of it lies along the flight path does not count
    double load = 1.0;      // g along it
    double throttle = 0.0;  // as fm::Controls
    // Never on its back: the lift stays above the horizon, and the jet pushes over with less than
    // 1 g instead. False: the whole circle.
    bool upright = true;
    bool gear_down = false;
    bool speed_brake = false;
    Way way = Way::Lift;
    // Way::Runway: in the air `bank`, and `climb` or, if hold_pitch, `pitch`. On the wheels it
    // keeps the wings level and steers along a line.
    double bank = 0.0;   // rad, + right wing down
    double climb = 0.0;  // m/s
    double pitch = 0.0;  // rad
    bool hold_pitch = false;
    bool flare = false;      // firmer hands on `climb`
    double brake = 0.0;      // 0 to 1
    sim::Vec3 line_from{};   // ECEF, a point of the line
    sim::Vec3 line_along{};  // ECEF, unit
    // The hands' memory on the runway: stick, as fm::Controls.
    double held_pitch = 0.0;
    // The hands' memory: g to ask the jet for beyond `load`, so that it gives `load`.
    double held_load = 0.0;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("lift", s.lift);
        v("load", s.load);
        v("throttle", s.throttle);
        v("upright", s.upright);
        v("gear_down", s.gear_down);
        v("speed_brake", s.speed_brake);
        v("held_load", s.held_load);
        v("way", s.way);
        v("bank", s.bank);
        v("climb", s.climb);
        v("pitch", s.pitch);
        v("hold_pitch", s.hold_pitch);
        v("flare", s.flare);
        v("brake", s.brake);
        v("line_from", s.line_from);
        v("line_along", s.line_along);
        v("held_pitch", s.held_pitch);
    }
};

// How the hands move: data/ai/f16_pilot.csv, the keys that begin with stick_.
struct HandsData {
    double roll_gain = 0.0;       // deg/s of roll for each degree the lift is off
    double roll_rate = 0.0;       // deg/s, the most
    double roll_damping = 0.0;    // of the roll rate's error, near the wanted direction
    double calm_roll_gain = 0.0;  // the same when upright
    double calm_roll_rate = 0.0;
    double load_gain = 0.0;       // g more to ask the jet for, for each g of error
    double load_integral = 0.0;   // the same for each second of it
    double load_held_most = 0.0;  // g that the integral adds at most
    double alpha_limit = 0.0;     // deg: above it the integral no longer grows
    // Way::Runway; stick and pedals as fm::Controls, angles in degrees
    double runway_bank = 0.0;           // stick for each degree the bank is off
    double runway_wheels_bank = 0.0;    // the same on the wheels
    double runway_roll_damping = 0.0;   // for each deg/s of roll
    double runway_climb = 0.0;          // for each degree the flight path is off
    double runway_flare = 0.0;          // the same in the flare
    double runway_climb_hold = 0.0;     // for each m/s and second the climb rate is off
    double runway_held_most = 0.0;      // and no more than this
    double runway_forward = 0.0;        // the most stick forward
    double runway_aft = 0.0;            // and aft
    double runway_pitch = 0.0;          // for each degree the pitch is off
    double runway_pitch_damping = 0.0;  // for each deg/s of pitch
    double runway_across = 0.0;         // pedal for each metre beside the line
    double runway_track = 0.0;          // for each degree the track is off it
    double runway_heading = 0.0;        // for each degree the nose is off it
    fm::Table1 pitch_gradient;          // of the FLCS: what the stick's force asks for, N to g
    fm::Table1 roll_gradient;           // and N to deg/s

    // Throws std::runtime_error naming the key if one is missing.
    static HandsData load(const std::filesystem::path& csv, const fm::F16FlcsData& flcs);
};

struct Stick {
    double pitch = 0.0;  // force, as fm::Controls
    double roll = 0.0;
    double pitch_trim = 0.0;  // g
    double roll_trim = 0.0;   // deg/s
    double yaw = 0.0;         // pedals, as fm::Controls
};

// The load factor the hands pull while the lift is still `off` (rad) from where it should be.
[[nodiscard]] double load_while_rolling(double load, double off) noexcept;

// The stick for this tick. Changes only what the hands remember (m.held_*).
[[nodiscard]] Stick follow(Manoeuvre& m, const HandsData& hands, const fm::BodyState& jet,
                           const fm::FlightData& air, double dt) noexcept;

}  // namespace viper::flight
