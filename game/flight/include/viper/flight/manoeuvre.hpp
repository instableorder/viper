// What an AI pilot asks of its F-16, and the hands that do it: a lift direction, a load
// factor and a throttle become stick and throttle, as the HOTAS gives them.
//
// The lift direction is a direction in the world, at right angles to the flight path, and not a
// bank angle: bank has no meaning straight up or down, and a fight goes there.
//
// An F-16 with this component is flown by the AI and does not hear the HOTAS; the one without is
// the player's. Whoever decides writes it, as often as it likes; F16Vehicle follows it on every
// tick.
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

struct Manoeuvre {
    static constexpr sim::ComponentId kComponentId = world::component::kManoeuvre;
    static constexpr std::string_view kComponentName = "flight.Manoeuvre";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    sim::Vec3 lift{};       // ECEF, unit; what of it lies along the flight path does not count
    double load = 1.0;      // g along it
    double throttle = 0.0;  // as fm::Controls
    // Never on its back: the lift stays above the horizon, and the jet pushes over with less than
    // 1 g instead. Without it the whole circle is used, as a fight needs.
    bool upright = true;
    bool gear_down = false;
    bool speed_brake = false;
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
    fm::Table1 pitch_gradient;    // of the FLCS: what the stick's force asks for, N to g
    fm::Table1 roll_gradient;     // and N to deg/s

    // Throws std::runtime_error naming the key if one is missing.
    static HandsData load(const std::filesystem::path& csv, const fm::F16FlcsData& flcs);
};

struct Stick {
    double pitch = 0.0;  // force, as fm::Controls
    double roll = 0.0;
    double pitch_trim = 0.0;  // g
    double roll_trim = 0.0;   // deg/s
};

// The load factor the hands pull while the lift is still `off` (rad) from where it should be.
[[nodiscard]] double load_while_rolling(double load, double off) noexcept;

// The stick for this tick. Changes only m.held_load.
[[nodiscard]] Stick follow(Manoeuvre& m, const HandsData& hands, const fm::BodyState& jet,
                           const fm::FlightData& air, double dt) noexcept;

}  // namespace viper::flight
