// How many g the F-16 can pull, measured in the flight model: what an AI pilot believes about its
// jet (data/ai/f16_load.csv).
//
// The FLCS gives up angle of attack for load factor, so the most g hang on the dynamic pressure
// by weight and hardly on anything else: Mach number, height, fuel and stores matter only through
// it. Up to Mach 1.05; faster the jet gives less than the table says.
#include "bench.hpp"

#include <viper/flight/manoeuvre.hpp>
#include <viper/fm/f16.hpp>
#include <viper/fm/f16_data.hpp>
#include <viper/fm/table.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <fstream>

namespace viper::ai_bench {

namespace {

constexpr std::array<double, 11> kPoints{0.03, 0.04, 0.06, 0.08, 0.10, 0.12,
                                         0.15, 0.18, 0.22, 0.30, 0.45};  // 1/m^2
constexpr double kNear = 0.04;  // a sample this close to a point, of its value, counts for it
constexpr double kMostMach = 1.05;
constexpr double kPull = 9.0;  // g, more than there is

using Loads = std::array<double, kPoints.size()>;

// The least that any height, speed, fuel and loadout gives at each point, once the pull is steady;
// kPull where none of them comes by.
Loads measure(const Options& o) {
    constexpr double kSteadyAt = 2.0;  // s
    constexpr double kEnd = 5.0;
    const auto data = fm::F16Data::load(o.data / "fm");
    const auto hands = flight::HandsData::load(o.data / "ai" / "f16_pilot.csv", *data->flcs);
    const sim::FlatGround ground{0.0};
    const fm::Atmosphere air;
    Loads least;
    least.fill(kPull);
    for (const char* loadout : {"-,-,-,-,-,-,-,-,-", kHeavy}) {
        for (const double fuel : {0.2, 0.9}) {
            for (const double height : {1500.0, 5000.0, 9000.0, 12000.0}) {
                for (const double mach : {0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0, 1.1}) {
                    fm::F16 jet{data};
                    jet.set_loadout(
                        fm::parse_loadout(loadout).value_or(decltype(flight::Spawn::loadout){}));
                    if (!jet.place_in_air(0.63, -2.0, height, 0.0,
                                          mach * fm::isa(height).sound_speed, air, fuel)) {
                        continue;
                    }
                    flight::Manoeuvre m;
                    m.upright = false;
                    m.load = kPull;
                    for (sim::Tick t = 0; sim::seconds(t) < kEnd; ++t) {
                        const fm::FlightData now = jet.flight_data(air);
                        const Frame frame = frame_of(
                            {.ecef = jet.state().position, .velocity = jet.state().velocity});
                        m.lift = sim::normalized(frame.right + frame.up * 0.12);  // a level turn
                        const flight::Stick stick =
                            flight::follow(m, hands, jet.state(), now, sim::kTickSeconds);
                        jet.step({.pitch = stick.pitch,
                                  .roll = stick.roll,
                                  .throttle = 1.0,
                                  .pitch_trim = stick.pitch_trim,
                                  .roll_trim = stick.roll_trim,
                                  .gear_down = false},
                                 ground, air);
                        if (sim::seconds(t) < kSteadyAt || now.mach > kMostMach) {
                            continue;
                        }
                        const double at = now.qbar / (now.mass * fm::kG0);
                        for (std::size_t i = 0; i < kPoints.size(); ++i) {
                            if (std::abs(at - kPoints[i]) < kNear * kPoints[i]) {
                                least[i] = std::min(least[i], now.nz);
                            }
                        }
                    }
                }
            }
        }
    }
    return least;
}

}  // namespace

bool load_table(const Options& o) {
    constexpr double kWithin = 0.05;  // of the load
    const fm::Table1 table = fm::load_table1(o.data / "ai" / "f16_load.csv");
    const Loads now = measure(o);
    std::printf("load table\n  %8s %6s %6s\n", "q/weight", "table", "now");
    bool ok = true;
    for (std::size_t i = 0; i < kPoints.size(); ++i) {
        std::printf("  %8.2f %6.2f %6.2f\n", kPoints[i], table(kPoints[i]), now[i]);
        ok &= check(std::abs(table(kPoints[i]) - now[i]) < kWithin * now[i],
                    "the flight model still gives these g; if not: viper_ai_bench --measure");
    }
    return ok;
}

bool write_load_table(const Options& o) {
    const std::filesystem::path file = o.data / "ai" / "f16_load.csv";
    const Loads loads = measure(o);
    if (!check(std::ranges::max(loads) < kPull, "every point was flown")) {
        return false;
    }
    std::ofstream out{file, std::ios::binary};
    out << "# f16_load: the most g the F-16 pulls for a while, by dynamic pressure over weight "
           "(1/m^2); the least of several heights, speeds, fuel states and loadouts up to Mach "
           "1.05. Written by viper_ai_bench --measure (tests/ai/load_table.cpp) from the flight "
           "model; do not edit.\n"
           "pressure_by_weight,value,page,status\n"
           "0,0,,measured\n";
    for (std::size_t i = 0; i < kPoints.size(); ++i) {
        out << std::format("{},{:.2f},,measured\n", kPoints[i], loads[i]);
    }
    out.flush();
    std::printf(out ? "wrote %s\n" : "cannot write %s\n", file.string().c_str());
    return static_cast<bool>(out);
}

}  // namespace viper::ai_bench
