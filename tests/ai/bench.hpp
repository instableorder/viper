// What the parts of viper_ai_bench share (ai_bench.cpp).
#pragma once

#include <viper/core/dmath.hpp>
#include <viper/fight/acmi_log.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/flight/flight.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <future>
#include <memory>
#include <string>
#include <vector>

namespace viper::ai_bench {

inline constexpr double kDegPerRad = 57.29577951308232;
inline constexpr double kKnots = 1852.0 / 3600.0;                                   // m/s
inline constexpr double kFeet = 0.3048;                                             // m
inline constexpr const char* kHeavy = "-,kestrel,-,tank370,-,tank370,-,kestrel,-";  // stores
inline constexpr sim::Tick kDecide = sim::kBaseRateHz / 10;  // as often as an AI pilot decides

struct Options {
    std::filesystem::path data = VIPER_DATA_DIR;
    std::string acmi;
    std::string flight;  // of the formations only those with this in their name; empty: all
};

// A world with the player's jet out of the way and room for others.
struct Range {
    sim::World world{20270101};
    fight::FlightWorld flying;
    std::unique_ptr<fight::AcmiLog> acmi;

    explicit Range(const Options& o, double wind_kt = 0.0, const sim::Ground* ground = nullptr,
                   double wind_from_deg = 270.0)
        : flying(world, o.data, ground) {
        flight::Spawn player;
        player.altitude = 9000.0;
        player.tas = 230.0;
        player.lat_deg = 37.5;
        player.wind_from_deg = wind_from_deg;
        player.wind_kt = wind_kt;
        flying.session.flight.populate(world, player);
        (void)flying.fight.populate(world);
    }

    void log_to(const std::string& file) {
        if (!file.empty()) {
            acmi = std::make_unique<fight::AcmiLog>(file, world, flying);
        }
    }

    void step() {
        world.step();
        if (acmi) {
            acmi->sample(world, flying, flying.session.flight.view(world));
        }
    }
};

inline bool check(bool ok, const std::string& what) {
    if (!ok) {
        std::printf("  FAIL %s\n", what.c_str());
    }
    return ok;
}

struct Frame {
    sim::Vec3 up;
    sim::Vec3 path;
    sim::Vec3 right;  // level, square to the path
};

inline Frame frame_of(const world::Kinematics& k) {
    const sim::geo::Geodetic at = sim::geo::to_geodetic(k.ecef);
    const sim::Vec3 up = -sim::geo::ned_frame(at.latitude, at.longitude).down;
    const sim::Vec3 path = sim::normalized(k.velocity);
    return {up, path, sim::normalized(sim::cross(path, up))};
}

// A ridge from west to east, 5,900 ft above the plain and 30 degrees steep.
class Ridge final : public sim::Ground {
public:
    static constexpr double kCrest = 36.9;  // deg north
    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
        up = -sim::geo::ned_frame(g.latitude, g.longitude).down;
        const double away =
            std::abs(g.latitude.si() * kDegPerRad - kCrest) * 60.0 * 1852.0 / 5000.0;
        const double slope = away < 1.0 ? core::dm::cos(away * core::dm::kHalfPi) : 0.0;
        return g.height.si() - (570.0 + 1800.0 * slope * slope);
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        constexpr int kSamples = 50;
        for (int i = 1; i < kSamples; ++i) {
            sim::Vec3 up;
            if (height_above(a + (b - a) * (static_cast<double>(i) / kSamples), up) < 0.0) {
                return false;
            }
        }
        return true;
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3&) const override {
        return sim::SurfaceKind::Bare;
    }
};

// What one flight has to say. The flights are independent: they fly at the same time and are
// printed in order.
struct Report {
    std::string text;
    bool ok = true;

    void check(bool good, const std::string& what) {
        if (!good) {
            text += "  FAIL " + what + "\n";
            ok = false;
        }
    }
};
using Reports = std::vector<std::future<Report>>;

inline bool wanted(const Options& o, const std::string& name) {
    return o.flight.empty() || name.find(o.flight) != std::string::npos;
}

// What they say, in order; false if a check failed or there was no flight.
inline bool print(Reports& reports) {
    bool ok = check(!reports.empty(), "--flight is part of no flight's name");
    for (std::future<Report>& flight : reports) {
        const Report report = flight.get();
        std::fputs(report.text.c_str(), stdout);
        ok &= report.ok;
    }
    return ok;
}

// The parts; each prints what it measured and returns whether its checks passed.

// The table data/ai/f16_load.csv against the flight model.
[[nodiscard]] bool load_table(const Options& o);
// The ground rule against pilots without sense (dives.cpp).
[[nodiscard]] bool all_dives(const Options& o);
// AI pilots on routes (routes.cpp).
[[nodiscard]] bool all_routes(const Options& o);
// Wingmen with a lead, and keeping apart (formations.cpp).
[[nodiscard]] bool all_formations(const Options& o);
// Taking off and landing (runways.cpp).
[[nodiscard]] bool all_runways(const Options& o);
// What pilots see, and what they do when they have lost their lead (senses.cpp).
[[nodiscard]] bool all_senses(const Options& o);
// Many pilots within sight of each other, over the real terrain: what they take of a tick. Part of
// `cost`, which runs alone: other tests would take time from it.
[[nodiscard]] bool cost_of_looking(const Options& o);
// Measures it anew and writes it. False if the file cannot be written.
[[nodiscard]] bool write_load_table(const Options& o);

}  // namespace viper::ai_bench
