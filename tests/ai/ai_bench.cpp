// viper_ai_bench: AI pilots fly the F-16 without a window. Prints what they did as numbers,
// checks it, and writes Tacview files to look at (PREFIX before their names).
//
//   viper_ai_bench [--data DIR] [--acmi PREFIX]
//
// manoeuvres: what F16Vehicle makes of a Manoeuvre, without anything that decides: a break turn,
// a slice, a loop and reversals, at three speeds, twelve jets in one world.
// calm: an AI pilot holds a track, an altitude and a speed, turns by 90 degrees, climbs by
// 3,300 ft, in calm air and with a wind from the side.
// cost: what 16 of them take of a tick.
//
// Exit code 0 when every check passes, 1 otherwise.
#include <viper/ai/pilot.hpp>
#include <viper/core/dmath.hpp>
#include <viper/fight/acmi_log.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/flight/flight.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace {

namespace ai = viper::ai;
namespace sim = viper::sim;
namespace flight = viper::flight;
namespace fight = viper::fight;
namespace world = viper::world;
namespace dm = viper::core::dm;

constexpr double kDegPerRad = 57.29577951308232;
constexpr double kKnots = 1852.0 / 3600.0;
constexpr sim::Tick kDecide = sim::kBaseRateHz / 10;  // as often as an AI pilot decides

struct Options {
    std::filesystem::path data = VIPER_DATA_DIR;
    std::string acmi;
};

// A world with the player's jet out of the way and room for others.
struct Range {
    sim::World world{20270101};
    fight::FlightWorld flying;
    std::unique_ptr<fight::AcmiLog> acmi;

    explicit Range(const Options& o, double wind_kt = 0.0) : flying(world, o.data, nullptr) {
        flight::Spawn player;
        player.altitude = 9000.0;
        player.tas = 230.0;
        player.lat_deg = 37.5;
        player.wind_from_deg = 270.0;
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

bool check(bool ok, const std::string& what) {
    if (!ok) {
        std::printf("  FAIL %s\n", what.c_str());
    }
    return ok;
}

// --- manoeuvres ----------------------------------------------------------------

enum class Figure : std::uint8_t { Break, Slice, Loop, Reversals };
constexpr std::array<const char*, 4> kFigureNames{"break turn", "slice", "loop", "reversals"};

struct Frame {
    sim::Vec3 up;
    sim::Vec3 path;
    sim::Vec3 right;  // level, square to the path
};

Frame frame_of(const world::Kinematics& k) {
    const sim::geo::Geodetic at = sim::geo::to_geodetic(k.ecef);
    const sim::Vec3 up = -sim::geo::ned_frame(at.latitude, at.longitude).down;
    const sim::Vec3 path = sim::normalized(k.velocity);
    return {up, path, sim::normalized(sim::cross(path, up))};
}

// What a figure asks for at `seconds`; `start` is the frame it began in.
sim::Vec3 lift_of(Figure figure, double seconds, const Frame& now, const Frame& start) {
    switch (figure) {
        case Figure::Break: return now.right * 0.99 + now.up * 0.14;
        case Figure::Slice:  // rolled to 150 degrees, until it dives steeply
            return sim::dot(now.path, now.up) < -0.6 ? now.right : now.right * 0.5 - now.up * 0.87;
        case Figure::Loop: return sim::cross(start.right, now.path);
        case Figure::Reversals:
            return now.right * (static_cast<int>(seconds / 2.0) % 2 == 0 ? 1.0 : -1.0) +
                   now.up * 0.25;
    }
    return now.up;
}

bool manoeuvres(const Options& o) {
    constexpr double kLiftWithin = 10.0;     // deg
    constexpr double kLiftAfter = 1.5;       // s
    constexpr double kLoadWithin = 0.9;      // of what was asked
    constexpr double kLoadAfter = 2.5;       // s
    constexpr double kSliceLoadAfter = 3.0;  // s: it rolls almost onto its back first
    constexpr double kSteadyAfter = 4.0;     // s
    constexpr double kLiftStrays = 5.0;      // deg
    constexpr double kSeconds = 12.0;
    struct Speed {
        double knots, load;  // and what the jet can pull there
    };
    constexpr std::array<Speed, 3> kSpeeds{{{290.0, 3.0}, {410.0, 5.0}, {525.0, 7.0}}};

    Range range(o);
    sim::Ecs& ecs = range.world.ecs();
    struct Row {
        Figure figure;
        Speed speed;
        sim::Entity jet;
        Frame start;
        double lift_there = -1.0, load_there = -1.0;  // s
        double load_most = 0.0, turned = 0.0;
        double off_later = 0.0;  // deg, farthest the lift strays once the turn is steady
        sim::Vec3 last_path;
    };
    std::vector<Row> rows;
    for (const Speed& speed : kSpeeds) {
        for (std::size_t f = 0; f < kFigureNames.size(); ++f) {
            flight::Spawn spawn;
            spawn.lat_deg = 36.3 + 0.1 * static_cast<double>(f);
            spawn.lon_deg = -115.5 + 0.1 * static_cast<double>(rows.size() / kFigureNames.size());
            spawn.heading_deg = 0.0;
            spawn.altitude = 5000.0;
            spawn.tas = speed.knots * kKnots;
            spawn.fuel_fraction = 0.5;
            const sim::Entity jet = range.flying.session.flight.spawn_ai(range.world, spawn);
            ecs.get<flight::Manoeuvre>(jet).upright = false;
            const Frame start = frame_of(ecs.get<world::Kinematics>(jet));
            rows.push_back({.figure = static_cast<Figure>(f),
                            .speed = speed,
                            .jet = jet,
                            .start = start,
                            .last_path = start.path});
        }
    }
    range.log_to(o.acmi.empty() ? "" : o.acmi + "manoeuvres.acmi");

    for (sim::Tick t = 0; t < static_cast<sim::Tick>(kSeconds * sim::kBaseRateHz); ++t) {
        const double seconds = sim::seconds(t);
        for (Row& r : rows) {
            const world::Kinematics& k = ecs.get<world::Kinematics>(r.jet);
            const Frame now = frame_of(k);
            flight::Manoeuvre& m = ecs.get<flight::Manoeuvre>(r.jet);
            if (t % kDecide == 0) {
                m.lift = sim::normalized(lift_of(r.figure, seconds, now, r.start));
                m.load = r.speed.load;
                m.throttle = 1.0;
            }
            const auto square = [&](const sim::Vec3& v) {
                return sim::normalized(v - now.path * sim::dot(v, now.path));
            };
            const sim::Vec3 lift = square(sim::rotate(k.attitude, {0.0, 0.0, -1.0}));
            const double off = dm::acos(std::clamp(sim::dot(lift, square(m.lift)), -1.0, 1.0));
            // What the lift adds to gravity, as the accelerometer feels it.
            const double load = sim::dot(k.acceleration / viper::fm::kG0 + now.up, lift);
            if (r.lift_there < 0.0 && off * kDegPerRad < kLiftWithin) {
                r.lift_there = seconds;
            }
            if (r.load_there < 0.0 && load > kLoadWithin * r.speed.load) {
                r.load_there = seconds;
            }
            r.load_most = std::max(r.load_most, load);
            if (seconds > kSteadyAfter) {
                r.off_later = std::max(r.off_later, off * kDegPerRad);
            }
            r.turned += dm::acos(std::clamp(sim::dot(now.path, r.last_path), -1.0, 1.0));
            r.last_path = now.path;
        }
        range.step();
    }

    bool ok = true;
    std::printf("manoeuvres, from 16,400 ft\n  %-11s %5s  %9s %9s %7s %7s\n", "", "KTAS", "lift s",
                "load s", "most g", "turned");
    for (const Row& r : rows) {
        const std::string name = kFigureNames[static_cast<std::size_t>(r.figure)];
        std::printf("  %-11s %5.0f  %9.2f %9.2f %7.1f %7.0f\n", name.c_str(), r.speed.knots,
                    r.lift_there, r.load_there, r.load_most, r.turned * kDegPerRad);
        ok &= check(r.lift_there >= 0.0 && r.lift_there <= kLiftAfter,
                    name + ": the lift points where it should in time");
        ok &= check(r.load_there >= 0.0 &&
                        r.load_there <= (r.figure == Figure::Slice ? kSliceLoadAfter : kLoadAfter),
                    name + ": the load factor is there in time");
        ok &= check(r.figure != Figure::Break || r.off_later < kLiftStrays,
                    name + ": the lift stays there");
        ok &= check(r.load_most < r.speed.load + 1.0, name + ": no more than asked for");
        ok &= check(sim::norm(ecs.get<world::Kinematics>(r.jet).velocity) > 50.0,
                    name + ": still flying");
    }
    return ok;
}

// --- calm ------------------------------------------------------------------------

constexpr double kFeet = 0.3048;

bool calm(const Options& o, double wind_kt) {
    // What counts as steady: these seconds of the flight, away from the turn and the climb.
    constexpr double kTurnAt = 100.0;
    constexpr double kClimbAt = 200.0;
    constexpr double kEnd = 300.0;
    const auto steady = [](double t) {
        return (t > 20.0 && t < kTurnAt) || (t > 160.0 && t < kClimbAt) || t > 270.0;
    };
    constexpr double kAltitudeWithin = 100.0;  // ft
    constexpr double kSpeedWithin = 5.0;       // kt
    constexpr double kTrackWithin = 1.0;       // deg
    constexpr double kMostBank = 60.0;         // deg
    constexpr std::array<double, 4> kKtas{290.0, 350.0, 450.0, 560.0};
    constexpr double kMostTwitch = 0.1;  // deg/s

    Range range(o, wind_kt);
    sim::Ecs& ecs = range.world.ecs();
    struct Row {
        double ktas = 0.0;
        sim::Entity jet;
        double altitude = 0.0, speed = 0.0, track = 0.0;  // largest error while steady
        double twitch = 0.0;  // deg/s, fastest move of the wings or the nose while steady
        sim::Vec3 last_top{};
        double bank = 0.0, least_load = 1.0, most_load = 1.0;
        double turned_after = -1.0, climbed_after = -1.0;  // s
    };
    std::vector<Row> rows;
    for (const double ktas : kKtas) {
        flight::Spawn spawn;
        spawn.lon_deg = -115.5 + 0.2 * static_cast<double>(rows.size());
        spawn.heading_deg = 0.0;
        spawn.altitude = 20000.0 * kFeet;
        spawn.tas = ktas * kKnots;
        spawn.fuel_fraction = 0.6;
        rows.push_back({.ktas = ktas, .jet = range.flying.pilots.spawn(range.world, spawn)});
        ecs.get<ai::Pilot>(rows.back().jet).track = 0.0;
    }
    range.log_to(o.acmi.empty() ? "" : o.acmi + (wind_kt > 0.0 ? "calm-wind.acmi" : "calm.acmi"));

    for (sim::Tick t = 0; t < static_cast<sim::Tick>(kEnd * sim::kBaseRateHz); ++t) {
        const double seconds = sim::seconds(t);
        for (Row& r : rows) {
            ai::Pilot& p = ecs.get<ai::Pilot>(r.jet);
            if (seconds == kTurnAt) {
                p.track = dm::kHalfPi;
            }
            if (seconds == kClimbAt) {
                p.altitude += 1000.0;
            }
            const world::Kinematics& k = ecs.get<world::Kinematics>(r.jet);
            const sim::geo::Geodetic at = sim::geo::to_geodetic(k.ecef);
            const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
            const Frame now = frame_of(k);
            const sim::Vec3 top = sim::rotate(k.attitude, {0.0, 0.0, -1.0});
            const double bank =
                std::abs(dm::atan2(sim::dot(top, now.right), sim::dot(top, now.up)));
            const double load = sim::dot(k.acceleration / viper::fm::kG0 + now.up, top);
            const double track =
                dm::atan2(sim::dot(k.velocity, ned.east), sim::dot(k.velocity, ned.north));
            const double track_off = std::abs(dm::wrap_pi(track - p.track)) * kDegPerRad;
            const double altitude_off = std::abs(p.altitude - at.height.si()) / kFeet;
            const sim::Vec3 through_air =
                k.velocity - range.flying.session.environment.wind_ecef(k.ecef);
            r.bank = std::max(r.bank, bank * kDegPerRad);
            if (t > 0) {
                r.least_load = std::min(r.least_load, load);
                r.most_load = std::max(r.most_load, load);
            }
            if (steady(seconds)) {
                r.twitch =
                    std::max(r.twitch, sim::norm(top - r.last_top) * kDegPerRad * sim::kBaseRateHz);
                r.altitude = std::max(r.altitude, altitude_off);
                r.track = std::max(r.track, track_off);
                r.speed = std::max(r.speed, std::abs(p.speed - sim::norm(through_air)) / kKnots);
            }
            r.last_top = top;
            if (seconds > kTurnAt && r.turned_after < 0.0 && track_off < kTrackWithin) {
                r.turned_after = seconds - kTurnAt;
            }
            if (seconds > kClimbAt && r.climbed_after < 0.0 && altitude_off < kAltitudeWithin) {
                r.climbed_after = seconds - kClimbAt;
            }
        }
        range.step();
    }

    bool ok = true;
    std::printf("calm, 20,000 ft, wind %.0f kt\n  %5s  %6s %6s %6s %6s  %5s %11s  %7s %7s\n",
                wind_kt, "KTAS", "ft", "kt", "deg", "deg/s", "bank", "g", "turn s", "climb s");
    for (const Row& r : rows) {
        std::printf("  %5.0f  %6.1f %6.2f %6.2f %6.2f  %5.0f %5.2f-%5.2f  %7.1f %7.1f\n", r.ktas,
                    r.altitude, r.speed, r.track, r.twitch, r.bank, r.least_load, r.most_load,
                    r.turned_after, r.climbed_after);
        ok &= check(r.bank < kMostBank, "stays upright");
        ok &= check(r.turned_after > 0.0 && r.climbed_after > 0.0, "turns and climbs");
        ok &= check(r.altitude < kAltitudeWithin, "holds the altitude");
        ok &= check(r.speed < kSpeedWithin, "holds the speed");
        ok &= check(r.track < kTrackWithin, "holds the track");
        ok &= check(r.twitch < kMostTwitch, "does not twitch");
        ok &= check(r.least_load > 0.0, "never below 0 g");
    }
    return ok;
}

// --- cost ------------------------------------------------------------------------

bool cost(const Options& o) {
    constexpr int kJets = 16;
    constexpr int kTicks = 4000;
    Range range(o);
    for (int i = 0; i < kJets; ++i) {
        flight::Spawn spawn;
        spawn.lat_deg = 36.0 + 0.02 * i;
        spawn.altitude = 6000.0;
        spawn.tas = 230.0;
        (void)range.flying.pilots.spawn(range.world, spawn);
    }
    const auto begin = std::chrono::steady_clock::now();
    for (int i = 0; i < kTicks; ++i) {
        range.world.step();
    }
    const double us =
        std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin)
            .count() /
        kTicks;
    std::printf("cost: %d AI pilots and the player, %.0f us a tick\n", kJets, us);
#if defined(NDEBUG)
    return check(us < 500.0, "16 AI pilots stay under 0.5 ms a tick");
#else
    return true;
#endif
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a == "--data" && i + 1 < argc) {
            o.data = argv[++i];
        } else if (a == "--acmi" && i + 1 < argc) {
            o.acmi = argv[++i];
        } else {
            std::fprintf(stderr, "usage: viper_ai_bench [--data DIR] [--acmi PREFIX]\n");
            return 2;
        }
    }
    bool ok = manoeuvres(o);
    ok &= calm(o, 0.0);
    ok &= calm(o, 30.0);
    ok &= cost(o);
    std::printf(ok ? "ai bench: all checks passed\n" : "ai bench: FAILED\n");
    return ok ? 0 : 1;
}
