// Jets in the hands of a reckless pilot, who dives, rolls and pulls at random, and of the ground
// rule (viper/ai/ground.hpp), which has to keep them alive.
#include "bench.hpp"

#include <viper/ai/pilot.hpp>
#include <viper/ai/steer.hpp>
#include <viper/core/dmath.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/terrain/service.hpp>
#include <viper/terrain/theatre.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <format>
#include <random>
#include <vector>

namespace viper::ai_bench {

namespace {

namespace dm = core::dm;

constexpr double kRadPerDeg = 1.0 / kDegPerRad;

// Ridges up to 1,400 m high, 7 km apart, and up to 30 degrees steep.
class Hills final : public sim::Ground {
public:
    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
        up = -sim::geo::ned_frame(g.latitude, g.longitude).down;
        const double north = g.latitude.si() * 6.37e6;
        const double east = g.longitude.si() * 6.37e6 * 0.8;
        const double ground =
            800.0 + 400.0 * dm::sin(north / 1100.0) + 200.0 * dm::sin(east / 900.0);
        return g.height.si() - ground;
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3&, const sim::Vec3&) const override {
        return true;
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3&) const override {
        return sim::SurfaceKind::Bare;
    }
};

// The test theatre is a box of two miles on a side that stands 1,800 ft above everything around it.
// Here the country goes on at the height of the airfield.
class Nellis final : public sim::Ground {
public:
    explicit Nellis(const terrain::EnvironmentService& theatre) : theatre_(theatre) {}
    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
        return theatre_.ground(g.latitude, g.longitude).in_theatre()
                   ? theatre_.height_above(ecef, up)
                   : around_.height_above(ecef, up);
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        return theatre_.line_of_sight(a, b);
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3& ecef) const override {
        return theatre_.surface_kind(ecef);
    }

private:
    const terrain::EnvironmentService& theatre_;
    sim::FlatGround around_{540.0};
};

struct Reckless {
    sim::Entity jet;
    bool recovering = false;
    bool dives = true;
    sim::Vec3 dive{};   // where to, if it dives
    double bank = 0.0;  // rad from upright, if it does not
    double load = 1.0;  // g
    double throttle = 1.0;
    double least = 1e9;  // m above the ground in this recovery
};

// The seconds between two moods, and how fast a jet has to be for them.
constexpr double kMood = 6.0;
constexpr double kSlow = 290.0 * kKnots;

bool dives(const Options& o, const char* name, const sim::Ground& ground, double spread_deg,
           std::uint32_t seed) {
    constexpr int kJets = 40;
    constexpr double kSeconds = 60.0;
    constexpr double kLeast = 100.0;        // ft; the floor is 500
    constexpr double kLeastOfMost = 250.0;  // ft, 99 of 100

    Range range(o, 30.0, &ground);
    sim::Ecs& ecs = range.world.ecs();
    const world::Environment& env = range.flying.session.environment;
    const ai::GroundData rule = ai::PilotData::load(o.data / "ai").ground;
    std::mt19937 random{seed};
    const auto between = [&random](double low, double high) {
        return low + (high - low) * static_cast<double>(random()) / 4294967296.0;
    };

    std::vector<Reckless> pilots;
    for (int i = 0; i < kJets; ++i) {
        flight::Spawn spawn;
        spawn.lat_deg = 36.235 + between(-spread_deg, spread_deg);
        spawn.lon_deg = -115.035 + between(-spread_deg, spread_deg);
        spawn.heading_deg = between(0.0, 360.0);
        spawn.altitude = between(3000.0, 6000.0);
        spawn.tas = between(300.0, 600.0) * kKnots;
        spawn.fuel_fraction = between(0.2, 1.0);
        if (i % 3 == 0) {
            spawn.loadout = *fm::parse_loadout("-,kestrel,-,tank370,-,tank370,-,kestrel,-");
        }
        pilots.push_back({.jet = range.flying.session.flight.spawn_ai(range.world, spawn)});
    }
    range.log_to(o.acmi.empty() ? "" : o.acmi + "dives-" + name + ".acmi");

    std::vector<double> lows;
    int crashed = 0;
    for (sim::Tick t = 0; sim::seconds(t) < kSeconds; ++t) {
        for (std::size_t i = 0; i < pilots.size(); ++i) {
            Reckless& p = pilots[i];
            const world::Kinematics& k = ecs.get<world::Kinematics>(p.jet);
            const double height = env.height_above_ground(k.ecef);
            if (p.jet.is_null() || height < 3.0) {
                crashed += p.least >= 0.0 ? 1 : 0;
                p.least = -1.0;
                continue;
            }
            p.least = std::min(p.least, height);
            if (t % kDecide != 0) {
                continue;
            }
            const Frame now = frame_of(k);
            const double speed = sim::norm(k.velocity);
            if (t % static_cast<sim::Tick>(kMood * sim::kBaseRateHz) == i % 60 * kDecide) {
                p.dives = between(0.0, 1.0) < 0.6;
                const double down = between(0.0, 90.0) * kRadPerDeg;
                const double side = between(-1.0, 1.0);
                p.dive = (now.path - now.up * sim::dot(now.path, now.up) + now.right * side);
                p.dive = sim::normalized(p.dive) * dm::cos(down) - now.up * dm::sin(down);
                p.bank = between(-180.0, 180.0) * kRadPerDeg;
                p.load = between(0.0, 7.0);
                p.throttle = between(0.0, 1.0);
            }
            flight::Manoeuvre& m = ecs.get<flight::Manoeuvre>(p.jet);
            m.upright = false;
            m.throttle = p.throttle;
            if (p.dives || speed < kSlow) {
                const sim::Vec3 level = sim::normalized(
                    now.path - now.up * sim::dot(now.path, now.up) + now.right * 1e-6);
                const ai::Lift lift = ai::turn_towards(
                    k.velocity, speed < kSlow ? sim::normalized(level - now.up * 0.3) : p.dive,
                    now.up, {.time = 1.0, .side = 50.0, .vertical = 50.0});
                m.lift = lift.direction;
                m.load = std::min(lift.load, 6.0);
                m.throttle = speed < kSlow ? 1.0 : p.throttle;
            } else {
                const sim::Vec3 above = sim::cross(now.right, now.path);
                m.lift = above * dm::cos(p.bank) + now.right * dm::sin(p.bank);
                m.load = p.load;
            }
            const fm::FlightData air =
                range.flying.session.flight.jet(ecs.sim_id(p.jet)).flight_data(env.atmosphere());
            const bool before = p.recovering;
            p.recovering = ai::keep_clear(p.recovering, m, k, air, env, rule);
            if (p.recovering && !before) {
                p.least = height;
            } else if (before && !p.recovering) {
                lows.push_back(p.least);
            }
        }
        range.step();
    }

    if (!check(!lows.empty(), "somebody had to be saved")) {
        return false;
    }
    std::ranges::sort(lows);
    const auto share = [&lows](double q) {
        return lows[static_cast<std::size_t>(q * static_cast<double>(lows.size() - 1))] / kFeet;
    };
    std::printf("  %-7s %6zu %8d  %6.0f %6.0f %6.0f %6.0f\n", name, lows.size(), crashed,
                share(0.0), share(0.01), share(0.5), share(0.9));
    bool ok = check(crashed == 0, "nobody hits the ground");
    ok &= check(share(0.0) > kLeast && share(0.01) > kLeastOfMost, "nobody comes close to it");
    return ok;
}

}  // namespace

bool all_dives(const Options& o) {
    std::printf("dives\n  %-7s %6s %8s  %6s %6s %6s %6s   ft above the ground\n", "ground", "saved",
                "crashed", "least", "1 %", "half", "90 %");
    bool ok = true;
    const sim::FlatGround flat{570.0};
    ok &= dives(o, "flat", flat, 0.5, 1);
    const Hills hills;
    ok &= dives(o, "hills", hills, 0.5, 2);
    terrain::Theatre theatre;
    std::string error;
    if (!check(theatre.open(o.data / "terrain" / "nellis-test", error), error)) {
        return false;
    }
    const terrain::EnvironmentService service{theatre};
    const Nellis nellis{service};
    ok &= dives(o, "nellis", nellis, 0.01, 3);
    return ok;
}

}  // namespace viper::ai_bench
