// Taking off and landing: one jet in all kinds of wind and weight, and flights of four.
#include "bench.hpp"

#include <viper/ai/pilot.hpp>
#include <viper/core/dmath.hpp>
#include <viper/flight/manoeuvre.hpp>
#include <viper/sim/ground.hpp>
#include <viper/world/runway.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <string>
#include <vector>

namespace viper::ai_bench {

namespace {

namespace dm = core::dm;

constexpr double kElevation = 570.0;  // m above the ellipsoid
// As high as 03L, and climbing to its far end as 03L does.
class Slope final : public sim::Ground {
public:
    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        constexpr double kRise = 10.8;  // m
        const double along = std::clamp(line_.where(ecef).along / line_.length, 0.0, 1.0);
        return flat_.height_above(ecef, up) - kRise * along;
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        return flat_.line_of_sight(a, b);
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3& ecef) const override {
        return flat_.surface_kind(ecef);
    }

private:
    sim::FlatGround flat_{kElevation};
    world::RunwayLine line_{world::kNellis03L};
};
const Slope kField;

struct Weather {
    const char* name;
    double from_right;  // kt, the wind across
    double from_ahead;  // kt
    bool heavy;
    double fuel;
};

// A range with a runway, and jets placed on it or before it.
struct Airfield : Range {
    world::RunwayLine line{world::kNellis03L};

    Airfield(const Options& o, const Weather& w)
        : Range(o, std::hypot(w.from_right, w.from_ahead), &kField,
                (world::RunwayLine{world::kNellis03L}.heading +
                 dm::atan2(w.from_right, w.from_ahead)) *
                    kDegPerRad) {
        world.ecs().get<world::Runway>(world.ecs().create<world::Runway>()) = world::kNellis03L;
    }

    [[nodiscard]] flight::Spawn at(const world::OnRunway& place, double height, double knots,
                                   const Weather& w) const {
        const sim::geo::Geodetic g = sim::geo::to_geodetic(line.ecef_of(place));
        flight::Spawn spawn;
        spawn.lat_deg = g.latitude.si() * kDegPerRad;
        spawn.lon_deg = g.longitude.si() * kDegPerRad;
        spawn.heading_deg = line.heading * kDegPerRad;
        spawn.altitude = height > 0.0 ? kElevation + height : 0.0;
        spawn.tas = knots * kKnots;
        spawn.fuel_fraction = w.fuel;
        if (w.heavy) {
            spawn.loadout = fm::parse_loadout(kHeavy).value_or(spawn.loadout);
        }
        return spawn;
    }
    [[nodiscard]] const world::Kinematics& motion(sim::Entity e) const {
        return world.ecs().get<world::Kinematics>(e);
    }
    [[nodiscard]] fm::FlightData air(sim::Entity e) const {
        return flying.session.flight.jet(world.ecs().sim_id(e))
            ->flight_data(flying.session.environment.atmosphere());
    }
    [[nodiscard]] const ai::Pilot& pilot(sim::Entity e) const {
        return world.ecs().get<ai::Pilot>(e);
    }
    [[nodiscard]] double hull_depth(sim::Entity e) const {
        return flying.session.flight.hull_depth(world.ecs().sim_id(e));
    }
    [[nodiscard]] double speed(sim::Entity e) const { return sim::norm(motion(e).velocity); }
};

constexpr Weather kCalm{"calm", 0.0, 0.0, false, 0.5};

Report landing(const Options& o, const Weather& w) {
    Airfield field(o, w);
    const sim::Entity jet =
        field.flying.pilots.spawn(field.world, field.at({-14500.0, 0.0}, 735.0, 280.0, w));
    ai::Pilots::land(field.world, jet);
    field.log_to(o.acmi.empty() ? "" : o.acmi + "landing-" + w.name + ".acmi");
    bool down = false;
    bool around = false;
    double touch = 0.0, beside = 0.0, sink = 0.0, knots = 0.0, off = 0.0, lean = 0.0;
    double scraped = -1e9;  // m, how deep the hull came into the ground
    while (sim::seconds(field.world.tick()) < 420.0) {
        const double falling = -field.air(jet).vertical_speed;
        field.step();
        const fm::FlightData air = field.air(jet);
        const world::OnRunway at = field.line.where(field.motion(jet).ecef);
        around = around || field.pilot(jet).phase == ai::RunwayPhase::ClimbOut;
        if (air.weight_on_wheels && !down) {
            down = true;
            touch = at.along;
            beside = at.across;
            sink = falling;
            knots = air.cas / kKnots;
        }
        if (down) {
            off = std::max(off, std::abs(at.across));
            lean = std::max(lean, std::abs(air.roll) * kDegPerRad);
            scraped = std::max(scraped, field.hull_depth(jet));
        }
        if (down && field.speed(jet) < 0.3) {
            break;
        }
    }
    const double stands = field.line.where(field.motion(jet).ecef).along;
    Report report{std::format(
        "  {:22} {:6.0f} {:6.1f} {:6.1f} {:5.0f}  {:6.1f} {:5.1f} {:7.1f} {:7.0f} {:5.0f}\n",
        w.name, touch, beside, sink, knots, off, lean, scraped, stands,
        sim::seconds(field.world.tick()))};
    const std::string who = std::string("landing, ") + w.name + ": ";
    report.check(down && !around, who + "lands at the first attempt");
    report.check(touch > 100.0 && touch < 700.0, who + "touches down where it should");
    report.check(std::abs(beside) < 5.0, who + "on the centre line");
    report.check(sink < 2.5, who + "softly");
    report.check(off < 25.0 && lean < 25.0, who + "stays on the runway and on its wheels");
    report.check(stands > 2800.0 && stands < field.line.length, who + "stands at the far end");
    return report;
}

Report take_off(const Options& o, const Weather& w, double side) {
    Airfield field(o, w);
    const sim::Entity jet =
        field.flying.pilots.spawn(field.world, field.at({60.0, side}, 0.0, 0.0, w));
    double lifts = 0.0, knots = 0.0, off = 0.0, lean = 0.0, least = 1e9;
    bool flew = false;
    while (sim::seconds(field.world.tick()) < 90.0) {
        field.step();
        const fm::FlightData air = field.air(jet);
        const world::OnRunway at = field.line.where(field.motion(jet).ecef);
        if (!flew) {
            off = std::max(off, std::abs(at.across - side));
            lean = std::max(lean, std::abs(air.roll) * kDegPerRad);
            flew = !air.weight_on_wheels && air.cas > 120.0 * kKnots;
            lifts = at.along;
            knots = air.cas / kKnots;
        } else {
            least = std::min(least, air.vertical_speed);
        }
    }
    const double height = sim::geo::to_geodetic(field.motion(jet).ecef).height.si() - kElevation;
    Report report{std::format("  {:22} {:5.0f} {:7.0f} {:5.0f} {:6.1f} {:5.1f} {:8.0f} {:6.0f}\n",
                              w.name, side, lifts, knots, off, lean, height / kFeet,
                              field.air(jet).cas / kKnots)};
    const std::string who = std::string("take-off, ") + w.name + ": ";
    report.check(flew && lifts < 2600.0, who + "flies before the end of the runway");
    report.check(off < 10.0, who + "keeps its line");
    report.check(lean < 8.0, who + "on its wheels");
    report.check(height / kFeet > 900.0, who + "climbs away");
    report.check(!field.world.ecs().get<flight::Manoeuvre>(jet).gear_down, who + "raises the gear");
    return report;
}

// The least distance between two of them, m; only in the air, or anywhere.
double nearest_two(const Airfield& field, const std::vector<sim::Entity>& jets, bool in_the_air) {
    double nearest = 1e9;
    for (std::size_t a = 0; a < jets.size(); ++a) {
        for (std::size_t b = a + 1; b < jets.size(); ++b) {
            if (!in_the_air ||
                (!field.air(jets[a]).weight_on_wheels && !field.air(jets[b]).weight_on_wheels)) {
                nearest = std::min(
                    nearest, sim::norm(field.motion(jets[a]).ecef - field.motion(jets[b]).ecef));
            }
        }
    }
    return nearest;
}

// Number 1 is flown by `lead`, a pilot of ours if empty.
std::vector<sim::Entity> flight_of_four(Airfield& field, const Options& o,
                                        const ai::Formation& wedge, bool lead_is_ai,
                                        bool on_ground) {
    const ai::Formation begin =
        on_ground ? ai::load_formation(o.data / "ai" / "formations.csv", "runway") : wedge;
    std::vector<sim::Entity> jets;
    for (int number = 1; number <= 4; ++number) {
        const auto i = static_cast<std::size_t>(number - 1);
        const ai::Slot slot = ai::from_first(begin, number);
        const flight::Spawn spawn =
            on_ground ? field.at({100.0 - slot.back, slot.right}, 0.0, 0.0, kCalm)
                      : field.at({-30000.0 - slot.back, slot.right}, 900.0, 330.0, kCalm);
        if (number == 1 && !lead_is_ai) {
            jets.push_back(field.flying.session.flight.spawn_ai(field.world, spawn));
            continue;
        }
        jets.push_back(field.flying.pilots.spawn(field.world, spawn));
        if (number > 1) {
            const ai::Member& member = wedge[i - 1];
            field.flying.pilots.follow(
                field.world, jets.back(),
                field.world.ecs().sim_id(jets[static_cast<std::size_t>(member.follows - 1)]),
                member.slot, number);
        }
    }
    return jets;
}

Report four_take_off(const Options& o, const ai::Formation& wedge) {
    Airfield field(o, kCalm);
    const std::vector<sim::Entity> jets = flight_of_four(field, o, wedge, true, true);
    field.log_to(o.acmi.empty() ? "" : o.acmi + "four-take-off.acmi");
    const ai::FollowData data = ai::PilotData::load(o.data / "ai").follow;
    std::array<double, 4> airborne{};
    double nearest = 1e9;
    double joined = 0.0;
    while (sim::seconds(field.world.tick()) < 300.0) {
        field.step();
        if (field.world.tick() % kDecide != 0) {
            continue;
        }
        const double now = sim::seconds(field.world.tick());
        nearest = std::min(nearest, nearest_two(field, jets, true));
        for (std::size_t i = 0; i < jets.size(); ++i) {
            if (airborne[i] == 0.0 && !field.air(jets[i]).weight_on_wheels) {
                airborne[i] = now;
            }
            if (i == 0) {
                continue;
            }
            const world::Kinematics& lead =
                field.motion(jets[static_cast<std::size_t>(wedge[i - 1].follows - 1)]);
            const ai::Motion place =
                ai::place_of(ai::motion_of(lead), wedge[i - 1].slot, frame_of(lead).up, data);
            if (sim::norm(place.ecef - field.motion(jets[i]).ecef) > 150.0) {
                joined = now;
            }
        }
    }
    Report report{
        std::format("four take off: in the air after {:.0f}, {:.0f}, {:.0f} and {:.0f} s, joined "
                    "after {:.0f}, nearest two in the air {:.0f} ft\n",
                    airborne[0], airborne[1], airborne[2], airborne[3], joined, nearest / kFeet)};
    report.check(airborne[0] > 0.0 && airborne[1] > airborne[0] && airborne[2] > airborne[1] &&
                     airborne[3] > airborne[2],
                 "four take off: one after the other");
    report.check(joined < 240.0, "four take off: they join");
    report.check(nearest / kFeet > 300.0, "four take off: nobody comes close");
    return report;
}

Report four_land(const Options& o, const ai::Formation& wedge) {
    Airfield field(o, kCalm);
    const std::vector<sim::Entity> jets = flight_of_four(field, o, wedge, true, false);
    ai::Pilots::land(field.world, jets[0]);
    field.log_to(o.acmi.empty() ? "" : o.acmi + "four-land.acmi");
    std::array<double, 4> down{};
    double nearest = 1e9;
    const auto standing = [&] {
        return std::ranges::count_if(jets, [&](sim::Entity e) {
            return field.air(e).weight_on_wheels && field.speed(e) < 0.3;
        });
    };
    while (sim::seconds(field.world.tick()) < 1200.0 && standing() < 4) {
        field.step();
        if (field.world.tick() % kDecide == 0) {
            nearest = std::min(nearest, nearest_two(field, jets, false));
            for (std::size_t i = 0; i < jets.size(); ++i) {
                if (down[i] == 0.0 && field.air(jets[i]).weight_on_wheels) {
                    down[i] = sim::seconds(field.world.tick());
                }
            }
        }
    }
    Report report{std::format(
        "four land: down after {:.0f}, {:.0f}, {:.0f} and {:.0f} s, nearest two {:.0f} ft, they "
        "stand at",
        down[0], down[1], down[2], down[3], nearest / kFeet)};
    for (const sim::Entity e : jets) {
        const world::OnRunway at = field.line.where(field.motion(e).ecef);
        report.text += std::format(" {:.0f}/{:+.0f}", at.along, at.across);
    }
    report.text += '\n';
    report.check(standing() == 4, "four land: all stand in the end");
    report.check(nearest > 20.0, "four land: nobody touches anybody");
    return report;
}

// Somebody appears where one touches down, when the jet is already on the final: it goes around,
// waits, and lands when they have gone.
Report blocked(const Options& o) {
    Airfield field(o, kCalm);
    const sim::Entity jet =
        field.flying.pilots.spawn(field.world, field.at({-14500.0, 0.0}, 735.0, 280.0, kCalm));
    ai::Pilots::land(field.world, jet);
    const auto height = [&] {
        sim::Vec3 up;
        return kField.height_above(field.motion(jet).ecef, up);
    };
    while (height() > 100.0 && sim::seconds(field.world.tick()) < 300.0) {
        field.step();
    }
    const sim::Entity stands =
        field.flying.session.flight.spawn_ai(field.world, field.at({1200.0, 0.0}, 0.0, 0.0, kCalm));
    flight::Manoeuvre& m = field.world.ecs().get<flight::Manoeuvre>(stands);
    m.way = flight::Way::Runway;
    m.brake = 1.0;
    m.line_from = field.line.ecef_of({0.0, 0.0});
    m.line_along = field.line.along;
    double lowest = 1e9;
    bool around = false;
    const sim::Tick until = field.world.tick() + sim::Tick{400} * sim::kBaseRateHz;
    while (field.world.tick() < until) {
        field.step();
        lowest = std::min(lowest, height());
        around = around || field.pilot(jet).phase == ai::RunwayPhase::ClimbOut;
    }
    const bool waited = field.pilot(jet).phase == ai::RunwayPhase::Circle;
    field.world.ecs().destroy(stands);
    field.world.run_until(until + sim::Tick{500} * sim::kBaseRateHz);
    const bool landed = field.air(jet).weight_on_wheels && field.speed(jet) < 0.5;
    Report report{std::format("runway blocked: {}, lowest {:.0f} ft, {}, then {}\n",
                              around ? "goes around" : "does not go around", lowest / kFeet,
                              waited ? "waits" : "does not wait",
                              landed ? "lands" : "does not land")};
    report.check(around && lowest > 30.0, "runway blocked: goes around in time");
    report.check(waited && landed, "runway blocked: waits, and lands when it is free");
    return report;
}

// The lead breaks off: nobody follows; then goes again, and all do.
Report lead_breaks_off(const Options& o, const ai::Formation& wedge) {
    Airfield field(o, kCalm);
    const std::vector<sim::Entity> jets = flight_of_four(field, o, wedge, false, true);
    flight::Manoeuvre& m = field.world.ecs().get<flight::Manoeuvre>(jets[0]);
    m.way = flight::Way::Runway;
    m.line_from = field.line.ecef_of({0.0, 0.0});
    m.line_along = field.line.along;
    m.hold_pitch = true;
    double nearest = 1e9;
    double farthest = 0.0;
    while (sim::seconds(field.world.tick()) < 200.0) {
        const double now = sim::seconds(field.world.tick());
        const bool go = (now > 5.0 && now < 21.0) || now > 80.0;
        m.throttle = go ? 0.77 : 0.0;
        m.brake = go ? 0.0 : 1.0;
        m.pitch = field.air(jets[0]).cas > 150.0 * kKnots ? 0.2 : 0.0;
        if (!field.air(jets[0]).weight_on_wheels) {
            m.gear_down = false;
            m.hold_pitch = false;
            m.climb = 10.0;
        }
        field.step();
        if (field.world.tick() % kDecide == 0) {
            nearest = std::min(nearest, nearest_two(field, jets, false));
            if (now < 80.0) {
                for (std::size_t i = 1; i < jets.size(); ++i) {
                    farthest =
                        std::max(farthest, field.line.where(field.motion(jets[i]).ecef).along);
                }
            }
        }
    }
    const auto flying =
        std::ranges::count_if(jets, [&](sim::Entity e) { return !field.air(e).weight_on_wheels; });
    Report report{std::format(
        "lead breaks off: wingmen rolled up to {:.0f} m, nearest two {:.0f} ft, then {} of 4 "
        "fly\n",
        farthest, nearest / kFeet, flying)};
    report.check(nearest > 12.0, "lead breaks off: nobody touches anybody");
    report.check(flying == 4, "lead breaks off: all go when the lead goes again");
    return report;
}

}  // namespace

bool all_runways(const Options& o) {
    const ai::Formation wedge = ai::load_formation(o.data / "ai" / "formations.csv", "wedge");
    constexpr std::array<Weather, 10> kWeathers{{kCalm,

                                                 {"15 kt from the left", -15.0, 0.0, false, 0.3},
                                                 {"15 kt from the right", 15.0, 0.0, false, 0.3},
                                                 {"25 kt from the left", -25.0, 0.0, false, 0.3},
                                                 {"20 kt from the right", 20.0, 0.0, false, 0.5},
                                                 {"15 kt ahead", 0.0, 15.0, false, 1.0},
                                                 {"10 kt behind, tanks", 0.0, -10.0, true, 0.3},
                                                 {"tanks", 0.0, 0.0, true, 1.0},
                                                 {"tanks, 15 kt right", 15.0, 0.0, true, 1.0},
                                                 {"tanks, 25 kt left", -25.0, 0.0, true, 1.0}}};
    Reports reports;
    const auto add = [&](const char* name, auto flight) {
        if (wanted(o, name)) {
            reports.push_back(std::async(std::launch::async, flight));
        }
    };
    if (wanted(o, "landing")) {
        reports.push_back(std::async(std::launch::deferred, [] {
            return Report{
                "landing                  touch beside sink m/s  kt  off m  lean hull m    stands  "
                "  s\n"};
        }));
    }
    for (const Weather& w : kWeathers) {
        add("landing", [&o, w] { return landing(o, w); });
    }
    if (wanted(o, "takeoff")) {
        reports.push_back(std::async(std::launch::deferred, [] {
            return Report{
                "take-off                 side   lifts    kt  off m  lean  90 s ft     kt\n"};
        }));
    }
    for (std::size_t i = 0; i < kWeathers.size(); ++i) {
        add("takeoff", [&o, w = kWeathers[i], side = i % 2 == 0 ? 15.0 : -15.0] {
            return take_off(o, w, side);
        });
    }
    add("four take off", [&] { return four_take_off(o, wedge); });
    add("four land", [&] { return four_land(o, wedge); });
    add("blocked", [&] { return blocked(o); });
    add("breaks off", [&] { return lead_breaks_off(o, wedge); });
    return print(reports);
}

}  // namespace viper::ai_bench
