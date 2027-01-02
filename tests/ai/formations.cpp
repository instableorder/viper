// Wingmen with a lead who throws his jet around, on their way back to him, and aircraft that would
// hit each other.
#include "bench.hpp"

#include <viper/ai/formation.hpp>
#include <viper/ai/pilot.hpp>
#include <viper/ai/traffic.hpp>
#include <viper/core/dmath.hpp>
#include <viper/flight/manoeuvre.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <functional>
#include <future>
#include <random>
#include <string>
#include <vector>

namespace viper::ai_bench {

namespace {

namespace dm = core::dm;

constexpr double kRadPerDeg = 1.0 / kDegPerRad;

constexpr double kLooks = 10.0;    // a second
constexpr double kStalled = 30.0;  // deg, angle of attack

double alpha_of(const Range& range, sim::Entity jet) {
    return range.flying.session.flight.jet(range.world.ecs().sim_id(jet))
        ->flight_data(range.flying.session.environment.atmosphere())
        .alpha_deg;
}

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

bool wanted(const Options& o, const std::string& name) {
    return o.flight.empty() || name.find(o.flight) != std::string::npos;
}

// A lead flown by a script, as a player would: quick hands, no pilot of ours.
struct Lead {
    double throttle = 0.25;

    void hold(flight::Manoeuvre& m, const world::Kinematics& k, double bank_deg, double climb,
              double speed) {
        const Frame now = frame_of(k);
        const double side = fm::kG0 * dm::tan(bank_deg * kRadPerDeg);
        const double up = fm::kG0 + 0.5 * (climb - sim::dot(k.velocity, now.up));
        m.lift = sim::normalized(now.right * side + now.up * up);
        m.load = std::sqrt(side * side + up * up) / fm::kG0;
        m.upright = false;
        const double slow = speed - sim::norm(k.velocity);
        m.throttle =
            std::clamp(throttle + 0.1 * slow - 0.1 * sim::dot(k.acceleration, now.path), 0.0, 1.0);
        throttle = std::clamp(throttle + 0.001 * slow, 0.0, 1.0);
    }
};

struct Figure {
    const char* name;
    bool hard;
    double ends;     // s; it begins after 20
    double farther;  // ft, the most from the lead for number 2 and 3
    double back;     // s, until all are back in their places
    std::function<void(double, Lead&, flight::Manoeuvre&, const world::Kinematics&)> fly;
};

void figures(Reports& reports, const Options& o, const ai::Formation& wedge, bool heavy) {
    constexpr double kBegins = 20.0;  // s
    // Number 4 follows one who follows.
    constexpr double kScaleOf4 = 1.6;
    constexpr double kSpeed = 220.0;  // m/s
    const auto turn = [](double bank) {
        return [bank](double, Lead& l, flight::Manoeuvre& m, const world::Kinematics& k) {
            l.hold(m, k, bank, 0.0, kSpeed);
        };
    };
    const std::array<Figure, 9> all{{
        {"straight", false, 40.0, 4300.0, 1.0, turn(0.0)},
        {"45 deg turn", false, 50.0, 4600.0, 40.0, turn(45.0)},
        {"2 g, 1 min", false, 80.0, 6500.0, 45.0, turn(60.0)},
        {"reversals", false, 60.0, 4800.0, 45.0,
         [](double t, Lead& l, flight::Manoeuvre& m, const world::Kinematics& k) {
             l.hold(m, k, static_cast<int>(t / 5.0) % 2 == 0 ? 70.0 : -70.0, 0.0, kSpeed);
         }},
        {"climb, dive", false, 60.0, 4800.0, 55.0,
         [](double t, Lead& l, flight::Manoeuvre& m, const world::Kinematics& k) {
             l.hold(m, k, 0.0, t < 40.0 ? 60.0 : -60.0, kSpeed);
         }},
        {"fast, slow", false, 80.0, 4800.0, 40.0,
         [](double t, Lead& l, flight::Manoeuvre& m, const world::Kinematics& k) {
             l.hold(m, k, 0.0, 0.0, t < 50.0 ? 280.0 : 170.0);
         }},
        {"4 g, 30 s", true, 50.0, 7400.0, 60.0, turn(75.5)},
        {"6 g, 10 s", true, 30.0, 8300.0, 80.0, turn(80.4)},
        // How far away they are after loops is chance; they have to come back.
        {"loop", true, 50.0, 30000.0, 170.0,
         [](double, Lead&, flight::Manoeuvre& m, const world::Kinematics& k) {
             const Frame now = frame_of(k);
             const sim::Vec3 top = sim::rotate(k.attitude, {0.0, 0.0, -1.0});
             m.lift = sim::normalized(top - now.path * sim::dot(top, now.path));
             m.load = 4.0;
             m.throttle = 1.0;
             m.upright = false;
         }},
    }};

    // With tanks only what is hard.
    const auto flies = [&o, heavy](const Figure& figure) {
        return wanted(o, figure.name) && (!heavy || figure.hard);
    };
    if (std::ranges::none_of(all, flies)) {
        return;
    }
    reports.push_back(std::async(std::launch::deferred, [heavy] {
        return Report{
            std::format("wedge{}: nearest and farthest from whom they follow, ft, and s until "
                        "back in place\n  {:12}{:>22}{:>22}{:>22}\n",
                        heavy ? ", heavy" : "", "", "number 2", "number 3", "number 4")};
    }));
    for (const Figure& figure : all) {
        if (!flies(figure)) {
            continue;
        }
        reports.push_back(std::async(std::launch::async, [&o, &wedge, heavy, figure] {
            Range range(o);
            sim::Ecs& ecs = range.world.ecs();
            flight::Spawn spawn;
            spawn.lat_deg = 36.5;
            spawn.heading_deg = 0.0;
            spawn.altitude = 6000.0;
            spawn.tas = kSpeed;
            if (heavy) {
                spawn.loadout = fm::parse_loadout(kHeavy).value_or(spawn.loadout);
            }
            const sim::Entity lead = range.flying.session.flight.spawn_ai(range.world, spawn);
            struct Row {
                sim::Entity jet;
                sim::Entity lead;
                ai::Slot slot;
                double nearest = 1e9, farthest = 0.0, back = 0.0, twitch = 0.0, alpha = 0.0;
                sim::Vec3 last_top{};
            };
            std::vector<Row> rows;
            std::array<sim::Entity, 4> jets{lead};
            for (std::size_t i = 0; i < wedge.size(); ++i) {
                const ai::Slot start = ai::from_first(wedge, static_cast<int>(i) + 2);
                flight::Spawn place = spawn;
                place.lat_deg -= start.back / 110'990.0;
                place.lon_deg += start.right / 89'600.0;
                Row row;
                row.jet = range.flying.pilots.spawn(range.world, place);
                jets[i + 1] = row.jet;
                row.slot = wedge[i].slot;
                row.lead = jets[static_cast<std::size_t>(wedge[i].follows - 1)];
                range.flying.pilots.follow(range.world, row.jet, ecs.sim_id(row.lead), row.slot);
                rows.push_back(row);
            }
            range.log_to(o.acmi.empty() ? "" : o.acmi + "wedge-" + figure.name + ".acmi");
            const ai::FormationData data = ai::PilotData::load(o.data / "ai").formation;
            Lead script;
            script.throttle = ecs.get<flight::Manoeuvre>(lead).throttle;
            // Long enough for number 4 to be late.
            const double after = kScaleOf4 * figure.back + 10.0;
            const double end = figure.ends + after;
            for (sim::Tick t = 0; sim::seconds(t) < end; ++t) {
                const double now = sim::seconds(t);
                const world::Kinematics& k = ecs.get<world::Kinematics>(lead);
                if (t % kDecide == 0) {
                    flight::Manoeuvre& m = ecs.get<flight::Manoeuvre>(lead);
                    if (now >= kBegins && now < figure.ends) {
                        figure.fly(now, script, m, k);
                    } else {
                        script.hold(m, k, 0.0, 0.0, kSpeed);
                    }
                }
                for (Row& r : rows) {
                    if (t % kDecide != 0) {
                        break;
                    }
                    const world::Kinematics& w = ecs.get<world::Kinematics>(r.jet);
                    const world::Kinematics& his = ecs.get<world::Kinematics>(r.lead);
                    const double away = sim::norm(w.ecef - his.ecef);
                    r.nearest = std::min(r.nearest, away);
                    r.farthest = std::max(r.farthest, away);
                    const ai::Motion place = ai::place_of(
                        {his.ecef, his.velocity, his.acceleration}, r.slot, frame_of(his).up, data);
                    const double in_place = 0.1 * (r.slot.back + std::abs(r.slot.right));
                    if (now > figure.ends && sim::norm(place.ecef - w.ecef) > in_place) {
                        r.back = now - figure.ends;
                    }
                    const sim::Vec3 top = sim::rotate(w.attitude, {0.0, 0.0, -1.0});
                    if (now > end - 5.0) {
                        r.twitch =
                            std::max(r.twitch, sim::norm(top - r.last_top) * kDegPerRad * kLooks);
                    }
                    r.last_top = top;
                    r.alpha = std::max(r.alpha, alpha_of(range, r.jet));
                }
                range.step();
            }
            Report report{std::format("  {:12}", figure.name)};
            for (const Row& r : rows) {
                report.text += std::format("  {:5.0f}-{:5.0f}, {:5.1f} s", r.nearest / kFeet,
                                           r.farthest / kFeet, r.back);
            }
            report.text += '\n';
            for (std::size_t i = 0; i < rows.size(); ++i) {
                const Row& r = rows[i];
                const std::string who =
                    std::string(figure.name) + ", number " + std::to_string(i + 2);
                const double scale = i == 2 ? kScaleOf4 : 1.0;
                report.check(r.farthest / kFeet < scale * figure.farther,
                             who + " stays with the lead");
                report.check(r.back < scale * figure.back, who + " is back in time");
                report.check(r.nearest / kFeet > 300.0, who + " stays clear of the lead");
                report.check(r.back > after - 15.0 || r.twitch < 1.0, who + " does not twitch");
                report.check(r.alpha < kStalled, who + " does not stall");
            }
            return report;
        }));
    }
}

void rejoins(Reports& reports, const Options& o, const ai::Formation& wedge) {
    struct From {
        double back, right, below;  // m
    };
    constexpr std::array<From, 5> kStarts{{{4000.0, 0.0, 0.0},
                                           {9000.0, 3000.0, 1000.0},
                                           {-5000.0, 4000.0, 0.0},
                                           {-9000.0, 0.0, -500.0},
                                           {0.0, -6000.0, 500.0}}};
    reports.push_back(std::async(std::launch::deferred, [] {
        return Report{
            "rejoin: s until in place, nearest to the lead, ft, and how far past the place, ft\n"};
    }));
    for (const double bank : {0.0, 30.0}) {
        for (const From& from : kStarts) {
            reports.push_back(std::async(std::launch::async, [&o, &wedge, bank, from] {
                Range range(o);
                sim::Ecs& ecs = range.world.ecs();
                flight::Spawn spawn;
                spawn.lat_deg = 36.5;
                spawn.heading_deg = 0.0;
                spawn.altitude = 6000.0;
                spawn.tas = 210.0;
                const sim::Entity lead = range.flying.session.flight.spawn_ai(range.world, spawn);
                flight::Spawn away = spawn;
                away.lat_deg -= from.back / 110'990.0;
                away.lon_deg += from.right / 89'600.0;
                away.altitude -= from.below;
                const sim::Entity jet = range.flying.pilots.spawn(range.world, away);
                range.flying.pilots.follow(range.world, jet, ecs.sim_id(lead), wedge[0].slot);
                const ai::FormationData data = ai::PilotData::load(o.data / "ai").formation;
                Lead script;
                double since = 0.0;
                double nearest = 1e9;
                double past = 0.0;
                bool was_behind = false;
                constexpr double kEnd = 220.0;
                for (sim::Tick t = 0; sim::seconds(t) < kEnd; ++t) {
                    const world::Kinematics& k = ecs.get<world::Kinematics>(lead);
                    const world::Kinematics& w = ecs.get<world::Kinematics>(jet);
                    if (t % kDecide == 0) {
                        script.hold(ecs.get<flight::Manoeuvre>(lead), k, bank, 0.0, 210.0);
                    }
                    nearest = std::min(nearest, sim::norm(w.ecef - k.ecef));
                    const ai::Motion place = ai::place_of({k.ecef, k.velocity, k.acceleration},
                                                          wedge[0].slot, frame_of(k).up, data);
                    // Ahead of the place, once they have been behind it and close.
                    const sim::Vec3 off = w.ecef - place.ecef;
                    const double ahead = sim::dot(off, frame_of(k).path);
                    was_behind = was_behind || (ahead < 0.0 && sim::norm(off) < 1000.0);
                    past = was_behind ? std::max(past, ahead) : 0.0;
                    if (sim::norm(off) > 100.0) {
                        since = sim::seconds(t);
                    }
                    range.step();
                }
                Report report{std::format(
                    "  {:5.0f} back {:5.0f} right {:5.0f} below, lead banks {:2.0f}: "
                    "{:4.0f} s {:6.0f} {:5.0f}\n",
                    from.back, from.right, from.below, bank, since, nearest / kFeet, past / kFeet)};
                report.check(since < 200.0, "is there in time");
                report.check(nearest / kFeet > 500.0, "does not come close on the way");
                report.check(was_behind, "comes to the place from behind");
                report.check(past / kFeet < 50.0, "does not shoot past the place");
                return report;
            }));
        }
    }
}

// Pairs that would hit each other after 12 s, from all sides; `both` keep apart or one of them.
Report conflicts(const Options& o, bool both, std::uint32_t seed) {
    constexpr int kPairs = 40;
    constexpr double kMeet = 12.0;   // s
    constexpr double kLeast = 50.0;  // ft
    std::mt19937 random{seed};
    const auto between = [&random](double low, double high) {
        return low + (high - low) * static_cast<double>(random()) / 4294967296.0;
    };
    Range range(o);
    sim::Ecs& ecs = range.world.ecs();
    struct Pair {
        std::array<sim::Entity, 2> jets;
        double nearest = 1e9;
    };
    std::vector<Pair> pairs;
    for (int i = 0; i < kPairs; ++i) {
        const double lat = 35.5 + 0.15 * (i % 10);
        const int column = i / 10;
        const double lon = -117.0 + 0.2 * column;
        Pair pair{};
        for (std::size_t j = 0; j < 2; ++j) {
            flight::Spawn spawn;
            spawn.heading_deg = between(0.0, 360.0);
            spawn.tas = between(180.0, 300.0);
            spawn.altitude = 5000.0 + between(-15.0, 15.0);
            const double way = spawn.tas * kMeet;
            spawn.lat_deg = lat - dm::cos(spawn.heading_deg * kRadPerDeg) * way / 110'950.0;
            spawn.lon_deg = lon - dm::sin(spawn.heading_deg * kRadPerDeg) * way /
                                      (111'400.0 * dm::cos(lat * kRadPerDeg));
            pair.jets[j] = j == 0 || both
                               ? range.flying.pilots.spawn(range.world, spawn)
                               : range.flying.session.flight.spawn_ai(range.world, spawn);
        }
        pairs.push_back(pair);
    }
    for (sim::Tick t = 0; sim::seconds(t) < 2.0 * kMeet; ++t) {
        for (Pair& p : pairs) {
            p.nearest = std::min(p.nearest, sim::norm(ecs.get<world::Kinematics>(p.jets[0]).ecef -
                                                      ecs.get<world::Kinematics>(p.jets[1]).ecef));
        }
        range.step();
    }
    std::ranges::sort(pairs, {}, &Pair::nearest);
    Report report{
        std::format("conflicts, {}: {} pairs, nearest {:.0f} ft, one in ten {:.0f}, half {:.0f}\n",
                    both ? "both keep apart" : "one keeps apart", kPairs, pairs[0].nearest / kFeet,
                    pairs[kPairs / 10].nearest / kFeet, pairs[kPairs / 2].nearest / kFeet)};
    report.check(pairs[0].nearest / kFeet > kLeast, "nobody hits anybody");
    return report;
}

Report reckless(const Options& o, const ai::Formation& wedge, std::uint32_t seed) {
    constexpr int kLeads = 6;
    constexpr double kMood = 4.0;    // s
    constexpr double kLeast = 50.0;  // ft
    std::mt19937 random{seed};
    const auto between = [&random](double low, double high) {
        return low + (high - low) * static_cast<double>(random()) / 4294967296.0;
    };
    Range range(o);
    sim::Ecs& ecs = range.world.ecs();
    struct Flight {
        std::array<sim::Entity, 4> jets;
        double bank = 0.0, load = 1.0, throttle = 0.5;
    };
    std::vector<Flight> flights;
    for (int i = 0; i < kLeads; ++i) {
        flight::Spawn spawn;
        spawn.lat_deg = 34.0 + 0.3 * i;
        spawn.heading_deg = 90.0;
        spawn.altitude = 7000.0;
        spawn.tas = 220.0;
        Flight f{};
        f.jets[0] = range.flying.session.flight.spawn_ai(range.world, spawn);
        for (std::size_t j = 0; j < wedge.size(); ++j) {
            flight::Spawn place = spawn;
            const ai::Slot start = ai::from_first(wedge, static_cast<int>(j) + 2);
            place.lat_deg -= start.right / 110'950.0;
            place.lon_deg -= start.back / (111'400.0 * dm::cos(spawn.lat_deg * kRadPerDeg));
            f.jets[j + 1] = range.flying.pilots.spawn(range.world, place);
            const sim::Entity whom = f.jets[static_cast<std::size_t>(wedge[j].follows - 1)];
            range.flying.pilots.follow(range.world, f.jets[j + 1], ecs.sim_id(whom), wedge[j].slot);
        }
        flights.push_back(f);
    }
    double nearest = 1e9;
    double farthest = 0.0;
    double alpha = 0.0;
    for (sim::Tick t = 0; sim::seconds(t) < 60.0; ++t) {
        for (Flight& f : flights) {
            const world::Kinematics& k = ecs.get<world::Kinematics>(f.jets[0]);
            if (t % static_cast<sim::Tick>(kMood * sim::kBaseRateHz) == 0) {
                f.bank = between(-2.0, 2.0);
                f.load = between(1.0, 5.0);
                f.throttle = between(0.0, 1.0);
            }
            if (t % kDecide == 0) {
                const Frame now = frame_of(k);
                const sim::Vec3 above = sim::cross(now.right, now.path);
                flight::Manoeuvre& m = ecs.get<flight::Manoeuvre>(f.jets[0]);
                const bool falls = sim::dot(k.velocity, now.up) < -60.0;
                const bool slow = sim::norm(k.velocity) < 160.0;
                m.upright = false;
                m.lift =
                    falls || slow ? above : above * dm::cos(f.bank) + now.right * dm::sin(f.bank);
                m.load = falls ? 4.0 : slow ? 0.8 : f.load;
                m.throttle = slow ? 1.0 : f.throttle;
            }
            for (std::size_t a = 0; a < f.jets.size(); ++a) {
                if (a > 0 && t % kDecide == 0) {
                    alpha = std::max(alpha, alpha_of(range, f.jets[a]));
                }
                for (std::size_t b = a + 1; b < f.jets.size(); ++b) {
                    const double away = sim::norm(ecs.get<world::Kinematics>(f.jets[a]).ecef -
                                                  ecs.get<world::Kinematics>(f.jets[b]).ecef);
                    nearest = std::min(nearest, away);
                    farthest = std::max(farthest, a == 0 ? away : 0.0);
                }
            }
        }
        range.step();
    }
    Report report{
        std::format("reckless leads: {} flights of four, nearest two {:.0f} ft, farthest "
                    "wingman {:.0f}, most alpha {:.0f}\n",
                    kLeads, nearest / kFeet, farthest / kFeet, alpha)};
    report.check(nearest / kFeet > kLeast, "nobody hits anybody");
    report.check(alpha < kStalled, "no wingman stalls");
    return report;
}

}  // namespace

bool all_formations(const Options& o) {
    const ai::Formation wedge = ai::load_formation(o.data / "ai" / "formations.csv", "wedge");
    Reports reports;
    figures(reports, o, wedge, false);
    figures(reports, o, wedge, true);
    if (wanted(o, "rejoin")) {
        rejoins(reports, o, wedge);
    }
    for (const bool both : {false, true}) {
        if (wanted(o, "conflicts")) {
            reports.push_back(
                std::async(std::launch::async, [&o, both] { return conflicts(o, both, 11); }));
        }
    }
    for (std::uint32_t seed = 12; seed < 14; ++seed) {
        if (wanted(o, "reckless")) {
            reports.push_back(std::async(std::launch::async,
                                         [&o, &wedge, seed] { return reckless(o, wedge, seed); }));
        }
    }
    bool ok = check(!reports.empty(), "--flight is part of no flight's name");
    for (std::future<Report>& flight : reports) {
        const Report report = flight.get();
        std::fputs(report.text.c_str(), stdout);
        ok &= report.ok;
    }
    return ok;
}

}  // namespace viper::ai_bench
