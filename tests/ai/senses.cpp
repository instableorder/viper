// Wingmen who lose sight of their lead: behind a ridge, far away, in the dark, and when he is shot
// down unseen. And what it costs to look around.
#include "bench.hpp"

#include <viper/ai/pilot.hpp>
#include <viper/core/dmath.hpp>
#include <viper/mission/route.hpp>
#include <viper/terrain/service.hpp>
#include <viper/terrain/theatre.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <format>
#include <string>
#include <vector>

namespace viper::ai_bench {

namespace {

// The lead flies straight on; the wingmen begin somewhere else than in their places.
struct Loss {
    const char* name;
    double from_crest;   // m, the lead is so far north of the ridge
    double altitude;     // m above the ellipsoid
    double south, back;  // m from their places
    bool dark;
    bool blind;  // somebody has to be, or nobody
};

Report loses_lead(const Options& o, const ai::Formation& wedge, const Loss& loss) {
    constexpr double kEnds = 400.0;  // s
    const Ridge ground;
    Range range(o, 0.0, &ground);
    sim::Ecs& ecs = range.world.ecs();
    if (loss.dark) {
        ecs.each<world::Clock>([](sim::Entity, world::Clock& c) { c.epoch_days += 0.5; });
    }
    flight::Spawn spawn;
    spawn.lat_deg = Ridge::kCrest + loss.from_crest / 110'990.0;
    spawn.lon_deg = -115.5;
    spawn.heading_deg = 270.0;  // number 4, on the right, is then away from the ridge
    spawn.altitude = loss.altitude;
    spawn.tas = 210.0;
    std::vector<sim::Entity> jets{range.flying.pilots.spawn(range.world, spawn)};
    for (int number = 2; number <= 4; ++number) {
        const ai::Slot at = ai::from_first(wedge, number);
        flight::Spawn place = spawn;
        place.lat_deg += (at.right - loss.south) / 110'990.0;
        place.lon_deg += (at.back + loss.back) / 89'200.0;
        jets.push_back(range.flying.pilots.spawn(range.world, place));
        const ai::Member& member = wedge[static_cast<std::size_t>(number - 2)];
        range.flying.pilots.follow(range.world, jets.back(),
                                   ecs.sim_id(jets[static_cast<std::size_t>(member.follows - 1)]),
                                   member.slot, number);
    }
    range.log_to(o.acmi.empty() ? "" : o.acmi + "lost-" + loss.name + ".acmi");

    const ai::FollowData data = ai::PilotData::load(o.data / "ai").follow;
    struct Row {
        double blind = 0.0;   // s in all
        double placed = 0.0;  // s, the last time out of place
        int changes = 0;
        bool was_blind = false;
    };
    std::array<Row, 3> rows{};
    double seen = 0.0;  // s, the last time anybody was blind: number 4 waits for number 3
    double nearest = 1e9;
    double lowest = 1e9;
    while (sim::seconds(range.world.tick()) < kEnds) {
        const double now = sim::seconds(range.world.tick());
        if (range.world.tick() % kDecide == 0) {
            for (std::size_t i = 0; i < jets.size(); ++i) {
                const world::Kinematics& k = ecs.get<world::Kinematics>(jets[i]);
                sim::Vec3 up;
                lowest = std::min(lowest, ground.height_above(k.ecef, up));
                for (std::size_t j = i + 1; j < jets.size(); ++j) {
                    nearest = std::min(
                        nearest, sim::norm(k.ecef - ecs.get<world::Kinematics>(jets[j]).ecef));
                }
                if (i == 0) {
                    continue;
                }
                Row& r = rows[i - 1];
                const ai::Following& f = ecs.get<ai::Following>(jets[i]);
                r.changes += f.blind != r.was_blind ? 1 : 0;
                r.was_blind = f.blind;
                r.blind += f.blind ? 0.1 : 0.0;
                seen = f.blind ? now : seen;
                const world::Kinematics& his = ecs.get<world::Kinematics>(
                    jets[static_cast<std::size_t>(wedge[i - 1].follows - 1)]);
                const ai::Motion place =
                    ai::place_of(ai::motion_of(his), f.slot, frame_of(his).up, data);
                if (sim::norm(place.ecef - k.ecef) > 0.1 * (f.slot.back + std::abs(f.slot.right))) {
                    r.placed = now;
                }
            }
        }
        range.step();
    }
    Report report{std::format("  {:10}", loss.name)};
    double blind = 0.0;
    for (std::size_t i = 0; i < rows.size(); ++i) {
        const Row& r = rows[i];
        const double back = std::max(r.placed - seen, 0.0);
        blind = std::max(blind, r.blind);
        report.text += std::format("  {:4.0f} s, {:3.0f} s ({})", r.blind, back, r.changes);
        const std::string who = std::format("{}, number {}", loss.name, i + 2);
        report.check(!r.was_blind && r.placed < kEnds - 1.0, who + " is back in the end");
        report.check(back < 120.0, who + " is in place soon after seeing the lead");
        report.check(r.changes <= 4, who + " does not change their mind all the time");
    }
    report.text += std::format("  {:6.0f} {:6.0f}\n", nearest / kFeet, lowest / kFeet);
    report.check(
        (blind > 5.0) == loss.blind,
        std::string(loss.name) + (loss.blind ? ": somebody is blind" : ": nobody is blind"));
    report.check(nearest / kFeet > 300.0, std::string(loss.name) + ": nobody comes close");
    report.check(lowest / kFeet > 450.0, std::string(loss.name) + ": nobody comes near the ground");
    return report;
}

// Shot down on the other side of the ridge: they look for him, and then fly on alone.
Report lead_is_shot_down(const Options& o, const ai::Formation& wedge) {
    const Ridge ground;
    Range range(o, 0.0, &ground);
    sim::Ecs& ecs = range.world.ecs();
    flight::Spawn spawn;
    spawn.lat_deg = Ridge::kCrest + 0.045;
    spawn.lon_deg = -115.5;
    spawn.heading_deg = 90.0;
    spawn.altitude = 1100.0;
    spawn.tas = 210.0;
    const sim::Entity lead = range.flying.pilots.spawn(range.world, spawn);
    spawn.lat_deg -= 0.09;
    const sim::Entity jet = range.flying.pilots.spawn(range.world, spawn);
    range.flying.pilots.follow(range.world, jet, ecs.sim_id(lead), wedge[0].slot);
    range.world.run_until(sim::Tick{5} * sim::kBaseRateHz);
    ecs.get<world::Health>(lead).dead = 1;
    while (ecs.get<ai::Pilot>(jet).task == ai::Task::Follow &&
           sim::seconds(range.world.tick()) < 60.0) {
        range.world.step();
    }
    const double after = sim::seconds(range.world.tick()) - 5.0;
    Report report{std::format("  lead shot down unseen: gives up after {:.0f} s\n", after)};
    report.check(after > 5.0 && after < 15.0, "gives up a lead who is silent, but not at once");
    return report;
}

// Number 1 is shot down in sight of all, and a minute and a half later number 3, who leads by then.
Report leads_are_shot_down(const Options& o, const ai::Formation& wedge) {
    constexpr double kFirst = 10.0;  // s
    constexpr double kSecond = 100.0;
    constexpr double kEnds = 190.0;
    Range range(o);
    sim::Ecs& ecs = range.world.ecs();
    mission::Route route(2);
    for (std::size_t i = 0; i < route.size(); ++i) {
        route[i].lat_deg = 37.0 + 0.8 * static_cast<double>(i);
        route[i].lon_deg = -115.5;
        route[i].altitude_ft = 18'000.0;
        route[i].speed_kt = 420.0;
    }
    std::vector<sim::Entity> jets;
    for (int number = 1; number <= 4; ++number) {
        const ai::Slot at = ai::from_first(wedge, number);
        flight::Spawn spawn;
        spawn.lat_deg = 36.3 - at.back / 110'990.0;
        spawn.lon_deg = -115.5 + at.right / 89'600.0;
        spawn.heading_deg = 0.0;
        spawn.altitude = 18'000.0 * kFeet;
        spawn.tas = 420.0 * kKnots;
        jets.push_back(range.flying.pilots.spawn(range.world, spawn));
        if (number == 1) {
            range.flying.pilots.fly_route(range.world, jets[0], route, 1, 0.0);
            continue;
        }
        ai::Pilots::give_route(range.world, jets.back(), route, 1);
        const ai::Member& member = wedge[static_cast<std::size_t>(number - 2)];
        range.flying.pilots.follow(range.world, jets.back(),
                                   ecs.sim_id(jets[static_cast<std::size_t>(member.follows - 1)]),
                                   member.slot, number);
    }
    range.log_to(o.acmi.empty() ? "" : o.acmi + "leads-shot-down.acmi");
    const ai::FollowData data = ai::PilotData::load(o.data / "ai").follow;
    const auto dead = [&](sim::Entity e) { return ecs.get<world::Health>(e).dead != 0; };
    std::array<double, 2> joined{kFirst, kSecond};  // s, the last time somebody was out of place
    double nearest = 1e9;
    while (sim::seconds(range.world.tick()) < kEnds) {
        const double now = sim::seconds(range.world.tick());
        if (range.world.tick() == static_cast<sim::Tick>(kFirst) * sim::kBaseRateHz) {
            ecs.get<world::Health>(jets[0]).dead = 1;
        }
        if (range.world.tick() == static_cast<sim::Tick>(kSecond) * sim::kBaseRateHz) {
            ecs.get<world::Health>(jets[2]).dead = 1;
        }
        if (range.world.tick() % kDecide == 0) {
            for (std::size_t i = 0; i < jets.size(); ++i) {
                if (dead(jets[i])) {
                    continue;
                }
                const world::Kinematics& k = ecs.get<world::Kinematics>(jets[i]);
                for (std::size_t j = 0; j < jets.size(); ++j) {
                    if (j != i) {
                        nearest = std::min(
                            nearest, sim::norm(k.ecef - ecs.get<world::Kinematics>(jets[j]).ecef));
                    }
                }
                if (i == 0 || ecs.get<ai::Pilot>(jets[i]).task != ai::Task::Follow) {
                    continue;
                }
                const ai::Following& f = ecs.get<ai::Following>(jets[i]);
                const world::Kinematics& his = ecs.get<world::Kinematics>(ecs.find(f.lead));
                const ai::Motion place =
                    ai::place_of(ai::motion_of(his), f.slot, frame_of(his).up, data);
                if (now > kFirst && sim::norm(place.ecef - k.ecef) > 120.0) {
                    joined[now > kSecond ? 1 : 0] = now;
                }
            }
        }
        range.step();
    }
    const auto task = [&](std::size_t i) { return ecs.get<ai::Pilot>(jets[i]).task; };
    Report report{
        std::format("  leads shot down: behind number 3 after {:.0f} s, behind number 2 after "
                    "{:.0f}, nearest {:.0f} ft\n",
                    joined[0] - kFirst, joined[1] - kSecond, nearest / kFeet)};
    report.check(task(1) == ai::Task::Route && task(3) == ai::Task::Follow &&
                     ecs.get<ai::Following>(jets[3]).lead == ecs.sim_id(jets[1]),
                 "number 2 leads number 4 in the end");
    report.check(!dead(jets[1]) && !dead(jets[3]), "the others live");
    report.check(joined[0] - kFirst < 75.0 && joined[1] - kSecond < 75.0, "they close up in time");
    report.check(nearest / kFeet > 300.0, "nobody comes close, also to the one who falls");
    return report;
}

}  // namespace

bool all_senses(const Options& o) {
    const ai::Formation wedge = ai::load_formation(o.data / "ai" / "formations.csv", "wedge");
    constexpr std::array<Loss, 4> kLosses{{
        {"ridge", 5000.0, 1100.0, 12000.0, 0.0, false, true},
        {"far", 20000.0, 5000.0, 0.0, 15000.0, false, true},
        {"dark", 20000.0, 5000.0, 0.0, 4000.0, true, true},
        {"by day", 20000.0, 5000.0, 0.0, 4000.0, false, false},
    }};
    Reports reports;
    reports.push_back(std::async(std::launch::deferred, [] {
        return Report{
            "lead lost: s blind, s until in place after all see again (changes of mind); "
            "nearest two and lowest, ft\n"};
    }));
    for (const Loss& loss : kLosses) {
        if (wanted(o, loss.name)) {
            reports.push_back(std::async(
                std::launch::async, [&o, &wedge, &loss] { return loses_lead(o, wedge, loss); }));
        }
    }
    if (wanted(o, "shot down")) {
        reports.push_back(
            std::async(std::launch::async, [&o, &wedge] { return lead_is_shot_down(o, wedge); }));
    }
    if (wanted(o, "leads")) {
        reports.push_back(
            std::async(std::launch::async, [&o, &wedge] { return leads_are_shot_down(o, wedge); }));
    }
    return print(reports);
}

bool cost_of_looking(const Options& o) {
    terrain::Theatre theatre;
    std::string error;
    if (!check(theatre.open(o.data / "terrain" / "nellis-test", error), error)) {
        return false;
    }
    const terrain::EnvironmentService service{theatre};
    constexpr int kJets = 32;
    constexpr int kTicks = 2000;
    Range range(o, 0.0, &service);
    for (int i = 0; i < kJets; ++i) {
        flight::Spawn spawn;
        spawn.lat_deg = 36.18 + 0.01 * (i % 8);
        spawn.lon_deg = -115.08 + 0.015 * std::floor(i / 8.0);
        spawn.altitude = 2500.0;
        spawn.tas = 200.0;
        (void)range.flying.pilots.spawn(range.world, spawn);
    }
    const auto run = [&range] {
        const auto begin = std::chrono::steady_clock::now();
        for (int i = 0; i < kTicks; ++i) {
            range.world.step();
        }
        return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - begin)
                   .count() /
               kTicks;
    };
    const double us = run();
    std::printf("cost: %d pilots in sight of each other over Nellis, %.0f us a tick\n", kJets, us);
#if defined(NDEBUG)
    return check(us < 1000.0, "32 pilots who look around stay under 1 ms a tick");
#else
    return true;
#endif
}

}  // namespace viper::ai_bench
