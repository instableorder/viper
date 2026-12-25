// W08 P3a trace acceptance (docs/plans/W08-scenarios-and-telemetry.md
// "Telemetry", the --trace bullet): "a 30 s trace of test_round_head_on
// round-trips through a reader without losing a row."
//
// What the test does, and why it is sound and not circular. The engagement is
// tests/weapons/scenarios/test_round_head_on.scn rebuilt exactly — seed 1,
// flat ground at 600 m, the 2026-10-15T18:30Z clock, the drone shooter at
// 36.5 -115.5 20000ft hdg 090 450kt and the target at bearing 090, 4nm,
// 20000ft, hdg 270 450kt with its script (straight; on range<4km turn 7g
// left 180; straight), test_round fired at t=2.0 aimed at the target —
// stepped through the same composition the runner builds (a Session, then
// the drone movers added after it, spawn_munition through the session's
// library), for 12001 ticks: 30 s of sim time and one tick past it. Every
// tick that is a multiple of the engine's kTraceEveryTicks — the plan's
// "every 10 ticks" — every live munition goes through the trace engine — the
// same header-only code the runner's --trace runs — into a real file, and the
// test keeps its own expected row list, built from the world state at that
// tick. The round-trip check is then: read the file back through the
// engine's strict reader and require every expected row present, in order,
// payload bit-identical — == on the doubles, the same strong check the sweep
// acceptance uses (the nan not-applicable markers — command_g with no
// guidance, the seeker columns with no seeker — are compared with isnan on
// both sides, since NaN != NaN by definition) — and the row count equal to
// the (tick, live-munition) pairs the run produced, with the (tick,
// munition) key strictly increasing (no row dropped, duplicated or
// reordered).
//
// Nothing in the comparison comes from the writer's own output: the expected
// rows are built from the world at each tick, the file from the writer, and
// the check is between the world and the file. The payload pins are made
// against the world state inline (the achieved-g conversion, the command_g
// nan — the weapon has no guidance at all, the tick-derived time, the
// seeker's absence), so a bug in make_row cannot hide behind a matching
// round-trip. The reader's strictness is pinned too: a
// corrupt file is an error naming the line, never a silently dropped row —
// the other half of "without losing a row".
//
// The expected set is honest about liveness and cadence: a row exists exactly
// for the ticks the munition's phase is not kDead at end of tick AND the tick
// is a multiple of kTraceEveryTicks (the runner's convention — the death tick
// itself has no row, and a munition that died before the window would
// contribute no rows at all). test_round dies at tick 15764 (its ground
// impact, ~39.4 s), past the 30 s window, so this trace is all live flight:
// from tick 800, the fire tick (a multiple of the cadence), every 10 ticks
// through 12000. The munition has no seeker (test_round: no guidance, no
// seeker kind), so every row's command_g and seeker columns are nan — the
// acceptance weapon's columns, honestly.
#include "../weapons/trace_engine.hpp"
#include "guidance_test_support.hpp"
#include "test_harness.hpp"

#include <viper/core/dmath.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/sun.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/units.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/targets/drone.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <system_error>
#include <vector>

using namespace viper;
namespace wp = viper::weapons;
namespace wd = viper::world;
namespace tg = viper::targets;
namespace tr = viper::trace;
namespace dm = viper::core::dm;
namespace fs = std::filesystem;

namespace {

// The scenario's numbers, as the runner's parser resolves them
// (test_round_head_on.scn): 20000ft, 450kt, 4nm, flat ground 600 m, the
// date statement, t=2.0 at 400 Hz.
constexpr double kLatDeg = 36.5;
constexpr double kLonDeg = -115.5;
constexpr double kAltM = 20000.0 * sim::kMetresPerFoot;
constexpr double kSpeedMs = 450.0 * sim::kMetresPerSecondPerKnot;
constexpr double kTargetDistM = 4.0 * sim::kMetresPerNauticalMile;
constexpr double kTargetBearingDeg = 90.0;
constexpr double kTargetHdgDeg = 270.0;
constexpr double kGroundM = 600.0;
constexpr std::uint64_t kFireTick = 800;  // t=2.0 s × 400 Hz
constexpr sim::Tick kEndTick = 12001;     // 30 s of sim time, one tick past it

// The runner's quat_from_axes and aim_attitude, copied verbatim (the runner
// keeps them in its anonymous namespace): body x on the line of sight, roll
// as level as it goes. The copy is what makes the release attitude the
// scenario's — the eject kick runs along body down, so the attitude is part
// of the launch state, not an approximation of it. (The formula differs
// from guidance_test_support.hpp's quat_from_axes in notation only; the
// runner's notation is the one the release is built with.)
sim::Quat aim_quat_from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) {
    const double tr = x.x + y.y + z.z;
    sim::Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {0.25 * s, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s};
    } else if (x.x > y.y && x.x > z.z) {
        const double s = std::sqrt(1.0 + x.x - y.y - z.z) * 2.0;
        q = {(y.z - z.y) / s, 0.25 * s, (z.x - x.z) / s, (x.y - y.x) / s};
    } else if (y.y > z.z) {
        const double s = std::sqrt(1.0 + y.y - z.z - x.x) * 2.0;
        q = {(z.x - x.z) / s, (z.x - x.z) / s, (y.z - z.y) / s, 0.25 * s};
    } else {
        const double s = std::sqrt(1.0 + z.z - x.x - y.y) * 2.0;
        q = {(x.y - y.x) / s, (x.z - z.x) / s, (y.z - z.y) / s, 0.25 * s};
    }
    return sim::normalized(q);
}

sim::Quat aim_attitude(const sim::Vec3& from, const sim::Vec3& to) {
    const sim::Vec3 x = sim::normalized(to - from);
    const sim::geo::Geodetic g = sim::geo::to_geodetic(from);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    sim::Vec3 z = n.down - x * sim::dot(n.down, x);
    if (sim::norm(z) < 1e-6) {  // pointing straight up or down: any square axis
        z = n.north - x * sim::dot(n.north, x);
    }
    z = sim::normalized(z);
    return aim_quat_from_axes(x, sim::cross(z, x), z);
}

// The runner's target_position for a bearing-placed target: the tangent-plane
// offset from the shooter, lifted to the scenario's altitude.
sim::Vec3 target_at_bearing(const sim::Vec3& shooter_ecef, double bearing_deg, double dist_m,
                            double alt_m) {
    const sim::geo::Geodetic g = sim::geo::to_geodetic(shooter_ecef);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    const double h = sim::degrees(bearing_deg).si();
    sim::Vec3 pos = shooter_ecef + n.north * (dist_m * dm::cos(h)) + n.east * (dist_m * dm::sin(h));
    const sim::geo::Geodetic off = sim::geo::to_geodetic(pos);
    const sim::geo::NedFrame on = sim::geo::ned_frame(off.latitude, off.longitude);
    return pos - on.down * (alt_m - off.height.si());
}

// A corrupt-file probe: write `text` to an anonymous temp file, read it back
// through the strict reader, require the error (and no rows). "Without
// losing a row" cuts both ways: a dropped row is loud, a corrupt row is an
// error naming the line, never a silent skip.
void check_reader_refuses(const std::string& text, const std::string& expected_fragment) {
    std::FILE* f = std::tmpfile();
    CHECK(f != nullptr);
    if (f == nullptr) {
        return;
    }
    std::fputs(text.c_str(), f);
    std::fflush(f);
    std::fseek(f, 0, SEEK_SET);
    std::string error;
    const std::optional<std::vector<tr::Row>> rows = tr::read_trace(f, error);
    CHECK(!rows.has_value());
    CHECK(error.find(expected_fragment) != std::string::npos);
    std::fclose(f);
}

}  // namespace

VIPER_TEST("trace: a 30 s trace of test_round_head_on round-trips without losing a row") {
    // The scratch directory for the trace file, claimed atomically (the
    // guidance Fixture's pattern: two build trees can run at once, and only
    // one racer claims each name).
    static int n = 0;
    fs::path dir;
    std::error_code ec;
    bool claimed = false;
    for (int attempt = 0; attempt < 64 && !claimed; ++attempt) {
        ++n;
        dir = fs::temp_directory_path() /
              ("viper_w08_trace_test_" + std::to_string(n) + "_" + std::to_string(attempt));
        claimed = fs::create_directory(dir, ec);
        if (!claimed && ec != std::errc::file_exists) {
            break;  // a real error: the run below fails loudly
        }
    }
    CHECK(claimed);
    // A narrow std::string, not the fs::path itself: on Windows
    // path::value_type is wchar_t, and fopen() takes const char* (the
    // scenario runner hands fopen std::string paths for the same reason).
    const std::string trace_path = (dir / "trace.csv").string();

    // --- the engagement: test_round_head_on.scn, rebuilt exactly -----------
    sim::World world(1);  // the scenario's seed
    sim::Ecs& ecs = world.ecs();
    session::Session session(world, data_dir(), nullptr);  // flat ground, as the runner's
    session.environment.set_flat_elevation(kGroundM);      // "ground flat 600"
    const std::optional<double> days = sim::parse_utc_days("2026-10-15T18:30");
    CHECK(days.has_value());
    if (days.has_value()) {
        wd::ensure_clock(ecs, *days);  // the scenario's date statement
    }

    tg::DroneData drone_data;
    try {
        drone_data = tg::DroneData::load(data_dir() / "world");
    } catch (const std::exception& e) {
        std::fprintf(stderr, "drone data: %s\n", e.what());
        CHECK(false);
        fs::remove_all(dir);
        return;
    }
    // The movers after the session, as the runner builds them: in the
    // Physics group the drones step after the fuze (the runner's ordering
    // note; deterministic and one tick of fuze-test lag at worst).
    sim::Vehicles vehicles(world);
    tg::DroneType& drone_type = vehicles.add(
        std::make_unique<tg::DroneType>(world, session.environment, session.library, drone_data));

    tg::DroneSpawn shooter_ds;
    shooter_ds.lat_deg = kLatDeg;
    shooter_ds.lon_deg = kLonDeg;
    shooter_ds.altitude = kAltM;  // m above the ellipsoid, as DroneSpawn takes it
    shooter_ds.heading_deg = 90.0;
    shooter_ds.speed = kSpeedMs;
    shooter_ds.side = 0;  // blue
    const sim::Entity shooter = drone_type.spawn(world, shooter_ds);
    CHECK(!shooter.is_null());
    if (shooter.is_null()) {
        fs::remove_all(dir);
        return;
    }

    const sim::Vec3 shooter_ecef = ecs.get<wd::Kinematics>(shooter).ecef;
    // The script "straight ; on range<4km turn 7g left 180 ; straight", as
    // the runner's parse_leg builds it: hold throttles (the format names
    // none), the trigger leg a 7 g coordinated bank left (acos(1/7),
    // negative) ending on the until-bearing condition, 180° astern.
    std::vector<tg::Leg> legs(3);
    legs[0].throttle = tg::Leg::kThrottleHold;
    legs[0].n = 1.0F;
    legs[0].bank = 0.0F;
    legs[1].throttle = tg::Leg::kThrottleHold;
    legs[1].n = 7.0F;
    legs[1].bank = static_cast<float>(-dm::acos(1.0 / 7.0));
    legs[1].trigger = tg::trigger::kOnRangeBelow;
    legs[1].trigger_value = 4000.0F;  // "range<4km"
    legs[1].until_kind = tg::until::kThreatBearing;
    legs[1].until_value = 180.0F;  // the bare "180" shorthand: until bearing
    legs[2].throttle = tg::Leg::kThrottleHold;
    legs[2].n = 1.0F;
    legs[2].bank = 0.0F;

    const sim::Vec3 target_ecef =
        target_at_bearing(shooter_ecef, kTargetBearingDeg, kTargetDistM, kAltM);
    const sim::geo::Geodetic tg_geo = sim::geo::to_geodetic(target_ecef);
    tg::DroneSpawn target_ds;
    target_ds.lat_deg = sim::to_degrees(tg_geo.latitude);
    target_ds.lon_deg = sim::to_degrees(tg_geo.longitude);
    target_ds.altitude = tg_geo.height.si();
    target_ds.heading_deg = kTargetHdgDeg;
    target_ds.speed = kSpeedMs;
    target_ds.side = 1;  // red
    target_ds.legs = legs;
    const sim::Entity target = drone_type.spawn(world, target_ds);
    CHECK(!target.is_null());
    if (target.is_null()) {
        fs::remove_all(dir);
        return;
    }

    // --- the run: 12001 ticks, one trace row per (tick, live munition) every
    // kTraceEveryTicks ticks ----------------------------------------------
    std::FILE* out = std::fopen(trace_path.c_str(), "wb");
    CHECK(out != nullptr);
    if (out == nullptr) {
        fs::remove_all(dir);
        return;
    }
    tr::Writer writer(out);
    CHECK(writer.write_header());

    const std::uint16_t type = type_of(session.library, "test_round");
    sim::Entity mun{};
    std::uint64_t mun_id = 0;
    bool fired = false;
    bool mun_dead = false;
    std::vector<tr::Row> expected;  // the (tick, live-munition) pairs, from the world
    std::vector<sim::PresentationEvent> events;
    while (world.tick() < kEndTick) {
        const sim::Tick tick = world.tick();
        if (!fired && tick >= kFireTick) {
            // The runner's fire(): a LaunchState from the shooter's state,
            // aimed at the target's current position, the intended target
            // recorded on the seeker side.
            wp::LaunchState ls;
            const wd::Kinematics& sk = ecs.get<wd::Kinematics>(shooter);
            const wd::Kinematics& tk = ecs.get<wd::Kinematics>(target);
            ls.ecef = sk.ecef;
            ls.velocity = sk.velocity;
            ls.attitude = aim_attitude(sk.ecef, tk.ecef);
            ls.launcher = ecs.sim_id(shooter);
            ls.side = ecs.get<wd::Signature>(shooter).side;
            ls.target = ecs.sim_id(target);
            mun = wp::spawn_munition(world, session.library, type, ls, &session.events);
            if (mun.is_null()) {
                CHECK(false);  // the runner refuses a null spawn; here the test fails
                break;
            }
            mun_id = ecs.sim_id(mun).value;
            fired = true;
        }
        world.step();
        session.drain_events(world, events);
        events.clear();
        if (!fired) {
            continue;
        }
        const wp::MunitionBody& b = ecs.get<wp::MunitionBody>(mun);
        if (b.phase == wp::phase::kDead) {
            mun_dead = true;
            continue;  // the death tick has no row (the runner's convention)
        }
        if (tick % tr::kTraceEveryTicks != 0) {
            continue;  // the cadence: a row only on a multiple of kTraceEveryTicks
        }
        // One row per live munition every kTraceEveryTicks ticks — the
        // engine's make_row, the same call the runner's loop makes.
        const wp::MunitionGuidance* gu =
            ecs.has<wp::MunitionGuidance>(mun) ? &ecs.get<wp::MunitionGuidance>(mun) : nullptr;
        const wp::MunitionSeeker* sk =
            ecs.has<wp::MunitionSeeker>(mun) ? &ecs.get<wp::MunitionSeeker>(mun) : nullptr;
        const tr::Row row = tr::make_row(tick, mun_id, b, gu, sk);
        // The payload pins, against the world state inline: a make_row bug
        // cannot hide behind a matching round-trip.
        CHECK(row.tick == tick);
        CHECK(row.time_s == static_cast<double>(tick) * sim::kTickSeconds);
        CHECK(row.munition == mun_id);
        CHECK(row.position == b.s.ecef);
        CHECK(row.velocity == b.s.velocity);
        CHECK(row.achieved_g == sim::norm(b.s.accel_achieved) / fm::kG0);
        CHECK(row.g_available == b.s.g_available);
        CHECK(row.has_seeker == (sk != nullptr));
        // The acceptance weapon is unguided: no MunitionGuidance at all, so
        // command_g is nan — the honest not-applicable, pinned against the
        // world (the guided path is the focused make_row test's).
        CHECK(gu == nullptr);
        CHECK(std::isnan(row.command_g));
        if (sk == nullptr) {
            CHECK(std::isnan(row.seeker_signal));
            CHECK(std::isnan(row.seeker_threshold));
        }
        expected.push_back(row);
        CHECK(writer.write_row(row));
    }
    CHECK(fired);
    CHECK(!mun_dead);  // test_round dies at tick 15764, past the 30 s window
    CHECK(writer.rows() == expected.size());
    CHECK(!writer.failed());
    CHECK(std::fclose(out) == 0);

    // The expected set is the (tick, live-munition) pairs the run produced
    // under the every-10-ticks cadence: one munition, fired at tick 800 (a
    // multiple of the cadence), live through the last tick of the window
    // (12000, also a multiple) — the multiples of 10 in ticks 800..12000
    // inclusive. Counted here from the cadence, independently of the
    // world-driven loop above, and pinned to the literal: the expected set
    // cannot shrink with a bug in either.
    std::size_t expected_rows = 0;
    for (sim::Tick t = kFireTick; t < kEndTick; ++t) {
        if (t % tr::kTraceEveryTicks == 0) {
            ++expected_rows;
        }
    }
    CHECK(expected_rows == 1121);  // (12000 - 800) / 10 + 1
    CHECK(expected.size() == expected_rows);
    CHECK(expected.front().tick == kFireTick);
    CHECK(expected.back().tick == kEndTick - 1);

    // --- the round-trip: read the file back, row for row -------------------
    std::FILE* in = std::fopen(trace_path.c_str(), "rb");
    CHECK(in != nullptr);
    if (in != nullptr) {
        std::string error;
        const std::optional<std::vector<tr::Row>> rows = tr::read_trace(in, error);
        if (!rows.has_value()) {
            std::fprintf(stderr, "trace read error: %s\n", error.c_str());
        }
        CHECK(rows.has_value());
        if (rows.has_value()) {
            // No row dropped, duplicated: the count is the run's pair count.
            CHECK(rows->size() == expected.size());
            const std::size_t n_rows = std::min(rows->size(), expected.size());
            for (std::size_t i = 0; i < n_rows; ++i) {
                const tr::Row& a = (*rows)[i];
                const tr::Row& b = expected[i];
                // In order, payload bit-identical: == on the doubles.
                CHECK(a.tick == b.tick);
                CHECK(a.time_s == b.time_s);
                CHECK(a.munition == b.munition);
                CHECK(a.position == b.position);
                CHECK(a.velocity == b.velocity);
                // NaN != NaN by definition: the nan not-applicable markers
                // (command_g with no guidance, the seeker columns with no
                // seeker) compare with isnan on both sides — the == analogue
                // for not-applicable. Any real value compares exactly.
                CHECK(std::isnan(a.command_g) == std::isnan(b.command_g));
                if (!std::isnan(b.command_g)) {
                    CHECK(a.command_g == b.command_g);
                }
                CHECK(a.achieved_g == b.achieved_g);
                CHECK(a.g_available == b.g_available);
                CHECK(a.has_seeker == b.has_seeker);
                CHECK(a.seeker_state == b.seeker_state);
                CHECK(std::isnan(a.seeker_signal) == std::isnan(b.seeker_signal));
                CHECK(std::isnan(a.seeker_threshold) == std::isnan(b.seeker_threshold));
                if (!std::isnan(b.seeker_signal)) {
                    CHECK(a.seeker_signal == b.seeker_signal);
                }
                if (!std::isnan(b.seeker_threshold)) {
                    CHECK(a.seeker_threshold == b.seeker_threshold);
                }
            }
            // No row reordered: the (tick, munition) key strictly increases
            // (the monotonic sequence the acceptance asks for, keyed).
            for (std::size_t i = 1; i < rows->size(); ++i) {
                const bool after = rows->at(i).tick > rows->at(i - 1).tick ||
                                   (rows->at(i).tick == rows->at(i - 1).tick &&
                                    rows->at(i).munition > rows->at(i - 1).munition);
                CHECK(after);
            }
            // The acceptance weapon is unguided: every row's command_g and
            // seeker columns are nan, not zero.
            for (const tr::Row& r : *rows) {
                CHECK(std::isnan(r.command_g));
                CHECK(!r.has_seeker);
                CHECK(std::isnan(r.seeker_signal));
                CHECK(std::isnan(r.seeker_threshold));
            }
        }
        std::fclose(in);
    }
    fs::remove_all(dir);  // ours: claimed above, nobody else's
}

VIPER_TEST("trace: the reader refuses a corrupt file by name, never drops a row") {
    // The strictness half of "without losing a row": a corrupt file is an
    // error naming the line, not a silent skip. Each probe is a file the
    // writer would never produce; the reader must refuse all of them.
    check_reader_refuses("", "no trace header");
    check_reader_refuses("not,a,trace\n", "header does not match");
    check_reader_refuses(std::string(tr::kHeader) + "\n800,2\n", "expected 15");
    check_reader_refuses(std::string(tr::kHeader) + "\n800,2,5,1,2,3,4,5,6,nan,0,0,x,nan,nan\n",
                         "is not a number");
    check_reader_refuses(std::string(tr::kHeader) + "\n800,2,5,1,2,3,4,5,6,nan,0,0,2.5,nan,nan\n",
                         "not a seeker state byte");
    check_reader_refuses(std::string(tr::kHeader) + "\n800,2,5,1,2,3,4,5,6,nan,0,0,nan,nan,nan\n\n",
                         "empty line");
    // The positive control: well-formed rows parse (the probes above fail
    // for the named reason, not because nothing parses). Two rows the writer
    // could produce: an unguided munition (the nan markers) and a guided one
    // with a distinct value in every column, so a shifted field cannot hide.
    std::FILE* f = std::tmpfile();
    CHECK(f != nullptr);
    if (f != nullptr) {
        const std::string text = std::string(tr::kHeader) +
                                 "\n800,2,5,1,2,3,4,5,6,nan,0,0,nan,nan,nan"    // unguided
                                 "\n801,3,6,1,2,3,4,5,6,7,8,9,1,0.25,0.125\n";  // guided
        std::fputs(text.c_str(), f);
        std::fflush(f);
        std::fseek(f, 0, SEEK_SET);
        std::string error;
        const std::optional<std::vector<tr::Row>> rows = tr::read_trace(f, error);
        CHECK(rows.has_value());
        if (rows.has_value()) {
            CHECK(rows->size() == 2);
            // The unguided row: the nan markers reconstruct.
            CHECK(rows->at(0).tick == 800);
            CHECK(rows->at(0).munition == 5);
            CHECK(std::isnan(rows->at(0).command_g));
            CHECK(!rows->at(0).has_seeker);
            CHECK(rows->at(0).seeker_state == 0);
            // The guided row: every column parsed at its position.
            CHECK(rows->at(1).tick == 801);
            CHECK(rows->at(1).munition == 6);
            CHECK(rows->at(1).command_g == 7.0);
            CHECK(rows->at(1).achieved_g == 8.0);
            CHECK(rows->at(1).g_available == 9.0);
            CHECK(rows->at(1).has_seeker);
            CHECK(rows->at(1).seeker_state == 1);
            CHECK(rows->at(1).seeker_signal == 0.25);
            CHECK(rows->at(1).seeker_threshold == 0.125);
        } else {
            std::fprintf(stderr, "trace read error: %s\n", error.c_str());
        }
        std::fclose(f);
    }
}
VIPER_TEST("trace: make_row carries the body's, the guidance's and a seeker's fields verbatim") {
    // The focused unit test the scenario round-trip cannot be: an unguided
    // round never pulls g (its accel_achieved is zero for the whole flight —
    // the acceptance trace's achieved_g column is 0 honestly), the acceptance
    // weapon has no MunitionGuidance at all (its command_g is nan there), and
    // no shipped scenario flies a seeker round, so the nonzero conversions and
    // the guidance- and seeker-present paths need a body built to order. The
    // fields go across bit-identical: the conversions, the passthroughs and
    // the CSV round-trip of a real guidance's and seeker's values.
    weapons::MunitionBody b;
    b.s.ecef = {1.0, 2.0, 3.0};
    b.s.velocity = {4.0, 5.0, 6.0};
    b.s.accel_achieved = {3.0, 4.0, 0.0};  // |a| = 5 m/s², exactly
    b.s.g_available = 2.5;

    // No MunitionGuidance (test_round's shape): command_g is nan, not zero.
    const tr::Row unguided = tr::make_row(800, 5, b, nullptr, nullptr);
    CHECK(unguided.tick == 800);
    CHECK(unguided.time_s == 800.0 * sim::kTickSeconds);
    CHECK(unguided.munition == 5);
    CHECK(unguided.position == b.s.ecef);
    CHECK(unguided.velocity == b.s.velocity);
    CHECK(std::isnan(unguided.command_g));        // no guidance: no commanded g
    CHECK(unguided.achieved_g == 5.0 / fm::kG0);  // the g decision, on a nonzero vector
    CHECK(unguided.achieved_g != 0.0);
    CHECK(unguided.g_available == 2.5);
    CHECK(!unguided.has_seeker);
    CHECK(std::isnan(unguided.seeker_signal));
    CHECK(std::isnan(unguided.seeker_threshold));

    // A guidance whose command is a different vector from the body's
    // achieved one, so a command_g that read the wrong field could not
    // match: |{3,4,12}| = 13 m/s², exactly.
    weapons::MunitionGuidance gu;
    gu.accel_command = {3.0, 4.0, 12.0};
    weapons::MunitionSeeker sk;
    sk.state = wp::seeker_state::kTrack;
    sk.signal = 0.25;
    sk.threshold = 0.125;
    const tr::Row guided = tr::make_row(801, 6, b, &gu, &sk);
    CHECK(guided.command_g == 13.0 / fm::kG0);     // the command-g decision, on a nonzero vector
    CHECK(guided.command_g != guided.achieved_g);  // not the achieved vector's magnitude
    CHECK(guided.has_seeker);
    CHECK(guided.seeker_state == wp::seeker_state::kTrack);
    CHECK(guided.seeker_signal == 0.25);
    CHECK(guided.seeker_threshold == 0.125);

    // The CSV carries it all back exactly — including a real guidance's and
    // seeker's values, the path no scenario trace exercises.
    std::FILE* f = std::tmpfile();
    CHECK(f != nullptr);
    if (f == nullptr) {
        return;
    }
    tr::Writer w(f);
    CHECK(w.write_header());
    CHECK(w.write_row(guided));
    CHECK(w.write_row(unguided));
    CHECK(!w.failed());
    CHECK(w.rows() == 2);
    std::fflush(f);
    std::fseek(f, 0, SEEK_SET);
    std::string error;
    const std::optional<std::vector<tr::Row>> rows = tr::read_trace(f, error);
    CHECK(rows.has_value());
    if (rows.has_value()) {
        CHECK(rows->size() == 2);
        CHECK(rows->at(0).munition == 6);
        CHECK(rows->at(0).command_g == 13.0 / fm::kG0);
        CHECK(rows->at(0).has_seeker);
        CHECK(rows->at(0).seeker_state == wp::seeker_state::kTrack);
        CHECK(rows->at(0).seeker_signal == 0.25);
        CHECK(rows->at(0).seeker_threshold == 0.125);
        CHECK(rows->at(0).achieved_g == 5.0 / fm::kG0);
        CHECK(rows->at(1).munition == 5);
        CHECK(std::isnan(rows->at(1).command_g));
        CHECK(!rows->at(1).has_seeker);
        CHECK(std::isnan(rows->at(1).seeker_signal));
        CHECK(std::isnan(rows->at(1).seeker_threshold));
    } else {
        std::fprintf(stderr, "trace read error: %s\n", error.c_str());
    }
    std::fclose(f);
}
