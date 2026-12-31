// W08 P3b ACMI object model (docs/plans/W08-scenarios-and-telemetry.md
// "Telemetry", the ACMI bullet): the writer's content half — jet-less samples
// and one object per entity of the published list, with type and colour by
// side and the munitions' speed, Mach, g, seeker state and target id as object
// properties. The events, the app/runner wiring and the end-to-end
// "loads in Tacview with three objects" acceptance are P3c; this is the
// content, unit-tested.
//
// What is pinned, and how. The writer is text-only, so the tests read the file
// back and compare against values taken from the world (the same pattern the
// trace acceptance uses: the expected values come from the world state, never
// from the writer's own output).
//
//   * frame()'s jet line is unchanged by the jet-less refactor: a golden
//     capture of the pre-refactor writer (the same JetView, the same title and
//     reference time) is reproduced and the two sample + jet lines must match
//     it byte for byte. This is the regression pin the task asks for — the
//     live app's jet must still emit exactly as before.
//   * a jet-less sample (sample(), no frame()) carries the #seconds marker and
//     one object per published entity, and no jet object (no 1001, line): the
//     plan's acceptance scenario is two drones + one shot, no player aircraft.
//   * type and name follow the kind, coalition and colour the side. Side is
//     world::Signature::side (0 blue, 1 red), read from the ECS by the pose's
//     id, so it is available for the jet, the drones and the munitions alike.
//     A blue drone is Allies/Blue, a red drone Enemies/Red, and a round
//     inherits its launcher's side.
//   * a munition carries Speed and Mach (from the pose's velocity and the
//     atmosphere's sound speed at its position) and G (MunitionBody's available
//     g, set here to a known value so the pin is a literal, not a zero). The
//     engagement's weapon is test_round, which has no MunitionSeeker at all, so
//     SeekerState and TargetId are absent from its line — the honest
//     not-applicable, pinned against the world (the component really is not
//     there) and against the file (the properties really are not written).
//   * a round's name is its weapon's, and it goes with its burst.
//   * a seeker round (a focused GuideWorld case) carries SeekerState (the state
//     byte verbatim) and TargetId (the seeker's current target as an ACMI
//     object id, the encoding the object lines and LockedTarget use).
//   * a pose whose entity the ECS cannot find is written as a neutral
//     (Neutrals/Yellow) rather than a guessed colour — the honest fallback for
//     a side the sim cannot tell us.
#include "guidance_test_support.hpp"
#include "test_harness.hpp"

#include <viper/flight/acmi.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/units.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/targets/drone.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <format>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace viper;
namespace wp = viper::weapons;
namespace wd = viper::world;
namespace tg = viper::targets;
namespace fl = viper::flight;
namespace fs = std::filesystem;

namespace {

// Read a whole file as text.
std::string read_file(const fs::path& path) {
    std::ifstream in(path);
    std::stringstream ss;
    ss << in.rdbuf();
    return ss.str();
}

// The object line whose id is `object_id` (hex, as the writer emits it), or
// the empty string if there is none. The comma after the hex keeps one id from
// matching a prefix of another.
std::string object_line(const std::string& contents, std::uint64_t object_id) {
    const std::string prefix = "\n" + std::format("{:x},", object_id);
    const std::size_t at = contents.find(prefix);
    if (at == std::string::npos) {
        return "";
    }
    const std::size_t start = at + 1;
    const std::size_t end = contents.find('\n', start);
    return contents.substr(start, end - start);
}

// Count the lines that start with `prefix`.
std::size_t count_lines(const std::string& contents, const std::string& prefix) {
    std::size_t n = 0;
    std::size_t at = 0;
    while ((at = contents.find(prefix, at)) != std::string::npos) {
        ++n;
        at += prefix.size();
    }
    return n;
}

// A scratch ACMI path claimed atomically (two build trees can run at once), as
// the guidance Fixture and the trace test do.
fs::path scratch_acmi(const char* base) {
    static int n = 0;
    fs::path dir;
    std::error_code ec;
    bool claimed = false;
    for (int attempt = 0; attempt < 64 && !claimed; ++attempt) {
        ++n;
        dir = fs::temp_directory_path() / (std::string("viper_w08_acmi_") + base + "_" +
                                           std::to_string(n) + "_" + std::to_string(attempt));
        claimed = fs::create_directory(dir, ec);
        if (!claimed && ec != std::errc::file_exists) {
            break;
        }
    }
    CHECK(claimed);
    return dir / (std::string(base) + ".acmi");
}

}  // namespace

// The player jet's line is exactly what the writer produced before the
// jet-less refactor: the golden capture below is the pre-refactor AcmiWriter's
// output for this JetView (title "golden", reference 2026-10-15T18:30:00Z),
// two samples, the first with AGL and the type/name block, the second without.
// frame() now opens its sample through sample(); if that changed a single
// byte of the jet's line, this fails.
VIPER_TEST("acmi: frame() writes the player jet exactly as the golden capture") {
    const fs::path path = scratch_acmi("frame");
    {
        fl::AcmiWriter w{path, "golden", "2026-10-15T18:30:00Z"};
        CHECK(w.ok());
        fl::JetView v;
        v.data.latitude = 0.6382;
        v.data.longitude = -2.0123;
        v.data.altitude = 6123.45;
        v.data.heading = 1.5708;
        v.data.pitch = 0.05;
        v.data.roll = -0.1;
        v.data.alpha_deg = 2.5;
        v.data.beta_deg = -1.25;
        v.data.tas = 234.5;
        v.data.cas = 220.25;
        v.data.mach = 0.7125;
        v.data.nz = 2.5;
        v.data.ny = 0.75;
        v.data.fuel = 1234.0;
        v.axes[fl::axis::kThrottle] = 0.9;
        v.gear = 1.0;
        v.speed_brake = true;
        w.frame(1.25, v, 500.0);
        w.frame(1.35, v, -1.0);
    }
    const std::string contents = read_file(path);
    // The two samples and the two jet lines, byte for byte.
    const std::string expected =
        "#1.25\n"
        "1001,T=-115.2962971|36.5661665|6123.45|-5.73|2.86|90.00,"
        "Type=Medium+Air+FixedWing,Name=F-16C-50,Pilot=Viper,Coalition=Allies,Color=Blue,"
        "CAS=220.25,TAS=234.50,Mach=0.713,AOA=2.50,AOS=-1.25,AGL=500.00,"
        "VerticalGForce=2.50,LateralGForce=0.75,Throttle=1.565,LandingGear=1.00,"
        "AirBrakes=1,FuelWeight=1234\n"
        "#1.35\n"
        "1001,T=-115.2962971|36.5661665|6123.45|-5.73|2.86|90.00,"
        "CAS=220.25,TAS=234.50,Mach=0.713,AOA=2.50,AOS=-1.25,"
        "VerticalGForce=2.50,LateralGForce=0.75,Throttle=1.565,LandingGear=1.00,"
        "AirBrakes=1,FuelWeight=1234\n";
    CHECK(contents.find(expected) != std::string::npos);
    std::error_code ec;
    fs::remove_all(path.parent_path(), ec);
}

// A jet-less sample (opened with sample(), no frame()) of a published list
// carrying the jet, two drones and one round — the plan's acceptance shape
// plus the player's jet, which the live app's list carries too. The #seconds
// marker, one object per entity, and no frame() jet object (no 1001, line):
// the sample has no player-aircraft line. Type and colour by side, and the
// round's speed, Mach and g with the seeker properties honestly absent
// (test_round has no MunitionSeeker).
VIPER_TEST("acmi: a jet-less sample carries one object per published entity, by side") {
    const fs::path path = scratch_acmi("engagement");
    sim::World world(1);
    sim::Ecs& ecs = world.ecs();
    session::Session session(world, data_dir(), nullptr);
    session.environment.set_flat_elevation(600.0);
    // The player's jet in the list too, airborne at a trim-known condition;
    // its side is data-driven (the signature data, blue). populate() re-sets
    // the flat ground, so it is told the elevation the test uses.
    fl::Spawn jet_spawn;
    jet_spawn.elevation = 600.0;
    jet_spawn.altitude = 3000.0;
    jet_spawn.tas = 200.0;
    session.flight.populate(world, jet_spawn);

    tg::DroneData drone_data;
    try {
        drone_data = tg::DroneData::load(data_dir() / "world");
    } catch (const std::exception& e) {
        std::fprintf(stderr, "drone data: %s\n", e.what());
        CHECK(false);
        return;
    }
    sim::Vehicles vehicles(world);
    tg::DroneType& drone_type =
        vehicles.add(std::make_unique<tg::DroneType>(world, session.environment, drone_data));

    // A blue shooter and a red target, 4 nm apart (the acceptance scenario's
    // geometry, in metres above the ellipsoid as DroneSpawn takes it).
    const double alt = 20000.0 * sim::kMetresPerFoot;
    const double spd = 450.0 * sim::kMetresPerSecondPerKnot;
    tg::DroneSpawn blue_ds;
    blue_ds.lat_deg = 36.5;
    blue_ds.lon_deg = -115.5;
    blue_ds.altitude = alt;
    blue_ds.heading_deg = 90.0;
    blue_ds.speed = spd;
    blue_ds.side = 0;  // blue
    const sim::Entity blue = drone_type.spawn(world, blue_ds);
    CHECK(!blue.is_null());
    const sim::Vec3 blue_ecef = ecs.get<wd::Kinematics>(blue).ecef;
    const sim::geo::Geodetic g = sim::geo::to_geodetic(blue_ecef);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    const sim::Vec3 red_ecef = blue_ecef + n.east * (4.0 * sim::kMetresPerNauticalMile);
    const sim::geo::Geodetic g2 = sim::geo::to_geodetic(red_ecef);
    tg::DroneSpawn red_ds;
    red_ds.lat_deg = sim::to_degrees(g2.latitude);
    red_ds.lon_deg = sim::to_degrees(g2.longitude);
    red_ds.altitude = g2.height.si();
    red_ds.heading_deg = 270.0;
    red_ds.speed = spd;
    red_ds.side = 1;  // red
    const sim::Entity red = drone_type.spawn(world, red_ds);
    CHECK(!red.is_null());
    if (blue.is_null() || red.is_null()) {
        return;
    }

    // One test_round from the blue shooter at the red target.
    const std::uint16_t type = type_of(session.library, "test_round");
    wp::LaunchState ls;
    const wd::Kinematics& sk = ecs.get<wd::Kinematics>(blue);
    const wd::Kinematics& tk = ecs.get<wd::Kinematics>(red);
    ls.ecef = sk.ecef;
    ls.velocity = sk.velocity;
    // The attitude only feeds the T= line's heading, which this test does not
    // pin; the identity keeps the launch state valid without the aim geometry.
    (void)tk;
    ls.attitude = sim::Quat{1, 0, 0, 0};
    ls.launcher = ecs.sim_id(blue);
    ls.side = ecs.get<wd::Signature>(blue).side;
    ls.target = ecs.sim_id(red);
    const sim::Entity mun = wp::spawn_munition(world, session.library, type, ls, &session.events);
    CHECK(!mun.is_null());
    if (mun.is_null()) {
        return;
    }
    // A known available g, so the G pin is a literal rather than the zero an
    // unstepped ballistic round would carry.
    ecs.get<wp::MunitionBody>(mun).s.g_available = 9.25;
    // The acceptance weapon is unguided: it has no seeker component at all, so
    // SeekerState and TargetId must be absent from its line.
    CHECK(!ecs.has<wp::MunitionSeeker>(mun));

    // The published list, the Session::entities shape: the jet, the drones
    // (from the vehicle states) and the munitions, sorted by id.
    std::vector<sim::EntityPose> poses;
    for (const sim::EntityPose& p : session.flight.entities(world)) {
        poses.push_back(p);  // the player's jet
    }
    for (const sim::VehicleState& v : vehicles.states(world)) {
        poses.push_back({v.id.value, v.kind, v.ecef, v.velocity, v.attitude});
    }
    wp::collect_munitions(world, poses);
    std::ranges::sort(poses, {}, &sim::EntityPose::id);
    CHECK(poses.size() == 4);  // the jet, two drones, one round

    {
        fl::AcmiWriter w{path, "two drones one shot", "2026-10-15T18:30:00Z"};
        CHECK(w.ok());
        w.sample(2.0);  // a jet-less sample
        fl::acmi_entities(w, world, session.environment, session.library, poses,
                          session.environment.atmosphere().geoid_undulation);
    }
    const std::string contents = read_file(path);

    // The sample marker, and no frame() jet object: the sample was opened with
    // sample(), not frame(), so the player-aircraft line (1001,) is not written
    // even though the published list carries the jet as a regular object.
    CHECK(contents.find("\n#2.00\n") != std::string::npos);
    CHECK(count_lines(contents, "\n1001,") == 0);

    std::uint64_t jet_id = 0;
    for (const sim::EntityPose& p : poses) {
        if (p.kind == wd::kind::kJet) {
            jet_id = p.id;
        }
    }
    CHECK(jet_id != 0);  // the jet is in the list
    const std::uint64_t blue_id = fl::AcmiWriter::object_id(ecs.sim_id(blue).value);
    const std::uint64_t red_id = fl::AcmiWriter::object_id(ecs.sim_id(red).value);
    const std::uint64_t mun_id = fl::AcmiWriter::object_id(ecs.sim_id(mun).value);

    // One object per entity, type and name by kind, coalition and colour by
    // side: the jet is the aircraft type with the jet's name and its
    // data-driven side (blue), the blue drone Allies/Blue, the red drone
    // Enemies/Red.
    const std::string jet_line = object_line(contents, fl::AcmiWriter::object_id(jet_id));
    const std::string blue_line = object_line(contents, blue_id);
    const std::string red_line = object_line(contents, red_id);
    const std::string mun_line = object_line(contents, mun_id);
    CHECK(!jet_line.empty());
    CHECK(!blue_line.empty());
    CHECK(!red_line.empty());
    CHECK(!mun_line.empty());
    CHECK(jet_line.find(",Type=Medium+Air+FixedWing,Name=F-16C,Coalition=Allies,Color=Blue") !=
          std::string::npos);
    CHECK(blue_line.find(",Type=Medium+Air+FixedWing,Name=Drone,Coalition=Allies,Color=Blue") !=
          std::string::npos);
    CHECK(red_line.find(",Type=Medium+Air+FixedWing,Name=Drone,Coalition=Enemies,Color=Red") !=
          std::string::npos);

    // The round: a missile, its launcher's side, and its speed, Mach and g.
    CHECK(mun_line.find(",Type=Weapon+Missile,Name=TEST_ROUND,Coalition=Allies,Color=Blue") !=
          std::string::npos);
    // Speed and Mach from the pose's velocity and the atmosphere's sound speed
    // at its position — the same values the writer reads, taken from the world.
    const sim::EntityPose& mun_pose = poses.back();  // the munition is the highest id
    CHECK(mun_pose.id == ecs.sim_id(mun).value);
    const double speed = sim::norm(mun_pose.velocity);
    const double mach = speed / session.environment.air(mun_pose.ecef).sound_speed;
    CHECK(mun_line.find(std::format(",Speed={:.2f}", speed)) != std::string::npos);
    CHECK(mun_line.find(std::format(",Mach={:.3f}", mach)) != std::string::npos);
    CHECK(mun_line.find(",G=9.25") != std::string::npos);
    // The seeker properties are absent: test_round has no MunitionSeeker.
    CHECK(mun_line.find("SeekerState") == std::string::npos);
    CHECK(mun_line.find("TargetId") == std::string::npos);

    std::error_code ec;
    fs::remove_all(path.parent_path(), ec);
}

// A focused seeker case: a round that has a MunitionSeeker carries its seeker
// state (the byte verbatim) and target id (the target as an ACMI object id).
// GuideWorld keeps this to the munition — no drones, no stepping.
VIPER_TEST("acmi: a munition with a seeker carries its seeker state and target id") {
    const fs::path path = scratch_acmi("seeker");
    const std::uint16_t type = type_of(library(), "kestrel");
    GuideWorld guide(library());
    // A kestrel at 6 km, flying east at 300 m/s, launched at SimId 5.
    const sim::SimId mid = guide.spawn(type, 6000.0, sim::Vec3{1, 0, 0}, 300.0, sim::SimId{});
    const sim::Entity mun = guide.world->ecs().find(mid);
    CHECK(!mun.is_null());
    if (mun.is_null()) {
        return;
    }
    // A known seeker track and a known available g, so the pins are literals.
    wp::MunitionSeeker& sk = guide.world->ecs().get<wp::MunitionSeeker>(mun);
    sk.state = wp::seeker_state::kTrack;  // 2
    sk.target = sim::SimId{5};
    guide.world->ecs().get<wp::MunitionBody>(mun).s.g_available = 7.5;
    CHECK(guide.world->ecs().has<wp::MunitionSeeker>(mun));

    std::vector<sim::EntityPose> poses;
    wp::collect_munitions(*guide.world, poses);
    std::ranges::sort(poses, {}, &sim::EntityPose::id);
    CHECK(poses.size() == 1);

    {
        fl::AcmiWriter w{path, "seeker", "2026-10-15T18:30:00Z"};
        CHECK(w.ok());
        w.sample(1.0);
        fl::acmi_entities(w, *guide.world, guide.env, library(), poses,
                          guide.env.atmosphere().geoid_undulation);
    }
    const std::string contents = read_file(path);
    const std::string line = object_line(contents, fl::AcmiWriter::object_id(mid.value));
    CHECK(!line.empty());
    // The seeker state byte (2 = Track) and the target as an ACMI object id
    // (object_id(5) = 0x2005), plus the known g.
    CHECK(line.find(",SeekerState=2") != std::string::npos);
    CHECK(line.find(",TargetId=2005") != std::string::npos);
    CHECK(line.find(",G=7.50") != std::string::npos);
    // Speed and Mach from the pose, as in the engagement test.
    const double speed = sim::norm(poses.front().velocity);
    const double mach = speed / guide.env.air(poses.front().ecef).sound_speed;
    CHECK(line.find(std::format(",Speed={:.2f}", speed)) != std::string::npos);
    CHECK(line.find(std::format(",Mach={:.3f}", mach)) != std::string::npos);

    std::error_code ec;
    fs::remove_all(path.parent_path(), ec);
}

// The published list keeps a round for a second after its burst. In the file it
// must go at the burst: Tacview would show it hanging there, and its target
// long gone from the place.
VIPER_TEST("acmi: a round goes with its burst, anything else with the list") {
    const fs::path path = scratch_acmi("burst");
    GuideWorld guide(library());
    const sim::SimId round =
        guide.spawn(type_of(library(), "kestrel"), 6000.0, sim::Vec3{1, 0, 0}, 300.0, sim::SimId{});
    const auto listed = [&] {
        std::vector<sim::EntityPose> poses;
        wp::collect_munitions(*guide.world, poses);
        return poses;
    };
    std::vector<sim::EntityPose> with_decoys = listed();
    CHECK(with_decoys.size() == 1);
    for (const std::uint32_t kind : {wd::kind::kFlare, wd::kind::kChaff}) {
        sim::EntityPose decoy = with_decoys.front();
        decoy.id = 900 + kind;
        decoy.kind = kind;
        with_decoys.push_back(decoy);
    }
    {
        fl::AcmiWriter w{path, "burst", "2026-10-15T18:30:00Z"};
        const auto sample = [&](double seconds, const std::vector<sim::EntityPose>& poses) {
            w.sample(seconds);
            fl::acmi_entities(w, *guide.world, guide.env, library(), poses, 0.0);
        };
        sample(1.0, with_decoys);
        sample(1.1, listed());  // the decoys are gone
        sim::Ecs& ecs = guide.world->ecs();
        const sim::Entity e = ecs.find(round);
        wp::end_flight(ecs.get<wp::MunitionBody>(e), ecs.get<wd::Signature>(e),
                       wp::end_reason::kFuzed, guide.world->tick());
        CHECK(listed().size() == 1);
        sample(1.2, listed());
        sample(1.3, listed());
    }
    const std::string contents = read_file(path);
    CHECK(contents.find(",Type=Weapon+Missile,Name=KESTREL,") != std::string::npos);
    CHECK(contents.find(",Type=Misc+Decoy+Flare,Name=Flare,") != std::string::npos);
    CHECK(contents.find(",Type=Misc+Decoy+Chaff,Name=Chaff,") != std::string::npos);
    const std::string id = std::format("{:x}", fl::AcmiWriter::object_id(round.value));
    CHECK(count_lines(contents, "\n" + id + ",T=") == 2);  // at 1.0 and 1.1 s
    const std::string end = std::format("\n#1.20\n-{}\n#1.30\n", id);
    CHECK(contents.size() >= end.size() && contents.ends_with(end));
    for (const std::uint32_t kind : {wd::kind::kFlare, wd::kind::kChaff}) {
        CHECK(count_lines(contents,
                          std::format("\n-{:x}\n", fl::AcmiWriter::object_id(900 + kind))) == 1);
    }

    std::error_code ec;
    fs::remove_all(path.parent_path(), ec);
}

// A pose whose entity the ECS cannot find (a stale list) still gets its object,
// but its side is unknown, so it is written as a neutral rather than a guessed
// colour — the honest fallback the task asks to pin.
VIPER_TEST("acmi: a pose whose entity the ECS cannot find is written neutral") {
    const fs::path path = scratch_acmi("neutral");
    sim::World world(1);  // no entities: SimId 999 finds nothing
    wd::Environment env;
    Site site;
    sim::EntityPose ghost;
    ghost.id = 999;
    ghost.kind = wd::kind::kDrone;
    ghost.ecef = site.at(6000.0);
    ghost.velocity = {100.0, 0.0, 0.0};
    ghost.attitude = sim::Quat{1, 0, 0, 0};
    std::vector<sim::EntityPose> poses{ghost};

    {
        fl::AcmiWriter w{path, "neutral", "2026-10-15T18:30:00Z"};
        CHECK(w.ok());
        w.sample(0.0);
        fl::acmi_entities(w, world, env, library(), poses, env.atmosphere().geoid_undulation);
    }
    const std::string contents = read_file(path);
    const std::string line = object_line(contents, fl::AcmiWriter::object_id(999));
    CHECK(!line.empty());
    // The kind still gives the type and name; the unknown side gives a neutral.
    CHECK(line.find(",Type=Medium+Air+FixedWing,Name=Drone,Coalition=Neutrals,Color=Yellow") !=
          std::string::npos);

    std::error_code ec;
    fs::remove_all(path.parent_path(), ec);
}