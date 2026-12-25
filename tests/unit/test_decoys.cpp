// Flares, chaff and dispensers (W12 P1): the signature curves against the data
// files, the flight against a fine hand integration, the jet's dispenser and a
// drone leg that dispenses.
#include "test_harness.hpp"

#include <viper/fm/atmosphere.hpp>
#include <viper/fm/table.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/sim/world.hpp>
#include <viper/targets/drone.hpp>
#include <viper/weapons/library.hpp>
#include <viper/world/components.hpp>
#include <viper/world/decoys.hpp>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

using namespace viper;
namespace fl = viper::flight;
namespace tg = viper::targets;
namespace wd = viper::world;

namespace {

std::filesystem::path world_dir() {
    return std::filesystem::path(VIPER_DATA_DIR) / "world";
}

sim::Vec3 point_at(double height) {
    constexpr double kRad = 0.017453292519943295;
    return sim::geo::to_ecef(
        {sim::radians(36.6 * kRad), sim::radians(-115.5 * kRad), sim::metres(height)});
}

struct DecoyWorld {
    sim::World world{7};
    wd::Environment env;
    std::unique_ptr<wd::DecoySystem> system;

    DecoyWorld() {
        sim::register_engine_components(world.ecs());
        wd::register_components(world.ecs());
        system = std::make_unique<wd::DecoySystem>(world, env, world_dir());
    }

    sim::Entity add(std::uint8_t kind, const sim::Vec3& ecef, const sim::Vec3& velocity) {
        const double k = wd::DecoyData::load(world_dir()).of(kind).drag_area_over_mass;
        return wd::create_decoy(world, kind, ecef, velocity, k, 1,
                                static_cast<std::uint32_t>(world.tick()));
    }

    void run_to(double seconds) {
        world.run_until(static_cast<sim::Tick>(std::llround(seconds * sim::kBaseRateHz)));
    }
};

std::vector<sim::Entity> decoys_of(const sim::World& world, std::uint8_t kind) {
    std::vector<sim::Entity> out;
    world.ecs().each<wd::Decoy>([&](sim::Entity e, const wd::Decoy& d) {
        if (d.kind == kind) {
            out.push_back(e);
        }
    });
    return out;
}

}  // namespace

VIPER_TEST("decoys: flare heat follows the data and the flare then goes") {
    const auto c = fm::load_constants(world_dir() / "flare.csv");
    const double peak = fm::constant(c, "peak");
    const double rise = fm::constant(c, "rise_time");
    const double hold = fm::constant(c, "hold_time");
    const double decay = fm::constant(c, "decay_time");
    const double end = fm::constant(c, "end");

    DecoyWorld w;
    const sim::Entity e = w.add(wd::decoy::kFlare, point_at(3000.0), {});
    const auto heat = [&] { return w.world.ecs().get<wd::Signature>(e).heat; };
    w.run_to(rise / 2.0);
    CHECK(std::abs(heat() - peak / 2.0) <= 1e-9);
    w.run_to(rise + hold / 2.0);
    CHECK(std::abs(heat() - peak) <= 1e-9);
    w.run_to(rise + hold + decay / 2.0);
    CHECK(std::abs(heat() - (peak + end) / 2.0) <= 1e-9);
    w.run_to(rise + hold + decay + 0.1);
    CHECK(!w.world.ecs().alive(e));
}

VIPER_TEST("decoys: chaff blooms to the data's peak and decays") {
    const auto c = fm::load_constants(world_dir() / "chaff.csv");
    const double peak = fm::constant(c, "peak");
    const double rise = fm::constant(c, "rise_time");
    const double hold = fm::constant(c, "hold_time");
    const double decay = fm::constant(c, "decay_time");
    const double end = fm::constant(c, "end");

    DecoyWorld w;
    const sim::Entity e = w.add(wd::decoy::kChaff, point_at(3000.0), {});
    const auto sig = [&] { return w.world.ecs().get<wd::Signature>(e); };
    w.run_to(rise / 2.0);
    CHECK(std::abs(sig().rcs[wd::kBeam] - peak / 2.0) <= 1e-9);
    w.run_to(rise + hold);
    CHECK(std::abs(sig().rcs[wd::kNose] - peak) <= 1e-9);
    w.run_to(rise + hold + decay / 2.0);
    CHECK(std::abs(sig().rcs[wd::kTail] - (peak + end) / 2.0) <= 1e-9);
    CHECK(sig().heat == 0.0);
    w.run_to(rise + hold + decay + 0.1);
    CHECK(!w.world.ecs().alive(e));
}

VIPER_TEST("decoys: a flare's fall matches a fine hand integration") {
    DecoyWorld w;
    const sim::Vec3 start = point_at(3000.0);
    const sim::geo::Geodetic g = sim::geo::to_geodetic(start);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
    const sim::Vec3 v0 = ned.north * 250.0;
    const sim::Entity e = w.add(wd::decoy::kFlare, start, v0);
    const double k = wd::DecoyData::load(world_dir()).flare.drag_area_over_mass;

    // Midpoint rule at a tenth of the sim's step: dv/dt = g - rho k |v| v / 2.
    sim::Vec3 x = start;
    sim::Vec3 v = v0;
    const double h = sim::kTickSeconds / 10.0;
    constexpr double kSeconds = 4.0;
    const auto steps = std::llround(kSeconds / h);
    const auto accel = [&](const sim::Vec3& at, const sim::Vec3& vel) {
        return w.env.down(at) * fm::kG0 - vel * (0.5 * w.env.air(at).density * k * sim::norm(vel));
    };
    for (long long i = 0; i < steps; ++i) {
        const sim::Vec3 vm = v + accel(x, v) * (h / 2.0);
        const sim::Vec3 xm = x + v * (h / 2.0);
        v += accel(xm, vm) * h;
        x += vm * h;
    }
    w.run_to(kSeconds);
    const wd::Kinematics& kin = w.world.ecs().get<wd::Kinematics>(e);
    CHECK(sim::norm(kin.ecef - x) < 1.0);
    CHECK(sim::norm(kin.velocity - v) < 0.5);
    CHECK(sim::norm(kin.velocity) < 100.0);
    CHECK(sim::dot(kin.ecef - start, ned.down) > 20.0);
}

VIPER_TEST("decoys: chaff stops within two seconds and drifts with the wind") {
    DecoyWorld w;
    w.env.atmosphere().wind_ned = {0.0, 15.0, 0.0};
    const sim::Vec3 start = point_at(3000.0);
    const sim::geo::Geodetic g = sim::geo::to_geodetic(start);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
    const sim::Entity e = w.add(wd::decoy::kChaff, start, ned.north * 250.0);
    w.run_to(2.0);
    const wd::Kinematics& kin = w.world.ecs().get<wd::Kinematics>(e);
    CHECK(sim::norm(kin.velocity - w.env.wind_ecef(kin.ecef)) < 10.0);
    CHECK(std::abs(sim::dot(kin.velocity, ned.east) - 15.0) <= 1.0);
}

VIPER_TEST("decoys: the jet dispenses one per press, spaced, until empty") {
    sim::World world{0xD1CE};
    session::Session session(world, std::filesystem::path(VIPER_DATA_DIR), nullptr);
    fl::Spawn spawn;
    spawn.altitude = 3000.0;
    spawn.tas = 200.0;
    session.flight.populate(world, spawn);
    sim::Ecs& ecs = world.ecs();

    const auto dispenser = [&] {
        fl::Dispenser d;
        ecs.each<fl::Dispenser>([&](sim::Entity, const fl::Dispenser& row) { d = row; });
        return d;
    };
    const auto press = [&](std::uint32_t kind, double value = 1.0) {
        CHECK(world.submit({world.tick(), fl::command::kDispense, kind, value}));
        world.run_until(world.tick() + 1);
    };

    CHECK(dispenser().flares == fl::kInitialFlares);
    CHECK(dispenser().chaff == fl::kInitialChaff);
    press(wd::decoy::kFlare);
    CHECK(dispenser().flares == fl::kInitialFlares - 1);
    const std::vector<sim::Entity> flares = decoys_of(world, wd::decoy::kFlare);
    CHECK(flares.size() == 1);
    if (flares.size() == 1) {
        // The flare leaves out of the belly: its velocity is the jet's
        // plus eject_speed along the body +z axis.
        wd::Kinematics jet_kin;
        ecs.each<fl::Dispenser, wd::Kinematics>(
            [&](sim::Entity, const fl::Dispenser&, const wd::Kinematics& kin) { jet_kin = kin; });
        const sim::Vec3 diff = ecs.get<wd::Kinematics>(flares[0]).velocity - jet_kin.velocity;
        const sim::Vec3 belly = sim::rotate(jet_kin.attitude, {0.0, 0.0, 1.0});
        CHECK(sim::dot(diff, belly) > 20.0);
        CHECK(sim::norm(diff) < 40.0);
    }

    std::vector<sim::PresentationEvent> events;
    session.drain_events(world, events);
    CHECK(events.size() == 1);
    if (events.size() == 1) {
        CHECK(events[0].kind == sim::EventKind::DecoyReleased);
        CHECK(events[0].source_kind == wd::kind::kFlare);
    }

    bool published = false;
    for (const sim::EntityPose& p : session.entities(world)) {
        published = published || p.kind == wd::kind::kFlare;
    }
    CHECK(published);

    press(wd::decoy::kChaff);  // inside the interval: either kind waits
    press(wd::decoy::kFlare, 0.0);
    CHECK(dispenser().chaff == fl::kInitialChaff);
    CHECK(dispenser().flares == fl::kInitialFlares - 1);

    // The first went at tick 0: the next is allowed at kMinDispenseTicks.
    world.run_until(fl::kMinDispenseTicks - 1);
    press(wd::decoy::kChaff);
    CHECK(dispenser().chaff == fl::kInitialChaff);
    press(wd::decoy::kChaff);
    CHECK(dispenser().chaff == fl::kInitialChaff - 1);
    CHECK(decoys_of(world, wd::decoy::kChaff).size() == 1);

    ecs.each<fl::Dispenser>([](sim::Entity, fl::Dispenser& d) { d.flares = 0; });
    world.run_until(world.tick() + fl::kMinDispenseTicks);
    session.drain_events(world, events);
    events.clear();
    press(wd::decoy::kFlare);
    CHECK(dispenser().flares == 0);
    CHECK(decoys_of(world, wd::decoy::kFlare).size() == 1);
    session.drain_events(world, events);
    CHECK(events.empty());
}

VIPER_TEST("decoys: a drone leg dispenses its kind once when it starts") {
    for (const std::uint8_t kind : {tg::dispense::kFlare, tg::dispense::kChaff}) {
        sim::World world{11};
        wd::Environment env;
        sim::register_engine_components(world.ecs());
        wd::register_components(world.ecs());
        sim::Vehicles vehicles(world);
        const viper::weapons::WeaponLibrary library(world_dir().parent_path() / "weapons");
        tg::DroneType& drones = vehicles.add(
            std::make_unique<tg::DroneType>(world, env, library, tg::DroneData::load(world_dir())));

        tg::DroneSpawn spawn;
        spawn.lat_deg = 36.6;
        spawn.lon_deg = -115.5;
        spawn.side = 1;
        tg::Leg first;
        first.until_tick = 100;
        tg::Leg second = first;
        second.until_tick = 400;
        second.dispense = kind;
        spawn.legs = {first, second};
        const sim::Entity drone = drones.spawn(world, spawn);
        CHECK(!drone.is_null());

        world.run_until(100);
        CHECK(world.ecs().entities(sim::mask_of<wd::Decoy>()).empty());
        world.run_until(102);
        const std::vector<sim::Entity> early = decoys_of(world, kind);
        CHECK(early.size() == 1);
        if (early.size() == 1) {
            // Belly ejection, as for the jet: decoy velocity is the
            // drone's plus eject_speed along the body +z axis.
            const wd::Kinematics drone_kin = world.ecs().get<wd::Kinematics>(drone);
            const sim::Vec3 diff =
                world.ecs().get<wd::Kinematics>(early[0]).velocity - drone_kin.velocity;
            const sim::Vec3 belly = sim::rotate(drone_kin.attitude, {0.0, 0.0, 1.0});
            CHECK(sim::dot(diff, belly) > 20.0);
            CHECK(sim::norm(diff) < 40.0);
        }
        world.run_until(300);
        const std::vector<sim::Entity> out = decoys_of(world, kind);
        CHECK(out.size() == 1);
        CHECK(world.ecs().entities(sim::mask_of<wd::Decoy>()).size() == 1);
        if (out.size() == 1) {
            CHECK(world.ecs().get<wd::Signature>(out[0]).side == 1);
            CHECK(sim::norm(world.ecs().get<wd::Kinematics>(out[0]).velocity) > 150.0);
        }
    }
}
