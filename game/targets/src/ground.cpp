#include <viper/core/dmath.hpp>
#include <viper/sim/geo.hpp>
#include <viper/targets/ground.hpp>
#include <viper/world/components.hpp>

namespace viper::targets {

namespace {

// The object's reference point stands this far above the surface: a point
// exactly on it can round to below, which every line of sight reads as masked.
constexpr double kCentreHeight = 0.5;  // m

}  // namespace

sim::Entity spawn_ground_object(sim::World& world, const world::Environment& env,
                                const GroundSpawn& spawn) {
    constexpr double kRad = 0.017453292519943295;
    const double lat = spawn.lat_deg * kRad;
    const double lon = spawn.lon_deg * kRad;
    const auto at = [&](double height) {
        return sim::geo::to_ecef({sim::radians(lat), sim::radians(lon), sim::metres(height)});
    };
    const double surface = -env.height_above_ground(at(0.0));

    sim::Ecs& ecs = world.ecs();
    const sim::Entity e = ecs.create<world::Kinematics, world::Signature, world::Health>();
    world::Kinematics& kin = ecs.get<world::Kinematics>(e);
    kin.ecef = at(surface + kCentreHeight);
    // Body (north, east, down) -> ECEF: yaw by the longitude, then pitch by
    // -(latitude + 90 deg).
    const double half_pitch = -0.5 * (lat + 0.5 * core::dm::kPi);
    const sim::Quat yaw{core::dm::cos(0.5 * lon), 0.0, 0.0, core::dm::sin(0.5 * lon)};
    const sim::Quat pitch{core::dm::cos(half_pitch), 0.0, core::dm::sin(half_pitch), 0.0};
    kin.attitude = sim::normalized(yaw * pitch);

    world::Signature& sig = ecs.get<world::Signature>(e);
    sig.size = spawn.size;
    sig.heat = spawn.heat;
    sig.heat_aspect = {1.0, 1.0, 1.0};
    sig.rcs = spawn.rcs;
    sig.hardness = spawn.hardness;
    sig.side = spawn.side;
    sig.category = world::category::kGround;
    ecs.get<world::Health>(e).value = spawn.health;
    return e;
}

}  // namespace viper::targets
