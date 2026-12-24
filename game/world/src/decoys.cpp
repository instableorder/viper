#include <viper/core/profile.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/fm/table.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>
#include <viper/world/decoys.hpp>

#include <algorithm>

namespace viper::world {

namespace {

DecoySpec load_spec(const std::filesystem::path& csv) {
    const auto c = fm::load_constants(csv);
    DecoySpec s;
    s.peak = fm::constant(c, "peak");
    s.end = fm::constant(c, "end");
    s.rise_time = fm::constant(c, "rise_time");
    s.hold_time = fm::constant(c, "hold_time");
    s.decay_time = fm::constant(c, "decay_time");
    s.drag_area_over_mass = fm::constant(c, "drag_area_over_mass");
    s.eject_speed = fm::constant(c, "eject_speed");
    s.size = fm::constant(c, "size");
    return s;
}

}  // namespace

double DecoySpec::strength(double age) const noexcept {
    if (age < rise_time) {
        return peak * std::max(age, 0.0) / rise_time;
    }
    const double decaying = age - rise_time - hold_time;
    if (decaying <= 0.0) {
        return peak;
    }
    return decaying < decay_time ? peak + (end - peak) * decaying / decay_time : end;
}

DecoyData DecoyData::load(const std::filesystem::path& world_dir) {
    return {load_spec(world_dir / "flare.csv"), load_spec(world_dir / "chaff.csv")};
}

sim::Entity create_decoy(sim::World& world, std::uint8_t kind, const sim::Vec3& ecef,
                         const sim::Vec3& velocity, double drag_area_over_mass, std::uint8_t side,
                         std::uint32_t tick) {
    sim::Ecs& ecs = world.ecs();
    const sim::Entity e = ecs.create<Kinematics, Signature, Decoy>();
    Kinematics& kin = ecs.get<Kinematics>(e);
    kin = Kinematics{};
    kin.ecef = ecef;
    kin.velocity = velocity;
    Signature& sig = ecs.get<Signature>(e);
    sig = Signature{};
    sig.heat_aspect = {1.0, 1.0, 1.0};
    sig.category = category::kDecoy;
    sig.side = side;
    ecs.get<Decoy>(e) = {kind, tick, drag_area_over_mass};
    return e;
}

void collect_decoys(const sim::World& world, std::vector<sim::EntityPose>& out) {
    const std::size_t first = out.size();
    world.ecs().each_chunk<Decoy, Kinematics>(
        [&](std::uint32_t n, const sim::Entity* es, const Decoy* decoys, const Kinematics* kin) {
            for (std::uint32_t i = 0; i < n; ++i) {
                sim::EntityPose p;
                p.id = world.ecs().sim_id(es[i]).value;
                p.kind = decoys[i].kind == decoy::kFlare ? kind::kFlare : kind::kChaff;
                p.ecef = kin[i].ecef;
                p.velocity = kin[i].velocity;
                p.attitude = kin[i].attitude;
                p.visual.speed = sim::norm(kin[i].velocity);
                out.push_back(p);
            }
        });
    std::sort(out.begin() + static_cast<std::ptrdiff_t>(first), out.end(),
              [](const sim::EntityPose& a, const sim::EntityPose& b) { return a.id < b.id; });
}

DecoySystem::DecoySystem(sim::World& world, const Environment& env,
                         const std::filesystem::path& world_dir)
    : env_(env), data_(DecoyData::load(world_dir)) {
    world.add_system(sim::RateGroup::Physics, "world.decoys", [this](sim::World& w) {
        VIPER_PROFILE_ZONE("world.decoys");
        step(w);
    });
}

void DecoySystem::step(sim::World& world) {
    constexpr double dt = sim::kTickSeconds;
    const auto now = static_cast<std::uint32_t>(world.tick());
    expired_.clear();
    world.ecs().each<Decoy, Kinematics, Signature>(
        [&](sim::Entity e, const Decoy& d, Kinematics& kin, Signature& sig) {
            const DecoySpec& spec = data_.of(d.kind);
            // The age of the state this step publishes.
            const double age = static_cast<double>(now - d.born_tick + 1U) * dt;
            if (age >= spec.lifetime()) {
                expired_.push_back(e);
                return;
            }
            const sim::Vec3 wind = env_.wind_ecef(kin.ecef);
            sim::Vec3 air_velocity = kin.velocity - wind + env_.down(kin.ecef) * (fm::kG0 * dt);
            // Drag taken implicitly: chaff is so draggy that an explicit step
            // could reverse its velocity for some tuning values.
            const double k = 0.5 * env_.air(kin.ecef).density * d.drag_area_over_mass;
            air_velocity = air_velocity / (1.0 + k * sim::norm(air_velocity) * dt);
            const sim::Vec3 velocity = wind + air_velocity;
            kin.acceleration = (velocity - kin.velocity) / dt;
            kin.velocity = velocity;
            kin.ecef += velocity * dt;

            const double strength = spec.strength(age);
            if (d.kind == decoy::kFlare) {
                sig.heat = strength;
            } else {
                sig.rcs = {strength, strength, strength};
            }
            sig.size = spec.size;
        });
    for (const sim::Entity e : expired_) {
        world.ecs().destroy(e);
    }
}

}  // namespace viper::world
