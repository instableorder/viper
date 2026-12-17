#include <viper/core/dmath.hpp>
#include <viper/core/profile.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/geo.hpp>
#include <viper/testbed/testbed.hpp>

#include <algorithm>
#include <vector>

// VIPER_DET_PERTURB_ORDER exists only for the determinism self-test: it sums
// the same acceleration terms in a different order, which must change the
// hashes (tests/CMakeLists.txt builds a variant with it).

namespace viper::testbed {

namespace {

using sim::Vec3;
namespace dm = core::dm;

constexpr std::uint64_t kStreamEntity = 0x454e54ULL;    // "ENT"
constexpr std::uint64_t kStreamDirector = 0x444952ULL;  // "DIR"
constexpr std::uint64_t kStreamSetup = 0x534554ULL;     // "SET"

struct Tunings {
    sim::TunableHandle climb_gain;
    sim::TunableHandle vertical_damping;
    sim::TunableHandle speed_gain;
    sim::TunableHandle fuel_base;
    sim::TunableHandle fuel_per_speed;
    sim::TunableHandle player_thrust;
    sim::TunableHandle jink_per_mille;
    sim::TunableHandle respawns_per_second;
};

double clamp(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

double altitude_of(const Vec3& p) {
    return sim::norm(p) - sim::geo::kSemiMajor;
}

// Spawn one AI aircraft at a random place on the globe, flying level.
sim::Entity spawn_ai(sim::World& world, core::Pcg32& rng, sim::PersistentId airframe) {
    sim::Ecs& ecs = world.ecs();
    const sim::Entity e =
        ecs.create<sim::PersistentRef, Position, Velocity, Autopilot, RandomStream, Kinematics>();
    const double lat = rng.next_double(-1.2, 1.2);
    const double lon = rng.next_double(-dm::kPi, dm::kPi);
    const double alt = rng.next_double(1000.0, 12000.0);
    const double heading = rng.next_double(-dm::kPi, dm::kPi);
    const double speed = rng.next_double(150.0, 300.0);
    const Vec3 p = sim::geo::to_ecef({sim::radians(lat), sim::radians(lon), sim::metres(alt)});
    const sim::geo::NedFrame ned = sim::geo::ned_frame(sim::radians(lat), sim::radians(lon));
    const Vec3 v = ned.north * (speed * dm::cos(heading)) + ned.east * (speed * dm::sin(heading));

    ecs.get<sim::PersistentRef>(e).id = airframe;
    ecs.get<Position>(e).ecef = p;
    ecs.get<Velocity>(e).ecef = v;
    ecs.get<Autopilot>(e) = {alt, speed, rng.next_double(-3.0, 3.0)};
    ecs.get<RandomStream>(e).rng = world.make_stream(ecs.sim_id(e).value, kStreamEntity);
    return e;
}

void physics(sim::World& world, const Tunings& tu) {
    VIPER_PROFILE_ZONE("testbed.physics");
    constexpr double dt = sim::kTickSeconds;
    const double k_climb = world.tunables().get(tu.climb_gain);
    const double k_damp = world.tunables().get(tu.vertical_damping);
    const double k_speed = world.tunables().get(tu.speed_gain);
    const double thrust_max = world.tunables().get(tu.player_thrust);
    sim::Ecs& ecs = world.ecs();

    const auto integrate = [&](Position& p, Velocity& v, const Autopilot& ap, double extra_up,
                               double extra_forward, double extra_left) {
        const double r = sim::norm(p.ecef);
        const Vec3 up = p.ecef / r;
        const Vec3 g = sim::geo::gravity_ecef(p.ecef);
        const double v_up = sim::dot(v.ecef, up);
        const Vec3 horiz = v.ecef - up * v_up;
        const double s = sim::norm(horiz);
        const Vec3 fwd = s > 1e-6 ? horiz / s : Vec3{};
        const Vec3 left = sim::cross(up, fwd);
        const double alt = r - sim::geo::kSemiMajor;

        // "Lift" cancels the vertical part of gravity and chases the target altitude.
        const double a_up =
            -sim::dot(g, up) + k_climb * (ap.target_altitude - alt) - k_damp * v_up + extra_up;
        const double a_fwd = k_speed * (ap.target_speed - s) + extra_forward;
        const double a_left = ap.turn_accel + extra_left;
        const Vec3 cor = sim::geo::coriolis_ecef(v.ecef);
#if defined(VIPER_DET_PERTURB_ORDER)
        const Vec3 a = g + ((up * a_up + fwd * a_fwd) + (left * a_left + cor));
#else
        const Vec3 a = (((g + up * a_up) + fwd * a_fwd) + left * a_left) + cor;
#endif
        v.ecef += a * dt;
        p.ecef += v.ecef * dt;
    };

    ecs.each_chunk<Position, Velocity, Autopilot>(
        [&](std::uint32_t n, const sim::Entity* es, Position* p, Velocity* v, Autopilot* ap) {
            // Every row of a chunk has the same components: test once per chunk.
            const bool player = ecs.has<PlayerControls>(es[0]);
            for (std::uint32_t i = 0; i < n; ++i) {
                double up = 0.0;
                double fwd = 0.0;
                double left = 0.0;
                if (player) {
                    const PlayerControls& pc = ecs.get<PlayerControls>(es[i]);
                    fwd = thrust_max * pc.engine;
                    up = 20.0 * pc.pitch;
                    left = -8.0 * pc.roll;
                }
                integrate(p[i], v[i], ap[i], up, fwd, left);
            }
        });
}

void systems(sim::World& world, const Tunings& tu) {
    VIPER_PROFILE_ZONE("testbed.systems");
    constexpr double dt = 1.0 / 100.0;
    const double burn_base = world.tunables().get(tu.fuel_base);
    const double burn_speed = world.tunables().get(tu.fuel_per_speed);
    sim::Ecs& ecs = world.ecs();
    sim::Registry& reg = world.registry();

    ecs.each<PlayerControls>([](sim::Entity, PlayerControls& pc) {
        pc.engine += (pc.throttle - pc.engine) * 0.05;  // first-order spool
    });

    ecs.each_chunk<sim::PersistentRef, Position, Velocity, Kinematics>(
        [&](std::uint32_t n, const sim::Entity*, const sim::PersistentRef* ref, const Position* p,
            const Velocity* v, Kinematics* k) {
            for (std::uint32_t i = 0; i < n; ++i) {
                k[i].speed = sim::norm(v[i].ecef);
                k[i].altitude = altitude_of(p[i].ecef);
                Airframe* af = reg.direct<Airframe>(ref[i].id);
                if (af == nullptr) {
                    continue;
                }
                af->fuel_kg -= (burn_base + burn_speed * k[i].speed) * dt;
                if (af->fuel_kg < 0.0) {
                    af->fuel_kg = 3200.0;  // "refuelled"
                }
                af->hours += dt / 3600.0;
            }
        });
}

void tactical(sim::World& world, const Tunings& tu) {
    VIPER_PROFILE_ZONE("testbed.tactical");
    const auto per_mille = static_cast<std::uint32_t>(world.tunables().get(tu.jink_per_mille));
    world.ecs().each<RandomStream, Autopilot>(
        [per_mille](sim::Entity, RandomStream& rs, Autopilot& ap) {
            if (rs.rng.next_below(1000U) < per_mille) {
                ap.turn_accel = rs.rng.next_double(-3.0, 3.0);
            }
            if (rs.rng.next_below(1000U) == 0U) {
                ap.target_altitude = rs.rng.next_double(500.0, 13000.0);
                ap.target_speed = rs.rng.next_double(150.0, 300.0);
            }
        });
}

void campaign(sim::World& world, const Tunings& tu) {
    VIPER_PROFILE_ZONE("testbed.campaign");
    sim::Ecs& ecs = world.ecs();
    sim::Registry& reg = world.registry();

    sim::Entity director_entity;
    ecs.each<Director>([&](sim::Entity e, Director&) { director_entity = e; });
    if (director_entity.is_null()) {
        return;
    }
    // Copy the stream out: the director's row may move while entities churn.
    Director director = ecs.get<Director>(director_entity);
    core::Pcg32& rng = director.rng;

    // Stock transfers between units, as registry transactions.
    auto& stocks = reg.table<Stock>();
    std::vector<sim::PersistentId> stock_ids;
    stock_ids.reserve(stocks.size());
    stocks.each([&](sim::PersistentId id, const Stock&) { stock_ids.push_back(id); });
    if (stock_ids.size() >= 2) {
        const auto n_stocks = static_cast<std::uint32_t>(stock_ids.size());
        for (int t = 0; t < 50; ++t) {
            reg.begin();
            Stock* from = reg.edit<Stock>(stock_ids[rng.next_below(n_stocks)]);
            Stock* to = reg.edit<Stock>(stock_ids[rng.next_below(n_stocks)]);
            const auto amount = static_cast<std::int64_t>(rng.next_below(40U));
            from->count -= amount;
            to->count += amount;
            if (from->count < 0) {
                reg.rollback();
            } else {
                reg.commit();
            }
        }
    }

    // Respawn a few AI aircraft: destroy, then create with the same airframe.
    const auto respawns = static_cast<std::uint32_t>(world.tunables().get(tu.respawns_per_second));
    for (std::uint32_t k = 0; k < respawns; ++k) {
        std::vector<sim::Entity> ai = ecs.entities(sim::mask_of<RandomStream>());
        if (ai.empty()) {
            break;
        }
        const sim::Entity victim = ai[rng.next_below(static_cast<std::uint32_t>(ai.size()))];
        const sim::PersistentId airframe = ecs.get<sim::PersistentRef>(victim).id;
        ecs.destroy(victim);
        (void)spawn_ai(world, rng, airframe);
        ++director.respawns;
    }

    // Damage and repair: moves entities between archetypes.
    std::vector<sim::Entity> ai = ecs.entities(sim::mask_of<RandomStream>());
    for (int k = 0; k < 5 && !ai.empty(); ++k) {
        const sim::Entity e = ai[rng.next_below(static_cast<std::uint32_t>(ai.size()))];
        if (ecs.has<Damaged>(e)) {
            ecs.remove<Damaged>(e);
        } else {
            ecs.add<Damaged>(e, {1U + rng.next_below(3U)});
        }
    }

    ecs.get<Director>(director_entity) = director;
}

void rebuild_derived(sim::World& world) {
    world.ecs().each<Position, Velocity, Kinematics>(
        [](sim::Entity, const Position& p, const Velocity& v, Kinematics& k) {
            k.speed = sim::norm(v.ecef);
            k.altitude = altitude_of(p.ecef);
        });
}

void set_player(sim::World& world, sim::CommandType type, double value) {
    world.ecs().each<PlayerControls>([&](sim::Entity, PlayerControls& pc) {
        switch (type) {
            case command::kThrottle: pc.throttle = clamp(value, 0.0, 1.0); break;
            case command::kPitch: pc.pitch = clamp(value, -1.0, 1.0); break;
            case command::kRoll: pc.roll = clamp(value, -1.0, 1.0); break;
            default: break;
        }
    });
}

}  // namespace

void register_types(sim::World& world) {
    sim::Ecs& ecs = world.ecs();
    sim::register_engine_components(ecs);
    ecs.register_component<Position>();
    ecs.register_component<Velocity>();
    ecs.register_component<Autopilot>();
    ecs.register_component<RandomStream>();
    ecs.register_component<Damaged>();
    ecs.register_component<PlayerControls>();
    ecs.register_component<Director>();
    ecs.register_component<Kinematics>();

    world.registry().register_record<Airframe>();
    world.registry().register_record<Stock>();

    sim::Tunables& t = world.tunables();
    Tunings tu;
    tu.climb_gain = t.add(
        {"testbed.climb_gain", 0.02, 0.0, 1.0, "1/s^2", "altitude error to vertical acceleration"});
    tu.vertical_damping =
        t.add({"testbed.vertical_damping", 0.4, 0.0, 5.0, "1/s", "vertical speed damping"});
    tu.speed_gain =
        t.add({"testbed.speed_gain", 0.5, 0.0, 5.0, "1/s", "speed error to forward acceleration"});
    tu.fuel_base = t.add({"testbed.fuel_burn_base", 0.5, 0.0, 10.0, "kg/s", "idle fuel flow"});
    tu.fuel_per_speed = t.add({"testbed.fuel_burn_per_speed", 0.002, 0.0, 0.1, "kg/m",
                               "extra fuel flow per m/s of speed"});
    tu.player_thrust = t.add(
        {"testbed.player_thrust", 40.0, 0.0, 200.0, "m/s^2", "player acceleration at full engine"});
    tu.jink_per_mille = t.add({"testbed.jink_per_mille", 50.0, 0.0, 1000.0, "1/1000",
                               "chance per AI per 10 Hz tick of a new turn rate"});
    tu.respawns_per_second = t.add({"testbed.respawns_per_second", 5.0, 0.0, 100.0, "1/s",
                                    "AI aircraft destroyed and respawned each second"});

    world.add_system(sim::RateGroup::Physics, "testbed.physics",
                     [tu](sim::World& w) { physics(w, tu); });
    world.add_system(sim::RateGroup::Systems, "testbed.systems",
                     [tu](sim::World& w) { systems(w, tu); });
    world.add_system(sim::RateGroup::Tactical, "testbed.tactical",
                     [tu](sim::World& w) { tactical(w, tu); });
    world.add_system(sim::RateGroup::Campaign, "testbed.campaign",
                     [tu](sim::World& w) { campaign(w, tu); });

    for (const sim::CommandType type : {command::kThrottle, command::kPitch, command::kRoll}) {
        world.on_command(
            type, [](sim::World& w, const sim::Command& c) { set_player(w, c.type, c.value); });
    }
    world.on_loaded(rebuild_derived);
}

void populate(sim::World& world, const Config& config) {
    sim::Registry& reg = world.registry();
    sim::Ecs& ecs = world.ecs();
    core::Pcg32 rng = world.make_stream(0, kStreamSetup);

    constexpr std::uint64_t kUnits = 50;
    std::vector<sim::PersistentId> airframes;
    airframes.reserve(config.airframes);
    for (std::uint32_t i = 0; i < config.airframes; ++i) {
        airframes.push_back(reg.insert(Airframe{i % kUnits, 3200.0, rng.next_double(0.0, 3000.0)}));
    }
    for (std::uint32_t i = 0; i < config.stocks; ++i) {
        (void)reg.insert(Stock{i % kUnits, rng.next_below(64U),
                               static_cast<std::int64_t>(rng.next_below(500U))});
    }

    const sim::Entity director = ecs.create<Director>();
    ecs.get<Director>(director).rng = world.make_stream(0, kStreamDirector);

    for (std::uint32_t i = 0; i < config.entities; ++i) {
        const sim::PersistentId af =
            airframes.empty() ? sim::PersistentId{} : airframes[i % airframes.size()];
        const sim::Entity e = spawn_ai(world, rng, af);
        if (i == 0) {
            // The player: commands, not a random stream, steer it.
            ecs.remove<RandomStream>(e);
            ecs.add<PlayerControls>(e, {});
        }
    }
    rebuild_derived(world);
}

PlayerView player_view(const sim::World& world) {
    PlayerView view;
    world.ecs().each_chunk<PlayerControls, Position, Velocity, sim::PersistentRef>(
        [&](std::uint32_t n, const sim::Entity*, const PlayerControls* pc, const Position* p,
            const Velocity* v, const sim::PersistentRef* ref) {
            if (n == 0) {
                return;
            }
            view.ecef = p[0].ecef;
            view.velocity = v[0].ecef;
            view.engine = pc[0].engine;
            if (const Airframe* af = world.registry().get<Airframe>(ref[0].id)) {
                view.fuel_kg = af->fuel_kg;
            }
        });
    return view;
}

std::vector<sim::EntityPose> entities(const sim::World& world) {
    std::vector<sim::EntityPose> out;
    world.ecs().each_chunk<Position, Velocity>(
        [&](std::uint32_t n, const sim::Entity* e, const Position* p, const Velocity* v) {
            for (std::uint32_t i = 0; i < n; ++i) {
                out.push_back({e[i].bits, 0, p[i].ecef, v[i].ecef, {}});
            }
        });
    std::sort(out.begin(), out.end(),
              [](const sim::EntityPose& a, const sim::EntityPose& b) { return a.id < b.id; });
    return out;
}

}  // namespace viper::testbed
