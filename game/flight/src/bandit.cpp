#include <viper/core/dmath.hpp>
#include <viper/flight/bandit.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/fm/table.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <stdexcept>
#include <string>

namespace viper::flight {

namespace dm = core::dm;

namespace {

constexpr double kDeg = 0.017453292519943295;
constexpr double kG0 = fm::kG0;
constexpr double kMilThrottle = 0.8;    // throttle at military power
constexpr double kSpoolRate = 0.5;      // throttle travel per second the engine follows
constexpr double kPassOffset = 3000.0;  // m, AI: lateral miss distance aimed for head-on
constexpr double kSlowSpeed = 120.0;    // m/s, AI: no more climbing below this
constexpr double kSlowBand = 80.0;      // m/s, AI: climb limit grows back over this band

// Rotation with these body axes (ECEF unit vectors) as a quaternion.
sim::Quat from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) {
    const double m00 = x.x, m10 = x.y, m20 = x.z;
    const double m01 = y.x, m11 = y.y, m21 = y.z;
    const double m02 = z.x, m12 = z.y, m22 = z.z;
    const double tr = m00 + m11 + m22;
    sim::Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s};
    } else if (m00 > m11 && m00 > m22) {
        const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
        q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
    } else if (m11 > m22) {
        const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
        q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
    } else {
        const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
        q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
    }
    return sim::normalized(q);
}

// The local frame at a point: geodetic up, north and east, and the height.
struct Local {
    sim::Vec3 up, north, east;
    double height = 0.0;  // m above the ellipsoid
};

Local local_at(const sim::Vec3& ecef) {
    const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
    const sim::geo::NedFrame n = sim::geo::ned_frame(g.latitude, g.longitude);
    return {-n.down, n.north, n.east, g.height.si()};
}

// Wings-level lift direction and the right wing for a flight path `v`
// (unit): lift at bank 0 is "up" square to the path, bank turns it toward
// the right wing.
struct LiftFrame {
    sim::Vec3 level, right;
};

LiftFrame lift_frame(const sim::Vec3& v, const Local& l) {
    sim::Vec3 up = l.up - v * sim::dot(l.up, v);
    if (sim::norm(up) < 1e-6) {  // flying straight up or down
        up = l.north - v * sim::dot(l.north, v);
    }
    up = sim::normalized(up);
    return {up, sim::cross(v, up)};
}

double clamp(double x, double lo, double hi) {
    return std::min(std::max(x, lo), hi);
}

double angle_between(const sim::Vec3& a, const sim::Vec3& b) {
    return dm::atan2(sim::norm(sim::cross(a, b)), sim::dot(a, b));
}

// `dir` (unit) with its climb or dive angle limited: sin(angle) within
// [-max_down, max_up].
sim::Vec3 limit_vertical(const sim::Vec3& dir, const sim::Vec3& up, double max_up,
                         double max_down) {
    const double vertical = clamp(sim::dot(dir, up), -max_down, max_up);
    const sim::Vec3 flat = dir - up * sim::dot(dir, up);
    if (sim::norm(flat) < 1e-6) {
        return dir;
    }
    return sim::normalized(flat) * std::sqrt(1.0 - vertical * vertical) + up * vertical;
}

std::uint64_t fnv(std::uint64_t h, double v) {
    std::uint64_t bits = 0;
    std::memcpy(&bits, &v, sizeof bits);
    for (int i = 0; i < 8; ++i) {
        h ^= (bits >> (8 * i)) & 0xffU;
        h *= 0x100000001b3ULL;
    }
    return h;
}

}  // namespace

// --- data ---------------------------------------------------------------------

BanditData BanditData::load(const std::filesystem::path& csv) {
    const std::map<std::string, double> c = fm::load_constants(csv);
    const auto get = [&](const char* key) {
        const auto it = c.find(key);
        if (it == c.end()) {
            throw std::runtime_error(csv.string() + ": missing key " + key);
        }
        return it->second;
    };
    BanditData d;
    d.mass = get("mass");
    d.wing_area = get("wing_area");
    d.cl_max = get("cl_max");
    d.cl_alpha = get("cl_alpha");
    d.cd0 = get("cd0");
    d.cd0_supersonic = get("cd0_supersonic");
    d.mach_drag_rise = get("mach_drag_rise");
    d.mach_supersonic = get("mach_supersonic");
    d.induced_k = get("induced_k");
    d.thrust_mil = get("thrust_mil");
    d.thrust_max = get("thrust_max");
    d.thrust_density_exponent = get("thrust_density_exponent");
    d.thrust_mach_gain = get("thrust_mach_gain");
    d.n_max = get("n_max");
    d.n_min = get("n_min");
    d.roll_rate = get("roll_rate") * kDeg;
    d.g_onset = get("g_onset");
    d.steer_time = get("steer_time");
    d.floor_agl = get("floor_agl");
    d.fight_range = get("fight_range");
    d.defend_range = get("defend_range");
    std::uint64_t h = 0xcbf29ce484222325ULL;
    for (const auto& [key, value] : c) {  // sorted by key: stable
        for (const char ch : key) {
            h ^= static_cast<unsigned char>(ch);
            h *= 0x100000001b3ULL;
        }
        h = fnv(h, value);
    }
    d.fingerprint = h;
    return d;
}

double BanditData::zero_lift_drag(double mach) const noexcept {
    if (mach <= mach_drag_rise) {
        return cd0;
    }
    if (mach >= mach_supersonic) {
        return cd0_supersonic;
    }
    const double t = (mach - mach_drag_rise) / (mach_supersonic - mach_drag_rise);
    return cd0 + (cd0_supersonic - cd0) * t;
}

double BanditData::thrust(double throttle, double density, double mach) const noexcept {
    const double t = clamp(throttle, 0.0, 1.0);
    const double sea_level =
        t <= kMilThrottle
            ? thrust_mil * t / kMilThrottle
            : thrust_mil + (thrust_max - thrust_mil) * (t - kMilThrottle) / (1.0 - kMilThrottle);
    const double lapse = dm::pow(density / fm::kSeaLevelDensity, thrust_density_exponent) *
                         (1.0 + thrust_mach_gain * mach);
    return sea_level * lapse;
}

// --- vehicle ------------------------------------------------------------------

BanditType::BanditType(sim::World& world, const sim::Vehicles& vehicles,
                       const world::Environment& env, const BanditData& data)
    : vehicles_(vehicles), env_(env), data_(data) {
    world::register_components(world.ecs());  // the bandit mirrors into Kinematics
    world.ecs().register_component<Bandit>();
    world.ecs().register_component<BanditAi>();
    world.add_system(sim::RateGroup::Tactical, "bandit.ai", [this](sim::World& w) { think(w); });
}

namespace {

// Fictional tuning values (DR-64): the drone's signature at military power
// (heat, aspect, rcs, hardness — data/world/drone.csv) at a fighter's length
// (size 15, as the jet's): a fighter-sized hostile (side 1; the player is
// side 0) that a radar and an IR seeker both see. The kill scenarios tune
// against these. No skin-heat model yet: skin_heat stays 0, as for the drone.
const world::Signature kBanditSignature = [] {
    world::Signature s;
    s.heat = 25.0;
    s.heat_aspect = {0.2, 0.6, 1.0};
    s.rcs = {1.5, 5.0, 2.5};
    s.size = 15.0;
    s.category = world::category::kAir;
    s.side = 1;
    s.hardness = 1;
    return s;
}();

// Bandit stays the source of truth; Kinematics is its copy for the sensors.
void mirror_kinematics(world::Kinematics& k, const Bandit& b) {
    k.ecef = b.ecef;
    k.velocity = b.velocity;
    k.attitude = b.attitude;
}

// The bandit's starting Health (DR-64, fictional): a kill budget in the
// damage model's abstract points, chosen against the fuze's numbers so the
// phase's weapon can spend it. A KESTREL burst does at most 0.8 to an air
// target of hardness 1 (damage_at_centre 1 x hardness_factor_1 0.8 x the air
// category factor 1), so a fighter that takes one direct hit dies. The
// drone's 1.0 (data/world/drone.csv) predates the fuze's damage economy — no
// shipped weapon reaches it — and is not this phase's business.
constexpr double kBanditHealth = 0.5;

}  // namespace

sim::Entity BanditType::spawn(sim::World& world, const BanditSpawn& s) const {
    const sim::geo::Geodetic g{sim::radians(s.lat_deg * kDeg), sim::radians(s.lon_deg * kDeg),
                               sim::metres(s.altitude)};
    const sim::Vec3 pos = sim::geo::to_ecef(g);
    const Local l = local_at(pos);
    const double h = s.heading_deg * kDeg;
    const sim::Vec3 x = l.north * dm::cos(h) + l.east * dm::sin(h);
    Bandit b;
    b.ecef = pos;
    b.velocity = x * s.speed;
    b.attitude = from_axes(x, sim::cross(-l.up, x), -l.up);
    b.data = data_.fingerprint;
    BanditAi ai;
    ai.behaviour = s.behaviour;
    ai.target = s.target;
    ai.heading = h;
    ai.altitude = s.altitude;
    ai.speed = s.speed;
    sim::Ecs& ecs = world.ecs();
    // The killable target (W-gate P5): the fuze's damage iteration is generic
    // over Health + Kinematics + Signature — the P4 seam — so the Health
    // rides with the seam components and a burst can kill the bandit.
    const sim::Entity e =
        ecs.create<Bandit, BanditAi, world::Kinematics, world::Signature, world::Health>();
    ecs.get<Bandit>(e) = b;
    ecs.get<BanditAi>(e) = ai;
    mirror_kinematics(ecs.get<world::Kinematics>(e), b);
    ecs.get<world::Signature>(e) = kBanditSignature;
    ecs.get<world::Health>(e).value = kBanditHealth;
    return e;
}

bool BanditType::destroy(sim::World& world, sim::SimId id) {
    sim::Ecs& ecs = world.ecs();
    if (!ecs.is_registered(Bandit::kComponentId)) {
        return false;
    }
    const sim::Entity e = ecs.find(id);
    if (!ecs.alive(e) || !ecs.has<Bandit>(e)) {
        return false;
    }
    ecs.get<Bandit>(e).status = BanditStatus::Destroyed;
    return true;
}

void BanditType::step(sim::World& world) {
    const BanditData& d = data_;
    const double dt = sim::kTickSeconds;
    const sim::Ground& ground = env_.ground();
    sim::Ecs& ecs = world.ecs();
    ecs.each<Bandit, BanditAi>([&](sim::Entity self, Bandit& b, const BanditAi& ai) {
        if (b.status != BanditStatus::Flying) {
            return;
        }
        const Local l = local_at(b.ecef);
        const double speed = std::max(sim::norm(b.velocity), 1.0);
        const sim::Vec3 v = b.velocity / speed;
        const fm::Air air = fm::isa(l.height - env_.atmosphere().geoid_undulation,
                                    env_.atmosphere().delta_temperature);
        const double q = std::max(0.5 * air.density * speed * speed, 1.0);
        const double mach = speed / air.sound_speed;
        const double qs = q * d.wing_area;
        const double weight = d.mass * kG0;

        // Bank and load follow the commands at their rate limits. The load
        // is held back while the lift vector is still rolling onto the
        // wanted side.
        const double bank_error = dm::wrap_pi(ai.cmd_bank - b.bank);
        const double roll_step = d.roll_rate * dt;
        b.bank = dm::wrap_pi(b.bank + clamp(bank_error, -roll_step, roll_step));
        const double n_lift = qs * d.cl_max / weight;  // what the air can give
        const double n_hi = std::min(d.n_max, n_lift);
        const double n_lo = std::max(d.n_min, -n_lift);
        const double wanted = 1.0 + (ai.cmd_load - 1.0) * std::max(0.0, dm::cos(bank_error));
        const double target = clamp(wanted, n_lo, n_hi);
        const double onset = d.g_onset * dt;
        b.load = clamp(b.load + clamp(target - b.load, -onset, onset), n_lo, n_hi);
        const double spool = kSpoolRate * dt;
        b.throttle =
            clamp(b.throttle + clamp(ai.cmd_throttle - b.throttle, -spool, spool), 0.0, 1.0);

        const LiftFrame f = lift_frame(v, l);
        const sim::Vec3 lift = f.level * dm::cos(b.bank) + f.right * dm::sin(b.bank);
        const double cl = b.load * weight / qs;
        const double drag = qs * (d.zero_lift_drag(mach) + d.induced_k * cl * cl);
        const double thrust = d.thrust(b.throttle, air.density, mach);

        // The drawn attitude: the nose above the flight path by the angle
        // of attack the lift needs.
        const double alpha = clamp(cl / d.cl_alpha, -0.5, 0.6);
        const sim::Vec3 x = v * dm::cos(alpha) + lift * dm::sin(alpha);
        const sim::Vec3 z = -(lift * dm::cos(alpha) - v * dm::sin(alpha));
        b.attitude = from_axes(x, sim::cross(z, x), z);

        // Gravity as standard g along the local vertical (Coriolis and the
        // change of g with height are below what an L1 aircraft needs).
        const sim::Vec3 accel = v * ((thrust - drag) / d.mass) + lift * (b.load * kG0) - l.up * kG0;
        b.velocity += accel * dt;
        b.ecef += b.velocity * dt;

        sim::Vec3 up_ground{};
        if (ground.height_above(b.ecef, up_ground) <= 0.0) {
            b.status = BanditStatus::Crashed;
            b.velocity = {};
        }
        if (ecs.has<world::Kinematics>(self)) {
            mirror_kinematics(ecs.get<world::Kinematics>(self), b);
        }
    });
}

void BanditType::collect(const sim::World& world, std::vector<sim::VehicleState>& out) const {
    const sim::Ecs& ecs = world.ecs();
    ecs.each_chunk<Bandit>([&](std::uint32_t n, const sim::Entity* es, const Bandit* rows) {
        for (std::uint32_t i = 0; i < n; ++i) {
            if (rows[i].status == BanditStatus::Flying) {
                out.push_back({ecs.sim_id(es[i]), rows[i].kind, rows[i].ecef, rows[i].velocity,
                               rows[i].attitude});
            }
        }
    });
}

// --- AI -----------------------------------------------------------------------

void BanditType::think(sim::World& world) const {
    const BanditData& d = data_;
    const sim::Ground& ground = env_.ground();
    const std::vector<sim::VehicleState> states = vehicles_.states(world);
    const double now = sim::seconds(world.tick());

    world.ecs().each<Bandit, BanditAi>([&](sim::Entity, const Bandit& b, BanditAi& ai) {
        if (b.status != BanditStatus::Flying) {
            return;
        }
        const Local l = local_at(b.ecef);
        const double speed = std::max(sim::norm(b.velocity), 1.0);
        const sim::Vec3 v = b.velocity / speed;
        sim::Vec3 up_ground{};
        const double agl = ground.height_above(b.ecef, up_ground);

        sim::Vec3 want = v;
        double n_limit = 3.0;
        double throttle = 1.0;

        // Hold a heading, altitude and speed.
        const auto hold = [&](double heading) {
            const double climb = clamp((ai.altitude - l.height) * 0.002, -0.25, 0.25);
            const sim::Vec3 level = l.north * dm::cos(heading) + l.east * dm::sin(heading);
            want = level * dm::cos(climb) + l.up * dm::sin(climb);
            n_limit = 3.0;
            throttle = clamp(0.3 + (ai.speed - speed) * 0.02, 0.0, 1.0);
        };

        const sim::VehicleState* target = nullptr;
        if (ai.behaviour == BanditBehaviour::Fight) {
            for (const sim::VehicleState& s : states) {
                if (s.id == ai.target) {
                    target = &s;
                }
            }
        }

        if (target == nullptr) {
            double heading = ai.heading;
            if (ai.behaviour == BanditBehaviour::Weave && ai.weave_period > 0.0) {
                const auto half =
                    static_cast<std::int64_t>(std::floor(now / (0.5 * ai.weave_period)));
                heading += (half % 2 == 0 ? 30.0 : -30.0) * kDeg;
            }
            hold(heading);
            ai.phase = BanditPhase::Cruise;
        } else {
            const sim::Vec3 rel = target->ecef - b.ecef;
            const double range = std::max(sim::norm(rel), 1.0);
            const sim::Vec3 los = rel / range;
            const double target_speed = sim::norm(target->velocity);
            const bool behind = sim::dot(v, los) < 0.0;
            const bool pointed_at =
                target_speed > 1.0 &&
                angle_between(target->velocity / target_speed, -los) < 30.0 * kDeg;
            // Head-on, aim to pass a turn's width to the right rather than
            // at the target, to have room to come round behind it.
            const sim::Vec3 side = sim::cross(los, l.up);
            const bool head_on = pointed_at && angle_between(v, los) < 30.0 * kDeg;
            const sim::Vec3 offset = head_on ? side * kPassOffset : sim::Vec3{};
            if (range < d.defend_range && behind && pointed_at) {
                // Break: turn as hard as it can into the attacker.
                want = los;
                n_limit = d.n_max;
                ai.phase = BanditPhase::Defend;
            } else if (range > d.fight_range) {
                // Collision course.
                const double closure = -sim::dot(target->velocity - b.velocity, los);
                const double tgo = std::min(range / std::max(closure, 100.0), 60.0);
                want = sim::normalized(target->ecef + target->velocity * tgo + offset - b.ecef);
                n_limit = 4.0;
                throttle = 0.9;
                ai.phase = BanditPhase::Intercept;
            } else {
                // Lead pursuit: aim ahead of the target by half the time
                // the bandit would need to fly the range.
                const double lead = 0.5 * range / speed;
                want = sim::normalized(target->ecef + target->velocity * lead + offset - b.ecef);
                n_limit = d.n_max;
                ai.phase = BanditPhase::Engage;
            }
            // Fight mostly in the horizontal: climb at most 30 deg, less as
            // the speed runs out, dive at most 30 deg. Keeps the turn from
            // becoming a loop that trades all its speed for height.
            const double energy = clamp((speed - kSlowSpeed) / kSlowBand, 0.0, 1.0);
            want = limit_vertical(want, l.up, 0.5 * energy, 0.5);
        }

        // The ground comes first: low and not climbing, pull up.
        if (agl < d.floor_agl && sim::dot(v, l.up) < 0.2) {
            sim::Vec3 flat = v - l.up * sim::dot(v, l.up);
            flat = sim::norm(flat) > 1e-6 ? sim::normalized(flat) : l.north;
            want = sim::normalized(flat + l.up * 0.6);
            n_limit = d.n_max;
            throttle = 1.0;
            ai.phase = BanditPhase::Recover;
        }

        // Put the lift vector where it turns the flight path onto `want`
        // within steer_time, plus what holds the path against gravity.
        const double along = sim::dot(v, want);
        const sim::Vec3 perp = want - v * along;
        const double off = sim::norm(perp);
        const double angle = dm::atan2(off, along);
        sim::Vec3 turn{};
        if (off > 1e-9) {
            turn = perp / off * std::min(angle * speed / d.steer_time, n_limit * kG0);
        }
        const sim::Vec3 gravity = l.up * -kG0;
        const sim::Vec3 needed = turn - (gravity - v * sim::dot(gravity, v));
        const double a = sim::norm(needed);
        if (a > 1e-9) {
            const sim::Vec3 dir = needed / a;
            const LiftFrame f = lift_frame(v, l);
            ai.cmd_bank = dm::atan2(sim::dot(dir, f.right), sim::dot(dir, f.level));
            ai.cmd_load = std::min(a / kG0, n_limit);
        } else {
            ai.cmd_load = 0.0;
        }
        ai.cmd_throttle = throttle;
    });
}

}  // namespace viper::flight
