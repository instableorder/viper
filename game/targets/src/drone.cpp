// The target drone (W03): a scripted point mass that flies honestly enough
// for scenario tests. See drone.hpp for the model; this file holds the data
// loading, the spawn, the Physics step and the vehicle interface.
#include <viper/core/dmath.hpp>
#include <viper/core/log.hpp>
#include <viper/fm/atmosphere.hpp>
#include <viper/fm/table.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/world.hpp>
#include <viper/targets/drone.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>

namespace viper::targets {

namespace dm = core::dm;

namespace {

constexpr double kDeg = 0.017453292519943295;
constexpr double kG0 = fm::kG0;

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

// The until::kThreatBearing condition ends the leg within this many degrees of
// until_value: a bearing is an angle in [0, 180], so "bears 180" is only
// reachable from below, and a tick-exact comparison would never fire there.
constexpr double kUntilBearingTolDeg = 1.0;

}  // namespace

// --- data ---------------------------------------------------------------------

DroneData DroneData::load(const std::filesystem::path& world_dir) {
    const std::filesystem::path csv = world_dir / "drone.csv";
    const std::map<std::string, double> c = fm::load_constants(csv);
    const auto get = [&c, &csv](const char* key) {
        const auto it = c.find(key);
        if (it == c.end()) {
            throw std::runtime_error(csv.string() + ": missing key " + key);
        }
        return it->second;
    };
    DroneData d;
    d.mass = get("mass");
    d.wing_area = get("wing_area");
    d.cl_max = get("cl_max");
    d.cd0 = get("cd0");
    d.cd0_supersonic = get("cd0_supersonic");
    d.mach_drag_rise = get("mach_drag_rise");
    d.mach_supersonic = get("mach_supersonic");
    d.induced_k = get("induced_k");
    d.n_max = get("n_max");
    d.n_min = get("n_min");
    d.idle_fraction = get("idle_fraction");
    d.heat_idle = get("heat_idle");
    d.heat_mil = get("heat_mil");
    d.heat_ab = get("heat_ab");
    d.heat_aspect = {get("heat_nose"), get("heat_beam"), get("heat_tail")};
    d.rcs = {get("rcs_nose"), get("rcs_beam"), get("rcs_tail")};
    d.size = get("size");
    d.hardness = static_cast<std::uint8_t>(get("hardness"));
    d.health = get("health");
    d.twr_mil = fm::load_table2(world_dir / "drone_twr_mil.csv");
    d.twr_ab = fm::load_table2(world_dir / "drone_twr_ab.csv");
    d.decoys = world::DecoyData::load(world_dir);
    d.receiver_threshold = threats::load_receiver_threshold(world_dir);
    return d;
}

double DroneData::zero_lift_drag(double mach) const noexcept {
    if (mach <= mach_drag_rise) {
        return cd0;
    }
    if (mach >= mach_supersonic) {
        return cd0_supersonic;
    }
    const double t = (mach - mach_drag_rise) / (mach_supersonic - mach_drag_rise);
    return cd0 + (cd0_supersonic - cd0) * t;
}

double DroneData::thrust_per_weight(double throttle, double mach, double altitude) const noexcept {
    const double t = clamp(throttle, 0.0, 2.0);
    const double mil = twr_mil(mach, altitude);
    if (t <= 1.0) {
        // Idle to military: linear between idle_fraction of military and it.
        const double idle = idle_fraction * mil;
        return idle + (mil - idle) * t;
    }
    // Military to afterburner: linear between the two tables.
    const double ab = twr_ab(mach, altitude);
    return mil + (ab - mil) * (t - 1.0);
}

double DroneData::heat(double throttle) const noexcept {
    const double t = clamp(throttle, 0.0, 2.0);
    if (t <= 1.0) {
        return heat_idle + (heat_mil - heat_idle) * t;
    }
    return heat_mil + (heat_ab - heat_mil) * (t - 1.0);
}

double DroneData::trim_throttle(double speed, double altitude, double density,
                                double sound_speed) const noexcept {
    const double v = std::max(speed, 1.0);
    const double q = std::max(0.5 * density * v * v, 1.0);
    const double weight = mass * kG0;
    const double mach = v / sound_speed;
    // What level 1 g flight needs: drag over weight, the drag from the polar
    // at the load factor 1.
    const double cl = weight / (q * wing_area);
    const double need = (zero_lift_drag(mach) + induced_k * cl * cl) * q * wing_area / weight;
    // Invert the piecewise-linear throttle -> thrust to weight curve of
    // thrust_per_weight().
    const double mil = twr_mil(mach, altitude);
    const double idle = idle_fraction * mil;
    if (need <= idle) {
        return 0.0;
    }
    if (need <= mil) {
        return (need - idle) / (mil - idle);
    }
    const double ab = twr_ab(mach, altitude);
    if (need >= ab || ab <= mil) {
        return 2.0;
    }
    return 1.0 + (need - mil) / (ab - mil);
}

// --- spawning ------------------------------------------------------------------

sim::Entity spawn_drone(sim::World& world, const world::Environment& env, const DroneData& data,
                        const DroneSpawn& spawn) {
    if (spawn.legs.size() > kMaxLegs) {
        return {};
    }
    for (const Leg& leg : spawn.legs) {
        // An unknown trigger, dispense or until value would freeze the script
        // or misbehave: refuse the whole spawn rather than fly it half-known.
        if (leg.trigger > trigger::kOnSeekerActive || leg.dispense > dispense::kChaff ||
            leg.until_kind > until::kThreatRange) {
            return {};
        }
    }
    const sim::geo::Geodetic g{sim::radians(spawn.lat_deg * kDeg),
                               sim::radians(spawn.lon_deg * kDeg), sim::metres(spawn.altitude)};
    const sim::Vec3 pos = sim::geo::to_ecef(g);
    const Local l = local_at(pos);
    const double h = spawn.heading_deg * kDeg;
    const sim::Vec3 x = sim::normalized(l.north * dm::cos(h) + l.east * dm::sin(h));
    const double speed = std::max(spawn.speed, 1.0);

    // The throttle the drone holds with no script: the one at which thrust
    // equals drag in level 1 g flight at the spawn point.
    const double height_msl = g.height.si() - env.atmosphere().geoid_undulation;
    const fm::Air air = fm::isa(height_msl, env.atmosphere().delta_temperature);
    const double hold = data.trim_throttle(speed, height_msl, air.density, air.sound_speed);

    Drone d;
    for (std::size_t i = 0; i < spawn.legs.size(); ++i) {
        d.legs[i] = spawn.legs[i];
    }
    d.leg_count = static_cast<std::uint8_t>(spawn.legs.size());
    d.spawn_tick = world.tick();
    d.hold_throttle = static_cast<float>(hold);
    d.mass = data.mass;

    sim::Ecs& ecs = world.ecs();
    // Emitter and Designation stay zeroed: the drone neither radiates nor
    // designates.
    const sim::Entity e = ecs.create<world::Kinematics, world::Signature, world::Health, Drone,
                                     world::Emitter, world::Designation>();
    world::Kinematics& kin = ecs.get<world::Kinematics>(e);
    kin.ecef = pos;
    kin.velocity = x * speed;
    const LiftFrame f = lift_frame(x, l);
    kin.attitude = from_axes(x, sim::cross(-f.level, x), -f.level);

    world::Signature& sig = ecs.get<world::Signature>(e);
    sig.heat = data.heat(hold);
    sig.heat_aspect = data.heat_aspect;
    sig.rcs = data.rcs;
    sig.size = data.size;
    sig.category = world::category::kAir;
    sig.side = spawn.side;
    sig.hardness = data.hardness;
    // No skin-heat model for the drone yet: skin_heat stays 0.

    ecs.get<world::Health>(e).value = data.health;
    ecs.add(e, d);
    return e;
}

// --- the vehicle type -------------------------------------------------------------

DroneType::DroneType(sim::World& world, const world::Environment& env,
                     const weapons::WeaponLibrary& library, const DroneData& data)
    : env_(env), library_(library), data_(data) {
    weapons::register_components(world.ecs());
    world.ecs().register_component<Drone>();
}

DroneType::Heard DroneType::listen(Drone& drone, sim::SimId id, const world::Kinematics& kin) {
    Heard out;
    const bool listens = std::any_of(
        drone.legs.begin() + drone.leg, drone.legs.begin() + drone.leg_count, [](const Leg& l) {
            return l.trigger == trigger::kOnLaunchDetected || l.trigger == trigger::kOnSeekerActive;
        });
    if (!listens) {
        return out;
    }
    heard_.clear();
    sources_.heard_by(env_, data_.receiver_threshold, id, kin, heard_);
    std::erase_if(heard_, [](const threats::Threat& t) {
        return t.kind != threats::ThreatKind::Illumination &&
               t.kind != threats::ThreatKind::ActiveSeeker;
    });
    std::ranges::sort(heard_, [](const threats::Threat& a, const threats::Threat& b) {
        return a.source < b.source;
    });

    std::array<sim::SimId, kMaxLaunchSources> now{};
    for (std::size_t i = 0; i < std::min(heard_.size(), now.size()); ++i) {
        now[i] = heard_[i].source;
        out.new_launch = out.new_launch || std::ranges::find(drone.launch_sources, now[i]) ==
                                               drone.launch_sources.end();
    }
    out.seeker = std::ranges::any_of(heard_, [](const threats::Threat& t) {
        return t.kind == threats::ThreatKind::ActiveSeeker;
    });
    drone.launch_sources = now;
    return out;
}

void DroneType::step(sim::World& world) {
    const DroneData& d = data_;
    const double dt = sim::kTickSeconds;
    const sim::Ground& ground = env_.ground();
    const sim::Tick now = world.tick();

    // The threats for the triggers, rebuilt every step: every munition
    // (Signature category Munition) and its side.
    threats_.clear();
    world.ecs().each_chunk<world::Signature, world::Kinematics>(
        [&](std::uint32_t n, const sim::Entity*, const world::Signature* sigs,
            const world::Kinematics* kin) {
            for (std::uint32_t i = 0; i < n; ++i) {
                if (sigs[i].category == world::category::kMunition) {
                    threats_.push_back({kin[i].ecef, sigs[i].side});
                }
            }
        });
    const auto hostile_within = [&](const sim::Vec3& from, std::uint8_t side,
                                    double range_m) noexcept {
        for (const Threat& t : threats_) {
            if (t.side != side && sim::norm(t.ecef - from) < range_m) {
                return true;
            }
        }
        return false;
    };
    // The nearest hostile munition (another side): what the until conditions
    // read. Null when no threat is out.
    const auto nearest_hostile = [&](const sim::Vec3& from,
                                     std::uint8_t side) noexcept -> const Threat* {
        const Threat* best = nullptr;
        double best_range = 0.0;
        for (const Threat& t : threats_) {
            if (t.side == side) {
                continue;
            }
            const double r = sim::norm(t.ecef - from);
            if (best == nullptr || r < best_range) {
                best = &t;
                best_range = r;
            }
        }
        return best;
    };

    sources_.gather(world, library_);

    releases_.clear();
    world.ecs().each<Drone, world::Kinematics, world::Signature, world::Health>(
        [&](sim::Entity e, Drone& drone, world::Kinematics& kin, world::Signature& sig,
            world::Health& health) {
            if (drone.crashed) {
                return;  // on the ground, stopped
            }
            const sim::SimId id = world.ecs().sim_id(e);
            const Local l = local_at(kin.ecef);
            const double height_msl = l.height - env_.atmosphere().geoid_undulation;
            const fm::Air air = fm::isa(height_msl, env_.atmosphere().delta_temperature);
            const double speed = std::max(sim::norm(kin.velocity), 1.0);
            const sim::Vec3 v = kin.velocity / speed;
            const double q = std::max(0.5 * air.density * speed * speed, 1.0);
            const double mach = speed / air.sound_speed;
            const double qs = q * d.wing_area;
            const double weight = drone.mass * kG0;

            if (health.dead) {
                // A dead drone flies ballistically: gravity and zero-lift
                // drag, no thrust, no lift, no script. The engine is cold.
                const double drag = qs * d.zero_lift_drag(mach);
                const sim::Vec3 accel = v * (-drag / drone.mass) - l.up * kG0;
                kin.velocity += accel * dt;
                kin.ecef += kin.velocity * dt;
                kin.acceleration = accel;
                sig.heat = 0.0;
                drone.load = 0.0;        // it flies no load factor now
                drone.lift_limited = 0;  // and cuts none
            } else {
                // The script: the current leg's commanded load factor, bank
                // and throttle. Plain legs count from the spawn tick, or,
                // once a trigger has fired, from the end tick of the leg
                // before; a triggered leg waits for its condition and then
                // counts from the tick it started. While a leg waits, and
                // after the last leg, the drone holds wings level at 1 g at
                // the throttle of the leg before.
                double n_cmd = 1.0;
                double bank = 0.0;
                double throttle = static_cast<double>(drone.hold_throttle);
                Heard heard = listen(drone, id, kin);
                while (drone.leg < drone.leg_count) {
                    Leg& leg = drone.legs[drone.leg];
                    // The leg's throttle: the fixed one, or — the hold
                    // sentinel (W08) — the hold throttle itself. A fixed
                    // throttle becomes the hold when the leg ends.
                    const bool fixed_throttle = leg.throttle >= 0.0F;
                    const double leg_throttle = fixed_throttle
                                                    ? static_cast<double>(leg.throttle)
                                                    : static_cast<double>(drone.hold_throttle);
                    if (leg.trigger != trigger::kNone && !drone.armed) {
                        bool fired = false;
                        switch (leg.trigger) {
                            case trigger::kOnRangeBelow:
                                fired = hostile_within(kin.ecef, sig.side,
                                                       static_cast<double>(leg.trigger_value));
                                break;
                            case trigger::kOnLaunchDetected:
                                fired = heard.new_launch;
                                heard.new_launch = false;  // one launch fires one leg
                                break;
                            case trigger::kOnSeekerActive: fired = heard.seeker; break;
                            default:  // refused at spawn
                                break;
                        }
                        if (!fired) {
                            break;  // waiting for the trigger
                        }
                        drone.armed = 1;
                        drone.after_trigger = 1;
                        drone.leg_start_tick = now;
                        VIPER_LOG_INFO("targets", "drone {}: leg {} triggered at tick {}", id.value,
                                       static_cast<unsigned>(drone.leg) + 1U, now);
                    }
                    if (leg.dispense != dispense::kNone) {
                        const double eject = d.decoys.of(leg.dispense).eject_speed;
                        releases_.push_back(
                            {leg.dispense, kin.ecef,
                             kin.velocity + sim::rotate(kin.attitude, {0.0, 0.0, eject}),
                             sig.side});
                        leg.dispense = dispense::kNone;
                    }
                    // Does the leg end this tick? A tick-based leg ends at
                    // its until_tick (counted from the spawn, from the leg
                    // before or from the trigger, as above); a leg with an
                    // until_kind (W08) ends when its runtime condition on
                    // the nearest hostile is met instead.
                    bool ended = false;
                    std::uint64_t end = 0;
                    if (leg.until_kind == until::kNone) {
                        if (leg.trigger == trigger::kNone) {
                            // Plain legs count from the spawn tick, or,
                            // once a trigger has fired, from the end tick of
                            // the leg before (plain_base).
                            end = drone.after_trigger ? drone.plain_base + leg.until_tick
                                                      : drone.spawn_tick + leg.until_tick;
                        } else {
                            end = drone.leg_start_tick + leg.until_tick;
                        }
                        ended = now >= end;
                    } else {
                        const Threat* threat = nearest_hostile(kin.ecef, sig.side);
                        if (threat != nullptr) {
                            const sim::Vec3 to = threat->ecef - kin.ecef;
                            const double range = sim::norm(to);
                            if (leg.until_kind == until::kThreatRange) {
                                ended = range <= static_cast<double>(leg.until_value);
                            } else {
                                // kThreatBearing: the angle between the flight
                                // path and the line of sight to the threat,
                                // from dead ahead, in [0, 180] degrees.
                                double bearing = 180.0;
                                if (range > 1e-9) {
                                    const double c = clamp(sim::dot(v, to / range), -1.0, 1.0);
                                    bearing = dm::acos(c) / kDeg;
                                }
                                ended = bearing >=
                                        static_cast<double>(leg.until_value) - kUntilBearingTolDeg;
                            }
                        }
                        // No threat: the condition never fires, and the leg
                        // runs to the end of the scenario.
                    }
                    if (!ended) {
                        n_cmd = static_cast<double>(leg.n);
                        bank = static_cast<double>(leg.bank);
                        throttle = leg_throttle;
                        if (fixed_throttle) {
                            drone.hold_throttle = leg.throttle;  // what a hold flies at
                        }
                        break;
                    }
                    if (fixed_throttle) {
                        drone.hold_throttle = leg.throttle;  // the leg that just ended
                    }
                    if (leg.until_kind != until::kNone) {
                        // Re-base so a plain leg after this one counts from
                        // the condition's end. plain_base is only read once a
                        // trigger has fired, so writing it early is invisible
                        // until then.
                        drone.plain_base = now;
                    } else if (drone.after_trigger) {
                        // The next plain leg counts from this leg's end, so
                        // a plain leg after a triggered one runs after it
                        // instead of being dropped as already expired.
                        drone.plain_base = end;
                    }
                    ++drone.leg;
                    drone.armed = 0;
                }

                // The load factor: the structure limit and what the lift the
                // air can give at this dynamic pressure allows. The flag and
                // the log name the limit that actually cut the command: past
                // the structure alone is structure-limited, not lift-limited.
                const double n_lift = qs * d.cl_max / weight;
                const double n_hi = std::min(d.n_max, n_lift);
                const double n_lo = std::max(d.n_min, -n_lift);
                const double n = clamp(n_cmd, n_lo, n_hi);
                const bool lift_cut =
                    (n_lift < d.n_max && n_cmd > n_lift) || (n_lift < -d.n_min && n_cmd < -n_lift);
                drone.lift_limited = lift_cut ? 1 : 0;
                if (n != n_cmd && drone.limit_noted != static_cast<std::uint8_t>(drone.leg + 1U)) {
                    drone.limit_noted = static_cast<std::uint8_t>(drone.leg + 1U);
                    if (lift_cut) {
                        VIPER_LOG_WARN("targets",
                                       "drone {}: leg {} commands {:.1f} g, lift-limited to "
                                       "{:.1f} g",
                                       id.value, static_cast<unsigned>(drone.leg) + 1U, n_cmd, n);
                    } else {
                        VIPER_LOG_WARN("targets",
                                       "drone {}: leg {} commands {:.1f} g, structure-limited to "
                                       "{:.1f} g",
                                       id.value, static_cast<unsigned>(drone.leg) + 1U, n_cmd, n);
                    }
                }

                // The lift vector: wings-level "up" square to the path,
                // rotated about the velocity by the bank.
                const LiftFrame f = lift_frame(v, l);
                const sim::Vec3 lift = f.level * dm::cos(bank) + f.right * dm::sin(bank);

                // Drag: zero-lift plus induced, the induced part growing with
                // the square of the load factor. Thrust from the tables.
                const double cl = n * weight / qs;
                const double drag = qs * (d.zero_lift_drag(mach) + d.induced_k * cl * cl);
                const double thrust = d.thrust_per_weight(throttle, mach, height_msl) * weight;

                // The speed changes with the specific excess power along the
                // path; the lift (turned by the bank) and gravity turn it.
                // Semi-implicit Euler.
                const sim::Vec3 accel =
                    v * ((thrust - drag) / drone.mass) + lift * (n * kG0) - l.up * kG0;
                kin.velocity += accel * dt;
                kin.ecef += kin.velocity * dt;
                kin.acceleration = accel;
                drone.load = n;

                // The drawn attitude: nose on the new flight path, belly to
                // the lift vector. The lift vector is square to the old
                // velocity, so orthogonalise it against the new path before
                // building the quaternion: otherwise the axes are off by
                // about a dt V^-1 rad and the error ends up in hashed state.
                const sim::Vec3 x = kin.velocity / std::max(sim::norm(kin.velocity), 1.0);
                const sim::Vec3 z = sim::normalized(-lift + x * sim::dot(lift, x));
                kin.attitude = from_axes(x, sim::cross(z, x), z);

                sig.heat = d.heat(throttle);
            }

            // The ground: a drone that reaches it is dead and stops. The
            // wreck keeps its category (history) but loses its RCS and its
            // heat: sensors that read the signature find nothing to track.
            sim::Vec3 up_ground{};
            if (ground.height_above(kin.ecef, up_ground) <= 0.0) {
                drone.crashed = 1;
                health.dead = 1;
                health.value = 0.0;
                kin.velocity = {};
                kin.acceleration = {};
                sig.heat = 0.0;
                sig.rcs = {};
                drone.load = 0.0;
                drone.lift_limited = 0;
                VIPER_LOG_WARN("targets", "drone {}: hit the ground at tick {}", id.value, now);
            }
        });
    for (const Release& r : releases_) {
        world::create_decoy(world, r.kind, r.ecef, r.velocity,
                            d.decoys.of(r.kind).drag_area_over_mass, r.side,
                            static_cast<std::uint32_t>(now));
    }
}

void DroneType::collect(const sim::World& world, std::vector<sim::VehicleState>& out) const {
    world.ecs().each_chunk<Drone, world::Kinematics>([&](std::uint32_t n, const sim::Entity* es,
                                                         const Drone* drones,
                                                         const world::Kinematics* kin) {
        for (std::uint32_t i = 0; i < n; ++i) {
            if (!drones[i].crashed) {
                out.push_back({world.ecs().sim_id(es[i]), world::kind::kDrone, kin[i].ecef,
                               kin[i].velocity, kin[i].attitude});
            }
        }
    });
}

}  // namespace viper::targets