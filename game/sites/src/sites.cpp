// Ground launch sites (W15 P1). See include/viper/sites/sites.hpp.
#include <viper/core/dmath.hpp>
#include <viper/fm/table.hpp>
#include <viper/sensors/geometry.hpp>
#include <viper/sensors/radar.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/track.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sites/sites.hpp>
#include <viper/weapons/flyout.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/aspect.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

namespace viper::sites {

namespace {

constexpr double kDeg = 0.017453292519943295;

[[noreturn]] void fail(const std::filesystem::path& file, const std::string& key,
                       const std::string& what) {
    throw std::runtime_error(file.generic_string() + ": " +
                             (key.empty() ? std::string{} : "key '" + key + "': ") + what);
}

// key,value,unit rows; every accessor marks the key used, leftovers are
// unknown keys. Same strictness as weapons/params.cpp.
class Scalars {
public:
    explicit Scalars(const std::filesystem::path& file) : file_(file) {
        const fm::Csv csv = fm::Csv::load(file);
        const std::size_t kc = csv.column("key");
        const std::size_t vc = csv.column("value");
        const std::size_t uc = csv.column("unit");
        for (std::size_t r = 0; r < csv.rows.size(); ++r) {
            const std::string& key = csv.rows[r][kc];
            Entry e;
            try {
                e.value = csv.number(r, vc);
            } catch (const std::runtime_error& err) {
                std::string what = err.what();
                const std::string prefix = file_.generic_string() + ": ";
                if (what.rfind(prefix, 0) == 0) {
                    what.erase(0, prefix.size());
                }
                fail(file_, key, "row " + std::to_string(r + 1) + ": " + what);
            }
            if (!std::isfinite(e.value)) {
                fail(file_, key, "value is not finite");
            }
            e.unit = csv.rows[r][uc];
            if (!entries_.emplace(key, std::move(e)).second) {
                fail(file_, key, "duplicate key");
            }
        }
    }

    double num(const std::string& key) { return take(key).value; }

    bool flag(const std::string& key) {
        const double v = take(key).value;
        if (v != 0.0 && v != 1.0) {
            fail(file_, key, "flag must be 0 or 1");
        }
        return v == 1.0;
    }

    // A name in the unit column with value 0 (the codename convention).
    std::string text(const std::string& key) {
        Entry& e = take(key);
        if (e.value != 0.0) {
            fail(file_, key, "text value must have value 0");
        }
        if (e.unit.empty() || e.unit.find_first_of("/\\") != std::string::npos) {
            fail(file_, key, "not a name: '" + e.unit + "'");
        }
        return e.unit;
    }

    std::uint16_t count(const std::string& key) {
        const double v = num(key);
        if (!(v >= 0.0 && v <= 65535.0 && v == std::floor(v))) {
            fail(file_, key, "must be an integer from 0 to 65535");
        }
        return static_cast<std::uint16_t>(v);
    }

    void finish() const {
        for (const auto& [key, e] : entries_) {
            if (!e.used) {
                fail(file_, key, "unknown key");
            }
        }
    }

private:
    struct Entry {
        double value = 0.0;
        std::string unit;
        bool used = false;
    };

    Entry& take(const std::string& key) {
        const auto it = entries_.find(key);
        if (it == entries_.end()) {
            fail(file_, key, "missing key");
        }
        it->second.used = true;
        return it->second;
    }

    std::filesystem::path file_;
    std::map<std::string, Entry> entries_;
};

sim::Quat from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) noexcept {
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

// Body x along `x`, body z as near local down as it can be.
sim::Quat attitude_along(const sim::Vec3& x_in, const sim::Vec3& down) noexcept {
    const sim::Vec3 x = sim::normalized(x_in);
    sim::Vec3 z = down - x * sim::dot(down, x);
    if (sim::norm(z) < 1e-6) {
        z = down;  // straight up/down: any square reference is degenerate; keep axes finite
        // Fall back to a fixed ECEF reference orthogonalised against x.
        const sim::Vec3 ref =
            std::abs(x.x) < 0.9 ? sim::Vec3{1.0, 0.0, 0.0} : sim::Vec3{0.0, 1.0, 0.0};
        z = ref - x * sim::dot(ref, x);
    }
    z = sim::normalized(z);
    return from_axes(x, sim::cross(z, x), z);
}

std::uint64_t ticks_for(double seconds) noexcept {
    if (!(seconds > 0.0)) {
        return 0;
    }
    return static_cast<std::uint64_t>(
        std::floor(seconds * static_cast<double>(sim::kBaseRateHz) + 0.5));
}

void set_state(Site& site, std::uint8_t next, sim::Tick now) noexcept {
    if (site.state != next) {
        site.state = next;
        site.state_since_tick = static_cast<std::uint32_t>(now);
    }
}

void silence(world::Emitter& em, world::Designation& des) noexcept {
    em.on = 0;
    des.kind = world::designation::kNone;
    des.target = sim::SimId{};
    des.point_ecef = {};
}

// Entering Search switches a radar site back to its (radiating)
// search radar; visual sites have no emitter. Called on every
// transition into Searching, not only at spawn.
void restore_search_radar(const SiteDefinition& def, world::Emitter& em) noexcept {
    if (def.visual_range > 0.0) {
        return;
    }
    em.kind = world::emitter::kSearchRadar;
    em.on = 1;
    em.power = def.power;
    em.beam_half_angle = def.beam_half_angle;
    em.gimbal_limit = def.track.gimbal_limit;
}

void enter_searching(Site& site, const SiteDefinition& def, world::Emitter& em,
                     sim::Tick now) noexcept {
    set_state(site, state::kSearching, now);
    restore_search_radar(def, em);
}

struct Launch {
    sim::Entity site_entity;
    sim::SimId site_id;
    sim::SimId target;
    std::uint16_t type;
    weapons::LaunchState state;
};

// A sim::Track estimate update or retirement, collected inside `each`
// and applied after the loop (create_track would create an entity
// inside the iteration).
struct TrackAction {
    sim::SimId platform;
    sim::SimId truth;
    bool retire = false;
    sim::Vec3 ecef{};
    sim::Vec3 velocity{};
    sim::Tick now = 0;
};

bool alive_air(const sim::Ecs& ecs, sim::Entity e, std::uint8_t side) {
    if (e.is_null() || !ecs.has<world::Kinematics>(e) || !ecs.has<world::Signature>(e) ||
        !ecs.has<world::Health>(e)) {
        return false;
    }
    const world::Signature& sig = ecs.get<world::Signature>(e);
    return sig.category == world::category::kAir && sig.side != side &&
           !ecs.get<world::Health>(e).dead;
}

}  // namespace

SiteDefinition load_site_definition(const std::filesystem::path& dir) {
    const std::filesystem::path file = dir / "site.csv";
    Scalars s(file);
    SiteDefinition d;
    d.name = dir.filename().string();
    if (d.name.empty()) {
        d.name = dir.parent_path().filename().string();
    }
    d.weapon = s.text("weapon");
    auto radar = [&s](const char* prefix) {
        sensors::RadarParams p;
        p.reference_range = s.num(std::string(prefix) + "_reference_range");
        p.reference_rcs = s.num(std::string(prefix) + "_reference_rcs");
        p.notch_speed = s.num(std::string(prefix) + "_notch_speed");
        p.gimbal_limit = s.num(std::string(prefix) + "_gimbal_limit");
        p.filter_without_clutter = s.flag(std::string(prefix) + "_filter_without_clutter");
        p.multipath_height = s.num(std::string(prefix) + "_multipath_height");
        return p;
    };
    d.search = radar("search");
    d.track = radar("track");
    d.acquire_time = s.num("acquire_time");
    d.coast_time = s.num("coast_time");
    d.reaction_time = s.num("reaction_time");
    d.rounds_ready = s.count("rounds_ready");
    d.rounds_stored = s.count("rounds_stored");
    d.reload_time = s.num("reload_time");
    d.shots_at_track = s.count("shots_at_track");
    d.min_shot_interval = s.num("min_shot_interval");
    d.altitude_min = s.num("altitude_min");
    d.altitude_max = s.num("altitude_max");
    d.launch_zone_fraction = s.num("launch_zone_fraction");
    d.pick_hold_time = s.num("pick_hold_time");
    d.visual_range = s.num("visual_range");
    d.muzzle_speed = s.num("muzzle_speed");
    const std::uint16_t hardness = s.count("hardness");
    const std::uint16_t shots = s.count("shots_at_track");
    d.hardness = static_cast<std::uint8_t>(hardness);
    d.health = s.num("health");
    d.power = s.num("power");
    d.beam_half_angle = s.num("beam_half_angle");
    s.finish();
    if (hardness > 255) {
        fail(file, "hardness", "must fit in 8 bits");
    }
    if (shots > 255) {
        fail(file, "shots_at_track", "must fit in the 8-bit counter");
    }
    d.shots_at_track = shots;
    if (!(d.acquire_time >= 0.0) || !(d.coast_time >= 0.0) || !(d.reaction_time >= 0.0) ||
        !(d.reload_time >= 0.0) || !(d.min_shot_interval >= 0.0) || !(d.altitude_min >= 0.0) ||
        !(d.altitude_max >= d.altitude_min) || !(d.pick_hold_time >= 0.0) ||
        !(d.visual_range >= 0.0) || !(d.muzzle_speed >= 0.0) || !(d.health >= 0.0) ||
        !(d.power >= 0.0) || !(d.beam_half_angle >= 0.0) || d.shots_at_track == 0 ||
        !(d.launch_zone_fraction > 0.0) || !(d.launch_zone_fraction <= 1.0) ||
        !(d.search.reference_range >= 0.0) || !(d.track.reference_range >= 0.0) ||
        !(d.search.reference_rcs >= 0.0) || !(d.track.reference_rcs >= 0.0) ||
        !(d.search.notch_speed >= 0.0) || !(d.track.notch_speed >= 0.0) ||
        !(d.search.gimbal_limit >= 0.0) || !(d.track.gimbal_limit >= 0.0) ||
        !(d.search.multipath_height >= 0.0) || !(d.track.multipath_height >= 0.0) ||
        !(d.search.gimbal_limit <= 3.2) || !(d.track.gimbal_limit <= 3.2)) {
        fail(file, "", "value out of range");
    }
    return d;
}

SiteLibrary::SiteLibrary(const std::filesystem::path& data_sites) {
    if (!std::filesystem::is_directory(data_sites)) {
        throw std::runtime_error(data_sites.generic_string() + ": not a directory");
    }
    std::vector<std::filesystem::path> dirs;
    for (const auto& entry : std::filesystem::directory_iterator(data_sites)) {
        if (entry.is_directory()) {
            dirs.push_back(entry.path());
        }
    }
    std::sort(dirs.begin(), dirs.end());
    for (const std::filesystem::path& dir : dirs) {
        defs_.push_back(load_site_definition(dir));
    }
    if (defs_.empty()) {
        throw std::runtime_error(data_sites.generic_string() + ": no site definitions");
    }
}

const SiteDefinition& SiteLibrary::operator[](std::uint16_t type) const {
    return defs_.at(type);
}

std::optional<std::uint16_t> SiteLibrary::find(std::string_view name) const {
    for (std::size_t i = 0; i < defs_.size(); ++i) {
        if (defs_[i].name == name) {
            return static_cast<std::uint16_t>(i);
        }
    }
    return std::nullopt;
}

sim::Entity spawn_site(sim::World& world, const world::Environment& env, const SiteLibrary& sites,
                       const weapons::WeaponLibrary& library, const SiteSpawn& spawn) {
    if (spawn.site_type >= sites.size() ||
        !library.find(sites[spawn.site_type].weapon).has_value()) {
        return {};
    }
    const SiteDefinition& def = sites[spawn.site_type];
    const sim::geo::Geodetic g{sim::radians(spawn.lat_deg * kDeg),
                               sim::radians(spawn.lon_deg * kDeg), sim::metres(0.0)};
    const sim::Vec3 ellipsoid = sim::geo::to_ecef(g);
    sim::Vec3 up{};
    // Ground height plus a small offset: at exactly ground height a
    // rounding could put the site below the surface and blind its LOS.
    const double height = -env.ground().height_above(ellipsoid, up) + 1.5;
    const sim::Vec3 pos = sim::geo::to_ecef({g.latitude, g.longitude, sim::metres(height)});
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
    const sim::Vec3 down = ned.down;

    Site site;
    site.site_type = spawn.site_type;
    site.state = state::kSearching;
    site.state_since_tick = static_cast<std::uint32_t>(world.tick());
    site.rounds_ready = def.rounds_ready;
    site.rounds_stored = def.rounds_stored;

    sim::Ecs& ecs = world.ecs();
    const sim::Entity e = ecs.create<world::Kinematics, world::Signature, world::Health,
                                     world::Emitter, world::Designation, Site>();
    world::Kinematics& kin = ecs.get<world::Kinematics>(e);
    kin.ecef = pos;
    kin.attitude = attitude_along(ned.north, down);
    world::Signature& sig = ecs.get<world::Signature>(e);
    sig.category = world::category::kGround;
    sig.side = spawn.side;
    sig.hardness = def.hardness;
    sig.size = 10.0;
    sig.rcs = {10.0, 10.0, 10.0};
    ecs.get<world::Health>(e).value = def.health;
    world::Emitter& em = ecs.get<world::Emitter>(e);
    em.kind = def.visual_range > 0.0 ? world::emitter::kNone : world::emitter::kSearchRadar;
    em.on = def.visual_range > 0.0 ? 0 : 1;  // a searching radar radiates
    em.power = def.power;
    em.beam_half_angle = def.beam_half_angle;
    em.gimbal_limit = def.track.gimbal_limit;
    em.boresight_body = {1.0, 0.0, 0.0};  // body x, as spawn attitude sets it
    ecs.get<Site>(e) = site;
    return e;
}

void collect_sites(const sim::World& world, std::vector<sim::EntityPose>& out) {
    const std::size_t first = out.size();
    world.ecs().each_chunk<Site, world::Kinematics>(
        [&](std::uint32_t n, const sim::Entity* es, const Site*, const world::Kinematics* kin) {
            for (std::uint32_t i = 0; i < n; ++i) {
                sim::EntityPose p;
                p.id = world.ecs().sim_id(es[i]).value;
                p.kind = world::kind::kSite;
                p.ecef = kin[i].ecef;
                p.velocity = kin[i].velocity;
                p.attitude = kin[i].attitude;
                p.visual.speed = 0.0;
                out.push_back(p);
            }
        });
    std::sort(out.begin() + static_cast<std::ptrdiff_t>(first), out.end(),
              [](const sim::EntityPose& a, const sim::EntityPose& b) { return a.id < b.id; });
}

SitesSystem::SitesSystem(sim::World& world, const world::Environment& env,
                         const std::filesystem::path& data_sites,
                         const weapons::WeaponLibrary& library)
    : env_(env), library_(library), sites_(data_sites) {
    world.ecs().register_component<Site>();
    sim::register_tracks(world.ecs());
    world.add_system(sim::RateGroup::Tactical, "sites.decisions",
                     [this](sim::World& w) { step_decisions(w); });
    world.add_system(sim::RateGroup::Systems, "sites.track",
                     [this](sim::World& w) { step_track(w); });
}

// --- detection / track validity -------------------------------------------

namespace {

bool is_visual(const SiteDefinition& def) {
    return def.visual_range > 0.0;
}

bool candidate_detected(const world::Environment& env, const SiteDefinition& def,
                        const world::Kinematics& site, const world::Signature& sig,
                        const world::Kinematics& target) {
    const sim::Vec3 rel = target.ecef - site.ecef;
    const double range = sim::norm(rel);
    if (!(range > 0.0) || !env.line_of_sight(site.ecef, target.ecef)) {
        return false;
    }
    if (is_visual(def)) {
        return range <= def.visual_range;
    }
    const sim::Vec3 axis = sim::rotate(site.attitude, {1.0, 0.0, 0.0});
    const sensors::Look look = sensors::look(site, axis, target);
    const double rcs =
        world::blend(sig.rcs, world::aspect_weights(look.direction, target.attitude));
    return range <= sensors::radar_range(def.search, rcs) &&
           !sensors::in_notch(env, def.search, site, target, look);
}

// Geometry-only hold test (range, LOS, notch, gimbal), with the
// site already slewed onto the target. Deliberately independent of
// Emitter/Designation state so a coasted track can be re-acquired
// on geometry alone; the caller restores the emitter when it holds.
bool track_geometry_holds(const world::Environment& env, const SiteDefinition& def,
                          const world::Kinematics& site, const world::Kinematics& target,
                          const world::Signature& sig) {
    if (is_visual(def)) {
        return sim::norm(target.ecef - site.ecef) <= def.visual_range &&
               env.line_of_sight(site.ecef, target.ecef);
    }
    const sim::Vec3 axis = sim::rotate(site.attitude, {1.0, 0.0, 0.0});
    const sensors::Look look = sensors::look(site, axis, target);
    if (!(look.range > 0.0) || look.off_boresight > def.track.gimbal_limit) {
        return false;
    }
    if (!env.line_of_sight(site.ecef, target.ecef)) {
        return false;
    }
    const double rcs =
        world::blend(sig.rcs, world::aspect_weights(look.direction, target.attitude));
    return look.range <= sensors::radar_range(def.track, rcs) &&
           !sensors::in_notch(env, def.track, site, target, look);
}

bool any_munition_in_flight(const sim::Ecs& ecs, sim::SimId launcher) {
    bool flying = false;
    ecs.each<weapons::MunitionBody>([&](sim::Entity, const weapons::MunitionBody& b) {
        if (b.launcher == launcher && b.phase != weapons::phase::kDead) {
            flying = true;
        }
    });
    return flying;
}

void apply_track_actions(sim::Ecs& ecs, const std::vector<TrackAction>& actions) {
    for (const TrackAction& a : actions) {
        sim::Entity existing =
            sim::find_track_entity(ecs, a.platform, sim::SensorKind::Radar, a.truth);
        if (a.retire) {
            if (!existing.is_null()) {  // demote, as the jet radar's end_lock does
                sim::Track& t = ecs.get<sim::Track>(existing);
                t.state = sim::TrackState::Search;
                t.primary = false;
                t.has_velocity = false;
                t.velocity = {};
                t.range_rate = 0.0;
            }
            continue;
        }
        if (existing.is_null()) {
            std::uint32_t next_id = 1;
            ecs.each<sim::Track>([&](sim::Entity, const sim::Track& t) {
                if (t.platform == a.platform && t.id >= next_id) {
                    next_id = t.id + 1;
                }
            });
            sim::Track t;
            t.id = next_id;
            t.platform = a.platform;
            t.sensor = sim::SensorKind::Radar;
            t.truth = a.truth;
            existing = sim::create_track(ecs, t);
        }
        sim::Track& t = ecs.get<sim::Track>(existing);
        t.state = sim::TrackState::Firm;
        t.last_seen = a.now;
        t.ecef = a.ecef;
        t.velocity = a.velocity;
        t.has_velocity = true;
        t.primary = true;
    }
}

}  // namespace

void SitesSystem::step_track(sim::World& world) {
    const sim::Tick now = world.tick();
    sim::Ecs& ecs = world.ecs();
    std::vector<TrackAction> track_actions;
    ecs.each<Site, world::Kinematics, world::Signature, world::Health, world::Emitter,
             world::Designation>([&](sim::Entity e, Site& site, world::Kinematics& kin,
                                     const world::Signature& sig, world::Health& health,
                                     world::Emitter& em, world::Designation& des) {
        const SiteDefinition& def = sites_[site.site_type];
        const sim::SimId site_id = ecs.sim_id(e);
        auto drop_pick = [&]() {
            site.track = sim::SimId{};
            site.pick_since_tick = 0;
            site.coast_since_tick = 0;
        };
        auto retire = [&]() {
            if (site.track.valid()) {
                track_actions.push_back({site_id, site.track, true, {}, {}, now});
            }
            drop_pick();
        };
        if (health.dead) {
            // step_track owns Dead/Silent retirement: step_decisions
            // only flags the state, so a track flagged there is still
            // retired here exactly once (retire is a no-op once the
            // pick is cleared).
            set_state(site, state::kDead, now);
            retire();
            silence(em, des);
            return;
        }
        if (site.emission_order == 1) {
            set_state(site, state::kSilent, now);
            retire();
            silence(em, des);
            return;
        }
        if (site.state == state::kSilent) {
            enter_searching(site, def, em, now);
            return;
        }
        // A site with a pick (searching, acquiring, tracking, engaging
        // or reloading while rounds fly) holds it here; decisions only
        // picks when there is none.
        if (!site.track.valid()) {
            if (site.state == state::kReloading && site.rounds_stored > 0) {
                // Reloading with rounds in store: keep the state (and
                // its timer) until reload_time elapses, then
                // step_decisions moves to Searching and picks again.
                // Resetting here re-entered Reloading with a fresh
                // timer on every Tactical tick and never finished.
                return;
            }
            if (site.state == state::kTracking || site.state == state::kEngaging ||
                site.state == state::kReloading) {
                // Reloading with an empty store cannot happen (entry
                // requires rounds_stored > 0); if it does, search and
                // pick again instead of waiting for a reload that
                // cannot move any rounds.
                enter_searching(site, def, em, now);
            }
            return;
        }
        const sim::Entity t = ecs.find(site.track);
        const bool present = t.is_null() ? false : alive_air(ecs, t, sig.side);
        if (!present) {
            // Lost the vehicle entirely: coast from the loss, then search.
            if (site.coast_since_tick == 0) {
                site.coast_since_tick = static_cast<std::uint32_t>(now);
                silence(em, des);
            }
            if (now - static_cast<sim::Tick>(site.coast_since_tick) >= ticks_for(def.coast_time)) {
                if (site.state != state::kReloading) {
                    enter_searching(site, def, em, now);
                }
                retire();
            }
            return;
        }
        const world::Kinematics& tk = ecs.get<world::Kinematics>(t);
        const world::Signature& tsig = ecs.get<world::Signature>(t);
        // Slew before any gimbal/geometry check, so a target off the
        // spawn heading is reachable.
        kin.attitude = attitude_along(tk.ecef - kin.ecef, env_.down(kin.ecef));
        const bool holds = track_geometry_holds(env_, def, kin, tk, tsig);
        if (site.state == state::kSearching) {
            // Acquiring: hold the pick for pick_hold_time, promote
            // after acquire_time from the pick.
            const sim::Tick pick_tick = site.pick_since_tick != 0
                                            ? static_cast<sim::Tick>(site.pick_since_tick)
                                            : static_cast<sim::Tick>(site.state_since_tick);
            if (!holds && now - pick_tick >= ticks_for(def.pick_hold_time)) {
                set_state(site, state::kSearching, now);
                drop_pick();
                return;
            }
            if (holds && now - pick_tick >= ticks_for(def.acquire_time)) {
                set_state(site, state::kTracking, now);
                if (!is_visual(def)) {
                    em.kind = world::emitter::kTrackRadar;
                    em.on = 1;
                    em.power = def.power;
                    em.beam_half_angle = def.beam_half_angle;
                    em.gimbal_limit = def.track.gimbal_limit;
                }
                if (!is_visual(def)) {
                    des.target = site.track;
                    // Illuminate while a semi-active round launched by
                    // this site is in flight; Track otherwise.
                    des.kind = any_munition_in_flight(ecs, site_id)
                                   ? world::designation::kIlluminate
                                   : world::designation::kTrack;
                    des.point_ecef = tk.ecef;
                    track_actions.push_back(
                        {site_id, site.track, false, tk.ecef, tk.velocity, now});
                }
            }
            return;
        }
        if (site.state != state::kTracking && site.state != state::kEngaging &&
            site.state != state::kReloading) {
            return;
        }
        if (!holds) {
            // Coast: keep the pick, emitter off, until coast_time from
            // the first missed tick; geometry re-acquires at once.
            if (site.coast_since_tick == 0) {
                site.coast_since_tick = static_cast<std::uint32_t>(now);
            }
            silence(em, des);
            if (now - static_cast<sim::Tick>(site.coast_since_tick) >= ticks_for(def.coast_time)) {
                if (site.state != state::kReloading) {
                    enter_searching(site, def, em, now);
                }
                retire();
            }
            return;
        }
        site.coast_since_tick = 0;
        if (!is_visual(def)) {
            em.kind = world::emitter::kTrackRadar;
            em.on = 1;
            em.power = def.power;
            em.beam_half_angle = def.beam_half_angle;
            em.gimbal_limit = def.track.gimbal_limit;
            track_actions.push_back({site_id, site.track, false, tk.ecef, tk.velocity, now});
        }
        if (!is_visual(def)) {
            des.target = site.track;
            des.point_ecef = tk.ecef;
            // Illuminate while a semi-active round launched by this
            // site is in flight; revert to Track when none is live.
            des.kind = any_munition_in_flight(ecs, site_id) ? world::designation::kIlluminate
                                                            : world::designation::kTrack;
        }
    });
    apply_track_actions(ecs, track_actions);
}

void SitesSystem::step_decisions(sim::World& world) {
    const sim::Tick now = world.tick();
    sim::Ecs& ecs = world.ecs();
    std::vector<Launch> launches;

    ecs.each<Site, world::Kinematics, world::Signature, world::Health, world::Emitter,
             world::Designation>([&](sim::Entity e, Site& site, world::Kinematics& kin,
                                     const world::Signature& sig, world::Health& health,
                                     world::Emitter& em, world::Designation& des) {
        const SiteDefinition& def = sites_[site.site_type];
        const sim::SimId site_id = ecs.sim_id(e);
        if (health.dead) {
            // Flag only: step_track retires the track (see there).
            set_state(site, state::kDead, now);
            silence(em, des);
            return;
        }
        if (site.emission_order == 1) {
            set_state(site, state::kSilent, now);
            silence(em, des);
            return;
        }
        if (site.state == state::kSilent) {
            enter_searching(site, def, em, now);
            return;
        }
        if (site.state == state::kReloading) {
            if (now - site.state_since_tick >= ticks_for(def.reload_time)) {
                // Cap at the rack size; keep the track so support
                // resumes on the next Systems tick.
                const std::uint16_t room =
                    def.rounds_ready > site.rounds_ready ? def.rounds_ready - site.rounds_ready : 0;
                const std::uint16_t moved = std::min(room, site.rounds_stored);
                site.rounds_ready += moved;
                site.rounds_stored -= moved;
                if (site.track.valid()) {
                    set_state(site, state::kTracking, now);
                } else {
                    enter_searching(site, def, em, now);
                }
            }
            return;
        }
        // No ready rounds: reload from store, but only once no round
        // launched by this site is still in flight, so the last round
        // keeps its support.
        if (site.rounds_ready == 0 && site.rounds_stored > 0 &&
            !any_munition_in_flight(ecs, site_id)) {
            set_state(site, state::kReloading, now);
            return;
        }
        if (site.state == state::kSearching) {
            if (site.track.valid()) {
                // A pick is owned by sites.track: it promotes after
                // acquire_time and clears a lost pick after
                // pick_hold_time. Clearing here would drop a pick
                // sites.track is about to promote (Tactical runs
                // before Systems on the same tick).
                return;
            }
            // Best detected candidate: shortest time to closest
            // approach, tie by SimId. Past CPA (departing) ranks
            // after every inbound candidate.
            sim::SimId best;
            double best_tca = 0.0;
            bool best_departing = false;
            ecs.each<world::Kinematics, world::Signature, world::Health>(
                [&](sim::Entity te, const world::Kinematics& tk, const world::Signature& tsig,
                    const world::Health& th) {
                    if (te == e || !alive_air(ecs, te, sig.side) || th.dead) {
                        return;
                    }
                    if (!candidate_detected(env_, def, kin, tsig, tk)) {
                        return;
                    }
                    const sim::Vec3 rel = tk.ecef - kin.ecef;
                    const sim::Vec3 vrel = tk.velocity - kin.velocity;
                    const double vv = sim::norm_squared(vrel);
                    double tca = 0.0;
                    bool departing = false;
                    if (vv > 0.0) {
                        const double raw = -sim::dot(rel, vrel) / vv;
                        departing = raw < 0.0;
                        tca = std::max(raw, 0.0);
                    }
                    const sim::SimId tid = ecs.sim_id(te);
                    if (!best.valid() || departing < best_departing ||
                        (departing == best_departing &&
                         (tca < best_tca || (tca == best_tca && tid.value < best.value)))) {
                        best = tid;
                        best_tca = tca;
                        best_departing = departing;
                    }
                });
            if (best.valid()) {
                site.track = best;
                site.shots_at_track = 0;
                site.state_since_tick = static_cast<std::uint32_t>(now);
                site.pick_since_tick = static_cast<std::uint32_t>(now);
            }
            return;
        }
        if (site.state != state::kTracking && site.state != state::kEngaging) {
            return;
        }
        const sim::Tick pick_tick = site.pick_since_tick != 0
                                        ? static_cast<sim::Tick>(site.pick_since_tick)
                                        : static_cast<sim::Tick>(site.state_since_tick);
        if (!site.track.valid() || now - pick_tick < ticks_for(def.reaction_time)) {
            return;
        }
        if (site.rounds_ready == 0 || now < site.next_shot_tick ||
            site.shots_at_track >= def.shots_at_track) {
            return;
        }
        const sim::Entity t = ecs.find(site.track);
        if (t.is_null() || !alive_air(ecs, t, sig.side)) {
            return;
        }
        const world::Kinematics& tk = ecs.get<world::Kinematics>(t);
        const double agl = env_.height_above_ground(tk.ecef);
        if (agl < def.altitude_min || agl > def.altitude_max) {
            return;
        }
        if (is_visual(def)) {
            if (sim::norm(tk.ecef - kin.ecef) > def.visual_range ||
                !env_.line_of_sight(kin.ecef, tk.ecef)) {
                return;
            }
        } else if (!em.on || em.kind != world::emitter::kTrackRadar) {
            return;  // coasting: no shot without a live track radar
        }
        const auto weapon = library_.find(def.weapon);
        if (!weapon.has_value()) {
            return;
        }
        // Launch attitude: lead toward the predicted intercept.
        // Time of flight comes from the fly-out predictor for the
        // actual weapon (not the muzzle speed), iterated once so
        // the launch direction matches the intercept it predicts.
        // The site's own tracking attitude is left untouched.
        sim::Vec3 intercept = tk.ecef;
        sim::Vec3 dir = sim::normalized(intercept - kin.ecef);
        for (int i = 0; i < 2; ++i) {
            weapons::LaunchState probe;
            probe.ecef = kin.ecef;
            probe.velocity = dir * def.muzzle_speed;
            probe.attitude = attitude_along(dir, env_.down(kin.ecef));
            probe.launcher = site_id;
            probe.side = sig.side;
            probe.target = site.track;
            weapons::FlyoutTarget target;
            target.ecef = tk.ecef;
            target.velocity = tk.velocity;
            const weapons::FlyoutResult pred =
                weapons::fly_out(library_[*weapon], env_, probe, target);
            if (!(pred.time > 0.0) || !std::isfinite(pred.time)) {
                break;
            }
            const sim::Vec3 next = tk.ecef + tk.velocity * pred.time;
            if (sim::norm(next - kin.ecef) < 1e-6) {
                break;
            }
            dir = sim::normalized(next - kin.ecef);
            intercept = next;
        }
        (void)intercept;
        const sim::Quat launch_attitude = attitude_along(dir, env_.down(kin.ecef));
        // The gate and the live spawn see the same launch state: the
        // muzzle velocity along the launch attitude.
        world::Kinematics shooter = kin;
        shooter.attitude = launch_attitude;
        shooter.velocity = dir * def.muzzle_speed;
        const weapons::LaunchZone zone = weapons::launch_zone(library_[*weapon], env_, shooter, tk);
        const double range = sim::norm(tk.ecef - kin.ecef);
        // A NaN r_max is not "no upper bound": launch_zone also
        // reports it when the round misses at its 1 km probe, so an
        // unlimited gate would shoot at targets the round cannot
        // reach. Verify reachability directly with the same data
        // margin as the finite case: probe the target, holding its
        // velocity, at range / launch_zone_fraction along the line
        // of sight with the final launch direction, and refuse
        // unless the fly-out reaches it.
        if (!(range >= zone.r_min)) {
            return;
        }
        if (std::isfinite(zone.r_max)) {
            if (!(range <= def.launch_zone_fraction * zone.r_max)) {
                return;
            }
        } else {
            const sim::Vec3 los = sim::normalized(tk.ecef - kin.ecef);
            weapons::LaunchState probe_launch;
            probe_launch.ecef = kin.ecef;
            probe_launch.velocity = dir * def.muzzle_speed;
            probe_launch.attitude = launch_attitude;
            probe_launch.launcher = site_id;
            probe_launch.side = sig.side;
            probe_launch.target = site.track;
            weapons::FlyoutTarget probe_target;
            probe_target.ecef = kin.ecef + los * (range / def.launch_zone_fraction);
            probe_target.velocity = tk.velocity;
            if (!weapons::fly_out(library_[*weapon], env_, probe_launch, probe_target).reaches) {
                return;
            }
        }
        weapons::LaunchState launch;
        launch.ecef = kin.ecef;
        launch.velocity = dir * def.muzzle_speed;
        launch.attitude = launch_attitude;
        launch.launcher = site_id;
        launch.side = sig.side;
        launch.target = site.track;
        launches.push_back({e, site_id, site.track, *weapon, launch});
        --site.rounds_ready;
        ++site.shots_at_track;
        site.next_shot_tick = static_cast<std::uint32_t>(now + ticks_for(def.min_shot_interval));
        set_state(site, state::kEngaging, now);
    });

    for (const Launch& l : launches) {
        weapons::spawn_munition(world, library_, l.type, l.state, events_);
    }
}

}  // namespace viper::sites
