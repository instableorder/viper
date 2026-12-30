#include <viper/core/hash.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <format>
#include <limits>
#include <stdexcept>
#include <string>

namespace viper::weapons {
namespace {

namespace fs = std::filesystem;

static_assert(WeaponsData::kComponentId == world::component::kWeaponsData);

void add(core::StateHasher& h, const fm::Table1& t) noexcept {
    h.add(static_cast<std::uint64_t>(t.x.size()));
    for (const double x : t.x) {
        h.add(x);
    }
    h.add(static_cast<std::uint64_t>(t.y.size()));
    for (const double y : t.y) {
        h.add(y);
    }
}

template <std::size_t N>
void add(core::StateHasher& h, const std::array<double, N>& a) noexcept {
    for (const double v : a) {
        h.add(v);
    }
}

// sim::load_snapshot that never throws: any exception becomes a failed
// LoadResult, so the caller can always tell whether a restore worked.
sim::LoadResult load_no_throw(sim::World& world, std::span<const std::uint8_t> bytes) {
    try {
        return sim::load_snapshot(world, bytes);
    } catch (const std::exception& e) {
        sim::LoadResult r;
        r.error = std::format("threw: {}", e.what());
        return r;
    } catch (...) {
        sim::LoadResult r;
        r.error = "threw a non-standard exception";
        return r;
    }
}

}  // namespace

std::uint64_t fingerprint_of(const WeaponParams& w) noexcept {
    core::StateHasher h;
    h.add(static_cast<std::uint64_t>(w.codename.size()));
    h.add(std::string_view(w.codename));

    const Airframe& a = w.airframe;
    for (const double v : {a.mass_launch, a.mass_burnout, a.reference_area, a.n_max, a.alpha_max,
                           a.alpha_max_burning, a.cl_alpha, a.autopilot_tau, a.accel_rate_limit,
                           a.exit_area, a.recovery_drag_gain, a.recovery_drag_time}) {
        h.add(v);
    }
    add(h, a.cd0_on);
    add(h, a.cd0_off);
    add(h, a.induced_k);
    add(h, a.cl_max);

    const Motor& m = w.motor;
    h.add(static_cast<std::uint8_t>(m.kind));
    add(h, m.thrust);
    h.add(m.burn_time);
    h.add(static_cast<std::uint8_t>(m.thrust_vectoring));

    const Guidance& g = w.guidance;
    h.add(static_cast<std::uint8_t>(g.kind));
    for (const double v : {g.nav_gain, g.unlock_time, g.g_ramp_time}) {
        h.add(v);
    }
    h.add(static_cast<std::uint8_t>(g.gravity_compensation));
    h.add(static_cast<std::uint8_t>(g.target_accel_term));
    add(h, g.loft);
    for (const double v : {g.support_interval, g.inertial_drift, g.track_noise}) {
        h.add(v);
    }
    // The P2 law options (W09 P3): they join the hash in the same change
    // that loads them, so the pinned library fingerprint moves once, here.
    h.add(static_cast<std::uint8_t>(g.bang_bang));
    for (const double v : {g.laser_dead_band, g.impact_angle_bias, g.track_noise_range}) {
        h.add(v);
    }

    const Seeker& s = w.seeker;
    h.add(static_cast<std::uint8_t>(s.kind));
    // The lock_time dwell (W10b P5) joins the hash in the same change that
    // loads it (the W09 P3 pattern above), so the pinned library fingerprint
    // moves once, here.
    for (const double v : {s.field_of_view, s.gimbal_limit, s.track_rate_limit, s.track_tau,
                           s.memory_time, s.reacquire_time, s.lock_time, s.activation_range,
                           s.search_half_angle, s.search_time, s.run_time}) {
        h.add(v);
    }
    h.add(s.ir.sensitivity);
    h.add(s.ir.atmosphere_loss);
    add(h, s.ir.ground_clutter);
    h.add(s.ir.sun_strength);
    h.add(s.ir.sun_half_angle);
    h.add(s.radar.reference_range);
    h.add(s.radar.reference_rcs);
    h.add(s.radar.notch_speed);
    h.add(s.radar.gimbal_limit);
    h.add(static_cast<std::uint8_t>(s.radar.filter_without_clutter));
    h.add(s.radar.multipath_height);
    for (const double v :
         {s.decoy_resistance, s.rise_gate, s.separation_gate, s.track_fov_factor}) {
        h.add(v);
    }
    h.add(s.imaging.sensitivity);
    h.add(s.imaging.min_angle);
    add(h, s.imaging.background);
    add(h, s.imaging.sun_factor);
    h.add(s.imaging.search_radius);
    h.add(s.imaging.imaging_parked_speed);
    h.add(static_cast<std::uint8_t>(s.lock_before_launch));
    h.add(s.target_categories);

    const Fuze& f = w.fuze;
    h.add(static_cast<std::uint8_t>(f.kind));
    for (const double v :
         {f.arm_time, f.arm_distance, f.trigger_radius, f.delay_gain, f.damage_radius,
          f.damage_at_centre, f.falloff_shape, f.damage_scatter}) {
        h.add(v);
    }
    add(h, f.hardness_factor);
    add(h, f.category_factor);

    const Limits& l = w.limits;
    // W07 launch zone / reaches: no_escape_g and min_g_available join the hash
    // in the same change that loads them (the W09 P3 pattern above), so the
    // pinned library fingerprint moves once, here.
    for (const double v : {l.max_flight_time, l.min_speed, l.no_escape_g, l.min_g_available,
                           l.self_destruct_after_loss, l.max_off_boresight, l.eject_speed}) {
        h.add(v);
    }
    h.add(static_cast<std::uint8_t>(l.launch));
    return h.value();
}

WeaponDefinition make_definition(WeaponParams p, std::uint16_t type) {
    WeaponDefinition d;
    d.fingerprint = fingerprint_of(p);
    d.codename = std::move(p.codename);
    d.type = type;
    d.airframe = std::move(p.airframe);
    d.motor = std::move(p.motor);
    d.guidance = std::move(p.guidance);
    d.seeker = p.seeker;
    d.fuze = p.fuze;
    d.limits = p.limits;
    return d;
}

WeaponLibrary::WeaponLibrary(const fs::path& data_weapons) {
    std::error_code ec;
    if (!fs::is_directory(data_weapons, ec)) {
        throw std::runtime_error(data_weapons.generic_string() + ": not a directory");
    }
    std::vector<fs::path> dirs;
    for (const fs::directory_entry& e : fs::directory_iterator(data_weapons)) {
        if (e.is_directory()) {
            dirs.push_back(e.path());
        }
    }
    std::ranges::sort(dirs, [](const fs::path& a, const fs::path& b) {
        return a.filename().string() < b.filename().string();
    });
    if (dirs.empty()) {
        throw std::runtime_error(data_weapons.generic_string() + ": no weapon directories");
    }
    if (dirs.size() > std::numeric_limits<std::uint16_t>::max()) {
        throw std::runtime_error(data_weapons.generic_string() + ": too many weapons");
    }
    defs_.reserve(dirs.size());
    core::StateHasher h;
    h.add(static_cast<std::uint64_t>(dirs.size()));
    for (const fs::path& d : dirs) {
        defs_.push_back(
            make_definition(load_weapon_params(d), static_cast<std::uint16_t>(defs_.size())));
        h.add(defs_.back().fingerprint);
    }
    fingerprint_ = h.value();
}

const WeaponDefinition& WeaponLibrary::operator[](std::uint16_t type) const {
    if (type >= defs_.size()) {
        throw std::out_of_range(std::format("weapon type {} (library has {})", type, defs_.size()));
    }
    return defs_[type];
}

std::optional<std::uint16_t> WeaponLibrary::find(std::string_view codename) const {
    // Sorted by codename, so a binary search.
    const auto it = std::ranges::lower_bound(defs_, codename, {}, &WeaponDefinition::codename);
    if (it == defs_.end() || it->codename != codename) {
        return std::nullopt;
    }
    return it->type;
}

void register_components(sim::Ecs& ecs) {
    ecs.register_component<WeaponsData>();
    ecs.register_component<MunitionBody>();
    ecs.register_component<MunitionGuidance>();
    ecs.register_component<MunitionSeeker>();
    ecs.register_component<MunitionFuze>();
    ecs.register_component<DamageLog>();
    ecs.register_component<MunitionDebug>();
}

sim::Entity ensure_weapons_data(sim::Ecs& ecs, const WeaponLibrary& library) {
    sim::Entity found{};
    ecs.each<WeaponsData>([&](sim::Entity e, WeaponsData&) {
        if (found.is_null()) {
            found = e;
        }
    });
    if (found.is_null()) {
        found = ecs.create<WeaponsData>();
    }
    ecs.get<WeaponsData>(found).fingerprint = library.fingerprint();
    return found;
}

sim::LoadResult load_snapshot_checked(sim::World& world, std::span<const std::uint8_t> bytes,
                                      const WeaponLibrary& library) {
    // The world as it was before the call. If save_snapshot itself throws,
    // nothing has been modified yet and the exception propagates with the
    // world intact; from here on every failure path restores from `before`.
    const std::vector<std::uint8_t> before = sim::save_snapshot(world);
    sim::LoadResult r = load_no_throw(world, bytes);
    if (r.ok) {
        bool found = false;
        std::uint64_t saved = 0;
        world.ecs().each<WeaponsData>([&](sim::Entity, WeaponsData& d) {
            if (!found) {
                found = true;
                saved = d.fingerprint;
            }
        });
        if (!found) {
            r.ok = false;
            r.error = "snapshot has no weapons data (WeaponsData)";
        } else if (saved != library.fingerprint()) {
            r.ok = false;
            r.error = std::format(
                "snapshot was saved with a different weapon library (fingerprint {:016x}, "
                "this build has {:016x})",
                saved, library.fingerprint());
        }
    }
    if (!r.ok) {
        // Put the world back; `before` was taken from it moments ago, so it
        // is a known-good state. A failed restore means the world can no
        // longer be trusted: fail loudly instead of handing back a result
        // that claims the world is intact (the component id conflict in
        // ecs.hpp aborts for the same reason, in Release builds too).
        const sim::LoadResult restore = load_no_throw(world, before);
        if (!restore.ok) {
            std::fprintf(stderr,
                         "viper: load_snapshot_checked could not restore the world after a "
                         "failed snapshot load (%s); the world is untrustworthy\n",
                         restore.error.c_str());
            std::abort();
        }
    }
    return r;
}

}  // namespace viper::weapons
