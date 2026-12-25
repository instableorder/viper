#include <viper/weapons/params.hpp>

#include <cmath>
#include <map>
#include <stdexcept>
#include <string_view>
#include <utility>

namespace viper::weapons {
namespace {

namespace fs = std::filesystem;

[[noreturn]] void fail(const fs::path& file, const std::string& key, const std::string& what) {
    throw std::runtime_error(file.generic_string() + ": " +
                             (key.empty() ? std::string{} : "key '" + key + "': ") + what);
}

struct Entry {
    double value = 0.0;
    std::string unit;
    bool used = false;
};

template <class E>
struct Word {
    std::string_view text;
    E value;
};

// weapon.csv, indexed by key. Every accessor marks the key as used; whatever
// is left afterwards is an unknown key.
class Scalars {
public:
    explicit Scalars(const fs::path& file) : file_(file) {
        const fm::Csv csv = fm::Csv::load(file);
        const std::size_t kc = csv.column("key");
        const std::size_t vc = csv.column("value");
        const std::size_t uc = csv.column("unit");
        for (std::size_t r = 0; r < csv.rows.size(); ++r) {
            const std::string& key = csv.rows[r][kc];
            Entry e;
            // fm::parse_number names the file but not the key; re-report with
            // the row's key and number so every scalar defect names both.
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
                fail(file, key, "value is not finite");
            }
            e.unit = csv.rows[r][uc];
            if (!entries_.emplace(key, std::move(e)).second) {
                fail(file, key, "duplicate key");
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

    // A kind selector: the word is in the unit column, the value is 0.
    template <class E, std::size_t N>
    E kind(const std::string& key, const Word<E> (&words)[N]) {
        const Entry& e = take(key);
        if (e.value != 0.0) {
            fail(file_, key, "kind selector must have value 0");
        }
        for (const Word<E>& w : words) {
            if (w.text == e.unit) {
                return w.value;
            }
        }
        std::string accepted;
        for (const Word<E>& w : words) {
            accepted += (accepted.empty() ? "" : ", ");
            accepted += w.text;
        }
        fail(file_, key, "unknown kind word '" + e.unit + "' (accepted: " + accepted + ")");
    }

    // `<table>_from`: the codename whose table file is shared, if given.
    // Absent -> empty string.
    std::string shared_from(const std::string& table) {
        const std::string key = table + "_from";
        const auto it = entries_.find(key);
        if (it == entries_.end()) {
            return {};
        }
        it->second.used = true;
        if (it->second.value != 0.0) {
            fail(file_, key, "value must be 0; the codename goes in the unit column");
        }
        const std::string& name = it->second.unit;
        if (name.empty() || name == "." || name == ".." ||
            name.find_first_of("/\\") != std::string::npos) {
            fail(file_, key, "not a codename: '" + name + "'");
        }
        return name;
    }

    void finish() const {
        for (const auto& [key, e] : entries_) {
            if (!e.used) {
                fail(file_, key, "unknown key");
            }
        }
    }

private:
    Entry& take(const std::string& key) {
        const auto it = entries_.find(key);
        if (it == entries_.end()) {
            fail(file_, key, "missing key");
        }
        it->second.used = true;
        return it->second;
    }

    fs::path file_;
    std::map<std::string, Entry> entries_;
};

fm::Table1 read_table(const fs::path& file) {
    fm::Table1 t = fm::load_table1(file);  // names the file on a bad axis
    for (std::size_t i = 0; i < t.x.size(); ++i) {
        if (!std::isfinite(t.x[i]) || !std::isfinite(t.y[i])) {
            fail(file, "", "row " + std::to_string(i + 1) + ": value is not finite");
        }
    }
    return t;
}

// One table of the set: <dir>/<name>.csv, or the sibling codename's file when
// weapon.csv has `<name>_from`. Optional tables come back empty.
fm::Table1 table(const fs::path& dir, Scalars& weapon, const std::string& name, bool optional) {
    const fs::path own = dir / (name + ".csv");
    const std::string from = weapon.shared_from(name);
    if (!from.empty()) {
        if (fs::exists(own)) {
            fail(own, name + "_from", "both a local file and a shared table are given");
        }
        return read_table(dir.parent_path() / from / (name + ".csv"));
    }
    if (optional && !fs::exists(own)) {
        return {};
    }
    return read_table(own);
}

constexpr Word<Propulsion> kPropulsion[] = {{"none", Propulsion::None},
                                            {"rocket", Propulsion::Rocket}};
constexpr Word<GuidanceKind> kGuidance[] = {{"none", GuidanceKind::None},
                                            {"pronav", GuidanceKind::ProNav},
                                            {"midcourse_pronav", GuidanceKind::MidcourseThenProNav},
                                            {"fixed_point", GuidanceKind::FixedPoint},
                                            {"laser_home", GuidanceKind::LaserHome}};
constexpr Word<SeekerKind> kSeeker[] = {{"none", SeekerKind::None},
                                        {"infrared", SeekerKind::Infrared},
                                        {"radar_active", SeekerKind::RadarActive},
                                        {"radar_semi_active", SeekerKind::RadarSemiActive},
                                        {"anti_radiation", SeekerKind::AntiRadiation},
                                        {"laser", SeekerKind::Laser},
                                        {"imaging_infrared", SeekerKind::ImagingInfrared}};
constexpr Word<FuzeKind> kFuze[] = {{"impact", FuzeKind::Impact},
                                    {"proximity", FuzeKind::Proximity}};
constexpr Word<LaunchKind> kLaunch[] = {{"rail", LaunchKind::Rail},
                                        {"eject", LaunchKind::Eject},
                                        {"ground_tube", LaunchKind::GroundTube}};

constexpr const char* kSurfaces[7] = {"unknown", "water", "bare", "vegetation",
                                      "urban",   "paved", "snow"};

}  // namespace

WeaponParams load_weapon_params(const fs::path& dir) {
    WeaponParams w;
    w.codename = dir.filename().string();
    if (w.codename.empty()) {  // a trailing slash
        w.codename = dir.parent_path().filename().string();
    }
    Scalars s(dir / "weapon.csv");

    Airframe& a = w.airframe;
    a.mass_launch = s.num("mass_launch");
    a.mass_burnout = s.num("mass_burnout");
    a.reference_area = s.num("reference_area");
    a.n_max = s.num("n_max");
    a.alpha_max = s.num("alpha_max");
    a.alpha_max_burning = s.num("alpha_max_burning");
    a.cl_alpha = s.num("cl_alpha");
    a.autopilot_tau = s.num("autopilot_tau");
    a.accel_rate_limit = s.num("accel_rate_limit");
    a.exit_area = s.num("exit_area");
    a.recovery_drag_gain = s.num("recovery_drag_gain");
    a.recovery_drag_time = s.num("recovery_drag_time");
    a.cd0_on = table(dir, s, "cd0_on", false);
    a.cd0_off = table(dir, s, "cd0_off", false);
    a.induced_k = table(dir, s, "induced_k", false);
    a.cl_max = table(dir, s, "cl_max", false);

    Motor& m = w.motor;
    m.kind = s.kind("propulsion", kPropulsion);
    m.burn_time = s.num("burn_time");
    m.thrust_vectoring = s.flag("thrust_vectoring");
    m.thrust = table(dir, s, "thrust", false);

    Guidance& g = w.guidance;
    g.kind = s.kind("guidance", kGuidance);
    g.nav_gain = s.num("nav_gain");
    g.unlock_time = s.num("unlock_time");
    g.g_ramp_time = s.num("g_ramp_time");
    g.gravity_compensation = s.flag("gravity_compensation");
    g.target_accel_term = s.flag("target_accel_term");
    g.support_interval = s.num("support_interval");
    g.inertial_drift = s.num("inertial_drift");
    g.track_noise = s.num("track_noise");
    g.track_noise_range = s.num("track_noise_range");
    g.bang_bang = s.flag("bang_bang");
    g.laser_dead_band = s.num("laser_dead_band");
    g.impact_angle_bias = s.num("impact_angle_bias");
    g.loft = table(dir, s, "loft", true);

    Seeker& k = w.seeker;
    k.kind = s.kind("seeker", kSeeker);
    k.field_of_view = s.num("field_of_view");
    k.gimbal_limit = s.num("gimbal_limit");
    k.track_rate_limit = s.num("track_rate_limit");
    k.track_tau = s.num("track_tau");
    k.memory_time = s.num("memory_time");
    k.reacquire_time = s.num("reacquire_time");
    k.lock_time = s.num("lock_time");
    k.activation_range = s.num("activation_range");
    k.search_half_angle = s.num("search_half_angle");
    k.search_time = s.num("search_time");
    k.run_time = s.num("run_time");
    k.ir.sensitivity = s.num("ir_sensitivity");
    k.ir.atmosphere_loss = s.num("ir_atmosphere_loss");
    for (std::size_t i = 0; i < 7; ++i) {
        k.ir.ground_clutter[i] = s.num(std::string("ir_ground_clutter_") + kSurfaces[i]);
    }
    k.ir.sun_strength = s.num("ir_sun_strength");
    k.ir.sun_half_angle = s.num("ir_sun_half_angle");
    k.radar.reference_range = s.num("radar_reference_range");
    k.radar.reference_rcs = s.num("radar_reference_rcs");
    k.radar.notch_speed = s.num("radar_notch_speed");
    k.radar.gimbal_limit = s.num("radar_gimbal_limit");
    k.radar.filter_without_clutter = s.flag("radar_filter_without_clutter");
    k.radar.multipath_height = s.num("radar_multipath_height");
    k.decoy_resistance = s.num("decoy_resistance");
    if (!(k.decoy_resistance >= 0.0 && k.decoy_resistance <= 1.0)) {
        fail(dir / "weapon.csv", "decoy_resistance", "must be from 0 to 1");
    }
    k.rise_gate = s.num("rise_gate");
    k.separation_gate = s.num("separation_gate");
    k.track_fov_factor = s.num("track_fov_factor");
    if (!(k.track_fov_factor > 0.0 && k.track_fov_factor <= 1.0)) {
        fail(dir / "weapon.csv", "track_fov_factor", "must be above 0 and at most 1");
    }
    const double mask = s.num("target_categories");
    if (mask < 0.0 || mask > 15.0 || mask != std::floor(mask)) {
        fail(dir / "weapon.csv", "target_categories", "must be an integer from 0 to 15");
    }
    k.target_categories = static_cast<std::uint8_t>(mask);

    Fuze& f = w.fuze;
    f.kind = s.kind("fuze", kFuze);
    f.arm_time = s.num("arm_time");
    f.arm_distance = s.num("arm_distance");
    f.trigger_radius = s.num("trigger_radius");
    f.delay_gain = s.num("delay_gain");
    // Negative values are rejected, not clamped: a negative delay would reach
    // an unsigned conversion (undefined), a negative damage or factor would
    // heal the target. (!(x >= 0) also rejects NaN.)
    if (!(f.delay_gain >= 0.0)) {
        fail(dir / "weapon.csv", "delay_gain", "must be 0 or more");
    }
    f.damage_radius = s.num("damage_radius");
    f.damage_at_centre = s.num("damage_at_centre");
    if (!(f.damage_at_centre >= 0.0)) {
        fail(dir / "weapon.csv", "damage_at_centre", "must be 0 or more");
    }
    f.falloff_shape = s.num("falloff_shape");
    if (f.falloff_shape <= 0.0) {
        fail(dir / "weapon.csv", "falloff_shape", "must be above 0");
    }
    f.damage_scatter = s.num("damage_scatter");
    if (f.damage_scatter < 0.0 || f.damage_scatter > 1.0) {
        fail(dir / "weapon.csv", "damage_scatter", "must be from 0 to 1");
    }
    for (std::size_t i = 0; i < 4; ++i) {
        const std::string key = "hardness_factor_" + std::to_string(i);
        f.hardness_factor[i] = s.num(key);
        if (!(f.hardness_factor[i] >= 0.0)) {
            fail(dir / "weapon.csv", key, "must be 0 or more");
        }
    }
    for (std::size_t i = 0; i < 4; ++i) {
        const std::string key = "category_factor_" + std::to_string(i);
        f.category_factor[i] = s.num(key);
        if (!(f.category_factor[i] >= 0.0)) {
            fail(dir / "weapon.csv", key, "must be 0 or more");
        }
    }

    Limits& l = w.limits;
    l.launch = s.kind("launch", kLaunch);
    l.max_flight_time = s.num("max_flight_time");
    l.min_speed = s.num("min_speed");
    // W07 launch zone / reaches: the escape target's turn g and the g_available
    // floor of reaches. Required like every other key (the loader is strict).
    l.no_escape_g = s.num("no_escape_g");
    l.min_g_available = s.num("min_g_available");
    l.self_destruct_after_loss = s.num("self_destruct_after_loss");
    l.max_off_boresight = s.num("max_off_boresight");
    l.eject_speed = s.num("eject_speed");
    l.launch_min_nz = s.num("launch_min_nz");
    l.launch_max_nz = s.num("launch_max_nz");
    if (!(l.launch_max_nz > l.launch_min_nz)) {
        fail(dir / "weapon.csv", "launch_max_nz", "must be above launch_min_nz");
    }
    l.min_release_interval = s.num("min_release_interval");
    if (!(l.min_release_interval >= 0.0)) {
        fail(dir / "weapon.csv", "min_release_interval", "must be 0 or more");
    }
    l.ripple_interval = s.num("ripple_interval");
    if (!(l.ripple_interval >= l.min_release_interval)) {
        fail(dir / "weapon.csv", "ripple_interval", "must be min_release_interval or more");
    }

    s.finish();
    return w;
}

}  // namespace viper::weapons
