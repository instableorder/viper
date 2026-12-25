// Weapon definition loader (W04 P1): the shipped directories load with the
// numbers in their files, and every defect is an error naming file and key.
#include "test_harness.hpp"

#include <viper/core/hash.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/params.hpp>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace viper;
namespace fs = std::filesystem;
namespace wp = viper::weapons;

namespace {

fs::path data_weapons() {
    return fs::path(VIPER_DATA_DIR) / "weapons";
}

// A scratch copy of kestrel, test_round and talon under a fresh temp directory.
struct Scratch {
    fs::path root;
    Scratch() {
        static int n = 0;
        root = fs::temp_directory_path() / ("viper_weapons_test_" + std::to_string(n++));
        fs::remove_all(root);
        fs::create_directories(root);
        fs::copy(data_weapons() / "kestrel", root / "kestrel", fs::copy_options::recursive);
        fs::copy(data_weapons() / "test_round", root / "test_round", fs::copy_options::recursive);
        fs::copy(data_weapons() / "talon", root / "talon", fs::copy_options::recursive);
    }
    ~Scratch() {
        std::error_code ec;
        fs::remove_all(root, ec);
    }
    fs::path dir() const { return root / "kestrel"; }

    std::string read(const char* file) const {
        std::ifstream in(dir() / file);
        std::stringstream ss;
        ss << in.rdbuf();
        return ss.str();
    }
    void write(const char* file, const std::string& text) const {
        std::ofstream(dir() / file, std::ios::binary) << text;
    }
    // Replace the first occurrence of `from` in a file.
    void replace(const char* file, const std::string& from, const std::string& to) const {
        std::string t = read(file);
        const auto at = t.find(from);
        CHECK(at != std::string::npos);
        if (at != std::string::npos) {
            t.replace(at, from.size(), to);
        }
        write(file, t);
    }
};

// The message of the error loading `dir`, or "" if it loads.
std::string error_of(const fs::path& dir) {
    try {
        (void)wp::load_weapon_params(dir);
    } catch (const std::exception& e) {
        return e.what();
    }
    return {};
}

bool has(const std::string& msg, const std::string& part) {
    return msg.find(part) != std::string::npos;
}

}  // namespace

VIPER_TEST("weapons: test_round loads with the numbers in the files") {
    const wp::WeaponParams w = wp::load_weapon_params(data_weapons() / "test_round");
    CHECK(w.codename == "test_round");
    CHECK(w.airframe.mass_launch == 100.0);
    CHECK(w.airframe.mass_burnout == 100.0);
    CHECK(w.airframe.reference_area == 0.05);
    CHECK(w.motor.kind == wp::Propulsion::None);
    CHECK(w.motor.thrust.x.size() == 1 && w.motor.thrust(5.0) == 0.0);
    CHECK(w.guidance.kind == wp::GuidanceKind::None);
    CHECK(w.guidance.loft.x.empty());
    CHECK(w.seeker.kind == wp::SeekerKind::None);
    CHECK(w.fuze.kind == wp::FuzeKind::Impact);
    CHECK(w.limits.launch == wp::LaunchKind::Eject);
    CHECK(w.limits.max_flight_time == 120.0);
    CHECK(w.airframe.cd0_on(1.0) == 0.5);
    CHECK(w.airframe.cd0_off(0.0) == 0.3);
}

VIPER_TEST("weapons: kestrel loads with the numbers in the files") {
    const wp::WeaponParams w = wp::load_weapon_params(data_weapons() / "kestrel");
    CHECK(w.codename == "kestrel");
    CHECK(w.airframe.mass_launch == 90.0);
    CHECK(w.airframe.mass_burnout == 70.0);
    CHECK(w.airframe.n_max == 30.0);
    CHECK(w.airframe.cl_alpha == 6.0);
    CHECK(w.airframe.cd0_on.x.size() == 5);
    CHECK(w.airframe.cd0_on(1.2) == 0.5);
    CHECK(w.airframe.cl_max(0.0) == 2.0);
    CHECK(w.motor.kind == wp::Propulsion::Rocket);
    CHECK(w.motor.burn_time == 5.0);
    CHECK(!w.motor.thrust_vectoring);
    CHECK(w.motor.thrust(0.0) == 12000.0);
    CHECK(w.guidance.kind == wp::GuidanceKind::ProNav);
    CHECK(w.guidance.nav_gain == 4.0);
    CHECK(w.guidance.gravity_compensation);
    CHECK(w.guidance.loft.x.size() == 3 && w.guidance.loft(5000.0) == 0.05);
    CHECK(w.seeker.kind == wp::SeekerKind::Infrared);
    CHECK(w.seeker.gimbal_limit == 0.45);
    CHECK(w.seeker.ir.ground_clutter[3] == 1.5);
    CHECK(w.seeker.target_categories == 1);
    CHECK(w.fuze.kind == wp::FuzeKind::Proximity);
    CHECK(w.fuze.trigger_radius == 8.0);
    CHECK(w.fuze.hardness_factor[3] == 0.4);
    CHECK(w.limits.launch == wp::LaunchKind::Rail);
    CHECK(w.limits.min_speed == 200.0);
}

VIPER_TEST("weapons: talon loads as an imaging fixed-point weapon") {
    const wp::WeaponParams w = wp::load_weapon_params(data_weapons() / "talon");
    CHECK(w.codename == "talon");
    CHECK(w.seeker.kind == wp::SeekerKind::ImagingInfrared);
    CHECK(w.guidance.kind == wp::GuidanceKind::FixedPoint);
    CHECK(w.guidance.support_interval == 0.0);
    CHECK(w.seeker.target_categories == 3);
    CHECK(!w.seeker.lock_before_launch);
    CHECK(w.seeker.imaging.min_angle == 0.001);
    CHECK(w.seeker.imaging.background[1] == 1.0);
    CHECK(w.seeker.imaging.background[4] == 5.0);
    CHECK(w.seeker.imaging.search_radius == 500.0);
    CHECK(w.seeker.imaging.imaging_parked_speed == 5.0);
    CHECK(w.seeker.imaging.sun_factor(0.0) == 0.0);
    CHECK(w.seeker.imaging.sun_factor(1.0) == 1.0);
    CHECK(w.airframe.cd0_on.x.size() == 5);  // shared from kestrel
}

// ---- An independent key -> field oracle ----------------------------------------
// The expected values come from reading weapon.csv here (a plain split, not the
// loader), and the key -> field mapping is written out below by hand, so a
// swapped key in the loader fails these tests.

struct Field {
    const char* key;
    double (*get)(const wp::WeaponParams&);
};

// clang-format off
const Field kFields[] = {
    {"mass_launch", [](const wp::WeaponParams& w) { return w.airframe.mass_launch; }},
    {"mass_burnout", [](const wp::WeaponParams& w) { return w.airframe.mass_burnout; }},
    {"reference_area", [](const wp::WeaponParams& w) { return w.airframe.reference_area; }},
    {"n_max", [](const wp::WeaponParams& w) { return w.airframe.n_max; }},
    {"alpha_max", [](const wp::WeaponParams& w) { return w.airframe.alpha_max; }},
    {"alpha_max_burning", [](const wp::WeaponParams& w) { return w.airframe.alpha_max_burning; }},
    {"cl_alpha", [](const wp::WeaponParams& w) { return w.airframe.cl_alpha; }},
    {"autopilot_tau", [](const wp::WeaponParams& w) { return w.airframe.autopilot_tau; }},
    {"accel_rate_limit", [](const wp::WeaponParams& w) { return w.airframe.accel_rate_limit; }},
    {"exit_area", [](const wp::WeaponParams& w) { return w.airframe.exit_area; }},
    {"recovery_drag_gain", [](const wp::WeaponParams& w) { return w.airframe.recovery_drag_gain; }},
    {"recovery_drag_time", [](const wp::WeaponParams& w) { return w.airframe.recovery_drag_time; }},
    {"burn_time", [](const wp::WeaponParams& w) { return w.motor.burn_time; }},
    {"thrust_vectoring", [](const wp::WeaponParams& w) { return w.motor.thrust_vectoring ? 1.0 : 0.0; }},
    {"nav_gain", [](const wp::WeaponParams& w) { return w.guidance.nav_gain; }},
    {"unlock_time", [](const wp::WeaponParams& w) { return w.guidance.unlock_time; }},
    {"g_ramp_time", [](const wp::WeaponParams& w) { return w.guidance.g_ramp_time; }},
    {"gravity_compensation", [](const wp::WeaponParams& w) { return w.guidance.gravity_compensation ? 1.0 : 0.0; }},
    {"target_accel_term", [](const wp::WeaponParams& w) { return w.guidance.target_accel_term ? 1.0 : 0.0; }},
    {"support_interval", [](const wp::WeaponParams& w) { return w.guidance.support_interval; }},
    {"inertial_drift", [](const wp::WeaponParams& w) { return w.guidance.inertial_drift; }},
    {"track_noise", [](const wp::WeaponParams& w) { return w.guidance.track_noise; }},
    {"track_noise_range", [](const wp::WeaponParams& w) { return w.guidance.track_noise_range; }},
    {"bang_bang", [](const wp::WeaponParams& w) { return static_cast<double>(w.guidance.bang_bang); }},
    {"laser_dead_band", [](const wp::WeaponParams& w) { return w.guidance.laser_dead_band; }},
    {"impact_angle_bias", [](const wp::WeaponParams& w) { return w.guidance.impact_angle_bias; }},
    {"field_of_view", [](const wp::WeaponParams& w) { return w.seeker.field_of_view; }},
    {"gimbal_limit", [](const wp::WeaponParams& w) { return w.seeker.gimbal_limit; }},
    {"track_rate_limit", [](const wp::WeaponParams& w) { return w.seeker.track_rate_limit; }},
    {"track_tau", [](const wp::WeaponParams& w) { return w.seeker.track_tau; }},
    {"memory_time", [](const wp::WeaponParams& w) { return w.seeker.memory_time; }},
    {"reacquire_time", [](const wp::WeaponParams& w) { return w.seeker.reacquire_time; }},
    {"lock_time", [](const wp::WeaponParams& w) { return w.seeker.lock_time; }},
    {"activation_range", [](const wp::WeaponParams& w) { return w.seeker.activation_range; }},
    {"search_half_angle", [](const wp::WeaponParams& w) { return w.seeker.search_half_angle; }},
    {"search_time", [](const wp::WeaponParams& w) { return w.seeker.search_time; }},
    {"run_time", [](const wp::WeaponParams& w) { return w.seeker.run_time; }},
    {"ir_sensitivity", [](const wp::WeaponParams& w) { return w.seeker.ir.sensitivity; }},
    {"ir_atmosphere_loss", [](const wp::WeaponParams& w) { return w.seeker.ir.atmosphere_loss; }},
    {"ir_ground_clutter_unknown", [](const wp::WeaponParams& w) { return w.seeker.ir.ground_clutter[0]; }},
    {"ir_ground_clutter_water", [](const wp::WeaponParams& w) { return w.seeker.ir.ground_clutter[1]; }},
    {"ir_ground_clutter_bare", [](const wp::WeaponParams& w) { return w.seeker.ir.ground_clutter[2]; }},
    {"ir_ground_clutter_vegetation", [](const wp::WeaponParams& w) { return w.seeker.ir.ground_clutter[3]; }},
    {"ir_ground_clutter_urban", [](const wp::WeaponParams& w) { return w.seeker.ir.ground_clutter[4]; }},
    {"ir_ground_clutter_paved", [](const wp::WeaponParams& w) { return w.seeker.ir.ground_clutter[5]; }},
    {"ir_ground_clutter_snow", [](const wp::WeaponParams& w) { return w.seeker.ir.ground_clutter[6]; }},
    {"ir_sun_strength", [](const wp::WeaponParams& w) { return w.seeker.ir.sun_strength; }},
    {"ir_sun_half_angle", [](const wp::WeaponParams& w) { return w.seeker.ir.sun_half_angle; }},
    {"radar_reference_range", [](const wp::WeaponParams& w) { return w.seeker.radar.reference_range; }},
    {"radar_reference_rcs", [](const wp::WeaponParams& w) { return w.seeker.radar.reference_rcs; }},
    {"radar_notch_speed", [](const wp::WeaponParams& w) { return w.seeker.radar.notch_speed; }},
    {"radar_gimbal_limit", [](const wp::WeaponParams& w) { return w.seeker.radar.gimbal_limit; }},
    {"radar_filter_without_clutter", [](const wp::WeaponParams& w) { return w.seeker.radar.filter_without_clutter ? 1.0 : 0.0; }},
    {"radar_multipath_height", [](const wp::WeaponParams& w) { return w.seeker.radar.multipath_height; }},
    {"imaging_sensitivity", [](const wp::WeaponParams& w) { return w.seeker.imaging.sensitivity; }},
    {"imaging_min_angle", [](const wp::WeaponParams& w) { return w.seeker.imaging.min_angle; }},
    {"imaging_background_unknown", [](const wp::WeaponParams& w) { return w.seeker.imaging.background[0]; }},
    {"imaging_background_water", [](const wp::WeaponParams& w) { return w.seeker.imaging.background[1]; }},
    {"imaging_background_bare", [](const wp::WeaponParams& w) { return w.seeker.imaging.background[2]; }},
    {"imaging_background_vegetation", [](const wp::WeaponParams& w) { return w.seeker.imaging.background[3]; }},
    {"imaging_background_urban", [](const wp::WeaponParams& w) { return w.seeker.imaging.background[4]; }},
    {"imaging_background_paved", [](const wp::WeaponParams& w) { return w.seeker.imaging.background[5]; }},
    {"imaging_background_snow", [](const wp::WeaponParams& w) { return w.seeker.imaging.background[6]; }},
    {"imaging_search_radius", [](const wp::WeaponParams& w) { return w.seeker.imaging.search_radius; }},
    {"imaging_parked_speed", [](const wp::WeaponParams& w) { return w.seeker.imaging.imaging_parked_speed; }},
    {"lock_before_launch", [](const wp::WeaponParams& w) { return w.seeker.lock_before_launch ? 1.0 : 0.0; }},
    {"decoy_resistance", [](const wp::WeaponParams& w) { return w.seeker.decoy_resistance; }},
    {"rise_gate", [](const wp::WeaponParams& w) { return w.seeker.rise_gate; }},
    {"separation_gate", [](const wp::WeaponParams& w) { return w.seeker.separation_gate; }},
    {"track_fov_factor", [](const wp::WeaponParams& w) { return w.seeker.track_fov_factor; }},
    {"target_categories", [](const wp::WeaponParams& w) { return static_cast<double>(w.seeker.target_categories); }},
    {"arm_time", [](const wp::WeaponParams& w) { return w.fuze.arm_time; }},
    {"arm_distance", [](const wp::WeaponParams& w) { return w.fuze.arm_distance; }},
    {"trigger_radius", [](const wp::WeaponParams& w) { return w.fuze.trigger_radius; }},
    {"delay_gain", [](const wp::WeaponParams& w) { return w.fuze.delay_gain; }},
    {"damage_radius", [](const wp::WeaponParams& w) { return w.fuze.damage_radius; }},
    {"damage_at_centre", [](const wp::WeaponParams& w) { return w.fuze.damage_at_centre; }},
    {"falloff_shape", [](const wp::WeaponParams& w) { return w.fuze.falloff_shape; }},
    {"damage_scatter", [](const wp::WeaponParams& w) { return w.fuze.damage_scatter; }},
    {"hardness_factor_0", [](const wp::WeaponParams& w) { return w.fuze.hardness_factor[0]; }},
    {"hardness_factor_1", [](const wp::WeaponParams& w) { return w.fuze.hardness_factor[1]; }},
    {"hardness_factor_2", [](const wp::WeaponParams& w) { return w.fuze.hardness_factor[2]; }},
    {"hardness_factor_3", [](const wp::WeaponParams& w) { return w.fuze.hardness_factor[3]; }},
    {"category_factor_0", [](const wp::WeaponParams& w) { return w.fuze.category_factor[0]; }},
    {"category_factor_1", [](const wp::WeaponParams& w) { return w.fuze.category_factor[1]; }},
    {"category_factor_2", [](const wp::WeaponParams& w) { return w.fuze.category_factor[2]; }},
    {"category_factor_3", [](const wp::WeaponParams& w) { return w.fuze.category_factor[3]; }},
    {"max_flight_time", [](const wp::WeaponParams& w) { return w.limits.max_flight_time; }},
    {"min_speed", [](const wp::WeaponParams& w) { return w.limits.min_speed; }},
    {"no_escape_g", [](const wp::WeaponParams& w) { return w.limits.no_escape_g; }},
    {"min_g_available", [](const wp::WeaponParams& w) { return w.limits.min_g_available; }},
    {"self_destruct_after_loss", [](const wp::WeaponParams& w) { return w.limits.self_destruct_after_loss; }},
    {"max_off_boresight", [](const wp::WeaponParams& w) { return w.limits.max_off_boresight; }},
    {"eject_speed", [](const wp::WeaponParams& w) { return w.limits.eject_speed; }},
};
// clang-format on

constexpr const char* kKindKeys[] = {"propulsion", "guidance", "seeker", "fuze", "launch"};

struct Row {
    std::string key, value, unit;
};

// weapon.csv read with a plain split: '#' lines and the header are skipped.
std::vector<Row> read_rows(const fs::path& file) {
    std::ifstream in(file);
    std::vector<Row> rows;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#' || line.rfind("key,", 0) == 0) {
            continue;
        }
        std::vector<std::string> f;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) {
            f.push_back(cell);
        }
        CHECK(f.size() >= 3);
        if (f.size() >= 3) {
            rows.push_back({f[0], f[1], f[2]});
        }
    }
    return rows;
}

bool is_kind_key(const std::string& k) {
    for (const char* c : kKindKeys) {
        if (k == c) {
            return true;
        }
    }
    return false;
}

// Every scalar key of `dir`/weapon.csv equals the loaded field, and the file
// holds exactly the keys the table names (so none is unchecked).
void check_scalars(const fs::path& dir) {
    const wp::WeaponParams w = wp::load_weapon_params(dir);
    const std::vector<Row> rows = read_rows(dir / "weapon.csv");
    std::size_t scalars = 0;
    for (const Row& r : rows) {
        if (is_kind_key(r.key)) {
            continue;
        }
        ++scalars;
        const Field* f = nullptr;
        for (const Field& c : kFields) {
            if (r.key == c.key) {
                f = &c;
            }
        }
        CHECK(f != nullptr);
        if (f != nullptr) {
            const double expected = std::strtod(r.value.c_str(), nullptr);
            CHECK(f->get(w) == expected);
        }
    }
    CHECK(scalars == std::size(kFields));
    CHECK(rows.size() == std::size(kFields) + std::size(kKindKeys));
}

VIPER_TEST("weapons: every scalar key of each shipped weapon.csv equals its loaded field") {
    check_scalars(data_weapons() / "kestrel");
    check_scalars(data_weapons() / "merlin");
    check_scalars(data_weapons() / "test_round");
    check_scalars(data_weapons() / "test_missile");
    check_scalars(data_weapons() / "eel");
    check_scalars(data_weapons() / "adder");
    check_scalars(data_weapons() / "mamba");
}

VIPER_TEST("weapons: every scalar key lands in its own field (all values distinct)") {
    // Each scalar gets a value no other key has, so a swapped key fails; the
    // flags are set one at a time, since they can only hold 0 or 1.
    const char* flags[] = {"thrust_vectoring",  "gravity_compensation",
                           "target_accel_term", "radar_filter_without_clutter",
                           "bang_bang",         "lock_before_launch"};
    for (int on = 0; on < 6; ++on) {
        const Scratch s;
        std::string text = "key,value,unit,page,status,basis\n";
        int i = 0;
        for (const Row& r : read_rows(s.dir() / "weapon.csv")) {
            std::string v = r.value;
            if (is_kind_key(r.key)) {
                // keep the word, value 0
            } else if (r.key == "target_categories") {
                v = "10";
            } else if (r.key == "damage_scatter") {
                v = "0.75";  // the loader accepts 0..1 only; still distinct from every other value
            } else if (r.key == "track_fov_factor") {
                v = "0.625";  // above 0, at most 1
            } else if (r.key == "decoy_resistance") {
                v = "0.375";  // 0..1
            } else {
                const bool flag = r.key == flags[0] || r.key == flags[1] || r.key == flags[2] ||
                                  r.key == flags[3] || r.key == flags[4] || r.key == flags[5];
                v = flag ? (r.key == flags[on] ? "1" : "0") : std::to_string(1000 + i) + ".25";
            }
            ++i;
            text += r.key + "," + v + "," + r.unit + ",,tuning,x\n";
        }
        s.write("weapon.csv", text);
        check_scalars(s.dir());
    }
}

VIPER_TEST("weapons: every kind word of the five selectors loads to its enum") {
    struct Case {
        const char* key;
        const char* word;
        int expected;
    };
    // Written out here, not taken from the loader's tables.
    const Case cases[] = {
        {"propulsion", "none", 0},
        {"propulsion", "rocket", 1},
        {"guidance", "none", 0},
        {"guidance", "pronav", 1},
        {"guidance", "midcourse_pronav", 2},
        {"guidance", "fixed_point", 3},
        {"guidance", "laser_home", 4},
        {"seeker", "none", 0},
        {"seeker", "infrared", 1},
        {"seeker", "radar_active", 2},
        {"seeker", "radar_semi_active", 3},
        {"seeker", "anti_radiation", 4},
        {"seeker", "laser", 5},
        {"seeker", "imaging_infrared", 6},
        {"fuze", "impact", 0},
        {"fuze", "proximity", 1},
        {"launch", "rail", 0},
        {"launch", "eject", 1},
        {"launch", "ground_tube", 2},
    };
    for (const Case& c : cases) {
        const Scratch s;
        std::string text = "key,value,unit,page,status,basis\n";
        for (const Row& r : read_rows(s.dir() / "weapon.csv")) {
            text +=
                r.key + "," + r.value + "," + (r.key == c.key ? c.word : r.unit) + ",,tuning,x\n";
        }
        s.write("weapon.csv", text);
        const wp::WeaponParams w = wp::load_weapon_params(s.dir());
        const std::string k = c.key;
        int got = -1;
        if (k == "propulsion") {
            got = static_cast<int>(w.motor.kind);
        } else if (k == "guidance") {
            got = static_cast<int>(w.guidance.kind);
        } else if (k == "seeker") {
            got = static_cast<int>(w.seeker.kind);
        } else if (k == "fuze") {
            got = static_cast<int>(w.fuze.kind);
        } else {
            got = static_cast<int>(w.limits.launch);
        }
        CHECK(got == c.expected);
    }
}

VIPER_TEST("weapons: a shipped weapon's off-boresight cue limit is within its seeker gimbal") {
    const wp::WeaponLibrary lib(data_weapons());
    for (std::size_t i = 0; i < lib.size(); ++i) {
        const wp::WeaponParams w =
            wp::load_weapon_params(data_weapons() / lib[static_cast<std::uint16_t>(i)].codename);
        if (w.seeker.kind != wp::SeekerKind::None) {
            CHECK(w.limits.max_off_boresight <= w.seeker.gimbal_limit);
        }
    }
}

VIPER_TEST("weapons: a pristine scratch copy loads") {
    const Scratch s;
    CHECK(error_of(s.dir()).empty());
}

VIPER_TEST("weapons: a missing key names file and key") {
    const Scratch s;
    s.replace("weapon.csv", "nav_gain,4,,,tuning,invented for Viper\n", "");
    const std::string e = error_of(s.dir());
    CHECK(has(e, "weapon.csv"));
    CHECK(has(e, "'nav_gain'"));
    CHECK(has(e, "missing"));
}

VIPER_TEST("weapons: an unknown key names file and key") {
    const Scratch s;
    s.write("weapon.csv", s.read("weapon.csv") + "nav_gian,1,,,tuning,invented for Viper\n");
    const std::string e = error_of(s.dir());
    CHECK(has(e, "weapon.csv"));
    CHECK(has(e, "'nav_gian'"));
    CHECK(has(e, "unknown key"));
}

VIPER_TEST("weapons: an unknown kind word names file and key") {
    const Scratch s;
    s.replace("weapon.csv", "seeker,0,infrared", "seeker,0,heatseeker");
    const std::string e = error_of(s.dir());
    CHECK(has(e, "weapon.csv"));
    CHECK(has(e, "'seeker'"));
    CHECK(has(e, "heatseeker"));
}

VIPER_TEST("weapons: a kind selector with a non-zero value names the key") {
    const Scratch s;
    s.replace("weapon.csv", "seeker,0,infrared", "seeker,1,infrared");
    const std::string e = error_of(s.dir());
    CHECK(has(e, "weapon.csv"));
    CHECK(has(e, "'seeker'"));
    CHECK(has(e, "must have value 0"));
}

VIPER_TEST("weapons: a table axis that does not ascend names the file") {
    const Scratch s;
    s.replace("cd0_on.csv", "1.2,0.5", "0.9,0.5");
    const std::string e = error_of(s.dir());
    CHECK(has(e, "cd0_on.csv"));
    CHECK(has(e, "not ascending"));
}

// `nan`, `inf` and `-inf` are outside the standard from_chars grammar, so
// whether the loader's "value is not finite" guard or fm::parse_number's
// "not a number" fires depends on the platform parser: libstdc++ and libc++
// accept the literals (the strict "not finite" expectation, which is what
// the Linux CI toolchains hit), a strict parser rejects the literal first.
// The oracle must not depend on that parser extension, so it accepts either
// message; both name the file, and the key is always wrapped in by Scalars.
VIPER_TEST("weapons: a non-finite scalar names file and key") {
    for (const char* bad : {"nan", "inf", "-inf"}) {
        const Scratch s;
        s.replace("weapon.csv", "nav_gain,4,", std::string("nav_gain,") + bad + ",");
        const std::string e = error_of(s.dir());
        CHECK(has(e, "weapon.csv"));
        CHECK(has(e, "'nav_gain'"));
        CHECK(has(e, "not finite") || has(e, "not a number"));
    }
}

// Same parser-extension caveat as the scalar case above: a strict from_chars
// rejects "nan" before the table loader's isfinite guard, so accept either
// message. Both name the file.
VIPER_TEST("weapons: a non-finite table value names the file") {
    const Scratch s;
    s.replace("thrust.csv", "0,12000", "0,nan");
    const std::string e = error_of(s.dir());
    CHECK(has(e, "thrust.csv"));
    CHECK(has(e, "not finite") || has(e, "not a number"));
}

VIPER_TEST("weapons: a missing table file names the file") {
    const Scratch s;
    fs::remove(s.dir() / "cl_max.csv");
    CHECK(has(error_of(s.dir()), "cl_max.csv"));
}

VIPER_TEST("weapons: a duplicate key and a bad flag name the key") {
    {
        const Scratch s;
        s.write("weapon.csv", s.read("weapon.csv") + "nav_gain,5,,,tuning,invented for Viper\n");
        const std::string e = error_of(s.dir());
        CHECK(has(e, "'nav_gain'") && has(e, "duplicate"));
    }
    {
        const Scratch s;
        s.replace("weapon.csv", "gravity_compensation,1", "gravity_compensation,2");
        const std::string e = error_of(s.dir());
        CHECK(has(e, "'gravity_compensation'") && has(e, "weapon.csv"));
    }
}

// W11: a negative delay would reach an unsigned conversion, and a negative
// damage or factor would heal the target; each is refused at load, naming the
// key. (The shipped files are unchanged: the fingerprint pin below holds.)
VIPER_TEST("weapons: negative fuze and damage data name the key") {
    const std::pair<const char*, const char*> rows[] = {
        {"delay_gain,0,", "delay_gain"},
        {"damage_at_centre,1,", "damage_at_centre"},
        {"hardness_factor_0,1,", "hardness_factor_0"},
        {"hardness_factor_3,0.4,", "hardness_factor_3"},
        {"category_factor_0,1,", "category_factor_0"},
        {"category_factor_2,0.2,", "category_factor_2"},
    };
    for (const auto& [row, key] : rows) {
        const Scratch s;
        std::string bad = row;
        bad.replace(bad.find(',') + 1, std::string::npos, "-0.5,");
        s.replace("weapon.csv", row, bad);
        const std::string e = error_of(s.dir());
        CHECK(has(e, "weapon.csv"));
        CHECK(has(e, std::string("'") + key + "'"));
        CHECK(has(e, "0 or more"));
    }
    // Zero is allowed for all of them.
    const Scratch zero;
    zero.replace("weapon.csv", "damage_at_centre,1,", "damage_at_centre,0,");
    zero.replace("weapon.csv", "category_factor_0,1,", "category_factor_0,0,");
    CHECK(error_of(zero.dir()).empty());
}

VIPER_TEST("weapons: track_fov_factor out of (0, 1] names the key") {
    for (const char* bad : {"0", "-0.5", "1.5"}) {
        const Scratch s;
        s.replace("weapon.csv", "track_fov_factor,1.0", std::string("track_fov_factor,") + bad);
        CHECK(has(error_of(s.dir()), "'track_fov_factor'"));
    }
}

VIPER_TEST("weapons: decoy_resistance out of [0, 1] names the key") {
    for (const char* bad : {"-0.1", "1.5"}) {
        const Scratch s;
        s.replace("weapon.csv", "decoy_resistance,0.3,",
                  std::string("decoy_resistance,") + bad + ",");
        CHECK(has(error_of(s.dir()), "'decoy_resistance'"));
    }
}

VIPER_TEST("weapons: the W12 test weapons see decoys and differ only in resistance") {
    const wp::WeaponParams low = wp::load_weapon_params(data_weapons() / "test_z_kestrel_low");
    const wp::WeaponParams high = wp::load_weapon_params(data_weapons() / "test_z_kestrel_high");
    CHECK(low.seeker.target_categories == 5);
    CHECK(high.seeker.target_categories == 5);
    CHECK(low.seeker.decoy_resistance == 0.0);
    CHECK(high.seeker.decoy_resistance == 0.8);
    CHECK(low.seeker.rise_gate > 0.0 && low.seeker.rise_gate == high.seeker.rise_gate);
    CHECK(low.seeker.separation_gate > 0.0 &&
          low.seeker.separation_gate == high.seeker.separation_gate);
    CHECK(low.seeker.track_fov_factor > 0.0 &&
          low.seeker.track_fov_factor == high.seeker.track_fov_factor);
}

VIPER_TEST("weapons: target_categories out of range names the key") {
    for (const char* bad : {"16", "-1", "1.5"}) {
        const Scratch s;
        s.replace("weapon.csv", "target_categories,1", std::string("target_categories,") + bad);
        const std::string e = error_of(s.dir());
        CHECK(has(e, "weapon.csv"));
        CHECK(has(e, "'target_categories'"));
        CHECK(has(e, "0 to 15"));
    }
}

VIPER_TEST("weapons: a table shared from another codename") {
    const Scratch s;
    // kestrel takes test_round's cd0_on; the local file must go.
    fs::remove(s.dir() / "cd0_on.csv");
    s.write("weapon.csv", s.read("weapon.csv") + "cd0_on_from,0,test_round,,tuning,invented\n");
    const wp::WeaponParams w = wp::load_weapon_params(s.dir());
    CHECK(w.airframe.cd0_on.x.size() == 3);
    CHECK(w.airframe.cd0_on(1.0) == 0.5);

    // Both a local file and a shared one is an error.
    const Scratch both;
    both.write("weapon.csv",
               both.read("weapon.csv") + "cd0_on_from,0,test_round,,tuning,invented\n");
    const std::string e = error_of(both.dir());
    CHECK(has(e, "cd0_on.csv") && has(e, "cd0_on_from"));

    // A codename that does not exist names the file that is missing.
    const Scratch gone;
    fs::remove(gone.dir() / "cd0_on.csv");
    gone.write("weapon.csv", gone.read("weapon.csv") + "cd0_on_from,0,nonesuch,,tuning,invented\n");
    CHECK(has(error_of(gone.dir()), "nonesuch/cd0_on.csv"));

    // A path is not a codename.
    const Scratch path;
    fs::remove(path.dir() / "cd0_on.csv");
    path.write("weapon.csv", path.read("weapon.csv") + "cd0_on_from,0,../x,,tuning,invented\n");
    CHECK(has(error_of(path.dir()), "'cd0_on_from'"));
}

VIPER_TEST("weapons: shared-table codename guards name the key") {
    {
        const Scratch s;  // empty codename
        s.write("weapon.csv", s.read("weapon.csv") + "cd0_on_from,0,,,tuning,invented for Viper\n");
        const std::string e = error_of(s.dir());
        CHECK(has(e, "weapon.csv"));
        CHECK(has(e, "'cd0_on_from'"));
        CHECK(has(e, "not a codename"));
    }
    {
        const Scratch s;  // non-zero value
        s.write("weapon.csv",
                s.read("weapon.csv") + "cd0_on_from,5,x,,tuning,invented for Viper\n");
        const std::string e = error_of(s.dir());
        CHECK(has(e, "weapon.csv"));
        CHECK(has(e, "'cd0_on_from'"));
        CHECK(has(e, "value must be 0"));
    }
}

// ---- W04 P2: definition, library, fingerprint, snapshot -------------------

namespace {

// Split a CSV line on commas (no quoting in these files).
std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> out;
    std::string cur;
    for (const char c : line) {
        if (c == ',') {
            out.push_back(cur);
            cur.clear();
        } else {
            cur += c;
        }
    }
    out.push_back(cur);
    return out;
}

std::string join(const std::vector<std::string>& f) {
    std::string out;
    for (std::size_t i = 0; i < f.size(); ++i) {
        out += (i ? "," : "") + f[i];
    }
    return out;
}

std::string number_text(double v) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.17g", v);
    return buf;
}

std::vector<std::string> lines_of(const std::string& text) {
    std::vector<std::string> out;
    std::stringstream ss(text);
    std::string l;
    while (std::getline(ss, l)) {
        out.push_back(l);
    }
    return out;
}

// Number of data rows between the comment lines and the end: the first
// non-comment line is the header.
bool is_data_line(const std::vector<std::string>& lines, std::size_t i) {
    if (lines[i].empty() || lines[i][0] == '#') {
        return false;
    }
    for (std::size_t j = 0; j < i; ++j) {
        if (!lines[j].empty() && lines[j][0] != '#') {
            return true;  // a header came before
        }
    }
    return false;
}

// CHECK with a note saying which case failed.
#define CHECK_MSG(expr, note)                                     \
    do {                                                          \
        if (!(expr)) {                                            \
            std::fprintf(stderr, "  case: %s\n", (note).c_str()); \
        }                                                         \
        CHECK(expr);                                              \
    } while (false)

std::uint64_t library_fingerprint(const fs::path& root) {
    return wp::WeaponLibrary(root).fingerprint();
}

struct WeaponWorld {
    std::unique_ptr<sim::World> world;
    explicit WeaponWorld(const wp::WeaponLibrary& lib) {
        world = std::make_unique<sim::World>(5);
        sim::register_engine_components(world->ecs());
        wp::register_components(world->ecs());
        wp::ensure_weapons_data(world->ecs(), lib);
    }
};

std::uint64_t stored_fingerprint(const sim::World& w) {
    std::uint64_t f = 0;
    const_cast<sim::World&>(w).ecs().each<wp::WeaponsData>(
        [&](sim::Entity, wp::WeaponsData& d) { f = d.fingerprint; });
    return f;
}

}  // namespace

VIPER_TEST("weapons: library numbers types in sorted codename order and finds codenames") {
    const wp::WeaponLibrary lib(data_weapons());
    CHECK(lib.size() >= 2);
    const auto k = lib.find("kestrel");
    const auto t = lib.find("test_round");
    CHECK(k.has_value() && t.has_value());
    if (k && t) {
        CHECK(*k < *t);  // "kestrel" < "test_round"
        CHECK(lib[*k].codename == "kestrel");
        CHECK(lib[*k].type == *k);
        CHECK(lib[*k].airframe.mass_launch == 90.0);
        CHECK(lib[*t].airframe.mass_launch == 100.0);
        CHECK(lib[*t].limits.eject_speed == 5.0);
        CHECK(lib[*k].seeker.ir.ground_clutter[3] == 1.5);
        CHECK(lib[*k].fingerprint != lib[*t].fingerprint);
    }
    for (std::size_t i = 1; i < lib.size(); ++i) {
        CHECK(lib[static_cast<std::uint16_t>(i - 1)].codename <
              lib[static_cast<std::uint16_t>(i)].codename);
    }
}

VIPER_TEST("weapons: unknown codename is nullopt, unknown type throws out_of_range") {
    const wp::WeaponLibrary lib(data_weapons());
    CHECK(!lib.find("nonesuch").has_value());
    CHECK(!lib.find("").has_value());
    CHECK(!lib.find("kestre").has_value());
    bool threw = false;
    try {
        (void)lib[static_cast<std::uint16_t>(lib.size())];
    } catch (const std::out_of_range&) {
        threw = true;
    }
    CHECK(threw);
}

VIPER_TEST("weapons: a library over a bad directory throws") {
    bool missing = false;
    try {
        wp::WeaponLibrary lib(fs::temp_directory_path() / "viper_weapons_no_such_dir");
    } catch (const std::runtime_error&) {
        missing = true;
    }
    CHECK(missing);

    const Scratch s;
    s.write("weapon.csv", s.read("weapon.csv") + "nav_gian,1,,,tuning,x\n");
    std::string msg;
    try {
        wp::WeaponLibrary lib(s.root);
    } catch (const std::runtime_error& e) {
        msg = e.what();
    }
    CHECK(has(msg, "weapon.csv") && has(msg, "'nav_gian'"));
}

// weapons.reload (apps/headless/main.cpp, apps/viper/main.cpp) keeps the
// library in a std::optional and calls emplace on it. The command itself is in
// the apps and cannot be linked here; this is the behaviour it relies on.
VIPER_TEST("weapons: a failed reload throws naming the path and leaves no stale library") {
    std::optional<wp::WeaponLibrary> kept;
    kept.emplace(data_weapons());
    CHECK(kept.has_value());
    const std::uint64_t good = kept->fingerprint();
    // adder, beam_heavy, beam_light, drift, eel, gravel_high_drag, gravel_heavy,
    // gravel_light, gravel_medium, kestrel, mamba, merlin, test_missile, test_round,
    // test_z_kestrel_high/low, talon, wasp
    CHECK(kept->size() == 18);

    const fs::path bad = fs::temp_directory_path() / "viper_weapons_reload_no_such_dir";
    fs::remove_all(bad);
    std::string msg;
    try {
        kept.emplace(bad);
    } catch (const std::exception& e) {
        msg = e.what();
    }
    CHECK(has(msg, bad.generic_string()));
    CHECK(!kept.has_value());

    // A directory that exists but holds a defective weapon names that file.
    const Scratch s;
    s.write("weapon.csv", s.read("weapon.csv") + "nav_gian,1,,,tuning,x\n");
    msg.clear();
    try {
        kept.emplace(s.root);
    } catch (const std::exception& e) {
        msg = e.what();
    }
    CHECK(has(msg, "weapon.csv"));
    CHECK(!kept.has_value());

    // And a later good reload brings the same library back.
    kept.emplace(data_weapons());
    CHECK(kept.has_value() && kept->fingerprint() == good);
}

VIPER_TEST("weapons: fingerprint is stable across loads and is the library hash of the order") {
    const wp::WeaponLibrary a(data_weapons());
    const wp::WeaponLibrary b(data_weapons());
    CHECK(a.fingerprint() == b.fingerprint());
    CHECK(a.fingerprint() != 0);
    for (std::size_t i = 0; i < a.size(); ++i) {
        const std::uint16_t t = static_cast<std::uint16_t>(i);
        CHECK(a[t].fingerprint == b[t].fingerprint);
        CHECK(a[t].fingerprint ==
              wp::fingerprint_of(wp::load_weapon_params(data_weapons() / a[t].codename)));
    }
}

// The plan's cross-platform acceptance criterion: the library fingerprint is
// equal on both golden platforms. Nothing in the hash is platform-dependent
// by construction (StateHasher hashes integers little-endian and doubles by
// their IEEE bits; the loader parses with from_chars, which is locale
// independent), but the only way to test that is to pin the value: this
// constant is the fingerprint of the shipped data/weapons library. Re-record
// it in the same pull request when the weapon data changes, the same
// discipline as the determinism goldens (CONTRIBUTING.md); a platform that
// hashes differently fails here instead of silently breaking cross-platform
// snapshot refusal.
VIPER_TEST("weapons: the shipped library fingerprint is the pinned cross-platform value") {
    const wp::WeaponLibrary lib(data_weapons());
    CHECK(lib.fingerprint() == 0xe2bfbfd2cb3126bfULL);
}

VIPER_TEST("weapons: changing any single value changes the fingerprint") {
    const Scratch base;
    const std::uint64_t reference = library_fingerprint(base.root);
    int mutations = 0;

    // Two alternative words per kind selector: one differs from any current word.
    const std::vector<std::pair<std::string, std::pair<std::string, std::string>>> kinds = {
        {"propulsion", {"none", "rocket"}},
        {"guidance", {"none", "pronav"}},
        {"seeker", {"none", "infrared"}},
        {"fuze", {"impact", "proximity"}},
        {"launch", {"eject", "rail"}}};

    for (const char* codename : {"kestrel", "test_round", "talon"}) {
        for (const auto& entry : fs::directory_iterator(base.root / codename)) {
            const std::string file = entry.path().filename().string();
            const std::vector<std::string> lines = lines_of([&] {
                std::ifstream in(entry.path());
                std::stringstream ss;
                ss << in.rdbuf();
                return ss.str();
            }());
            for (std::size_t i = 0; i < lines.size(); ++i) {
                if (!is_data_line(lines, i)) {
                    continue;
                }
                const std::vector<std::string> f = split(lines[i]);
                // Columns changed one at a time: weapon.csv has the value
                // (index 1) and, for selectors, the word (index 2); tables
                // have the break point (0) and the value (1).
                std::vector<std::pair<std::size_t, std::string>> changes;
                if (file == "weapon.csv") {
                    const std::string& key = f[0];
                    bool is_kind = false;
                    for (const auto& [k, alts] : kinds) {
                        if (k == key) {
                            is_kind = true;
                            changes.emplace_back(2, f[2] == alts.first ? alts.second : alts.first);
                        }
                    }
                    if (key.size() > 5 && key.substr(key.size() - 5) == "_from") {
                        // Shared table: value must stay 0, the codename in
                        // the unit column selects the source weapon.
                        changes.emplace_back(2, f[2] == "kestrel" ? "test_round" : "kestrel");
                    } else if (!is_kind) {
                        const double v = std::stod(f[1]);
                        const bool flag =
                            key == "thrust_vectoring" || key == "gravity_compensation" ||
                            key == "target_accel_term" || key == "radar_filter_without_clutter" ||
                            key == "bang_bang" || key == "lock_before_launch";
                        const double nv = flag                         ? 1.0 - v
                                          : key == "target_categories" ? v + 2.0
                                          : key == "track_fov_factor"  ? v - 0.125
                                                                       : v + 0.125;
                        changes.emplace_back(1, number_text(nv));
                    }
                } else {
                    changes.emplace_back(0, number_text(std::stod(f[0]) + 1e-4));
                    changes.emplace_back(1, number_text(std::stod(f[1]) + 0.125));
                }
                for (const auto& [col, text] : changes) {
                    // Fresh copy of the pristine files, one change.
                    const Scratch m;
                    std::vector<std::string> ls = lines;
                    std::vector<std::string> g = f;
                    g[col] = text;
                    ls[i] = join(g);
                    std::string out;
                    for (const std::string& l : ls) {
                        out += l + "\n";
                    }
                    std::ofstream(m.root / codename / file, std::ios::binary) << out;
                    std::uint64_t fp;
                    try {
                        fp = library_fingerprint(m.root);
                    } catch (const std::exception& e) {
                        CHECK_MSG(false, std::string(codename) + "/" + file + " line " +
                                             std::to_string(i + 1) + ": " + e.what());
                        fp = reference;  // keep the check below failing on a load error
                    }
                    CHECK_MSG(fp != reference, std::string(codename) + "/" + file + " line " +
                                                   std::to_string(i + 1) + " col " +
                                                   std::to_string(col));
                    ++mutations;
                }
            }
        }
    }
    CHECK(mutations > 150);
}

VIPER_TEST("weapons: the library fingerprint depends on the codenames and their order") {
    const Scratch s;
    const std::uint64_t before = library_fingerprint(s.root);
    fs::rename(s.root / "kestrel", s.root / "zeta");  // sorts after talon and test_round now
    {  // talon shares its tables from kestrel; point them at the new codename.
        std::ifstream in(s.root / "talon" / "weapon.csv");
        std::stringstream ss;
        ss << in.rdbuf();
        in.close();
        std::string text = ss.str();
        std::size_t at = text.find(",kestrel,,");
        while (at != std::string::npos) {
            text.replace(at, std::string(",kestrel,,").size(), ",zeta,,");
            at = text.find(",kestrel,,", at + std::string(",zeta,,").size());
        }
        std::ofstream out(s.root / "talon" / "weapon.csv", std::ios::binary);
        out << text;
    }
    const wp::WeaponLibrary lib(s.root);
    CHECK(lib.fingerprint() != before);
    CHECK(lib.find("zeta") == std::optional<std::uint16_t>{2});
    CHECK(!lib.find("kestrel").has_value());
}

VIPER_TEST("weapons: WeaponsData is a Saved singleton with id 36 that round-trips") {
    static_assert(wp::WeaponsData::kComponentId == 36);
    static_assert(wp::WeaponsData::kPersistence == sim::Persistence::Saved);
    const wp::WeaponLibrary lib(data_weapons());
    WeaponWorld a(lib);
    // ensure_ is idempotent: still one singleton.
    const sim::Entity again = wp::ensure_weapons_data(a.world->ecs(), lib);
    int n = 0;
    a.world->ecs().each<wp::WeaponsData>([&](sim::Entity e, wp::WeaponsData&) {
        ++n;
        CHECK(e == again);
    });
    CHECK(n == 1);
    CHECK(stored_fingerprint(*a.world) == lib.fingerprint());

    const std::vector<std::uint8_t> bytes = sim::save_snapshot(*a.world);
    WeaponWorld b(lib);
    CHECK(wp::load_snapshot_checked(*b.world, bytes, lib).ok);
    CHECK(stored_fingerprint(*b.world) == lib.fingerprint());
    CHECK(b.world->state_hash() == a.world->state_hash());
}

VIPER_TEST("weapons: a snapshot saved with another library is refused and the world is kept") {
    const wp::WeaponLibrary lib(data_weapons());
    WeaponWorld a(lib);
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(*a.world);

    const Scratch s;
    s.replace("weapon.csv", "nav_gain,4,", "nav_gain,5,");
    const wp::WeaponLibrary other(s.root);
    CHECK(other.fingerprint() != lib.fingerprint());

    WeaponWorld b(other);
    const std::uint64_t hash_before = b.world->state_hash();
    const sim::LoadResult r = wp::load_snapshot_checked(*b.world, bytes, other);
    CHECK(!r.ok);
    CHECK(has(r.error, "different weapon library"));
    CHECK(stored_fingerprint(*b.world) == other.fingerprint());  // restored
    CHECK(b.world->state_hash() == hash_before);

    // A snapshot of a world without WeaponsData is refused too.
    sim::World bare(5);
    sim::register_engine_components(bare.ecs());
    wp::register_components(bare.ecs());
    const std::vector<std::uint8_t> bare_bytes = sim::save_snapshot(bare);
    const sim::LoadResult r2 = wp::load_snapshot_checked(*b.world, bare_bytes, other);
    CHECK(!r2.ok);
    CHECK(has(r2.error, "no weapons data"));
    CHECK(b.world->state_hash() == hash_before);
}

VIPER_TEST("weapons: a corrupt snapshot is refused and the world is put back") {
    const wp::WeaponLibrary lib(data_weapons());
    WeaponWorld a(lib);
    const std::vector<std::uint8_t> clean = sim::save_snapshot(*a.world);

    WeaponWorld b(lib);
    const std::uint64_t hash_before = b.world->state_hash();

    // Shallow corruption: flip a byte of the integrity trailer, so the load
    // refuses before the world is touched at all.
    {
        std::vector<std::uint8_t> bytes = clean;
        bytes.back() ^= 0xff;
        const sim::LoadResult r = wp::load_snapshot_checked(*b.world, bytes, lib);
        CHECK(!r.ok);
        CHECK(has(r.error, "corrupt"));
        CHECK(b.world->state_hash() == hash_before);
    }

    // Deep corruption: flip the low byte of the tick inside the WRLD chunk's
    // payload and recompute the integrity trailer (FNV-1a over everything
    // before it, the same hash save_snapshot appends), so the load passes
    // the format checks and fails only at the final state-hash check, after
    // the world has been fully replaced. This is the path where the restore
    // has real work to do.
    {
        std::vector<std::uint8_t> bytes = clean;
        std::size_t at = 0;  // WRLD is the first chunk; the magic cannot
                             // contain the tag, so the first match is it.
        while (at + 4 <= bytes.size() && std::memcmp(bytes.data() + at, "WRLD", 4) != 0) {
            ++at;
        }
        CHECK(at + 4 + 24 < bytes.size());  // tag found, payload after the 24-byte header
        if (at + 4 + 24 < bytes.size()) {
            bytes[at + 24] ^= 0xff;
        }
        core::StateHasher h;
        for (std::size_t i = 0; i + 8 < bytes.size(); ++i) {
            h.add_byte(bytes[i]);
        }
        const std::uint64_t trailer = h.value();
        for (std::size_t i = 0; i < 8; ++i) {
            bytes[bytes.size() - 8 + i] = static_cast<std::uint8_t>(trailer >> (8 * i));
        }
        const sim::LoadResult r = wp::load_snapshot_checked(*b.world, bytes, lib);
        CHECK(!r.ok);
        CHECK(has(r.error, "state hash after load"));
        CHECK(b.world->state_hash() == hash_before);
        CHECK(stored_fingerprint(*b.world) == lib.fingerprint());
    }
}

VIPER_TEST("weapons: W13 P2 weapons load with their kind, guidance and masks") {
    const wp::WeaponParams eel = wp::load_weapon_params(data_weapons() / "eel");
    CHECK(eel.seeker.kind == wp::SeekerKind::AntiRadiation);
    CHECK(eel.guidance.kind == wp::GuidanceKind::FixedPoint);
    CHECK(eel.guidance.support_interval == 0.0);
    CHECK(eel.guidance.track_noise_range == 0.0);
    CHECK(eel.seeker.radar.multipath_height == 0.0);
    CHECK(eel.seeker.radar.reference_range > 0.0);
    for (const char* name : {"adder", "mamba"}) {
        const wp::WeaponParams w = wp::load_weapon_params(data_weapons() / name);
        CHECK(w.seeker.kind == wp::SeekerKind::RadarSemiActive);
        CHECK(w.guidance.kind == wp::GuidanceKind::MidcourseThenProNav);
        CHECK(w.guidance.support_interval > 0.0);
        CHECK(w.guidance.track_noise_range == 0.0);
    }
}
