// Weapon definition loader (W04 P1): the shipped directories load with the
// numbers in their files, and every defect is an error naming file and key.
#include "test_harness.hpp"

#include <viper/weapons/params.hpp>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

using namespace viper;
namespace fs = std::filesystem;
namespace wp = viper::weapons;

namespace {

fs::path data_weapons() {
    return fs::path(VIPER_DATA_DIR) / "weapons";
}

// A scratch copy of kestrel and test_round under a fresh temp directory.
struct Scratch {
    fs::path root;
    Scratch() {
        static int n = 0;
        root = fs::temp_directory_path() / ("viper_weapons_test_" + std::to_string(n++));
        fs::remove_all(root);
        fs::create_directories(root);
        fs::copy(data_weapons() / "kestrel", root / "kestrel", fs::copy_options::recursive);
        fs::copy(data_weapons() / "test_round", root / "test_round", fs::copy_options::recursive);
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
    CHECK(w.limits.min_speed == 150.0);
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
