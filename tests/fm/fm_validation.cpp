// Flight-model validation against public anchors (roadmap step 1).
//
// tests/fm/validation/anchors.csv lists numbers from public documents, each
// with its source. This program measures the same quantity in the model and
// prints one line per anchor. Three classes:
//
//   gate       the model must be within the tolerance, or the run fails;
//   known_gap  the model is known to miss; the run fails only if the error
//              grows beyond gap_limit, or if the model now meets the
//              tolerance (then the row should become a gate);
//   info       reported only: the source leaves a condition open.
//
// No value in the model is tuned to make a row pass: a miss stays a known
// gap until a sourced effect explains it.
//
//   viper_fm_validation <anchors.csv> [--report <file.md>]
#include "pilot.hpp"

#include <cstdio>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace viper;
using namespace viper::fmtest;

namespace {

constexpr double kLb = 0.45359237;  // kg per pound
constexpr double kLbf = 4.4482216152605;
constexpr double kFt = 0.3048;

struct Flight {
    fm::F16 jet{data_fm()};
    fm::Atmosphere atm{};
    fm::FlatTerrain ground{kNellisElevation};
    fm::Controls c{};
    fm::FlightData fd{};

    void sync() { fd = jet.flight_data(atm); }
    void step() {
        jet.step(c, ground, atm);
        fd = jet.flight_data(atm);
    }
    bool place(double alt, double tas, double fuel, double gamma = 0.0) {
        const bool ok = jet.place_in_air(kNellisLat, kNellisLon, alt, 0.0, tas, atm, fuel, gamma);
        sync();
        return ok;
    }
};

// Fuel fraction that gives a gross mass (kg) in the clean model.
double fuel_for_mass(double mass) {
    Flight f;
    f.place(3000.0, 200.0, 0.0);
    const double empty = f.fd.mass;
    return std::clamp((mass - empty) / f.jet.max_fuel(), 0.0, 1.0);
}

double empty_mass() {
    Flight f;
    f.place(3000.0, 200.0, 0.0);
    return f.fd.mass;
}

// Airspeed that trims at a given alpha (bisection on TAS).
double tas_for_alpha(Flight& f, double alt, double alpha, double fuel, double gamma = 0.0) {
    double lo = 50.0, hi = 350.0;
    for (int i = 0; i < 40; ++i) {
        const double mid = 0.5 * (lo + hi);
        const double a = f.place(alt, mid, fuel, gamma) ? f.fd.alpha_deg : 99.0;
        (a > alpha ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

// Two 370 gallon wing tanks on stations 4 and 6, both full.
void load_two_tanks(Flight& f) {
    using fm::Store;
    f.jet.set_loadout({Store::kNone, Store::kNone, Store::kNone, Store::kTank370, Store::kNone,
                       Store::kTank370, Store::kNone, Store::kNone, Store::kNone});
}

// Angle of attack in trimmed level flight, clean or with two full tanks.
double level_alpha(double mach, double alt, double fuel, bool tanks = false) {
    Flight f;
    if (tanks) {
        load_two_tanks(f);
    }
    if (!f.place(alt, mach * fm::isa(alt, 0.0).sound_speed, fuel)) {
        return std::nan("");
    }
    return f.fd.alpha_deg;
}

// Stick force (lb) for a pitch command in g units, gear handle down
// (Dykhoff 1989 table IV gradient).
double slow_force_for(double g) {
    const double a = std::abs(g);
    const double lb = a < 0.4427 ? 1.75 + 9.6 * a : 6.0 + (a - 0.4427) * (g > 0 ? 2.2 : 2.8);
    return g >= 0.0 ? lb : -lb;
}

// Gear down, the stick holding the angle of attack at a fixed throttle. The
// path is left alone and swings slowly, so the speed is reduced to 1 g: at
// a fixed angle of attack lift goes with speed squared, so the 1 g speed is
// the speed divided by the root of the load factor. Mean calibrated
// airspeed (kt) of the last 60 s, scaled to the target mass (fuel burns
// during the run).
double gear_down_kcas(double mass, double alpha) {
    const double fuel = fuel_for_mass(mass);
    Flight f;
    const double tas = tas_for_alpha(f, 1500.0, alpha, fuel);
    if (!f.place(1500.0, tas, fuel)) {
        return std::nan("");
    }
    f.c.gear_down = true;
    f.c.throttle = f.jet.trim_throttle() + 0.1;
    double held = 0.0, sum = 0.0, alpha_sum = 0.0;
    const int n = 400 * 150, n_mean = 400 * 60;
    for (int i = 0; i < n; ++i) {
        const double err = alpha - f.fd.alpha_deg;
        held = std::clamp(held + 0.3 * err * fm::F16::kStep, -2.0, 8.0);
        const double lb = std::clamp(slow_force_for(held + 0.6 * err), -17.0, 25.0);
        f.c.pitch = lb >= 0.0 ? lb / 25.0 : lb / 17.0;
        f.step();
        if (i >= n - n_mean) {
            sum += f.fd.cas / kKt * std::sqrt(mass / f.fd.mass / std::max(f.fd.nz, 0.2));
            alpha_sum += f.fd.alpha_deg;
        }
    }
    if (std::abs(alpha_sum / n_mean - alpha) > 0.3) {
        return std::nan("");
    }
    return sum / n_mean;
}

// Highest Mach with a level trim at full afterburner, half internal fuel,
// clean or with two full tanks.
double max_mach(double alt, bool tanks = false) {
    Flight f;
    if (tanks) {
        load_two_tanks(f);
    }
    const double a = fm::isa(alt, 0.0).sound_speed;
    double best = 0.0;
    for (int i = 60; i <= 300; ++i) {
        const double m = 0.01 * i;
        if (f.place(alt, m * a, 0.5)) {
            best = m;
        }
    }
    return best;
}

// Highest altitude (m) with a level trim at any Mach, clean, half fuel.
double ceiling() {
    Flight f;
    auto flies = [&](double alt) {
        const double a = fm::isa(alt, 0.0).sound_speed;
        for (int i = 12; i <= 52; ++i) {
            if (f.place(alt, 0.05 * i * a, 0.5)) {
                return true;
            }
        }
        return false;
    };
    double lo = 9000.0, hi = 30000.0;
    for (int i = 0; i < 30; ++i) {
        const double mid = 0.5 * (lo + hi);
        (flies(mid) ? lo : hi) = mid;
    }
    return lo;
}

// Installed static thrust at sea level (N).
double static_thrust(double throttle) {
    fm::F16Engine e(data_fm());
    e.reset(throttle);
    return e.thrust(0.0, 0.0);
}

// Peak roll rate with full lateral stick from 1 g flight.
double roll_rate(double alt, double kt) {
    Flight f;
    if (!f.place(alt, kt * kKt, 0.5)) {
        return std::nan("");
    }
    f.c.gear_down = false;
    f.c.throttle = f.jet.trim_throttle();
    f.c.roll = 1.0;
    double pmax = 0.0;
    for (int i = 0; i < 400 * 3; ++i) {
        f.step();
        pmax = std::max(pmax, f.fd.rates_dps.x);
    }
    return pmax;
}

// True airspeed for a calibrated airspeed (kt) at an altitude (bisection).
double tas_for_kcas(Flight& f, double alt, double kcas, double fuel) {
    double lo = 30.0, hi = 400.0;
    for (int i = 0; i < 40; ++i) {
        const double mid = 0.5 * (lo + hi);
        const bool high = !f.place(alt, mid, fuel) || f.fd.cas / kKt > kcas;
        (high ? hi : lo) = mid;
    }
    return 0.5 * (lo + hi);
}

// Seconds from a full lateral stick step to a bank angle change (deg), from
// trimmed 1 g flight, no pedal. Gear down: the handle is put down 20 s before
// the roll so the flaps and the slow-flight gains are in.
double roll_time(double alt, double kcas, double fuel, double bank_deg, bool gear_down) {
    Flight f;
    if (!f.place(alt, tas_for_kcas(f, alt, kcas, fuel), fuel)) {
        return std::nan("");
    }
    f.c.gear_down = gear_down;
    f.c.throttle = f.jet.trim_throttle();
    if (gear_down) {
        for (int i = 0; i < 400 * 20; ++i) {
            f.step();
        }
    }
    f.c.roll = 1.0;
    double turned = 0.0;
    for (int i = 1; i <= 400 * 30; ++i) {
        const double before = f.fd.roll;
        f.step();
        turned += wrap_pi(f.fd.roll - before) * kDeg;
        if (std::abs(turned) >= bank_deg) {
            return i * fm::F16::kStep;
        }
    }
    return std::nan("");
}

// Highest load factor held in a level full-aft-stick turn at full afterburner.
double max_g() {
    Flight f;
    if (!f.place(1500.0, 285.0, 0.5)) {
        return std::nan("");
    }
    f.c.gear_down = false;
    f.c.throttle = 1.0;
    double nz_max = 0.0;
    for (int i = 0; i < 400 * 25; ++i) {
        const double t = f.jet.time();
        const double bank =
            std::acos(std::min(1.0, 1.0 / std::max(f.fd.nz, 1.0))) +
            std::clamp(0.002 * (f.fd.altitude - 1500.0) + 0.01 * f.fd.vertical_speed, -0.3, 0.3);
        f.c.roll = roll_to(f.fd, std::clamp(bank, 0.0, 1.5));
        f.c.pitch = t > 1.0 ? 1.0 : 0.0;
        f.step();
        if (t > 10.0) {
            nz_max = std::max(nz_max, f.fd.nz);
        }
    }
    return nz_max;
}

// Highest angle of attack in a 1 g deceleration to the aft stop at idle.
double max_alpha() {
    Flight f;
    if (!f.place(9144.0, 160.0, 0.5)) {
        return std::nan("");
    }
    f.c.gear_down = false;
    f.c.throttle = 0.0;
    double amax = -99.0;
    for (int i = 0; i < 400 * 90; ++i) {
        const double ramp = std::clamp((f.jet.time() - 40.0) / 20.0, 0.0, 1.0);
        f.c.pitch = std::max(pitch_for_altitude(f.fd, 9144.0), ramp);
        f.step();
        amax = std::max(amax, f.fd.alpha_deg);
    }
    return amax;
}

// Aft stick force (lb) to hold an angle of attack with the gear down
// (Dykhoff 1989 stick gradient; full stick is 25 lb aft, 17 lb forward).
double gear_down_stick_force(double alpha) {
    auto held_force = [&](double target) {
        Flight f;
        const double tas = tas_for_alpha(f, 2700.0, target, 0.3);
        if (!f.place(2700.0, tas, 0.3)) {
            return std::nan("");
        }
        f.c.gear_down = true;
        f.c.throttle = f.jet.trim_throttle() + 0.1;
        double held = 0.0, sum = 0.0;
        const int n = 400 * 150, n_mean = 400 * 60;
        for (int i = 0; i < n; ++i) {
            const double err = target - f.fd.alpha_deg;
            held = std::clamp(held + 0.3 * err * fm::F16::kStep, -2.0, 8.0);
            const double lb = std::clamp(slow_force_for(held + 0.6 * err), -17.0, 25.0);
            f.c.pitch = lb >= 0.0 ? lb / 25.0 : lb / 17.0;
            f.step();
            if (i >= n - n_mean) {
                sum += lb;
            }
        }
        return sum / n_mean;
    };
    return held_force(alpha);
}

using Measure = std::function<double()>;

std::map<std::string, Measure> measures() {
    return {
        {"approach_kcas_dayton", [] { return gear_down_kcas(22288.0 * kLb, 11.0); }},
        {"touchdown_kcas_dayton", [] { return gear_down_kcas(22288.0 * kLb, 13.0); }},
        {"touchdown_kcas_kunsan", [] { return gear_down_kcas(25000.0 * kLb, 13.0); }},
        {"level_alpha_m060_2300ft", [] { return level_alpha(0.60, 2300.0 * kFt, 1.0); }},
        {"level_alpha_m080_2300ft", [] { return level_alpha(0.80, 2300.0 * kFt, 1.0); }},
        {"level_alpha_m090_2300ft", [] { return level_alpha(0.90, 2300.0 * kFt, 1.0); }},
        {"level_alpha_m120_2300ft", [] { return level_alpha(1.20, 2300.0 * kFt, 1.0); }},
        {"level_alpha_m060_2300ft_tanks",
         [] { return level_alpha(0.60, 2300.0 * kFt, 1.0, true); }},
        {"level_alpha_m080_2300ft_tanks",
         [] { return level_alpha(0.80, 2300.0 * kFt, 1.0, true); }},
        {"level_alpha_m090_2300ft_tanks",
         [] { return level_alpha(0.90, 2300.0 * kFt, 1.0, true); }},
        {"max_mach_altitude",
         [] {
             double best = 0.0;
             for (double alt : {10000.0, 11000.0, 12000.0, 13000.0}) {
                 best = std::max(best, max_mach(alt));
             }
             return best;
         }},
        {"ceiling_ft", [] { return ceiling() / kFt; }},
        {"static_thrust_max_lbf", [] { return static_thrust(1.0) / kLbf; }},
        {"static_thrust_mil_lbf",
         [] { return static_thrust(fm::F16Engine::kMilitaryThrottle) / kLbf; }},
        {"empty_weight_lb", [] { return empty_mass() / kLb; }},
        {"internal_fuel_lb",
         [] {
             Flight f;
             return f.jet.max_fuel() / kLb;
         }},
        {"fuel_two_tanks_lb",
         [] {
             using fm::Store;
             Flight f;
             f.jet.set_loadout({Store::kNone, Store::kNone, Store::kNone, Store::kTank370,
                                Store::kNone, Store::kTank370, Store::kNone, Store::kNone,
                                Store::kNone});
             return (f.jet.max_fuel() + f.jet.stores().fuel_total()) / kLb;
         }},
        {"roll_rate_full_stick", [] { return roll_rate(3000.0, 400.0); }},
        {"roll_360_510kias_15kft",
         [] { return roll_time(15000.0 * kFt, 510.0, 0.5, 360.0, false); }},
        {"roll_360_400kias_15kft",
         [] { return roll_time(15000.0 * kFt, 400.0, 0.5, 360.0, false); }},
        {"roll_360_255kias_41kft",
         [] { return roll_time(41000.0 * kFt, 255.0, 0.5, 360.0, false); }},
        {"roll_360_250kias_15kft",
         [] { return roll_time(15000.0 * kFt, 250.0, 0.5, 360.0, false); }},
        {"roll_360_140kias_15kft",
         [] { return roll_time(15000.0 * kFt, 140.0, 0.5, 360.0, false); }},
        {"roll_360_125kias_15kft",
         [] { return roll_time(15000.0 * kFt, 125.0, 0.5, 360.0, false); }},
        {"roll_30_gear_down_140kias",
         [] { return roll_time(9000.0 * kFt, 140.0, 0.1, 30.0, true); }},
        {"g_limit", [] { return max_g(); }},
        {"alpha_limit_1g", [] { return max_alpha(); }},
        {"stick_force_18deg_gear_down", [] { return gear_down_stick_force(18.0); }},
    };
}

// One CSV line into fields; double quotes group a field with commas.
std::vector<std::string> split_csv(const std::string& line) {
    std::vector<std::string> out(1);
    bool quoted = false;
    for (std::size_t i = 0; i < line.size(); ++i) {
        const char ch = line[i];
        if (ch == '"') {
            if (quoted && i + 1 < line.size() && line[i + 1] == '"') {
                out.back() += '"';
                ++i;
            } else {
                quoted = !quoted;
            }
        } else if (ch == ',' && !quoted) {
            out.emplace_back();
        } else if (ch != '\r') {
            out.back() += ch;
        }
    }
    return out;
}

struct Anchor {
    std::string id, unit, compare, cls, condition, source, url, note;
    double reference = 0.0, tolerance = 0.0, gap_limit = 0.0;
};

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: viper_fm_validation <anchors.csv> [--report <file.md>]\n");
        return 2;
    }
    std::string report_path;
    for (int i = 2; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--report") {
            report_path = argv[i + 1];
        }
    }
    std::ifstream in(argv[1]);
    if (!in) {
        std::fprintf(stderr, "cannot read %s\n", argv[1]);
        return 2;
    }
    std::vector<Anchor> anchors;
    std::vector<std::string> header;
    for (std::string line; std::getline(in, line);) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        const auto f = split_csv(line);
        if (header.empty()) {
            header = f;
            continue;
        }
        auto col = [&](const char* name) -> std::string {
            for (std::size_t k = 0; k < header.size() && k < f.size(); ++k) {
                if (header[k] == name) {
                    return f[k];
                }
            }
            return {};
        };
        auto num = [&](const char* name) {
            const std::string s = col(name);
            return s.empty() ? 0.0 : std::stod(s);
        };
        Anchor a;
        a.id = col("id");
        a.unit = col("unit");
        a.compare = col("compare");
        a.cls = col("class");
        a.condition = col("condition");
        a.source = col("source");
        a.url = col("url");
        a.note = col("note");
        a.reference = num("reference");
        a.tolerance = num("tolerance");
        a.gap_limit = num("gap_limit");
        anchors.push_back(a);
    }

    const auto table = measures();
    int failures = 0;
    std::ostringstream md;
    md << "| Anchor | Reference | Model | Error | Class | Result | Source |\n"
       << "|---|---|---|---|---|---|---|\n";
    std::vector<std::string> seen;
    for (const Anchor& a : anchors) {
        seen.push_back(a.id);
        const auto it = table.find(a.id);
        if (it == table.end()) {
            std::printf("FAIL  %-30s no measurement for this anchor\n", a.id.c_str());
            ++failures;
            continue;
        }
        if (a.source.empty() || a.url.empty()) {
            std::printf("FAIL  %-30s anchor without a source and URL\n", a.id.c_str());
            ++failures;
            continue;
        }
        const double model = it->second();
        const double err = model - a.reference;
        // 'min': the reference is a lower bound ("above 50,000 ft").
        const double miss = a.compare == "min" ? std::max(0.0, -err) : std::abs(err);
        const bool within = std::isfinite(model) && miss <= a.tolerance;
        std::string result;
        bool fail = false;
        if (!std::isfinite(model)) {
            result = "no result";
            fail = a.cls != "info";
        } else if (a.cls == "gate") {
            result = within ? "ok" : "outside tolerance";
            fail = !within;
        } else if (a.cls == "known_gap") {
            if (within) {
                result = "now within tolerance: make it a gate";
                fail = true;
            } else if (miss > a.gap_limit) {
                result = "gap grew past its limit";
                fail = true;
            } else {
                result = "known gap";
            }
        } else if (a.cls == "info") {
            result = "info";
        } else {
            result = "unknown class";
            fail = true;
        }
        failures += fail ? 1 : 0;
        std::printf("%s  %-30s ref %10.2f  model %10.2f  err %+9.2f %-6s %-9s %s\n",
                    fail ? "FAIL" : "ok  ", a.id.c_str(), a.reference, model, err, a.unit.c_str(),
                    a.cls.c_str(), result.c_str());
        char row[2048];
        std::snprintf(row, sizeof row,
                      "| %s: %s | %s%.6g %s | %.2f | %+.2f | %s | %s | [%s](%s) |\n", a.id.c_str(),
                      a.condition.c_str(), a.compare == "min" ? "at least " : "", a.reference,
                      a.unit.c_str(), model, err, a.cls.c_str(), result.c_str(), a.source.c_str(),
                      a.url.c_str());
        md << row;
    }
    for (const auto& [id, fn] : table) {
        if (std::find(seen.begin(), seen.end(), id) == seen.end()) {
            std::printf("FAIL  %-30s measurement without an anchor row\n", id.c_str());
            ++failures;
        }
    }
    if (!report_path.empty()) {
        std::ofstream(report_path) << md.str();
    }
    std::printf("%zu anchors, %d failure(s)\n", anchors.size(), failures);
    return failures == 0 ? 0 : 1;
}
