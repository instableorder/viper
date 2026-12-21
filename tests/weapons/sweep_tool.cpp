// viper_wpn_sweep (W08 P2, docs/plans/W08-scenarios-and-telemetry.md "Sweep
// tool"): run launch_zone over a grid of shooter altitude, shooter speed, target
// aspect and target speed and print r_min, r_no_escape, r_max, the time of
// flight and the end speed. tools/weapons/plot_sweep.py turns the CSV into
// charts; the script is a convenience and is not part of CI.
//
//   viper_wpn_sweep <codename> [options]
//
// The engine is tests/weapons/sweep_engine.hpp (the geometry, the fly-range rule
// and the determinism contract are documented there and in --help). This file is
// the CLI: it parses the grid flags, loads the weapon by codename from the
// library, walks the grid and prints the table and (with --csv) the CSV.
//
// Exit codes: 0 success, 2 a usage, setup or I/O error (the message names the
// problem). A NaN boundary is printed as NaN — the straddle guard's honest "no
// boundary within the search range" — never as zero.
#include "../weapons/sweep_engine.hpp"

#include <viper/sim/units.hpp>
#include <viper/weapons/definition.hpp>
#include <viper/weapons/flyout.hpp>
#include <viper/weapons/library.hpp>

#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <string_view>
#include <vector>

namespace {

using viper::sweep::GridAxes;
using viper::sweep::GridPoint;
using viper::sweep::PointResult;
namespace wp = viper::weapons;

// The unit kinds a grid value can carry. Lengths and speeds take their bare form
// in SI (m, m/s) with the usual suffixes; an angle is always degrees (the
// scenario format's rule), the "deg" suffix accepted and a no-op.
enum class Kind : std::uint8_t { Length, Speed, Angle };

// Parse a leading number (std::from_chars, locale-independent) and return the
// value plus the trailing suffix. A token with no leading number fails.
bool split_number(std::string_view tok, double& value, std::string_view& suffix) {
    const auto res = std::from_chars(tok.data(), tok.data() + tok.size(), value);
    if (res.ec != std::errc{} || res.ptr == tok.data()) {
        return false;
    }
    suffix = tok.substr(static_cast<std::size_t>(res.ptr - tok.data()));
    return true;
}

// Parse one token into the base unit for `kind`, or fail naming the suffix.
bool parse_value(std::string_view tok, Kind kind, double& out, std::string& err) {
    double v = 0.0;
    std::string_view suffix;
    if (!split_number(tok, v, suffix)) {
        err = "not a number: '" + std::string(tok) + "'";
        return false;
    }
    switch (kind) {
        case Kind::Length:
            if (suffix == "km") {
                out = v * 1000.0;
            } else if (suffix == "ft") {
                out = v * viper::sim::kMetresPerFoot;
            } else if (suffix == "nm") {
                out = v * viper::sim::kMetresPerNauticalMile;
            } else if (suffix == "m" || suffix.empty()) {
                out = v;
            } else {
                err = "unknown length suffix '" + std::string(suffix) + "' in '" +
                      std::string(tok) + "' (use m, km, ft, nm)";
                return false;
            }
            return true;
        case Kind::Speed:
            if (suffix == "kt") {
                out = v * viper::sim::kMetresPerSecondPerKnot;
            } else if (suffix.empty()) {
                out = v;
            } else {
                err = "unknown speed suffix '" + std::string(suffix) + "' in '" + std::string(tok) +
                      "' (bare is m/s, or kt)";
                return false;
            }
            return true;
        case Kind::Angle:
            if (suffix == "deg" || suffix.empty()) {
                out = v;  // degrees either way
            } else {
                err = "angles are degrees; unknown suffix '" + std::string(suffix) + "' in '" +
                      std::string(tok) + "'";
                return false;
            }
            return true;
    }
    return false;  // unreachable: every Kind is handled above
}

// Expand one axis flag's value string into base-unit values. The string is a
// comma-separated list; each element is either a single value or a
// lo:hi:step range (three colon-separated values, step > 0, lo <= hi), expanded
// as lo, lo+step, ... up to and including hi when it lands exactly on it.
bool expand_axis(const std::string& spec, Kind kind, std::vector<double>& out, std::string& err) {
    constexpr int kMaxPerAxis = 100000;  // a runaway step must not hang the tool
    std::size_t start = 0;
    while (true) {
        const std::size_t comma = spec.find(',', start);
        const std::string element =
            spec.substr(start, comma == std::string::npos ? comma : comma - start);
        if (element.find(':') != std::string::npos) {
            double lo = 0.0, hi = 0.0, step = 0.0;
            std::string e1;
            std::size_t p1 = element.find(':');
            std::size_t p2 = element.find(':', p1 + 1);
            if (p2 == std::string::npos || element.find(':', p2 + 1) != std::string::npos) {
                err = "range '" + element + "' is not lo:hi:step";
                return false;
            }
            if (!parse_value(element.substr(0, p1), kind, lo, e1) ||
                !parse_value(element.substr(p1 + 1, p2 - p1 - 1), kind, hi, e1) ||
                !parse_value(element.substr(p2 + 1), kind, step, e1)) {
                err = "bad range '";
                err.append(element).append("': ").append(e1);
                return false;
            }
            if (step <= 0.0) {
                err = "range '" + element + "': step must be positive";
                return false;
            }
            if (lo > hi) {
                err = "range '" + element + "': lo must not exceed hi";
                return false;
            }
            // A length or a speed is a magnitude for this tool: a negative
            // altitude sits below the site's ground plane and a negative speed
            // contradicts the level course the geometry fixes, so a negative
            // endpoint is refused by name. The aspect is an angle — any angle
            // is a course the geometry can build, negative ones included — so
            // it is exempt (--help says so).
            if (kind != Kind::Angle && (lo < 0.0 || hi < 0.0)) {
                err = "range '" + element + "': lo and hi must not be negative";
                return false;
            }
            // Count in double, range-checked before the int cast: (hi - lo) /
            // step can exceed INT_MAX (0:3e9:1) or be NaN (from_chars parses a
            // "nan" endpoint), and narrowing either to int is undefined. The
            // checks below reject every value that is not a proven in-range
            // count — NaN fails every comparison, so it gets its own named
            // error — and the cast only ever sees a finite count in
            // [0, kMaxPerAxis - 1].
            const double count = std::floor((hi - lo) / step + 1e-9);
            if (std::isnan(count)) {
                err = "range '" + element + "': a nan value leaves no value count";
                return false;
            }
            if (count + 1.0 > static_cast<double>(kMaxPerAxis)) {
                err = "range '" + element + "' expands to more than " +
                      std::to_string(kMaxPerAxis) + " values";
                return false;
            }
            const int n = static_cast<int>(count);
            for (int i = 0; i <= n; ++i) {
                out.push_back(lo + static_cast<double>(i) * step);
            }
        } else {
            double v = 0.0;
            if (!parse_value(element, kind, v, err)) {
                return false;
            }
            if (kind != Kind::Angle && v < 0.0) {
                err = "value '" + element + "' must not be negative";
                return false;
            }
            out.push_back(v);
        }
        if (comma == std::string::npos) {
            break;
        }
        start = comma + 1;
    }
    if (out.size() > static_cast<std::size_t>(kMaxPerAxis)) {
        err = "axis expands to more than " + std::to_string(kMaxPerAxis) + " values";
        return false;
    }
    return true;
}

void usage(std::ostream& os) {
    os << R"(viper_wpn_sweep <codename> [options]

Runs launch_zone over a grid of shooter altitude, shooter speed, target aspect
and target speed for one weapon, and prints r_min, r_no_escape, r_max, the time
of flight and the end speed at each grid point. tools/weapons/plot_sweep.py
turns the CSV into charts (reach against aspect, one line per altitude).

Geometry (fixed): the site is 36.6 N, 115.5 W over the flat plane at 0 m, so a
height is a height above ground. The shooter flies due east at the grid's
altitude (AGL) and speed, level. The target sits at the target range along the
due-east line of sight at the shooter's altitude. The target aspect is the angle
between its course and the line of sight from the target to the shooter:
0 deg head-on (flying at the shooter), 90 deg beam (north), 180 deg tail-on
(fleeing). The representative shot is flown against a straight target.

Time of flight and end speed: fly_out is flown at r_max when r_max is finite
(the envelope-edge shot), and at the target range when r_max is NaN (a round
with no finite reach within the search bracket — an unguided definition never
reaches, so it has no finite r_max). Each row's fly_range column names the
range the time and end speed refer to, so a NaN boundary is never hidden. For
an unguided round the target is ignored by fly_out, and the time and end speed
are the fall: the time at the ground crossing and the end-state speed.

A word on r_max, so the reaches column is not misread: launch_zone bisects for
it and returns the midpoint of its final ~24 m bracket, so r_max is a boundary
accurate to only ~±12 m and that midpoint is never itself tested by the reaches
predicate. The reaches and end_reason columns are the sample flown at exactly
that range — an edge that may read true or false. The boundary columns come
straight from launch_zone and are unaffected.

Grid values: a comma-separated list, or a lo:hi:step range (step > 0). A
length takes m (bare), km, ft or nm; a speed takes m/s (bare) or kt; an angle is
always degrees (the deg suffix is accepted). Altitudes and speeds are
magnitudes: a negative altitude or speed is refused by name (a negative altitude
would sit below the site's ground plane, a negative speed contradicts the level
course), and --target-range must be positive. The aspect is an angle, so any
value is accepted — negative or past-180 values are simply other courses the
geometry builds. Each axis flag may be repeated; values accumulate. A flag given
nowhere uses its default.

Options:
  --shooter-alt <vals>     shooter altitude AGL, m.       default 3000, 6000, 9000
  --shooter-speed <vals>   shooter speed, m/s or kt.      default 300
  --target-aspect <vals>   target aspect, deg.            default 0, 45, 90, 135, 180
  --target-speed <vals>    target speed, m/s or kt.       default 250
  --target-range <v>       target range along the LOS, m. default 20000
  --csv <out.csv>          write one row per grid point
  --help                   this help

CSV columns: shooter_alt_m, shooter_speed_ms, aspect_deg, target_speed_ms,
target_range_m, r_min_m, r_no_escape_m, r_max_m, fly_range_m, time_s,
end_speed_ms, reaches, end_reason. A NaN boundary is written as nan.

Exit codes: 0 success, 2 a usage, setup or I/O error.
)";
}

// Format one numeric cell, NaN as "nan" (honest), the rest with `prec` decimals.
std::string cell(double v, int prec) {
    if (std::isnan(v)) {
        return "nan";
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
    return buf;
}

// The table's column layout: header, width, cell precision, and which field the
// cell reads. kind 0 is a numeric field (the member pointer); kind 1 is the
// reaches flag; kind 2 is the end reason.
struct Col {
    const char* header;
    int width;
    int prec;
    int kind;
    double PointResult::*field;
};

constexpr Col kCols[] = {
    {"shooter_alt_m", 14, 1, 0, &PointResult::shooter_alt},
    {"shooter_speed_ms", 17, 1, 0, &PointResult::shooter_speed},
    {"aspect_deg", 11, 1, 0, &PointResult::aspect},
    {"target_speed_ms", 16, 1, 0, &PointResult::target_speed},
    {"r_min_m", 12, 1, 0, &PointResult::r_min},
    {"r_no_escape_m", 14, 1, 0, &PointResult::r_no_escape},
    {"r_max_m", 12, 1, 0, &PointResult::r_max},
    {"fly_range_m", 12, 1, 0, &PointResult::fly_range},
    {"time_s", 10, 3, 0, &PointResult::time},
    {"end_speed_ms", 13, 2, 0, &PointResult::speed},
    {"reaches", 9, 0, 1, nullptr},
    {"end_reason", 11, 0, 2, nullptr},
};

std::string row_cell(const PointResult& r, const Col& c) {
    if (c.kind == 1) {
        return r.reaches ? "true" : "false";
    }
    if (c.kind == 2) {
        return std::to_string(r.end);
    }
    return cell(r.*(c.field), c.prec);
}

}  // namespace

int main(int argc, char** argv) {
    std::string codename;
    bool have_codename = false;
    std::string csv_path;
    double target_range = 20000.0;
    std::vector<double> alts, shooter_speeds, aspects, target_speeds;
    bool alt_given = false, ss_given = false, asp_given = false, ts_given = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next_value = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "viper_wpn_sweep: " << flag << " needs a value\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--help" || arg == "-h") {
            usage(std::cout);
            return 0;
        } else if (arg == "--shooter-alt") {
            std::string err;
            std::vector<double> vals;
            if (!expand_axis(next_value("--shooter-alt"), Kind::Length, vals, err)) {
                std::cerr << "viper_wpn_sweep: --shooter-alt: " << err << "\n";
                return 2;
            }
            alts.insert(alts.end(), vals.begin(), vals.end());
            alt_given = true;
        } else if (arg == "--shooter-speed") {
            std::string err;
            std::vector<double> vals;
            if (!expand_axis(next_value("--shooter-speed"), Kind::Speed, vals, err)) {
                std::cerr << "viper_wpn_sweep: --shooter-speed: " << err << "\n";
                return 2;
            }
            shooter_speeds.insert(shooter_speeds.end(), vals.begin(), vals.end());
            ss_given = true;
        } else if (arg == "--target-aspect") {
            std::string err;
            std::vector<double> vals;
            if (!expand_axis(next_value("--target-aspect"), Kind::Angle, vals, err)) {
                std::cerr << "viper_wpn_sweep: --target-aspect: " << err << "\n";
                return 2;
            }
            aspects.insert(aspects.end(), vals.begin(), vals.end());
            asp_given = true;
        } else if (arg == "--target-speed") {
            std::string err;
            std::vector<double> vals;
            if (!expand_axis(next_value("--target-speed"), Kind::Speed, vals, err)) {
                std::cerr << "viper_wpn_sweep: --target-speed: " << err << "\n";
                return 2;
            }
            target_speeds.insert(target_speeds.end(), vals.begin(), vals.end());
            ts_given = true;
        } else if (arg == "--target-range") {
            std::string err;
            double v = 0.0;
            if (!parse_value(next_value("--target-range"), Kind::Length, v, err)) {
                std::cerr << "viper_wpn_sweep: --target-range: " << err << "\n";
                return 2;
            }
            if (v <= 0.0) {
                std::cerr << "viper_wpn_sweep: --target-range must be positive\n";
                return 2;
            }
            target_range = v;
        } else if (arg == "--csv") {
            csv_path = next_value("--csv");
        } else if (!arg.empty() && arg.front() == '-') {
            std::cerr << "viper_wpn_sweep: unknown option '" << arg << "' (see --help)\n";
            return 2;
        } else if (have_codename) {
            std::cerr << "viper_wpn_sweep: unexpected extra argument '" << arg << "'\n";
            return 2;
        } else {
            codename = arg;
            have_codename = true;
        }
    }

    if (!have_codename) {
        std::cerr << "viper_wpn_sweep: no codename given (see --help)\n";
        return 2;
    }
    if (!alt_given) {
        alts = {3000.0, 6000.0, 9000.0};
    }
    if (!ss_given) {
        shooter_speeds = {300.0};
    }
    if (!asp_given) {
        aspects = {0.0, 45.0, 90.0, 135.0, 180.0};
    }
    if (!ts_given) {
        target_speeds = {250.0};
    }

    // The library and the weapon.
    wp::WeaponLibrary library(std::filesystem::path{VIPER_DATA_DIR} / "weapons");
    const auto type = library.find(codename);
    if (!type.has_value()) {
        std::cerr << "viper_wpn_sweep: unknown weapon codename '" << codename << "'\n";
        return 2;
    }
    const wp::WeaponDefinition& def = library[type.value()];

    const std::size_t n_points =
        alts.size() * shooter_speeds.size() * aspects.size() * target_speeds.size();
    constexpr std::size_t kMaxPoints = 100000;
    if (n_points > kMaxPoints) {
        std::cerr << "viper_wpn_sweep: grid of " << n_points << " points exceeds the cap of "
                  << kMaxPoints << "; narrow the ranges\n";
        return 2;
    }

    const GridAxes axes{alts, shooter_speeds, aspects, target_speeds};
    viper::world::Environment env;  // the flat plane at 0 m
    const std::vector<PointResult> rows = viper::sweep::run_grid(def, env, axes, target_range);

    // The table on stdout.
    std::cout << "codename: " << codename << "\n";
    std::cout
        << "site 36.6N 115.5W, flat ground 0 m, shooter due east, target at range along the LOS\n";
    std::cout << "grid: " << alts.size() << " alt x " << shooter_speeds.size()
              << " shooter speed x " << aspects.size() << " aspect x " << target_speeds.size()
              << " target speed = " << rows.size() << " points\n";
    std::cout << "target range " << cell(target_range, 1)
              << " m; fly at r_max, or the target range "
                 "when r_max is NaN\n";
    if (def.guidance.kind == wp::GuidanceKind::None) {
        std::cout
            << "note: " << codename
            << " is unguided (GuidanceKind::None): the reach boundaries "
               "are NaN (no finite reach within the search range); time and end speed are the "
               "fall (the ground-crossing time and the end-state speed)\n";
    }
    std::cout << "\n";
    std::cout << std::left;
    for (const Col& c : kCols) {
        std::cout << std::setw(c.width) << c.header;
    }
    std::cout << "\n";
    for (const PointResult& r : rows) {
        for (const Col& c : kCols) {
            std::cout << std::setw(c.width) << row_cell(r, c);
        }
        std::cout << "\n";
    }

    // The CSV.
    if (!csv_path.empty()) {
        std::ofstream out(csv_path);
        if (!out) {
            std::cerr << "viper_wpn_sweep: cannot open '" << csv_path << "' for writing\n";
            return 2;
        }
        out << "shooter_alt_m,shooter_speed_ms,aspect_deg,target_speed_ms,target_range_m,r_min_m,"
               "r_no_escape_m,r_max_m,fly_range_m,time_s,end_speed_ms,reaches,end_reason\n";
        for (const PointResult& r : rows) {
            out << cell(r.shooter_alt, 1) << ',' << cell(r.shooter_speed, 1) << ','
                << cell(r.aspect, 1) << ',' << cell(r.target_speed, 1) << ','
                << cell(r.target_range, 1) << ',' << cell(r.r_min, 1) << ','
                << cell(r.r_no_escape, 1) << ',' << cell(r.r_max, 1) << ',' << cell(r.fly_range, 1)
                << ',' << cell(r.time, 3) << ',' << cell(r.speed, 2) << ','
                << (r.reaches ? "true" : "false") << ',' << static_cast<unsigned>(r.end) << '\n';
        }
        out.close();
        if (!out) {
            std::cerr << "viper_wpn_sweep: error writing '" << csv_path << "'\n";
            return 2;
        }
        std::cout << "\nwrote " << csv_path << " (" << rows.size() << " rows)\n";
    }
    return 0;
}