// Aerodynamic model against public wind tunnel curves (report only).
//
// tests/fm/validation/tunnel.csv lists curves digitized from NASA reports
// (data/fm/cr3053, data/fm/tp3355) with the tunnel condition of each. This
// program sets the aerodynamic model to the same Mach number, flap setting
// and moment reference, and prints both side by side: the zero-lift angle
// and lift-curve slope, the pitching-moment slope (which gives the
// aerodynamic centre) and the drag at the tunnel's lift coefficients.
//
// It never fails on a difference. The numbers show where the model's Mach
// trends stand against sourced data; a tunnel model is not the aircraft
// (rigid, no engine flow, low Reynolds number), so the drag columns in
// particular are a comparison, not a target.
//
//   viper_fm_tunnel_report <tunnel.csv> [--report <file.md>]
#include <viper/fm/f16_aero.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace viper;

namespace {

constexpr double kRad = 0.017453292519943295;

struct Curve {
    std::string name, file, kind;
    double mach = 0.0, lef = 0.0, tef = 0.0, xcg = 0.35;
    std::vector<double> x, v;
};

struct Wind {
    double cl = 0.0, cd = 0.0, cm = 0.0;
};

std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> out;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) {
        out.push_back(cell);
    }
    return out;
}

bool read_points(const std::string& path, Curve& c) {
    std::ifstream in(path);
    std::string line;
    bool header = true;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        if (header) {
            header = false;
            continue;
        }
        const auto cells = split(line);
        if (cells.size() < 2) {
            return false;
        }
        c.x.push_back(std::stod(cells[0]));
        c.v.push_back(std::stod(cells[1]));
    }
    return !c.x.empty();
}

Wind model(const fm::F16Aero& aero, const Curve& c, double alpha_deg) {
    fm::AeroInput in;
    in.alpha_deg = alpha_deg;
    in.mach = c.mach;
    in.airspeed = c.mach * 340.0;
    in.dlef_deg = c.lef;
    in.dtef_deg = c.tef;
    in.xcg = c.xcg;
    const fm::AeroCoefficients k = aero.evaluate(in);
    const double a = alpha_deg * kRad;
    return {-k.cz * std::cos(a) + k.cx * std::sin(a), -k.cx * std::cos(a) - k.cz * std::sin(a),
            k.cm};
}

// Model angle of attack for a lift coefficient (lift rises with alpha in the
// range the comparison uses).
double alpha_for_cl(const fm::F16Aero& aero, const Curve& c, double cl) {
    double lo = -8.0, hi = 14.0;
    for (int i = 0; i < 50; ++i) {
        const double mid = 0.5 * (lo + hi);
        (model(aero, c, mid).cl < cl ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

struct Line {
    double slope = 0.0, at_zero = 0.0;
    int n = 0;
};

Line fit(const std::vector<double>& x, const std::vector<double>& y) {
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    const auto n = static_cast<double>(x.size());
    for (std::size_t i = 0; i < x.size(); ++i) {
        sx += x[i];
        sy += y[i];
        sxx += x[i] * x[i];
        sxy += x[i] * y[i];
    }
    Line l;
    l.n = static_cast<int>(x.size());
    if (l.n < 2) {
        return l;
    }
    l.slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
    l.at_zero = (sy - l.slope * sx) / n;
    return l;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: viper_fm_tunnel_report <tunnel.csv> [--report <file.md>]\n");
        return 2;
    }
    std::string report_path;
    for (int i = 2; i + 1 < argc; ++i) {
        if (std::string(argv[i]) == "--report") {
            report_path = argv[i + 1];
        }
    }

    const std::string data = std::string(VIPER_DATA_DIR) + "/fm";
    const fm::F16Aero aero{data};

    std::vector<Curve> curves;
    {
        std::ifstream in(argv[1]);
        std::string line;
        bool header = true;
        while (std::getline(in, line)) {
            if (line.empty() || line[0] == '#') {
                continue;
            }
            if (header) {
                header = false;
                continue;
            }
            const auto cells = split(line);
            if (cells.size() < 7) {
                std::fprintf(stderr, "bad row: %s\n", line.c_str());
                return 2;
            }
            Curve c;
            c.name = cells[0];
            c.file = cells[1];
            c.kind = cells[2];
            c.mach = std::stod(cells[3]);
            c.lef = std::stod(cells[4]);
            c.tef = std::stod(cells[5]);
            c.xcg = std::stod(cells[6]);
            if (!read_points(data + "/" + c.file, c)) {
                std::fprintf(stderr, "cannot read %s\n", c.file.c_str());
                return 2;
            }
            curves.push_back(std::move(c));
        }
    }

    std::ostringstream md;
    md << "# Aerodynamic model against wind tunnel curves\n\n"
       << "Report only. Tunnel values are marker readings from the NASA figures named in each "
          "data file.\n";
    char buf[256];
    for (const Curve& c : curves) {
        md << "\n## " << c.name << ", " << c.kind << " (" << c.file << ")\n\n";
        if (c.kind == "lift") {
            // Slope and zero-lift angle from the points within 4.5 deg.
            std::vector<double> a, t, m;
            for (std::size_t i = 0; i < c.x.size(); ++i) {
                if (std::fabs(c.x[i]) > 4.5) {
                    continue;
                }
                a.push_back(c.x[i]);
                t.push_back(c.v[i]);
                m.push_back(model(aero, c, c.x[i]).cl);
            }
            const Line lt = fit(a, t), lm = fit(a, m);
            std::snprintf(buf, sizeof buf,
                          "Lift per degree: tunnel %.4f, model %.4f. Zero-lift angle: tunnel "
                          "%+.2f deg, model %+.2f deg (%d points within 4.5 deg).\n\n",
                          lt.slope, lm.slope, -lt.at_zero / lt.slope, -lm.at_zero / lm.slope, lt.n);
            md << buf << "| alpha deg | CL tunnel | CL model | difference |\n|---|---|---|---|\n";
            for (std::size_t i = 0; i < c.x.size(); ++i) {
                const double cl = model(aero, c, c.x[i]).cl;
                std::snprintf(buf, sizeof buf, "| %.2f | %.3f | %.3f | %+.3f |\n", c.x[i], c.v[i],
                              cl, cl - c.v[i]);
                md << buf;
            }
        } else {
            const bool cm = c.kind == "cm";
            std::vector<double> x, t, m;
            for (std::size_t i = 0; i < c.x.size(); ++i) {
                if (c.x[i] < -0.45 || c.x[i] > 0.9) {
                    continue;  // attached flow, model range
                }
                const Wind w = model(aero, c, alpha_for_cl(aero, c, c.x[i]));
                x.push_back(c.x[i]);
                t.push_back(c.v[i]);
                m.push_back(cm ? w.cm : w.cd);
            }
            if (cm) {
                std::vector<double> xs, ts, ms;
                for (std::size_t i = 0; i < x.size(); ++i) {
                    if (std::fabs(x[i]) > 0.45) {
                        continue;
                    }
                    xs.push_back(x[i]);
                    ts.push_back(t[i]);
                    ms.push_back(m[i]);
                }
                const Line lt = fit(xs, ts), lm = fit(xs, ms);
                std::snprintf(buf, sizeof buf,
                              "dCm/dCL: tunnel %.3f, model %.3f, so the aerodynamic centre is at "
                              "%.2f c (tunnel) and %.2f c (model). Cm at zero lift: tunnel "
                              "%+.4f, model %+.4f (%d points within CL 0.45).\n\n",
                              lt.slope, lm.slope, c.xcg - lt.slope, c.xcg - lm.slope, lt.at_zero,
                              lm.at_zero, lt.n);
                md << buf;
            } else {
                double tmin = 1e9, mmin = 1e9;
                for (std::size_t i = 0; i < x.size(); ++i) {
                    tmin = std::min(tmin, t[i]);
                    mmin = std::min(mmin, m[i]);
                }
                std::snprintf(buf, sizeof buf,
                              "Lowest drag coefficient at the tunnel points: tunnel %.4f, model "
                              "%.4f.\n\n",
                              tmin, mmin);
                md << buf;
            }
            md << "| CL | " << (cm ? "Cm" : "CD") << " tunnel | " << (cm ? "Cm" : "CD")
               << " model | difference |\n|---|---|---|---|\n";
            for (std::size_t i = 0; i < x.size(); ++i) {
                std::snprintf(buf, sizeof buf, "| %.3f | %.4f | %.4f | %+.4f |\n", x[i], t[i], m[i],
                              m[i] - t[i]);
                md << buf;
            }
        }
    }
    std::fputs(md.str().c_str(), stdout);
    if (!report_path.empty()) {
        std::ofstream out(report_path);
        out << md.str();
    }
    return 0;
}
