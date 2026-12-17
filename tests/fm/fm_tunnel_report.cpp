// Aerodynamic model against public wind tunnel curves (report only).
//
// tests/fm/validation/tunnel.csv lists curves digitized from NASA reports
// (data/fm/cr3053, data/fm/tp3355) with the tunnel condition of each. This
// program sets the aerodynamic model to the same Mach number, flap setting
// and moment reference, and prints both side by side: the zero-lift angle
// and lift-curve slope, the pitching-moment slope (which gives the
// aerodynamic centre) and the drag at the tunnel's lift coefficients.
//
// It also fits the two Mach drag tables of the model (mach_cx0.csv,
// mach_cdi.csv) to the tunnel polars: --write-drag writes them, and a run
// without it fails if the tables in use differ from the fit.
//
// Apart from that it never fails on a difference. The numbers show where the model's Mach
// trends stand against sourced data; a tunnel model is not the aircraft
// (rigid, no engine flow, low Reynolds number), so the drag columns in
// particular are a comparison, not a target.
//
//   viper_fm_tunnel_report <tunnel.csv> [--report <file.md>] [--write-drag]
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

// Drag tables from the tunnel polars. For every drag curve: the change of
// the axial force the model needs, at each tunnel point, to give the tunnel
// drag at that lift, as a constant plus a part that goes with CZ squared
// (least squares). TP-3355 drag is first brought to flight Reynolds number
// (data/fm/estimated/mach_drag_reynolds.csv). The lift of a point depends a
// little on the axial force, so --write-drag is repeated until the check
// passes (two or three times).
struct DragFit {
    double mach = 0.0, cx0 = 0.0, cdi = 0.0;
    int n = 0;
};

double table_at(const Curve& t, double x) {
    for (std::size_t i = 0; i < t.x.size(); ++i) {
        if (std::fabs(t.x[i] - x) < 1e-6) {
            return t.v[i];
        }
    }
    return 0.0;
}

DragFit fit_drag(const fm::F16Aero& aero, const Curve& c, double tunnel_minus_flight) {
    std::vector<double> x, y;
    for (std::size_t i = 0; i < c.x.size(); ++i) {
        if (c.x[i] < -0.3 || c.x[i] > 0.8) {
            continue;
        }
        const double alpha = alpha_for_cl(aero, c, c.x[i]);
        fm::AeroInput in;
        in.alpha_deg = alpha;
        in.mach = c.mach;
        in.airspeed = c.mach * 340.0;
        in.dlef_deg = c.lef;
        in.dtef_deg = c.tef;
        in.xcg = c.xcg;
        const fm::AeroCoefficients k = aero.evaluate(in);
        const double a = alpha * kRad;
        const double base = k.cx - aero.mach_drag_cx(c.mach, k.cz);
        const double target = c.v[i] - tunnel_minus_flight;
        x.push_back(k.cz * k.cz);
        y.push_back(-(target + k.cz * std::sin(a)) / std::cos(a) - base);
    }
    const Line l = fit(x, y);
    return {c.mach, l.at_zero, -l.slope, l.n};
}

struct DragTables {
    std::vector<double> mach, cx0, cdi;
    std::vector<std::string> cx0_basis, cdi_basis;
};

DragTables drag_tables(const fm::F16Aero& aero, const std::vector<Curve>& curves,
                       const std::string& data) {
    Curve reynolds, cdmin;
    read_points(data + "/estimated/mach_drag_reynolds.csv", reynolds);
    read_points(data + "/tp3355/fig31_cdmin.csv", cdmin);
    DragFit m09, m12, m16;
    for (const Curve& c : curves) {
        if (c.kind != "drag") {
            continue;
        }
        if (c.mach < 1.0) {
            m09 = fit_drag(aero, c, 0.0);
        } else if (c.mach < 1.4) {
            m12 = fit_drag(aero, c, 0.0);
        } else {
            m16 = fit_drag(aero, c, table_at(reynolds, c.mach));
        }
    }
    DragTables t;
    auto row = [&](double m, double cx0, double cdi, const std::string& b0, const std::string& bi) {
        t.mach.push_back(m);
        t.cx0.push_back(cx0);
        t.cdi.push_back(cdi);
        t.cx0_basis.push_back(b0);
        t.cdi_basis.push_back(bi);
    };
    const std::string base = "TP-1538 data used unchanged up to Mach 0.6 (DR-07)";
    const std::string shape =
        "drag-due-to-lift part of the least-squares fit of the model to the "
        "tunnel polar, ";
    row(0.0, 0.0, 0.0, base, base);
    row(0.6, 0.0, 0.0, base, base);
    row(0.9, 0.0, m09.cdi,
        "no rise taken at Mach 0.9: the CR-3053 polar (fig 3-78) is not above the base once "
        "tunnel skin friction is allowed for, and its level is not used (model scale and "
        "corrections of that test are not published)",
        shape + "CR-3053 fig 3-78 (Mach 0.90, LEF 0)");
    row(1.05, m12.cx0 - m09.cx0, m12.cdi,
        "Mach 1.20 value: the transonic drag rise is taken as complete at Mach 1.05 (assumption "
        "for the shape between the measured Mach 0.90 and 1.20; textbook transonic drag rise)",
        "Mach 1.20 value (assumption as for mach_cx0)");
    row(1.2, m12.cx0 - m09.cx0, m12.cdi,
        "drag rise from Mach 0.90 to 1.20 in the same test: difference of the fitted levels of "
        "CR-3053 fig 3-82 and fig 3-78",
        shape + "CR-3053 fig 3-82 (Mach 1.20, LEF 0)");
    const double level16 = table_at(cdmin, 1.6) - table_at(reynolds, 1.6);
    for (std::size_t i = 0; i < cdmin.x.size(); ++i) {
        const double m = cdmin.x[i];
        const double level = cdmin.v[i] - table_at(reynolds, m);
        if (std::fabs(m - 1.6) < 1e-6) {
            row(m, m16.cx0, m16.cdi,
                "fitted level of the TP-3355 fig 30 polar (Mach 1.60, tip missiles on) after the "
                "skin friction correction to flight (mach_drag_reynolds.csv)",
                shape + "TP-3355 fig 30 (Mach 1.60, LEF -2, TEF -2)");
        } else {
            row(m, m16.cx0 - (level - level16), m16.cdi,
                "Mach 1.60 value moved by the change of minimum drag in TP-3355 fig 31, both "
                "corrected to flight skin friction",
                "Mach 1.60 value held (no polar published above Mach 1.6)");
        }
    }
    return t;
}

std::string drag_csv(const DragTables& t, bool cdi) {
    std::ostringstream out;
    out << (cdi ? "# mach_cdi: drag due to lift that changes with Mach number, applied as CX -= "
                  "k CZ^2."
                : "# mach_cx0: change of the zero-lift axial force with Mach number (negative = "
                  "more drag).")
        << " Fitted to public wind tunnel drag polars (NASA CR-3053 volume 2 "
           "https://ntrs.nasa.gov/citations/19790003895 and TP-3355 "
           "https://ntrs.nasa.gov/citations/19930022544, digitized in data/fm/cr3053 and "
           "data/fm/tp3355). Generated by viper_fm_tunnel_report --write-drag "
           "(tests/fm/fm_tunnel_report.cpp); do not edit.\n"
        << "mach,value,page,status,basis\n";
    char buf[64];
    for (std::size_t i = 0; i < t.mach.size(); ++i) {
        std::snprintf(buf, sizeof buf, "%g,%.4f", t.mach[i], cdi ? t.cdi[i] : t.cx0[i]);
        out << buf << ",,estimated,\"" << (cdi ? t.cdi_basis[i] : t.cx0_basis[i]) << "\"\n";
    }
    return out.str();
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: viper_fm_tunnel_report <tunnel.csv> [--report <file.md>]\n");
        return 2;
    }
    std::string report_path;
    bool write_drag = false;
    for (int i = 2; i < argc; ++i) {
        if (std::string(argv[i]) == "--report" && i + 1 < argc) {
            report_path = argv[i + 1];
        }
        if (std::string(argv[i]) == "--write-drag") {
            write_drag = true;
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
    // The drag tables the tunnel polars give, next to the ones in use.
    const DragTables want = drag_tables(aero, curves, data);
    md << "\n## Drag tables from the tunnel polars\n\n"
       << "| Mach | zero-lift CX change, fitted | in use | drag due to lift k, fitted | in use "
          "|\n|---|---|---|---|---|\n";
    bool tables_match = true;
    for (std::size_t i = 0; i < want.mach.size(); ++i) {
        const double m = want.mach[i];
        const double cx0 = aero.mach_drag_cx(m, 0.0);
        const double cdi = cx0 - aero.mach_drag_cx(m, 1.0);
        tables_match = tables_match && std::fabs(cx0 - want.cx0[i]) < 2e-4 &&
                       std::fabs(cdi - want.cdi[i]) < 2e-3;
        std::snprintf(buf, sizeof buf, "| %.2f | %+.4f | %+.4f | %.4f | %.4f |\n", m, want.cx0[i],
                      cx0, want.cdi[i], cdi);
        md << buf;
    }
    if (write_drag) {
        std::ofstream(data + "/estimated/mach_cx0.csv") << drag_csv(want, false);
        std::ofstream(data + "/estimated/mach_cdi.csv") << drag_csv(want, true);
    }
    std::fputs(md.str().c_str(), stdout);
    if (!report_path.empty()) {
        std::ofstream out(report_path);
        out << md.str();
    }
    if (!write_drag && !tables_match) {
        std::fprintf(stderr,
                     "FAIL: mach_cx0.csv / mach_cdi.csv differ from the fit of the tunnel "
                     "polars; run viper_fm_tunnel_report <tunnel.csv> --write-drag\n");
        return 1;
    }
    return 0;
}
