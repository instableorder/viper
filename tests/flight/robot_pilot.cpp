// viper_robot_pilot: the M7 first-playable flight flown by a simple robot
// pilot through the same commands the HOTAS sends, over a baked theatre.
//
//   viper_robot_pilot THEATRE_DIR [--data DIR] [--trace FILE] [--acmi PREFIX] [--flat]
//                     [--phase takeoff|landing|all]
//
// takeoff: Nellis 03L, engine running, military power, rotate, climb to
//          1500 ft above the field, gear up.
// landing: on a 3 degree final for 03L, 6 km out, gear down, fly the glide
//          path at approach AoA, flare, touch down, brake to a stop.
//
// It checks what a pilot would notice: the jet stays on the runway, lifts
// off within the runway, climbs, touches down gently inside the runway and
// stops on it. Exit code 0 when every check passes, 1 otherwise.
#include <viper/flight/acmi.hpp>
#include <viper/flight/flight.hpp>
#include <viper/fm/f16_flcs.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/units.hpp>
#include <viper/sim/world.hpp>
#include <viper/terrain/service.hpp>
#include <viper/terrain/theatre.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

namespace {

namespace sim = viper::sim;
namespace flight = viper::flight;
namespace session = viper::session;
namespace terrain = viper::terrain;

constexpr double kD2R = 0.017453292519943295;
constexpr double kFt = 0.3048;
constexpr double kKt = 1852.0 / 3600.0;

// Nellis 03L (FAA): threshold and far end.
constexpr double kLat0 = 36.0 + 13.601667 / 60.0, kLon0 = -(115.0 + 2.808167 / 60.0);
constexpr double kLat1 = 36.0 + 14.854833 / 60.0, kLon1 = -(115.0 + 1.450000 / 60.0);

// Runway frame: x along 03L from the threshold, y to the right, metres.
struct Runway {
    double m_per_deg_lat = 111'000.0;
    double m_per_deg_lon = 111'000.0 * std::cos(kLat0 * kD2R);
    double ux = 0.0, uy = 0.0;  // unit vector along the runway (north, east)
    double length = 0.0;
    double heading_deg = 0.0;

    Runway() {
        const double n = (kLat1 - kLat0) * m_per_deg_lat;
        const double e = (kLon1 - kLon0) * m_per_deg_lon;
        length = std::hypot(n, e);
        ux = n / length;
        uy = e / length;
        heading_deg = std::atan2(e, n) / kD2R;
    }
    // Along-track and cross-track (+ right) of a position.
    void frame(double lat_deg, double lon_deg, double& along, double& cross) const {
        const double n = (lat_deg - kLat0) * m_per_deg_lat;
        const double e = (lon_deg - kLon0) * m_per_deg_lon;
        along = n * ux + e * uy;
        cross = -n * uy + e * ux;
    }
    void point(double along, double cross, double& lat_deg, double& lon_deg) const {
        const double n = along * ux - cross * uy;
        const double e = along * uy + cross * ux;
        lat_deg = kLat0 + n / m_per_deg_lat;
        lon_deg = kLon0 + e / m_per_deg_lon;
    }
};

double wrap180(double a) {
    while (a > 180.0) {
        a -= 360.0;
    }
    while (a < -180.0) {
        a += 360.0;
    }
    return a;
}

struct Options {
    std::string theatre;
    std::string data = VIPER_DATA_DIR;
    std::string trace;
    std::string acmi;  // prefix: <prefix>-takeoff.acmi, <prefix>-landing.acmi
    std::string phase = "all";
    bool flat = false;  // a level plane at the threshold height instead of the terrain
};

class Robot {
public:
    Robot(const Options& o, const terrain::EnvironmentService& env) : o_(o), env_(env) {
        if (!o.trace.empty()) {
            trace_ = std::fopen(o.trace.c_str(), "w");
            if (trace_ != nullptr) {
                std::fputs(
                    "phase,t,along_m,cross_m,agl_m,kcas,pitch,roll,heading,alpha,nz,vs,"
                    "gs_kt,wow,pitch_cmd,roll_cmd,yaw_cmd,throttle,dh,q_dps\n",
                    trace_);
            }
        }
    }
    ~Robot() {
        if (trace_ != nullptr) {
            std::fclose(trace_);
        }
    }
    Robot(const Robot&) = delete;
    Robot& operator=(const Robot&) = delete;

    bool takeoff();
    bool landing();

private:
    struct Sample {
        double t, along, cross, agl, hfield, dh, q, cas_kt, pitch, roll, hdg, alpha, nz, vs, gs_kt;
        bool wow;
    };

    void axis(sim::World& w, std::size_t a, double v) {
        // Like a pilot on a force stick, push through the FLCS breakout
        // (9 N in pitch, 1 lb in roll) so small corrections act at once.
        const auto through = [](double x, double pos, double neg) {
            return x > 0.0 ? pos + x * (1.0 - pos) : (x < 0.0 ? -neg + x * (1.0 - neg) : 0.0);
        };
        if (a == flight::axis::kPitch) {
            v = through(v, 9.0 / viper::fm::F16Flcs::kPitchForceAft,
                        9.0 / viper::fm::F16Flcs::kPitchForceFwd);
        } else if (a == flight::axis::kRoll) {
            const double b = viper::fm::F16Flcs::kRollBreakout / viper::fm::F16Flcs::kRollForce;
            v = through(v, b, b);
        }
        w.submit({w.tick(), flight::command::kAxis, static_cast<std::uint32_t>(a), v});
    }
    void action(sim::World& w, std::size_t a, bool down) {
        w.submit(
            {w.tick(), flight::command::kAction, static_cast<std::uint32_t>(a), down ? 1.0 : 0.0});
    }
    Sample sample(const sim::World& w, const flight::Flight& f) const {
        const flight::JetView v = f.view(w);
        Sample s{};
        s.t = static_cast<double>(w.tick()) * sim::kTickSeconds;
        const double lat = v.data.latitude / kD2R, lon = v.data.longitude / kD2R;
        rwy_.frame(lat, lon, s.along, s.cross);
        s.agl = v.data.altitude + geoid_ - env_.height(sim::degrees(lat), sim::degrees(lon));
        // Height above the runway threshold: the test theatre is a 3 km box,
        // outside it the ground is the ellipsoid, so AGL alone would jump.
        s.hfield = v.data.altitude + geoid_ - field_h_;
        s.cas_kt = v.data.cas / kKt;
        s.pitch = v.data.pitch / kD2R;
        s.roll = v.data.roll / kD2R;
        s.hdg = v.data.heading / kD2R;
        s.alpha = v.data.alpha_deg;
        s.nz = v.data.nz;
        s.vs = v.data.vertical_speed;
        s.gs_kt = v.data.ground_speed / kKt;
        s.wow = v.data.weight_on_wheels;
        s.dh = f.jet().surfaces().dh;
        s.q = v.data.rates_dps.y;
        return s;
    }
    void log(const char* phase, const Sample& s, double pitch_cmd, double roll_cmd, double yaw_cmd,
             double thr) {
        if (trace_ == nullptr) {
            return;
        }
        std::fprintf(trace_,
                     "%s,%.3f,%.1f,%.2f,%.2f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%d,%.3f,%.3f,"
                     "%.3f,%.3f,%.2f,%.2f\n",
                     phase, s.t, s.along, s.cross, s.agl, s.cas_kt, s.pitch, s.roll, s.hdg, s.alpha,
                     s.nz, s.vs, s.gs_kt, s.wow ? 1 : 0, pitch_cmd, roll_cmd, yaw_cmd, thr, s.dh,
                     s.q);
    }
    bool check(bool ok, const char* what) {
        std::printf("  %s %s\n", ok ? "PASS" : "FAIL", what);
        all_ok_ = all_ok_ && ok;
        return ok;
    }

    // Pitch axis for a vertical speed: flight-path angle error with pitch
    // rate damping (the FLCS holds 1 g with the stick neutral).
    static double stick_for_vs(double target_vs, const Sample& s, double gain) {
        const double v = std::max(s.gs_kt * kKt, 30.0);
        const double gamma_cmd = std::asin(std::clamp(target_vs / v, -0.5, 0.5)) / kD2R;
        const double gamma = std::asin(std::clamp(s.vs / v, -0.9, 0.9)) / kD2R;
        return std::clamp(gain * (gamma_cmd - gamma) - 0.03 * s.q, -0.5, 0.5);
    }

    // Roll axis for a bank angle (the FLCS commands roll rate).
    static double roll_for_bank(double bank_cmd, const Sample& s) {
        return std::clamp((bank_cmd - s.roll) * 0.04, -0.6, 0.6);
    }

    const Options& o_;
    const terrain::EnvironmentService& env_;
    Runway rwy_;
    double geoid_ = 0.0;
    double field_h_ = 0.0;  // runway threshold, m above the ellipsoid
    std::FILE* trace_ = nullptr;
    std::unique_ptr<sim::FlatGround> flat_;
    std::unique_ptr<flight::AcmiWriter> acmi_;

    void open_acmi(const char* phase) {
        acmi_.reset();
        if (!o_.acmi.empty()) {
            acmi_ = std::make_unique<flight::AcmiWriter>(o_.acmi + "-" + phase + ".acmi",
                                                         std::string{"Viper robot pilot: "} + phase,
                                                         "2026-10-15T18:30:00Z");
        }
    }
    void acmi_sample(const sim::World& w, const flight::Flight& f) {
        if (acmi_ && w.tick() % (sim::kBaseRateHz / flight::AcmiWriter::kRateHz) == 0) {
            const Sample s = sample(w, f);
            acmi_->frame(s.t, f.view(w), s.agl);
        }
    }

public:
    bool all_ok_ = true;

private:
    // The session the jet flies in; used like the Flight it holds.
    struct Rig {
        std::unique_ptr<session::Session> session;
        flight::Flight* operator->() const { return &session->flight; }
        flight::Flight& operator*() const { return session->flight; }
    };

    Rig make(sim::World& w, const flight::Spawn& spawn) {
        Rig f{std::make_unique<session::Session>(w, o_.data, nullptr)};
        geoid_ = env_.geoid_undulation(sim::degrees(spawn.lat_deg), sim::degrees(spawn.lon_deg));
        double tlat = 0.0, tlon = 0.0;
        rwy_.point(0.0, 0.0, tlat, tlon);
        field_h_ = env_.height(sim::degrees(tlat), sim::degrees(tlon));
        flat_ = std::make_unique<sim::FlatGround>(field_h_);
        f->use_ground(o_.flat ? static_cast<const sim::Ground*>(flat_.get()) : &env_, geoid_);
        f->populate(w, spawn);
        return f;
    }
};

bool Robot::takeoff() {
    std::printf("takeoff: Nellis 03L, military power\n");
    sim::World w{20261215};
    flight::Spawn sp;
    rwy_.point(100.0, 0.0, sp.lat_deg, sp.lon_deg);
    sp.heading_deg = rwy_.heading_deg;
    sp.elevation = env_.height(sim::degrees(sp.lat_deg), sim::degrees(sp.lon_deg));
    auto f = make(w, sp);
    open_acmi("takeoff");

    Sample s = sample(w, *f);
    std::printf("  start: along %.0f m, cross %.2f m, agl %.2f m, heading %.1f (runway %.1f)\n",
                s.along, s.cross, s.agl, s.hdg, rwy_.heading_deg);

    double max_cross = 0.0, liftoff_along = -1.0, liftoff_kt = 0.0, max_roll_ground = 0.0;
    double spd_int = 0.0, thr = 0.77, max_nz_roll = 0.0;
    bool gear_up = false;
    std::optional<double> t_1500;
    const sim::Tick end = static_cast<sim::Tick>(150.0 / sim::kTickSeconds);
    while (w.tick() < end) {
        s = sample(w, *f);
        // Centre line: pedals (nosewheel steering) on cross-track and heading.
        const double hdg_err = wrap180(s.hdg - rwy_.heading_deg);
        double yaw = 0.0, roll_cmd = 0.0, pitch = 0.0;
        if (s.wow || s.agl < 3.0) {
            yaw = std::clamp(-0.08 * s.cross - 0.15 * hdg_err, -1.0, 1.0);
            roll_cmd = roll_for_bank(0.0, s);
            max_cross = std::max(max_cross, std::abs(s.cross));
            max_roll_ground = std::max(max_roll_ground, std::abs(s.roll));
            if (s.wow && s.cas_kt < 140.0) {
                // Before rotation: the runway should feel smooth.
                max_nz_roll = std::max(max_nz_roll, std::abs(s.nz - 1.0));
            }
            // Rotate at 150 KCAS to 12 degrees pitch and hold it (the gear-down
            // law commands pitch rate).
            if (s.cas_kt > 150.0) {
                pitch = std::clamp(0.16 * (12.0 - s.pitch) - 0.05 * s.q, -0.5, 0.9);
            }
        } else {
            if (liftoff_along < 0.0) {
                liftoff_along = s.along;
                liftoff_kt = s.cas_kt;
            }
            // Climb at 10 degrees pitch, then level at 1500 ft above the field.
            const double target_vs = std::clamp((1500.0 * kFt - s.hfield) * 0.1, -5.0, 25.0);
            pitch = stick_for_vs(target_vs, s, 0.05);
            const double track_cmd = std::clamp(-0.5 * s.cross, -10.0, 10.0);
            roll_cmd = roll_for_bank(
                std::clamp(2.0 * (wrap180(rwy_.heading_deg + track_cmd - s.hdg)), -20.0, 20.0), s);
            if (!gear_up && s.vs > 2.0 && s.agl > 30.0) {
                action(w, flight::action::kGearUp, true);
                action(w, flight::action::kGearUp, false);
                gear_up = true;
                std::printf("  gear up at %.0f ft AGL, %.0f KCAS\n", s.agl / kFt, s.cas_kt);
            }
            if (!t_1500 && s.hfield > 1450.0 * kFt) {
                t_1500 = s.t;
            }
            // Hold 300 KCAS once level.
            if (gear_up) {
                const double spd_err = 300.0 - s.cas_kt;
                spd_int = std::clamp(spd_int + spd_err * sim::kTickSeconds, -100.0, 100.0);
                thr = std::clamp(0.5 + 0.01 * spd_err + 0.002 * spd_int, 0.0, 0.77);
            }
        }
        axis(w, flight::axis::kPitch, pitch);
        axis(w, flight::axis::kRoll, roll_cmd);
        axis(w, flight::axis::kYaw, yaw);
        axis(w, flight::axis::kThrottle, thr);
        if (w.tick() % 40 == 0) {
            log("takeoff", s, pitch, roll_cmd, yaw, thr);
        }
        acmi_sample(w, *f);
        w.step();
    }
    s = sample(w, *f);
    std::printf("  lift-off at %.0f m from threshold (runway %.0f m), %.0f KCAS\n", liftoff_along,
                rwy_.length, liftoff_kt);
    std::printf("  max cross-track on the ground %.2f m, max roll %.2f deg\n", max_cross,
                max_roll_ground);
    std::printf("  end: %.0f ft above the field, %.0f KCAS, gear %.2f, cross %.0f m\n",
                s.hfield / kFt, s.cas_kt, f->view(w).gear, s.cross);
    std::printf("  largest load-factor change on the roll before rotation %.3f g\n", max_nz_roll);
    check(max_cross < 10.0, "stays on the runway (61 m wide)");
    check(max_nz_roll < 0.1, "smooth take-off roll (no bumps over 0.1 g)");
    check(liftoff_along > 0.0 && liftoff_along < rwy_.length - 300.0,
          "lifts off within the runway");
    check(gear_up && f->view(w).gear < 0.05, "gear retracted");
    check(t_1500.has_value(), "reaches 1500 ft above the field");
    check(std::abs(s.hfield / kFt - 1500.0) < 200.0, "levels at 1500 ft");
    return all_ok_;
}

bool Robot::landing() {
    std::printf("landing: 3 degree final to 03L from 6 km\n");
    sim::World w{20261216};
    constexpr double kAimPoint = 300.0;  // m past the threshold
    constexpr double kStart = -6000.0;   // m before the threshold
    constexpr double kGlide = 3.0 * kD2R;
    constexpr double kApproachAoa = 13.0;  // deg, the F-16 approach AoA
    flight::Spawn sp;
    rwy_.point(kStart, 0.0, sp.lat_deg, sp.lon_deg);
    sp.heading_deg = rwy_.heading_deg;
    double tlat = 0.0, tlon = 0.0;
    rwy_.point(0.0, 0.0, tlat, tlon);
    sp.altitude = env_.height(sim::degrees(tlat), sim::degrees(tlon)) +
                  (kAimPoint - kStart) * std::tan(kGlide);
    sp.tas = 145.0 * kKt;
    sp.fuel_fraction = 0.3;  // coming back from a sortie
    auto f = make(w, sp);
    open_acmi("landing");
    action(w, flight::action::kGearDown, true);
    action(w, flight::action::kGearDown, false);

    Sample s = sample(w, *f);
    std::printf("  start: along %.0f m, %.0f ft above the field, %.0f KCAS\n", s.along,
                s.hfield / kFt, s.cas_kt);
    double thr = f->jet().trim_throttle();
    double td_along = 0.0, td_vs = 0.0, td_cross = 0.0, td_pitch = 0.0, stop_along = 0.0;
    double max_cross_ground = 0.0, aoa_int = 0.0, aero_int = 0.0;
    bool touched = false, stopped = false, flare = false, nose_down = false;
    double hold = 0.0;
    const sim::Tick end = static_cast<sim::Tick>(240.0 / sim::kTickSeconds);
    while (w.tick() < end) {
        s = sample(w, *f);
        const double hdg_err = wrap180(s.hdg - rwy_.heading_deg);
        double pitch = 0.0, roll_cmd = 0.0, yaw = 0.0;
        if (!touched) {
            // Glide path: vertical speed for 3 degrees plus a correction.
            const double gp_h = (kAimPoint - s.along) * std::tan(kGlide);
            const double gs = s.gs_kt * kKt;
            double target_vs = -gs * std::tan(kGlide) + 0.15 * (gp_h - s.hfield);
            if (s.agl < 15.0) {
                flare = true;
            }
            if (flare) {
                // Exponential flare: sink rate in proportion to height.
                target_vs = std::max(target_vs, -std::max(0.5, 0.3 * (s.agl - 1.8)));
                thr = 0.0;
            }
            // Neutral stick holds the pitch rate at zero below 10 degrees AoA
            // (gear-down law); at the approach AoA the law wants a little held
            // aft stick, which the integral finds. The flare needs more stick
            // than the glide path.
            hold = std::clamp(hold + 0.004 * (target_vs - s.vs) * sim::kTickSeconds, 0.0, 0.3);
            pitch = std::clamp(hold + stick_for_vs(target_vs, s, flare ? 0.32 : 0.08), -0.5, 0.8);
            // Approach AoA on the throttle: too much AoA means too slow.
            if (!flare) {
                const double aoa_err = s.alpha - kApproachAoa;
                aoa_int = std::clamp(aoa_int + aoa_err * sim::kTickSeconds, -50.0, 50.0);
                thr = std::clamp(f->jet().trim_throttle() + 0.02 * aoa_err + 0.004 * aoa_int, 0.0,
                                 0.77);
            }
            const double track_cmd = std::clamp(-0.02 * s.cross, -10.0, 10.0);
            roll_cmd = roll_for_bank(
                std::clamp(2.0 * wrap180(rwy_.heading_deg + track_cmd - s.hdg), -15.0, 15.0), s);
            if (s.wow) {
                touched = true;
                td_along = s.along;
                td_vs = s.vs;
                td_cross = s.cross;
                td_pitch = s.pitch;
                thr = 0.0;
                std::printf(
                    "  touchdown %.0f m past the threshold, %.2f m/s down, %.0f KCAS, "
                    "pitch %.1f, AoA %.1f, cross %.1f m\n",
                    td_along, -td_vs, s.cas_kt, td_pitch, s.alpha, td_cross);
            }
        } else {
            thr = 0.0;
            yaw = std::clamp(-0.08 * s.cross - 0.15 * hdg_err, -1.0, 1.0);
            roll_cmd = roll_for_bank(0.0, s);
            max_cross_ground = std::max(max_cross_ground, std::abs(s.cross));
            // Aerobrake at 13 degrees pitch until 100 KCAS or until full aft
            // stick no longer holds the nose up, then fly the nose down and
            // brake. With weight on wheels the FLCS does not hold an attitude,
            // so the pilot adds the stick it takes (integral term).
            const bool nose_falls = pitch >= 1.0 && s.pitch < 10.0;
            if (!nose_down && s.cas_kt > 100.0 && !nose_falls) {
                aero_int =
                    std::clamp(aero_int + 0.08 * (13.0 - s.pitch) * sim::kTickSeconds, 0.0, 1.0);
                pitch = std::clamp(aero_int + 0.05 * (13.0 - s.pitch) - 0.08 * s.q, -0.4, 1.0);
            } else {
                nose_down = true;
                pitch = std::clamp(0.03 * (0.0 - s.pitch) - 0.05 * s.q, -0.3, 0.0);
                if (s.pitch < 2.0) {
                    axis(w, flight::axis::kBrakeLeft, 1.0);
                    axis(w, flight::axis::kBrakeRight, 1.0);
                }
            }
            if (s.gs_kt < 1.0 && !stopped) {
                stopped = true;
                stop_along = s.along;
                std::printf("  stopped %.0f m past the threshold at %.0f s\n", stop_along, s.t);
                break;
            }
        }
        axis(w, flight::axis::kPitch, pitch);
        axis(w, flight::axis::kRoll, roll_cmd);
        axis(w, flight::axis::kYaw, yaw);
        axis(w, flight::axis::kThrottle, thr);
        if (w.tick() % 40 == 0) {
            log("landing", s, pitch, roll_cmd, yaw, thr);
        }
        acmi_sample(w, *f);
        w.step();
    }
    check(touched, "touches down");
    check(touched && td_along > 0.0 && td_along < 1000.0, "touches down in the first 1000 m");
    check(touched && -td_vs < 3.0, "sink rate at touchdown under 3 m/s");
    check(touched && std::abs(td_cross) < 10.0, "touches down on the centre line (+-10 m)");
    check(max_cross_ground < 15.0, "stays on the runway during the roll-out");
    check(stopped && stop_along < rwy_.length, "stops on the runway");
    return all_ok_;
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string_view a = argv[i];
        if (a == "--data" && i + 1 < argc) {
            o.data = argv[++i];
        } else if (a == "--trace" && i + 1 < argc) {
            o.trace = argv[++i];
        } else if (a == "--phase" && i + 1 < argc) {
            o.phase = argv[++i];
        } else if (a == "--acmi" && i + 1 < argc) {
            o.acmi = argv[++i];
        } else if (a == "--flat") {
            o.flat = true;
        } else if (o.theatre.empty() && !a.starts_with("--")) {
            o.theatre = std::string{a};
        } else {
            std::fprintf(stderr,
                         "usage: viper_robot_pilot THEATRE_DIR [--data DIR] [--trace FILE] "
                         "[--phase takeoff|landing|all]\n");
            return 2;
        }
    }
    if (o.theatre.empty()) {
        std::fprintf(stderr, "viper_robot_pilot: no theatre directory\n");
        return 2;
    }
    terrain::Theatre theatre;
    std::string error;
    if (!theatre.open(o.theatre, error)) {
        std::fprintf(stderr, "viper_robot_pilot: cannot open %s: %s\n", o.theatre.c_str(),
                     error.c_str());
        return 2;
    }
    const terrain::EnvironmentService env{theatre};
    Robot robot{o, env};
    if (o.phase == "takeoff" || o.phase == "all") {
        robot.takeoff();
    }
    if (o.phase == "landing" || o.phase == "all") {
        robot.landing();
    }
    std::printf(robot.all_ok_ ? "robot pilot: all checks passed\n" : "robot pilot: FAILED\n");
    return robot.all_ok_ ? 0 : 1;
}
