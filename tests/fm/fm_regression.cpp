// M3 flight-model regression: a scripted 30-minute flight from Nellis,
// written as a 1 Hz trace and compared against the golden trace by
// tools/ci/fm_regression_check.py. Any change to the flight model, its data
// or the integrator shows up as a trace difference; intended changes are
// accepted by regenerating the golden (see tests/fm/README.md).
//
//   viper_fm_regression OUT.csv
#include "pilot.hpp"

#include <viper/fm/f16.hpp>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

using namespace viper;
using namespace viper::fmtest;

namespace {

enum class Phase : std::uint8_t {
    TakeOff,
    Climb,
    Cruise,
    RollLeft,
    RollRight,
    Turn4g,
    Turn9g,
    ClimbHigh,
    Dash,
    Decel,
    Descent,
    Approach
};

const char* name(Phase p) {
    switch (p) {
        case Phase::TakeOff: return "takeoff";
        case Phase::Climb: return "climb";
        case Phase::Cruise: return "cruise";
        case Phase::RollLeft: return "roll_left";
        case Phase::RollRight: return "roll_right";
        case Phase::Turn4g: return "turn_4g";
        case Phase::Turn9g: return "turn_9g";
        case Phase::ClimbHigh: return "climb_high";
        case Phase::Dash: return "dash";
        case Phase::Decel: return "decel";
        case Phase::Descent: return "descent";
        case Phase::Approach: return "approach";
    }
    return "?";
}

// Throttle for a calibrated airspeed (proportional, around military).
double throttle_for(const fm::FlightData& fd, double kcas, double base, double hi) {
    return std::clamp(base + 0.02 * (kcas - fd.cas / kKt), 0.0, hi);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: viper_fm_regression OUT.csv\n");
        return 2;
    }
    std::FILE* out = std::fopen(argv[1], "wb");
    if (!out) {
        return 2;
    }

    fm::F16 jet(data_fm());
    const fm::Atmosphere atm{0.0, {-3.0, 4.0, 0.0}};  // light constant wind
    const fm::FlatTerrain ground(kNellisElevation);
    jet.place_on_ground(kNellisLat, kNellisLon, kRunwayHeading, ground, 0.0, 1.0);

    fm::Controls c;
    fm::FlightData fd = jet.flight_data(atm);
    Phase phase = Phase::TakeOff;
    double phase_start = 0.0;
    double roll_acc = 0.0, prev_roll = 0.0, prev_heading = 0.0, turn_acc = 0.0;
    double max_mach = 0.0;
    double thr_i = 0.0, prev_cas = fd.cas;
    const long steps = 30L * 60L * 400L;

    std::fprintf(out,
                 "t,phase,lat_deg,lon_deg,alt_m,tas,cas_kt,mach,alpha,beta,roll,pitch,heading,nz,"
                 "fuel,dh,da,dr,throttle,power\n");
    for (long i = 0; i <= steps; ++i) {
        const double t = static_cast<double>(i) * fm::F16::kStep;
        if (i % 400 == 0) {
            const fm::Surfaces& s = jet.surfaces();
            std::fprintf(out,
                         "%.0f,%s,%.10f,%.10f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%."
                         "4f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                         t, name(phase), fd.latitude * kDeg, fd.longitude * kDeg, fd.altitude,
                         fd.tas, fd.cas / kKt, fd.mach, fd.alpha_deg, fd.beta_deg, fd.roll * kDeg,
                         fd.pitch * kDeg, fd.heading * kDeg, fd.nz, fd.fuel, s.dh, s.da, s.dr,
                         c.throttle, jet.engine().power());
        }
        if (i == steps) {
            break;
        }

        const double in_phase = t - phase_start;
        auto next = [&](Phase p) {
            phase = p;
            phase_start = t;
            roll_acc = 0.0;
            turn_acc = 0.0;
            prev_roll = fd.roll;
            prev_heading = fd.heading;
        };
        c.roll = c.yaw = 0.0;
        c.brake_left = c.brake_right = 0.0;
        c.speed_brake = false;

        switch (phase) {
            case Phase::TakeOff:
                c.throttle = 1.0;
                c.gear_down = true;
                c.pitch = fd.cas > 150.0 * kKt
                              ? std::clamp(2.5 * (10.0 / kDeg - fd.pitch) - 0.02 * fd.rates_dps.y,
                                           -0.2, 0.6)
                              : 0.0;
                if (fd.weight_on_wheels) {
                    c.yaw = std::clamp(-3.0 * wrap_pi(fd.heading - kRunwayHeading), -1.0, 1.0);
                } else {
                    c.roll = roll_to(fd, 0.0);
                }
                if (fd.altitude > kNellisElevation + 100.0) {
                    c.gear_down = false;
                    next(Phase::Climb);
                }
                break;
            case Phase::Climb: {
                c.throttle = fm::F16Engine::kMilitaryThrottle;
                c.gear_down = false;
                const double gamma = std::clamp(0.01 * (fd.cas / kKt - 350.0), 0.0, 0.3);
                c.pitch = pitch_for_gamma(fd, gamma);
                c.roll = roll_to(fd, bank_for_heading(fd, 60.0 / kDeg, 0.5));
                if (fd.altitude > 6000.0) {
                    next(Phase::Cruise);
                }
                break;
            }
            case Phase::Cruise:
                c.throttle = throttle_for(fd, 400.0, 0.6, 0.77);
                c.pitch = pitch_for_altitude(fd, 6000.0);
                c.roll = roll_to(fd, bank_for_heading(fd, 60.0 / kDeg, 0.5));
                if (in_phase > 90.0) {
                    next(Phase::RollLeft);
                }
                break;
            case Phase::RollLeft:
            case Phase::RollRight: {
                const double dir = phase == Phase::RollLeft ? -1.0 : 1.0;
                c.throttle = throttle_for(fd, 400.0, 0.6, 0.77);
                roll_acc += std::abs(wrap_pi(fd.roll - prev_roll));
                prev_roll = fd.roll;
                if (roll_acc < 2.0 * 3.141592653589793 - 0.3) {
                    c.roll = dir;
                    c.pitch = stick_for_g(0.0);
                } else {
                    c.roll = roll_to(fd, 0.0);
                    c.pitch = pitch_for_altitude(fd, 6000.0);
                }
                if (in_phase > 15.0) {
                    next(phase == Phase::RollLeft ? Phase::RollRight : Phase::Turn4g);
                }
                break;
            }
            case Phase::Turn4g:
            case Phase::Turn9g: {
                const double n = phase == Phase::Turn4g ? 4.0 : 9.0;
                c.throttle = phase == Phase::Turn4g ? throttle_for(fd, 420.0, 0.77, 1.0) : 1.0;
                const double bank = std::acos(1.0 / n) + std::clamp(0.002 * (fd.altitude - 6000.0) +
                                                                        0.01 * fd.vertical_speed,
                                                                    -0.3, 0.3);
                c.roll = roll_to(fd, std::clamp(bank, 0.0, 1.5));
                c.pitch = in_phase > 2.0 ? stick_for_g(n - 1.0) : stick_for_g(0.0);
                turn_acc += std::abs(wrap_pi(fd.heading - prev_heading));
                prev_heading = fd.heading;
                if (turn_acc > 2.0 * 3.141592653589793 || in_phase > 60.0) {
                    next(phase == Phase::Turn4g ? Phase::Turn9g : Phase::ClimbHigh);
                }
                break;
            }
            case Phase::ClimbHigh: {
                c.throttle = 1.0;
                const double gamma = std::clamp(0.01 * (fd.cas / kKt - 400.0), 0.0, 0.25);
                c.pitch = fd.altitude < 9000.0 ? pitch_for_gamma(fd, gamma)
                                               : pitch_for_altitude(fd, 9000.0);
                c.roll = roll_to(fd, bank_for_heading(fd, 330.0 / kDeg, 0.6));
                if (fd.altitude > 8900.0 && in_phase > 20.0) {
                    next(Phase::Dash);
                }
                break;
            }
            case Phase::Dash:
                c.throttle = 1.0;
                c.pitch = pitch_for_altitude(fd, 9000.0);
                c.roll = roll_to(fd, bank_for_heading(fd, 330.0 / kDeg, 0.3));
                max_mach = std::max(max_mach, fd.mach);
                if (in_phase > 240.0 || fd.mach > 1.6) {
                    next(Phase::Decel);
                }
                break;
            case Phase::Decel:
                c.throttle = 0.0;
                c.speed_brake = true;
                c.pitch = pitch_for_altitude(fd, 9000.0);
                c.roll = roll_to(fd, bank_for_heading(fd, 150.0 / kDeg, 0.8));
                if (fd.cas < 320.0 * kKt) {
                    next(Phase::Descent);
                }
                break;
            case Phase::Descent: {
                c.throttle = throttle_for(fd, 300.0, 0.2, 0.77);
                c.speed_brake = fd.cas > 320.0 * kKt;
                c.pitch = pitch_for_gamma(
                    fd, fd.altitude > 2500.0
                            ? -0.08
                            : std::clamp((2000.0 - fd.altitude) * 0.004, -0.1, 0.1));
                c.roll = roll_to(fd, bank_for_heading(fd, 150.0 / kDeg, 0.6));
                if (fd.altitude < 2100.0 && in_phase > 60.0) {
                    next(Phase::Approach);
                }
                break;
            }
            case Phase::Approach: {
                c.gear_down = true;
                c.pitch = pitch_for_altitude(fd, 2000.0);
                // Throttle holds 11 deg AoA: PI on AoA, damped by the airspeed trend.
                const double cas_rate = (fd.cas - prev_cas) / fm::F16::kStep;
                thr_i =
                    std::clamp(thr_i + fm::F16::kStep * 0.01 * (fd.alpha_deg - 11.0), -0.3, 0.4);
                c.throttle = std::clamp(
                    0.35 + thr_i + 0.03 * (fd.alpha_deg - 11.0) - 0.05 * cas_rate, 0.0, 0.77);
                // Racetrack: alternate heading every two minutes.
                const double hdg = std::fmod(in_phase, 240.0) < 120.0 ? 150.0 : 330.0;
                c.roll = roll_to(fd, bank_for_heading(fd, hdg / kDeg, 0.5));
                break;
            }
        }
        prev_cas = fd.cas;
        jet.step(c, ground, atm);
        fd = jet.flight_data(atm);
    }
    std::fclose(out);
    std::printf("fm regression: 30 min flown, final phase %s, max Mach %.2f, fuel %.0f kg\n",
                name(phase), max_mach, fd.fuel);
    return 0;
}
