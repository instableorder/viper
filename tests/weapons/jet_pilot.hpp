// The scripted pilot of a `target jet` (W15 P3): a small attitude-hold loop
// that flies the real jet through the same commands the HOTAS sends, as
// tests/flight/robot_pilot.cpp does. Format: scenarios/README.md.
#pragma once

#include <viper/core/dmath.hpp>
#include <viper/flight/flight.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/tick.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <utility>
#include <vector>

namespace viper::jet_pilot {

struct Leg {
    enum class Steer : std::uint8_t {
        Hold,     // the heading already commanded
        Heading,  // a true heading
        Bearing,  // the threat this far off the nose, on the side nearer at leg start
    };
    Steer steer = Steer::Hold;
    double angle_deg = 0.0;
    std::optional<double> altitude_m;       // above the ellipsoid; none: as commanded
    std::optional<double> on_range_m;       // starts once a munition is this close
    double duration_s = 0.0;                // 0: until the next leg's trigger
    std::optional<std::uint32_t> dispense;  // world::decoy::kFlare or kChaff
    double dispense_every_s = 0.0;          // 0: once, at the leg start
};

// What the runner's threat tracking knows.
struct Threat {
    sim::Vec3 ecef{};                      // the nearest live round, else the site
    std::optional<double> munition_range;  // m, the nearest live round
};

class Pilot {
public:
    Pilot(std::vector<Leg> legs, double heading_deg, double altitude_m)
        : legs_(std::move(legs)), heading_deg_(heading_deg), altitude_m_(altitude_m) {}

    // Submit the commands of this tick; call before world.step().
    void fly(sim::World& world, const flight::Flight& flight, const Threat& threat, bool verbose) {
        constexpr double kRad = 0.017453292519943295;
        constexpr double kG = 9.80665;
        const flight::JetView v = flight.view(world);
        const sim::Tick tick = world.tick();
        const double heading = v.data.heading / kRad;
        const double roll = v.data.roll / kRad;

        const sim::geo::Geodetic g = sim::geo::to_geodetic(v.ecef);
        const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
        const sim::Vec3 to_threat = threat.ecef - v.ecef;
        const double threat_bearing =
            core::dm::atan2(sim::dot(to_threat, ned.east), sim::dot(to_threat, ned.north)) / kRad;

        if (!started_) {
            throttle_ = flight.jet().trim_throttle();
            const double first_range = legs_.empty() ? -1.0 : legs_[0].on_range_m.value_or(-1.0);
            if (first_range >= 0.0 &&
                (!threat.munition_range || *threat.munition_range >= first_range)) {
                return;  // wait for the first leg's trigger, like the drone legs
            }
            start_leg(0, tick, heading, threat_bearing);
            started_ = true;
        }
        if (leg_ + 1 < legs_.size()) {
            const Leg& next = legs_[leg_ + 1];
            const bool due =
                next.on_range_m.has_value()
                    ? threat.munition_range.has_value() && *threat.munition_range < *next.on_range_m
                    : seconds_since(tick) >= legs_[leg_].duration_s;
            if (due) {
                start_leg(leg_ + 1, tick, heading, threat_bearing);
            }
        }
        if (leg_ < legs_.size()) {
            const Leg& leg = legs_[leg_];
            const bool running = leg.duration_s <= 0.0 || seconds_since(tick) < leg.duration_s;
            if (leg.steer == Leg::Steer::Bearing && running) {
                heading_deg_ = threat_bearing + side_ * leg.angle_deg;
            }
            if (leg.dispense.has_value() && running && tick >= next_dispense_) {
                world.submit({tick, flight::command::kDispense, *leg.dispense, 1.0});
                next_dispense_ = leg.dispense_every_s > 0.0
                                     ? tick + static_cast<sim::Tick>(std::llround(
                                                  leg.dispense_every_s * sim::kBaseRateHz))
                                     : kNever;
            }
        }

        // Roll: bank for the heading error (the FLCS commands roll rate).
        const double heading_error = std::remainder(heading_deg_ - heading, 360.0);
        const double bank = std::clamp(3.0 * heading_error, -kMaxBankDeg, kMaxBankDeg);
        const double roll_stick =
            std::clamp(0.02 * (bank - roll) - 0.006 * v.data.rates_dps.x, -0.6, 0.6);

        // Pitch: a load factor for the flight-path angle the altitude error
        // asks for, with the integrator finding the stick that gives it.
        const double speed = std::max(v.data.ground_speed, 50.0);
        const double vs =
            std::clamp(0.2 * (altitude_m_ - v.data.altitude), -kMaxSinkMs, kMaxClimbMs);
        const double gamma_cmd = core::dm::asin(std::clamp(vs / speed, -0.9, 0.9));
        const double gamma = core::dm::asin(std::clamp(v.data.vertical_speed / speed, -0.9, 0.9));
        // In a turn the descent may only take a little off the load factor, or
        // the jet unloads and stops turning.
        const double min_pull = std::abs(heading_error) > 10.0 ? -0.15 : -0.5;
        const double pull = std::clamp(speed / (kG * 2.0) * (gamma_cmd - gamma), min_pull, 1.0);
        const double nz_cmd =
            std::clamp((core::dm::cos(gamma) + pull) / std::max(core::dm::cos(v.data.roll), 0.2),
                       0.0, kMaxLoadG);
        const double nz_error = nz_cmd - v.data.nz;
        pitch_integral_ =
            std::clamp(pitch_integral_ + 0.3 * nz_error * sim::kTickSeconds, -0.3, 0.8);
        const double pitch_stick = std::clamp(pitch_integral_ + 0.05 * nz_error, -0.5, 1.0);

        axis(world, flight::axis::kPitch, pitch_stick);
        axis(world, flight::axis::kRoll, roll_stick);
        axis(world, flight::axis::kThrottle, throttle_);

        if (verbose && tick % sim::kBaseRateHz == 0) {
            std::printf(
                "jet: t %.0f s, leg %zu, alt %.0f m, heading %.0f (cmd %.0f), bank %.0f, "
                "nz %.1f, speed %.0f m/s, threat bearing %.0f, round %.0f m\n",
                static_cast<double>(tick) * sim::kTickSeconds, leg_ + 1, v.data.altitude, heading,
                std::remainder(heading_deg_, 360.0), roll, v.data.nz, speed, threat_bearing,
                threat.munition_range.value_or(-1.0));
        }
    }

private:
    static constexpr double kMaxBankDeg = 75.0;
    static constexpr double kMaxLoadG = 5.0;
    static constexpr double kMaxSinkMs = 60.0;
    static constexpr double kMaxClimbMs = 30.0;
    static constexpr sim::Tick kNever = ~sim::Tick{0};

    static void axis(sim::World& world, std::size_t a, double value) {
        world.submit({world.tick(), flight::command::kAxis, static_cast<std::uint32_t>(a), value});
    }

    [[nodiscard]] double seconds_since(sim::Tick tick) const {
        return static_cast<double>(tick - leg_start_) * sim::kTickSeconds;
    }

    void start_leg(std::size_t index, sim::Tick tick, double heading, double threat_bearing) {
        leg_ = index;
        leg_start_ = tick;
        next_dispense_ = tick;
        if (index >= legs_.size()) {
            return;
        }
        const Leg& leg = legs_[index];
        if (leg.altitude_m.has_value()) {
            altitude_m_ = *leg.altitude_m;
        }
        if (leg.steer == Leg::Steer::Heading) {
            heading_deg_ = leg.angle_deg;
        }
        if (leg.steer == Leg::Steer::Bearing) {
            const auto turn_to = [&](double side) {
                return std::abs(
                    std::remainder(threat_bearing + side * leg.angle_deg - heading, 360.0));
            };
            side_ = turn_to(1.0) <= turn_to(-1.0) ? 1.0 : -1.0;
        }
    }

    std::vector<Leg> legs_;
    double heading_deg_;
    double altitude_m_;
    double throttle_ = 0.0;
    double pitch_integral_ = 0.0;
    double side_ = 1.0;
    std::size_t leg_ = 0;
    sim::Tick leg_start_ = 0;
    sim::Tick next_dispense_ = 0;
    bool started_ = false;
};

}  // namespace viper::jet_pilot
