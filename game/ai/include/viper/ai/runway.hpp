// Taking off and landing (runway.cpp): what the pilot tells the hands, ten times a second.
//
// Take-off: wait on the runway until the one before is gone, roll, rotate, climb straight ahead.
// Whose lead breaks off waits again, or brakes if still slow.
//
// Landing: circle beside the beginning of the final, one above the other, until it is their turn.
// Straight in on the glide path, flare, roll to the far end and stand there, on alternating sides.
// Who is not where they should be at the decision height, or sees somebody on the runway, goes
// around. Another pattern would only have to lead to the same final.
//
// Whose turn it is is not stored: the aircraft on the runway and on the final tell.
#pragma once

#include <viper/ai/throttle.hpp>

#include <cstdint>
#include <map>
#include <string>

namespace viper::ai {

enum class RunwayPhase : std::uint8_t {
    Wait = 0,
    Roll = 1,
    ClimbOut = 2,  // after the take-off or a missed approach
    Circle = 3,
    Final = 4,
    Flare = 5,
    RollOut = 6,  // until they stand
};

// data/ai/f16_pilot.csv, the keys that begin with takeoff_ and land_; SI units, angles in radians.
struct RunwayData {
    // In the air, to keep the track on a line along the runway; degrees.
    double line_back = 0.0;       // back to it for each metre beside it
    double line_most_back = 0.0;  // and no more than this
    double line_bank = 0.0;       // of bank for each degree the track is off
    double line_most_bank = 0.0;

    double gap = 0.0;        // m the one before has to be ahead,
    double gap_speed = 0.0;  // m/s and as fast as this, if not in the air already
    double reject = 0.0;     // m/s: up to here they brake when the one before stops
    double braking = 0.0;    // m/s^2: the one before stops
    double throttle = 0.0;   // for the take-off, as fm::Controls
    double rotate = 0.0;     // m/s calibrated
    double rotate_pitch = 0.0;
    double climb = 0.0;           // m/s, at the speed they rotate at, also after a missed approach
    double climb_by_speed = 0.0;  // and more for each m/s faster
    double climb_least = 0.0;
    double climb_most = 0.0;
    double gear_up = 0.0;  // m above the runway
    double done = 0.0;     // m above it: from here on they fly as usual

    double circle_back = 0.0;    // m before the threshold, the middle of the circle
    double circle_height = 0.0;  // m above the runway, the lowest
    double circle_step = 0.0;    // m, the next above it
    double circle_bank = 0.0;
    double circle_speed = 0.0;   // m/s calibrated
    double join = 0.0;           // m from the middle of the circle, and
    double join_beside = 0.0;    // m from the centre line, and
    double join_angle = 0.0;     // off it: there the final may begin
    double spacing = 0.0;        // m before the threshold: the one before is nearer than this
    double clear = 0.0;          // m behind the threshold: on the runway before this is in the way
    double glide = 0.0;          // the angle
    double touch = 0.0;          // m behind the threshold, where the glide path ends
    double path = 0.0;           // m/s of climb for each metre off it
    double speed = 0.0;          // m/s calibrated on the final, at speed_mass
    double speed_mass = 0.0;     // kg
    ThrottleData approach;       // firmer than elsewhere
    double brake_at = 0.0;       // m/s too fast: speed brake
    double slow_from = 0.0;      // m before the threshold: begin to slow down, gear down
    double slow_to = 0.0;        // m before it: as slow as the final needs
    double decide = 0.0;         // m above the runway
    double off_across = 0.0;     // m, and farther off than this they go around
    double off_speed = 0.0;      // m/s, the same
    double flare = 0.0;          // m above the ground
    double flare_share = 0.0;    // of the height that is left, down in each second
    double wheels = 0.0;         // m, how far they are below the jet's middle
    double sink = 0.0;           // m/s at touchdown
    double nose_down = 0.0;      // a second, after that
    double on_nose = 0.0;        // pitch: lower than this they brake
    double brake = 0.0;          // 0 to 1, for each m/s too fast
    double stop = 0.0;           // m/s^2, to where they stand
    double roll_throttle = 0.0;  // to keep rolling
    double taxi = 0.0;           // m/s on the way to the far end
    double side = 0.0;           // m from the centre line, where they roll and stand
    double slant = 0.0;          // m to that side for each m ahead
    double stand = 0.0;          // m before the far end, the first
    double stand_step = 0.0;     // m, and the next behind them

    double leave = 0.0;         // m from the threshold and
    double leave_height = 0.0;  // m above the runway: a lead who lowers the gear there, lands

    static RunwayData load(const std::map<std::string, double>& pilot);
};

}  // namespace viper::ai
