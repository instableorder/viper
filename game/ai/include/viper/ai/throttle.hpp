// How a pilot holds a speed with the throttle.
#pragma once

namespace viper::ai {

struct ThrottleData {       // throttle as fm::Controls
    double gain = 0.0;      // for each m/s too slow
    double integral = 0.0;  // the same for each second of it
    double damping = 0.0;   // less for each m/s^2 it speeds up
};

}  // namespace viper::ai
