// A camera at a place on the Earth, looking somewhere.
#pragma once

namespace viper::app {

struct FreeCamera {
    double lat_deg = 0.0, lon_deg = 0.0;
    double alt_ft = 0.0;  // above mean sea level, roughly (ellipsoid - 30 m in Nevada)
    double heading_deg = 0.0, pitch_deg = 0.0;
    double roll_deg = 0.0;  // right side down +
};

}  // namespace viper::app
