#include <viper/core/dmath.hpp>
#include <viper/fm/atmosphere.hpp>

#include <cmath>
#include <iterator>

namespace viper::fm {
namespace {

// Layer base geopotential altitude (m), base temperature (K), lapse rate
// (K/m) and base pressure (Pa), ISO 2533.
struct Layer {
    double h;
    double t;
    double lapse;
    double p;
};
constexpr Layer kLayers[] = {
    {0.0, 288.15, -0.0065, 101325.0},   {11000.0, 216.65, 0.0, 22632.06},
    {20000.0, 216.65, 0.001, 5474.889}, {32000.0, 228.65, 0.0028, 868.0187},
    {47000.0, 270.65, 0.0, 110.9063},
};
constexpr double kEarthRadius = 6356766.0;  // ISO 2533 radius for geopotential altitude

}  // namespace

double geopotential_altitude(double z) noexcept {
    return kEarthRadius * z / (kEarthRadius + z);
}

Air isa(double geometric_height, double delta_temperature) noexcept {
    const double h = geopotential_altitude(geometric_height);
    std::size_t k = 0;
    while (k + 1 < std::size(kLayers) && h >= kLayers[k + 1].h) {
        ++k;
    }
    const Layer& l = kLayers[k];
    const double dh = h - l.h;
    const double t_std = l.t + l.lapse * dh;
    double p = 0.0;
    if (l.lapse == 0.0) {
        p = l.p * core::dm::exp(-kG0 * dh / (kRAir * l.t));
    } else {
        p = l.p * core::dm::pow(t_std / l.t, -kG0 / (kRAir * l.lapse));
    }
    const double t = t_std + delta_temperature;
    const double rho = p / (kRAir * t);
    return {t, p, rho, std::sqrt(kGammaAir * kRAir * t)};
}

}  // namespace viper::fm
