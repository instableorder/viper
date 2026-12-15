// Strong unit types (DR-03).
//
// Internal units are SI everywhere: metres, metres per second, radians,
// kilograms, pascals. Feet, knots, nautical miles and degrees exist only at
// the display and data-entry edges, through the named conversions below, so a
// degree never meets a radian silently.
//
//   const Length alt = feet(1869.0);       // Nellis field elevation
//   const Angle hdg = degrees(30.0);
//   display(to_knots(speed));
#pragma once

#include <viper/core/fp_guard.hpp>

#include <compare>

namespace viper::sim {

template <typename Tag>
class Quantity {
public:
    constexpr Quantity() noexcept = default;
    constexpr explicit Quantity(double si) noexcept : v_(si) {}

    // The value in SI units (metres, m/s, radians, kg, Pa).
    [[nodiscard]] constexpr double si() const noexcept { return v_; }

    constexpr Quantity& operator+=(Quantity o) noexcept {
        v_ += o.v_;
        return *this;
    }
    constexpr Quantity& operator-=(Quantity o) noexcept {
        v_ -= o.v_;
        return *this;
    }
    constexpr Quantity& operator*=(double s) noexcept {
        v_ *= s;
        return *this;
    }
    constexpr Quantity& operator/=(double s) noexcept {
        v_ /= s;
        return *this;
    }

    friend constexpr Quantity operator+(Quantity a, Quantity b) noexcept {
        return Quantity{a.v_ + b.v_};
    }
    friend constexpr Quantity operator-(Quantity a, Quantity b) noexcept {
        return Quantity{a.v_ - b.v_};
    }
    friend constexpr Quantity operator-(Quantity a) noexcept { return Quantity{-a.v_}; }
    friend constexpr Quantity operator*(Quantity a, double s) noexcept {
        return Quantity{a.v_ * s};
    }
    friend constexpr Quantity operator*(double s, Quantity a) noexcept {
        return Quantity{s * a.v_};
    }
    friend constexpr Quantity operator/(Quantity a, double s) noexcept {
        return Quantity{a.v_ / s};
    }
    friend constexpr double operator/(Quantity a, Quantity b) noexcept { return a.v_ / b.v_; }
    friend constexpr auto operator<=>(Quantity a, Quantity b) noexcept = default;

private:
    double v_ = 0.0;
};

struct LengthTag;
struct SpeedTag;
struct AngleTag;
struct MassTag;
struct PressureTag;

using Length = Quantity<LengthTag>;      // metres
using Speed = Quantity<SpeedTag>;        // metres per second
using Angle = Quantity<AngleTag>;        // radians
using Mass = Quantity<MassTag>;          // kilograms
using Pressure = Quantity<PressureTag>;  // pascals

// Exact definitions of the non-SI units.
inline constexpr double kMetresPerFoot = 0.3048;
inline constexpr double kMetresPerNauticalMile = 1852.0;
inline constexpr double kMetresPerSecondPerKnot = 1852.0 / 3600.0;
inline constexpr double kKilogramsPerPound = 0.45359237;
inline constexpr double kPascalsPerInHg = 3386.389;  // at 0 degC, as altimeters use
inline constexpr double kRadiansPerDegree = 3.14159265358979311600e+00 / 180.0;

constexpr Length metres(double m) noexcept {
    return Length{m};
}
constexpr Length feet(double ft) noexcept {
    return Length{ft * kMetresPerFoot};
}
constexpr Length nautical_miles(double nm) noexcept {
    return Length{nm * kMetresPerNauticalMile};
}
constexpr double to_feet(Length l) noexcept {
    return l.si() / kMetresPerFoot;
}
constexpr double to_nautical_miles(Length l) noexcept {
    return l.si() / kMetresPerNauticalMile;
}

constexpr Speed metres_per_second(double v) noexcept {
    return Speed{v};
}
constexpr Speed knots(double kt) noexcept {
    return Speed{kt * kMetresPerSecondPerKnot};
}
constexpr double to_knots(Speed s) noexcept {
    return s.si() / kMetresPerSecondPerKnot;
}

constexpr Angle radians(double r) noexcept {
    return Angle{r};
}
constexpr Angle degrees(double d) noexcept {
    return Angle{d * kRadiansPerDegree};
}
constexpr double to_degrees(Angle a) noexcept {
    return a.si() / kRadiansPerDegree;
}

constexpr Mass kilograms(double kg) noexcept {
    return Mass{kg};
}
constexpr Mass pounds(double lb) noexcept {
    return Mass{lb * kKilogramsPerPound};
}
constexpr double to_pounds(Mass m) noexcept {
    return m.si() / kKilogramsPerPound;
}

constexpr Pressure pascals(double pa) noexcept {
    return Pressure{pa};
}
constexpr Pressure inches_of_mercury(double inhg) noexcept {
    return Pressure{inhg * kPascalsPerInHg};
}
constexpr double to_inches_of_mercury(Pressure p) noexcept {
    return p.si() / kPascalsPerInHg;
}

}  // namespace viper::sim
