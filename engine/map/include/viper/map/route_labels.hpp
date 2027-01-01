// Where the labels of a route have room: beside its steerpoints and along its legs, clear of
// the lines and of each other. Pixels, right and down.
#pragma once

#include <viper/map/projection.hpp>

#include <optional>
#include <span>
#include <vector>

namespace viper::map {

// Something that labels stay clear of.
struct Taken {
    Point middle;
    Point size;
};

struct Slanted {
    Point middle;
    double turn_deg = 0.0;  // clockwise; the text stands upright, more or less
};

struct RouteLabels {
    std::vector<std::optional<Point>> points;  // the middle of each label
    std::vector<std::optional<Slanted>> legs;  // none where a leg is too short for it
};

// `at`: the steerpoints. `point_sizes`, `leg_sizes`: of the labels' texts, one for each
// steerpoint and each leg, without a width for none. `dp`: in pixels.
[[nodiscard]] RouteLabels place_route_labels(std::span<const Point> at,
                                             std::span<const Point> point_sizes,
                                             std::span<const Point> leg_sizes,
                                             std::span<const Taken> taken, double dp);

}  // namespace viper::map
