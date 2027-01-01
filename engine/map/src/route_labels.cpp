#include <viper/map/route_labels.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>

namespace viper::map {

namespace {

constexpr double kDegrees = 180.0 / std::numbers::pi;

// dp, all of these.
constexpr double kSignSize = 18.0;
constexpr double kFromSignX = 12.0;
constexpr double kFromSignY = 11.0;
constexpr double kFromLeg = 14.0;
constexpr double kRoomOnLeg = 50.0;  // beside a label, for the signs at the ends
constexpr double kPad = 2.0;

// What it costs to be on something. Less than 20 is a matter of taste.
constexpr double kOnLine = 3.0;  // per dp of it
constexpr double kOnLabel = 60.0;

Point plus(Point a, Point b, double times = 1.0) {
    return {a.x + b.x * times, a.y + b.y * times};
}

struct Box {
    Point middle;
    Point half;
    double cos = 1.0;
    double sin = 0.0;

    [[nodiscard]] Point inside(Point p) const {
        const Point d = plus(p, middle, -1.0);
        return {d.x * cos + d.y * sin, d.y * cos - d.x * sin};
    }
    [[nodiscard]] Point outside(Point p) const {
        return plus(middle, {p.x * cos - p.y * sin, p.x * sin + p.y * cos});
    }
    [[nodiscard]] bool has(Point p) const {
        const Point q = inside(p);
        return std::abs(q.x) < half.x && std::abs(q.y) < half.y;
    }
};

// So much of the line from a to b is inside.
double length_inside(const Box& box, Point a, Point b) {
    const Point from = box.inside(a);
    const Point along = plus(box.inside(b), from, -1.0);
    double enter = 0.0;
    double leave = 1.0;
    for (const auto& [start, step, half] :
         {std::array{from.x, along.x, box.half.x}, std::array{from.y, along.y, box.half.y}}) {
        if (step == 0.0) {
            if (std::abs(start) >= half) {
                return 0.0;
            }
            continue;
        }
        const double one = (-half - start) / step;
        const double other = (half - start) / step;
        enter = std::max(enter, std::min(one, other));
        leave = std::min(leave, std::max(one, other));
    }
    return std::max(0.0, leave - enter) * std::hypot(along.x, along.y);
}

class Placer {
public:
    Placer(std::span<const Point> at, std::span<const Taken> taken, double dp) : at_(at), dp_(dp) {
        for (const Taken& t : taken) {
            taken_.push_back({t.middle, {t.size.x * 0.5, t.size.y * 0.5}});
        }
        for (const Point& p : at) {
            taken_.push_back({p, {kSignSize * 0.5 * dp, kSignSize * 0.5 * dp}});
        }
    }

    // All around the steerpoint, best on the outside of its turn.
    Point beside(std::size_t i, Point size) {
        constexpr int kDirections = 24;
        const Point half{size.x * 0.5, size.y * 0.5};
        const Point outside = outside_of_turn(i);
        Box best;
        double least = std::numeric_limits<double>::max();
        for (int k = 0; k < kDirections; ++k) {
            const double angle = 2.0 * std::numbers::pi * k / kDirections;
            const Point way{std::cos(angle), std::sin(angle)};
            const Box box{plus(at_[i], {way.x * (half.x + kFromSignX * dp_),
                                        way.y * (half.y + kFromSignY * dp_)}),
                          half};
            const double cost = cost_of(box) - 4.0 * (way.x * outside.x + way.y * outside.y);
            if (cost < least) {
                least = cost;
                best = box;
            }
        }
        taken_.push_back(best);
        return best.middle;
    }

    // Beside leg i, best in its middle and above it.
    std::optional<Slanted> along(std::size_t i, Point size) {
        const Point leg = plus(at_[i + 1], at_[i], -1.0);
        const double length = std::hypot(leg.x, leg.y);
        if (length < size.x + kRoomOnLeg * dp_) {
            return std::nullopt;
        }
        double turn = std::atan2(leg.y, leg.x);
        if (std::abs(turn) > std::numbers::pi * 0.5) {
            turn -= std::copysign(std::numbers::pi, turn);
        }
        const double cos = std::cos(turn);
        const double sin = std::sin(turn);
        const Point up{sin, -cos};
        Box best;
        double least = std::numeric_limits<double>::max();
        for (const double share : {0.5, 0.44, 0.56, 0.38, 0.62, 0.32, 0.68}) {
            for (const double side : {1.0, -1.0}) {
                const Point on_leg = plus(at_[i], leg, share);
                const Box box{plus(on_leg, up, side * kFromLeg * dp_),
                              {size.x * 0.5, size.y * 0.5},
                              cos,
                              sin};
                const double cost =
                    cost_of(box) + 20.0 * std::abs(share - 0.5) + (side < 0.0 ? 1.0 : 0.0);
                if (cost < least) {
                    least = cost;
                    best = box;
                }
            }
        }
        taken_.push_back(best);
        return Slanted{best.middle, turn * kDegrees};
    }

private:
    // No direction where the route goes straight on.
    [[nodiscard]] Point outside_of_turn(std::size_t i) const {
        Point legs;
        const auto add = [&](std::size_t to) {
            const Point leg = plus(at_[to], at_[i], -1.0);
            const double length = std::hypot(leg.x, leg.y);
            if (length > 0.0) {
                legs = plus(legs, leg, 1.0 / length);
            }
        };
        if (i > 0) {
            add(i - 1);
        }
        if (i + 1 < at_.size()) {
            add(i + 1);
        }
        const double length = std::hypot(legs.x, legs.y);
        return length > 0.1 ? Point{-legs.x / length, -legs.y / length} : Point{1.0, 0.0};
    }

    [[nodiscard]] double cost_of(const Box& label) const {
        Box padded = label;
        padded.half = plus(label.half, {kPad * dp_, kPad * dp_});
        double cost = 0.0;
        for (std::size_t i = 1; i < at_.size(); ++i) {
            cost += length_inside(padded, at_[i - 1], at_[i]) / dp_ * kOnLine;
        }
        for (const Box& t : taken_) {
            // A grid of points on the label: none of what is taken is smaller than its gaps.
            for (int x = -4; x <= 4; ++x) {
                for (int y = -1; y <= 1; ++y) {
                    cost += t.has(padded.outside({padded.half.x * x / 4.0, padded.half.y * y}))
                                ? kOnLabel
                                : 0.0;
                }
            }
        }
        return cost;
    }

    std::span<const Point> at_;
    double dp_;
    std::vector<Box> taken_;
};

}  // namespace

RouteLabels place_route_labels(std::span<const Point> at, std::span<const Point> point_sizes,
                               std::span<const Point> leg_sizes, std::span<const Taken> taken,
                               double dp) {
    Placer placer{at, taken, dp};
    RouteLabels labels;
    labels.points.resize(at.size());
    labels.legs.resize(leg_sizes.size());
    for (std::size_t i = 0; i < at.size() && i < point_sizes.size(); ++i) {
        if (point_sizes[i].x > 0.0) {
            labels.points[i] = placer.beside(i, point_sizes[i]);
        }
    }
    for (std::size_t i = 0; i < leg_sizes.size() && i + 1 < at.size(); ++i) {
        if (leg_sizes[i].x > 0.0) {
            labels.legs[i] = placer.along(i, leg_sizes[i]);
        }
    }
    return labels;
}

}  // namespace viper::map
