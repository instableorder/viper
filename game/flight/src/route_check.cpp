#include <viper/flight/route_check.hpp>
#include <viper/fm/f16_stores.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <optional>
#include <string_view>
#include <utility>

namespace viper::flight {

namespace {

constexpr double kFoot = 0.3048;          // m
constexpr double kMile = 1852.0;          // m
constexpr double kKnot = kMile / 3600.0;  // m/s
constexpr double kDegree = std::numbers::pi / 180.0;

// The order from good to bad.
fm::Needs worse(fm::Needs a, fm::Needs b) {
    return std::max(a, b);
}

class Checker {
public:
    Checker(const mission::Route& route, const mission::Timetable& table, const Spawn& spawn,
            std::shared_ptr<const fm::F16Data> jet)
        : route_(route), table_(table), spawn_(spawn), jet_(std::move(jet), spawn.loadout) {}

    // Leg i at this speed over the ground: at both of its ends, the worse one counts.
    fm::Needs needs(std::size_t i, double knots) {
        const mission::Way& way = table_.legs[i].way;
        if (way.distance_nm <= 0.0) {
            return fm::Needs::Military;
        }
        const double low = route_[i].altitude_ft * kFoot;
        const double high = route_[i + 1].altitude_ft * kFoot;
        const double against =
            spawn_.wind_kt * std::cos((spawn_.wind_from_deg - way.course_deg) * kDegree);
        const double across =
            spawn_.wind_kt * std::sin((spawn_.wind_from_deg - way.course_deg) * kDegree);
        const double airspeed = std::hypot(knots + against, across) * kKnot;
        const double rises = (high - low) / (way.distance_nm * kMile) * knots * kKnot;  // m/s
        const double climb = std::asin(std::clamp(rises / airspeed, -1.0, 1.0));
        return worse(jet_.needs(low, airspeed, climb), jet_.needs(high, airspeed, climb));
    }

    // The fastest that takes no more than this, knots over the ground. Nothing if it takes more
    // at any speed.
    std::optional<double> fastest(std::size_t i, fm::Needs with) {
        double good = 350.0;
        double bad = 1400.0;
        if (needs(i, good) > with) {
            return std::nullopt;
        }
        while (bad - good > 2.0) {
            const double middle = 0.5 * (good + bad);
            (needs(i, middle) <= with ? good : bad) = middle;
        }
        return good;
    }

    // When one can be at the end of a span, seconds since the beginning of the route.
    std::optional<double> earliest(const mission::Span& span, fm::Needs with) {
        double arrival = span.first > 0 ? table_.legs[span.first - 1].arrival_s : 0.0;
        for (std::size_t i = span.first; i <= span.last; ++i) {
            const std::optional<double> knots =
                route_[i + 1].speed_kt ? route_[i + 1].speed_kt : fastest(i, with);
            if (!knots) {
                return std::nullopt;
            }
            arrival += table_.legs[i].way.distance_nm / *knots * 3600.0;
        }
        return arrival;
    }

private:
    const mission::Route& route_;
    const mission::Timetable& table_;
    const Spawn& spawn_;
    fm::LevelSpeed jet_;
};

std::string minutes_text(double seconds) {
    const auto s = static_cast<int>(std::lround(std::abs(seconds)));
    return std::format("{}:{:02}", s / 60, s % 60);
}

std::string_view problem_text(fm::Needs needs) {
    switch (needs) {
        case fm::Needs::Military: break;
        case fm::Needs::Afterburner: return "takes afterburner";
        case fm::Needs::TooFast: return "is too fast, even with afterburner";
        case fm::Needs::TooSlow: return "is too slow to fly";
        case fm::Needs::TooSteep: return "is too fast for so steep a way";
    }
    return "is good";
}

}  // namespace

double seconds_of_day(const Spawn& spawn) noexcept {
    const double days = spawn.epoch_days + 0.5;  // the epoch counts from noon
    return std::round((days - std::floor(days)) * 86'400.0);
}

mission::Flight conditions(const Spawn& spawn) {
    return {.takeoff_s = static_cast<int>(seconds_of_day(spawn)),
            .wind = mission::Wind{spawn.wind_from_deg, spawn.wind_kt},
            .stores = fm::format_loadout(spawn.loadout)};
}

std::string set_conditions(Spawn& spawn, const mission::Flight& flight) {
    if (flight.stores) {
        const auto loadout = fm::parse_loadout(*flight.stores);
        if (!loadout) {
            return std::format("'{}' are no stores for stations 1 to 9", *flight.stores);
        }
        spawn.loadout = *loadout;
    }
    if (flight.wind) {
        spawn.wind_from_deg = flight.wind->from_deg;
        spawn.wind_kt = flight.wind->knots;
    }
    if (flight.takeoff_s) {
        spawn.epoch_days += (*flight.takeoff_s - seconds_of_day(spawn)) / 86'400.0;
    }
    return "";
}

RouteCheck check_route(const mission::Route& route, const Spawn& spawn,
                       std::shared_ptr<const fm::F16Data> jet) {
    const double begin_s = seconds_of_day(spawn);
    RouteCheck check;
    check.table = mission::timetable(route, begin_s);
    const std::vector<mission::Leg>& legs = check.table.legs;
    Checker checker{route, check.table, spawn, std::move(jet)};
    for (std::size_t i = 0; i < legs.size(); ++i) {
        fm::Needs needs = checker.needs(i, legs[i].speed_kt);
        if (needs == fm::Needs::TooSlow && i + 1 == legs.size()) {
            needs = fm::Needs::Military;  // one lands there
        }
        check.needs.push_back(needs);
    }

    // Neighbours with the same speed and the same problem get one remark.
    for (std::size_t i = 0; i < legs.size();) {
        std::size_t end = i + 1;
        while (end < legs.size() && check.needs[end] == check.needs[i] &&
               std::abs(legs[end].speed_kt - legs[i].speed_kt) < 0.5) {
            ++end;
        }
        if (check.needs[i] != fm::Needs::Military) {
            check.remarks.push_back({check.needs[i] != fm::Needs::Afterburner,
                                     std::format("{} to {}: {:.0f} knots {}", i + 1, end + 1,
                                                 legs[i].speed_kt, problem_text(check.needs[i]))});
        }
        i = end;
    }

    for (const mission::Span& span : check.table.spans) {
        const std::size_t steerpoint = span.last + 2;
        const bool missed = std::abs(span.late_s) >= 1.0;
        if (missed) {
            check.remarks.push_back(
                {true, std::format("{} is reached {} too {}", steerpoint, minutes_text(span.late_s),
                                   span.late_s > 0.0 ? "late" : "early")});
        }
        const bool too_fast = std::any_of(
            check.needs.begin() + static_cast<std::ptrdiff_t>(span.first),
            check.needs.begin() + static_cast<std::ptrdiff_t>(span.last) + 1,
            [](fm::Needs n) { return n == fm::Needs::TooFast || n == fm::Needs::TooSteep; });
        if (!span.shared || (!too_fast && !missed)) {
            continue;
        }
        const auto when = [&](fm::Needs with) {
            const std::optional<double> s = checker.earliest(span, with);
            return s ? mission::clock_text(begin_s + std::ceil(*s)) : std::string{"never"};
        };
        check.remarks.push_back(
            {false,
             std::format("the earliest at {}: {} on military power, {} with "
                         "afterburner",
                         steerpoint, when(fm::Needs::Military), when(fm::Needs::Afterburner))});
    }
    return check;
}

}  // namespace viper::flight
