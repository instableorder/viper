// viper_weather: looks at a weather model (game/world/include/viper/world/weather.hpp) without the
// game.
//
//   viper_weather CLIMATE.csv --years N [--seed S] [--lively X]
//       what N years of it are like at its airfield, by season
//   viper_weather CLIMATE.csv --map OUT.json --from YYYY-MM-DDTHH:MM --hours N [--seed S] [--lively
//   X]
//       fields for a map that can be moved through time (tools/weather/map.py)
//   viper_weather CLIMATE.csv --at LAT,LON --from YYYY-MM-DDTHH:MM --hours N [--every H]
//   [--forecast] [--seed S] [--lively X]
//       reports from a place, in the form airfields use; --forecast: as they are expected at the
//       first hour
#include "statistics.hpp"

#include <viper/sim/console.hpp>
#include <viper/sim/sun.hpp>

#include <cstdint>
#include <cstdio>
#include <exception>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

namespace {

using namespace viper;
using world::Weather;
using world::WeatherModel;

void print_years(const WeatherModel& model, int years) {
    const auto all =
        world::weather_records(model, sim::days_since_j2000(2020, 12, 1, 0.0), years, 1.0);
    const auto row = [&](const char* what, auto value) {
        std::printf("%-34s", what);
        for (const world::WeatherRecord& r : all) {
            std::printf(" %8.1f", value(r));
        }
        std::printf("\n");
    };
    using R = world::WeatherRecord;
    const double n = years;
    std::printf("%-34s %8s %8s %8s %8s %8s\n", "", "winter", "spring", "summer", "autumn", "year");
    row("temperature, degC", [](const R& r) { return r.temperature / r.hours; });
    row("  warmest of the day", [](const R& r) { return r.warmest / r.days; });
    row("  coldest of the day", [](const R& r) { return r.coldest / r.days; });
    row("sky covered, %", [](const R& r) { return 100.0 * r.cloudiness / r.hours; });
    row("  hours clear, %", [](const R& r) { return 100.0 * r.clear / r.hours; });
    row("  hours overcast, %", [](const R& r) { return 100.0 * r.overcast / r.hours; });
    row("ceiling under 3000 ft, % of hours",
        [](const R& r) { return 100.0 * r.low_ceiling / r.hours; });
    row("instrument weather, % of hours",
        [](const R& r) { return 100.0 * r.instruments / r.hours; });
    row("fog, % of hours", [](const R& r) { return 100.0 * r.fog / r.hours; });
    row("rain, mm", [n](const R& r) { return r.rain / n; });
    row("  days with any", [n](const R& r) { return r.rain_days / n; });
    row("  % of hours", [](const R& r) { return 100.0 * r.rain_hours / r.hours; });
    row("days with thunder", [n](const R& r) { return r.thunder_days / n; });
    row("wind, m/s", [](const R& r) { return r.wind / r.hours; });
    row("  over 25 kt, % of hours", [](const R& r) { return 100.0 * r.windy / r.hours; });
    row("  strongest gust", [](const R& r) { return r.gust; });
    row("pressure, hPa", [](const R& r) { return r.pressure / r.hours; });
    row("  spread", [](const R& r) {
        const double mean = r.pressure / r.hours;
        return std::sqrt(std::max(r.pressure_square / r.hours - mean * mean, 0.0));
    });
}

// Numbers as two hex digits each, from `low` to `high`.
void put(std::string& out, double value, double low, double high) {
    constexpr char kHex[] = "0123456789abcdef";
    const auto v = static_cast<unsigned>(
        std::lround(255.0 * std::clamp((value - low) / (high - low), 0.0, 1.0)));
    out += kHex[v >> 4U];
    out += kHex[v & 15U];
}

bool write_map(const WeatherModel& model, double from, int hours, const std::string& path) {
    std::ofstream file(path);
    const world::Climate& c = model.climate();
    file << "{\"latitude\":" << c.latitude << ",\"longitude\":" << c.longitude
         << ",\"elevation\":" << c.elevation << ",\"from\":" << std::to_string(from)
         << ",\"hours\":" << hours << ",\"views\":[";
    const double across = 111.2 * std::cos(c.latitude * 0.017453292519943295);
    // All around, and the theatre close by.
    constexpr int kSide = 48;
    bool first = true;
    for (const double wide : {1500.0, 330.0}) {
        file << (first ? "" : ",") << "{\"km\":" << wide << ",\"side\":" << kSide << ",\"steps\":[";
        first = false;
        for (int h = 0; h <= hours; ++h) {
            std::string low, middle, high, heaped, rain, storm, sight, pressure, east, north;
            for (int j = 0; j < kSide; ++j) {
                for (int i = 0; i < kSide; ++i) {
                    const double x = ((i + 0.5) / kSide - 0.5) * wide;
                    const double y = (0.5 - (j + 0.5) / kSide) * wide;
                    const Weather w =
                        model.at(c.latitude + y / 111.2, c.longitude + x / across, from + h / 24.0);
                    put(low, w.low.cover, 0.0, 1.0);
                    put(middle, w.middle.cover, 0.0, 1.0);
                    put(high, w.high.cover, 0.0, 1.0);
                    put(heaped, w.low.heaped, 0.0, 1.0);
                    put(rain, std::sqrt(w.rain), 0.0, 6.0);
                    put(storm, w.storm, 0.0, 1.0);
                    put(sight, std::log(w.sight), std::log(0.2), std::log(200.0));
                    if (i % 4 == 0 && j % 4 == 0) {
                        put(pressure, w.pressure, 940.0, 1050.0);
                        put(east, w.wind[0], -40.0, 40.0);
                        put(north, w.wind[1], -40.0, 40.0);
                    }
                }
            }
            file << (h == 0 ? "" : ",") << "[\"" << low << "\",\"" << middle << "\",\"" << high
                 << "\",\"" << heaped << "\",\"" << rain << "\",\"" << storm << "\",\"" << sight
                 << "\",\"" << pressure << "\",\"" << east << "\",\"" << north << "\"]";
        }
        file << "]}";
    }
    file << "],\"fronts\":[";
    for (int h = 0; h <= hours; ++h) {
        file << (h == 0 ? "[" : ",[");
        bool any = false;
        for (const WeatherModel::Front& f : model.fronts(from + h / 24.0)) {
            file << (any ? "," : "") << "[" << static_cast<int>(f.kind) << "," << f.strength;
            for (const auto& p : f.line) {
                file << "," << (p[1] - c.longitude) * across << "," << (p[0] - c.latitude) * 111.2;
            }
            file << "]";
            any = true;
        }
        file << "]";
    }
    // At the airfield, every hour: as it comes, and as a forecast of the first hour has it.
    for (const char* kind : {"airfield", "forecast"}) {
        file << "],\"" << kind << "\":[";
        for (int h = 0; h <= hours; ++h) {
            const double t = from + h / 24.0;
            const Weather w = kind[0] == 'a' ? model.at(c.latitude, c.longitude, t)
                                             : model.expected(from, c.latitude, c.longitude, t);
            file << (h == 0 ? "" : ",") << "[" << w.low.cover << "," << w.low.base << ","
                 << w.low.top << "," << w.low.heaped << "," << w.middle.cover << ","
                 << w.middle.base << "," << w.high.cover << "," << w.high.base << "," << w.rain
                 << "," << w.showers << "," << w.storm << "," << w.sight << "," << w.pressure << ","
                 << w.temperature << "," << w.dew_point << "," << w.wind[0] << "," << w.wind[1]
                 << "," << w.gusts << "]";
        }
    }
    file << "]}\n";
    return file.good();
}

// As an airfield reports it: wind from where and how fast (kt), visibility (statute miles), layers
// of cloud and their height over the ground in hundreds of feet, temperature and dew point,
// pressure (inHg), and what falls.
void print_report(const Weather& w, double ground, double days) {
    constexpr double kFeet = 3.28084;
    constexpr double kKnots = 1.94384;
    const double speed = std::hypot(w.wind[0], w.wind[1]) * kKnots;
    double from = std::atan2(-w.wind[0], -w.wind[1]) * 57.29577951308232;
    from += from < 0.0 ? 360.0 : 0.0;
    const double hour = (days - std::floor(days - 0.5) - 0.5) * 24.0;
    std::printf("%05.2fZ  %03.0f%02.0f", hour, from, speed);
    std::printf(w.gusts * kKnots > speed + 9.0 ? "G%02.0fKT" : "KT   ", w.gusts * kKnots);
    const double miles = w.sight / 1.609344;
    std::printf(miles >= 10.0 ? "  10SM" : miles >= 3.0 ? "  %2.0fSM" : "%4.1fSM", miles);
    const auto layer = [&](const world::CloudLayer& c) {
        if (c.cover < 0.06) {
            std::printf("%10s", "");
            return;
        }
        const char* much = c.cover < 0.3    ? "FEW"
                           : c.cover < 0.56 ? "SCT"
                           : c.cover < 0.93 ? "BKN"
                                            : "OVC";
        std::printf("  %s%03.0f%s", much, std::max(c.base - ground, 0.0) * kFeet / 100.0,
                    c.heaped > 0.6 && c.top - c.base > 4000.0 ? "CB"
                    : &c == &w.middle && c.heaped > 0.5       ? "TC"  // small towers half way up
                                                              : "  ");
    };
    layer(w.low);
    layer(w.middle);
    layer(w.high);
    std::printf("  %3.0f/%-3.0f A%5.2f  %s%s\n", w.temperature, w.dew_point, w.pressure * 0.02953,
                w.storm > 0.3  ? "TS "
                : w.rain > 0.1 ? (w.rain > 4.0   ? "+"
                                  : w.rain < 0.8 ? "-"
                                                 : "")
                               : "",
                w.rain <= 0.1         ? ""
                : w.temperature < 0.8 ? "SN"
                                      : "RA");
}

}  // namespace

int main(int argc, char** argv) {
    const std::vector<std::string_view> args(argv + 1, argv + argc);
    std::string climate;
    std::string map;
    double from = sim::days_since_j2000(2026, 1, 10, 0.0);
    double seed = 1.0;
    double lively = 1.0;
    double years = 0.0;
    double hours = 168.0;
    double every = 1.0;
    double latitude = 0.0;
    double longitude = 0.0;
    bool report = false;
    bool forecast = false;
    bool ok = !args.empty();
    for (std::size_t i = 0; ok && i < args.size(); ++i) {
        const std::string_view a = args[i];
        const std::string_view v = i + 1 < args.size() ? args[i + 1] : std::string_view{};
        if (a == "--map") {
            map = v;
        } else if (a == "--from") {
            const auto d = sim::parse_utc_days(v);
            ok = d.has_value();
            from = d.value_or(from);
        } else if (a == "--at") {
            const std::size_t comma = v.find(',');
            report = ok = comma != std::string_view::npos &&
                          sim::parse_double(v.substr(0, comma), latitude) &&
                          sim::parse_double(v.substr(comma + 1), longitude);
        } else if (a == "--every") {
            ok = sim::parse_double(v, every) && every > 0.0;
        } else if (a == "--forecast") {
            forecast = true;
            continue;
        } else if (a == "--seed" || a == "--lively" || a == "--years" || a == "--hours") {
            ok = sim::parse_double(v, a == "--seed"     ? seed
                                      : a == "--lively" ? lively
                                      : a == "--years"  ? years
                                                        : hours);
        } else {
            ok = climate.empty();
            climate = a;
            continue;
        }
        ++i;
    }
    if (!ok || climate.empty() || (years <= 0.0 && map.empty() && !report)) {
        std::fprintf(stderr,
                     "usage: viper_weather CLIMATE.csv --years N | --map OUT.json --from UTC "
                     "--hours N | --at LAT,LON --from UTC --hours N\n");
        return 2;
    }
    try {
        const WeatherModel model{world::Climate::load(climate), static_cast<std::uint64_t>(seed),
                                 lively};
        if (years > 0.0) {
            print_years(model, static_cast<int>(years));
        }
        const int reports = report ? static_cast<int>(hours / every) + 1 : 0;
        for (int i = 0; i < reports; ++i) {
            const double h = every * i;
            const double days = from + h / 24.0;
            print_report(forecast ? model.expected(from, latitude, longitude, days)
                                  : model.at(latitude, longitude, days),
                         model.climate().elevation, days);
        }
        return map.empty() || write_map(model, from, static_cast<int>(hours), map) ? 0 : 1;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
}
