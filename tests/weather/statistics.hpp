// What years of a weather model look like at the airfield its climate is of, as an airfield's
// records tell it.
#pragma once

#include <viper/world/weather.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <string_view>

namespace viper::world {

struct WeatherRecord {
    double hours = 0.0;
    double days = 0.0;
    // Sums over the hours; divide by them.
    double temperature = 0.0;
    double cloudiness = 0.0;  // share of the sky, all layers
    double wind = 0.0;
    double pressure = 0.0;
    double pressure_square = 0.0;
    // Hours with
    double clear = 0.0;        // at most a quarter of the sky
    double overcast = 0.0;     // more than seven eighths
    double low_ceiling = 0.0;  // under 3000 ft
    double instruments = 0.0;  // under 1000 ft, or less than 5 km to see
    double fog = 0.0;          // less than 1 km to see
    double windy = 0.0;        // over 25 kt
    double rain_hours = 0.0;
    // Sums over the days.
    double warmest = 0.0;  // of each day
    double coldest = 0.0;
    double rain = 0.0;  // mm
    double rain_days = 0.0;
    double thunder_days = 0.0;
    double gust = 0.0;  // the strongest of all

    void add(const WeatherRecord& o) {
        for (auto m :
             {&WeatherRecord::hours, &WeatherRecord::days, &WeatherRecord::temperature,
              &WeatherRecord::cloudiness, &WeatherRecord::wind, &WeatherRecord::pressure,
              &WeatherRecord::pressure_square, &WeatherRecord::clear, &WeatherRecord::overcast,
              &WeatherRecord::low_ceiling, &WeatherRecord::instruments, &WeatherRecord::fog,
              &WeatherRecord::windy, &WeatherRecord::rain_hours, &WeatherRecord::warmest,
              &WeatherRecord::coldest, &WeatherRecord::rain, &WeatherRecord::rain_days,
              &WeatherRecord::thunder_days}) {
            this->*m += o.*m;
        }
        gust = std::max(gust, o.gust);
    }
};

// By season: winter (December to February), spring, summer, autumn, and all of the year. `from`:
// the first day, about the first of December (UTC days since J2000.0); `step`: hours between two
// looks.
inline std::array<WeatherRecord, 5> weather_records(const WeatherModel& model, double from,
                                                    int years, double step) {
    std::array<WeatherRecord, 5> all{};
    const Climate& c = model.climate();
    constexpr double kQuarter = 91.31;
    const int looks = static_cast<int>(24.0 / step);
    for (int day = 0; day < static_cast<int>(365.2425 * years); ++day) {
        WeatherRecord r;
        r.days = 1.0;
        r.warmest = -99.0;
        r.coldest = 99.0;
        // Days begin at midnight there.
        const double begins = std::floor(from) + 0.5 + day - c.longitude / 360.0;
        for (int i = 0; i < looks; ++i) {
            const Weather w = model.at(c.latitude, c.longitude, begins + i * step / 24.0);
            const double wind = std::sqrt(w.wind[0] * w.wind[0] + w.wind[1] * w.wind[1]);
            const double open = (1.0 - w.low.cover) * (1.0 - w.middle.cover) * (1.0 - w.high.cover);
            const double ceiling = w.ceiling() - c.elevation;
            r.hours += step;
            r.temperature += step * w.temperature;
            r.cloudiness += step * (1.0 - open);
            r.wind += step * wind;
            r.pressure += step * w.pressure;
            r.pressure_square += step * w.pressure * w.pressure;
            r.clear += open >= 0.75 ? step : 0.0;
            r.overcast += open < 0.125 ? step : 0.0;
            r.low_ceiling += ceiling < 914.0 ? step : 0.0;
            r.instruments += ceiling < 305.0 || w.sight < 5.0 ? step : 0.0;
            r.fog += w.sight < 1.0 ? step : 0.0;
            r.windy += wind > 12.9 ? step : 0.0;
            r.rain_hours += w.rain > 0.1 ? step : 0.0;
            r.rain += step * w.rain;
            r.thunder_days = w.storm > 0.1 ? 1.0 : r.thunder_days;
            r.warmest = std::max(r.warmest, w.temperature);
            r.coldest = std::min(r.coldest, w.temperature);
            r.gust = std::max(r.gust, w.gusts);
        }
        r.rain_days = r.rain > 0.25 ? 1.0 : 0.0;
        const double of_year = std::fmod(static_cast<double>(day), 365.2425);
        all[std::min(static_cast<std::size_t>(of_year / kQuarter), std::size_t{3})].add(r);
        all[4].add(r);
    }
    return all;
}

}  // namespace viper::world
