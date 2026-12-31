// The weather as a function of place and time (game/world/include/viper/world/weather.hpp): that it
// has no state and no jumps, that each climate gives what its airfield is known for, and that
// forecasts get worse with time.
#include "../weather/statistics.hpp"
#include "test_harness.hpp"

#include <viper/sim/sun.hpp>
#include <viper/world/weather.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <string>

using namespace viper;
using namespace viper::world;

namespace {

Climate climate(const char* name) {
    return Climate::load(std::filesystem::path{VIPER_DATA_DIR} / "climate" /
                         (std::string{name} + ".csv"));
}

double january() {
    return sim::days_since_j2000(2027, 1, 10, 0.0);
}

Weather at_home(const WeatherModel& m, double days) {
    return m.at(m.climate().latitude, m.climate().longitude, days);
}

bool within(double value, double low, double high) {
    return value >= low && value <= high;
}

double speed(const std::array<double, 2>& wind) {
    return std::sqrt(wind[0] * wind[0] + wind[1] * wind[1]);
}

}  // namespace

VIPER_TEST("weather: the same seed gives the same weather in any order, another one another") {
    const WeatherModel a{climate("iceland"), 5};
    const WeatherModel b{climate("iceland"), 5};
    const WeatherModel other{climate("iceland"), 6};
    int same = 0;
    for (int i = 0; i < 40; ++i) {
        const double t = january() + 0.37 * i;
        const Weather w = at_home(a, t);
        // Asked for later times first: nothing is remembered.
        (void)at_home(b, january() + 0.37 * (40 - i));
        const Weather again = at_home(b, t);
        CHECK(w.pressure == again.pressure && w.rain == again.rain &&
              w.low.cover == again.low.cover);
        same += std::abs(w.pressure - at_home(other, t).pressure) < 1.0 ? 1 : 0;
    }
    CHECK(same < 12);
}

VIPER_TEST("weather: nothing jumps from one minute to the next, or a few hundred metres on") {
    for (const char* name : {"nevada", "iceland"}) {
        const WeatherModel m{climate(name), 11};
        const Climate& c = m.climate();
        for (const double season : {0.0, 180.0}) {
            Weather last = at_home(m, january() + season);
            for (int minute = 1; minute < 60 * 24 * 12; minute += 1) {
                const double t = january() + season + minute / 1440.0;
                const Weather w = at_home(m, t);
                CHECK(std::abs(w.pressure - last.pressure) < 0.15);
                // In the first drops of a shower it gets cooler quickly.
                CHECK(std::abs(w.temperature - last.temperature) < 1.2);
                CHECK(std::abs(w.wind[0] - last.wind[0]) < 0.5 &&
                      std::abs(w.wind[1] - last.wind[1]) < 0.5);
                CHECK(std::abs(w.low.cover - last.low.cover) < 0.15);
                CHECK(std::abs(w.middle.cover - last.middle.cover) < 0.05);
                CHECK(std::abs(w.high.cover - last.high.cover) < 0.05);
                // Nor do the heights, where one sees them.
                for (const auto of : {&Weather::low, &Weather::middle}) {
                    const CloudLayer& now = w.*of;
                    const CloudLayer& before = last.*of;
                    if (std::min(now.cover, before.cover) > 0.02) {
                        CHECK(std::abs(now.base - before.base) < 150.0);
                        CHECK(std::abs(now.heaped - before.heaped) < 0.15);
                        CHECK(now.base < 8000.0 && now.top < 20000.0);
                    }
                }
                CHECK(std::abs(std::sqrt(w.rain) - std::sqrt(last.rain)) < 0.6);
                if (minute % 60 == 0) {
                    const Weather near = m.at(c.latitude + 0.003, c.longitude, t);
                    CHECK(std::abs(w.pressure - near.pressure) < 0.1);
                    CHECK(std::abs(w.low.cover - near.low.cover) < 0.10);
                }
                last = w;
            }
        }
    }
}

VIPER_TEST("weather: ten years at Nellis and at Keflavik are like the places") {
    const auto nevada =
        weather_records(WeatherModel{climate("nevada"), 1}, january() - 40.0, 10, 2.0);
    const auto iceland =
        weather_records(WeatherModel{climate("iceland"), 1}, january() - 40.0, 10, 2.0);
    const auto& winter = nevada[0];
    const auto& summer = nevada[2];
    const auto& year = nevada[4];
    const auto share = [](double of, const WeatherRecord& r) { return of / r.hours; };
    // A desert: hot summers, clear skies, little rain, storms in summer, hardly ever instrument
    // weather.
    CHECK(within(share(winter.temperature, winter), 7.0, 12.0));
    CHECK(within(share(summer.temperature, summer), 30.0, 35.5));
    CHECK(within(year.rain / 10.0, 70.0, 200.0));
    CHECK(within(year.rain_days / 10.0, 18.0, 45.0));
    CHECK(within(year.thunder_days / 10.0, 8.0, 28.0));
    CHECK(summer.thunder_days > 0.5 * year.thunder_days);
    CHECK(share(year.clear, year) > 0.40);
    CHECK(share(year.instruments, year) < 0.015);
    CHECK(within(share(year.wind, year), 2.5, 5.0));
    // An island in the storm track.
    const auto& north = iceland[4];
    CHECK(within(share(iceland[0].temperature, iceland[0]), -1.5, 2.0));
    CHECK(within(share(iceland[2].temperature, iceland[2]), 8.5, 12.0));
    CHECK(within(north.rain / 10.0, 900.0, 1900.0));
    CHECK(within(north.rain_days / 10.0, 180.0, 260.0));
    CHECK(north.thunder_days / 10.0 < 4.0);
    CHECK(share(north.cloudiness, north) > 0.65);
    CHECK(within(share(north.low_ceiling, north), 0.35, 0.62));
    CHECK(within(share(north.instruments, north), 0.07, 0.20));
    CHECK(share(iceland[0].wind, iceland[0]) > 1.3 * share(iceland[2].wind, iceland[2]));
    CHECK(north.gust > 28.0);
}

VIPER_TEST("weather: a cold front brings rain, then colder air, and turns the wind to the right") {
    const WeatherModel m{climate("iceland"), 3};
    const Climate& c = m.climate();
    const double across = 111.2 * std::cos(c.latitude * std::numbers::pi / 180.0);
    int fronts = 0;
    double colder = 0.0;
    double rain_on = 0.0;
    double rain_after = 0.0;
    int to_the_right = 0;
    double last = -1.0;
    for (int hour = 0; hour < 24 * 500; hour += 1) {
        const double t = january() + hour / 24.0;
        bool on_it = false;
        for (const WeatherModel::Front& f : m.fronts(t)) {
            for (const auto& p : f.line) {
                const double east = (p[1] - c.longitude) * across;
                const double north = (p[0] - c.latitude) * 111.2;
                on_it = on_it || (f.kind == WeatherModel::Front::Kind::Cold && f.strength > 0.6 &&
                                  east * east + north * north < 35.0 * 35.0);
            }
        }
        if (!on_it || t - last < 1.0) {
            continue;
        }
        last = t;
        ++fronts;
        const Weather before = at_home(m, t - 2.0 / 24.0);
        const Weather after = at_home(m, t + 2.0 / 24.0);
        colder += before.temperature - at_home(m, t + 8.0 / 24.0).temperature;
        rain_on += at_home(m, t + 0.5 / 24.0).rain;
        rain_after += at_home(m, t + 8.0 / 24.0).rain;
        to_the_right +=
            before.wind[0] * after.wind[1] - before.wind[1] * after.wind[0] < 0.0 ? 1 : 0;
    }
    CHECK(fronts > 25);
    CHECK(colder > 2.5 * fronts);
    CHECK(rain_on > 3.0 * rain_after);
    CHECK(to_the_right > 0.75 * fronts);
}

VIPER_TEST("weather: in the desert storms come in the afternoon and are gone by morning") {
    const WeatherModel m{climate("nevada"), 9};
    std::array<double, 24> storms{};
    for (int day = 0; day < 60 * 8; ++day) {
        const double summer = sim::days_since_j2000(2027 + day / 60, 7, 1, 0.0) + day % 60;
        for (int hour = 0; hour < 24; ++hour) {
            // Local time is some 7.7 hours behind.
            storms[static_cast<std::size_t>((hour + 16) % 24)] +=
                at_home(m, summer + hour / 24.0).showers;
        }
    }
    const double afternoon = storms[14] + storms[15] + storms[16] + storms[17];
    const double morning = storms[5] + storms[6] + storms[7] + storms[8];
    CHECK(afternoon > 4.0 * morning);
}

VIPER_TEST("weather: a forecast is right at first, and the farther ahead the less it knows") {
    const WeatherModel m{climate("iceland"), 21};
    const Climate& c = m.climate();
    std::array<double, 4> wrong{};
    constexpr std::array<double, 4> kAhead{0.0, 0.25, 1.0, 3.0};  // days
    constexpr int kMade = 150;
    for (int i = 0; i < kMade; ++i) {
        const double issued = january() + 1.7 * i;
        for (std::size_t k = 0; k < kAhead.size(); ++k) {
            const Weather said = m.expected(issued, c.latitude, c.longitude, issued + kAhead[k]);
            wrong[k] += std::abs(said.pressure - at_home(m, issued + kAhead[k]).pressure) / kMade;
        }
    }
    CHECK(wrong[0] < 1e-9);
    CHECK(wrong[1] < 2.0);
    CHECK(wrong[1] < wrong[2] && wrong[2] < wrong[3]);
    CHECK(within(wrong[2], 1.0, 7.0));
}

VIPER_TEST("weather: a livelier campaign has more of it, in the same climate") {
    const Climate c = climate("nevada");
    double last = 0.0;
    for (const double lively : {0.5, 1.0, 2.0}) {
        const auto years = weather_records(WeatherModel{c, 4, lively}, january() - 40.0, 5, 3.0);
        CHECK(years[4].rain_days > 1.3 * last);
        last = years[4].rain_days;
    }
}

VIPER_TEST("weather: wind grows from the ground up, and a missing row is told by name") {
    const WeatherModel m{climate("nevada"), 2};
    const Weather w = at_home(m, january());
    CHECK(w.wind_at(0.0) == w.wind);
    CHECK(std::abs(speed(w.wind_at(10000.0)) - speed(w.aloft)) < 1e-6);
    CHECK(w.gusts >= speed(w.wind));
    const std::filesystem::path broken =
        std::filesystem::temp_directory_path() / "viper_test_climate.csv";
    std::ofstream(broken) << "key,winter,spring,summer,autumn\nlatitude,1,,,\n";
    std::string said;
    try {
        (void)Climate::load(broken);
    } catch (const std::exception& e) {
        said = e.what();
    }
    std::filesystem::remove(broken);
    CHECK(said.find("longitude") != std::string::npos);
}

VIPER_TEST("weather: small towers half way up are a sign of storms, and gone in the afternoon") {
    const auto hours = [](const char* climate, int first_day, int days, int from, int to) {
        const world::WeatherModel model{
            world::Climate::load(std::string{VIPER_DATA_DIR} + "/climate/" + climate), 1};
        const world::Climate& c = model.climate();
        int many = 0;
        for (int day = first_day; day < first_day + days; ++day) {
            for (int hour = from; hour < to; ++hour) {
                const world::Weather w =
                    model.at(c.latitude, c.longitude, 9496.5 + day + hour / 24.0);
                many += w.middle.cover > 0.06 && w.middle.heaped > 0.5 ? 1 : 0;
            }
        }
        return many;
    };
    // Days from 1 January 2026. Over Nevada 13 UTC is before sunrise, 23 UTC the afternoon.
    const int mornings = hours("nevada.csv", 181, 60, 11, 15);
    CHECK(mornings > 10 && mornings < 100);
    CHECK(hours("nevada.csv", 181, 60, 21, 25) < mornings / 3);
    CHECK(hours("nevada.csv", 0, 60, 11, 15) == 0);
}
