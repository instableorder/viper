// What the weather of a theatre looks like: the numbers of the renderer's clouds
// (render/clouds_weather.hpp, Weather::around) from the weather model (world/weather.hpp), for
// every place around the aircraft.
#pragma once

#include <viper/render/clouds_weather.hpp>
#include <viper/sim/vec.hpp>
#include <viper/world/weather.hpp>

#include <array>
#include <filesystem>
#include <future>
#include <optional>
#include <vector>

namespace viper::render {
class Renderer;
}

namespace viper::app {

// The sky over a theatre of that climate: how high it begins, and what is the same everywhere.
[[nodiscard]] render::clouds::Weather sky_of(const world::Climate& climate) noexcept;

// What clouds are like where the weather is like that. `base_m`: that of the sky.
[[nodiscard]] render::clouds::Place place_of(const world::Weather& weather, double base_m) noexcept;

// Where there are no clouds they have no height, and from a place with some to one without they
// would sink to the ground. So a place without gets the height of those next to it. `places`: the
// map of a sky, as render::clouds::places.
[[nodiscard]] std::vector<render::clouds::Place> with_heights(
    std::vector<render::clouds::Place> places);

// For the map of the sky (render::clouds::places) around the place `x`, `y` in the field (m), which
// the wind has carried by `drift`; `away`: WeatherSky. Takes some tenths of a second.
[[nodiscard]] std::vector<render::clouds::Place> places_around(const world::WeatherModel& model,
                                                               double x, double y, double days,
                                                               double base_m,
                                                               const std::array<double, 2>& drift,
                                                               const std::array<double, 2>& away);

// Of the climates in a folder that of the airfield closest to a place (degrees). Throws
// std::runtime_error if there is none.
[[nodiscard]] world::Climate climate_near(const std::filesystem::path& folder, double latitude,
                                          double longitude);

// Keeps the sky as the weather says while time goes on and the aircraft flies.
class WeatherSky {
public:
    // `away`: how far north and east (degrees) of the places flown over the weather is taken from,
    // for a climate that belongs elsewhere, and `lower`: by how much its airfield lies lower than
    // the one there (m).
    explicit WeatherSky(const world::WeatherModel& model, std::array<double, 2> away = {},
                        double lower = 0.0);

    // Between two frames. `eye`: ECEF, `days`: UTC days since J2000.0. After a jump in time or
    // place all clouds are made anew, which is a hitch; else the weather to come is worked out
    // beside the game. False (logged) if the GPU cannot take the sky.
    [[nodiscard]] bool update(render::Renderer& renderer, const sim::Vec3& eye, double days);

    // How far the wind has carried the clouds over the ground (render::Scene::cloud_drift): always
    // the same way in a theatre, as the
    // showers of the weather model go, so that it only hangs on the time.
    [[nodiscard]] std::array<double, 2> drift(double days) const noexcept;

    [[nodiscard]] const world::WeatherModel& model() const noexcept { return model_; }

private:
    struct Map {
        double x = 0.0;
        double y = 0.0;
        double days = 0.0;
    };
    world::WeatherModel model_;
    std::array<double, 2> away_;
    double lower_;
    render::clouds::Weather sky_;
    std::optional<Map> made_;  // what the sky shows, or is on its way to
    Map next_;
    Map last_;  // where and when the eye was in the last frame
    std::future<std::vector<render::clouds::Place>> coming_;
};

}  // namespace viper::app
