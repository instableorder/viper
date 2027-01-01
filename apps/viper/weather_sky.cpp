#include "weather_sky.hpp"

#include <viper/core/log.hpp>
#include <viper/render/clouds.hpp>
#include <viper/render/renderer.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace viper::app {

namespace clouds = render::clouds;

namespace {

double ramp(double x, double from, double to) {
    const double t = std::clamp((x - from) / (to - from), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

}  // namespace

clouds::Weather sky_of(const world::Climate& climate) noexcept {
    clouds::Weather sky = clouds::kOfTheTheatre;
    // Under the lowest clouds there may be: fog on the airfield.
    sky.base = static_cast<float>(climate.elevation);
    return sky;
}

clouds::Place place_of(const world::Weather& w, double base_m) noexcept {
    clouds::Place p;
    const double heaped = std::clamp(w.low.heaped, 0.0, 1.0);
    const double deep = std::max(w.low.top - w.low.base, 0.0);
    // From the ground one sees the sides of cumulus, too: about twice what they cover. Where more
    // of the sky is full of them they grow together into a sheet.
    const double heaps = w.low.cover * heaped / 1.9;
    constexpr double kMostHeaps = 0.25;
    const double alone = std::min(heaps, kMostHeaps);
    // Calm sheets that are not deep and do not rain lie in flat banks.
    const double flat = w.low.cover * (1.0 - heaped);
    const double calm = (1.0 - ramp(deep, 700.0, 1200.0)) * (1.0 - ramp(w.rain, 0.02, 0.3));
    // On the way from one to the other there are both, or an overcast sky would open there.
    // Not in rain: their smooth undersides would hide the dark cloud it falls from.
    p.banks =
        static_cast<float>(flat * std::min(2.0 * calm, 1.0) * (1.0 - ramp(w.rain, 0.06, 0.12)));
    // Thick clouds that take most of the sky, and all that rain, have one dark base without holes.
    const double one_base = std::max(ramp(w.low.cover, 0.5, 0.72) * ramp(deep, 1000.0, 2500.0),
                                     ramp(w.rain, 0.01, 0.06));
    const double sheet =
        std::max({flat * std::min(2.0 * (1.0 - calm), 1.0), 1.9 * (heaps - alone), one_base});
    // If the sun has made them, towers stand on it side by side.
    const double towers = one_base * ramp(heaped, 0.2, 0.5);
    // A few of them would only be spots on flat banks.
    const double spots = 0.04 * ramp(static_cast<double>(p.banks), 0.0, 0.2);
    const float few = clouds::heaps_that_cover(static_cast<float>(std::max(alone - spots, 0.0)));
    p.heaps = std::lerp(few, 1.0F, static_cast<float>(towers));
    p.closed = clouds::sheet_that_covers(static_cast<float>(std::min(sheet, 1.0)));
    // The largest of them are some 640 m in radius, and as high as clouds_low_shapes.glsl,
    // cumulus(), makes them.
    constexpr double kTowering = 5.0;
    p.tall = static_cast<float>(
        std::lerp(std::clamp((deep / 640.0 - 0.8) / 1.9, 0.15, 1.6), kTowering, towers));
    // There has to be room for them under the top of the boxes, and for rain a mass of cloud that
    // is deep enough to be dark (Place::deep).
    // It sinks as the rain grows, not at its first drops.
    const double pours = heaped * ramp(std::sqrt(std::max(w.rain, 0.0)), 0.3, 2.4);
    const double highest = std::lerp(3800.0, 2700.0, pours);
    p.base = static_cast<float>(std::clamp(w.low.base - base_m, 60.0, highest));
    // Of heaps that have grown together only the lower part is one mass, or their heads would be
    // lost in it: a deeper and darker one where it rains.
    const double foot = std::min(deep, 500.0 + 500.0 * ramp(w.rain, 0.1, 2.0));
    const double massive = std::lerp(deep, foot, ramp(heaped, 0.05, 0.35));
    p.deep =
        clouds::sheet_that_fits(p.base, static_cast<float>(std::clamp(massive, 260.0, 3300.0)));
    p.sight = static_cast<float>(std::clamp(w.sight, 0.4, 200.0));
    p.veil = static_cast<float>(1.6 * std::clamp(w.high.cover, 0.0, 1.0));
    // Middle cloud: flocks at first, then one sheet, the deeper the less of the sky is left. It has
    // to fit under the top of the boxes. Towers reach through it: there it would only hide them.
    const double mid = std::clamp(w.middle.cover, 0.0, 1.0) * (1.0 - towers);
    p.mid_closed = clouds::sheet_that_covers(static_cast<float>(mid));
    if (mid > 0.0) {
        p.mid_base = static_cast<float>(std::clamp(w.middle.base - base_m, 400.0, 4000.0));
    }
    p.mid_towers = static_cast<float>(std::clamp(w.middle.heaped, 0.0, 1.0));
    const double sheet_deep = 170.0 + 480.0 * ramp(mid, 0.5, 1.0);
    // Also with their lobes they have to end under VIPER_BOX_CLOUDS_TOP_M.
    const double towers_deep =
        std::clamp(w.middle.top - w.middle.base, 300.0, 4500.0 - static_cast<double>(p.mid_base));
    p.mid_deep = static_cast<float>(
        std::lerp(sheet_deep, towers_deep, std::clamp(w.middle.heaped, 0.0, 1.0)));
    // Over that the cirrostratus gets so thick before rain that the sun is a pale patch.
    p.lid = static_cast<float>(4.5 * ramp(w.high.cover, 0.7, 1.0) * ramp(mid, 0.2, 0.8));
    return p;
}

std::vector<clouds::Place> with_heights(std::vector<clouds::Place> places) {
    const std::vector<clouds::Place> was = places;
    const auto lend = [&](float clouds::Place::* base, const auto& cloudy) {
        for (int j = 0; j < clouds::kPlaces; ++j) {
            for (int i = 0; i < clouds::kPlaces; ++i) {
                const auto at = [](int x, int y) {
                    constexpr int kAll = clouds::kPlaces - 1;  // the map repeats
                    return static_cast<std::size_t>(y & kAll) * clouds::kPlaces +
                           static_cast<std::size_t>(x & kAll);
                };
                if (cloudy(was[at(i, j)])) {
                    continue;
                }
                float sum = 0.0F;
                float many = 0.0F;
                for (int k = 0; k < 9; ++k) {
                    const clouds::Place& next = was[at(i + k % 3 - 1, j + k / 3 - 1)];
                    if (cloudy(next)) {
                        sum += next.*base;
                        many += 1.0F;
                    }
                }
                if (many > 0.0F) {
                    places[at(i, j)].*base = sum / many;
                }
            }
        }
    };
    lend(&clouds::Place::base, [](const clouds::Place& p) {
        return p.heaps > 0.0F || p.closed > 0.0F || p.banks > 0.0F;
    });
    // Nor do towers turn into a sheet there.
    for (float clouds::Place::* of :
         {&clouds::Place::mid_base, &clouds::Place::mid_deep, &clouds::Place::mid_towers}) {
        lend(of, [](const clouds::Place& p) { return p.mid_closed > 0.0F; });
    }
    return places;
}

std::vector<clouds::Place> places_around(const world::WeatherModel& model, double x, double y,
                                         double days, double base_m,
                                         const std::array<double, 2>& drift,
                                         const std::array<double, 2>& away) {
    std::vector<clouds::Place> all;
    all.reserve(static_cast<std::size_t>(clouds::kPlaces) * clouds::kPlaces);
    const auto wide = static_cast<double>(clouds::kPlacesWide);
    const double cell = wide / clouds::kPlaces;
    // Each stands for all places that lie a whole number of repeats from it: the one next to the
    // aircraft counts.
    const auto next_to = [&](int i, double middle) {
        const double at = (i + 0.5) * cell;
        return at + wide * std::round((middle - at) / wide);
    };
    for (int j = 0; j < clouds::kPlaces; ++j) {
        for (int i = 0; i < clouds::kPlaces; ++i) {
            const std::array<double, 2> at =
                clouds::degrees_at(next_to(i, x) + drift[0], next_to(j, y) + drift[1]);
            all.push_back(place_of(model.at(at[0] + away[0], at[1] + away[1], days), base_m));
        }
    }
    return with_heights(std::move(all));
}

world::Climate climate_near(const std::filesystem::path& folder, double latitude,
                            double longitude) {
    std::optional<world::Climate> best;
    double least = std::numeric_limits<double>::max();
    for (const auto& file : std::filesystem::directory_iterator{folder}) {
        if (file.path().extension() != ".csv") {
            continue;
        }
        const world::Climate c = world::Climate::load(file.path());
        const std::array<double, 2> a = clouds::plane_at(c.latitude, c.longitude);
        const std::array<double, 2> b = clouds::plane_at(latitude, longitude);
        const double way = std::hypot(a[0] - b[0], a[1] - b[1]);
        if (way < least) {
            least = way;
            best = c;
        }
    }
    if (!best) {
        throw std::runtime_error(folder.string() + ": no climate");
    }
    return *best;
}

WeatherSky::WeatherSky(const world::WeatherModel& model, std::array<double, 2> away, double lower)
    : model_(model), away_(away), lower_(lower), sky_(sky_of(model_.climate())) {
    sky_.base += static_cast<float>(lower);
}

std::array<double, 2> WeatherSky::drift(double days) const noexcept {
    const world::Climate& c = model_.climate();
    const auto wide = static_cast<double>(clouds::kPlacesWide);
    return {std::remainder(c.drift_east * 86400.0 * days, wide),
            std::remainder(c.drift_north * 86400.0 * days, wide)};
}

bool WeatherSky::update(render::Renderer& renderer, const sim::Vec3& eye, double days) {
    constexpr double kMinute = 1.0 / 1440.0;
    constexpr double kAhead = 1.5 * kMinute;  // so long the clouds are on their way to the next map
    constexpr double kJump = 15.0 * kMinute;
    constexpr double kFar = 60.0e3;    // m
    constexpr double kMoved = 25.0e3;  // m
    constexpr double kLeap = 3.0e3;    // m from one frame to the next
    const sim::geo::Geodetic at = sim::geo::to_geodetic(eye);
    const std::array<double, 2> place =
        clouds::plane_at(sim::to_degrees(at.latitude), sim::to_degrees(at.longitude));
    const std::array<double, 2> gone = drift(days);
    const Map now{place[0] - gone[0], place[1] - gone[1], days};
    const auto wide = static_cast<double>(clouds::kPlacesWide);
    const auto apart = [wide](const Map& a, const Map& b) {
        return std::hypot(std::remainder(a.x - b.x, wide), std::remainder(a.y - b.y, wide));
    };
    const double base = static_cast<double>(sky_.base) - lower_;
    if (!made_ || renderer.sky() == nullptr || renderer.sky()->name != sky_.name ||
        std::abs(days - made_->days) > kJump || apart(now, *made_) > kFar ||
        apart(now, last_) > kLeap) {
        coming_ = {};
        made_ = now;
        last_ = now;
        return renderer.set_sky(sky_,
                                places_around(model_, now.x, now.y, now.days, base, gone, away_));
    }
    const bool goes_on = days > last_.days;
    last_ = now;
    if (coming_.valid()) {
        if (coming_.wait_for(std::chrono::seconds{0}) == std::future_status::ready) {
            renderer.set_places(coming_.get());
            made_ = next_;
        }
        return true;
    }

    if ((goes_on && days + 0.5 * kMinute > made_->days) || apart(now, *made_) > kMoved) {
        next_ = {now.x, now.y, days + kAhead};
        coming_ = std::async(std::launch::async, [this, map = next_, base] {
            return places_around(model_, map.x, map.y, map.days, base, drift(map.days), away_);
        });
    }
    return true;
}

}  // namespace viper::app
