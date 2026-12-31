#include <viper/core/dmath.hpp>
#include <viper/core/pcg.hpp>
#include <viper/fm/table.hpp>
#include <viper/world/weather.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>

namespace viper::world {

namespace dm = core::dm;

namespace {

constexpr double kRad = dm::kPi / 180.0;
constexpr double kKmPerDegree = 111.2;
constexpr double kYear = 365.2425;                              // days
constexpr std::array<double, 4> kMidSeason{15, 105, 196, 288};  // day of the year
constexpr double kNone = 1.0e9;

double clamp01(double x) {
    return std::clamp(x, 0.0, 1.0);
}

// 0 at `from`, 1 at `to`, smooth between; `to` may be the smaller one.
double ramp(double x, double from, double to) {
    const double t = clamp01((x - from) / (to - from));
    return t * t * (3.0 - 2.0 * t);
}

double bell(double x) {
    return dm::exp(-x * x);
}

// Of two that cover the sky by chance, what both cover.
double both(double a, double b) {
    return 1.0 - (1.0 - a) * (1.0 - b);
}

// What this share of a bell curve lies above, in spreads.
double edge_of(double share) {
    const double s = std::clamp(share, 1.0e-4, 1.0 - 1.0e-4);
    return 4.91 * (dm::pow(1.0 - s, 0.14) - dm::pow(s, 0.14));
}

std::uint64_t mix(std::uint64_t x) {  // the finaliser of SplitMix64
    x ^= x >> 30U;
    x *= 0xbf58476d1ce4e5b9ULL;
    x ^= x >> 27U;
    x *= 0x94d049bb133111ebULL;
    return x ^ (x >> 31U);
}

std::uint64_t cell(std::uint64_t seed, std::int64_t x, std::int64_t y, std::int64_t t) {
    std::uint64_t h = mix(seed + 0x9e3779b97f4a7c15ULL);
    for (const std::int64_t i : {x, y, t}) {
        h = mix(h + static_cast<std::uint64_t>(i) * 0x9e3779b97f4a7c15ULL);
    }
    return h;
}

// The `i`th of four numbers in a hash, 0..1.
double part(std::uint64_t h, unsigned i) {
    return (static_cast<double>((h >> (16U * i)) & 0xffffU) + 0.5) / 65536.0;
}

// On a bell curve, about, with a spread of 1.
double on_bell(std::uint64_t h) {
    return (part(h, 0) + part(h, 1) + part(h, 2) + part(h, 3) - 2.0) * 1.7320508075688772;
}

double on_bell(core::Pcg32& r) {
    double sum = -2.0;
    for (int i = 0; i < 4; ++i) {
        sum += r.next_double(0.0, 1.0);
    }
    return sum * 1.7320508075688772;
}

// Smooth in all three, one bump to a cell, on a bell curve with a spread of about 1.
double lattice(std::uint64_t seed, double x, double y, double t) {
    const std::array<double, 3> at{x, y, t};
    std::array<std::int64_t, 3> low{};
    std::array<double, 3> f{};
    for (std::size_t i = 0; i < 3; ++i) {
        const double whole = std::floor(at[i]);
        low[i] = static_cast<std::int64_t>(whole);
        const double d = at[i] - whole;
        f[i] = d * d * (3.0 - 2.0 * d);
    }
    double sum = 0.0;
    for (unsigned k = 0; k < 8; ++k) {
        const std::array<unsigned, 3> o{k & 1U, (k >> 1U) & 1U, k >> 2U};
        double w = 1.0;
        for (std::size_t i = 0; i < 3; ++i) {
            w *= o[i] == 1U ? f[i] : 1.0 - f[i];
        }
        sum += w * on_bell(cell(seed, low[0] + o[0], low[1] + o[1], low[2] + o[2]));
    }
    return sum / 0.64;
}

// What each stream of chance is for: each has numbers of its own.
enum Purpose : std::uint8_t {
    kLows = 1,
    kPressure,
    kWarmth,
    kStratus,
    kVeils,
    kFog,
    kHeaps,
    kThunder,
    kRagged,
    kAir,
    kGust,
    kShowers,
    kGustNorth,
    kJet,
    kDry,
    kClear,
    kMoist,
    kBase,
    kCastles,
    kCastlesBase
};

double day_of_year(double days) {
    const double d = std::fmod(days + 0.5, kYear);  // J2000.0 is noon on 1 January
    return d < 0.0 ? d + kYear : d;
}

// The sine of the sun's height, `late` hours ago.
double sun_height(double latitude, double longitude, double days, double late) {
    const double tilt = -23.44 * kRad * dm::cos(dm::kTwoPi * (day_of_year(days) + 9.5) / kYear);
    const double at = days - late / 24.0;
    const double hour = (at + 0.5 - std::floor(at + 0.5)) * dm::kTwoPi + longitude * kRad - dm::kPi;
    return dm::sin(latitude * kRad) * dm::sin(tilt) +
           dm::cos(latitude * kRad) * dm::cos(tilt) * dm::cos(hour);
}

}  // namespace

Climate Climate::load(const std::filesystem::path& path) {
    const fm::Csv csv = fm::Csv::load(path);
    const std::size_t key = csv.column("key");
    const std::array<std::size_t, 4> of{csv.column("winter"), csv.column("spring"),
                                        csv.column("summer"), csv.column("autumn")};
    std::map<std::string, Seasons> rows;
    for (std::size_t r = 0; r < csv.rows.size(); ++r) {
        Seasons v{};
        for (std::size_t s = 0; s < 4; ++s) {
            const bool as_before = s > 0 && csv.rows[r][of[s]].empty();
            v[s] = as_before ? v[s - 1] : csv.number(r, of[s]);
        }
        if (!rows.emplace(csv.rows[r][key], v).second) {
            throw std::runtime_error(path.string() + ": twice: " + csv.rows[r][key]);
        }
    }
    const auto get = [&](const char* name) {
        const auto it = rows.find(name);
        if (it == rows.end()) {
            throw std::runtime_error(path.string() + ": missing key " + name);
        }
        return it->second;
    };
    Climate c;
    c.latitude = get("latitude")[0];
    c.longitude = get("longitude")[0];
    c.elevation = get("elevation")[0];
    c.drift_east = get("drift_east")[0];
    c.drift_north = get("drift_north")[0];
    c.sea = get("sea")[0];
    c.temperature = get("temperature");
    c.day_swing = get("day_swing");
    c.dew_spread = get("dew_spread");
    c.sight = get("sight");
    c.pressure = get("pressure");
    c.unrest = get("unrest");
    c.jet = get("jet");
    c.lows = get("lows");
    c.low_depth = get("low_depth");
    c.low_track = get("low_track");
    c.low_spread = get("low_spread");
    c.low_heading = get("low_heading");
    c.low_speed = get("low_speed");
    c.low_moist = get("low_moist");
    c.heaps = get("heaps");
    c.thunder = get("thunder");
    c.showers = get("showers");
    c.stratus = get("stratus");
    c.veils = get("veils");
    c.fog = get("fog");
    c.sheet_base = get("sheet_base");
    return c;
}

std::array<double, 2> Weather::wind_at(double height_m) const noexcept {
    // Most of the way is made in the first km and a half, where the ground no longer brakes it.
    const double free =
        0.35 * ramp(height_m, 0.0, 1500.0) + 0.65 * clamp01((height_m - 500.0) / 9500.0);
    return {wind[0] + free * (aloft[0] - wind[0]), wind[1] + free * (aloft[1] - wind[1])};
}

double Weather::ceiling() const noexcept {
    double lowest = kNone;
    double covered = 0.0;
    for (const CloudLayer* l : {&low, &middle, &high}) {
        // From below one sees what lower layers have left open.
        covered = both(covered, l->cover);
        if (covered > 0.5 && l->cover > 0.05) {
            lowest = std::min(lowest, l->base);
        }
    }
    return lowest;
}

// What a forecast does not know yet: `issued` is when it was made (days), far in the future for the
// truth.
struct WeatherModel::Doubt {
    double issued = kNone;
    [[nodiscard]] bool any() const { return issued < 0.5 * kNone; }
    [[nodiscard]] double ahead(double days) const { return std::max(days - issued, 0.0); }
};

struct WeatherModel::Low {
    double passes;  // when its middle is nearest to the climate's airfield (days)
    double track;   // how far to the left of that (km)
    double east;    // the way it moves, of length 1
    double north;
    double speed;     // km a day
    double depth;     // hPa
    double radius;    // km
    double occluded;  // how far out from its middle the cold front has caught up with the warm one
                      // (km)
    double moist;     // 0..1
    double there;     // 0..1: how much of it there is; in a forecast some are missed, some made up
};

// Where a place is in a low.
struct WeatherModel::InLow {
    double away;   // from its middle (km)
    double warm;   // ahead of the warm front (km), below 0 behind it
    double cold;   // behind the cold front (km), below 0 ahead of it
    double front;  // how much of the fronts is left there, 0..1
    double alive;  // how much of the low there is at that time, 0..1
};

// What the lows, the sun and the season have made of the air over a place, before any single
// shower.
struct WeatherModel::Air {
    double veil = 0.0;         // shares of the sky: cirrus and its closed sheets,
    double middle = 0.0;       // sheets half way up,
    double middle_base = 0.0;  // m above the sea
    double castles = 0.0;      // and small towers there,
    double castles_base = 0.0;
    double deck = 0.0;       // low sheets
    double deck_base = 0.0;  // m above the ground
    double deck_deep = 0.0;  // m
    double heaps = 0.0;      // and cumulus
    double heaps_deep = 0.0;
    double rain = 0.0;     // of fronts, mm/h
    double sector = 0.0;   // 0..1: in the warm air between the fronts,
    double damp = 0.0;     // the same times how moist it is,
    double cold = 0.0;     // in the cold air behind them,
    double line = 0.0;     // right on a cold front
    double showers = 0.0;  // how likely there is one at any place around
    double thunder = 0.0;  // and of those, how many are storms
    double heat = 0.0;     // of the sun, 0..1
};

WeatherModel::WeatherModel(Climate climate, std::uint64_t seed, double lively) noexcept
    : climate_(climate), seed_(seed), lively_(std::clamp(lively, 0.1, 4.0)) {}

double WeatherModel::season(const Climate::Seasons& of, double days) const noexcept {
    const double day = day_of_year(days);
    std::size_t next = 0;
    while (next < 4 && kMidSeason[next] <= day) {
        ++next;
    }
    const std::size_t last = (next + 3) % 4;
    next %= 4;
    const double from = kMidSeason[last] - (kMidSeason[last] > day ? kYear : 0.0);
    const double to = kMidSeason[next] + (kMidSeason[next] <= day ? kYear : 0.0);
    return of[last] + (of[next] - of[last]) * ramp(day, from, to);
}

double WeatherModel::noise(double x, double y, double days, double wide_km, double long_days,
                           std::uint32_t purpose, const Doubt& doubt) const noexcept {
    const double gone_east = x - 86.4 * climate_.drift_east * days;
    const double gone_north = y - 86.4 * climate_.drift_north * days;
    // Three sizes, each turned by some angle of its own: else one sees the squares it is made of.
    const double drift = std::sqrt(climate_.drift_east * climate_.drift_east +
                                   climate_.drift_north * climate_.drift_north);
    const double way_east = drift > 0.0 ? climate_.drift_east / drift : 1.0;
    const double way_north = drift > 0.0 ? climate_.drift_north / drift : 0.0;
    const auto field = [&](std::uint64_t seed) {
        // Longer than wide, as the wind draws it out.
        const double e = (way_east * gone_east + way_north * gone_north) / (1.3 * wide_km);
        const double n = (way_east * gone_north - way_north * gone_east) / (0.8 * wide_km);
        const double t = days / long_days;
        return 0.80 * lattice(seed, 0.87 * e + 0.49 * n, 0.87 * n - 0.49 * e, t) +
               0.50 * lattice(seed + 500U, 2.3 * (0.6 * e - 0.8 * n), 2.3 * (0.8 * e + 0.6 * n),
                              1.6 * t) +
               0.33 * lattice(seed + 700U, 5.1 * (0.95 * e + 0.31 * n), 5.1 * (0.95 * n - 0.31 * e),
                              2.5 * t);
    };
    const std::uint64_t own = seed_ + purpose * 10000ULL;
    const double real = field(own);
    if (!doubt.any()) {
        return real;
    }
    // Less and less of it is known. Something else takes its place, but far ahead one only knows
    // what is usual.
    const double ahead = doubt.ahead(days);
    const double turn = dm::kHalfPi * (1.0 - dm::exp(-ahead / (1.0 + 1.5 * long_days)));
    return real * dm::cos(turn) +
           field(own + 1000U) * dm::sin(turn) * (1.0 - 0.7 * ramp(ahead, 2.0, 8.0));
}

std::vector<WeatherModel::Low> WeatherModel::lows_around(double days, const Doubt& doubt) const {
    constexpr double kSlot = 2.0;   // days; at most one passes in each
    constexpr double kReach = 4.5;  // so long before and after there is anything of one
    std::vector<Low> lows;
    const auto first = static_cast<std::int64_t>(std::floor((days - kReach) / kSlot));
    const auto last = static_cast<std::int64_t>(std::floor((days + kReach) / kSlot));
    for (std::int64_t slot = first; slot <= last; ++slot) {
        core::Pcg32 r{seed_ ^ (std::uint64_t{kLows} << 32U), static_cast<std::uint64_t>(slot)};
        const double middle = (static_cast<double>(slot) + 0.5) * kSlot;
        const double chance =
            std::min(season(climate_.lows, middle) * lively_ * kSlot / 30.4, 0.95);
        const double dice = r.next_double(0.0, 1.0);
        const bool real = dice < chance;
        const bool made_up = doubt.any() && !real && dice < 1.35 * chance;
        if (!real && !made_up) {
            continue;
        }
        Low l{};
        l.passes = middle + r.next_double(-0.4, 0.4) * kSlot;
        l.track =
            season(climate_.low_track, middle) + on_bell(r) * season(climate_.low_spread, middle);
        const double heading = (season(climate_.low_heading, middle) + 14.0 * on_bell(r)) * kRad;
        l.speed =
            24.0 * std::max(season(climate_.low_speed, middle) * (1.0 + 0.22 * on_bell(r)), 12.0);
        l.depth = std::max(season(climate_.low_depth, middle) * (1.0 + 0.38 * on_bell(r)), 3.0);
        l.radius = std::clamp(430.0 + 13.0 * l.depth, 480.0, 900.0) * (1.0 + 0.12 * on_bell(r));
        l.occluded = r.next_double(0.0, 650.0);
        const double moist = season(climate_.low_moist, middle) + 0.20 * on_bell(r);
        l.moist = 1.0 - dm::pow(1.0 - std::clamp(moist, 0.02, 0.98), lively_);
        l.there = 1.0;
        if (doubt.any()) {
            // So many days ahead this one is seen coming, a deep one sooner; or is still made up.
            const double seen = r.next_double(2.0, 9.0) + 0.12 * l.depth;
            l.there = made_up ? ramp(doubt.ahead(days), 0.7 * seen, seen + 1.0)
                              : 1.0 - ramp(doubt.ahead(days), seen, 1.4 * seen + 1.0);
            const double ahead = std::min(doubt.ahead(days), 10.0);
            l.passes += 0.10 * dm::pow(ahead, 0.8) * on_bell(r);  // some 2.4 h a day ahead
            l.track += 60.0 * ahead * on_bell(r);
            l.depth *= std::max(1.0 + 0.07 * ahead * on_bell(r), 0.3);
            l.moist = clamp01(l.moist + 0.06 * ahead * on_bell(r));
        }
        l.east = dm::sin(heading);
        l.north = dm::cos(heading);
        lows.push_back(l);
    }
    return lows;
}

WeatherModel::InLow WeatherModel::place_in(const Low& l, double x, double y,
                                           double days) const noexcept {
    const double gone = (days - l.passes) * l.speed;
    const double ahead = x * l.east + y * l.north - gone;
    const double right = x * l.north - y * l.east + l.track;
    // The warm front runs out to the right and forward, the cold one to the right and back.
    const double out = std::clamp(right, 0.0, 1300.0);
    const double warm_at = 0.42 * out - 1.6e-4 * out * out;
    const double cold_at = warm_at - 0.85 * std::max(out - l.occluded, 0.0);
    constexpr double kSlant = 0.92;  // across the front, not along the way
    InLow in{};
    in.away = std::sqrt(ahead * ahead + right * right);
    in.warm = kSlant * (ahead - warm_at);
    in.cold = kSlant * (cold_at - ahead);
    const double along = right > 0.0 ? std::max(right - 700.0, 0.0) / 600.0 : right / 380.0;
    const double age = (days - l.passes) / 2.7;
    in.alive = l.there * dm::exp(-age * age * age * age);
    in.front = bell(along) * in.alive;
    return in;
}

double WeatherModel::pressure_at(const std::vector<Low>& lows, double x, double y, double days,
                                 const Doubt& doubt) const noexcept {
    double p = season(climate_.pressure, days) +
               season(climate_.unrest, days) * noise(x, y, days, 1900.0, 4.5, kPressure, doubt);
    for (const Low& l : lows) {
        const InLow in = place_in(l, x, y, days);
        p -= l.depth * in.alive * bell(in.away / (1.35 * l.radius));
        // Along the fronts lies a trough: there the wind turns.
        p -= in.front * l.depth * (0.16 * bell(in.cold / 130.0) + 0.07 * bell(in.warm / 150.0));
    }
    return p;
}

WeatherModel::Air WeatherModel::air_at(const std::vector<Low>& lows, double x, double y,
                                       double days, const Doubt& doubt) const noexcept {
    const Climate& c = climate_;
    const double latitude = c.latitude + y / kKmPerDegree;
    const double longitude = c.longitude + x / (kKmPerDegree * dm::cos(c.latitude * kRad));
    Air a;
    a.heat = clamp01(1.25 * sun_height(latitude, longitude, days, 2.0));
    double middle_all = 0.0;  // of all lows, and its height by how much each has of it
    double middle_heights = 0.0;
    double quiet = 1.0;  // how little of any front there is
    double wet = 0.0;    // rain, before it is ragged
    const double ragged = noise(x, y, days, 170.0, 0.8, kRagged, doubt);
    for (const Low& l : lows) {
        const InLow in = place_in(l, x, y, days);
        const double warm = in.warm + 35.0 * ragged;
        const double cold = in.cold + 20.0 * ragged;
        const double before_cold = 1.0 - ramp(cold, -20.0, 40.0);
        // Ahead of the warm front: cirrus first, then sheets that come down and close, then rain.
        const double veil = in.front * ramp(warm, 1150.0, 650.0) * (1.0 - ramp(cold, 30.0, 260.0));
        const double middle = in.front * ramp(warm, 640.0, 330.0) *
                              (1.0 - ramp(cold, 20.0, 230.0)) * (0.35 + 0.65 * l.moist);
        const double rain_ahead =
            in.front * ramp(warm, 330.0, 150.0) * (1.0 - ramp(warm, 0.0, -50.0));
        // Around its middle all of this runs into one.
        const double core = in.alive * bell(in.away / 340.0);
        const double band = in.front * bell((cold - 12.0) / 48.0);
        const double behind = in.front * ramp(cold, -10.0, 25.0) * (1.0 - ramp(cold, 60.0, 190.0));
        const double sector = in.front * ramp(warm, 10.0, -50.0) * before_cold;
        const double cold_air = in.alive * std::sqrt(in.front) * ramp(cold, 50.0, 210.0) *
                                (1.0 - ramp(cold, 1000.0, 1900.0));
        const double strong = 0.6 + 0.4 * std::min(l.depth / 20.0, 1.5);
        a.veil = both(a.veil, clamp01(1.05 * veil));
        a.middle = both(a.middle, clamp01(1.1 * middle));
        middle_all += middle;
        middle_heights +=
            middle * (1500.0 + 3300.0 * ramp(warm, 60.0, 620.0) + 900.0 * (1.0 - l.moist));
        // Not much falls out of a dry one: less than half as moist, it hardly rains.
        const double falls = ramp(l.moist, 0.32, 1.0);
        wet += strong * falls * (0.62 * rain_ahead + 0.55 * core + 3.0 * band + 0.25 * behind);
        const double sheet =
            clamp01(rain_ahead * ramp(l.moist, 0.1, 0.6) + 0.9 * behind * ramp(l.moist, 0.05, 0.5) +
                    band * ramp(l.moist, 0.0, 0.4) + core * ramp(l.moist, 0.1, 0.6) +
                    sector * (0.15 + 0.85 * ramp(l.moist, 0.25, 0.85)));
        a.deck = both(a.deck, sheet);
        a.sector = both(a.sector, sector);
        a.damp = both(a.damp, sector * l.moist);
        a.cold = both(a.cold, cold_air);
        a.line = both(a.line, band * (0.3 + 0.7 * l.moist));
        quiet *= 1.0 - clamp01(std::max({middle, sheet, cold_air}));
    }
    a.middle_base = middle_all > 0.0 ? middle_heights / middle_all : 3500.0;
    a.rain = std::max(wet * (1.0 + 0.45 * noise(x, y, days, 60.0, 0.2, kAir, doubt)) - 0.10, 0.0);

    // Between the lows.
    const double more = std::sqrt(lively_);
    const double veils =
        noise(x, y, days, 420.0, 1.3, kVeils, doubt) - edge_of(season(c.veils, days) * more);
    a.veil = both(a.veil, 0.85 * ramp(veils, -0.35, 0.9));
    const double sheets =
        noise(x, y, days, 330.0, 1.2, kStratus, doubt) - edge_of(season(c.stratus, days) * more);
    // The sun over land makes holes in them.
    a.deck =
        both(a.deck, quiet * ramp(sheets, -0.30, 0.45) * (1.0 - 0.45 * a.heat * (1.0 - c.sea)));
    a.deck_base = season(c.sheet_base, days) + 140.0 * noise(x, y, days, 240.0, 0.7, kAir, doubt) -
                  0.4 * season(c.sheet_base, days) * clamp01(a.rain) - c.sea * 110.0 * a.damp;
    a.deck_base = std::max(a.deck_base, 60.0);
    a.deck_deep = 350.0 + 2600.0 * clamp01(0.5 * a.rain);

    // Heaps: the sun makes them over land, and air that is colder than the sea all day long.
    // Over land that takes air that is moist enough: patches some hundred km wide, or a surge of
    // warm moist air, which comes for some days.
    const double surge = ramp(noise(x, y, days, 520.0, 2.6, kThunder, doubt) -
                                  edge_of(std::min(season(c.thunder, days) * lively_, 0.9)),
                              -0.25, 0.55);
    const double patches = noise(x, y, days, 380.0, 1.5, kMoist, doubt) - edge_of(0.42 * more);
    const double moist = c.sea + (1.0 - c.sea) * std::max(ramp(patches, -0.35, 0.65), surge);
    const double shade = 1.0 - 0.75 * both(a.middle, 0.5 * a.veil);
    const double uneven = 1.0 + 0.45 * noise(x, y, days, 260.0, 0.9, kHeaps, doubt);
    const double day = c.sea * (0.75 + 0.25 * a.heat) + (1.0 - c.sea) * (0.12 + 0.88 * a.heat);
    const double by_sun = std::min(season(c.heaps, days) * more, 1.0) * a.heat * shade * moist *
                          std::max(uneven, 0.0) * (1.0 - 0.7 * a.deck);
    const double by_cold =
        std::min(season(c.showers, days) * more, 1.0) * a.cold * day * std::max(uneven, 0.2);
    // Storms need the afternoon and last into the evening.
    const double late = clamp01(1.35 * sun_height(latitude, longitude, days, 4.0));
    const double storms = surge * (0.06 + 0.94 * late * late) * (1.0 - 0.5 * a.deck);
    const double tall = std::max(by_cold, storms);
    a.heaps =
        clamp01(std::max({1.1 * by_sun, 0.75 * by_cold, 0.25 * surge * a.heat + 0.55 * storms}));
    a.heaps_deep =
        450.0 + 900.0 * by_sun + 4200.0 * by_cold * (1.0 - 0.35 * c.sea) + 8500.0 * storms;
    a.showers = clamp01(0.95 * by_cold * tall * 1.1 + 0.095 * storms);
    a.thunder = storms > 0.02 ? clamp01(storms / (storms + by_cold)) : 0.0;
    // Where air is moist and unstable half way up, small towers stand there from the night on,
    // hours before the sun has made storms from the ground: a sign of what is to come. In bands,
    // and only here and there. The same air lies in the warm sector of lows where storms are usual
    // at all.
    const double usual = ramp(season(c.thunder, days) * lively_, 0.01, 0.08);
    const double unstable = usual * std::max(surge, 0.8 * a.sector);
    const double here = noise(x, y, days, 150.0, 0.5, kCastles, doubt) - edge_of(0.55);
    a.castles = 0.45 * unstable * ramp(here, -0.45, 0.6) * (1.0 - ramp(late, 0.35, 0.9)) *
                (1.0 - ramp(a.middle, 0.1, 0.5)) * (1.0 - 0.8 * a.deck);
    a.castles_base = 3950.0 + 250.0 * noise(x, y, days, 420.0, 1.2, kCastlesBase, doubt);
    return a;
}

Weather WeatherModel::weather_at(double latitude, double longitude, double days,
                                 const Doubt& doubt) const {
    const Climate& c = climate_;
    const double x = (longitude - c.longitude) * kKmPerDegree * dm::cos(c.latitude * kRad);
    const double y = (latitude - c.latitude) * kKmPerDegree;
    const std::vector<Low> lows = lows_around(days, doubt);
    const Air a = air_at(lows, x, y, days, doubt);
    Weather w;

    // Wind: along the lines of equal pressure high up, towards the low at the ground.
    constexpr double kStep = 40.0;  // km
    w.pressure = pressure_at(lows, x, y, days, doubt);
    const double per_m = 100.0 / (2.0e3 * kStep);  // hPa over both steps to Pa/m
    const double slope_east = per_m * (pressure_at(lows, x + kStep, y, days, doubt) -
                                       pressure_at(lows, x - kStep, y, days, doubt));
    const double slope_north = per_m * (pressure_at(lows, x, y + kStep, days, doubt) -
                                        pressure_at(lows, x, y - kStep, days, doubt));
    const double turn =
        1.2 * 1.4584e-4 * dm::sin(latitude * kRad);  // density times the Coriolis parameter
    std::array<double, 2> free{-slope_north / turn, slope_east / turn};
    const double fast = std::sqrt(free[0] * free[0] + free[1] * free[1]);
    for (double& v : free) {
        v /= 1.0 + 0.012 * fast;  // round a low it is slower than along straight lines
    }
    const double brake = 0.38 + 0.13 * c.sea;
    const double inward = (28.0 - 12.0 * c.sea) * kRad;
    const double breeze = 3.8 * a.heat * (1.0 - c.sea) * (1.0 - 0.6 * a.deck);
    w.wind = {brake * (free[0] * dm::cos(inward) - free[1] * dm::sin(inward)) + 0.45 * breeze +
                  1.4 * noise(x, y, days, 90.0, 0.25, kGust, doubt),
              brake * (free[1] * dm::cos(inward) + free[0] * dm::sin(inward)) + 0.75 * breeze +
                  1.4 * noise(x, y, days, 90.0, 0.25, kGustNorth, doubt)};
    // High up it blows the way the lows go, hardest over their fronts.
    const double jet = season(c.jet, days) *
                       (1.0 + 0.25 * noise(x, y, days, 1500.0, 3.0, kJet, doubt)) *
                       (1.0 + 0.45 * std::max(a.sector, a.line));
    const double to = season(c.low_heading, days) * kRad;
    w.aloft = {jet * dm::sin(to) + 0.9 * free[0], jet * dm::cos(to) + 0.9 * free[1]};

    // Showers and storms: each is born somewhere, drifts, and is gone after some two hours.
    double here = 0.0;     // how much of one is right over this place, 0..1,
    double thunder = 0.0;  // of a storm,
    double pours = 0.0;    // and how much falls out of it, mm/h
    double near = 0.0;
    if (!doubt.any()) {
        constexpr double kApart = 34.0;        // km
        constexpr double kSlot = 1.25 / 24.0;  // days
        constexpr int kSlots = 2;              // they live for so many of them
        const double east = x - 86.4 * c.drift_east * days;
        const double north = y - 86.4 * c.drift_north * days;
        const auto i0 = static_cast<std::int64_t>(std::floor(east / kApart));
        const auto j0 = static_cast<std::int64_t>(std::floor(north / kApart));
        const auto k0 = static_cast<std::int64_t>(std::floor(days / kSlot));
        for (std::int64_t k = k0 - kSlots; k <= k0; ++k) {
            for (std::int64_t n = 0; n < 9; ++n) {
                const std::int64_t i = i0 + n % 3 - 1;
                const std::int64_t j = j0 + n / 3 - 1;
                const std::uint64_t h = cell(seed_ + kShowers, i, j, k);
                const double born = (static_cast<double>(k) + part(h, 0)) * kSlot;
                const double age = (days - born) / (kSlot * kSlots);
                if (age <= 0.0 || age >= 1.0) {
                    continue;
                }
                const double me = (static_cast<double>(i) + 0.1 + 0.8 * part(h, 1)) * kApart;
                const double mn = (static_cast<double>(j) + 0.1 + 0.8 * part(h, 2)) * kApart;
                const double off =
                    std::sqrt((east - me) * (east - me) + (north - mn) * (north - mn));
                const std::uint64_t h2 = mix(h);
                const double wide = 7.0 + 9.0 * part(h2, 0);
                if (off > 2.2 * wide || part(h, 3) > 0.95) {
                    continue;
                }
                // Whether the air was right for one where and when it was born.
                const double bx = me + 86.4 * c.drift_east * born;
                const double by = mn + 86.4 * c.drift_north * born;
                const Air there = air_at(lows_around(born, doubt), bx, by, born, doubt);
                if (part(h, 3) >= there.showers) {
                    continue;
                }
                const double grown = 4.0 * age * (1.0 - age);
                const double strong = grown * (0.45 + 0.55 * part(h2, 1));
                near = std::max(near, strong * ramp(off / wide, 2.2, 1.0));
                const double under = strong * ramp(off / wide, 1.0, 0.35);
                const bool stormy = part(h2, 2) < there.thunder;
                here = std::max(here, under);
                thunder = std::max(thunder, stormy ? under : 0.0);
                pours = std::max(pours, under * (0.8 + 2.8 * under) * (stormy ? 7.0 : 1.0));
            }
        }
    }
    w.showers = a.showers;
    w.storm = std::max(thunder, a.line * ramp(season(c.thunder, days), 0.03, 0.3) * 0.8);
    w.rain = a.rain + pours;

    // Warmth.
    const double cloudy = both(a.deck, both(a.middle, 0.4 * a.veil));
    const double noon = clamp01(sun_height(latitude, longitude, days, 2.5) + 0.25);
    const double mean = 0.45;  // of `noon` over a day, about
    w.temperature = season(c.temperature, days) +
                    (2.6 - 0.8 * c.sea) * noise(x, y, days, 1100.0, 3.5, kWarmth, doubt) +
                    1.9 * season(c.day_swing, days) * (noon - mean) * (1.0 - 0.6 * cloudy) +
                    (5.5 - 1.5 * c.sea) * a.sector - (5.0 - 1.5 * c.sea) * a.cold -
                    1.5 * clamp01(w.rain) * a.heat - 5.0 * thunder;
    // In rain and cloud on the ground the air is as moist as it can be.
    double fog = 0.0;
    {
        const double calm = 1.0 - ramp(std::sqrt(w.wind[0] * w.wind[0] + w.wind[1] * w.wind[1]),
                                       2.5 + 3.5 * c.sea, 5.5 + 6.0 * c.sea);
        const double share = std::min(season(c.fog, days) * lively_, 0.6);
        const double night = 1.0 - ramp(a.heat, 0.02, 0.25);
        if (share > 0.0) {
            const double g =
                noise(x, y, days, 110.0, 0.45, kFog, doubt) - edge_of(clamp01(1.6 * share));
            fog = ramp(g, -0.20, 0.65) * calm *
                  (c.sea * (1.0 - 0.6 * a.heat) + (1.0 - c.sea) * night) * (1.0 - clamp01(a.rain)) *
                  (1.0 - a.cold);
        }
    }
    const double dry = season(c.dew_spread, days) * (0.55 + 0.45 * noon) *
                       (1.0 + 0.22 * noise(x, y, days, 700.0, 2.2, kDry, doubt)) *
                       (1.0 - 0.55 * a.deck) *
                       (1.0 - 0.22 * a.thunder * ramp(a.showers, 0.002, 0.03)) *
                       (1.0 + 0.4 * (1.0 - c.sea) * a.cold);
    // Air holds no more than comes with it: over a desert that is little even on days with storms.
    const double most = season(c.temperature, days) - season(c.dew_spread, days) + 15.0 +
                        15.0 * std::max(a.deck, a.sector);
    const double spread = std::max({dry * (1.0 - fog), w.temperature - most, 0.2});
    w.dew_point = w.temperature - spread;
    // Rain that dries up on its way cools the air and makes it moister, until the two nearly meet.
    const double wet = 1.0 - dm::exp(-0.10 * w.rain);
    w.temperature -= 0.53 * spread * wet;
    w.dew_point += 0.27 * spread * wet;

    // Clouds. Heaps begin where air from the ground has cooled to its dew point.
    const double lifted =
        std::clamp(125.0 * std::max(dry, 0.0) * (1.0 - 0.35 * thunder), 350.0, 4200.0);
    const double heaps = std::max(a.heaps, 0.85 * near);
    const double sheets = std::max(a.deck, fog);
    {
        // Without any it says where cumulus would begin.
        const double none = 0.01 * (1.0 - ramp(sheets + heaps, 0.01, 0.1));
        const double flat = sheets / (sheets + heaps * (1.0 - 0.6 * sheets) + none);
        const double grown = std::max(
            a.heaps_deep,
            900.0 + (4300.0 + 4200.0 * std::max(a.thunder, ramp(thunder, 0.0, 0.2))) * near);
        // Fog lies on the ground.
        const double lies = ramp(fog - a.deck, -0.15, 0.15) * ramp(fog, 0.05, 0.4);
        const double base = flat * a.deck_base + (1.0 - flat) * lifted;
        const double deep = flat * a.deck_deep + (1.0 - flat) * grown;
        w.low.base = c.elevation + (1.0 - lies) * base;
        w.low.top = w.low.base + (1.0 - lies) * deep + lies * (60.0 + 220.0 * fog);
        w.low.heaped = (1.0 - flat) * (1.0 - lies);
        if (heaps > 0.01 || sheets > 0.01) {
            w.low.cover = both(sheets, heaps * (1.0 - 0.5 * sheets));
        }
    }
    if (a.middle > 0.02 || a.castles > 0.02) {
        // One of the two, whichever there is more of. Where low cloud covers much of the sky they
        // lie well over it: small towers need the height that cumulus from the ground do not yet
        // reach.
        const double towers = ramp(a.castles / (a.castles + a.middle), 0.4, 0.6);
        const auto over = [&](double height, double room, double few, double many) {
            return height +
                   ramp(w.low.cover, few, many) * std::max(w.low.base + room - height, 0.0);
        };
        const double sheet_base = over(a.middle_base, 900.0, 0.2, 0.4);
        const double towers_base = over(a.castles_base, 600.0, 0.05, 0.2);
        w.middle.cover = std::max(a.middle, a.castles);
        w.middle.base = sheet_base + towers * (towers_base - sheet_base);
        w.middle.top = w.middle.base + 500.0 + (1.0 - towers) * 2200.0 * a.middle +
                       towers * 1100.0 * a.castles;
        w.middle.heaped = towers;
    }
    if (a.veil > 0.02) {
        w.high = {a.veil, 8200.0 - 1200.0 * c.sea, 9400.0 - 1200.0 * c.sea, 0.0};
    }

    // How far one sees: air, moisture, rain and fog each take their share.
    const double far = season(c.sight, days) *
                       dm::exp(0.30 * noise(x, y, days, 380.0, 1.4, kClear, doubt)) *
                       (1.0 + 0.35 * a.cold) * (1.0 - 0.55 * a.damp);
    double hidden = 1.0 / std::max(far, 3.0);
    if (w.rain > 0.02) {
        const double falls = dm::pow(w.rain, 0.65);
        hidden += falls / (w.temperature < 0.8 ? 3.5 : 15.0);
    }
    hidden += a.damp * a.deck * c.sea / 14.0;
    hidden += fog * fog / 0.25;
    w.sight = 1.0 / hidden;

    const double speed = std::sqrt(w.wind[0] * w.wind[0] + w.wind[1] * w.wind[1]);
    const double rough =
        1.18 + 0.12 * a.heat + std::max(0.20 * a.cold, 0.45 * a.line) + 0.08 * (1.0 - c.sea);
    w.gusts = speed * rough + 24.0 * std::max(here * 0.25, thunder);
    return w;
}

Weather WeatherModel::at(double latitude, double longitude, double days) const {
    return weather_at(latitude, longitude, days, Doubt{});
}

Weather WeatherModel::expected(double issued, double latitude, double longitude,
                               double days) const {
    return weather_at(latitude, longitude, days, Doubt{issued});
}

std::vector<WeatherModel::Front> WeatherModel::fronts(double days) const {
    const Climate& c = climate_;
    std::vector<Front> all;
    for (const Low& l : lows_around(days, Doubt{})) {
        const double gone = (days - l.passes) * l.speed;
        const double age = (days - l.passes) / 2.7;
        const double alive = dm::exp(-age * age * age * age);
        if (alive < 0.12) {
            continue;
        }
        // `ahead` of the middle and `right` of its way, as a place on the map.
        const auto place = [&](double ahead, double right) -> std::array<double, 2> {
            const double along = gone + ahead;
            const double x = along * l.east + (right - l.track) * l.north;
            const double y = along * l.north - (right - l.track) * l.east;
            return {c.latitude + y / kKmPerDegree,
                    c.longitude + x / (kKmPerDegree * dm::cos(c.latitude * kRad))};
        };
        Front warm{Front::Kind::Warm, alive, {}};
        Front cold{Front::Kind::Cold, alive, {}};
        Front closed{Front::Kind::Occluded, alive, {}};
        for (int i = 0; i <= 26; ++i) {
            const double out = 50.0 * i;
            const double warm_at = 0.42 * out - 1.6e-4 * out * out;
            if (out <= l.occluded) {
                closed.line.push_back(place(warm_at, out));
            }
            if (out >= l.occluded - 50.0) {
                warm.line.push_back(place(warm_at, out));
                cold.line.push_back(place(warm_at - 0.85 * std::max(out - l.occluded, 0.0), out));
            }
        }
        for (Front* f : {&closed, &warm, &cold}) {
            if (f->line.size() > 1) {
                all.push_back(std::move(*f));
            }
        }
    }
    return all;
}

}  // namespace viper::world
