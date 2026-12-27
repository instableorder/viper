#include <viper/render/clouds.hpp>
#include <viper/render/clouds_field.hpp>
#include <viper/sim/console.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <clouds_sheets.h>
#include <cmath>
#include <format>
#include <shared.h>

namespace viper::render::clouds {

namespace {

// Where the anchor is, and what lies there in the field: a clear place with a large cloud 1.4 km
// north of it.
constexpr double kAnchorLat = 36.12;
constexpr double kAnchorLon = -115.18;
constexpr std::array<double, 2> kAnchorPlace{9169.0, 2641.0};

constexpr double kLowestSun = 0.035;  // sine of the height

}  // namespace

const FieldFrame& field_frame() noexcept {
    static const FieldFrame frame = [] {
        const sim::geo::Geodetic at{sim::degrees(kAnchorLat), sim::degrees(kAnchorLon),
                                    sim::metres(0.0)};
        const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
        return FieldFrame{sim::geo::to_ecef(at), ned.east, ned.north};
    }();
    return frame;
}

FieldEye field_eye(const sim::Vec3& eye_ecef, const sim::Vec3& up, double height_m,
                   double planet_m) noexcept {
    constexpr auto kRepeat = static_cast<double>(VIPER_CLOUDS_MAP_M);
    const FieldFrame& f = field_frame();
    const std::array<const sim::Vec3*, 2> axes{&f.east, &f.north};
    FieldEye e;
    for (std::size_t i = 0; i < 2; ++i) {
        const double at = sim::dot(eye_ecef - f.anchor, *axes[i]) + kAnchorPlace[i];
        e.place[i] = static_cast<float>(at - kRepeat * std::round(at / kRepeat));
        e.offset[i] = static_cast<float>(sim::dot(up, *axes[i]) * (planet_m + height_m));
    }
    return e;
}

float3 field_sun(const sim::Vec3& to_sun, const sim::Vec3& up) noexcept {
    const FieldFrame& f = field_frame();
    const double z = std::clamp(sim::dot(to_sun, up), kLowestSun, 1.0);
    const sim::Vec3 level = to_sun - up * sim::dot(to_sun, up);
    const double x = sim::dot(level, f.east);
    const double y = sim::dot(level, f.north);
    const double length = std::sqrt(x * x + y * y);
    const double flat = length > 1e-9 ? std::sqrt(1.0 - z * z) / length : 0.0;
    return to_float({x * flat, y * flat, length > 1e-9 ? z : 1.0});
}

std::string_view quality_name(Quality q) noexcept {
    switch (q) {
        case Quality::Film: return "film";
        case Quality::Reference: return "reference";
        case Quality::High: return "high";
        case Quality::Target: return "target";
        case Quality::Low: return "low";
    }
    return "target";
}

std::optional<Quality> parse_quality(std::string_view name) noexcept {
    for (const Quality q :
         {Quality::Film, Quality::Reference, Quality::High, Quality::Target, Quality::Low}) {
        if (name == quality_name(q)) {
            return q;
        }
    }
    return std::nullopt;
}

std::string_view sheet_name(Sheet s) noexcept {
    switch (s) {
        case Sheet::Stratus: return "stratus";
        case Sheet::Stratocumulus: return "stratocumulus";
        case Sheet::Altocumulus: return "altocumulus";
        case Sheet::Altostratus: return "altostratus";
        case Sheet::Cirrocumulus: return "cirrocumulus";
        case Sheet::Cirrostratus: return "cirrostratus";
        case Sheet::Cirrus: return "cirrus";
    }
    return "cirrus";
}

std::optional<Sheet> parse_sheet(std::string_view name) noexcept {
    for (std::size_t i = 0; i < kSheets; ++i) {
        if (name == sheet_name(static_cast<Sheet>(i))) {
            return static_cast<Sheet>(i);
        }
    }
    return std::nullopt;
}

std::string sheets_text(const SheetAmounts& amounts) {
    std::string text;
    for (std::size_t i = 0; i < kSheets; ++i) {
        if (amounts[i] > 0.0) {
            text += std::format(", {} {:.2f}", sheet_name(static_cast<Sheet>(i)), amounts[i]);
        }
    }
    return text;
}

bool any_sheet(const SheetAmounts& amounts) noexcept {
    return std::any_of(amounts.begin(), amounts.end(), [](double a) { return a > 0.0; });
}

namespace {
// Up to this cover there is cumulus only. More of it would show that the field repeats.
constexpr double kCumulusCover = 0.35;
constexpr double kMostCumulus = 0.30;
}  // namespace

LowClouds low_clouds(double cover) noexcept {
    const double c = std::clamp(cover, 0.0, 1.0);
    return {std::min(c / kCumulusCover, 1.0) * kMostCumulus,
            std::max((c - kCumulusCover) / (1.0 - kCumulusCover), 0.0)};
}

double cover_of(const LowClouds& low) noexcept {
    return low.stratocumulus > 0.0 ? kCumulusCover + low.stratocumulus * (1.0 - kCumulusCover)
                                   : std::min(low.coverage / kMostCumulus, 1.0) * kCumulusCover;
}

double layer_base(std::size_t layer) noexcept {
    constexpr auto kCumulus = static_cast<std::size_t>(gpu::LAYER_CUMULUS);
    if (layer == kCumulus) {
        return static_cast<double>(kSmallCumulus.base);
    }
    return sheet_base(static_cast<Sheet>(layer < kCumulus ? layer : layer - 1));
}

float2 light_under(const SheetAmounts& amounts, double height, double sun_height) noexcept {
    gpu::vec2 left{1.0F, 0.0F};
    for (std::size_t i = 0; i < kSheets; ++i) {
        if (amounts[i] > 0.0 && sheet_base(static_cast<Sheet>(i)) > height) {
            left = gpu::sheet_shade(left, static_cast<int>(i), static_cast<float>(amounts[i]),
                                    static_cast<float>(sun_height));
        }
    }
    return {left.x, left.y};
}

double sheet_base(Sheet s) noexcept {
    return static_cast<double>(gpu::SHEET_BASE_M[static_cast<std::size_t>(s)]);
}

bool parse_sheets(std::string_view text, SheetAmounts& amounts) noexcept {
    SheetAmounts parsed = amounts;
    while (!text.empty()) {
        const std::string_view item = text.substr(0, text.find(','));
        text.remove_prefix(std::min(item.size() + 1, text.size()));
        const std::size_t equals = item.find('=');
        const std::optional<Sheet> sheet = parse_sheet(item.substr(0, equals));
        double amount = 0.0;
        if (!sheet || equals == std::string_view::npos ||
            !sim::parse_double(item.substr(equals + 1), amount) || !(amount >= 0.0) ||
            amount > 1.0) {
            return false;
        }
        parsed[static_cast<std::size_t>(*sheet)] = amount;
    }
    amounts = parsed;
    return true;
}

QualityNumbers quality_numbers(Quality q) noexcept {
    switch (q) {
        case Quality::Film: return {1.0, 0.5F, 0.0F, 6, 240.0F, 4, 4, 0.0F, 0.0F, 1024, 0};
        case Quality::Reference: return {1.0, 1.0F, 0.0F, 6, 240.0F, 4, 3, 0.0F, 0.5F, 256, 0};
        case Quality::High: return {1.0, 1.5F, 0.003F, 3, 220.0F, 4, 2, 0.0F, 0.8F, 160, 160};
        case Quality::Target: break;
        case Quality::Low: return {0.65, 2.0F, 0.005F, 2, 220.0F, 4, 2, 0.0F, 0.8F, 128, 96, 0.7F};
    }
    return {0.82, 2.0F, 0.005F, 2, 220.0F, 4, 2, 0.0F, 0.8F, 128, 128};
}

float glow_fade(double scatter) noexcept {
    return static_cast<float>(0.1 * std::pow(0.1, std::clamp(scatter, 0.0, 1.0)));
}

std::uint32_t effective_steps(std::uint32_t requested, Quality q) noexcept {
    constexpr std::uint32_t kFewest = 4;
    return std::clamp(requested != 0 ? requested : quality_numbers(q).steps, kFewest, kMostSteps);
}

double effective_scale(double requested, Quality q) noexcept {
    return requested > 0.0 ? requested : quality_numbers(q).march_scale;
}

Extent2 march_extent(Extent2 target, double scale) noexcept {
    const double s = std::clamp(scale, 0.05, 1.0);
    const auto scaled = [s](std::uint32_t v) {
        return std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(std::lround(v * s)));
    };
    return {scaled(target.width), scaled(target.height)};
}

Extent2 march_extent_by_angle(Extent2 target, std::span<const Fov> eyes, double scale) noexcept {
    double across = 0.0;
    double down = 0.0;
    for (const Fov& f : eyes) {
        across = std::max(across, std::atan(f.left) + std::atan(f.right));
        down = std::max(down, std::atan(f.up) + std::atan(f.down));
    }
    const auto pixels = [scale](double angle, std::uint32_t most) {
        const double full = most;
        return static_cast<std::uint32_t>(
            std::lround(std::clamp(angle * scale / kReferencePixelTan, 0.25 * full, full)));
    };
    return {pixels(across, target.width), pixels(down, target.height)};
}

}  // namespace viper::render::clouds
