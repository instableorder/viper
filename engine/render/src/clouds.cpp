#include <viper/render/clouds.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <shared.h>

namespace viper::render::clouds {

namespace {

// Where the anchor is, and what place of the field lies there.
constexpr double kAnchorLat = 36.12;
constexpr double kAnchorLon = -115.18;
constexpr std::array<double, 2> kAnchorPlace{9169.0, 2641.0};

constexpr double kLowestSun = 0.035;  // sine of the height
constexpr double kDegrees = 57.29577951308232;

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

FieldEye field_eye(const sim::Vec3& eye_ecef, const sim::Vec3& up, double height_m, double planet_m,
                   double repeat, const std::array<double, 2>& drift) noexcept {
    const FieldFrame& f = field_frame();
    const std::array<const sim::Vec3*, 2> axes{&f.east, &f.north};
    FieldEye e;
    for (std::size_t i = 0; i < 2; ++i) {
        const double at = sim::dot(eye_ecef - f.anchor, *axes[i]) + kAnchorPlace[i] - drift[i];
        e.place[i] = static_cast<float>(at - repeat * std::round(at / repeat));
        e.offset[i] = static_cast<float>(sim::dot(up, *axes[i]) * (planet_m + height_m));
    }
    return e;
}

std::array<double, 2> degrees_at(double x, double y) noexcept {
    // Down from the plane onto the ellipsoid, which is a sphere so near by. Twice, as "down" is not
    // the same there.
    constexpr double kRadius = 6.371e6;
    const FieldFrame& f = field_frame();
    const sim::Vec3 up = sim::cross(f.east, f.north);
    const double east = x - kAnchorPlace[0];
    const double north = y - kAnchorPlace[1];
    const double down =
        kRadius - std::sqrt(std::max(kRadius * kRadius - east * east - north * north, 0.0));
    const sim::geo::Geodetic at =
        sim::geo::to_geodetic(f.anchor + f.east * east + f.north * north - up * down);
    return {at.latitude.si() * kDegrees, at.longitude.si() * kDegrees};
}

std::array<double, 2> plane_at(double latitude, double longitude) noexcept {
    const FieldFrame& f = field_frame();
    const sim::Vec3 at =
        sim::geo::to_ecef({sim::degrees(latitude), sim::degrees(longitude), sim::metres(0.0)});
    return {sim::dot(at - f.anchor, f.east) + kAnchorPlace[0],
            sim::dot(at - f.anchor, f.north) + kAnchorPlace[1]};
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

QualityNumbers quality_numbers(Quality q) noexcept {
    switch (q) {
        case Quality::Film: return {1.0, 0.0F, 1024, 0};
        case Quality::Reference: return {1.0, 0.5F, 256, 0};
        case Quality::High: return {1.0, 0.8F, 160, 160, 1.0F, 1.0F, 640};
        case Quality::Target: break;
        case Quality::Low: return {0.65, 0.8F, 128, 96, 0.7F, 0.65F, 320};
    }
    return {0.82, 0.8F, 128, 128, 1.0F, 0.5F, 320};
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

std::vector<RayCounts> ray_counts(std::span<const std::uint32_t> totals) {
    constexpr std::array<std::string_view, VIPER_RAYS_MARCHES> kMarches{"near", "shared", "far"};
    std::vector<RayCounts> all;
    for (std::size_t m = 0; m < kMarches.size(); ++m) {
        const auto of = totals.subspan(m * VIPER_RAYS_TOTALS, VIPER_RAYS_TOTALS);
        if (of[0] == 0) {
            continue;
        }
        RayCounts c;
        c.march = kMarches[m];
        c.rays = of[0];
        c.looking = of[1];
        const std::array<RayCounts::Looks*, 3> kinds{&c.air, &c.cloud, &c.light};
        for (std::size_t k = 0; k < kinds.size(); ++k) {
            const double looks = of[2 + k];
            const double runs = of[5 + k] / 16.0;
            *kinds[k] = {.each = looks / std::max(of[1], 1U),
                         .busy = runs > 0.0 ? looks / (runs * of[8]) : 0.0,
                         .runs = 1.0e-6 * runs};
        }
        const auto under = [&](double share) {
            double left = share * of[1];
            std::uint32_t bin = 0;
            for (; bin < VIPER_RAYS_BINS - 1; ++bin) {
                left -= of[VIPER_RAYS_BINS_AT + bin];
                if (left <= 0.0) {
                    break;
                }
            }
            return (bin + 1) * VIPER_RAYS_BIN;
        };
        c.median = under(0.5);
        c.most = under(0.99);
        all.push_back(c);
    }
    return all;
}

std::string ray_text(const RayCounts& c) {
    const auto looks = [](const RayCounts::Looks& l) {
        return std::format("{:.1f} ({:.2f} M runs, {:.0f} % busy)", l.each, l.runs, 100.0 * l.busy);
    };
    return std::format(
        "{} march: {} k rays, {:.0f} % look for cloud; each of those {} in air, {} in cloud, {} at "
        "light; half under {} looks, 99 % under {}",
        c.march, c.rays / 1000, 100.0 * c.looking / std::max(c.rays, 1U), looks(c.air),
        looks(c.cloud), looks(c.light), c.median, c.most);
}

SharedView shared_view(std::span<const Mat3d> ecef_to_eyes, std::span<const Fov> fovs) noexcept {
    sim::Vec3 ahead{};
    sim::Vec3 down{};
    for (const Mat3d& m : ecef_to_eyes) {
        ahead = ahead + m.r[2];
        down = down + m.r[1];
    }
    ahead = sim::normalized(ahead);
    const sim::Vec3 right = sim::normalized(sim::cross(down, ahead));
    SharedView all{.axes = {{right, sim::cross(ahead, right), ahead}},
                   .fov = {-1e9, -1e9, -1e9, -1e9}};
    // The edges of an eye's image are straight lines in any other, too: its corners say it all.
    for (std::size_t i = 0; i < fovs.size(); ++i) {
        for (const double x : {-fovs[i].left, fovs[i].right}) {
            for (const double y : {-fovs[i].up, fovs[i].down}) {
                const sim::Vec3 d =
                    all.axes * (ecef_to_eyes[i].transposed() * sim::Vec3{x, y, 1.0});
                all.fov.left = std::max(all.fov.left, -d.x / d.z);
                all.fov.right = std::max(all.fov.right, d.x / d.z);
                all.fov.up = std::max(all.fov.up, -d.y / d.z);
                all.fov.down = std::max(all.fov.down, d.y / d.z);
            }
        }
    }
    return all;
}

Extent2 shared_extent(Extent2 march, std::span<const Fov> fovs, const Fov& shared) noexcept {
    const auto across = [](const Fov& f) { return std::atan(f.left) + std::atan(f.right); };
    const auto down = [](const Fov& f) { return std::atan(f.up) + std::atan(f.down); };
    double widest = 0.0;
    double highest = 0.0;
    for (const Fov& f : fovs) {
        widest = std::max(widest, across(f));
        highest = std::max(highest, down(f));
    }
    return {static_cast<std::uint32_t>(std::lround(march.width * across(shared) / widest)),
            static_cast<std::uint32_t>(std::lround(march.height * down(shared) / highest))};
}

}  // namespace viper::render::clouds
