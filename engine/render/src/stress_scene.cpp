#include <viper/core/binary_io.hpp>
#include <viper/core/dmath.hpp>
#include <viper/core/hash.hpp>
#include <viper/core/pcg.hpp>
#include <viper/render/stress_scene.hpp>
#include <viper/sim/geo.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <format>

namespace viper::render::stress {

namespace {

constexpr std::array<char, 8> kMagic{'V', 'S', 'C', 'E', 'N', 'E', '0', '1'};
constexpr std::size_t kHeaderBytes = 80;
constexpr std::size_t kTrailerBytes = 8;
// Every point of a ring or ribbon takes 8 bytes: a count that cannot fit in
// what is left of the file is corrupt, whatever it says.
constexpr std::size_t kPointBytes = 8;

}  // namespace

std::uint64_t scene_hash(std::span<const std::uint8_t> bytes) noexcept {
    core::StateHasher h;
    for (const std::uint8_t b : bytes) {
        h.add_byte(b);
    }
    return h.value();
}

std::vector<std::uint8_t> write_scene(const SceneFile& scene) {
    core::ByteWriter w;
    w.put_bytes(std::span{reinterpret_cast<const std::uint8_t*>(kMagic.data()), kMagic.size()});
    w.put(kSceneVersion);
    w.put(std::uint32_t{0});
    w.put(scene.anchor.latitude_deg);
    w.put(scene.anchor.longitude_deg);
    w.put(scene.anchor.height_m);
    w.put(scene.anchor.m_per_deg_lat);
    w.put(scene.anchor.m_per_deg_lon);
    w.put(scene.seed);
    w.put(static_cast<std::uint32_t>(scene.buildings.size()));
    w.put(static_cast<std::uint32_t>(scene.ribbons.size()));
    w.put(static_cast<std::uint32_t>(scene.trees.size()));
    w.put(std::uint32_t{0});
    for (const Building& b : scene.buildings) {
        w.put(b.east);
        w.put(b.north);
        w.put(b.height_m);
        w.put(static_cast<std::uint32_t>(b.ring.size()));
        for (const float2& p : b.ring) {
            w.put(p.x);
            w.put(p.y);
        }
    }
    for (const Ribbon& r : scene.ribbons) {
        w.put(static_cast<std::uint32_t>(r.kind));
        w.put(r.width_m);
        w.put(static_cast<std::uint32_t>(r.points.size()));
        for (const float2& p : r.points) {
            w.put(p.x);
            w.put(p.y);
        }
    }
    for (const TreeRecord& t : scene.trees) {
        w.put(t.east);
        w.put(t.north);
        w.put(t.scale);
        w.put(t.yaw);
    }
    const std::uint64_t hash = scene_hash(w.bytes());
    w.put(hash);
    return w.take();
}

bool read_scene(std::span<const std::uint8_t> bytes, SceneFile& out, std::string& error) {
    if (bytes.size() < kHeaderBytes + kTrailerBytes) {
        error = "too short for a scene file";
        return false;
    }
    if (std::memcmp(bytes.data(), kMagic.data(), kMagic.size()) != 0) {
        error = "not a stress scene file (bad magic)";
        return false;
    }
    const std::span<const std::uint8_t> body = bytes.first(bytes.size() - kTrailerBytes);
    core::ByteReader tail{bytes.last(kTrailerBytes)};
    if (tail.get<std::uint64_t>() != scene_hash(body)) {
        error = "checksum mismatch (the file is damaged or was cut short)";
        return false;
    }
    core::ByteReader r{body};
    (void)r.get_bytes(kMagic.size());
    const auto version = r.get<std::uint32_t>();
    if (version != kSceneVersion) {
        error = std::format("scene file version {} (this build reads {})", version, kSceneVersion);
        return false;
    }
    (void)r.get<std::uint32_t>();  // flags
    SceneFile s;
    s.anchor.latitude_deg = r.get<double>();
    s.anchor.longitude_deg = r.get<double>();
    s.anchor.height_m = r.get<double>();
    s.anchor.m_per_deg_lat = r.get<double>();
    s.anchor.m_per_deg_lon = r.get<double>();
    s.seed = r.get<std::uint64_t>();
    const auto buildings = r.get<std::uint32_t>();
    const auto ribbons = r.get<std::uint32_t>();
    const auto trees = r.get<std::uint32_t>();
    (void)r.get<std::uint32_t>();
    if (!(s.anchor.m_per_deg_lat > 0.0) || !(s.anchor.m_per_deg_lon > 0.0)) {
        error = "the anchor's projection is missing";
        return false;
    }
    // Smallest possible records: a building 16 bytes, a ribbon 12, a tree 16.
    if (std::uint64_t{buildings} * 16 + std::uint64_t{ribbons} * 12 + std::uint64_t{trees} * 16 >
        r.remaining()) {
        error = "the counts in the header do not fit the file";
        return false;
    }
    s.buildings.reserve(buildings);
    for (std::uint32_t i = 0; i < buildings && r.ok(); ++i) {
        Building b;
        b.east = r.get<float>();
        b.north = r.get<float>();
        b.height_m = r.get<float>();
        const auto n = r.get<std::uint32_t>();
        if (std::uint64_t{n} * kPointBytes > r.remaining()) {
            r.fail();
            break;
        }
        b.ring.resize(n);
        for (float2& p : b.ring) {
            p.x = r.get<float>();
            p.y = r.get<float>();
        }
        s.buildings.push_back(std::move(b));
    }
    s.ribbons.reserve(ribbons);
    for (std::uint32_t i = 0; i < ribbons && r.ok(); ++i) {
        Ribbon rb;
        const auto kind = r.get<std::uint32_t>();
        if (kind > static_cast<std::uint32_t>(RibbonKind::Waterway)) {
            r.fail();
            break;
        }
        rb.kind = static_cast<RibbonKind>(kind);
        rb.width_m = r.get<float>();
        const auto n = r.get<std::uint32_t>();
        if (std::uint64_t{n} * kPointBytes > r.remaining()) {
            r.fail();
            break;
        }
        rb.points.resize(n);
        for (float2& p : rb.points) {
            p.x = r.get<float>();
            p.y = r.get<float>();
        }
        s.ribbons.push_back(std::move(rb));
    }
    if (r.ok() && std::uint64_t{trees} * sizeof(TreeRecord) != r.remaining()) {
        r.fail();
    }
    s.trees.reserve(trees);
    for (std::uint32_t i = 0; i < trees && r.ok(); ++i) {
        TreeRecord t;
        t.east = r.get<float>();
        t.north = r.get<float>();
        t.scale = r.get<float>();
        t.yaw = r.get<float>();
        s.trees.push_back(t);
    }
    if (!r.ok() || !r.at_end()) {
        error = "the records do not match the header's counts";
        return false;
    }
    out = std::move(s);
    return true;
}

bool load_scene(const std::filesystem::path& path, SceneFile& out, std::string& error) {
    std::vector<std::uint8_t> bytes;
    if (!core::read_file(path, bytes)) {
        error = std::format("cannot read {}", path.string());
        return false;
    }
    return read_scene(bytes, out, error);
}

Anchor test_scene_anchor() {
    constexpr double kLat = 36.236;
    constexpr double kLon = -115.040;
    constexpr double kDegToRad = core::dm::kPi / 180.0;
    const double s = core::dm::sin(kLat * kDegToRad);
    const double c = core::dm::cos(kLat * kDegToRad);
    const double w = std::sqrt(1.0 - sim::geo::kE2 * s * s);
    Anchor a;
    a.latitude_deg = kLat;
    a.longitude_deg = kLon;
    a.height_m = 0.0;
    // Meridian and prime-vertical radii of the WGS-84 ellipsoid.
    a.m_per_deg_lat = kDegToRad * sim::geo::kSemiMajor * (1.0 - sim::geo::kE2) / (w * w * w);
    a.m_per_deg_lon = kDegToRad * sim::geo::kSemiMajor * c / w;
    return a;
}

SceneFile make_test_scene(const Anchor& anchor, std::uint64_t seed) {
    SceneFile s;
    s.anchor = anchor;
    s.seed = seed;
    core::Pcg32 rng{seed, 1};
    const auto unit = [&rng] { return static_cast<float>(rng.next_double(0.0, 1.0)); };

    // A grid of blocks, every third one L-shaped, 10 to 90 m tall.
    constexpr int kGrid = 10;
    constexpr float kPitch = 60.0F;
    for (int j = 0; j < kGrid; ++j) {
        for (int i = 0; i < kGrid; ++i) {
            Building b;
            b.east = (static_cast<float>(i) - 0.5F * (kGrid - 1)) * kPitch;
            b.north = (static_cast<float>(j) - 0.5F * (kGrid - 1)) * kPitch + 80.0F;
            b.height_m = 10.0F + 80.0F * unit();
            const float w = 14.0F + 8.0F * unit();
            const float d = 12.0F + 8.0F * unit();
            if ((i + j) % 3 == 0) {
                b.ring = {{-w, -d}, {w, -d}, {w, 0.0F}, {0.0F, 0.0F}, {0.0F, d}, {-w, d}};
            } else {
                b.ring = {{-w, -d}, {w, -d}, {w, d}, {-w, d}};
            }
            s.buildings.push_back(std::move(b));
        }
    }
    Ribbon road;
    road.kind = RibbonKind::Road;
    road.width_m = 12.0F;
    road.points = {{-450.0F, -20.0F}, {-150.0F, -20.0F}, {150.0F, 10.0F}, {450.0F, 10.0F}};
    s.ribbons.push_back(std::move(road));
    Ribbon stream;
    stream.kind = RibbonKind::Waterway;
    stream.width_m = 6.0F;
    stream.points = {{-300.0F, 450.0F}, {-100.0F, 150.0F}, {100.0F, -150.0F}, {300.0F, -450.0F}};
    s.ribbons.push_back(std::move(stream));

    for (int k = 0; k < 4000; ++k) {
        TreeRecord t;
        t.east = (unit() - 0.5F) * 1100.0F;
        t.north = (unit() - 0.5F) * 1100.0F;
        t.scale = 0.6F + 0.8F * unit();
        t.yaw = unit() * static_cast<float>(core::dm::kTwoPi);
        s.trees.push_back(t);
    }
    return s;
}

}  // namespace viper::render::stress
