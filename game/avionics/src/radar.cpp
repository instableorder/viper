#include <viper/avionics/radar.hpp>
#include <viper/core/dmath.hpp>
#include <viper/core/profile.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/track.hpp>
#include <viper/sim/world.hpp>

#include <algorithm>
#include <cmath>
#include <vector>

namespace viper::avionics {

namespace dm = core::dm;

namespace {

constexpr double kDeg = 0.017453292519943295;  // rad per degree
constexpr double kRadToDeg = 57.29577951308232;
constexpr double kSqrt3 = 1.7320508075688772;
// cos(60 deg): the gimbal limit as a dot product with the nose.
constexpr double kCosGimbal = 0.5;
constexpr double kTerrainStep = 1000.0;  // m between line-of-sight samples

// Purpose tags of the radar's random streams (World::make_stream).
constexpr std::uint64_t kPurposeDetect = 0x5241444152444554ULL;  // "RADARDET"
constexpr std::uint64_t kPurposeNoise = 0x524144524E4F4953ULL;   // "RADRNOIS"

// Approximately normal (mean 0, sigma 1): the sum of four uniforms, scaled.
// Only + and *, so it is the same on every platform.
double gauss(core::Pcg32& s) noexcept {
    double sum = 0.0;
    for (int i = 0; i < 4; ++i) {
        sum += s.next_double(-0.5, 0.5);
    }
    return sum * kSqrt3;
}

struct Detection {
    sim::SimId truth;
    sim::Vec3 ecef;
};

}  // namespace

// --- the detection law -------------------------------------------------------

double radar::pd_swerling1(double snr) noexcept {
    return dm::exp(kLnPfa / (1.0 + std::max(snr, 0.0)));
}

double radar::snr(double range, double rcs, double ref_range) noexcept {
    const double q = ref_range / range;
    const double q2 = q * q;
    return kSnr50 * (q2 * q2) * (rcs / kRefRcs);
}

double radar::rcs(const RcsTable& t, double aspect_deg) noexcept {
    const double a = std::clamp(aspect_deg, 0.0, 180.0);
    const double lo = a <= 90.0 ? t.nose : t.beam;
    const double hi = a <= 90.0 ? t.beam : t.tail;
    const double f = a <= 90.0 ? a / 90.0 : (a - 90.0) / 90.0;
    const double ln_lo = dm::log(lo);
    return dm::exp(ln_lo + f * (dm::log(hi) - ln_lo));
}

double radar::frame_seconds(int az_half_width_deg, int bars, double scan_rate) noexcept {
    return static_cast<double>(bars) * 2.0 * static_cast<double>(az_half_width_deg) / scan_rate;
}

// --- setup -------------------------------------------------------------------

Radar::Radar(sim::World& world, const sim::Vehicles& vehicles) : vehicles_(vehicles) {
    world.ecs().register_component<RadarState>();
    sim::register_tracks(world.ecs());
    sim::Tunables& t = world.tunables();
    ref_range_ = t.add({"radar.ref_range", 35.0, 5.0, 100.0, "nm",
                        "range where a 5 m^2 target has Pd 0.5 per look (estimated anchor)"});
    scan_rate_ = t.add({"radar.scan_rate", 60.0, 10.0, 200.0, "deg/s",
                        "antenna sweep rate in search (estimated)"});
    notch_speed_ = t.add({"radar.notch_speed", 30.0, 0.0, 100.0, "m/s",
                          "looking down, targets slower than this along the line of sight "
                          "hide in the clutter rejection (estimated)"});
    world.add_system(sim::RateGroup::Systems, "radar.scan", [this](sim::World& w) { scan(w); });
    world.on_command(command::kRadar,
                     [this](sim::World& w, const sim::Command& c) { apply(w, c); });
}

sim::Entity Radar::install(sim::World& world, sim::SimId platform) {
    sim::Ecs& ecs = world.ecs();
    const sim::Entity e = ecs.create<RadarState>();
    RadarState& s = ecs.get<RadarState>(e);
    s = RadarState{};  // create() zero-fills
    s.platform = platform;
    s.scan_az = -static_cast<double>(s.az_half_width);  // a frame starts at the left edge
    s.detect = world.make_stream(platform.value, kPurposeDetect);
    s.noise = world.make_stream(platform.value, kPurposeNoise);
    return e;
}

// --- controls ----------------------------------------------------------------

void Radar::apply(sim::World& world, const sim::Command& c) {
    sim::Ecs& ecs = world.ecs();
    std::vector<sim::SimId> switched_off;
    ecs.each<RadarState>([&](sim::Entity, RadarState& s) {
        const double v = c.value;
        switch (c.target) {
            case radar_setting::kPower:
                if (v == 0.0 && s.mode != RadarMode::Off) {
                    switched_off.push_back(s.platform);
                }
                s.mode = v != 0.0 ? RadarMode::Search : RadarMode::Off;
                break;
            case radar_setting::kAzWidth:
                if (v == 10.0 || v == 30.0 || v == 60.0) {
                    s.az_half_width = static_cast<std::uint8_t>(v);
                    s.scan_az = std::clamp(s.scan_az, -v, v);
                }
                break;
            case radar_setting::kBars:
                if (v == 1.0 || v == 2.0 || v == 4.0) {
                    s.bars = static_cast<std::uint8_t>(v);
                    if (s.bar >= s.bars) {
                        s.bar = 0;
                    }
                }
                break;
            case radar_setting::kElevation:
                s.elevation = std::clamp(v, -radar::kGimbalDeg, radar::kGimbalDeg);
                break;
            case radar_setting::kRangeScale:
                if (v == 10.0 || v == 20.0 || v == 40.0 || v == 80.0) {
                    s.range_scale = static_cast<std::uint8_t>(v);
                }
                break;
            default: break;
        }
    });
    for (const sim::SimId p : switched_off) {
        sim::drop_tracks(ecs, p, sim::SensorKind::Radar, [](const sim::Track&) { return true; });
    }
}

// --- scan --------------------------------------------------------------------

void Radar::scan(sim::World& world) {
    VIPER_PROFILE_ZONE("radar.scan");
    const std::vector<sim::Entity> radars = world.ecs().entities(sim::component_bit<RadarState>());
    if (radars.empty()) {
        return;
    }
    const std::vector<sim::VehicleState> vehicles = vehicles_.states(world);
    for (const sim::Entity e : radars) {
        scan_one(world, e, vehicles);
    }
}

bool Radar::masked(const sim::Vec3& from, const sim::Vec3& to) const {
    if (ground_ == nullptr) {
        return false;
    }
    const sim::Vec3 d = to - from;
    const double range = sim::norm(d);
    const sim::Vec3 u = d / range;
    sim::Vec3 up;
    const auto samples = static_cast<int>(range / kTerrainStep);
    for (int i = 1; i <= samples; ++i) {
        if (ground_->height_above(from + u * (kTerrainStep * static_cast<double>(i)), up) < 0.0) {
            return true;
        }
    }
    return false;
}

void Radar::scan_one(sim::World& world, sim::Entity radar_entity,
                     const std::vector<sim::VehicleState>& vehicles) {
    sim::Ecs& ecs = world.ecs();
    RadarState& s = ecs.get<RadarState>(radar_entity);
    if (s.mode == RadarMode::Off) {
        return;
    }
    const auto own = std::find_if(vehicles.begin(), vehicles.end(),
                                  [&](const sim::VehicleState& v) { return v.id == s.platform; });
    if (own == vehicles.end()) {
        return;  // the platform is gone
    }
    const sim::Tunables& tun = world.tunables();
    const double ref_range = tun.get(ref_range_) * radar::kNmToM;
    const double rate = tun.get(scan_rate_);
    const double notch = tun.get(notch_speed_);

    // Horizon-stabilised frame: x level along the heading, y right, z down.
    const sim::geo::Geodetic g = sim::geo::to_geodetic(own->ecef);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
    const sim::Vec3 nose = sim::rotate(own->attitude, {1.0, 0.0, 0.0});
    const double fn = sim::dot(nose, ned.north);
    const double fe = sim::dot(nose, ned.east);
    const double level = std::sqrt(fn * fn + fe * fe);
    const sim::Vec3 hx = level > 1e-9 ? (ned.north * fn + ned.east * fe) / level : ned.north;
    const sim::Vec3 hy = sim::cross(ned.down, hx);

    // This tick's sweep of the current bar.
    const double half_width = s.az_half_width;
    const double bar_el =
        s.elevation + (0.5 * static_cast<double>(s.bars - 1) - static_cast<double>(s.bar)) *
                          radar::kElBeamwidthDeg;
    const double from_az = s.scan_az;
    double to_az = from_az + static_cast<double>(s.scan_dir) * rate *
                                 (static_cast<double>(sim::divisor(sim::RateGroup::Systems)) *
                                  sim::kTickSeconds);
    bool edge = false;
    if (to_az >= half_width) {
        to_az = half_width;
        edge = true;
    } else if (to_az <= -half_width) {
        to_az = -half_width;
        edge = true;
    }
    const double lo = std::min(from_az, to_az);
    const double hi = std::max(from_az, to_az);
    constexpr double kHalfBar = 0.5 * radar::kElBeamwidthDeg;

    std::vector<Detection> found;
    for (const sim::VehicleState& v : vehicles) {
        if (v.id == s.platform) {
            continue;
        }
        const sim::Vec3 rel = v.ecef - own->ecef;
        const double lx = sim::dot(rel, hx);
        const double ly = sim::dot(rel, hy);
        const double lz = sim::dot(rel, ned.down);
        const double az = dm::atan2(ly, lx) * kRadToDeg;
        const double el = dm::atan2(-lz, std::sqrt(lx * lx + ly * ly)) * kRadToDeg;
        if (az < lo || az >= hi || el < bar_el - kHalfBar || el >= bar_el + kHalfBar) {
            continue;  // the beam does not cross it on this tick
        }
        const double range = sim::norm(rel);
        const sim::Vec3 u = rel / range;
        if (sim::dot(u, nose) < kCosGimbal) {
            continue;  // outside the gimbal: the antenna cannot point there
        }

        // One look: one draw, whatever happens next.
        ++s.looks;
        const double draw = s.detect.next_double(0.0, 1.0);
        if (range > radar::kMaxRangeNm * radar::kNmToM || masked(own->ecef, v.ecef)) {
            continue;
        }
        // Looking down, ground behind the target fills the beam: a target
        // slow along the line of sight sits in the clutter rejection.
        if (el < 0.0 && std::abs(sim::dot(v.velocity, u)) < notch) {
            continue;
        }
        const sim::Vec3 target_nose = sim::rotate(v.attitude, {1.0, 0.0, 0.0});
        const double aspect =
            dm::acos(std::clamp(-sim::dot(target_nose, u), -1.0, 1.0)) * kRadToDeg;
        const auto table = rcs_.find(v.kind);
        const double sigma =
            radar::rcs(table != rcs_.end() ? table->second : radar::RcsTable{}, aspect);
        if (draw >= radar::pd_swerling1(radar::snr(range, sigma, ref_range))) {
            continue;
        }

        // Detected: the measured position, with range and angle noise.
        const double dr = gauss(s.noise) * radar::kSearchRangeSigma;
        const double da = gauss(s.noise) * radar::kSearchAngleSigmaDeg * kDeg;
        const double de = gauss(s.noise) * radar::kSearchAngleSigmaDeg * kDeg;
        sim::Vec3 across = sim::cross(ned.down, u);
        const double across_len = sim::norm(across);
        across = across_len > 1e-9 ? across / across_len : hy;
        const sim::Vec3 vertical = sim::cross(u, across);
        found.push_back(
            {v.id, own->ecef + u * (range + dr) + across * (range * da) + vertical * (range * de)});
    }

    // Advance the antenna; at an edge, turn round and step to the next bar.
    s.scan_az = to_az;
    if (edge) {
        s.scan_dir = static_cast<std::int8_t>(-s.scan_dir);
        if (++s.bar >= s.bars) {
            s.bar = 0;
            ++s.frames;
        }
    }

    // Write the detections and age out search tracks not seen for two frames.
    const sim::SimId platform = s.platform;
    const sim::Tick now = world.tick();
    const double frame_s = radar::frame_seconds(s.az_half_width, s.bars, rate);
    const auto memory = static_cast<sim::Tick>(frame_s * 2.0 * sim::kBaseRateHz) + sim::kBaseRateHz;
    for (const Detection& d : found) {
        const sim::Entity te =
            sim::find_track_entity(ecs, platform, sim::SensorKind::Radar, d.truth);
        if (te.is_null()) {
            sim::Track t;
            t.id = ecs.get<RadarState>(radar_entity).next_track_id++;
            t.platform = platform;
            t.sensor = sim::SensorKind::Radar;
            t.state = sim::TrackState::Search;
            t.last_seen = now;
            t.ecef = d.ecef;
            t.truth = d.truth;
            (void)sim::create_track(ecs, t);
        } else {
            sim::Track& t = ecs.get<sim::Track>(te);
            t.last_seen = now;
            t.ecef = d.ecef;
        }
    }
    sim::drop_tracks(ecs, platform, sim::SensorKind::Radar, [&](const sim::Track& t) {
        return t.state == sim::TrackState::Search && now - t.last_seen > memory;
    });
}

}  // namespace viper::avionics
