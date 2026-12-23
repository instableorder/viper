#include <viper/avionics/radar.hpp>
#include <viper/core/dmath.hpp>
#include <viper/core/profile.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/track.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>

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
constexpr double kCursorScale = 65536.0;
// The emitter's radiated power in game units. Nothing reads it yet (W13's
// support conditions check on and kind only), so a nominal 1.0 until a
// consumer sets a scale.
constexpr double kEmitterPower = 1.0;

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

double wrap180(double deg) noexcept {
    return dm::wrap_pi(deg * kDeg) * kRadToDeg;
}

struct Detection {
    sim::SimId truth;
    sim::Vec3 ecef;
};

// The lock seam (W13): the platform radiates a track radar on the target and
// designates it, so a launcher-support system can read Emitter and
// Designation. Added on first write; the values are the radar's own
// knowledge — the track's filtered position and the beam direction in the
// platform's body axes.
void write_lock(sim::Ecs& ecs, sim::SimId platform, sim::SimId target, sim::Vec3 point_ecef,
                const sim::Vec3& boresight_body) {
    const sim::Entity e = ecs.find(platform);
    if (e.is_null()) {
        return;  // the platform is gone
    }
    if (!ecs.has<world::Emitter>(e)) {
        ecs.add<world::Emitter>(e, world::Emitter{});
    }
    if (!ecs.has<world::Designation>(e)) {
        ecs.add<world::Designation>(e, world::Designation{});
    }
    world::Emitter& em = ecs.get<world::Emitter>(e);
    em.kind = world::emitter::kTrackRadar;
    em.on = 1;
    em.power = kEmitterPower;
    em.boresight_body = boresight_body;
    em.beam_half_angle = 0.5 * radar::kAzBeamwidthDeg * kDeg;
    em.gimbal_limit = radar::kGimbalDeg * kDeg;
    world::Designation& de = ecs.get<world::Designation>(e);
    de.target = target;
    de.point_ecef = point_ecef;
    de.kind = world::designation::kTrack;
}

// The lock is over: the emitter stops radiating and the designation is
// cleared. The components stay on the entity: they describe the airframe,
// not the lock.
void clear_lock(sim::Ecs& ecs, sim::SimId platform) {
    const sim::Entity e = ecs.find(platform);
    if (e.is_null()) {
        return;
    }
    if (ecs.has<world::Emitter>(e)) {
        ecs.get<world::Emitter>(e).on = 0;
    }
    if (ecs.has<world::Designation>(e)) {
        world::Designation& de = ecs.get<world::Designation>(e);
        de.kind = world::designation::kNone;
        de.target = {};
    }
}

// Back to search: the locked or acquiring track becomes a plain search
// track again (it ages out unless the scan sees it), the antenna resumes
// the scan from where it points.
void end_lock(sim::Ecs& ecs, RadarState& s) {
    const sim::Entity te =
        sim::find_track_entity(ecs, s.platform, sim::SensorKind::Radar, s.target);
    if (!te.is_null()) {
        sim::Track& t = ecs.get<sim::Track>(te);
        t.state = sim::TrackState::Search;
        t.primary = false;
        t.has_velocity = false;
        t.velocity = {};
        t.range_rate = 0.0;
    }
    s.mode = RadarMode::Search;
    s.target_track = 0;
    s.target = {};
    s.acquire_hits = 0;
    clear_lock(ecs, s.platform);
    const double w = s.az_half_width;
    s.scan_az = std::clamp(s.scan_az, -w, w);
}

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

double radar::pack_cursor(double range_m, double az_deg) noexcept {
    const double r = std::floor(std::clamp(range_m, 0.0, 200000.0) + 0.5);
    const double a = std::floor((std::clamp(az_deg, -180.0, 180.0) + 180.0) * 100.0 + 0.5);
    return r * kCursorScale + a;
}

void radar::unpack_cursor(double value, double& range_m, double& az_deg) noexcept {
    range_m = std::floor(value / kCursorScale);
    az_deg = (value - range_m * kCursorScale) / 100.0 - 180.0;
}

// --- setup -------------------------------------------------------------------

Radar::Radar(sim::World& world, const sim::Vehicles& vehicles) : vehicles_(vehicles) {
    world.ecs().register_component<RadarState>();
    // The radar writes the shared emitter/designation components while it
    // holds a lock; registering them here keeps worlds without a radar
    // unchanged (an empty column is not saved, hashed or snapshotted).
    world.ecs().register_component<world::Emitter>();
    world.ecs().register_component<world::Designation>();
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

// --- geometry ----------------------------------------------------------------

Radar::Frame Radar::frame_of(const sim::Vec3& ecef, const sim::Vec3& velocity,
                             const sim::Quat& attitude) {
    const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(g.latitude, g.longitude);
    Frame f;
    f.origin = ecef;
    f.velocity = velocity;
    f.nose = sim::rotate(attitude, {1.0, 0.0, 0.0});
    const double fn = sim::dot(f.nose, ned.north);
    const double fe = sim::dot(f.nose, ned.east);
    const double level = std::sqrt(fn * fn + fe * fe);
    f.x = level > 1e-9 ? (ned.north * fn + ned.east * fe) / level : ned.north;
    f.z = ned.down;
    f.y = sim::cross(f.z, f.x);
    return f;
}

Radar::Frame Radar::frame_of(const sim::VehicleState& v) {
    return frame_of(v.ecef, v.velocity, v.attitude);
}

Radar::Geometry Radar::geometry(const Frame& f, const sim::Vec3& ecef) {
    const sim::Vec3 rel = ecef - f.origin;
    const double lx = sim::dot(rel, f.x);
    const double ly = sim::dot(rel, f.y);
    const double lz = sim::dot(rel, f.z);
    Geometry g;
    g.range = sim::norm(rel);
    g.u = rel / g.range;
    g.az = dm::atan2(ly, lx) * kRadToDeg;
    g.el = dm::atan2(-lz, std::sqrt(lx * lx + ly * ly)) * kRadToDeg;
    return g;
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

// One look at a target: range, terrain, notch, then the Swerling 1 draw.
bool Radar::detects(const sim::VehicleState& v, const Frame& f, const Geometry& g, double draw,
                    double ref_range, double notch) const {
    if (g.range > radar::kMaxRangeNm * radar::kNmToM || masked(f.origin, v.ecef)) {
        return false;
    }
    // Looking down, ground behind the target fills the beam: a target slow
    // along the line of sight sits in the clutter rejection.
    if (g.el < 0.0 && std::abs(sim::dot(v.velocity, g.u)) < notch) {
        return false;
    }
    const sim::Vec3 target_nose = sim::rotate(v.attitude, {1.0, 0.0, 0.0});
    const double aspect = dm::acos(std::clamp(-sim::dot(target_nose, g.u), -1.0, 1.0)) * kRadToDeg;
    const auto table = rcs_.find(v.kind);
    const double sigma =
        radar::rcs(table != rcs_.end() ? table->second : radar::RcsTable{}, aspect);
    return draw < radar::pd_swerling1(radar::snr(g.range, sigma, ref_range));
}

namespace {

// A measured position: the true one with range and angle noise.
sim::Vec3 measure(core::Pcg32& noise, const Radar::Frame& f, const sim::Vec3& u, double range,
                  double range_sigma, double angle_sigma_deg) {
    const double dr = gauss(noise) * range_sigma;
    const double da = gauss(noise) * angle_sigma_deg * kDeg;
    const double de = gauss(noise) * angle_sigma_deg * kDeg;
    sim::Vec3 across = sim::cross(f.z, u);
    const double across_len = sim::norm(across);
    across = across_len > 1e-9 ? across / across_len : f.y;
    const sim::Vec3 vertical = sim::cross(u, across);
    return f.origin + u * (range + dr) + across * (range * da) + vertical * (range * de);
}

}  // namespace

// --- controls ----------------------------------------------------------------

void Radar::apply(sim::World& world, const sim::Command& c) {
    sim::Ecs& ecs = world.ecs();
    std::vector<sim::SimId> switched_off;
    std::vector<sim::Entity> radars = ecs.entities(sim::component_bit<RadarState>());
    for (const sim::Entity e : radars) {
        RadarState& s = ecs.get<RadarState>(e);
        const double v = c.value;
        switch (c.target) {
            case radar_setting::kPower:
                if (v == 0.0 && s.mode != RadarMode::Off) {
                    switched_off.push_back(s.platform);
                    s.target_track = 0;
                    s.target = {};
                    s.acquire_hits = 0;
                    clear_lock(ecs, s.platform);
                }
                if (v == 0.0 || s.mode == RadarMode::Off) {
                    s.mode = v != 0.0 ? RadarMode::Search : RadarMode::Off;
                }
                break;
            case radar_setting::kAzWidth:
                if (v == 10.0 || v == 30.0 || v == 60.0) {
                    s.az_half_width = static_cast<std::uint8_t>(v);
                    if (s.mode == RadarMode::Search) {
                        s.scan_az = std::clamp(s.scan_az, -v, v);
                    }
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
            case radar_setting::kDesignate:
                if (s.mode == RadarMode::Search) {
                    designate(world, s, v);
                }
                break;
            case radar_setting::kBreakLock:
                if (s.mode == RadarMode::Acquire || s.mode == RadarMode::Track) {
                    end_lock(ecs, s);
                }
                break;
            default: break;
        }
    }
    for (const sim::SimId p : switched_off) {
        sim::drop_tracks(ecs, p, sim::SensorKind::Radar, [](const sim::Track&) { return true; });
    }
}

// TMS up: start acquiring the search track nearest the cursor, if one is
// within the gate. The platform is its own entity in the world: its frame
// comes from the published world::Kinematics, not from the vehicles roster
// (the same source Radar::scan reads, so a designate agrees with the scan).
void Radar::designate(const sim::World& world, RadarState& s, double cursor) const {
    const sim::Ecs& ecs = world.ecs();
    const sim::Entity plat = ecs.find(s.platform);
    if (plat.is_null() || !ecs.has<world::Kinematics>(plat)) {
        return;  // the platform is gone
    }
    const world::Kinematics& kin = ecs.get<world::Kinematics>(plat);
    double cursor_range = 0.0;
    double cursor_az = 0.0;
    radar::unpack_cursor(cursor, cursor_range, cursor_az);
    const Frame f = frame_of(kin.ecef, kin.velocity, kin.attitude);
    const sim::Track* best = nullptr;
    double best_score = 2.0;  // inside the gate: at most 1 + 1
    const std::vector<sim::Track> tracks = sim::tracks_of(world, s.platform);
    for (const sim::Track& t : tracks) {
        if (t.sensor != sim::SensorKind::Radar) {
            continue;
        }
        const Geometry g = geometry(f, t.ecef);
        const double dr = (g.range - cursor_range) / (radar::kGateRangeNm * radar::kNmToM);
        const double da = wrap180(g.az - cursor_az) / radar::kGateAzDeg;
        if (std::abs(dr) > 1.0 || std::abs(da) > 1.0) {
            continue;
        }
        const double score = dr * dr + da * da;
        if (score < best_score) {
            best_score = score;
            best = &t;
        }
    }
    if (best == nullptr) {
        return;
    }
    s.mode = RadarMode::Acquire;
    s.target_track = best->id;
    s.target = best->truth;  // the return the antenna now points at
    s.acquire_start = world.tick();
    s.acquire_hits = 0;
    s.next_look = world.tick();
}

// --- each Systems tick ---------------------------------------------------------

void Radar::scan(sim::World& world) {
    VIPER_PROFILE_ZONE("radar.scan");
    sim::Ecs& ecs = world.ecs();
    const std::vector<sim::Entity> radars = ecs.entities(sim::component_bit<RadarState>());
    if (radars.empty()) {
        return;
    }
    // The targets come from the vehicles roster; the platform is its own
    // entity in the world, read from the world::Kinematics the flight
    // publishes every tick — a scenario harness keeps the jet out of the
    // roster it hands the radar, and the live app's jet publishes the same
    // state the roster would collect. The scan runs before the tick's
    // physics, so at worst the frame is one tick stale: irrelevant at radar
    // ranges. No wall clock, no extra state (DR-02).
    const std::vector<sim::VehicleState> vehicles = vehicles_.states(world);
    for (const sim::Entity e : radars) {
        const RadarState& s = ecs.get<RadarState>(e);
        if (s.mode == RadarMode::Off) {
            continue;
        }
        const sim::Entity plat = ecs.find(s.platform);
        if (plat.is_null() || !ecs.has<world::Kinematics>(plat)) {
            continue;  // the platform is gone
        }
        const world::Kinematics& kin = ecs.get<world::Kinematics>(plat);
        const Frame f = frame_of(kin.ecef, kin.velocity, kin.attitude);
        if (s.mode == RadarMode::Search) {
            search(world, e, f, vehicles);
        } else {
            track(world, e, f, kin.attitude, vehicles);
        }
    }
}

void Radar::search(sim::World& world, sim::Entity radar_entity, const Frame& f,
                   const std::vector<sim::VehicleState>& vehicles) {
    sim::Ecs& ecs = world.ecs();
    RadarState& s = ecs.get<RadarState>(radar_entity);
    const sim::Tunables& tun = world.tunables();
    const double ref_range = tun.get(ref_range_) * radar::kNmToM;
    const double rate = tun.get(scan_rate_);
    const double notch = tun.get(notch_speed_);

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
        const Geometry g = geometry(f, v.ecef);
        if (g.az < lo || g.az >= hi || g.el < bar_el - kHalfBar || g.el >= bar_el + kHalfBar) {
            continue;  // the beam does not cross it on this tick
        }
        if (sim::dot(g.u, f.nose) < kCosGimbal) {
            continue;  // outside the gimbal: the antenna cannot point there
        }
        // One look: one draw, whatever happens next.
        ++s.looks;
        const double draw = s.detect.next_double(0.0, 1.0);
        if (!detects(v, f, g, draw, ref_range, notch)) {
            continue;
        }
        found.push_back({v.id, measure(s.noise, f, g.u, g.range, radar::kSearchRangeSigma,
                                       radar::kSearchAngleSigmaDeg)});
    }

    // Advance the antenna; at an edge, turn round and step to the next bar.
    s.scan_az = to_az;
    s.track_el = bar_el;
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

// Acquire and Track: the antenna follows the target, one look every 100 ms.
void Radar::track(sim::World& world, sim::Entity radar_entity, const Frame& f,
                  const sim::Quat& attitude, const std::vector<sim::VehicleState>& vehicles) {
    sim::Ecs& ecs = world.ecs();
    RadarState& s = ecs.get<RadarState>(radar_entity);
    const sim::Tick now = world.tick();
    const auto target = std::find_if(vehicles.begin(), vehicles.end(),
                                     [&](const sim::VehicleState& v) { return v.id == s.target; });
    const sim::Entity te =
        sim::find_track_entity(ecs, s.platform, sim::SensorKind::Radar, s.target);
    if (target == vehicles.end() || te.is_null()) {
        end_lock(ecs, s);  // the target or its track is gone
        return;
    }
    const Geometry g = geometry(f, target->ecef);
    if (sim::dot(g.u, f.nose) < kCosGimbal || g.range > radar::kMaxRangeNm * radar::kNmToM) {
        end_lock(ecs, s);  // the antenna cannot follow it there: lost at once
        return;
    }
    s.scan_az = g.az;
    s.track_el = g.el;
    sim::Track& t = ecs.get<sim::Track>(te);
    // The lock seam (W13): once the radar holds the target (not while it is
    // still acquiring) it radiates and designates it, every tick. The antenna
    // points at the target, so the beam is the line of sight; the attitude
    // rotation inverted gives it in the platform's body axes. The track
    // position updates once per look, so the designated point is carried
    // forward on the track's velocity to this tick.
    if (s.mode == RadarMode::Track) {
        // The subtraction cannot underflow: Track is only entered through an
        // Acquire look that set next_look = now + kLookTicks, and it is saved.
        const sim::Tick last_look = s.next_look - radar::kLookTicks;
        const sim::Vec3 point =
            t.ecef + t.velocity * (static_cast<double>(now - last_look) * sim::kTickSeconds);
        write_lock(ecs, s.platform, s.target, point, sim::rotate(sim::conjugate(attitude), g.u));
    }
    if (now < s.next_look) {
        return;
    }
    s.next_look = now + radar::kLookTicks;

    const sim::Tunables& tun = world.tunables();
    ++s.looks;
    const double draw = s.detect.next_double(0.0, 1.0);
    const bool hit =
        detects(*target, f, g, draw, tun.get(ref_range_) * radar::kNmToM, tun.get(notch_speed_));

    if (s.mode == RadarMode::Acquire) {
        if (hit) {
            t.ecef = measure(s.noise, f, g.u, g.range, radar::kTrackRangeSigma,
                             radar::kTrackAngleSigmaDeg);
            t.last_seen = now;
            if (++s.acquire_hits >= radar::kAcquireHits) {
                // Locked. The Doppler gives the closure at once; the filter
                // starts from the radial velocity alone and learns the rest.
                const double rr = sim::dot(target->velocity - f.velocity, g.u) +
                                  gauss(s.noise) * radar::kDopplerSigma;
                s.mode = RadarMode::Track;
                t.state = sim::TrackState::Firm;
                t.primary = true;
                t.has_velocity = true;
                t.range_rate = rr;
                t.velocity = g.u * (rr + sim::dot(f.velocity, g.u));
                return;
            }
        }
        if (now - s.acquire_start >= radar::kAcquireTicks) {
            end_lock(ecs, s);  // not enough hits in time
        }
        return;
    }

    // Track: alpha-beta filter on position, smoothed Doppler closure.
    constexpr double dt = static_cast<double>(radar::kLookTicks) * sim::kTickSeconds;
    const sim::Vec3 predicted = t.ecef + t.velocity * dt;
    if (hit) {
        const sim::Vec3 meas =
            measure(s.noise, f, g.u, g.range, radar::kTrackRangeSigma, radar::kTrackAngleSigmaDeg);
        const sim::Vec3 residual = meas - predicted;
        t.ecef = predicted + residual * radar::kAlpha;
        t.velocity += residual * (radar::kBeta / dt);
        const double rr =
            sim::dot(target->velocity - f.velocity, g.u) + gauss(s.noise) * radar::kDopplerSigma;
        t.range_rate += radar::kRangeRateGain * (rr - t.range_rate);
        t.last_seen = now;
        t.state = sim::TrackState::Firm;
        return;
    }
    t.ecef = predicted;
    const sim::Tick unseen = now - t.last_seen;
    if (unseen > radar::kDropTicks) {
        end_lock(ecs, s);
    } else if (unseen > radar::kCoastTicks) {
        t.state = sim::TrackState::Coast;
    }
}

// --- presentation ------------------------------------------------------------

RadarView Radar::view(const sim::World& world, sim::SimId platform) const {
    RadarView out;
    const sim::Ecs& ecs = world.ecs();
    if (!ecs.is_registered(RadarState::kComponentId)) {
        return out;
    }
    std::optional<RadarState> state;
    ecs.each_chunk<RadarState>([&](std::uint32_t n, const sim::Entity*, const RadarState* rows) {
        for (std::uint32_t i = 0; i < n; ++i) {
            if (rows[i].platform == platform) {
                state = rows[i];
            }
        }
    });
    const std::vector<sim::VehicleState> vehicles = vehicles_.states(world);
    const auto own = std::find_if(vehicles.begin(), vehicles.end(),
                                  [&](const sim::VehicleState& v) { return v.id == platform; });
    if (!state || own == vehicles.end()) {
        return out;
    }
    const RadarState& s = *state;
    out.mode = s.mode;
    out.az_half_width = s.az_half_width;
    out.bars = s.bars;
    out.range_scale = s.range_scale;
    out.elevation = s.elevation;
    out.antenna_az = s.scan_az;
    out.antenna_el = s.track_el;
    if (s.mode == RadarMode::Off) {
        return out;
    }
    const Frame f = frame_of(*own);
    for (const sim::Track& t : sim::tracks_of(world, platform)) {
        if (t.sensor != sim::SensorKind::Radar) {
            continue;
        }
        const Geometry g = geometry(f, t.ecef);
        const sim::geo::Geodetic tg = sim::geo::to_geodetic(t.ecef);
        out.contacts.push_back({t.id, g.range, g.az, tg.height.si(), t.primary});
        if (!t.primary || s.mode != RadarMode::Track) {
            continue;
        }
        RadarView::Lock lock;
        lock.track = t.id;
        lock.coasting = t.state == sim::TrackState::Coast;
        lock.range = g.range;
        lock.closure = -t.range_rate;
        lock.az = g.az;
        lock.el = g.el;
        lock.altitude = tg.height.si();
        const sim::geo::NedFrame ned = sim::geo::ned_frame(tg.latitude, tg.longitude);
        const double vn = sim::dot(t.velocity, ned.north);
        const double ve = sim::dot(t.velocity, ned.east);
        lock.ground_speed = std::sqrt(vn * vn + ve * ve);
        if (lock.ground_speed > 1.0) {
            const double hdg = dm::atan2(ve, vn) * kRadToDeg;
            lock.heading = hdg < 0.0 ? hdg + 360.0 : hdg;
            // Aspect: 0 when the target flies straight away from us (tail-on),
            // 180 when it flies straight at us.
            const sim::Vec3 dir = (ned.north * vn + ned.east * ve) / lock.ground_speed;
            const sim::Vec3 to_us = -g.u;
            const double c = std::clamp(sim::dot(dir, to_us), -1.0, 1.0);
            lock.aspect = 180.0 - dm::acos(c) * kRadToDeg;
            const sim::Vec3 right = sim::cross(ned.down, dir);
            lock.aspect_right = sim::dot(right, to_us) > 0.0;
        }
        out.lock = lock;
    }
    return out;
}

}  // namespace viper::avionics
