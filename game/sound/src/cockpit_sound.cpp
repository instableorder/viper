#include <viper/core/log.hpp>
#include <viper/flight/flight.hpp>
#include <viper/sound/cockpit_sound.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <string>

namespace viper::sound {

using audio::Biquad;
using audio::db_to_gain;
using audio::kSampleRate;

namespace {

constexpr double kDt = 1.0 / kSampleRate;

float lerp(float a, float b, float t) noexcept {
    return a + (b - a) * t;
}

// Layer normalisation: each layer's raw signal scaled so that its level in
// dB (the tuning value) is roughly its RMS in dBFS at full strength, with what
// the cockpit's resonances add (2 to 4 dB).
constexpr float kRoarNorm = 2.6F;
constexpr float kAirNorm = 2.5F;
constexpr float kExhaustNorm = 5.2F;
constexpr float kDragNorm = 0.95F;
constexpr float kBuffetNorm = 10.3F;
constexpr float kEcsNorm = 4.8F;
constexpr float kRunwayNorm = 2.15F;
constexpr float kMotorNorm = 3.1F;
constexpr float kToneNorm = 1.414F;  // a sine of amplitude sqrt(2) has RMS 1

// The cockpit's resonances: the peaks the noise has at the same places in every
// flight phase of five of six cockpit videos, fitted to their spectra.
struct CockpitMode {
    double hz, q, db;
};
constexpr std::array<CockpitMode, 6> kModes{{{68.0, 8.0, 8.0},
                                             {111.0, 6.0, 7.0},
                                             {144.0, 8.0, 6.0},
                                             {216.0, 9.0, 9.0},
                                             {258.0, 7.0, 7.5},
                                             {388.0, 9.0, 5.5}}};

// The two channels of the one real stereo video share the lows and differ in the
// highs: coherence 0.9 at 250 Hz, 0.7 at 500 Hz, 0.3 at 1 kHz. This crossover
// gives the same.
constexpr double kEarCrossoverHz = 1000.0;

// The whine over the fan's speed (a share of full speed): unchanged up to 83 %,
// half gone at 89 %, nothing left at 95 %. Probably the air in the inlet then
// flows too fast for the sound to come forward.
constexpr float kWhineFadeFrom = 0.83F;
constexpr float kWhineFadeTo = 0.95F;
// The breathy band around the whine is as strong as the whine at a standstill
// and gone from this dynamic pressure on (about 110 kt), when the fan breathes
// clean air.
constexpr float kCleanInflowPa = 2000.0F;

// The helmet: an even part and two high-shelf filters, fitted by least squares
// to kHelmetAttenuationDb (within 1 dB at every band; the unit test checks it).
constexpr float kHelmetEvenDb = -10.8F;
struct HelmetShelf {
    double hz, q, db;
};
constexpr std::array<HelmetShelf, 2> kHelmetShelves{{{490.0, 1.0, -22.9}, {3535.0, 0.88, -18.5}}};

// A slow random walk (RMS about 0.17) as a level that wanders around 1.
float restless(float walk, float depth) noexcept {
    return 1.0F + depth * std::clamp(walk * 2.5F, -1.0F, 1.0F);
}

std::string_view trim(std::string_view s) {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t')) {
        s.remove_prefix(1);
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r')) {
        s.remove_suffix(1);
    }
    return s;
}

}  // namespace

double helmet_response_db(double hz, double helmet) noexcept {
    double db = static_cast<double>(kHelmetEvenDb) * helmet;
    for (const HelmetShelf& sh : kHelmetShelves) {
        Biquad b;
        b.set(Biquad::Type::HighShelf, kSampleRate, sh.hz, sh.q, sh.db * helmet);
        db += 20.0 * std::log10(b.magnitude(kSampleRate, hz));
    }
    return db;
}

CockpitInput cockpit_input(const flight::JetView& v) noexcept {
    CockpitInput in;
    in.power = static_cast<float>(v.power);
    in.qbar = static_cast<float>(v.data.qbar);
    in.mach = static_cast<float>(v.data.mach);
    in.alpha_deg = static_cast<float>(v.data.alpha_deg);
    in.ground_speed = static_cast<float>(v.data.ground_speed);
    in.on_ground = v.data.weight_on_wheels;
    in.gear = static_cast<float>(v.gear);
    in.speed_brake = v.speed_brake;
    // The lock tone reads the authority field, never signal > threshold:
    // the blended signal and threshold can cross without a real lock change
    // (flight.hpp, JetView).
    in.seeker_locked = v.seeker_locked;
    return in;
}

bool load_tuning(const std::filesystem::path& path, CockpitTuning& out) {
    std::ifstream f(path);
    if (!f) {
        return false;
    }
    std::string line;
    int no = 0;
    while (std::getline(f, line)) {
        ++no;
        std::string_view s = trim(line);
        if (s.empty() || s.front() == '#') {
            continue;
        }
        const auto eq = s.find('=');
        if (eq == std::string_view::npos) {
            VIPER_LOG_WARN("sound", "{}:{}: expected name = value", path.string(), no);
            continue;
        }
        const std::string_view name = trim(s.substr(0, eq));
        const std::string_view value = trim(s.substr(eq + 1));
        bool known = false;
        CockpitTuning::visit(out, [&](std::string_view n, float& field, float lo, float hi) {
            if (n != name) {
                return;
            }
            known = true;
            float x = 0.0F;
            const auto r = std::from_chars(value.data(), value.data() + value.size(), x);
            if (r.ec != std::errc{}) {
                VIPER_LOG_WARN("sound", "{}:{}: bad number for {}", path.string(), no, name);
                return;
            }
            field = std::clamp(x, lo, hi);
        });
        if (!known) {
            VIPER_LOG_WARN("sound", "{}:{}: unknown setting {}", path.string(), no, name);
        }
    }
    return true;
}

bool save_tuning(const std::filesystem::path& path, const CockpitTuning& t) {
    std::ofstream f(path);
    f << "# Viper cockpit sound tuning (levels dB, frequencies Hz): what differs from the\n"
         "# defaults. Written by the F4 panel.\n";
    const CockpitTuning defaults;
    CockpitTuning::visit(t, [&](std::string_view n, const float& field, float, float) {
        CockpitTuning::visit(defaults, [&](std::string_view m, const float& d, float, float) {
            if (m == n && field != d) {
                f << n << " = " << field << '\n';
            }
        });
    });
    return static_cast<bool>(f);
}

CockpitSound::EarNoise::EarNoise() noexcept {
    constexpr double kSeconds = 1.0 / (2.0 * audio::kPi * kEarCrossoverHz);
    low_both_.set_time(kSeconds, kSampleRate);
    for (audio::Smoother& s : low_own_) {
        s.set_time(kSeconds, kSampleRate);
    }
}

std::array<float, 2> CockpitSound::EarNoise::next(audio::Rng& rng) noexcept {
    const float low = low_both_.step(both_.next(rng));
    std::array<float, 2> ears{};
    for (std::size_t c = 0; c < 2; ++c) {
        const float own = own_[c].next(rng);
        ears[c] = low + own - low_own_[c].step(own);
    }
    return ears;
}

CockpitSound::CockpitSound(std::uint64_t seed) : rng_(seed) {
    for (audio::Smoother& s : sm_) {
        s.set_time(0.015, kSampleRate);
    }
    sm_[gFanHz].set_time(0.03, kSampleRate);
    sm_[gCoreHz].set_time(0.03, kSampleRate);
    fan_h2_.set_phase(0.71F);
    core_h2_.set_phase(0.13F);
    for (std::atomic<float>& m : meters_) {
        m.store(0.0F, std::memory_order_relaxed);
    }
}

void CockpitSound::control(const CockpitInput& in) noexcept {
    const CockpitTuning& t = t_;
    constexpr double kBlockDt = static_cast<double>(kBlock) * kDt;
    const auto bdt = static_cast<float>(kBlockDt);

    const float p = std::clamp(in.power, 0.0F, 100.0F);
    const float pm = std::min(p, 50.0F) / 50.0F;                   // idle 0 .. MIL 1
    const float ab = std::clamp((p - 50.0F) / 50.0F, 0.0F, 1.0F);  // AB 0 .. max 1
    ab_ = ab;
    const float n = std::pow(pm, t.rpm_curve);  // engine speed, idle .. MIL
    const float q = std::max(in.qbar, 0.0F) / t.q_ref;
    const float qa = std::min(q, 4.0F);

    // Slow random drift of the tones, the afterburner's flicker, and the
    // restlessness of the tones and the air noises.
    wander_ = 0.999F * wander_ + 0.0001F * rng_.white();
    flicker_ = 0.93F * flicker_ + 0.12F * rng_.white();
    wobble_fan_ = 0.985F * wobble_fan_ + 0.05F * rng_.white();
    wobble_core_ = 0.985F * wobble_core_ + 0.05F * rng_.white();
    gust_ = 0.985F * gust_ + 0.05F * rng_.white();

    // Speed brakes: about 2 s from closed to open.
    const float sb = in.speed_brake ? 1.0F : 0.0F;
    brake_pos_ += std::clamp(sb - brake_pos_, -bdt / 2.0F, bdt / 2.0F);

    // Gear: the motor runs while the position moves (held 0.25 s across the
    // ticks between), a clunk when a leg reaches its stop.
    if (first_) {
        last_gear_ = in.gear;
        last_on_ground_ = in.on_ground;
        ab_lit_ = ab > 0.02F;
        first_ = false;
    }
    if (std::abs(in.gear - last_gear_) > 1e-6F) {
        gear_moving_ = 1.0F;
        const bool locked = in.gear <= 0.0005F || in.gear >= 0.9995F;
        const bool was_locked = last_gear_ <= 0.0005F || last_gear_ >= 0.9995F;
        if (locked && !was_locked) {
            clunk_.trigger(db_to_gain(t.gear_clunk_db) * 1.4F, 38.0F, 0.12F, kSampleRate);
        }
    } else {
        gear_moving_ = std::max(0.0F, gear_moving_ - bdt * 4.0F);
    }
    last_gear_ = in.gear;

    // Afterburner light-off.
    if (!ab_lit_ && ab > 0.02F) {
        ab_lit_ = true;
        lightoff_.trigger(db_to_gain(t.ab_lightoff_db) * 1.4F, 32.0F, 0.25F, kSampleRate);
    } else if (ab_lit_ && ab < 0.005F) {
        ab_lit_ = false;
    }

    // Runway: slab joints under the nose wheel, then the mains a wheelbase later.
    const float gs = std::max(in.ground_speed, 0.0F);
    const float joint_amp = db_to_gain(t.joint_db) * 1.4F * std::min(gs / 60.0F, 1.2F);
    if (in.on_ground && !last_on_ground_) {
        // Touchdown: the mains first, harder at higher speed.
        main_thump_.trigger(joint_amp * 1.8F, 42.0F, 0.12F, kSampleRate);
    }
    last_on_ground_ = in.on_ground;
    if (in.on_ground && gs > 0.5F) {
        joint_dist_ += static_cast<double>(gs) * kBlockDt;
        if (joint_dist_ >= static_cast<double>(t.joint_spacing)) {
            joint_dist_ = std::fmod(joint_dist_, static_cast<double>(t.joint_spacing));
            nose_thump_.trigger(joint_amp * 0.6F, 58.0F, 0.05F, kSampleRate);
            main_delay_ = static_cast<double>(t.wheelbase / gs);
        }
        if (main_delay_ >= 0.0) {
            main_delay_ -= kBlockDt;
            if (main_delay_ < 0.0) {
                main_thump_.trigger(joint_amp, 46.0F, 0.08F, kSampleRate);
            }
        }
    } else {
        main_delay_ = -1.0;
    }

    // Gain and frequency targets.
    target_[gRoar] = db_to_gain(t.roar_db + (1.0F - pm) * t.roar_idle_db) * kRoarNorm;
    target_[gFanHz] = lerp(t.fan_idle_hz, t.fan_mil_hz, n);
    const float fade = std::clamp(
        (target_[gFanHz] / t.fan_mil_hz - kWhineFadeFrom) / (kWhineFadeTo - kWhineFadeFrom), 0.0F,
        1.0F);
    target_[gFan] = db_to_gain(t.fan_db) * (1.0F - fade * fade * (3.0F - 2.0F * fade)) * kToneNorm;
    target_[gBreath] = std::max(1.0F - std::max(in.qbar, 0.0F) / kCleanInflowPa, 0.0F);
    target_[gCore] = db_to_gain(t.core_db) * kToneNorm;
    target_[gCoreHz] = lerp(t.core_idle_hz, t.core_mil_hz, n);
    // The afterburner adds exhaust noise only, about 2 dB in all: the pilot sits
    // ahead of the jet's roar. An estimate, the videos hide loudness.
    // Exhaust noise follows the exhaust's speed relative to the air around it
    // (third power of it; the exhaust at about three times the speed of sound).
    const float left_behind = std::pow(std::max(1.0F - in.mach / 3.0F, 0.0F), 3.0F);
    target_[gExhaust] =
        db_to_gain(t.exhaust_db) * (0.6F * pm * pm + 0.4F * ab) * left_behind * kExhaustNorm;
    target_[gAir] = db_to_gain(t.airflow_db) * qa * kAirNorm;
    target_[gDrag] =
        (in.gear * db_to_gain(t.drag_gear_db) + brake_pos_ * db_to_gain(t.drag_brake_db)) * qa *
        kDragNorm;
    const float buffet = std::clamp((in.alpha_deg - t.buffet_alpha) / 8.0F, 0.0F, 1.0F);
    target_[gBuffet] = buffet * db_to_gain(t.buffet_db) * std::min(q * 2.0F, 1.5F) * kBuffetNorm;
    target_[gEcs] = db_to_gain(t.ecs_db) * (0.7F + 0.3F * pm) * kEcsNorm;
    target_[gRunway] =
        in.on_ground ? db_to_gain(t.runway_db) * std::min(gs / 70.0F, 1.5F) * kRunwayNorm : 0.0F;
    target_[gMotor] = gear_moving_ * db_to_gain(t.gear_motor_db) * kMotorNorm;
    // The lock tone's level is its tuning; the gating (the lock edge) is the
    // SeekerTone's envelope, not this target.
    target_[gSeeker] = db_to_gain(t.master_db + t.seeker_lock_db) * kToneNorm;
    target_[gHelmet] = db_to_gain(t.master_db + kHelmetEvenDb * t.helmet);

    // Filters whose corners follow the state. The airflow's follows the
    // airspeed, the square root of q.
    const double roar_hz = static_cast<double>(lerp(t.roar_idle_hz, t.roar_mil_hz, n));
    const double air_hz = static_cast<double>(t.airflow_hz * std::sqrt(qa));
    // The narrow noise band around the whine, scaled to a unit sine's RMS: white
    // noise (RMS 1/sqrt(3)) through a band-pass of quality Q keeps about
    // (pi/2)(f/Q)/(fs/2) of its power; two cascaded sections narrow the band.
    constexpr double kFanQ = 14.0;
    const double fan_hz = static_cast<double>(target_[gFanHz] * (1.0F + wander_));
    fan_bp_.set(Biquad::Type::BandPass, kSampleRate, fan_hz, kFanQ);
    fan_bp2_.set(Biquad::Type::BandPass, kSampleRate, fan_hz, kFanQ);
    const double share = (audio::kPi / 2.0) * (fan_hz / kFanQ) / (kSampleRate / 2.0);
    fan_noise_norm_ = static_cast<float>(1.4 * std::sqrt(1.5 / share));
    for (std::size_t c = 0; c < 2; ++c) {
        roar_lp_[c].set(Biquad::Type::LowPass, kSampleRate, roar_hz, 0.707);
        air_lp_[c].set(Biquad::Type::LowPass, kSampleRate, air_hz, 0.7);
    }
}

void CockpitSound::render(float* out, std::size_t frames) noexcept {
    // New tuning: set the filters that only it moves.
    if (tuning_.read(t_) || first_) {
        for (std::size_t c = 0; c < 2; ++c) {
            exhaust_bp_[c].set(Biquad::Type::BandPass, kSampleRate,
                               static_cast<double>(t_.exhaust_hz), 1.2);
            drag_lp_[c].set(Biquad::Type::LowPass, kSampleRate, 260.0, 0.7);
            buffet_lp_[c].set(Biquad::Type::LowPass, kSampleRate, 75.0, 1.0);
            ecs_bp_[c].set(Biquad::Type::BandPass, kSampleRate, 1200.0, 0.6);
            runway_lp_[c].set(Biquad::Type::LowPass, kSampleRate, 95.0, 0.8);
            static_assert(kModes.size() == kCockpitModes);
            for (std::size_t m = 0; m < kCockpitModes; ++m) {
                cockpit_[c][m].set(Biquad::Type::Peak, kSampleRate, kModes[m].hz, kModes[m].q,
                                   kModes[m].db * static_cast<double>(t_.resonance));
            }
            const double depth = static_cast<double>(t_.helmet);
            helmet_mid_[c].set(Biquad::Type::HighShelf, kSampleRate, kHelmetShelves[0].hz,
                               kHelmetShelves[0].q, kHelmetShelves[0].db * depth);
            helmet_high_[c].set(Biquad::Type::HighShelf, kSampleRate, kHelmetShelves[1].hz,
                                kHelmetShelves[1].q, kHelmetShelves[1].db * depth);
            // Below ~35 Hz is felt, not heard: keep it out of headphones.
            sub_hp_[c].set(Biquad::Type::HighPass, kSampleRate, 35.0, 0.7);
        }
        gear_motor_bp_.set(Biquad::Type::BandPass, kSampleRate, 420.0, 3.0);
    }
    (void)input_.read(sim_in_);
    (void)bench_.read(bench_in_);
    const bool bench = bench_on_.load(std::memory_order_relaxed);
    // The input this block's sound reads (members: stable references).
    const CockpitInput& active = bench ? bench_in_ : sim_in_;

    std::size_t done = 0;
    while (done < frames) {
        const std::size_t n = std::min(kBlock, frames - done);
        const bool was_first = first_;
        control(active);
        if (was_first) {
            for (std::size_t g = 0; g < gCount; ++g) {
                sm_[g].reset(target_[g]);
            }
        }
        const float wob = std::clamp(t_.tone_wobble, 0.0F, 1.0F);
        const float gust = restless(gust_, 0.25F);
        for (std::size_t i = 0; i < n; ++i) {
            std::array<float, gCount> g{};
            for (std::size_t k = 0; k < gCount; ++k) {
                g[k] = sm_[k].step(target_[k]);
            }
            const float fan_hz = g[gFanHz] * (1.0F + wander_);
            const float core_hz = g[gCoreHz] * (1.0F + 0.7F * wander_);
            const float breath = fan_noise_norm_ * fan_bp2_.process(fan_bp_.process(rng_.white()));
            const float fan =
                g[gFan] * restless(wobble_fan_, wob) *
                (fan_.next(fan_hz, kSampleRate) + 0.16F * fan_h2_.next(2.0F * fan_hz, kSampleRate) +
                 g[gBreath] * breath);
            const float core = g[gCore] * restless(wobble_core_, wob) *
                               (core_.next(core_hz, kSampleRate) +
                                0.18F * core_h2_.next(2.0F * core_hz, kSampleRate));
            const float mech = lightoff_.next(kSampleRate) + nose_thump_.next(kSampleRate) +
                               main_thump_.next(kSampleRate) + clunk_.next(kSampleRate);
            const float motor = g[gMotor] * gear_motor_bp_.process(rng_.white());
            // The lock tone (W10b P4b): the SeekerTone piece, mono like the
            // other tones — one step per frame, not one per channel, or the
            // oscillator would run at twice the frequency — gated by the rail
            // seeker's Track.
            const float seeker = g[gSeeker] * seeker_tone_.next(active.seeker_locked,
                                                                t_.seeker_lock_hz, kSampleRate);
            const float buff_noise = rng_.white();
            const float flick = t_.ab_flicker * std::clamp(flicker_ * 3.0F, -1.0F, 1.0F);
            const float brown = brown_.next(rng_);
            const std::array<float, 2> engine_noise = engine_noise_.next(rng_);
            const std::array<float, 2> air_noise = air_noise_.next(rng_);

            for (std::size_t c = 0; c < 2; ++c) {
                std::array<float, kLayerCount> l{};
                l[kRoar] = g[gRoar] * roar_lp_[c].process(engine_noise[c]);
                l[kFan] = fan;
                l[kCore] = core;
                l[kExhaust] =
                    g[gExhaust] * (1.0F + ab_ * flick) * exhaust_bp_[c].process(engine_noise[c]);
                l[kAirflow] = g[gAir] * gust * air_lp_[c].process(air_noise[c]);
                l[kDrag] = g[gDrag] * drag_lp_[c].process(brown);
                l[kBuffet] = g[gBuffet] * (1.0F + flick) * buffet_lp_[c].process(buff_noise);
                l[kEcs] = g[gEcs] * gust * ecs_bp_[c].process(air_noise[c]);
                l[kRunway] = g[gRunway] * runway_lp_[c].process(brown);
                l[kGear] = mech + motor;
                l[kSeeker] = seeker;
                float x = 0.0F;
                for (std::size_t k = 0; k < kLayerCount; ++k) {
                    // The lock tone is not part of the external mix: a
                    // headset-injected avionics tone is generated inside the
                    // helmet, so the shell's attenuation does not apply to it
                    // (review 163 M1). It is added after the helmet filters
                    // below; here it only feeds its meter.
                    if (k != kSeeker) {
                        x += l[k];
                    }
                    if (c == 0) {
                        energy_[k] += l[k] * l[k];
                    }
                }
                x = sub_hp_[c].process(x);
                for (Biquad& mode : cockpit_[c]) {
                    x = mode.process(x);
                }
                out[(done + i) * 2 + c] +=
                    g[gHelmet] * helmet_high_[c].process(helmet_mid_[c].process(x)) + seeker;
            }
            if (++meter_count_ == 2400) {  // 50 ms windows
                for (std::size_t k = 0; k < kLayerCount; ++k) {
                    meters_[k].store(std::sqrt(energy_[k] / 2400.0F), std::memory_order_relaxed);
                    energy_[k] = 0.0F;
                }
                meter_count_ = 0;
            }
        }
        done += n;
    }
}

// --- the scripted demo ----------------------------------------------------------

CockpitInput demo_profile(double t) noexcept {
    CockpitInput in;
    const auto ft = static_cast<float>(t);
    const auto ramp = [](float x, float x0, float x1) {
        return std::clamp((x - x0) / (x1 - x0), 0.0F, 1.0F);
    };
    // Throttle: idle 0-5 s, to MIL by 7 s, AB from 10 s, back to MIL at 30 s,
    // idle at 50 s. P3 lags the throttle in the engine model; a ramp is close.
    float power = 0.0F;
    power += 50.0F * ramp(ft, 5.0F, 8.0F);
    power += 50.0F * ramp(ft, 10.0F, 12.0F) * (1.0F - ramp(ft, 30.0F, 31.5F));
    power -= 50.0F * ramp(ft, 48.0F, 52.0F);
    in.power = power;

    // Speed: brake release at 8 s, rotate at 22 s (~150 kt), accelerate to
    // ~500 kt by 34 s, speed brakes 36-44 s, pull at 40-44 s, slowing after.
    float v = 0.0F;  // m/s true, sea level
    v += 77.0F * ramp(ft, 8.0F, 22.0F) * ramp(ft, 8.0F, 22.0F);
    v += 180.0F * ramp(ft, 22.0F, 34.0F);
    v -= 120.0F * ramp(ft, 37.0F, 58.0F);
    in.ground_speed = v;
    in.on_ground = ft < 22.0F;
    in.qbar = 0.5F * 1.225F * v * v;
    in.mach = v / 340.3F;
    in.gear = 1.0F - ramp(ft, 25.0F, 30.0F);  // gear up after lift-off, ~5 s transit
    in.speed_brake = ft > 36.0F && ft < 44.0F;
    in.alpha_deg = 2.0F + 6.0F * ramp(ft, 21.0F, 23.0F) * (1.0F - ramp(ft, 25.0F, 28.0F)) +
                   18.0F * ramp(ft, 40.0F, 41.5F) * (1.0F - ramp(ft, 43.0F, 44.5F));
    return in;
}

}  // namespace viper::sound
