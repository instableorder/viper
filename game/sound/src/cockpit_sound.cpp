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
// dB (the tuning value) is roughly its RMS in dBFS at full strength. Measured
// with the offline renderer (tests/unit/test_audio.cpp checks the roar).
constexpr float kRoarNorm = 5.5F;
constexpr float kAirNorm = 5.7F;
constexpr float kAbNorm = 3.6F;
constexpr float kDragNorm = 1.4F;
constexpr float kBuffetNorm = 15.0F;
constexpr float kEcsNorm = 4.0F;
constexpr float kRunwayNorm = 2.9F;
constexpr float kMotorNorm = 4.0F;
constexpr float kToneNorm = 1.414F;  // a sine of amplitude sqrt(2) has RMS 1

// The helmet as two high-shelf filters, fitted by least squares to
// kHelmetAttenuationDb less 10.8 dB (within 1 dB at every band; the unit
// test checks it).
struct HelmetShelf {
    double hz, q, db;
};
constexpr std::array<HelmetShelf, 2> kHelmetShelves{{{490.0, 1.0, -22.9}, {3535.0, 0.88, -18.5}}};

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
    double db = 0.0;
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
    f << "# Viper cockpit sound tuning (levels dB, frequencies Hz). Written by the F4 panel.\n";
    CockpitTuning::visit(t, [&](std::string_view n, const float& field, float, float) {
        f << n << " = " << field << '\n';
    });
    return static_cast<bool>(f);
}

CockpitSound::CockpitSound(std::uint64_t seed)
    : rng_(seed), rng_ch_{audio::Rng{seed * 3 + 1}, audio::Rng{seed * 7 + 2}} {
    for (audio::Smoother& s : sm_) {
        s.set_time(0.015, kSampleRate);
    }
    sm_[gFanHz].set_time(0.03, kSampleRate);
    sm_[gCoreHz].set_time(0.03, kSampleRate);
    fan_b_.set_phase(0.37F);
    fan_h2_.set_phase(0.71F);
    core_b_.set_phase(0.13F);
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
    const float n = std::pow(pm, t.rpm_curve);                     // engine speed, idle .. MIL
    const float q = std::max(in.qbar, 0.0F) / t.q_ref;
    const float qa = std::min(q, 4.0F);

    // Slow random drift of the tones, and the afterburner's flicker.
    wander_ = 0.999F * wander_ + 0.0001F * rng_.white();
    flicker_ = 0.93F * flicker_ + 0.12F * rng_.white();
    wobble_fan_ = 0.985F * wobble_fan_ + 0.05F * rng_.white();
    wobble_core_ = 0.985F * wobble_core_ + 0.05F * rng_.white();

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
    target_[gRoar] =
        db_to_gain(t.roar_db + (1.0F - pm) * t.roar_idle_db) * (1.0F + 0.5F * ab) * kRoarNorm;
    target_[gFan] = db_to_gain(t.fan_db) * (0.6F + 0.4F * n) * kToneNorm;
    target_[gFanHz] = lerp(t.fan_idle_hz, t.fan_mil_hz, n);
    target_[gCore] = db_to_gain(t.core_db) * (0.5F + 0.5F * n) * kToneNorm;
    target_[gCoreHz] = lerp(t.core_idle_hz, t.core_mil_hz, n);
    target_[gAb] = ab > 0.0F ? db_to_gain(t.ab_db) * (0.4F + 0.6F * ab) * kAbNorm : 0.0F;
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
    target_[gSeeker] = db_to_gain(t.seeker_lock_db) * kToneNorm;

    // Filters whose corners follow the state.
    const double roar_hz = static_cast<double>(lerp(t.roar_idle_hz, t.roar_mil_hz, n)) *
                           (1.0 + 0.3 * static_cast<double>(ab));
    const double air_hz = static_cast<double>(
        lerp(t.airflow_low_hz, t.airflow_high_hz, std::min(std::sqrt(q) / 2.0F, 1.0F)));
    const double ab_hz = static_cast<double>(t.ab_hz) * (1.0 + 0.5 * static_cast<double>(ab));
    // Narrow noise bands around the tones, scaled to a unit sine's RMS: white
    // noise (RMS 1/sqrt(3)) through a band-pass of quality Q keeps about
    // (pi/2)(f/Q)/(fs/2) of its power.
    constexpr double kFanQ = 14.0;
    constexpr double kCoreQ = 9.0;
    const double fan_hz = static_cast<double>(target_[gFanHz] * (1.0F + wander_));
    const double core_hz = static_cast<double>(target_[gCoreHz] * (1.0F + 0.7F * wander_));
    fan_bp_.set(Biquad::Type::BandPass, kSampleRate, fan_hz, kFanQ);
    fan_bp2_.set(Biquad::Type::BandPass, kSampleRate, fan_hz, kFanQ);
    core_bp_.set(Biquad::Type::BandPass, kSampleRate, core_hz, kCoreQ);
    const auto norm = [](double f, double bq) {
        const double share = (audio::kPi / 2.0) * (f / bq) / (kSampleRate / 2.0);
        return static_cast<float>(std::sqrt(0.5) / (std::sqrt(1.0 / 3.0) * std::sqrt(share)));
    };
    fan_noise_norm_ = norm(fan_hz, kFanQ) * 1.4F;  // two cascaded sections narrow the band
    core_noise_norm_ = norm(core_hz, kCoreQ);
    for (std::size_t c = 0; c < 2; ++c) {
        roar_lp_[c].set(Biquad::Type::LowPass, kSampleRate, roar_hz, 0.707);
        roar_hp_[c].set(Biquad::Type::HighPass, kSampleRate, 70.0, 0.6);
        air_bp_[c].set(Biquad::Type::BandPass, kSampleRate, air_hz, 0.55);
        ab_lp_[c].set(Biquad::Type::LowPass, kSampleRate, ab_hz, 0.8);
    }
}

void CockpitSound::render(float* out, std::size_t frames) noexcept {
    // New tuning: set the filters that only it moves.
    if (tuning_.read(t_) || first_) {
        for (std::size_t c = 0; c < 2; ++c) {
            drag_lp_[c].set(Biquad::Type::LowPass, kSampleRate, 260.0, 0.7);
            buffet_lp_[c].set(Biquad::Type::LowPass, kSampleRate, 75.0, 1.0);
            ecs_hp_[c].set(Biquad::Type::HighPass, kSampleRate, 1200.0, 0.6);
            runway_lp_[c].set(Biquad::Type::LowPass, kSampleRate, 95.0, 0.8);
            const double depth = static_cast<double>(std::clamp(t_.helmet, 0.0F, 1.5F));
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
        const float beat = 1.0F + t_.fan_beat;
        for (std::size_t i = 0; i < n; ++i) {
            std::array<float, gCount> g{};
            for (std::size_t k = 0; k < gCount; ++k) {
                g[k] = sm_[k].step(target_[k]);
            }
            const float fan_hz = g[gFanHz] * (1.0F + wander_);
            const float core_hz = g[gCoreHz] * (1.0F + 0.7F * wander_);
            const float pure = std::clamp(t_.tone_purity, 0.0F, 1.0F);
            const float wob = std::clamp(t_.tone_wobble, 0.0F, 1.0F);
            const float fan_sine = 0.75F * fan_a_.next(fan_hz, kSampleRate) +
                                   0.25F * fan_b_.next(fan_hz * beat, kSampleRate) +
                                   0.15F * fan_h2_.next(2.0F * fan_hz, kSampleRate);
            const float fan_band =
                fan_noise_norm_ * fan_bp2_.process(fan_bp_.process(rng_.white()));
            const float fan = g[gFan] * (1.0F + wob * std::clamp(wobble_fan_ * 2.5F, -1.0F, 1.0F)) *
                              (pure * fan_sine + (1.0F - pure) * fan_band);
            const float core_sine = 0.8F * core_a_.next(core_hz, kSampleRate) +
                                    0.3F * core_b_.next(core_hz * 1.0031F, kSampleRate);
            const float core_band = core_noise_norm_ * core_bp_.process(rng_.white());
            const float core = g[gCore] *
                               (1.0F + wob * std::clamp(wobble_core_ * 2.5F, -1.0F, 1.0F)) *
                               (pure * core_sine + (1.0F - pure) * core_band);
            const float mech = lightoff_.next(kSampleRate) + nose_thump_.next(kSampleRate) +
                               main_thump_.next(kSampleRate) + clunk_.next(kSampleRate);
            const float motor = g[gMotor] * gear_motor_bp_.process(rng_.white());
            // The lock tone (W10b P4b): the SeekerTone piece, mono like the
            // other tones — one step per frame, not one per channel, or the
            // oscillator would run at twice the frequency — gated by the rail
            // seeker's Track.
            const float seeker = g[gSeeker] *
                                 seeker_tone_.next(active.seeker_locked, t_.seeker_lock_hz,
                                                   kSampleRate);
            const float buff_noise = rng_.white();
            const float flick = 1.0F + t_.ab_flicker * std::clamp(flicker_ * 3.0F, -1.0F, 1.0F);

            for (std::size_t c = 0; c < 2; ++c) {
                audio::Rng& r = rng_ch_[c];
                const float pink = pink_[c].next(r);
                const float brown = brown_[c].next(r);
                std::array<float, kLayerCount> l{};
                l[kRoar] = g[gRoar] * roar_hp_[c].process(roar_lp_[c].process(pink));
                l[kFan] = fan;
                l[kCore] = core;
                l[kAfterburner] = g[gAb] * flick * ab_lp_[c].process(pink);
                l[kAirflow] = g[gAir] * air_bp_[c].process(pink);
                l[kDrag] = g[gDrag] * drag_lp_[c].process(brown);
                l[kBuffet] = g[gBuffet] * flick * buffet_lp_[c].process(buff_noise);
                l[kEcs] = g[gEcs] * ecs_hp_[c].process(pink);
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
                out[(done + i) * 2 + c] +=
                    helmet_high_[c].process(helmet_mid_[c].process(x)) + seeker;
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
