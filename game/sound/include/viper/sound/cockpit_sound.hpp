// The F-16's interior sound, synthesised (DR-31: from the engine model's
// state; no recording is played). The engine's tones, the noise's spectrum and
// the cockpit's resonances are measured from cockpit videos (README.md). What
// is in the cockpit:
//
//   engine   roar  broadband exhaust and structure noise, louder with power
//            fan   the whine: the fan's blade tone. It slides with fan speed and is
//                  gone at full power. A clean tone in flight; standing still, a
//                  breathy band of noise around it as well
//            core  a hum that follows the core's speed
//            exhaust  noise around 500 Hz that grows with power, flickers in
//                  afterburner and is left behind with speed; a thump at light-off
//   air      airflow  boundary-layer noise over the canopy, amplitude ~ dynamic pressure
//            drag     extra rumble from the gear and the speed brakes in the airflow
//            buffet   low rumble past the buffet angle of attack
//   systems  ECS   air-conditioning hiss, a little stronger with engine power
//            runway rumble on the ground, a thump at each slab joint (nose, then mains)
//            gear  hydraulic motor while the gear moves, a clunk when it locks
//            seeker the rail seeker's lock tone: a steady tone while the
//                   pre-launch seeker holds a lock (W10b P4b), the SeekerTone
//                   piece below — self-contained, liftable on its own
//
// Everything then rings in the cockpit (its resonances) and goes through as
// much helmet as the player wants: none is the open cockpit of the videos, all
// of it the measured sound attenuation of the HGU-55/P flight helmet by octave
// band (kHelmetAttenuationDb below).
// The lock tone is the one exception: a headset-injected avionics tone is
// generated inside the helmet, so it is added after the helmet filters, not
// attenuated by them — the helmet knob does not change it (review 163 M1).
//
// The engine model gives only a power level (P3, 0..100; MIL at 50), not
// spool speeds, so engine speed here is an estimated curve of power. The
// videos' automatic gain hides how loud anything is, so the levels between
// flight conditions are estimates; README.md lists what is measured.
//
// Threads: submit() from the sim thread (each tick), set_tuning() and
// set_bench() from the main thread, render() on the audio thread. They meet
// only in lock-free mailboxes.
#pragma once

#include <viper/audio/dsp.hpp>
#include <viper/audio/mailbox.hpp>
#include <viper/audio/mixer.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <filesystem>
#include <string_view>

namespace viper::flight {
struct JetView;
}

namespace viper::sound {

// What the sound needs from one sim tick.
struct CockpitInput {
    float power = 0.0F;  // engine P3, percent: 0 idle, 50 MIL, 100 max AB
    float qbar = 0.0F;   // dynamic pressure, Pa
    float mach = 0.0F;
    float alpha_deg = 0.0F;
    float ground_speed = 0.0F;  // m/s
    bool on_ground = false;
    float gear = 1.0F;           // 0 up .. 1 down
    bool speed_brake = false;    // commanded open
    bool seeker_locked = false;  // the rail seeker holds a lock (W10b P4b)
};

// The seeker lock tone (W10b P4b): the rail seeker's Track as sound — a
// steady tone while the seeker holds a lock, silence without it. Deliberately
// self-contained: it owns its oscillator and its gain easing, reads only the
// lock state and a frequency, and touches nothing of the engine or air
// layers, so it can be lifted out as a unit into an avionics-audio suite
// later. (An optional search/acquire cue would grow here from the seeker's
// signal against its threshold; JetView does not carry a "searching" state
// yet — its zero signal conflates a dead seeker with one holding nothing.)
// Deterministic in its own right: the same input sequence gives the same
// samples, with no randomness at all.
class SeekerTone {
public:
    // The gain eases in and out of a lock edge over these times (s): fast
    // enough that a lock reads as immediate, slow enough that the edge does
    // not click. Attack is the quicker of the two — a lost lock fades.
    static constexpr double kAttackS = 0.01;
    static constexpr double kReleaseS = 0.06;

    SeekerTone() noexcept : k_attack_(one_pole(kAttackS)), k_release_(one_pole(kReleaseS)) {}

    // One sample at `rate`: `locked` is the seeker's Track state, `hz` the
    // tone's frequency.
    [[nodiscard]] float next(bool locked, float hz, double rate) noexcept {
        const float target = locked ? 1.0F : 0.0F;
        env_ += (target - env_) * (target > env_ ? k_attack_ : k_release_);
        if (!locked && env_ < 1e-6F) {
            env_ = 0.0F;  // snap out of the subnormal range, as audio::Thump
                          // does for its amplitude: a denormal parked here
                          // would tax every later sample on the audio thread
                          // (review 163 m7), inaudibly.
        }
        if (env_ == 0.0F) {
            return 0.0F;  // silent: skip the oscillator too
        }
        return env_ * osc_.next(hz, rate);
    }

private:
    // The Smoother's one-pole coefficient for a time constant, here for the
    // two fixed edges above.
    static float one_pole(double seconds) noexcept {
        return static_cast<float>(1.0 - std::exp(-1.0 / (seconds * audio::kSampleRate)));
    }

    audio::Oscillator osc_{};
    float env_ = 0.0F;
    float k_attack_ = 0.0F;
    float k_release_ = 0.0F;
};

[[nodiscard]] CockpitInput cockpit_input(const flight::JetView& v) noexcept;

// Passive sound attenuation of the HGU-55/P flight helmet (standard ear cups,
// no ear plugs), dB by octave band: the mean insertion loss measured with
// microphones in the ears of human subjects. Source: Gallagher and McKinley,
// "Noise Attenuation Performance of the Joint Service Aircrew Mask (JSAM)
// Fixed Wing (FW) Variant with Flight Helmets", AFRL-RH-WP-TR-2013-0015
// (2013, public release), table 5, row "HGU-55/P alone". The same report's
// hearing-threshold measurements agree within a few dB, and its subjects
// differ from each other by 3 to 10 dB.
inline constexpr std::array<float, 7> kHelmetBandHz{125.0F,  250.0F,  500.0F, 1000.0F,
                                                    2000.0F, 4000.0F, 8000.0F};
inline constexpr std::array<float, 7> kHelmetAttenuationDb{10.99F, 10.69F, 22.66F, 33.41F,
                                                           35.37F, 45.40F, 52.61F};
// What the helmet does to the sound at `hz`, dB. It follows
// -kHelmetAttenuationDb for helmet = 1.
[[nodiscard]] double helmet_response_db(double hz, double helmet = 1.0) noexcept;

// Every level and frequency, tunable live (the app's F4 panel) and saved as
// "name = value" lines. Levels are dB of full scale before the master gain.
struct CockpitTuning {
    float master_db = 0.0F;
    // engine speed: n = (min(P3, 50) / 50) ^ rpm_curve, 0 at idle, 1 at MIL
    float rpm_curve = 0.5F;
    float roar_db = -22.0F;       // at MIL and above
    float roar_idle_db = -10.0F;  // relative to MIL, at idle
    float roar_idle_hz = 650.0F;  // low-pass corner
    float roar_mil_hz = 850.0F;
    float fan_db = -51.0F;        // the whine, while it is heard
    float fan_idle_hz = 1750.0F;  // its pitch: 32 blades times the fan's speed
    float fan_mil_hz = 4550.0F;
    float tone_wobble = 0.2F;  // depth of the tones' slow random level change, 0..1
    float core_db = -49.0F;
    float core_idle_hz = 610.0F;
    float core_mil_hz = 880.0F;
    float exhaust_db = -22.0F;  // at max AB, standing still
    float exhaust_hz = 520.0F;
    float ab_flicker = 0.35F;  // depth of the level flicker, 0..1
    float ab_lightoff_db = -10.0F;
    float airflow_db = -24.0F;     // at q_ref
    float airflow_hz = 1500.0F;    // low-pass corner at q_ref; it follows the airspeed
    float q_ref = 20000.0F;        // Pa: about 350 KCAS at sea level
    float drag_gear_db = -21.0F;   // gear down at q_ref
    float drag_brake_db = -19.0F;  // speed brakes open at q_ref
    float buffet_db = -20.0F;
    float buffet_alpha = 15.0F;  // deg where it starts (estimated)
    float ecs_db = -45.0F;
    float runway_db = -30.0F;  // at 70 m/s
    float joint_db = -28.0F;
    float joint_spacing = 7.5F;  // m between slab joints (estimated)
    float wheelbase = 4.0F;      // m nose to main gear (approximate)
    float gear_motor_db = -36.0F;
    float gear_clunk_db = -12.0F;
    float seeker_lock_db = -18.0F;  // the lock tone at full lock (estimated)
    float seeker_lock_hz = 880.0F;  // its pitch (estimated); far louder than the core's hum there
    float resonance = 1.0F;         // strength of the cockpit's resonances: 1 measured, 0 none
    // 0 = the open cockpit, 1 = under the HGU-55/P as measured; between scales
    // its depth in dB. The player's choice, at the top of the F4 panel.
    float helmet = 0.0F;

    // v(name, field, min, max) for every value, in file and panel order.
    template <typename Self, typename V>
    static void visit(Self& s, V&& v) {
        v("master_db", s.master_db, -40.0F, 12.0F);
        v("rpm_curve", s.rpm_curve, 0.2F, 2.0F);
        v("roar_db", s.roar_db, -60.0F, 0.0F);
        v("roar_idle_db", s.roar_idle_db, -40.0F, 0.0F);
        v("roar_idle_hz", s.roar_idle_hz, 40.0F, 2000.0F);
        v("roar_mil_hz", s.roar_mil_hz, 40.0F, 4000.0F);
        v("fan_db", s.fan_db, -80.0F, 0.0F);
        v("fan_idle_hz", s.fan_idle_hz, 200.0F, 8000.0F);
        v("fan_mil_hz", s.fan_mil_hz, 200.0F, 12000.0F);
        v("tone_wobble", s.tone_wobble, 0.0F, 1.0F);
        v("core_db", s.core_db, -80.0F, 0.0F);
        v("core_idle_hz", s.core_idle_hz, 100.0F, 8000.0F);
        v("core_mil_hz", s.core_mil_hz, 100.0F, 8000.0F);
        v("exhaust_db", s.exhaust_db, -60.0F, 0.0F);
        v("exhaust_hz", s.exhaust_hz, 50.0F, 2000.0F);
        v("ab_flicker", s.ab_flicker, 0.0F, 1.0F);
        v("ab_lightoff_db", s.ab_lightoff_db, -60.0F, 0.0F);
        v("airflow_db", s.airflow_db, -60.0F, 0.0F);
        v("airflow_hz", s.airflow_hz, 50.0F, 8000.0F);
        v("q_ref", s.q_ref, 1000.0F, 80000.0F);
        v("drag_gear_db", s.drag_gear_db, -60.0F, 0.0F);
        v("drag_brake_db", s.drag_brake_db, -60.0F, 0.0F);
        v("buffet_db", s.buffet_db, -60.0F, 0.0F);
        v("buffet_alpha", s.buffet_alpha, 5.0F, 35.0F);
        v("ecs_db", s.ecs_db, -80.0F, 0.0F);
        v("runway_db", s.runway_db, -60.0F, 0.0F);
        v("joint_db", s.joint_db, -60.0F, 0.0F);
        v("joint_spacing", s.joint_spacing, 2.0F, 30.0F);
        v("wheelbase", s.wheelbase, 1.0F, 10.0F);
        v("gear_motor_db", s.gear_motor_db, -80.0F, 0.0F);
        v("gear_clunk_db", s.gear_clunk_db, -60.0F, 0.0F);
        v("seeker_lock_db", s.seeker_lock_db, -60.0F, 0.0F);
        v("seeker_lock_hz", s.seeker_lock_hz, 200.0F, 8000.0F);
        v("resonance", s.resonance, 0.0F, 1.5F);
        v("helmet", s.helmet, 0.0F, 1.0F);
    }
};

// "name = value" lines, '#' comments; unknown names are reported and skipped.
// Only values that differ from the defaults are written, so a saved file does
// not hold on to the defaults of an older version.
bool load_tuning(const std::filesystem::path& path, CockpitTuning& out);
bool save_tuning(const std::filesystem::path& path, const CockpitTuning& t);

class CockpitSound final : public audio::Source {
public:
    enum Layer : std::uint8_t {
        kRoar,
        kFan,
        kCore,
        kExhaust,
        kAirflow,
        kDrag,
        kBuffet,
        kEcs,
        kRunway,
        kGear,
        kSeeker,
        kLayerCount
    };
    static constexpr std::array<std::string_view, kLayerCount> kLayerNames{
        "roar",   "fan", "core",   "exhaust", "airflow", "drag",
        "buffet", "ECS", "runway", "gear",    "seeker"};

    explicit CockpitSound(std::uint64_t seed = 0x5EED5EEDULL);

    // Sim thread, after each tick.
    void submit(const CockpitInput& in) noexcept { input_.write(in); }
    // Main thread.
    void set_tuning(const CockpitTuning& t) noexcept { tuning_.write(t); }
    // Main thread: the tuning bench drives the sound from this input instead
    // of the sim's while enabled.
    void set_bench(const CockpitInput& in) noexcept { bench_.write(in); }
    void set_bench_enabled(bool on) noexcept { bench_on_.store(on, std::memory_order_relaxed); }

    // Audio thread.
    void render(float* out, std::size_t frames) noexcept override;

    // Any thread: each layer's recent RMS at the ear (after the helmet), dB.
    [[nodiscard]] float layer_db(Layer l) const noexcept {
        return audio::gain_to_db(meters_[l].load(std::memory_order_relaxed));
    }

private:
    static constexpr std::size_t kBlock = 32;  // control-rate step, 0.67 ms
    static constexpr std::size_t kCockpitModes = 6;

    // Pink noise as two ears in a small cockpit hear it: the lows are the same
    // sound in both, the highs differ. One source for both ears below the
    // crossover, one of its own for each above it.
    class EarNoise {
    public:
        EarNoise() noexcept;
        [[nodiscard]] std::array<float, 2> next(audio::Rng& rng) noexcept;

    private:
        audio::PinkNoise both_{};
        audio::Smoother low_both_{};
        std::array<audio::PinkNoise, 2> own_{};
        std::array<audio::Smoother, 2> low_own_{};
    };

    void control(const CockpitInput& in) noexcept;

    audio::Mailbox<CockpitInput> input_;
    audio::Mailbox<CockpitInput> bench_;
    audio::Mailbox<CockpitTuning> tuning_;
    std::atomic<bool> bench_on_{false};
    std::array<std::atomic<float>, kLayerCount> meters_{};

    // --- audio thread state ---
    CockpitInput sim_in_{};
    CockpitInput bench_in_{};
    CockpitTuning t_{};
    bool first_ = true;
    audio::Rng rng_;
    EarNoise engine_noise_{}, air_noise_{};  // separate, as the two sources are
    audio::BrownNoise brown_{};
    std::array<audio::Biquad, 2> roar_lp_{}, exhaust_bp_{}, air_lp_{}, drag_lp_{}, buffet_lp_{},
        ecs_bp_{}, runway_lp_{}, helmet_mid_{}, helmet_high_{}, sub_hp_{};
    std::array<std::array<audio::Biquad, kCockpitModes>, 2> cockpit_{};
    audio::Biquad gear_motor_bp_{}, fan_bp_{}, fan_bp2_{};
    audio::Oscillator fan_, fan_h2_, core_, core_h2_;
    audio::Thump lightoff_, nose_thump_, main_thump_, clunk_;
    // The lock tone (W10b P4b): the one piece that reads no engine or air
    // state, only the input's seeker_locked.
    SeekerTone seeker_tone_;

    // Per-sample smoothed gains and frequencies (targets set at control rate).
    enum Gain : std::uint8_t {
        gRoar,
        gFan,
        gBreath,
        gCore,
        gExhaust,
        gAir,
        gDrag,
        gBuffet,
        gEcs,
        gRunway,
        gMotor,
        gSeeker,
        gHelmet,
        gFanHz,
        gCoreHz,
        gCount
    };
    std::array<audio::Smoother, gCount> sm_{};
    std::array<float, gCount> target_{};

    float wander_ = 0.0F;      // slow random pitch drift of the tones
    float flicker_ = 0.0F;     // afterburner and buffet level flicker
    float wobble_fan_ = 0.0F;  // slow random level change of the tones
    float wobble_core_ = 0.0F;
    float gust_ = 0.0F;            // and of the air noises
    float ab_ = 0.0F;              // afterburner, 0..1
    float fan_noise_norm_ = 1.0F;  // scales narrow-band noise to a unit sine's RMS
    float brake_pos_ = 0.0F;       // speed brake position, 0..1 (smoothed command)
    float last_gear_ = -1.0F;
    float gear_moving_ = 0.0F;
    bool ab_lit_ = false;
    bool last_on_ground_ = false;
    double joint_dist_ = 0.0;   // m since the last joint
    double main_delay_ = -1.0;  // s until the main gear meets the joint the nose just crossed
    std::array<float, kLayerCount> energy_{};
    std::uint32_t meter_count_ = 0;
};

// A scripted 60 s flight for listening and tests, with no sim: idle on the
// runway, MIL and afterburner take-off roll, rotation, gear up, acceleration
// to 500 kt, speed brakes, a high-alpha pull, then back to idle.
[[nodiscard]] CockpitInput demo_profile(double t) noexcept;
inline constexpr double kDemoSeconds = 60.0;

}  // namespace viper::sound
