// Audio core (plan B): filters, the sim-to-audio mailbox, the mix, WAV files,
// and the synthesised cockpit sound rendered offline.
#include "test_harness.hpp"

#include <viper/audio/dsp.hpp>
#include <viper/audio/mailbox.hpp>
#include <viper/audio/mixer.hpp>
#include <viper/audio/wav.hpp>
#include <viper/sound/cockpit_sound.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

using namespace viper;

namespace {

// RMS of the left channel of an interleaved stereo buffer, optionally after
// a band-pass around `band_hz` with quality q.
double rms(const std::vector<float>& s, double band_hz = 0.0, double q = 1.0) {
    audio::Biquad bp;
    if (band_hz > 0.0) {
        bp.set(audio::Biquad::Type::BandPass, audio::kSampleRate, band_hz, q);
    }
    double e = 0.0;
    std::size_t n = 0;
    for (std::size_t i = 0; i < s.size(); i += 2) {
        const float x = band_hz > 0.0 ? bp.process(s[i]) : s[i];
        e += static_cast<double>(x) * static_cast<double>(x);
        ++n;
    }
    return n > 0 ? std::sqrt(e / static_cast<double>(n)) : 0.0;
}

// Render `seconds` of cockpit sound with a steady input (skipping the first
// 0.3 s while the smoothers settle).
std::vector<float> render_steady(const sound::CockpitInput& in, double seconds,
                                 const sound::CockpitTuning& t = {}) {
    sound::CockpitSound s;
    s.set_tuning(t);
    s.submit(in);
    std::vector<float> warm(static_cast<std::size_t>(0.3 * audio::kSampleRate) * 2, 0.0F);
    s.render(warm.data(), warm.size() / 2);
    std::vector<float> out(static_cast<std::size_t>(seconds * audio::kSampleRate) * 2, 0.0F);
    s.render(out.data(), out.size() / 2);
    return out;
}

// A tuning with every layer silent except those named (levels at -80 dB).
sound::CockpitTuning only(std::initializer_list<std::string_view> keep) {
    sound::CockpitTuning t;
    sound::CockpitTuning::visit(t, [&](std::string_view n, float& f, float, float) {
        const bool level = n.ends_with("_db") && n != "master_db" && n != "roar_idle_db";
        if (level && std::find(keep.begin(), keep.end(), n) == keep.end()) {
            f = -80.0F;
        }
    });
    return t;
}

double db(double x) {
    return 20.0 * std::log10(std::max(x, 1e-12));
}

}  // namespace

VIPER_TEST("audio: biquad responses match their design") {
    audio::Biquad lp;
    lp.set(audio::Biquad::Type::LowPass, audio::kSampleRate, 1000.0, 0.7071);
    CHECK(std::abs(lp.magnitude(audio::kSampleRate, 10.0) - 1.0) < 0.01);
    CHECK(std::abs(lp.magnitude(audio::kSampleRate, 1000.0) - 0.7071) < 0.01);
    CHECK(lp.magnitude(audio::kSampleRate, 10000.0) < 0.012);  // -12 dB/octave

    audio::Biquad shelf;
    shelf.set(audio::Biquad::Type::HighShelf, audio::kSampleRate, 800.0, 0.7, -16.0);
    CHECK(std::abs(db(shelf.magnitude(audio::kSampleRate, 50.0))) < 0.5);
    CHECK(std::abs(db(shelf.magnitude(audio::kSampleRate, 12000.0)) + 16.0) < 0.5);

    // A filtered sine settles to the designed gain.
    audio::Biquad bp;
    bp.set(audio::Biquad::Type::BandPass, audio::kSampleRate, 2000.0, 2.0);
    audio::Oscillator osc;
    double e = 0.0;
    for (int i = 0; i < 48000; ++i) {
        const float y = bp.process(osc.next(2000.0F, audio::kSampleRate));
        if (i >= 24000) {
            e += static_cast<double>(y) * static_cast<double>(y);
        }
    }
    CHECK(std::abs(std::sqrt(e / 24000.0) - std::sqrt(0.5)) < 0.01);
}

VIPER_TEST("audio: seeded noise repeats and has the expected spread") {
    audio::Rng a(42), b(42), c(43);
    bool same = true, differs = false;
    double sum = 0.0, sq = 0.0;
    for (int i = 0; i < 100000; ++i) {
        const float x = a.white();
        same = same && x == b.white();
        differs = differs || x != c.white();
        CHECK(x >= -1.0F && x < 1.0F);
        sum += static_cast<double>(x);
        sq += static_cast<double>(x) * static_cast<double>(x);
    }
    CHECK(same && differs);
    CHECK(std::abs(sum / 100000.0) < 0.01);
    CHECK(std::abs(sq / 100000.0 - 1.0 / 3.0) < 0.01);  // uniform [-1, 1)
}

VIPER_TEST("audio: mailbox hands over the newest whole value") {
    struct Pair {
        std::uint64_t a = 0, b = 0;
    };
    audio::Mailbox<Pair> box;
    Pair p{};
    CHECK(!box.read(p));
    box.write({1, 2});
    box.write({3, 6});
    CHECK(box.read(p) && p.a == 3 && p.b == 6);  // the newest; the older one is skipped
    CHECK(!box.read(p) && p.a == 3);

    // Two threads: values never tear and never go backwards.
    std::atomic<bool> done{false};
    std::thread writer([&] {
        for (std::uint64_t i = 1; i <= 200000; ++i) {
            box.write({i, i * 2});
        }
        done.store(true);
    });
    std::uint64_t last = 0;
    bool torn = false, backwards = false;
    for (;;) {
        const bool finished = done.load();
        if (box.read(p)) {
            torn = torn || p.b != p.a * 2;
            backwards = backwards || p.a < last;
            last = p.a;
        } else if (finished) {
            break;
        }
    }
    writer.join();
    CHECK(!torn && !backwards);
    CHECK(last == 200000);
}

VIPER_TEST("audio: mixer limits, fades out when inactive and keeps its volume") {
    for (int i = -800; i <= 800; ++i) {
        const float x = static_cast<float>(i) * 0.01F;
        const float y = audio::soft_limit(x);
        CHECK(std::abs(y) <= 1.0F);
        CHECK((x >= 0.0F) == (y >= 0.0F));
    }
    CHECK(audio::soft_limit(0.3F) == 0.3F);

    struct Dc final : audio::Source {
        float level = 0.25F;
        void render(float* out, std::size_t frames) noexcept override {
            for (std::size_t i = 0; i < frames * 2; ++i) {
                out[i] += level;
            }
        }
    } dc;
    audio::Mixer mix;
    mix.add(dc);
    std::vector<float> buf(std::size_t{4800} * 2);
    mix.render(buf);
    CHECK(std::abs(buf.back() - 0.25F) < 1e-4F);
    mix.set_volume(2.0F);
    mix.render(buf);
    mix.render(buf);
    CHECK(std::abs(buf.back() - 0.5F) < 1e-3F);
    mix.set_active(false);
    mix.render(buf);  // 100 ms: past the 80 ms fade
    CHECK(buf.back() == 0.0F);
    const audio::Mixer::Meter m = mix.meter();
    CHECK(m.peak > 0.49F && m.peak < 0.51F);
    CHECK(m.frames == std::uint64_t{4800} * 4);
    dc.level = 3.0F;  // overload: limited, and the meter says so
    mix.set_active(true);
    mix.render(buf);
    mix.render(buf);
    const audio::Mixer::Meter m2 = mix.meter();
    CHECK(m2.peak <= 1.0F && m2.limiting < -6.0F);
}

VIPER_TEST("audio: WAV files round-trip") {
    std::vector<float> s;
    audio::Oscillator osc;
    for (int i = 0; i < 4800; ++i) {
        const float x = 0.5F * osc.next(440.0F, audio::kSampleRate);
        s.push_back(x);
        s.push_back(-x);
    }
    const auto path = std::filesystem::temp_directory_path() / "viper_test_audio.wav";
    CHECK(audio::write_wav(path, s, 2, 48000));
    audio::WavData d;
    CHECK(audio::read_wav(path, d));
    CHECK(d.channels == 2 && d.rate == 48000 && d.samples.size() == s.size());
    float worst = 0.0F;
    for (std::size_t i = 0; i < s.size() && i < d.samples.size(); ++i) {
        worst = std::max(worst, std::abs(s[i] - d.samples[i]));
    }
    CHECK(worst < 1.0F / 32767.0F);
    std::filesystem::remove(path);
}

VIPER_TEST("sound: cockpit sound follows engine power and airspeed") {
    sound::CockpitInput idle;
    idle.on_ground = true;
    sound::CockpitInput mil = idle;
    mil.power = 50.0F;
    sound::CockpitInput ab = idle;
    ab.power = 100.0F;

    const auto s_idle = render_steady(idle, 1.0);
    const auto s_mil = render_steady(mil, 1.0);
    const auto s_ab = render_steady(ab, 1.0);
    CHECK(db(rms(s_mil)) > db(rms(s_idle)) + 6.0);  // MIL clearly louder than idle
    // The afterburner is noticed, but is no jump in loudness.
    const double step = db(rms(render_steady(ab, 8.0))) - db(rms(render_steady(mil, 8.0)));
    CHECK(step > 1.2 && step < 2.8);
    CHECK(rms(s_ab) < 0.5);

    // Exhaust noise is left behind with speed.
    const sound::CockpitTuning exhaust = only({"exhaust_db"});
    sound::CockpitInput ab_fast = ab;
    ab_fast.mach = 0.8F;
    const double hz = static_cast<double>(exhaust.exhaust_hz);
    CHECK(db(rms(render_steady(ab, 1.0, exhaust), hz)) >
          db(rms(render_steady(ab_fast, 1.0, exhaust), hz)) + 6.0);

    // Airflow noise grows with dynamic pressure (about 20 dB per tenfold q).
    sound::CockpitInput slow = mil, fast = mil;
    slow.on_ground = fast.on_ground = false;
    slow.gear = fast.gear = 0.0F;
    slow.qbar = 2000.0F;
    fast.qbar = 20000.0F;
    const sound::CockpitTuning air = only({"airflow_db"});
    const double air_slow = rms(render_steady(slow, 1.0, air));
    const double air_fast = rms(render_steady(fast, 1.0, air));
    CHECK(db(air_fast) > db(air_slow) + 15.0);
}

VIPER_TEST("sound: the fan's whine slides with power and is gone at full power") {
    const sound::CockpitTuning fan = only({"fan_db"});
    const auto pitch = [&](float power) {
        const float n = std::pow(std::min(power, 50.0F) / 50.0F, fan.rpm_curve);
        return static_cast<double>(fan.fan_idle_hz + n * (fan.fan_mil_hz - fan.fan_idle_hz));
    };
    // In flight: the clean tone alone.
    const auto whine = [&](float power) {
        sound::CockpitInput in;
        in.power = power;
        in.qbar = 10000.0F;
        return render_steady(in, 1.0, fan);
    };
    const double level = static_cast<double>(fan.fan_db);
    for (const float power : {0.0F, 5.0F, 15.0F}) {
        CHECK(std::abs(db(rms(whine(power), pitch(power), 8.0)) - level) < 1.5);
    }
    for (const float power : {45.0F, 50.0F, 100.0F}) {
        CHECK(db(rms(whine(power), pitch(power), 8.0)) < level - 30.0);
    }

    // Standing still, a breathy band around the tone adds as much again.
    const double flying = rms(whine(0.0F));
    const double standing = rms(render_steady(sound::CockpitInput{}, 4.0, fan));
    CHECK(std::abs(db(standing) - db(flying) - 3.0) < 1.0);
}

VIPER_TEST("sound: the core's hum follows engine speed") {
    const sound::CockpitTuning core = only({"core_db"});
    sound::CockpitInput idle;
    sound::CockpitInput mil;
    mil.power = 50.0F;
    const auto s_idle = render_steady(idle, 1.0, core);
    const auto s_mil = render_steady(mil, 1.0, core);
    const auto idle_hz = static_cast<double>(core.core_idle_hz);
    const auto mil_hz = static_cast<double>(core.core_mil_hz);
    CHECK(rms(s_mil, mil_hz, 12.0) > 3.0 * rms(s_idle, mil_hz, 12.0));
    CHECK(rms(s_idle, idle_hz, 12.0) > 3.0 * rms(s_mil, idle_hz, 12.0));
}

VIPER_TEST("sound: the noise rings in the cockpit and reaches both ears alike only in the lows") {
    sound::CockpitInput mil;
    mil.power = 50.0F;
    const sound::CockpitTuning rings = only({"roar_db"});
    sound::CockpitTuning flat = rings;
    flat.resonance = 0.0F;
    const auto s_rings = render_steady(mil, 4.0, rings);
    const auto s_flat = render_steady(mil, 4.0, flat);
    const auto gain = [&](double hz) {
        return db(rms(s_rings, hz, 12.0)) - db(rms(s_flat, hz, 12.0));
    };
    CHECK(gain(216.0) > gain(175.0) + 4.0);
    CHECK(gain(216.0) > gain(320.0) + 4.0);
    CHECK(std::abs(gain(1500.0)) < 1.0);

    // Correlation of the two channels in a band: 1 the same, 0 independent.
    // (The highs of the ECS hiss alone, away from the strong lows.)
    const auto alike = [](const std::vector<float>& s, double hz) {
        audio::Biquad l, r;
        l.set(audio::Biquad::Type::BandPass, audio::kSampleRate, hz, 2.0);
        r.set(audio::Biquad::Type::BandPass, audio::kSampleRate, hz, 2.0);
        double ll = 0.0, rr = 0.0, lr = 0.0;
        for (std::size_t i = 0; i < s.size(); i += 2) {
            const auto a = static_cast<double>(l.process(s[i]));
            const auto b = static_cast<double>(r.process(s[i + 1]));
            ll += a * a;
            rr += b * b;
            lr += a * b;
        }
        return lr / std::sqrt(ll * rr);
    };
    CHECK(alike(s_flat, 100.0) > 0.9);
    CHECK(std::abs(alike(render_steady(mil, 4.0, only({"ecs_db"})), 4000.0)) < 0.25);
}

VIPER_TEST("sound: the helmet slider goes from the open cockpit to the measured helmet") {
    // At 1 the published HGU-55/P attenuation within 1.5 dB at every octave
    // band, at 0 nothing.
    for (std::size_t i = 0; i < sound::kHelmetBandHz.size(); ++i) {
        const auto hz = static_cast<double>(sound::kHelmetBandHz[i]);
        const double want = -static_cast<double>(sound::kHelmetAttenuationDb[i]);
        CHECK(std::abs(sound::helmet_response_db(hz) - want) < 1.5);
        CHECK(std::abs(sound::helmet_response_db(hz, 0.0)) < 0.01);
    }

    // The rendered sound follows it: quieter in the lows, far more in the highs.
    sound::CockpitInput fast;
    fast.power = 50.0F;
    fast.qbar = 20000.0F;
    sound::CockpitTuning t;
    const auto open = render_steady(fast, 1.0, t);
    t.helmet = 1.0F;
    const auto helmet = render_steady(fast, 1.0, t);
    CHECK(std::abs(db(rms(open, 100.0)) - db(rms(helmet, 100.0)) - 10.8) < 2.0);
    // (The highs are measured on the ECS hiss alone: in the full mix the lows
    // leak through the measuring band-pass.)
    sound::CockpitTuning hiss = only({"ecs_db"});
    const auto h_open = render_steady(fast, 1.0, hiss);
    hiss.helmet = 1.0F;
    const auto h_helmet = render_steady(fast, 1.0, hiss);
    CHECK(db(rms(h_open, 4000.0, 8.0)) > db(rms(h_helmet, 4000.0, 8.0)) + 35.0);
}

VIPER_TEST("sound: the master level moves everything, the lock tone too") {
    sound::CockpitInput in;
    in.power = 50.0F;
    in.seeker_locked = true;
    for (const sound::CockpitTuning& base : {only({"roar_db"}), only({"seeker_lock_db"})}) {
        sound::CockpitTuning lower = base;
        lower.master_db = -10.0F;
        const double by =
            db(rms(render_steady(in, 1.0, base))) - db(rms(render_steady(in, 1.0, lower)));
        CHECK(std::abs(by - 10.0) < 0.1);
    }
}

// W10b P4b: the seeker lock tone. The SeekerTone piece is self-contained —
// it reads the lock state and a frequency and owns its oscillator and gain
// easing — so it is tested directly as well as through the cockpit sound.
VIPER_TEST("sound: the seeker lock tone is tone under lock, silence without") {
    constexpr float hz = 880.0F;
    // Render `seconds` of the piece into an interleaved stereo buffer (the
    // rms helper reads the left channel of a stereo buffer).
    const auto render = [](bool locked, double seconds) {
        sound::SeekerTone tone;
        const std::size_t n = static_cast<std::size_t>(seconds * audio::kSampleRate);
        std::vector<float> out(n * 2, 0.0F);
        for (std::size_t i = 0; i < n; ++i) {
            const float x = tone.next(locked, hz, audio::kSampleRate);
            out[i * 2] = x;
            out[i * 2 + 1] = x;
        }
        return out;
    };
    const auto on = render(true, 0.5);
    const auto off = render(false, 0.5);
    // Under lock: a tone at its frequency, near full level after the attack.
    CHECK(rms(on, static_cast<double>(hz), 8.0) > 0.3);
    // Without a lock: silence, at any level of the (unused) frequency.
    CHECK(rms(off) < 1e-4);
    CHECK(rms(render(false, 0.5), static_cast<double>(hz), 8.0) < 1e-4);
    // The lock edge eases in rather than clicking: the first 10 ms (the
    // attack time) carry far less power than the settled tone. The buffer is
    // interleaved, so the frame counts double.
    const std::size_t early = static_cast<std::size_t>(0.01 * audio::kSampleRate) * 2;
    const std::size_t tail = static_cast<std::size_t>(0.1 * audio::kSampleRate) * 2;
    double e = 0.0;
    double s = 0.0;
    for (std::size_t i = 0; i < early; ++i) {
        e += static_cast<double>(on[i]) * static_cast<double>(on[i]);
    }
    for (std::size_t i = on.size() - tail; i < on.size(); ++i) {
        s += static_cast<double>(on[i]) * static_cast<double>(on[i]);
    }
    CHECK(e * (1.0 / static_cast<double>(early)) < 0.25 * s * (1.0 / static_cast<double>(tail)));
    // Deterministic in its own right: the same input gives the same samples.
    CHECK(render(true, 0.2) == render(true, 0.2));
}

// W10b P4b (review 163 m7): after a lock is lost the envelope decays out and
// snaps to exact zero below 1e-6 — the way audio::Thump guards its amplitude.
// A denormal parked there would tax every later sample on the audio thread,
// inaudibly, for the rest of the session.
VIPER_TEST("sound: the seeker lock tone's envelope snaps to exact zero after a lock is lost") {
    constexpr float hz = 880.0F;
    sound::SeekerTone tone;
    const std::size_t hold = static_cast<std::size_t>(0.1 * audio::kSampleRate);
    const std::size_t n = hold + static_cast<std::size_t>(1.5 * audio::kSampleRate);
    float last = 0.0F;
    for (std::size_t i = 0; i < n; ++i) {
        last = tone.next(i < hold, hz, audio::kSampleRate);
    }
    // 1.5 s of silence is well past the ~0.83 s the 60 ms release needs to
    // reach 1e-6: the sample is exact zero, not a parked subnormal.
    CHECK(last == 0.0F);
}

VIPER_TEST("sound: the cockpit sound carries the seeker lock tone from the input") {
    sound::CockpitInput base;
    base.on_ground = false;
    base.power = 50.0F;
    sound::CockpitInput locked = base;
    locked.seeker_locked = true;
    // Every layer silent but the tone: what the band shows is the tone's.
    sound::CockpitTuning tone_only = only({"seeker_lock_db"});
    const auto quiet = render_steady(base, 1.0, tone_only);
    const auto tone = render_steady(locked, 1.0, tone_only);
    const double hz = static_cast<double>(tone_only.seeker_lock_hz);
    CHECK(rms(tone, hz, 8.0) > 10.0 * rms(quiet, hz, 8.0));
    // And the tone sits at its tuned level, within 1 dB: the full-scale sine
    // of the tuning gain (kToneNorm normalises a sine's RMS to the gain). A
    // relative bound, not the old ±40 % absolute one, which let the level
    // move 3 dB — kToneNorm removed, say — and still pass (review 163 m8).
    const double want = static_cast<double>(audio::db_to_gain(tone_only.seeker_lock_db));
    CHECK(std::abs(db(rms(tone, hz, 8.0)) - db(want)) < 1.0);
    // The tone is a headset-injected avionics tone: it is added after the
    // helmet filters, so the helmet knob must not change it (review 163 M1 —
    // before that fix the 880 Hz tone lost ~20 dB to the shell and followed
    // the knob). The same level at bare head and at the deepest helmet.
    tone_only.helmet = 0.0F;
    const auto bare = render_steady(locked, 1.0, tone_only);
    tone_only.helmet = 1.0F;
    const auto sealed = render_steady(locked, 1.0, tone_only);
    CHECK(std::abs(db(rms(bare, hz, 8.0)) - db(want)) < 1.0);
    CHECK(std::abs(db(rms(sealed, hz, 8.0)) - db(want)) < 1.0);
}

// W10b P4b (review 163 m9): the two edges use different time constants — a
// 10 ms attack in, a 60 ms release out. Rendering a constant lock cannot see
// the difference (a slower attack only lowers the early power further), and
// an instantaneous release would pass; these windows around each edge fail
// under a swap of the constants and under a click on lock loss.
VIPER_TEST("sound: the seeker lock tone's edges ease asymmetrically — quick in, slow out") {
    constexpr float hz = 880.0F;
    // Render a lock held for 0.2 s and then lost, and measure the mean square
    // (the tone's power) in windows around each edge.
    sound::SeekerTone tone;
    const auto frames = [](double seconds) {
        return static_cast<std::size_t>(seconds * audio::kSampleRate);
    };
    const std::size_t hold = frames(0.2);
    const std::size_t n = frames(0.8);
    std::vector<float> v(n);
    for (std::size_t i = 0; i < n; ++i) {
        v[i] = tone.next(i < hold, hz, audio::kSampleRate);
    }
    const auto power = [&](std::size_t a, std::size_t b) {
        double e = 0.0;
        for (std::size_t i = a; i < b; ++i) {
            e += static_cast<double>(v[i]) * static_cast<double>(v[i]);
        }
        return e / static_cast<double>(b - a);
    };
    const double steady = power(hold - frames(0.05), hold);  // the settled tone
    // Attack: the first 10 ms (one attack time constant) carry far less power
    // than the settled tone — no click on lock gain — but by 10..30 ms the
    // tone is well up. A 60 ms attack (the constants swapped) would still be
    // near a twentieth of the level there and fails the second check.
    CHECK(power(0, frames(0.01)) < 0.25 * steady);
    CHECK(power(frames(0.01), frames(0.03)) > 0.25 * steady);
    // Release: a few ms after the edge the tone is still there — the 60 ms
    // release has barely begun, so an instantaneous release (a click on lock
    // loss) or the swapped 10 ms constants drop it well below half — and
    // ~0.3 s after the edge (five release time constants) it is gone.
    CHECK(power(hold + frames(0.002), hold + frames(0.008)) > 0.5 * steady);
    CHECK(power(hold + frames(0.3), n) < 0.001 * steady);
}

VIPER_TEST("sound: the demo flight renders the same twice, finite and within full scale") {
    const auto run = [] {
        sound::CockpitSound s;
        audio::Mixer mix;
        mix.add(s);
        std::vector<float> all;
        std::vector<float> tick(std::size_t{120} * 2);  // one 400 Hz tick at 48 kHz
        for (int k = 0; k < static_cast<int>(sound::kDemoSeconds * 400.0); ++k) {
            s.submit(sound::demo_profile(k / 400.0));
            mix.render(tick);
            all.insert(all.end(), tick.begin(), tick.end());
        }
        return all;
    };
    const auto a = run();
    const auto b = run();
    CHECK(a == b);
    bool finite = true;
    float peak = 0.0F;
    for (const float x : a) {
        finite = finite && std::isfinite(x);
        peak = std::max(peak, std::abs(x));
    }
    CHECK(finite);
    CHECK(peak < 1.0F && peak > 0.05F);
}

VIPER_TEST("sound: tuning files round-trip and clamp") {
    sound::CockpitTuning t;
    t.fan_db = -31.5F;
    t.helmet = 0.4F;
    const auto path = std::filesystem::temp_directory_path() / "viper_test_sound.txt";
    CHECK(sound::save_tuning(path, t));
    sound::CockpitTuning u;
    CHECK(sound::load_tuning(path, u));
    CHECK(u.fan_db == -31.5F && u.helmet == 0.4F && u.roar_db == t.roar_db);
    {
        // Only what was changed is in the file: the rest follows the defaults of
        // the version that reads it.
        std::ifstream f(path);
        std::vector<std::string> values;
        for (std::string line; std::getline(f, line);) {
            if (!line.starts_with('#')) {
                values.push_back(line);
            }
        }
        CHECK(values == std::vector<std::string>({"fan_db = -31.5", "helmet = 0.4"}));
    }
    {
        std::FILE* f = std::fopen(path.string().c_str(), "w");
        std::fputs("# comment\nfan_db = 99\nnot_a_setting = 1\n  ecs_db=-50 \n", f);
        std::fclose(f);
    }
    sound::CockpitTuning w;
    CHECK(sound::load_tuning(path, w));
    CHECK(w.fan_db == 0.0F && w.ecs_db == -50.0F);
    std::filesystem::remove(path);
}
