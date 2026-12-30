// W09 P3: the shared test scaffolding for the guidance tests — the site, the
// fixture (a scratch copy of test_round with weapon.csv keys edited and table
// files rewritten), the plan's truth seeker, and the world that hosts the
// guidance and munition systems. Extracted from test_guidance.cpp verbatim so
// test_guidance_scenarios.cpp (the six-case acceptance table) flies the same
// worlds the unit tests do; the code is unchanged apart from the `inline`s
// and the moved namespace. Lives in tests/ like everything here: the truth
// seeker in particular can never ship in a weapon (the plan's rule).
#pragma once

#include "test_harness.hpp"

#include <viper/sim/components.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/presentation.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using namespace viper;
namespace wp = viper::weapons;
namespace wd = viper::world;

inline std::filesystem::path data_dir() {
    return std::filesystem::path(VIPER_DATA_DIR);
}

inline const wp::WeaponLibrary& library() {
    static const wp::WeaponLibrary lib(data_dir() / "weapons");
    return lib;
}

inline std::uint16_t type_of(const wp::WeaponLibrary& lib, const char* name) {
    const auto t = lib.find(name);
    CHECK(t.has_value());
    return t.value_or(0);
}

inline constexpr double kLat = 36.6;
inline constexpr double kLon = -115.5;
inline constexpr double kDeg = 0.017453292519943295;

// Rotation with these body axes (ECEF unit vectors) as a quaternion: the
// munition_system.cpp from_axes (the test_munition.cpp copy of this helper
// is the same formula in different notation).
inline sim::Quat quat_from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) {
    const double m00 = x.x, m10 = x.y, m20 = x.z;
    const double m01 = y.x, m11 = y.y, m21 = y.z;
    const double m02 = z.x, m12 = z.y, m22 = z.z;
    const double tr = m00 + m11 + m22;
    sim::Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s};
    } else if (m00 > m11 && m00 > m22) {
        const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
        q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
    } else if (m11 > m22) {
        const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
        q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
    } else {
        const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
        q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
    }
    return sim::normalized(q);
}

// The local frame at the test site, as the munition tests build it.
struct Site {
    sim::geo::NedFrame ned;
    Site() { ned = sim::geo::ned_frame(sim::radians(kLat * kDeg), sim::radians(kLon * kDeg)); }
    sim::Vec3 at(double height) const {
        return sim::geo::to_ecef(
            {sim::radians(kLat * kDeg), sim::radians(kLon * kDeg), sim::metres(height)});
    }
    // Body x along `forward` (a horizontal-ish ECEF direction), z as near
    // local down as it can be.
    sim::Quat attitude(const sim::Vec3& forward) const {
        const sim::Vec3 x = sim::normalized(forward);
        const sim::Vec3 z = sim::normalized(ned.down - x * sim::dot(ned.down, x));
        return quat_from_axes(x, sim::cross(z, x), z);
    }
};

// A narrow ridge east of the site origin: ground rises `height` over
// `windward` metres, then drops back to flat over `lee` metres. A target
// just past the crest is masked: releases that hit the windward face land
// short of it and releases that clear the crest land well past it. With a
// `valley` depth the ground past the lee instead sinks `valley` metres
// below flat over `valley_width` metres and rises back: a target on the
// valley floor stays masked by the crest longer than one on flat ground,
// while a release that clears the crest is unaffected.
class CrestGround final : public sim::Ground {
public:
    CrestGround(const Site& site, double crest_east, double height, double windward, double lee,
                double valley = 0.0, double valley_width = 300.0)
        : site_(site),
          crest_(crest_east),
          height_(height),
          windward_(windward),
          lee_(lee),
          valley_(valley),
          valley_width_(valley_width) {}
    double height_above(const sim::Vec3& ecef, sim::Vec3& up_ecef) const override {
        const sim::geo::Geodetic g = sim::geo::to_geodetic(ecef);
        up_ecef = -sim::geo::ned_frame(g.latitude, g.longitude).down;
        const double east_m = sim::dot(ecef - origin_, site_.ned.east);
        double elevation = 0.0;
        if (east_m > crest_ - windward_ && east_m < crest_) {
            elevation = height_ * (east_m - (crest_ - windward_)) / windward_;
        } else if (east_m >= crest_ && east_m < crest_ + lee_) {
            elevation = height_ * (1.0 - (east_m - crest_) / lee_);
        } else if (valley_ > 0.0 && east_m >= crest_ + lee_ &&
                   east_m < crest_ + lee_ + valley_width_) {
            const double half = 0.5 * valley_width_;
            const double into = east_m - (crest_ + lee_);
            elevation =
                into < half ? -valley_ * into / half : -valley_ * (1.0 - (into - half) / half);
        }
        return g.height.si() - elevation;
    }
    bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        sim::Vec3 up;
        if (height_above(a, up) < 0.0 || height_above(b, up) < 0.0) {
            return false;
        }
        for (int i = 1; i <= 256; ++i) {
            if (height_above(a + (b - a) * (static_cast<double>(i) / 257.0), up) < 0.0) {
                return false;
            }
        }
        return true;
    }
    sim::SurfaceKind surface_kind(const sim::Vec3& /*ecef*/) const override {
        return sim::SurfaceKind::Bare;
    }

private:
    Site site_;
    sim::Vec3 origin_ = site_.at(0.0);
    double crest_ = 0.0;
    double height_ = 0.0;
    double windward_ = 0.0;
    double lee_ = 0.0;
    double valley_ = 0.0;
    double valley_width_ = 300.0;
};

// A scratch library: the base weapon (test_round by default; the W09 P3
// scenarios base variants on test_missile) copied under `name`, weapon.csv keys
// edited ("key" edits the value column, "@key" the kind word) and the listed
// table files rewritten (one row per pair, constant over Mach). The W05 test
// does the same without tables; the level-flight fixture needs a cl_max with
// lift in it, because test_round's is zero.
struct Fixture {
    std::unique_ptr<wp::WeaponLibrary> lib;
    Fixture(const char* name, const std::vector<std::pair<std::string, std::string>>& edits,
            const std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>&
                tables = {},
            const char* base = "test_round") {
        namespace fs = std::filesystem;
        // A scratch directory for this fixture. The name is not unique across
        // processes (two test binaries from two build trees can run at once),
        // so safety comes from create_directory being atomic — exactly one
        // racer claims each name — not from the name: walk attempt names until
        // one is free, and never remove a directory we did not claim (the fixed
        // name the W05 pattern used would let a remove_all delete another
        // process's live directory).
        static int n = 0;
        fs::path root;
        std::error_code ec;
        bool claimed = false;
        for (int attempt = 0; attempt < 64 && !claimed; ++attempt) {
            root = fs::temp_directory_path() /
                   ("viper_guidance_test_" + std::to_string(n) + "_" + std::to_string(attempt));
            claimed = fs::create_directory(root, ec);
            if (!claimed && ec != std::errc::file_exists) {
                break;  // a real error: the copy below fails loudly
            }
        }
        ++n;
        CHECK(claimed);
        const fs::path data = fs::path(VIPER_DATA_DIR) / "weapons";
        fs::copy(data / base, root / name, fs::copy_options::recursive);
        std::ifstream in(root / name / "weapon.csv");
        std::stringstream ss;
        ss << in.rdbuf();
        std::string text = ss.str();
        in.close();
        for (const auto& [key_or_word, value] : edits) {
            const bool word = key_or_word.front() == '@';
            const std::string key = word ? key_or_word.substr(1) : key_or_word;
            const std::size_t at = text.find("\n" + key + ",");
            if (at == std::string::npos) {
                CHECK(false);  // no such key: the edit list is wrong
                continue;
            }
            std::size_t from = at + 2 + key.size();
            if (word) {
                from = text.find(',', from) + 1;
            }
            const std::size_t to = text.find(',', from);
            text.replace(from, to - from, value);
        }
        std::ofstream(root / name / "weapon.csv", std::ios::binary) << text;
        for (const auto& [table, rows] : tables) {
            std::ofstream out(root / name / (table + ".csv"));
            out << "mach,value,unit,page,status,basis\n";
            for (const auto& [x, y] : rows) {
                out << x << "," << y << ",,,tuning,invented for the test\n";
            }
        }
        lib = std::make_unique<wp::WeaponLibrary>(root);
        fs::remove_all(root, ec);  // ours: claimed above, nobody else's
    }
};

// The plan's truth seeker, test only: a SeekerKind::None munition with a
// target gets its MunitionSeeker track filled from true geometry at 100 Hz
// (the Systems rate, so guidance holds it for four Physics ticks), never
// losing lock. It lives in tests/ so it can never ship in a weapon. The
// munition's own geometry comes from the point mass; the target's from its
// Kinematics. Guidance itself never reads either: it reads only the track
// this writes.
//
// acquire_range (W09 P3 scenarios): the seeker acquires once the target is
// within it — the default (1e18) tracks from the first update, the unit-test
// behaviour; the loft scenario sets a finite range so the midcourse law runs
// first, as it would with a real seeker that cannot see the target until it
// is close.
class TruthSeeker {
public:
    TruthSeeker(sim::World& world, const wp::WeaponLibrary& lib, double acquire_range = 1e18)
        : lib_(&lib), acquire_range_(acquire_range) {
        world.add_system(sim::RateGroup::Systems, "test.truth_seeker",
                         [this](sim::World& w) { step(w); });
    }

    void step(sim::World& world) {
        const sim::Tick now = world.tick();
        world.ecs().each<wp::MunitionBody, wp::MunitionSeeker>(
            [&](sim::Entity, wp::MunitionBody& b, wp::MunitionSeeker& sk) {
                if (b.phase == wp::phase::kDead || b.phase == wp::phase::kAttached) {
                    return;
                }
                // The truth seeker stands in for the real seeker systems
                // (W10/W13): only weapons without a seeker of their own.
                if ((*lib_)[b.type].seeker.kind != wp::SeekerKind::None) {
                    return;
                }
                const sim::SimId tid = sk.target.valid() ? sk.target : sk.intended;
                if (!tid.valid()) {
                    return;  // launched at nothing: the seeker stays in Search (launch grace)
                }
                const sim::Entity t = world.ecs().find(tid);
                if (t.is_null()) {
                    return;  // the target is gone: hold the track, never lose lock
                }
                const wd::Kinematics& tk = world.ecs().get<wd::Kinematics>(t);
                const sim::Vec3 r = tk.ecef - b.s.ecef;
                const double range = sim::norm(r);
                if (range < 1e-6) {
                    return;  // degenerate: hold
                }
                if (range > acquire_range_) {
                    return;  // not yet inside the acquisition range: stay in Search
                }
                const sim::Vec3 los = r * (1.0 / range);
                const sim::Vec3 v_rel = tk.velocity - b.s.velocity;
                if (sk.state != wp::seeker_state::kTrack) {
                    sk.state = wp::seeker_state::kTrack;
                    sk.state_since_tick = static_cast<std::uint32_t>(now);
                }
                sk.target = tid;
                sk.los = los;
                // The unit los rotates with the relative velocity's
                // perpendicular part: dlos/dt = v_rel_perp / range, and for a
                // unit vector los_rate = los x dlos/dt = los x v_rel / range.
                sk.los_rate = sim::cross(los, v_rel) * (1.0 / range);
                sk.range = range;
                sk.closing = -sim::dot(v_rel, los);
                sk.signal = 1.0;
                sk.threshold = 0.0;
                sk.axis = los;
                // Track noise (W09 P3): the draw lives where the seeker
                // update happens. The truth seeker is the only writer in P3,
                // so it calls the shared library helper here (W10/W13's real
                // seekers will call the same helper at their updates); the
                // helper draws from the munition's saved stream (DR-02) and
                // is a no-op unless the definition sets track_noise.
                wp::apply_track_noise((*lib_)[b.type].guidance, sk, b.rng);
            });
    }

private:
    const wp::WeaponLibrary* lib_;
    double acquire_range_;
};

// A world with the guidance and munition systems over a flat plane at
// height 0, listening for events. The guidance system is built first, so
// weapons.guidance runs before weapons.dynamics, as the Session does.
struct GuideWorld {
    std::unique_ptr<sim::World> world;
    wd::Environment env;
    std::unique_ptr<wp::GuidanceSystem> guidance;
    std::unique_ptr<wp::MunitionSystem> munitions;
    const wp::WeaponLibrary& lib;
    sim::EventBuffer events;
    sim::EventBuffer* sink = nullptr;
    Site site;

    // The world seed parameterises the munition RNG streams (World::make_stream
    // mixes it in): the reproducibility test needs two worlds with different
    // seeds, and the default keeps every existing caller on the same stream.
    explicit GuideWorld(const wp::WeaponLibrary& l, std::uint64_t seed = 21) : lib(l) {
        world = std::make_unique<sim::World>(seed);
        sim::register_engine_components(world->ecs());
        wd::register_components(world->ecs());
        wp::register_components(world->ecs());
        guidance = std::make_unique<wp::GuidanceSystem>(*world, env, lib);
        munitions = std::make_unique<wp::MunitionSystem>(*world, env, lib);
        guidance->set_event_sink(&events);
        munitions->set_event_sink(&events);
        sink = &events;
    }

    sim::SimId spawn(std::uint16_t type, double height, const sim::Vec3& forward, double speed,
                     sim::SimId target = {}) {
        wp::LaunchState ls;
        ls.ecef = site.at(height);
        ls.attitude = site.attitude(forward);
        ls.velocity = sim::normalized(forward) * speed;
        ls.launcher = sim::SimId{77};
        ls.side = 1;
        ls.target = target;
        return world->ecs().sim_id(wp::spawn_munition(*world, lib, type, ls, sink));
    }

    [[nodiscard]] sim::Entity entity(sim::SimId id) const { return world->ecs().find(id); }
    template <typename T>
    [[nodiscard]] const T& get(sim::SimId id) const {
        return world->ecs().get<T>(world->ecs().find(id));
    }
    [[nodiscard]] const wp::MunitionBody& body(sim::SimId id) const {
        return get<wp::MunitionBody>(id);
    }
    [[nodiscard]] const wp::MunitionGuidance& guidance_of(sim::SimId id) const {
        return get<wp::MunitionGuidance>(id);
    }
    [[nodiscard]] const wp::MunitionSeeker& seeker(sim::SimId id) const {
        return get<wp::MunitionSeeker>(id);
    }
    void run(double seconds) {
        world->run_until(world->tick() + static_cast<sim::Tick>(seconds * sim::kBaseRateHz));
    }
    // Steps until the body is Dead; false if it is not within `max_s`.
    bool run_to_death(sim::SimId id, double max_s) {
        const sim::Tick end = world->tick() + static_cast<sim::Tick>(max_s * sim::kBaseRateHz);
        while (world->tick() < end) {
            world->step();
            if (body(id).phase == wp::phase::kDead) {
                return true;
            }
        }
        return false;
    }
};

// Shared scaffolding ends here.
