// W09 P1: the guidance laws, the phase machine and the test-only truth
// seeker. Acceptance from docs/plans/W09-guidance-laws.md: command sign and
// magnitude for a hand-set line-of-sight rate; zero command during unlock
// and the g limit (not the command) ramping from 0 to full; gravity
// compensation holding a level flight path with no target motion; plus the
// ballistic entry with the LostTarget self-destruct and a truth-seeker
// geometry check. The fixtures edit the shipped test_round CSVs in a temp
// directory (every guidance key exists there); no new weapon data ships, per
// the plan's P1 rule.
#include "test_harness.hpp"

#include <viper/fm/atmosphere.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/components.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/guidance.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>
#include <viper/world/ids.hpp>

#include <algorithm>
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

namespace {

std::filesystem::path data_dir() {
    return std::filesystem::path(VIPER_DATA_DIR);
}

const wp::WeaponLibrary& library() {
    static const wp::WeaponLibrary lib(data_dir() / "weapons");
    return lib;
}

std::uint16_t type_of(const wp::WeaponLibrary& lib, const char* name) {
    const auto t = lib.find(name);
    CHECK(t.has_value());
    return t.value_or(0);
}

constexpr double kLat = 36.6;
constexpr double kLon = -115.5;
constexpr double kDeg = 0.017453292519943295;

// Rotation with these body axes (ECEF unit vectors) as a quaternion: the
// munition_system.cpp from_axes (the test_munition.cpp copy of this helper
// is the same formula in different notation).
sim::Quat quat_from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) {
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

// A scratch library: test_round copied under `name`, weapon.csv keys edited
// ("key" edits the value column, "@key" the kind word) and the listed table
// files rewritten (one row per pair, constant over Mach). The W05 test does
// the same without tables; the level-flight fixture needs a cl_max with lift
// in it, because test_round's is zero.
struct Fixture {
    std::unique_ptr<wp::WeaponLibrary> lib;
    Fixture(const char* name, const std::vector<std::pair<std::string, std::string>>& edits,
            const std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>>&
                tables = {}) {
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
        fs::copy(data / "test_round", root / name, fs::copy_options::recursive);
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
class TruthSeeker {
public:
    TruthSeeker(sim::World& world, const wp::WeaponLibrary& lib) : lib_(&lib) {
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

}  // namespace

// 1. Command sign and magnitude for a hand-set line-of-sight rate.
VIPER_TEST("guidance: command sign and magnitude for a hand-set line-of-sight rate") {
    const Fixture f(
        "pn_basic",
        {{"@guidance", "pronav"}, {"nav_gain", "4"}, {"unlock_time", "0"}, {"g_ramp_time", "0"}});
    GuideWorld w(*f.lib);
    const sim::SimId id =
        w.spawn(type_of(*f.lib, "pn_basic"), 2000.0, w.site.ned.east, 300.0, sim::SimId{99});
    // The spawn recorded the launch target on the seeker (deliverable 6).
    CHECK(w.world->ecs().has<wp::MunitionSeeker>(w.entity(id)));
    CHECK(w.seeker(id).intended == sim::SimId{99});
    // Owner decision A: the seeker starts in Search, not Off, so a round
    // whose seeker never acquires does not take the ballistic entry.
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    CHECK(w.seeker(id).state_since_tick == 0);

    // The track, hand-set: los east with an angular velocity of 0.1 rad/s
    // along north — which tips an east-pointing los toward DOWN (an angular
    // velocity vector rotates the los by the right-hand rule), closing
    // 250 m/s. The law is nav_gain * Vc * (los_rate x los):
    //   cross(north * 0.1, east) = 0.1 * cross(north, east),
    // and ENU is right-handed (east x north = up), so cross(north, east)
    // points down: the command is 4 * 250 * 0.1 = 100 m/s^2 toward the
    // rotation of the line of sight — the round turns to lead the target.
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
    sk.state = wp::seeker_state::kTrack;
    sk.los = w.site.ned.east;
    sk.los_rate = w.site.ned.north * 0.1;
    sk.range = 1000.0;
    sk.closing = 250.0;
    const sim::Vec3 expected = (4.0 * 250.0) * sim::cross(w.site.ned.north * 0.1, w.site.ned.east);

    w.world->step();  // tick 0: guidance writes, dynamics consumes
    const sim::Vec3 cmd = w.guidance_of(id).accel_command;
    CHECK(sim::norm(cmd - expected) < 1e-12);
    CHECK(std::abs(sim::norm(cmd) - 100.0) < 1e-12);
    CHECK(std::abs(sim::dot(cmd, w.site.ned.east)) < 1e-12);  // perpendicular to los
    CHECK(sim::dot(cmd, sim::cross(w.site.ned.north, w.site.ned.east)) > 0.0);  // the sign
    CHECK(w.guidance_of(id).phase == wp::guidance_phase::kTerminal);

    // The debug counters: test_round has no lift authority (n_max 0), so from
    // the first step on g_available is 0 and every commanded tick asks for
    // more. The first tick has no age yet, so it is not counted.
    w.world->step();
    w.world->step();
    CHECK(w.guidance_of(id).saturated_ticks == 2);
    CHECK(std::abs(w.guidance_of(id).max_commanded_g - 100.0 / fm::kG0) < 1e-12);
}

// 2. Zero command during unlock; the g LIMIT ramps, not the command (owner
// decision B): after the unlock the command stays full, and the achieved g
// is capped by the ramped limit and rises linearly to full at g_ramp_time.
VIPER_TEST("guidance: zero command during unlock, then the g limit ramps (not the command)") {
    // Lift authority as in test 3, but n_max 3 so the limit is the constant
    // n_max ceiling (3 g = 29.42 m/s^2), well under the 100 m/s^2 command:
    // the clamp binds through the whole ramp. Autopilot lag zero and a huge
    // rate limit so the achieved acceleration lands on the ramped limit
    // exactly; eject speed 0 so the flight starts level.
    const Fixture f(
        "pn_ramp",
        {{"@guidance", "pronav"},
         {"nav_gain", "4"},
         {"unlock_time", "0.5"},
         {"g_ramp_time", "0.5"},
         {"autopilot_tau", "0"},
         {"accel_rate_limit", "10000"},
         {"n_max", "3"},
         {"cl_alpha", "6"},
         {"alpha_max", "1"},
         {"eject_speed", "0"}},
        {{"cl_max", {{0.0, 2.0}, {3.0, 2.0}}}, {"induced_k", {{0.0, 0.0}, {3.0, 0.0}}}});
    GuideWorld w(*f.lib);
    const sim::SimId id =
        w.spawn(type_of(*f.lib, "pn_ramp"), 2000.0, w.site.ned.east, 300.0, sim::SimId{99});
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
    sk.state = wp::seeker_state::kTrack;
    sk.los = w.site.ned.east;
    sk.los_rate = w.site.ned.north * 0.1;
    sk.range = 1000.0;
    sk.closing = 250.0;
    const double full_cmd = 4.0 * 250.0 * 0.1;  // 100 m/s^2, unscaled
    const double full_g = 3.0 * fm::kG0;        // the n_max ceiling, m/s^2

    // A little over one second, one tick at a time. The age below is what
    // both steps of this tick see (guidance writes, dynamics consumes; the
    // dynamics step of the tick before advanced the age). The unlock ends at
    // 0.5 s and the ramp is full at 1.0 s.
    bool zero_during_unlock = true;
    bool command_full = true;
    bool linear = true;
    double last = -1.0;
    for (int t = 0; t <= 440; ++t) {
        const double age = w.body(id).s.age;
        w.world->step();
        // The settled phase semantics (W09 P2): inside the unlock_time the
        // round reports kUnlock even while the seeker tracks (the law has not
        // started), and kTerminal once unlocked and tracking. P1 reported
        // Terminal here; the review deferred the fix to P2.
        CHECK(w.guidance_of(id).phase ==
              (age < 0.5 ? wp::guidance_phase::kUnlock : wp::guidance_phase::kTerminal));
        const double cmd = sim::norm(w.guidance_of(id).accel_command);
        const double achieved = sim::norm(w.body(id).s.accel_achieved);
        if (age < 0.5) {
            if (cmd != 0.0) {
                zero_during_unlock = false;
            }
        } else {
            const double ramp = std::min((age - 0.5) / 0.5, 1.0);
            // The command is the full, unscaled law — never multiplied by
            // the ramp (that is what weakened gravity compensation under the
            // command-scaling reading).
            if (std::abs(cmd - full_cmd) > 1e-9) {
                command_full = false;
            }
            // The achieved g is capped by the ramped limit and rises
            // linearly to the full airframe limit at g_ramp_time.
            // (The monotonicity check carries a tolerance: the clamp's
            // rescale wobbles the magnitude by an ulp as the command
            // direction rotates with the flight-path angle.)
            if (std::abs(achieved - full_g * ramp) > 1e-9 || achieved < last - 1e-9) {
                linear = false;
            }
        }
        last = achieved;
    }
    CHECK(zero_during_unlock);
    CHECK(command_full);
    CHECK(linear);
    // The ramp reached full at 1 s: the achieved g is the 3 g ceiling and
    // the g_available read-back is the ramped limit, 3 g.
    CHECK(std::abs(sim::norm(w.body(id).s.accel_achieved) - full_g) < 1e-6);
    CHECK(std::abs(w.body(id).s.g_available - 3.0) < 1e-9);

    // The same ramp with gravity compensation on and a hand-set track with a
    // zero los rate: the command is the compensation alone (~1 g up). It is
    // FULL through the ramp — the ramp scales the limit, not the command —
    // while the achieved acceleration stays capped by the ramped limit.
    const Fixture g(
        "pn_ramp_gc",
        {{"@guidance", "pronav"},
         {"nav_gain", "4"},
         {"unlock_time", "0.5"},
         {"g_ramp_time", "0.5"},
         {"gravity_compensation", "1"},
         {"autopilot_tau", "0"},
         {"accel_rate_limit", "10000"},
         {"n_max", "3"},
         {"cl_alpha", "6"},
         {"alpha_max", "1"},
         {"eject_speed", "0"}},
        {{"cl_max", {{0.0, 2.0}, {3.0, 2.0}}}, {"induced_k", {{0.0, 0.0}, {3.0, 0.0}}}});
    GuideWorld c(*g.lib);
    const sim::SimId cid = c.spawn(type_of(*g.lib, "pn_ramp_gc"), 1000.0, c.site.ned.east, 200.0);
    wp::MunitionSeeker& skc = c.world->ecs().get<wp::MunitionSeeker>(c.entity(cid));
    skc.state = wp::seeker_state::kTrack;
    skc.los = c.site.ned.east;
    skc.los_rate = {};
    skc.range = 3000.0;
    skc.closing = 200.0;
    bool gc_full = true;
    bool gc_capped = true;
    for (int t = 0; t <= 440; ++t) {
        const double age = c.body(cid).s.age;
        c.world->step();
        if (age < 0.5 || age > 1.0) {
            continue;
        }
        const sim::Vec3 cmd = c.guidance_of(cid).accel_command;
        const double achieved = sim::norm(c.body(cid).s.accel_achieved);
        // Full compensation, not ramped: ~1 g up (the round only tilts a
        // little while authority-limited, so the tolerance is generous —
        // a ramped command would be at most half of this).
        if (std::abs(sim::norm(cmd) - fm::kG0) > 0.05 ||
            sim::dot(cmd, -c.site.ned.down) < fm::kG0 - 0.05) {
            gc_full = false;
        }
        // But the achieved acceleration is capped by the ramped limit: it
        // stays below 1 g until the ramp carries it past.
        const double cap = std::min(fm::kG0, 3.0 * fm::kG0 * std::min((age - 0.5) / 0.5, 1.0));
        if (achieved > cap + 1e-9) {
            gc_capped = false;
        }
    }
    CHECK(gc_full);
    CHECK(gc_capped);
}

// 3. Gravity compensation holds a level flight path with no target motion.
VIPER_TEST("guidance: gravity compensation holds a level flight path with no target motion") {
    // Lift authority for the round: cl_max 2 with cl_alpha 6 and alpha_max 1.0
    // gives CL_lim 2, and at 200 m/s over 1,000 m (qbar = 22,240 Pa) the
    // aerodynamic limit is 22.2 m/s^2, above the 1 g the compensation asks
    // for. Zero autopilot lag so the command lands exactly; eject speed 0 so
    // the round starts exactly level; induced drag zeroed so only cd0 acts,
    // along the velocity. The stationary target 3,000 m ahead gives a zero
    // los_rate (the relative velocity is along the los), so the command is
    // the compensation alone: g0 against the perpendicular gravity.
    const Fixture f(
        "pn_level",
        {{"@guidance", "pronav"},
         {"nav_gain", "3"},
         {"gravity_compensation", "1"},
         {"unlock_time", "0"},
         {"g_ramp_time", "0"},
         {"autopilot_tau", "0"},
         {"accel_rate_limit", "10000"},
         {"n_max", "5"},
         {"cl_alpha", "6"},
         {"alpha_max", "1"},
         {"eject_speed", "0"}},
        {{"cl_max", {{0.0, 2.0}, {3.0, 2.0}}}, {"induced_k", {{0.0, 0.0}, {3.0, 0.0}}}});
    GuideWorld w(*f.lib);
    const sim::Entity target = w.world->ecs().create<wd::Kinematics>();
    wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(target);
    tk.ecef = w.site.at(1000.0) + w.site.ned.east * 3000.0;
    tk.velocity = {};  // no target motion
    const sim::SimId id = w.spawn(type_of(*f.lib, "pn_level"), 1000.0, w.site.ned.east, 200.0,
                                  w.world->ecs().sim_id(target));
    TruthSeeker ts(*w.world, *f.lib);

    w.run(4.0);
    const wp::PointMass s = w.body(id).s;
    CHECK(w.seeker(id).state == wp::seeker_state::kTrack);
    CHECK(w.guidance_of(id).phase == wp::guidance_phase::kTerminal);
    // Level: no vertical velocity, no climb. The residual is the round
    // travelling over the curved earth (down turns ~1e-4 rad in 800 m).
    CHECK(std::abs(sim::dot(s.velocity, w.site.ned.down)) < 0.02);
    CHECK(std::abs(sim::dot(s.ecef - w.site.at(1000.0), w.site.ned.down)) < 0.05);
    // The speed fell only to drag, which acts along the velocity.
    CHECK(s.speed > 150.0);

    // The control: the same round with the guidance off (no MunitionGuidance
    // at all, so no command) falls the textbook 0.5 g t^2 = 78 m in 4 s, less
    // a little for drag.
    const Fixture g(
        "pn_plain",
        {{"@guidance", "none"},
         {"autopilot_tau", "0"},
         {"accel_rate_limit", "10000"},
         {"n_max", "5"},
         {"cl_alpha", "6"},
         {"alpha_max", "1"},
         {"eject_speed", "0"}},
        {{"cl_max", {{0.0, 2.0}, {3.0, 2.0}}}, {"induced_k", {{0.0, 0.0}, {3.0, 0.0}}}});
    GuideWorld c(*g.lib);
    const sim::SimId cid = c.spawn(type_of(*g.lib, "pn_plain"), 1000.0, c.site.ned.east, 200.0);
    c.run(4.0);
    const double drop = sim::dot(c.body(cid).s.ecef - c.site.at(1000.0), c.site.ned.down);
    CHECK(drop > 60.0 && drop < 90.0);

    // A second control (review minor): the same round with ProNav ON and
    // gravity_compensation OFF, flying at the same stationary target — the
    // law runs (Track, Terminal) but has nothing to turn on to hold the
    // path (the relative velocity starts along the los), so the round
    // falls like the guidance-off control: it is the compensation option
    // itself that holds the path, not the law's presence.
    const Fixture h(
        "pn_nogc",
        {{"@guidance", "pronav"},
         {"nav_gain", "3"},
         {"gravity_compensation", "0"},
         {"unlock_time", "0"},
         {"g_ramp_time", "0"},
         {"autopilot_tau", "0"},
         {"accel_rate_limit", "10000"},
         {"n_max", "5"},
         {"cl_alpha", "6"},
         {"alpha_max", "1"},
         {"eject_speed", "0"}},
        {{"cl_max", {{0.0, 2.0}, {3.0, 2.0}}}, {"induced_k", {{0.0, 0.0}, {3.0, 0.0}}}});
    GuideWorld h2(*h.lib);
    const sim::Entity target2 = h2.world->ecs().create<wd::Kinematics>();
    wd::Kinematics& tk2 = h2.world->ecs().get<wd::Kinematics>(target2);
    tk2.ecef = h2.site.at(1000.0) + h2.site.ned.east * 3000.0;
    tk2.velocity = {};  // no target motion
    const sim::SimId hid = h2.spawn(type_of(*h.lib, "pn_nogc"), 1000.0, h2.site.ned.east, 200.0,
                                    h2.world->ecs().sim_id(target2));
    TruthSeeker ts2(*h2.world, *h.lib);
    h2.run(4.0);
    CHECK(h2.seeker(hid).state == wp::seeker_state::kTrack);  // the law ran...
    CHECK(h2.guidance_of(hid).phase == wp::guidance_phase::kTerminal);
    const double drop2 = sim::dot(h2.body(hid).s.ecef - h2.site.at(1000.0), h2.site.ned.down);
    // It fell: the law's small reaction to the tilting los (keeping the
    // target centred) shaves part of the fall off the textbook 78 m, but
    // the path is nowhere near held — that is the compensation's job.
    CHECK(drop2 > 30.0 && drop2 < 90.0);
}

// 4. Ballistic entry, and the LostTarget self-destruct through end_flight.
VIPER_TEST("guidance: ballistic entry ends the flight LostTarget after self_destruct_after_loss") {
    const Fixture f("pn_loss", {{"@guidance", "pronav"},
                                {"nav_gain", "4"},
                                {"self_destruct_after_loss", "0.5"},
                                {"memory_time", "0.5"}});
    GuideWorld w(*f.lib);
    const std::uint16_t type = type_of(*f.lib, "pn_loss");
    std::vector<sim::PresentationEvent> all;

    // A: the seeker spawns in Search (owner decision A: a round whose
    // seeker never acquires flies on until W10 — no ballistic entry, no
    // self-destruct while nothing has given it an Off). Only the seeker
    // going Off — a real seeker that gave up — makes it ballistic; the loss
    // timer starts at the Off tick.
    const sim::SimId a = w.spawn(type, 3000.0, w.site.ned.east, 300.0, sim::SimId{55});
    CHECK(w.seeker(a).state == wp::seeker_state::kSearch);
    CHECK(w.guidance_of(a).phase == wp::guidance_phase::kUnlock);
    w.run(0.05);  // 20 ticks in Search: no ballistic entry, still alive
    CHECK(w.seeker(a).state == wp::seeker_state::kSearch);
    CHECK(w.guidance_of(a).phase == wp::guidance_phase::kUnlock);
    CHECK(w.body(a).phase != wp::phase::kDead);
    const sim::Tick off = w.world->tick();
    wp::MunitionSeeker& ska = w.world->ecs().get<wp::MunitionSeeker>(w.entity(a));
    ska.state = wp::seeker_state::kOff;
    ska.state_since_tick = static_cast<std::uint32_t>(off);  // the timer contract
    w.world->step();
    CHECK(w.guidance_of(a).phase == wp::guidance_phase::kBallistic);
    CHECK(sim::norm(w.guidance_of(a).accel_command) == 0.0);
    CHECK(w.run_to_death(a, 2.0));
    const wp::MunitionBody dead = w.body(a);
    CHECK(dead.phase == wp::phase::kDead);
    CHECK(dead.end_reason == wp::end_reason::kLostTarget);
    // 0.5 s after the loss (the Off tick): exactly off + 200 ticks.
    CHECK(dead.dead_tick == off + 200);
    // The W05 end_flight contract: the caller zeroes the kinematics
    // acceleration and emits Destroyed beside the call; the wreck has no
    // radar return.
    CHECK(w.get<wd::Kinematics>(a).acceleration == sim::Vec3{});
    CHECK(w.get<wd::Signature>(a).rcs[0] == 0.0);
    CHECK(w.get<wd::Signature>(a).heat == 0.0);
    while (w.world->tick() < dead.dead_tick + 2) {
        w.world->step();
    }
    w.events.drain(w.world->tick(), all);
    CHECK(all.size() == 2);  // Launch and Destroyed: no Burnout, no GroundImpact
    CHECK(all[0].kind == sim::EventKind::Launch && all[0].tick == 1);
    CHECK(all[1].kind == sim::EventKind::Destroyed);
    CHECK(all[1].tick == dead.dead_tick + 1);
    CHECK(all[1].entity == a.value);
    CHECK(all[1].ecef == dead.s.ecef && all[1].velocity == dead.s.velocity);

    // B: the seeker holds lock, then Memory; the memory runs out 0.5 s
    // later, and LostTarget follows another self_destruct_after_loss.
    const sim::SimId b = w.spawn(type, 3000.0, w.site.ned.east, 300.0, sim::SimId{56});
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(b));
    sk.state = wp::seeker_state::kTrack;
    sk.los = w.site.ned.east;
    sk.los_rate = w.site.ned.north * 0.1;
    sk.range = 1000.0;
    sk.closing = 250.0;
    w.run(0.1);
    CHECK(w.guidance_of(b).phase == wp::guidance_phase::kTerminal);
    CHECK(sim::norm(w.guidance_of(b).accel_command) > 0.0);  // commanding
    const sim::Tick lost = w.world->tick();
    sk.state = wp::seeker_state::kMemory;
    sk.state_since_tick = static_cast<std::uint32_t>(lost);
    w.run(0.6);  // past the 0.5 s memory: ballistic from lost + 200 ticks
    CHECK(w.guidance_of(b).phase == wp::guidance_phase::kBallistic);
    CHECK(sim::norm(w.guidance_of(b).accel_command) == 0.0);
    CHECK(w.body(b).phase != wp::phase::kDead);  // the timer starts at the memory expiry
    CHECK(w.run_to_death(b, 0.5));
    CHECK(w.body(b).end_reason == wp::end_reason::kLostTarget);
    // Exactly lost + 400: the 0.5 s memory (200 ticks, floored) plus the
    // 0.5 s self-destruct limit (200 more) — both timers on the same
    // floored-tick convention (guidance.cpp ticks_for).
    CHECK(w.body(b).dead_tick == lost + 400);
}

// 5. The truth seeker (test only) fills the track from true geometry, and
// guidance runs on it.
VIPER_TEST("guidance: the truth seeker fills the track from true geometry (test only)") {
    const Fixture f(
        "pn_track",
        {{"@guidance", "pronav"}, {"nav_gain", "4"}, {"unlock_time", "0"}, {"g_ramp_time", "0"}});
    GuideWorld w(*f.lib);
    // A target 3,000 m east and 500 m up, moving north at 150 m/s.
    const sim::Entity target = w.world->ecs().create<wd::Kinematics>();
    wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(target);
    tk.ecef = w.site.at(1500.0) + w.site.ned.east * 3000.0;
    tk.velocity = w.site.ned.north * 150.0;
    const sim::SimId id = w.spawn(type_of(*f.lib, "pn_track"), 1000.0, w.site.ned.east, 200.0,
                                  w.world->ecs().sim_id(target));
    TruthSeeker ts(*w.world, *f.lib);

    // Tick 0: the Systems group runs before Physics, so the guidance step
    // already sees the track. The munition has not been stepped yet: the
    // geometry is the spawn state (200 m/s east plus the 5 m/s eject down).
    w.world->step();
    const wp::MunitionSeeker& sk = w.seeker(id);
    CHECK(sk.state == wp::seeker_state::kTrack);
    CHECK(sk.target == w.world->ecs().sim_id(target));
    CHECK(sk.signal == 1.0);
    CHECK(sk.axis == sk.los);
    const sim::Vec3 r = tk.ecef - w.site.at(1000.0);
    const double range = sim::norm(r);
    CHECK(std::abs(sk.range - range) < 1e-12);
    CHECK(sim::norm(sk.los - r * (1.0 / range)) < 1e-12);
    const sim::Vec3 v_mun = w.site.ned.east * 200.0 + w.site.ned.down * 5.0;
    const sim::Vec3 v_rel = tk.velocity - v_mun;
    CHECK(sim::norm(sk.los_rate - sim::cross(sk.los, v_rel) * (1.0 / range)) < 1e-12);
    CHECK(std::abs(sk.closing + sim::dot(v_rel, sk.los)) < 1e-12);
    // The law ran on the track: Terminal, non-zero, perpendicular to the los
    // (no gravity compensation in this fixture).
    const wp::MunitionGuidance& g = w.guidance_of(id);
    CHECK(g.phase == wp::guidance_phase::kTerminal);
    CHECK(sim::norm(g.accel_command) > 0.0);
    CHECK(std::abs(sim::dot(g.accel_command, sk.los)) < 1e-12);
    // An independent direction check (review warning 6a): the target is
    // crossing north, so the law must steer the round north to lead it.
    // Pinned against the geometry, not the implementation's own cross
    // product: (los_rate x los) reduces to the relative velocity
    // perpendicular to the los, whose north part is the crossing speed.
    CHECK(sim::dot(g.accel_command, w.site.ned.north) > 0.0);

    // The second update (tick 4, the next Systems tick) reads the state the
    // four dynamics steps of ticks 0..3 left: captured before the step.
    w.run(0.0075);  // ticks 1..3
    const wp::PointMass mid = w.body(id).s;
    w.world->step();  // tick 4: the seeker updates, then guidance, then dynamics
    const sim::Vec3 r2 = tk.ecef - mid.ecef;
    const double range2 = sim::norm(r2);
    const wp::MunitionSeeker& sk2 = w.seeker(id);
    CHECK(std::abs(sk2.range - range2) < 1e-12);
    CHECK(sim::norm(sk2.los - r2 * (1.0 / range2)) < 1e-12);
    const sim::Vec3 v_rel2 = tk.velocity - mid.velocity;
    CHECK(sim::norm(sk2.los_rate - sim::cross(sk2.los, v_rel2) * (1.0 / range2)) < 1e-12);
}

// 6. The seeker component follows the definition (it guides, or it carries a
// seeker kind), not the launch; the launch target is recorded only when there
// is one.
VIPER_TEST("guidance: the seeker component follows the definition, not the launch") {
    const Fixture f("pn_track2", {{"@guidance", "pronav"}});
    // A seeker-only definition: a seeker kind, no law. This is the W13 case
    // (a RadarActive weapon launched with no designation still gets a seeker
    // a real seeker system can write to).
    const Fixture s("seeker_only", {{"@seeker", "infrared"}});
    GuideWorld w(*f.lib);
    const std::uint16_t guided = type_of(*f.lib, "pn_track2");
    const sim::SimId with = w.spawn(guided, 2000.0, w.site.ned.east, 300.0, sim::SimId{7});
    CHECK(w.world->ecs().has<wp::MunitionSeeker>(w.entity(with)));
    CHECK(w.seeker(with).intended == sim::SimId{7});
    CHECK(w.seeker(with).target.value == 0);  // tracking nothing yet
    CHECK(w.seeker(with).state == wp::seeker_state::kSearch);
    // The same guided definition launched at nothing still gets the seeker
    // (owner decision A: it starts in Search; the plan's "Off with no aim
    // point" then covers it once a seeker writer gives it an Off). `intended`
    // stays 0 — recorded only when there is a target.
    const sim::SimId without = w.spawn(guided, 2000.0, w.site.ned.east, 300.0);
    CHECK(w.world->ecs().has<wp::MunitionSeeker>(w.entity(without)));
    CHECK(w.seeker(without).intended == sim::SimId{});
    CHECK(w.seeker(without).state == wp::seeker_state::kSearch);
    // A definition with a seeker kind but no guidance: the seeker, no law.
    GuideWorld sw(*s.lib);
    const std::uint16_t seeker_only = type_of(*s.lib, "seeker_only");
    const sim::SimId so = sw.spawn(seeker_only, 2000.0, sw.site.ned.east, 300.0, sim::SimId{7});
    CHECK(sw.world->ecs().has<wp::MunitionSeeker>(sw.entity(so)));
    CHECK(!sw.world->ecs().has<wp::MunitionGuidance>(sw.entity(so)));
    CHECK(sw.seeker(so).intended == sim::SimId{7});
    // A bare definition (no guidance, no seeker kind) gets neither, with or
    // without a launch target.
    GuideWorld n(library());
    const std::uint16_t round = type_of(library(), "test_round");
    const sim::SimId plain = n.spawn(round, 2000.0, n.site.ned.east, 300.0, sim::SimId{7});
    CHECK(!n.world->ecs().has<wp::MunitionGuidance>(n.entity(plain)));
    CHECK(!n.world->ecs().has<wp::MunitionSeeker>(n.entity(plain)));
    const sim::SimId bare = n.spawn(round, 2000.0, n.site.ned.east, 300.0);
    CHECK(!n.world->ecs().has<wp::MunitionSeeker>(n.entity(bare)));
    // A munition without guidance is left alone by the guidance step.
    n.run(0.1);
    CHECK(n.body(plain).phase == wp::phase::kCoast);
    // The spawn-tick timer write at a non-zero tick (review minor): the
    // seeker's state_since_tick is the spawn tick, not the default zero.
    w.run(0.05);
    const sim::Tick later = w.world->tick();
    CHECK(later > 0);
    const sim::SimId again = w.spawn(guided, 2000.0, w.site.ned.east, 300.0, sim::SimId{8});
    CHECK(w.seeker(again).state == wp::seeker_state::kSearch);
    CHECK(w.seeker(again).state_since_tick == static_cast<std::uint32_t>(later));
}

// 7. Owner decision A, at Session level: a guided round fired at a target
// nothing acquires does not end LostTarget (pre-W10 nothing writes the
// seeker, so it stays in Search and never goes ballistic — the fired kestrel
// flies on as it did before W09); a round whose seeker is forced Off does
// self-destruct.
VIPER_TEST("guidance: session — never-acquiring seekers fly on; forced Off self-destructs") {
    sim::World world(0x9137);
    session::Session session(world, data_dir(), nullptr);
    // Kestrel sorts first in the library, so its type is 0: check has_value,
    // not the number.
    const auto kestrel = session.library.find("kestrel");
    CHECK(kestrel.has_value());
    const std::uint16_t kestrel_type = kestrel.value_or(0);
    Site site;
    wp::LaunchState ls;
    ls.ecef = site.at(3000.0);
    ls.attitude = site.attitude(site.ned.east);
    ls.velocity = site.ned.east * 300.0;
    ls.launcher = sim::SimId{77};
    ls.side = 1;
    ls.target = sim::SimId{4242};  // a target nothing acquires: no entity, and
                                   // no seeker system exists before W10
    const sim::Entity e = wp::spawn_munition(world, session.library, kestrel_type, ls, nullptr);
    const sim::SimId id = world.ecs().sim_id(e);
    CHECK(world.ecs().has<wp::MunitionSeeker>(e));
    CHECK(world.ecs().get<wp::MunitionSeeker>(e).state == wp::seeker_state::kSearch);
    CHECK(world.ecs().get<wp::MunitionSeeker>(e).intended == sim::SimId{4242});

    // 10 s, past the 5 s burnout: nothing writes the seeker, so it stays in
    // Search — no ballistic entry, no LostTarget. The round flies on to the
    // ground or the timeout, as before W09; nothing vanishes at burnout.
    world.run_until(world.tick() + static_cast<sim::Tick>(10.0 * sim::kBaseRateHz));
    CHECK(world.ecs().get<wp::MunitionBody>(e).phase != wp::phase::kDead);
    CHECK(world.ecs().get<wp::MunitionSeeker>(e).state == wp::seeker_state::kSearch);
    CHECK(world.ecs().get<wp::MunitionGuidance>(e).phase != wp::guidance_phase::kBallistic);
    CHECK(id.value != 0);

    // Contrast: a real seeker that gives up goes Off (the timer contract:
    // state_since_tick on the change). Ballistic from the Off tick, then
    // LostTarget after self_destruct_after_loss (the kestrel's 5 s).
    const sim::Tick off = world.tick();
    wp::MunitionSeeker& sk = world.ecs().get<wp::MunitionSeeker>(e);
    sk.state = wp::seeker_state::kOff;
    sk.state_since_tick = static_cast<std::uint32_t>(off);
    world.run_until(world.tick() + static_cast<sim::Tick>(5.0 * sim::kBaseRateHz) + 10);
    const wp::MunitionBody& dead = world.ecs().get<wp::MunitionBody>(e);
    CHECK(dead.phase == wp::phase::kDead);
    CHECK(dead.end_reason == wp::end_reason::kLostTarget);
    CHECK(dead.dead_tick == off + static_cast<sim::Tick>(5.0 * sim::kBaseRateHz));
}

// 8. Review warning 4: a zero self-destruct limit means "self-destruct as
// soon as it goes ballistic", not "at launch" (data/weapons/README.md).
// With the Search-spawn grace the round survives launch; the seeker going
// Off makes it ballistic and dead in the same tick.
VIPER_TEST("guidance: a zero self-destruct limit kills the round the tick it goes ballistic") {
    // test_round's own self_destruct_after_loss is 0; give it a law.
    const Fixture f("pn_zero", {{"@guidance", "pronav"}});
    GuideWorld w(*f.lib);
    const sim::SimId id =
        w.spawn(type_of(*f.lib, "pn_zero"), 2000.0, w.site.ned.east, 300.0, sim::SimId{55});
    // The seeker spawns in Search: the round survives launch (the old
    // deviation-2 reading killed a zero-limit round in its spawn tick).
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    w.run(0.1);
    CHECK(w.body(id).phase != wp::phase::kDead);
    CHECK(w.guidance_of(id).phase != wp::guidance_phase::kBallistic);
    // The seeker goes Off (a real seeker that gave up): ballistic and dead
    // in the same tick — the zero limit is "at once" from the loss tick.
    const sim::Tick off = w.world->tick();
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
    sk.state = wp::seeker_state::kOff;
    sk.state_since_tick = static_cast<std::uint32_t>(off);
    w.world->step();
    CHECK(w.guidance_of(id).phase == wp::guidance_phase::kBallistic);
    CHECK(w.body(id).phase == wp::phase::kDead);
    CHECK(w.body(id).end_reason == wp::end_reason::kLostTarget);
    CHECK(w.body(id).dead_tick == off);
}

// 8b. Review warning 1: ticks_for saturates a too-large duration to
// UINT64_MAX, and the old `since + memory_ticks` / `loss_tick + limit_ticks`
// comparisons wrapped that saturated value, turning "never" into "at once": a
// memory_time or self_destruct_after_loss of ~4.5e16 s or more (anything that
// saturates) made the round go ballistic / die LostTarget on the first tick of
// the loss whenever state_since_tick >= 1. The timers now compare elapsed
// ticks, so a saturated limit means "never". The cap itself was untested; this
// pins it at a non-zero state_since_tick (the wrap needs since >= 1).
VIPER_TEST("guidance: a saturated loss-timer limit means never, not at once") {
    // A: a huge memory_time. The seeker holds Memory well past any real
    // memory; at a non-zero state_since_tick the old wrap fired ballistic (and
    // then, with the zero default limit, dead) on the first tick.
    const Fixture mem("pn_huge_mem",
                      {{"@guidance", "pronav"}, {"memory_time", "100000000000000000"}});
    GuideWorld w(*mem.lib);
    const sim::SimId a =
        w.spawn(type_of(*mem.lib, "pn_huge_mem"), 2000.0, w.site.ned.east, 300.0, sim::SimId{61});
    w.run(0.05);  // a non-zero tick: state_since_tick is well away from zero
    const sim::Tick since = w.world->tick();
    CHECK(since > 0);
    wp::MunitionSeeker& skm = w.world->ecs().get<wp::MunitionSeeker>(w.entity(a));
    skm.state = wp::seeker_state::kMemory;
    skm.state_since_tick = static_cast<std::uint32_t>(since);
    w.run(0.5);  // 200 ticks: far past the old (wrapped) expiry
    CHECK(w.seeker(a).state == wp::seeker_state::kMemory);
    CHECK(w.guidance_of(a).phase != wp::guidance_phase::kBallistic);  // never ballistic
    CHECK(w.body(a).phase != wp::phase::kDead);                       // and never dead

    // B: a huge self_destruct_after_loss. The seeker goes Off with no aim
    // point, so the round does go ballistic (that entry is correct), but the
    // saturated limit must not end the flight at once.
    const Fixture sd("pn_huge_sd",
                     {{"@guidance", "pronav"}, {"self_destruct_after_loss", "100000000000000000"}});
    GuideWorld c(*sd.lib);
    const sim::SimId b =
        c.spawn(type_of(*sd.lib, "pn_huge_sd"), 2000.0, c.site.ned.east, 300.0, sim::SimId{62});
    c.run(0.05);
    const sim::Tick off = c.world->tick();
    CHECK(off > 0);
    wp::MunitionSeeker& skb = c.world->ecs().get<wp::MunitionSeeker>(c.entity(b));
    skb.state = wp::seeker_state::kOff;
    skb.state_since_tick = static_cast<std::uint32_t>(off);
    c.world->step();
    CHECK(c.guidance_of(b).phase == wp::guidance_phase::kBallistic);  // the entry itself is correct
    CHECK(c.body(b).phase != wp::phase::kDead);  // ... but the saturated limit does not kill it
    c.run(1.0);
    CHECK(c.body(b).phase != wp::phase::kDead);
    CHECK(c.body(b).end_reason != wp::end_reason::kLostTarget);
}

// 9. The target-acceleration term (data flag, review warning 6b):
// nav_gain/2 times the seeker's estimate, perpendicular to the los — the
// along-los component dropped.
VIPER_TEST("guidance: the target-acceleration term steers by half the gain, perpendicular") {
    const Fixture f("pn_taccel", {{"@guidance", "pronav"},
                                  {"nav_gain", "4"},
                                  {"target_accel_term", "1"},
                                  {"unlock_time", "0"},
                                  {"g_ramp_time", "0"}});
    GuideWorld w(*f.lib);
    const sim::SimId id =
        w.spawn(type_of(*f.lib, "pn_taccel"), 2000.0, w.site.ned.east, 300.0, sim::SimId{99});
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
    sk.state = wp::seeker_state::kTrack;
    sk.los = w.site.ned.east;
    sk.los_rate = {};  // no pronav term: the target term alone
    sk.range = 1000.0;
    sk.closing = 250.0;
    sk.target_accel = w.site.ned.north * 10.0 + w.site.ned.east * 5.0;
    w.world->step();
    const sim::Vec3 cmd = w.guidance_of(id).accel_command;
    // nav_gain/2 * (target_accel - los * dot(target_accel, los)) = 2 * 10 north.
    const sim::Vec3 expected = (0.5 * 4.0) * 10.0 * w.site.ned.north;
    CHECK(sim::norm(cmd - expected) < 1e-12);
    CHECK(std::abs(sim::norm(cmd) - 20.0) < 1e-12);
    CHECK(std::abs(sim::dot(cmd, w.site.ned.east)) < 1e-12);  // the along-los part dropped
}

// 10. The Vc fallback (review warning 6c): closing < 0 (passive unknown, or
// a target pulling away — the plan folds both into the same sign) uses the
// munition's own speed.
VIPER_TEST("guidance: a negative closing falls back to the munition's own speed") {
    const Fixture f(
        "pn_vc",
        {{"@guidance", "pronav"}, {"nav_gain", "4"}, {"unlock_time", "0"}, {"g_ramp_time", "0"}});
    GuideWorld w(*f.lib);
    const sim::SimId id =
        w.spawn(type_of(*f.lib, "pn_vc"), 2000.0, w.site.ned.east, 300.0, sim::SimId{99});
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
    sk.state = wp::seeker_state::kTrack;
    sk.los = w.site.ned.east;
    sk.los_rate = w.site.ned.north * 0.1;
    sk.range = 1000.0;
    sk.closing = -50.0;  // passive unknown / pulling away
    // The velocity the guidance step of this tick sees, before the dynamics
    // step of the tick changes it.
    const double vc = sim::norm(w.body(id).s.velocity);
    w.world->step();
    const sim::Vec3 expected = (4.0 * vc) * sim::cross(w.site.ned.north * 0.1, w.site.ned.east);
    const sim::Vec3 cmd = w.guidance_of(id).accel_command;
    CHECK(sim::norm(cmd - expected) < 1e-12);
    // The own speed (about 300 m/s), not the closing (50): the magnitude
    // tells the two apart.
    CHECK(std::abs(sim::norm(cmd) - 4.0 * vc * 0.1) < 1e-12);
}

// 11. Held memory (review warning 6d, strengthened in P2): inside
// memory_time the law keeps running on the held los and los_rate — the
// command does not stop at the loss. The closing is set < 0 (a passive or
// pulling-away seeker) so the command is proportional to the munition's own
// speed, which drag is steadily taking away: the command then changes tick
// to tick, and an implementation that merely stopped writing accel_command
// in Memory (holding the last one) would report the launch-speed command
// instead of the current one. That is what makes this test bite.
VIPER_TEST("guidance: the law keeps running on held values inside memory_time") {
    const Fixture f("pn_mem", {{"@guidance", "pronav"},
                               {"nav_gain", "4"},
                               {"unlock_time", "0"},
                               {"g_ramp_time", "0"},
                               {"memory_time", "1"}});
    GuideWorld w(*f.lib);
    const sim::SimId id =
        w.spawn(type_of(*f.lib, "pn_mem"), 2000.0, w.site.ned.east, 300.0, sim::SimId{99});
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
    sk.state = wp::seeker_state::kTrack;
    sk.los = w.site.ned.east;
    sk.los_rate = w.site.ned.north * 0.1;
    sk.range = 1000.0;
    sk.closing = -50.0;  // unknown / pulling away: the law uses the own speed
    w.world->step();
    // The Track-phase command, at the launch speed (no gravity compensation,
    // no target-accel term in this fixture): nav_gain * |v| * (los_rate x los).
    const double track_cmd_norm = sim::norm(w.guidance_of(id).accel_command);
    CHECK(track_cmd_norm > 0.0);
    // The seeker loses lock inside its memory: the state goes Memory.
    const sim::Tick lost = w.world->tick();
    sk.state = wp::seeker_state::kMemory;
    sk.state_since_tick = static_cast<std::uint32_t>(lost);
    // Fly through most of the 1 s memory; drag has been taking the speed off.
    w.run(0.4);
    CHECK(w.seeker(id).state == wp::seeker_state::kMemory);
    // The own speed the next guidance step reads (closing < 0, so the command
    // is proportional to it): capture it, then take exactly that step.
    const sim::Vec3 v_now = w.body(id).s.velocity;
    w.world->step();
    const sim::Vec3 cmd = w.guidance_of(id).accel_command;
    // The law re-evaluated inside Memory on the CURRENT own speed and the
    // held track rotation — not the Track-phase command held from the loss.
    const sim::Vec3 expected =
        (4.0 * sim::norm(v_now)) * sim::cross(w.site.ned.north * 0.1, w.site.ned.east);
    CHECK(sim::norm(cmd - expected) < 1e-9);
    // The speed has fallen, so the command is smaller than the Track-phase
    // one: the re-evaluation is visible, a held command would not shrink.
    CHECK(sim::norm(cmd) < track_cmd_norm);
    CHECK(w.guidance_of(id).phase == wp::guidance_phase::kTerminal);
    CHECK(w.body(id).phase != wp::phase::kDead);
}

// 12. Review warning 6e: the Session runs weapons.guidance before
// weapons.dynamics. World::step runs each rate group's systems in
// registration order, and the Session's member order is the registration
// order, so a reordered member would cost a tick of lag silently (the
// dynamics system would read the previous tick's command).
VIPER_TEST("guidance: session — weapons.guidance runs before weapons.dynamics") {
    sim::World world(11);
    session::Session session(world, data_dir(), nullptr);
    const auto& systems = world.systems(sim::RateGroup::Physics);
    std::size_t guidance_at = systems.size();
    std::size_t dynamics_at = systems.size();
    for (std::size_t i = 0; i < systems.size(); ++i) {
        if (systems[i].name == "weapons.guidance") {
            guidance_at = i;
        } else if (systems[i].name == "weapons.dynamics") {
            dynamics_at = i;
        }
    }
    CHECK(guidance_at != systems.size());
    CHECK(dynamics_at != systems.size());
    CHECK(guidance_at < dynamics_at);
}

// 13. Review warning 6f: a snapshot round-trip with non-default seeker and
// guidance values. The field lists are complete today (checked by hand);
// every field below is compared after the load, so a member missing from
// fields() — or restored wrongly — reverts to its default and fails here.
// This guards the next member added to either struct.
VIPER_TEST("guidance: seeker and guidance round-trip a snapshot with non-default values") {
    const wp::WeaponLibrary& lib = library();
    const std::uint16_t type = type_of(lib, "kestrel");  // guided: both components
    Site site;
    auto make_world = [&lib](std::uint64_t seed) {
        auto w = std::make_unique<sim::World>(seed);
        sim::register_engine_components(w->ecs());
        wd::register_components(w->ecs());
        wp::register_components(w->ecs());
        wp::ensure_weapons_data(w->ecs(), lib);
        return w;
    };
    std::unique_ptr<sim::World> a = make_world(3);
    wp::LaunchState ls;
    ls.ecef = site.at(3000.0);
    ls.attitude = site.attitude(site.ned.east);
    ls.velocity = site.ned.east * 300.0;
    ls.launcher = sim::SimId{77};
    ls.side = 1;
    ls.target = sim::SimId{42};
    const sim::Entity e = wp::spawn_munition(*a, lib, type, ls, nullptr);
    const sim::SimId id = a->ecs().sim_id(e);
    wp::MunitionSeeker& sk = a->ecs().get<wp::MunitionSeeker>(e);
    sk.state = wp::seeker_state::kMemory;
    sk.loss_cause = 2;  // a cause W10 will define; any value must round-trip
    sk.target = sim::SimId{42};
    sk.intended = sim::SimId{43};
    sk.los = {0.6, 0.8, 0.0};  // not unit: a round-trip, not a normalisation
    sk.los_rate = {0.01, -0.02, 0.03};
    sk.range = 1234.5;
    sk.closing = -7.25;  // negative: the passive/unknown sign must survive
    sk.target_accel = {1.5, -2.5, 0.5};
    sk.signal = 0.75;
    sk.threshold = 0.25;
    sk.state_since_tick = 123;
    sk.axis = {0.0, 1.0, 0.0};
    wp::MunitionGuidance& g = a->ecs().get<wp::MunitionGuidance>(e);
    g.phase = wp::guidance_phase::kMidcourse;
    g.accel_command = {1.0, 2.0, 3.0};
    g.aim_point = {4.0, 5.0, 6.0};
    g.aim_velocity = {7.0, 8.0, 9.0};
    g.last_support_tick = 99;
    g.drift = 12.5;
    g.drift_direction = {0.6, -0.8, 0.0};
    g.saturated_ticks = 7;
    g.max_commanded_g = 8.25;

    const std::vector<std::uint8_t> bytes = sim::save_snapshot(*a);
    std::unique_ptr<sim::World> b = make_world(3);
    const sim::LoadResult r = wp::load_snapshot_checked(*b, bytes, lib);
    CHECK(r.ok);
    CHECK(b->state_hash() == a->state_hash());
    const sim::Entity e2 = b->ecs().find(id);
    CHECK(!e2.is_null());
    const wp::MunitionSeeker& sk2 = b->ecs().get<wp::MunitionSeeker>(e2);
    CHECK(sk2.state == sk.state);
    CHECK(sk2.loss_cause == sk.loss_cause);
    CHECK(sk2.target == sk.target);
    CHECK(sk2.intended == sk.intended);
    CHECK(sk2.los == sk.los);
    CHECK(sk2.los_rate == sk.los_rate);
    CHECK(sk2.range == sk.range);
    CHECK(sk2.closing == sk.closing);
    CHECK(sk2.target_accel == sk.target_accel);
    CHECK(sk2.signal == sk.signal);
    CHECK(sk2.threshold == sk.threshold);
    CHECK(sk2.state_since_tick == sk.state_since_tick);
    CHECK(sk2.axis == sk.axis);
    const wp::MunitionGuidance& g2 = b->ecs().get<wp::MunitionGuidance>(e2);
    CHECK(g2.phase == g.phase);
    CHECK(g2.accel_command == g.accel_command);
    CHECK(g2.aim_point == g.aim_point);
    CHECK(g2.aim_velocity == g.aim_velocity);
    CHECK(g2.last_support_tick == g.last_support_tick);
    CHECK(g2.drift == g.drift);
    CHECK(g2.drift_direction == g.drift_direction);
    CHECK(g2.saturated_ticks == g.saturated_ticks);
    CHECK(g2.max_commanded_g == g.max_commanded_g);
}

// W09 P2: the predicted intercept of a straight target converges to the
// analytic point in three iterations (the plan's acceptance).
VIPER_TEST("guidance: predicted intercept converges to the analytic point") {
    const sim::Vec3 mun_pos{0.0, 0.0, 0.0};
    const double mun_speed = 300.0;
    const sim::Vec3 tgt_pos{10000.0, 0.0, 0.0};
    const sim::Vec3 tgt_vel{0.0, 50.0, 0.0};  // straight, slower than the munition

    // Analytic intercept: the smallest t > 0 with |r0 + v_t t| = v_m t, from
    // the quadratic (|v_t|^2 - v_m^2) t^2 + 2 (r0 . v_t) t + |r0|^2 = 0.
    const sim::Vec3 r0 = tgt_pos - mun_pos;
    const double qa = sim::dot(tgt_vel, tgt_vel) - mun_speed * mun_speed;  // < 0
    const double qb = 2.0 * sim::dot(r0, tgt_vel);
    const double qc = sim::dot(r0, r0);
    const double sq = std::sqrt(qb * qb - 4.0 * qa * qc);
    const double t1 = (-qb + sq) / (2.0 * qa);
    const double t2 = (-qb - sq) / (2.0 * qa);
    const double t_go = t1 > 0.0 ? t1 : t2;  // the one positive root
    const sim::Vec3 analytic = tgt_pos + tgt_vel * t_go;

    const sim::Vec3 predicted = wp::predict_intercept(mun_pos, mun_speed, tgt_pos, tgt_vel, 3);
    // Within 1 % of the range to the analytic intercept (the plan's bar).
    CHECK(sim::norm(predicted - analytic) < 0.01 * sim::norm(analytic - mun_pos));
    // The default iteration count is the plan's three.
    CHECK(wp::predict_intercept(mun_pos, mun_speed, tgt_pos, tgt_vel) == predicted);
}

// W09 P2 (review warning 3): the geometry above is too easy — it already meets
// the 1 % bar with ONE iteration (0.23 % at n = 1), so it cannot pin the
// iteration count. This one does: an 800 m/s munition against a 250 m/s target
// receding along the line of sight. There the n-th iterate misses the analytic
// intercept by (v_t / v_m)^(n+1) of the range to it — 9.77 % at n = 1, 3.05 %
// at n = 2, 0.95 % at n = 3 — so three iterations are needed (two miss the
// bar) AND sufficient (three meet it). The bar is not met in general
// (guidance.hpp notes it: a 600 m/s munition against a 300 m/s receding target
// is still 6.25 % off at n = 3); this test pins the count on a geometry where
// three is both necessary and enough, and nothing more.
VIPER_TEST("guidance: the intercept iteration needs three on a receding target") {
    const sim::Vec3 mun_pos{0.0, 0.0, 0.0};
    const double mun_speed = 800.0;
    const sim::Vec3 tgt_pos{10000.0, 0.0, 0.0};
    const sim::Vec3 tgt_vel{250.0, 0.0, 0.0};  // receding, along the los

    // Analytic intercept: 800 t = 10000 + 250 t gives t = 10000 / 550 s.
    const double t_go = 10000.0 / (mun_speed - 250.0);
    const sim::Vec3 analytic{10000.0 + 250.0 * t_go, 0.0, 0.0};
    const double bar = 0.01 * sim::norm(analytic - mun_pos);

    const double e1 =
        sim::norm(wp::predict_intercept(mun_pos, mun_speed, tgt_pos, tgt_vel, 1) - analytic);
    const double e2 =
        sim::norm(wp::predict_intercept(mun_pos, mun_speed, tgt_pos, tgt_vel, 2) - analytic);
    const double e3 =
        sim::norm(wp::predict_intercept(mun_pos, mun_speed, tgt_pos, tgt_vel, 3) - analytic);
    CHECK(e3 < bar);  // three iterations meet the 1 % bar (0.95 % here) ...
    CHECK(e2 > bar);  // ... two do not (3.05 %): three are NEEDED ...
    CHECK(e1 > e2);   // ... and each iterate improves (9.77 % -> 3.05 % -> 0.95 %
                      // of the range), so the count is pinned, not accidental.
}

// W09 P2 (owner ruling, Option A): the midcourse law computes the intercept in
// the law — predict_intercept on the datalinked target position/velocity and
// the munition's OWN state — and steers at it, NOT at the target's current
// position. Verified behaviourally, since that is what distinguishes the two:
// on a collision course with the INTERCEPT the command is zero, while a law
// that steered at the target's current position would command a large turn
// there. The geometry is the vertical plane; the loft is not involved.
VIPER_TEST("guidance: midcourse steers at the in-law intercept, not the target position") {
    const sim::Vec3 down{0.0, 0.0, -1.0};  // local down; up is +z
    const sim::Vec3 pos{0.0, 0.0, 0.0};
    const sim::Vec3 vel{300.0, 0.0, 0.0};  // the munition flies along +x
    wp::Guidance g;
    g.kind = wp::GuidanceKind::MidcourseThenProNav;
    g.nav_gain = 3.0;

    // A: a crossing target. The intercept leads it to +y; the los to the
    // intercept is off the velocity, so the law must command a turn toward +y
    // (the lead point). A law steering at the target's CURRENT position
    // (10000,0,0, straight along the velocity) would command ~0 — velocity
    // parallel to that los — so a non-zero +y turn proves it aims at the
    // intercept, not the target.
    const sim::Vec3 tgt_pos{10000.0, 0.0, 0.0};
    const sim::Vec3 tgt_vel{0.0, 200.0, 0.0};
    const sim::Vec3 cmd_cross = wp::midcourse_accel(g, tgt_pos, tgt_vel, pos, vel, down);
    CHECK(sim::norm(cmd_cross) > 1.0);                  // commanding a turn ...
    CHECK(sim::dot(cmd_cross, {0.0, 1.0, 0.0}) > 0.0);  // ... toward the lead / intercept (+y)
    const sim::Vec3 intercept = wp::predict_intercept(pos, 300.0, tgt_pos, tgt_vel);
    CHECK(intercept.y > 0.0);  // sanity: the intercept does lead the target to +y

    // B: a collision course with the intercept. The target sits off the +x
    // axis but flies so the intercept lands ON it; the munition's velocity (+x)
    // then points straight at the intercept, so the correct law commands ~0.
    // A law steering at the target's current position (off-axis) would command
    // ~10 m/s^2 there — the two answers are ~6 orders of magnitude apart.
    const sim::Vec3 tgt_pos2{10000.0, 5000.0, 0.0};
    const sim::Vec3 tgt_vel2{0.0, -150.0, 0.0};
    const sim::Vec3 cmd_cc = wp::midcourse_accel(g, tgt_pos2, tgt_vel2, pos, vel, down);
    CHECK(sim::norm(cmd_cc) < 1e-3);  // collision course with the intercept: no turn
}

// W09 P2 (review Critical 1): the loft is an ADDED steering term toward the
// desired flight path angle, NOT a rotation of the ProNav command. The geometry
// the old rotation could not show — the VERTICAL PLANE on a COLLISION COURSE,
// where ProNav alone commands ~0 and a rotation-based loft is also ~0 — must
// still command an upward turn. Also pins the first-entry gate and the blend.
VIPER_TEST("guidance: loft is a real steering term — up on a collision course, gated, blends") {
    const sim::Vec3 down{0.0, 0.0, -1.0};  // up is +z
    const sim::Vec3 up{0.0, 0.0, 1.0};
    const sim::Vec3 pos{0.0, 0.0, 0.0};
    const sim::Vec3 vel{300.0, 0.0, 0.0};  // level flight, along +x
    const sim::Vec3 tgt_vel{0.0, 0.0, 0.0};

    wp::Guidance g;
    g.kind = wp::GuidanceKind::MidcourseThenProNav;
    g.nav_gain = 3.0;

    // A stationary target straight ahead: the in-law intercept is the target
    // position, on the velocity axis, so ProNav alone commands ~0 (collision
    // course). This is the geometry the old tests missed.
    const sim::Vec3 direct = wp::midcourse_accel(g, {20000.0, 0.0, 0.0}, tgt_vel, pos, vel, down);
    CHECK(sim::norm(direct) < 1e-9);

    // The kestrel-style loft table: with ProNav at rest the command is now a
    // real upward steering term (a rotation-based loft would be zero here).
    g.loft.x = {0.0, 5000.0, 15000.0};
    g.loft.y = {0.0, 0.05, 0.15};
    const sim::Vec3 lofted = wp::midcourse_accel(g, {20000.0, 0.0, 0.0}, tgt_vel, pos, vel, down);
    CHECK(sim::norm(lofted) > 0.1);     // non-zero ...
    CHECK(sim::dot(lofted, up) > 0.0);  // ... and upward
    // g0 per radian of climb error: climb(20 km) is 0.15 (clamped past 15 km).
    CHECK(std::abs(sim::norm(lofted) - fm::kG0 * 0.15) < 1e-6);

    // The first-entry gate (the review): Table1 clamps below its first break
    // point, so without the gate a table starting at (2000, 0.02) would keep
    // tilting to impact. With it, a 1000 m round (below the first entry) flies
    // direct and a 5000 m round lofts.
    g.loft.x = {2000.0, 15000.0};
    g.loft.y = {0.02, 0.15};
    const sim::Vec3 below = wp::midcourse_accel(g, {1000.0, 0.0, 0.0}, tgt_vel, pos, vel, down);
    CHECK(sim::norm(below) < 1e-9);  // 1000 m < first entry 2000 m: no loft
    const sim::Vec3 above = wp::midcourse_accel(g, {5000.0, 0.0, 0.0}, tgt_vel, pos, vel, down);
    CHECK(sim::dot(above, up) > 0.0);  // 5000 m > 2000 m: lofts

    // Blend to direct as range falls: the kestrel table's climb (and so the
    // upward push) shrinks toward zero at short range.
    g.loft.x = {0.0, 5000.0, 15000.0};
    g.loft.y = {0.0, 0.05, 0.15};
    const sim::Vec3 short_r = wp::midcourse_accel(g, {3000.0, 0.0, 0.0}, tgt_vel, pos, vel, down);
    CHECK(sim::dot(short_r, up) > 0.0);
    CHECK(sim::dot(short_r, up) < sim::dot(lofted, up));  // 3 km lofts less than 20 km
}

// W09 P2 (review Critical 1): the impact-angle bias is an ADDED dive-steering
// term, NOT a rotation of the ProNav command. Tested in the VERTICAL PLANE on
// a COLLISION COURSE — the geometry the old rotation (zero on a collision
// course) could not show: ProNav alone commands ~0 and the bias must still
// command a steeper-down turn.
VIPER_TEST(
    "guidance: fixed point steers on the aim point and the bias steeps a collision-course dive") {
    const sim::Vec3 down{0.0, 0.0, -1.0};
    const sim::Vec3 pos{0.0, 0.0, 0.0};

    // First: the fixed-point law steers on a stationary aim point at all (a
    // round crossing past it is turned toward it).
    {
        const sim::Vec3 vel{0.0, 300.0, 0.0};
        const sim::Vec3 aim{1000.0, 0.0, 0.0};
        wp::Guidance g;
        g.kind = wp::GuidanceKind::FixedPoint;
        g.nav_gain = 3.0;
        const sim::Vec3 a0 = wp::fixed_point_accel(g, aim, pos, vel, down);
        CHECK(sim::norm(a0) > 1e-9);
    }

    // The collision-course dive: the velocity points straight at the aim point
    // (45 degrees below, ahead), so ProNav alone commands ~0. The bias must
    // still command a steeper-down turn.
    const sim::Vec3 aim{1000.0, 0.0, -1000.0};
    const sim::Vec3 vel = sim::normalized(aim) * 300.0;  // along the los
    wp::Guidance g;
    g.kind = wp::GuidanceKind::FixedPoint;
    g.nav_gain = 3.0;
    g.impact_angle_bias = 0.0;
    const sim::Vec3 direct = wp::fixed_point_accel(g, aim, pos, vel, down);
    CHECK(sim::norm(direct) < 1e-9);  // ProNav at rest on the collision course

    g.impact_angle_bias = 0.5;  // rad
    const sim::Vec3 biased = wp::fixed_point_accel(g, aim, pos, vel, down);
    CHECK(sim::norm(biased) > 0.1);                 // non-zero ...
    CHECK(sim::dot(biased, down) > 0.0);            // ... and toward down (a steeper dive)
    CHECK(std::abs(sim::dot(biased, vel)) < 1e-9);  // lateral (step_body can use it)
    // g0 per radian of bias angle.
    CHECK(std::abs(sim::norm(biased) - fm::kG0 * 0.5) < 1e-6);
    // Zero bias is exactly the unbiased law.
    g.impact_angle_bias = 0.0;
    CHECK(wp::fixed_point_accel(g, aim, pos, vel, down) == direct);
}

// W09 P2 (review warning 4): the gravity-compensation ProNav option belongs to
// the midcourse and fixed-point laws too. On a collision course (ProNav ~0) a
// round flying level with the flag set commands the upward acceleration that
// holds its flight path against gravity — it must not sag for the whole
// fly-out. Without the flag the same geometry commands ~0.
VIPER_TEST("guidance: midcourse and fixed point honour the gravity-compensation flag") {
    const sim::Vec3 down{0.0, 0.0, -1.0};  // up is +z
    const sim::Vec3 up{0.0, 0.0, 1.0};
    const sim::Vec3 pos{0.0, 0.0, 0.0};
    const sim::Vec3 vel{300.0, 0.0, 0.0};  // level flight, along +x

    // Midcourse: a stationary target straight ahead is a collision course, so
    // ProNav is at rest and the only command is the gravity compensation.
    wp::Guidance g;
    g.kind = wp::GuidanceKind::MidcourseThenProNav;
    g.nav_gain = 3.0;
    g.gravity_compensation = false;
    const sim::Vec3 sag =
        wp::midcourse_accel(g, {20000.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, pos, vel, down);
    CHECK(sim::norm(sag) < 1e-9);  // no compensation: nothing holds the flight path
    g.gravity_compensation = true;
    const sim::Vec3 held =
        wp::midcourse_accel(g, {20000.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, pos, vel, down);
    CHECK(std::abs(sim::norm(held) - fm::kG0) < 1e-9);  // g0, holding level flight
    CHECK(sim::dot(held, up) > 0.0);                    // ... upward

    // Fixed point: a 45-degree dive at the aim point on a collision course
    // (ProNav ~0); the flag adds the perpendicular gravity compensation.
    const sim::Vec3 aim{1000.0, 0.0, -1000.0};
    const sim::Vec3 dvel = sim::normalized(aim) * 300.0;  // along the los
    wp::Guidance fp;
    fp.kind = wp::GuidanceKind::FixedPoint;
    fp.nav_gain = 3.0;
    fp.gravity_compensation = false;
    const sim::Vec3 fdirect = wp::fixed_point_accel(fp, aim, pos, dvel, down);
    CHECK(sim::norm(fdirect) < 1e-9);  // no compensation: nothing holds the dive
    fp.gravity_compensation = true;
    const sim::Vec3 fheld = wp::fixed_point_accel(fp, aim, pos, dvel, down);
    CHECK(sim::norm(fheld) > 0.1);     // non-zero: the dive is now held
    CHECK(sim::dot(fheld, up) > 0.0);  // ... with an upward component
}

// W09 P2: the laser-home law runs ProNav on the spot (!bang_bang) or
// bang-bang with a dead band (bang_bang): a full command toward the spot
// outside the band, none inside it. The mode is a data choice.
VIPER_TEST("guidance: laser home runs ProNav on the spot or bang-bang with a dead band") {
    const sim::Vec3 down{0.0, 0.0, -1.0};
    wp::MunitionSeeker sk;
    sk.state = wp::seeker_state::kTrack;
    sk.los = {1.0, 0.0, 0.0};  // the spot is along +x
    sk.los_rate = {0.0, 0.0, -0.1};
    sk.range = 1000.0;
    sk.closing = 250.0;

    wp::Guidance g;
    g.kind = wp::GuidanceKind::LaserHome;
    g.nav_gain = 4.0;
    g.laser_dead_band = 0.1;  // rad

    // ProNav mode: identical to the ProNav law on the same track.
    g.bang_bang = false;
    const sim::Vec3 vel_perp{0.0, 300.0, 0.0};
    const sim::Vec3 pn = wp::laser_home_accel(g, sk, vel_perp, down, 50.0);
    CHECK(pn == wp::pronav_accel(g, sk, vel_perp, down));
    CHECK(sim::norm(pn) > 1e-9);

    // Bang-bang, the spot well outside the dead band (velocity perpendicular
    // to the los): a full command toward the spot.
    g.bang_bang = true;
    const sim::Vec3 bang = wp::laser_home_accel(g, sk, vel_perp, down, 50.0);
    CHECK(std::abs(sim::norm(bang) - 50.0) < 1e-9);
    CHECK(sim::dot(bang, {1.0, 0.0, 0.0}) > 49.0);

    // Bang-bang, the spot inside the dead band (velocity along the los): none.
    const sim::Vec3 vel_ahead{300.0, 0.0, 0.0};
    CHECK(sim::norm(wp::laser_home_accel(g, sk, vel_ahead, down, 50.0)) < 1e-12);
}

// W09 P2: the midcourse system holds the round in Midcourse while the seeker
// has no lock, draws the drift direction once (a unit vector, held), grows
// the drift without support, and switches to Terminal when the seeker reports
// Track.
VIPER_TEST("guidance: midcourse drifts without support and switches to Terminal on Track") {
    const Fixture f("mid_sys", {{"@guidance", "midcourse_pronav"},
                                {"nav_gain", "3"},
                                {"unlock_time", "0"},
                                {"g_ramp_time", "0"},
                                {"inertial_drift", "2"}});
    GuideWorld w(*f.lib);
    // Launched at nothing: the truth seeker leaves the seeker in Search, so
    // the round never tracks and stays in Midcourse.
    const sim::SimId id = w.spawn(type_of(*f.lib, "mid_sys"), 2000.0, w.site.ned.east, 300.0);
    wp::MunitionGuidance& g = w.world->ecs().get<wp::MunitionGuidance>(w.entity(id));
    // A support update (Option A): the datalinked TARGET position ahead and to
    // the side, drifting north; the law extrapolates it and computes the
    // intercept in-law.
    g.aim_point = w.body(id).s.ecef + w.site.ned.east * 5000.0 + w.site.ned.north * 1000.0;
    g.aim_velocity = w.site.ned.north * 50.0;
    g.last_support_tick = static_cast<std::uint32_t>(w.world->tick());

    w.run(0.5);
    CHECK(w.guidance_of(id).phase == wp::guidance_phase::kMidcourse);
    CHECK(sim::norm(w.guidance_of(id).accel_command) > 0.0);  // steering toward the aim
    // The drift direction was drawn once: a unit vector ...
    const sim::Vec3 dd = w.guidance_of(id).drift_direction;
    CHECK(std::abs(sim::norm(dd) - 1.0) < 1e-9);
    // ... and the drift is growing without support (~2 m/s -> ~1 m at 0.5 s).
    const double drift_half = w.guidance_of(id).drift;
    CHECK(drift_half > 0.5);

    w.run(0.5);
    // The direction is held (drawn once, not redrawn) and the drift keeps
    // growing at inertial_drift m/s (~2 m after ~1 s).
    CHECK(w.guidance_of(id).drift_direction == dd);
    CHECK(w.guidance_of(id).drift > drift_half);
    CHECK(std::abs(w.guidance_of(id).drift - 2.0) < 0.2);

    // The seeker acquires: the round switches to Terminal and runs ProNav.
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
    sk.state = wp::seeker_state::kTrack;
    sk.los = w.site.ned.east;
    sk.los_rate = w.site.ned.north * 0.1;
    sk.range = 1000.0;
    sk.closing = 250.0;
    w.world->step();
    CHECK(w.guidance_of(id).phase == wp::guidance_phase::kTerminal);
}

// W09 P2 (review warning 3): the midcourse extrapolation DISPLACES the steer
// target, and the tests must show it. The drift test above checks the scalar
// drift and the held direction but never the displacement itself — deleting
// `+ g.drift_direction * g.drift` from the extrapolation passed it. Each
// scenario below deletes one term of the extrapolation and fails on it.
//
// Scenario A pins the drift term exactly, on the cleanest geometry: a
// STATIONARY target dead ahead on the velocity axis is a collision course —
// without the displacement the law commands ~0, with it the steer target moves
// off-axis and the command turns toward it. The direction is pre-set to a
// known unit vector (the all-zero field is the "not yet drawn" sentinel, so a
// pre-set value is held — the draw itself is the reproducibility test below),
// and the system's command is compared BIT-EXACT against the law run on the
// displaced target, with the displaced command required to be clearly
// non-zero so the comparison cannot pass with both sides ~0.
// Scenario B pins the aim_velocity extrapolation beside it — where it
// actually does something: with FRESH support the law's own intercept
// prediction leads the target from the target velocity alone, so the
// extrapolation term is only observable on a STALE support position, which is
// exactly its job (keeping the intercept honest between W13's support
// updates). Without the term the law leads from the stale position and the
// command falls under the bar.
VIPER_TEST("guidance: the midcourse extrapolation displaces the steer target") {
    // A: the drift term.
    {
        const Fixture f("disp_a", {{"@guidance", "midcourse_pronav"},
                                   {"nav_gain", "3"},
                                   {"unlock_time", "0"},
                                   {"g_ramp_time", "0"},
                                   {"inertial_drift", "100"}});
        const std::uint16_t type = type_of(*f.lib, "disp_a");
        GuideWorld w(*f.lib);
        const sim::SimId id = w.spawn(type, 2000.0, w.site.ned.east, 300.0);
        {
            wp::MunitionGuidance& g = w.world->ecs().get<wp::MunitionGuidance>(w.entity(id));
            // A STATIONARY target (aim_velocity = 0) dead ahead on the
            // velocity axis: no displacement, no turn.
            g.aim_point = w.body(id).s.ecef + w.site.ned.east * 5000.0;
            g.aim_velocity = {};
            g.last_support_tick = static_cast<std::uint32_t>(w.world->tick());
            // Pre-set the direction to a known unit vector (local north,
            // perpendicular to the velocity). Any non-zero value counts as
            // "drawn", so the system holds it — this test is about the
            // displacement, not the draw.
            g.drift_direction = w.site.ned.north;
        }
        const wp::Guidance& gd = (*f.lib)[type].guidance;
        w.run(0.5);  // ticks 0..199; the law last ran at tick 199
        // The state the tick-200 law run reads (guidance runs before dynamics,
        // so this is exactly it), and the tick that run sees.
        const sim::Vec3 aim = w.guidance_of(id).aim_point;
        const sim::Vec3 aim_vel = w.guidance_of(id).aim_velocity;
        const sim::Vec3 dd = w.guidance_of(id).drift_direction;
        const sim::Vec3 pos = w.body(id).s.ecef;
        const sim::Vec3 vel = w.body(id).s.velocity;
        const sim::Tick now = w.world->tick();  // 200
        w.world->step();                        // the law runs at tick 200
        const sim::Vec3 cmd = w.guidance_of(id).accel_command;

        // The extrapolation the system must have run, rebuilt exactly: the
        // datalinked target extrapolated by the target velocity and displaced
        // by the drift (the line under review), then the law on it.
        const double elapsed = static_cast<double>(now) * sim::kTickSeconds;  // 0.5 s
        const sim::Vec3 eff_target = aim + aim_vel * elapsed + dd * (gd.inertial_drift * elapsed);
        const sim::Vec3 expect =
            wp::midcourse_accel(gd, eff_target, aim_vel, pos, vel, w.env.down(pos));
        // Bit-exact: the steer target WAS aim_point + aim_velocity*elapsed +
        // drift_direction*drift. Deleting the drift term makes the system's
        // target the dead-ahead aim_point (collision course, command ~0),
        // which is not this — the test fails. Verified by mutation.
        CHECK(cmd == expect);
        // ... and the displacement is real, not a degenerate ~0 on both sides:
        // 100 m/s for 0.5 s is 50 m at ~4.85 km, a ~0.6 m/s^2 turn toward it.
        CHECK(sim::dot(expect, w.site.ned.north) > 0.1);
    }
    // B: the aim_velocity extrapolation, where it exists — stale support.
    // The law's own intercept prediction leads a target from whatever position
    // it is given (it receives the target velocity either way), so with FRESH
    // support the extrapolation term is nearly invisible; it is what keeps the
    // intercept honest when the support position is OLD (W13's
    // support_interval). Here the support position is 10.5 s old
    // (last_support_tick 0) and the target crosses
    // at 50 m/s, so the extrapolation is worth ~525 m of the intercept lead at
    // ~2.3 km range — a large, visible difference in the command. inertial_drift
    // stays 0, so the drift term contributes nothing.
    {
        const Fixture f("disp_b", {{"@guidance", "midcourse_pronav"},
                                   {"nav_gain", "3"},
                                   {"unlock_time", "0"},
                                   {"g_ramp_time", "0"}});
        const std::uint16_t type = type_of(*f.lib, "disp_b");
        GuideWorld w(*f.lib);
        const sim::SimId id = w.spawn(type, 2000.0, w.site.ned.east, 300.0);
        wp::MunitionGuidance& g = w.world->ecs().get<wp::MunitionGuidance>(w.entity(id));
        // The target position AS OF the support tick (tick 0), dead ahead, and
        // a target velocity across it.
        g.aim_point = w.body(id).s.ecef + w.site.ned.east * 5000.0;
        g.aim_velocity = w.site.ned.north * 50.0;
        g.last_support_tick = 0;
        // 10.5 s of flight: the munition closes on the target ballistically
        // (test_round has no control authority), and the support position is
        // 10.5 s stale by the last law run.
        w.run(10.5);
        const sim::Vec3 cmd = w.guidance_of(id).accel_command;
        // The extrapolation is worth ~525 m of intercept lead at ~2.3 km
        // range: the command turns toward it at ~19 m/s^2 north. Deleting
        // `g.aim_velocity * elapsed` leaves the law leading from the stale
        // support position alone — ~11 m/s^2, under the bar — and the test
        // fails. (Verified by mutation; the value is IEEE-deterministic —
        // this path has no transcendentals — so the bar is not a noise band.)
        CHECK(sim::dot(cmd, w.site.ned.north) > 15.0);
        CHECK(sim::norm(cmd) < 200.0);  // sanity: finite, not a runaway
    }
}

// W09 P2 (review warning 3), updated for W09 P3 draw-at-spawn: the
// drift-direction DRAW is reproducible. Same munition stream seed -> same
// direction; the draw happens at spawn (the stream order is fixed before
// track noise shares it), so a snapshot taken right after spawn gives the
// same direction after load; and two rounds with different seeds or ids draw
// differently.
VIPER_TEST("guidance: the drift-direction draw is reproducible, snapshot-safe and per-round") {
    const Fixture f("drw_sys", {{"@guidance", "midcourse_pronav"},
                                {"nav_gain", "3"},
                                {"unlock_time", "0"},
                                {"g_ramp_time", "0"}});
    const std::uint16_t type = type_of(*f.lib, "drw_sys");

    // Two independent worlds, same seed: the same stream -> the same direction.
    GuideWorld a(*f.lib);
    GuideWorld b(*f.lib);
    const sim::SimId ida = a.spawn(type, 2000.0, a.site.ned.east, 300.0);
    const sim::SimId idb = b.spawn(type, 2000.0, b.site.ned.east, 300.0);
    a.run(0.05);
    b.run(0.05);
    const sim::Vec3 dda = a.guidance_of(ida).drift_direction;
    CHECK(b.guidance_of(idb).drift_direction == dda);
    CHECK(std::abs(sim::norm(dda) - 1.0) < 1e-9);  // drawn, not the sentinel

    // Draw-at-spawn: the direction is drawn when the munition is created, so
    // a snapshot taken right after spawn captures it and the advanced stream;
    // the loaded world continues with the same direction and the same stream
    // (the noise draws that follow replay identically).
    GuideWorld c(*f.lib);
    const sim::SimId idc = c.spawn(type, 2000.0, c.site.ned.east, 300.0);
    // Precondition: the draw already happened (at spawn), so the saved stream
    // is one draw in and the direction is a unit vector.
    CHECK(c.guidance_of(idc).drift_direction != sim::Vec3{});
    CHECK(std::abs(sim::norm(c.guidance_of(idc).drift_direction) - 1.0) < 1e-9);
    wp::ensure_weapons_data(c.world->ecs(), *f.lib);  // the load guard needs it
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(*c.world);
    GuideWorld d(*f.lib);  // fresh world, same seed, no munition of its own
    const sim::LoadResult r = wp::load_snapshot_checked(*d.world, bytes, *f.lib);
    CHECK(r.ok);
    CHECK(!d.entity(idc).is_null());
    d.run(0.05);
    CHECK(d.guidance_of(idc).drift_direction == dda);  // from the saved rng, at spawn

    // A different world seed -> a different stream -> a different direction.
    GuideWorld e(*f.lib, 22);
    const sim::SimId ide = e.spawn(type, 2000.0, e.site.ned.east, 300.0);
    e.run(0.05);
    CHECK(e.guidance_of(ide).drift_direction != dda);

    // Two rounds in one world (different sim ids -> different streams): also
    // different directions.
    GuideWorld g2(*f.lib);
    const sim::SimId id1 = g2.spawn(type, 2000.0, g2.site.ned.east, 300.0);
    const sim::SimId id2 = g2.spawn(type, 2000.0, g2.site.ned.east, 300.0);
    g2.run(0.05);
    CHECK(g2.guidance_of(id1).drift_direction != g2.guidance_of(id2).drift_direction);
}

// W09 P2: the fixed-point and laser-home kinds are dispatched by the system:
// a fixed-point round with an aim point, and a laser-home round with the
// seeker on a spot, both write a command in Terminal.
VIPER_TEST("guidance: fixed point and laser home kinds run their laws in the system") {
    {
        const Fixture f("fp_sys", {{"@guidance", "fixed_point"},
                                   {"nav_gain", "3"},
                                   {"unlock_time", "0"},
                                   {"g_ramp_time", "0"}});
        GuideWorld w(*f.lib);
        const sim::SimId id = w.spawn(type_of(*f.lib, "fp_sys"), 2000.0, w.site.ned.east, 300.0);
        wp::MunitionGuidance& g = w.world->ecs().get<wp::MunitionGuidance>(w.entity(id));
        g.aim_point = w.body(id).s.ecef + w.site.ned.east * 3000.0;
        w.world->step();
        CHECK(w.guidance_of(id).phase == wp::guidance_phase::kTerminal);
        CHECK(sim::norm(w.guidance_of(id).accel_command) > 0.0);
    }
    {
        const Fixture f("lh_sys", {{"@guidance", "laser_home"},
                                   {"nav_gain", "3"},
                                   {"unlock_time", "0"},
                                   {"g_ramp_time", "0"}});
        GuideWorld w(*f.lib);
        const sim::SimId id = w.spawn(type_of(*f.lib, "lh_sys"), 2000.0, w.site.ned.east, 300.0);
        wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
        sk.state = wp::seeker_state::kTrack;
        sk.los = w.site.ned.east;
        sk.los_rate = w.site.ned.north * 0.1;
        sk.range = 1000.0;
        sk.closing = 250.0;
        w.world->step();
        CHECK(w.guidance_of(id).phase == wp::guidance_phase::kTerminal);
        CHECK(sim::norm(w.guidance_of(id).accel_command) > 0.0);
    }
}

// W09 P3 (the P2 deferral, now owed): bang-bang and the impact-angle bias
// exercised through a *loaded* definition. The P2 tests drove the laws with
// hand-built Guidance structs; the loader could not set the flags, so the
// system dispatch of them was never run. W09 P3 added the loader keys, the
// CSV rows and the fingerprint entries, so these tests build the definitions
// from edited CSVs (the real loader reads them) and check the system writes
// the law's command — the CSV -> loader -> GuidanceSystem::step wiring, not
// just the law.
VIPER_TEST("guidance: bang-bang runs through the system on a loaded definition") {
    // test_round has no lift authority, and bang-bang's full command is the
    // ramped lift limit (g_available * g0), so the round gets the pn_ramp
    // fixture's authority: n_max 3, cl_max 2 over Mach. Unlock and ramp are
    // zero, so the limit is 3 g from the first dynamics step.
    const Fixture f(
        "bb_sys",
        {{"@guidance", "laser_home"},
         {"bang_bang", "1"},
         {"laser_dead_band", "0.1"},
         {"nav_gain", "3"},
         {"unlock_time", "0"},
         {"g_ramp_time", "0"},
         {"autopilot_tau", "0"},
         {"accel_rate_limit", "10000"},
         {"n_max", "3"},
         {"cl_alpha", "6"},
         {"alpha_max", "1"},
         {"eject_speed", "0"}},
        {{"cl_max", {{0.0, 2.0}, {3.0, 2.0}}}, {"induced_k", {{0.0, 0.0}, {3.0, 0.0}}}});
    const std::uint16_t type = type_of(*f.lib, "bb_sys");
    // The loader read the new keys: the flag and the dead band are the
    // definition's, not the defaults.
    CHECK((*f.lib)[type].guidance.bang_bang);
    CHECK(std::abs((*f.lib)[type].guidance.laser_dead_band - 0.1) < 1e-12);

    GuideWorld w(*f.lib);
    const sim::SimId id = w.spawn(type, 2000.0, w.site.ned.east, 300.0);
    // The first step: no track yet (Search), so the law does not run, but the
    // dynamics step sets g_available to the 3 g limit.
    w.world->step();
    CHECK(std::abs(w.body(id).s.g_available - 3.0) < 1e-9);
    // The spot due north of the velocity (pointing error 90 degrees, well
    // outside the 0.1 rad dead band): the command is the full ramped limit
    // toward the spot — 3 g north, lateral.
    wp::MunitionSeeker& sk = w.world->ecs().get<wp::MunitionSeeker>(w.entity(id));
    sk.state = wp::seeker_state::kTrack;
    sk.los = w.site.ned.north;
    sk.los_rate = {};
    sk.range = 1000.0;
    sk.closing = 300.0;
    w.world->step();
    const sim::Vec3 cmd = w.guidance_of(id).accel_command;
    CHECK(std::abs(sim::norm(cmd) - 3.0 * fm::kG0) < 1e-6);
    CHECK(sim::dot(cmd, w.site.ned.north) > 2.9 * fm::kG0);
    CHECK(std::abs(sim::dot(cmd, w.site.ned.east)) < 1e-6);
    // Inside the dead band (the velocity is now along the los): coast.
    sk.los = w.site.ned.east;
    w.world->step();
    CHECK(sim::norm(w.guidance_of(id).accel_command) < 1e-12);
}

VIPER_TEST("guidance: the impact-angle bias steeps a loaded fixed-point definition's dive") {
    // The collision-course dive the P2 law test used, now through the system
    // on a loaded definition: the velocity points straight at the aim point
    // (45 degrees below, ahead), so ProNav is at rest and the command is the
    // bias term alone — g0 * bias toward the local down, perpendicular to the
    // velocity. The control (bias 0, same geometry) commands exactly zero.
    const auto make = [](const char* name, const char* bias) {
        return Fixture(name, {{"@guidance", "fixed_point"},
                              {"impact_angle_bias", bias},
                              {"nav_gain", "3"},
                              {"unlock_time", "0"},
                              {"g_ramp_time", "0"},
                              {"eject_speed", "0"}});
    };
    const Fixture f = make("bias_sys", "0.5");
    const std::uint16_t type = type_of(*f.lib, "bias_sys");
    CHECK(std::abs((*f.lib)[type].guidance.impact_angle_bias - 0.5) < 1e-12);
    GuideWorld w(*f.lib);
    // 45 degrees below the horizontal: the dive direction.
    const sim::Vec3 dir = sim::normalized(w.site.ned.east + w.site.ned.down);
    const sim::SimId id = w.spawn(type, 2000.0, dir, 300.0);
    {
        wp::MunitionGuidance& g = w.world->ecs().get<wp::MunitionGuidance>(w.entity(id));
        g.aim_point = w.body(id).s.ecef + dir * 1000.0;  // straight along the velocity
    }
    // Tick 0: guidance runs before dynamics, so the velocity is still exactly
    // along the los — ProNav at rest, the bias term alone.
    w.world->step();
    const sim::Vec3 cmd = w.guidance_of(id).accel_command;
    CHECK(std::abs(sim::norm(cmd) - fm::kG0 * 0.5) < 1e-9);
    CHECK(sim::dot(cmd, w.site.ned.down) > 0.0);  // toward down ...
    CHECK(std::abs(sim::dot(cmd, dir)) < 1e-9);   // ... lateral to the velocity
    CHECK(w.guidance_of(id).phase == wp::guidance_phase::kTerminal);

    // The control: the same round with the bias at 0 commands exactly nothing
    // on the collision course — the bias term is what steeps the dive.
    const Fixture g = make("bias_off", "0");
    const std::uint16_t type0 = type_of(*g.lib, "bias_off");
    CHECK((*g.lib)[type0].guidance.impact_angle_bias == 0.0);
    GuideWorld c(*g.lib);
    const sim::SimId id0 = c.spawn(type0, 2000.0, dir, 300.0);
    {
        wp::MunitionGuidance& gm = c.world->ecs().get<wp::MunitionGuidance>(c.entity(id0));
        gm.aim_point = c.body(id0).s.ecef + dir * 1000.0;
    }
    c.world->step();
    // Zero to floating-point noise: the aim point is an ECEF offset added to
    // and subtracted from a ~6.4e6 m position, which leaves ~1e-9 m of
    // cancellation error in the los — the ProNav reaction to it is ~1e-10
    // m/s^2, seven orders below the bias term's 4.9.
    CHECK(sim::norm(c.guidance_of(id0).accel_command) < 1e-8);
}

// W09 P3: track noise (docs/plans/W09-guidance-laws.md "Track noise"). The
// draw lives where the seeker update happens: the shared library helper
// apply_track_noise, which the truth seeker (the only writer in P3) calls at
// every update and W10/W13's real seekers will call at theirs. Seeded and
// deterministic (DR-02): the draws come from the munition's saved
// core::Pcg32 stream, so a snapshot taken mid-flight reproduces the noise
// exactly on continuation. track_noise 0 is a no-op that does not advance
// the stream — every existing test and golden is unchanged.
VIPER_TEST("guidance: track noise is perpendicular, bounded, scaled and a no-op at zero") {
    // The helper directly: the error is perpendicular to the los and bounded
    // by track_noise * scale, and scales up below track_noise_range.
    wp::Guidance g;
    g.track_noise = 0.01;
    g.track_noise_range = 1000.0;
    wp::MunitionSeeker sk;
    sk.state = wp::seeker_state::kTrack;
    sk.los = {0.0, 1.0, 0.0};
    sk.range = 500.0;  // below the data range: the scale is 1000/500 = 2
    core::Pcg32 rng(12345, 7);
    int above_scale_one = 0;
    bool sound = true;
    for (int i = 0; i < 200; ++i) {
        wp::MunitionSeeker t = sk;
        const sim::Vec3 before = t.los_rate;
        wp::apply_track_noise(g, t, rng);
        const sim::Vec3 d = t.los_rate - before;
        // Perpendicular to the los and within the scaled bound ...
        if (std::abs(sim::dot(d, sk.los)) > 1e-12 || sim::norm(d) > 0.01 * 2.0 + 1e-12) {
            sound = false;
        }
        // ... and the scale-up is real: some draws exceed the scale-1 bound.
        if (sim::norm(d) > 0.01 + 1e-12) {
            ++above_scale_one;
        }
    }
    CHECK(sound);
    CHECK(above_scale_one > 0);

    // At or above the data range the bound is track_noise alone.
    sk.range = 2000.0;
    core::Pcg32 rng2(12345, 7);
    bool within = true;
    for (int i = 0; i < 200; ++i) {
        wp::MunitionSeeker t = sk;
        wp::apply_track_noise(g, t, rng2);
        if (sim::norm(t.los_rate) > 0.01 + 1e-12) {
            within = false;
        }
    }
    CHECK(within);

    // track_noise 0 is a no-op that does not advance the stream.
    wp::Guidance off;
    off.track_noise = 0.0;
    wp::MunitionSeeker t = sk;
    t.los_rate = {0.01, 0.02, 0.03};
    const sim::Vec3 held = t.los_rate;
    core::Pcg32 rng3(999, 7);
    const std::uint64_t state_before = rng3.state();
    wp::apply_track_noise(off, t, rng3);
    CHECK(t.los_rate == held);
    CHECK(rng3.state() == state_before);
}

// W09 P3: the noise in a flown world — same world seed, same engagement:
// bit-identical tracks and commands; a different seed: a different flight
// (the noise is real, not decorative); a snapshot taken mid-flight: the
// continuation is bit-identical (the noise replays from the saved stream,
// DR-02).
VIPER_TEST("guidance: track noise replays exactly from the saved stream (snapshot-safe)") {
    // Authority so the command actually moves the round (test_round's n_max
    // is 0): the noise in the track must show up in the flight, not just the
    // track. Autopilot lag zero and a huge rate limit so the achieved
    // acceleration lands on the command exactly.
    const std::vector<std::pair<std::string, std::string>> authority = {
        {"autopilot_tau", "0"}, {"accel_rate_limit", "10000"}, {"n_max", "5"}, {"cl_alpha", "6"},
        {"alpha_max", "1"},     {"eject_speed", "0"}};
    const std::vector<std::pair<std::string, std::vector<std::pair<double, double>>>> tables = {
        {"cl_max", {{0.0, 2.0}, {3.0, 2.0}}}, {"induced_k", {{0.0, 0.0}, {3.0, 0.0}}}};
    std::vector<std::pair<std::string, std::string>> noisy_edits = authority;
    noisy_edits.push_back({"@guidance", "pronav"});
    noisy_edits.push_back({"nav_gain", "4"});
    noisy_edits.push_back({"unlock_time", "0"});
    noisy_edits.push_back({"g_ramp_time", "0"});
    noisy_edits.push_back({"track_noise", "0.01"});
    noisy_edits.push_back({"track_noise_range", "1000"});
    const Fixture f("noise_world", noisy_edits, tables);
    std::vector<std::pair<std::string, std::string>> clean_edits = authority;
    clean_edits.push_back({"@guidance", "pronav"});
    clean_edits.push_back({"nav_gain", "4"});
    clean_edits.push_back({"unlock_time", "0"});
    clean_edits.push_back({"g_ramp_time", "0"});
    const Fixture clean("noise_clean", clean_edits, tables);
    const std::uint16_t type = type_of(*f.lib, "noise_world");
    const std::uint16_t clean_type = type_of(*clean.lib, "noise_clean");

    // Fly `seed` for `seconds`, optionally snapshotting at `snap_tick`
    // (0.0 = none); returns the final track rate, command and state.
    struct End {
        sim::Vec3 los_rate, cmd, ecef, velocity;
    };
    auto fly = [&](const wp::WeaponLibrary& lib, std::uint16_t wep_type, std::uint64_t seed,
                   double seconds, double snap_at, std::vector<std::uint8_t>* snap_out) {
        GuideWorld w(lib, seed);
        const sim::Entity target = w.world->ecs().create<wd::Kinematics>();
        wd::Kinematics& tk = w.world->ecs().get<wd::Kinematics>(target);
        tk.ecef = w.site.at(1500.0) + w.site.ned.east * 3000.0;
        tk.velocity = w.site.ned.north * 150.0;
        const sim::SimId id =
            w.spawn(wep_type, 1000.0, w.site.ned.east, 200.0, w.world->ecs().sim_id(target));
        TruthSeeker ts(*w.world, lib);
        const sim::Tick end = static_cast<sim::Tick>(seconds * sim::kBaseRateHz);
        while (w.world->tick() < end) {
            w.world->step();
            if (snap_out != nullptr && snap_at > 0.0 &&
                w.world->tick() == static_cast<sim::Tick>(snap_at * sim::kBaseRateHz)) {
                wp::ensure_weapons_data(w.world->ecs(), lib);  // the load guard needs it
                *snap_out = sim::save_snapshot(*w.world);
            }
        }
        return End{w.seeker(id).los_rate, w.guidance_of(id).accel_command, w.body(id).s.ecef,
                   w.body(id).s.velocity};
    };

    const End a = fly(*f.lib, type, 21, 1.0, 0.0, nullptr);
    const End b = fly(*f.lib, type, 21, 1.0, 0.0, nullptr);
    CHECK(b.los_rate == a.los_rate);  // same seed: bit-identical ...
    CHECK(b.cmd == a.cmd);
    CHECK(b.ecef == a.ecef);
    CHECK(b.velocity == a.velocity);

    const End c = fly(*f.lib, type, 22, 1.0, 0.0, nullptr);
    CHECK(c.los_rate != a.los_rate);  // ... a different seed: a different noise stream
    CHECK(c.ecef != a.ecef);

    const End e = fly(*clean.lib, clean_type, 21, 1.0, 0.0, nullptr);
    CHECK(e.los_rate != a.los_rate);  // the noise is real: the clean flight differs
    CHECK(e.ecef != a.ecef);

    // The snapshot at 0.5 s, loaded into a fresh world and flown on: the
    // continuation is bit-identical to the world that never snapshotted.
    std::vector<std::uint8_t> snap;
    fly(*f.lib, type, 21, 1.0, 0.5, &snap);
    CHECK(!snap.empty());
    GuideWorld d(*f.lib, 21);
    const sim::LoadResult r = wp::load_snapshot_checked(*d.world, snap, *f.lib);
    CHECK(r.ok);
    TruthSeeker ts(*d.world, *f.lib);
    const sim::Tick end = static_cast<sim::Tick>(1.0 * sim::kBaseRateHz);
    while (d.world->tick() < end) {
        d.world->step();
    }
    // The munition entity: find it by its body component.
    sim::Entity mun{};
    d.world->ecs().each<wp::MunitionBody>([&](sim::Entity e, wp::MunitionBody&) { mun = e; });
    CHECK(!mun.is_null());
    const sim::SimId mid = d.world->ecs().sim_id(mun);
    CHECK(d.seeker(mid).los_rate == a.los_rate);
    CHECK(d.guidance_of(mid).accel_command == a.cmd);
    CHECK(d.body(mid).s.ecef == a.ecef);
    CHECK(d.body(mid).s.velocity == a.velocity);
}

// W09 P3 (P2 review residue): the midcourse system with no aim point holds
// (kMidcourse, zero command — the round never goes ballistic, because a
// guidance weapon is not ballistic while it still has a chance to steer), and
// an empty loft table flies direct (the loft term needs a table; the P2 law
// test pins the term itself — this pins that the empty table adds nothing
// through the system).
VIPER_TEST("guidance: a midcourse round with no aim point holds; an empty loft flies direct") {
    const std::vector<std::pair<std::string, std::string>> edits = {
        {"@guidance", "midcourse_pronav"},
        {"nav_gain", "3"},
        {"unlock_time", "0"},
        {"g_ramp_time", "0"}};
    const Fixture f("mid_hold", edits);
    const std::uint16_t type = type_of(*f.lib, "mid_hold");

    // Launched at nothing and given no support: the seeker stays in Search,
    // the round has no aim point, so the midcourse law has nothing to steer
    // at: it holds — kMidcourse, zero command — and never goes ballistic.
    GuideWorld w(*f.lib);
    const sim::SimId id = w.spawn(type, 2000.0, w.site.ned.east, 300.0);
    w.run(0.5);
    CHECK(w.guidance_of(id).phase == wp::guidance_phase::kMidcourse);
    CHECK(sim::norm(w.guidance_of(id).accel_command) == 0.0);
    CHECK(w.body(id).phase != wp::phase::kDead);
    CHECK(w.seeker(id).state == wp::seeker_state::kSearch);
    // The drift direction was still drawn at spawn (the kind is midcourse),
    // but with inertial_drift 0 and no aim point it displaces nothing.
    CHECK(w.guidance_of(id).drift_direction != sim::Vec3{});
    CHECK(w.guidance_of(id).drift == 0.0);

    // An empty loft table flies direct: give the round an aim point straight
    // ahead on its velocity axis (a collision course with the intercept) and
    // one step — the command is ProNav alone, ~0; a loft table with climb at
    // that range would add an upward term the empty table cannot.
    const Fixture f2("mid_direct", edits);
    const std::uint16_t type2 = type_of(*f2.lib, "mid_direct");
    GuideWorld w2(*f2.lib);
    const sim::SimId id2 = w2.spawn(type2, 2000.0, w2.site.ned.east, 300.0);
    wp::MunitionGuidance& g2 = w2.world->ecs().get<wp::MunitionGuidance>(w2.entity(id2));
    g2.aim_point = w2.body(id2).s.ecef + w2.body(id2).s.velocity * 10.0;
    g2.aim_velocity = {0.0, 0.0, 0.0};
    g2.last_support_tick = 0;
    w2.world->step();  // one step: the law runs at tick 0, before the dynamics
    CHECK(w2.guidance_of(id2).phase == wp::guidance_phase::kMidcourse);
    CHECK(sim::norm(w2.guidance_of(id2).accel_command) < 1e-6);  // no loft term
}
