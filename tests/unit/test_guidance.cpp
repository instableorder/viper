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
// munition_system.cpp from_axes. (The test_munition.cpp copy of this helper
// has a copy-paste defect in its second to fourth branches; its assertions
// are self-consistent so nothing there sees it, but the eject direction of
// a spawned round does.)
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
        static int n = 0;
        const fs::path root =
            fs::temp_directory_path() / ("viper_guidance_test_" + std::to_string(n++));
        fs::remove_all(root);
        fs::create_directories(root);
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
        std::error_code ec;
        fs::remove_all(root, ec);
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
                    return;  // launched at nothing: stays Off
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

    explicit GuideWorld(const wp::WeaponLibrary& l) : lib(l) {
        world = std::make_unique<sim::World>(21);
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

    // The track, hand-set: los east, rotating toward north at 0.1 rad/s,
    // closing 250 m/s. The law is nav_gain * Vc * (los_rate x los):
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
        CHECK(w.guidance_of(id).phase == wp::guidance_phase::kTerminal);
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
    world.run_until(world.tick() + 10 * sim::kBaseRateHz);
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
    world.run_until(world.tick() + 5 * sim::kBaseRateHz + 10);
    const wp::MunitionBody& dead = world.ecs().get<wp::MunitionBody>(e);
    CHECK(dead.phase == wp::phase::kDead);
    CHECK(dead.end_reason == wp::end_reason::kLostTarget);
    CHECK(dead.dead_tick == off + 5 * sim::kBaseRateHz);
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
