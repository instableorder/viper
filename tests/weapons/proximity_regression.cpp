// W11 proximity-fuze regression: a grid of passes of one proximity round by
// one target, written as one CSV row per pass and compared exactly against the
// golden by tools/ci/proximity_regression_check.py. Every row goes through the
// real path (sim::World, flat Environment, MunitionSystem, FuzeSystem), so the
// golden pins the closest-approach test, the arming, the delay, the burst
// point, the falloff and the data parsing together. Intended changes are
// accepted by regenerating the golden (see the check script).
//
//   viper_proximity_regression OUT.csv
//
// The weapon: a scratch copy of test_round (no motor, no guidance, almost no
// drag) with the fuze keys below, built here in a temporary directory so the
// shipped data, and with it the weapon library fingerprint, is untouched:
//   proximity fuze, armed at once (arm_time 0, arm_distance 0),
//   trigger_radius 8 m, delay_gain 4 (m: the delay is 4 / closing speed),
//   damage_radius 12 m, damage_at_centre 10, falloff_shape 2,
//   category and hardness factors 1 (test_round's), and
//   damage_scatter 0, which is test_round's own value and is set explicitly:
//   with no scatter the round draws no random number, so the damage column
//   is a pure function of the geometry.
//
// The grid (72 rows): pass distance as a multiple of the trigger radius
// {0, 0.25, 0.5, 0.75, 0.9, 1.1, 1.5, 2.0} x closing speed {300, 600, 1200}
// m/s x aspect {head_on, beam, tail}. No value sits on a decision boundary
// (the trigger radius itself, the direct-hit radius 1.5 m = size 3 / 2): the
// nearest are 0.9 and 1.1 times the radius, 0.8 m from it.
//
//   * closing speed is the speed of the round RELATIVE to the target, V;
//   * aspect is the target's flight direction against that relative
//     velocity, the target at 200 m/s in all three: head_on = it flies
//     towards the round (the round's own speed is V - 200), tail = it flies
//     away along the round's path (V + 200), beam = it flies across it
//     (east, the round at sqrt(V^2 + 200^2) north-east of north). The
//     relative velocity is due north in every row, so the pass geometry
//     seen from the target is the same; what changes is the round's speed,
//     its nose axis (the forward half-space test) and the tick-wise
//     start/end recovery of the target's position;
//   * pass distance is the nominal miss: the target is placed so that after
//     kMeetTicks steps it is exactly this far east of where the round is
//     (the round's path is taken from a probe run without target, so
//     gravity does not matter). The round's path bends a little under
//     gravity, so the closest approach the fuze sees differs from the
//     nominal value by a fraction of a millimetre; the golden records it.
//
// Columns:
//   ratio        pass distance / trigger radius
//   pass_m       the nominal pass distance, m
//   closing      closing speed V, m/s
//   aspect       head_on | beam | tail
//   outcome      none (the round flew on to the end of the run),
//                proximity (the delay burst), direct (the round struck the
//                target's direct-hit sphere, radius size / 2 = 1.5 m); a
//                ratio-0 pass is a direct hit only when the round is fast
//                enough to reach the sphere before the delay (4 / closing)
//                runs out: at 300 and 600 m/s it bursts first, 3 m out
//   burst_m      the distance from the burst point to the target, at the
//                burst, m (DamageEvent::distance); -1 when nothing burst
//   burst_ticks  the tick the round died on (steps since the release)
//   damage       the Health the event took from the target, total for the
//                row (the ring's amount, before the clamp at 0); 0 when
//                nothing burst. One burst, one target: total = per target.
//
// The target has Health 1000 (it must not die: the damage is read from the
// ring, but a kill would hide a lower-than-asked amount), size 3, soft,
// category air. No events are stored, no presentation, no wall clock. Each
// row is its own world, seed 21: no state carries over between rows.
#include <viper/sim/components.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/vec.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/fuze.hpp>
#include <viper/weapons/library.hpp>
#include <viper/weapons/munition.hpp>
#include <viper/world/components.hpp>
#include <viper/world/environment.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

using namespace viper;
namespace wp = viper::weapons;
namespace wd = viper::world;

namespace {

constexpr double kLatDeg = 36.6;
constexpr double kLonDeg = -115.5;
constexpr double kDeg = 0.017453292519943295;
constexpr double kHeight = 3000.0;           // m above the flat plane at 0 m
constexpr double kTargetSpeed = 200.0;       // m/s, in every aspect
constexpr double kTriggerRadius = 8.0;       // m, as set in the scratch weapon below
constexpr double kTargetSize = 3.0;          // m: direct-hit sphere of 1.5 m
constexpr int kMeetTicks = 200;              // steps until the round is nominally abeam
constexpr int kRunTicks = kMeetTicks + 200;  // 0.5 s past the meeting: far past any burst

constexpr std::array<double, 8> kRatios{0.0, 0.25, 0.5, 0.75, 0.9, 1.1, 1.5, 2.0};
constexpr std::array<double, 3> kClosing{300.0, 600.0, 1200.0};
enum class Aspect : std::uint8_t { HeadOn, Beam, Tail };
constexpr std::array<Aspect, 3> kAspects{Aspect::HeadOn, Aspect::Beam, Aspect::Tail};

const char* aspect_name(Aspect a) {
    switch (a) {
        case Aspect::HeadOn: return "head_on";
        case Aspect::Beam: return "beam";
        case Aspect::Tail: return "tail";
    }
    return "?";
}

// Rotation with these body axes (ECEF unit vectors) as a quaternion (the
// W05 regression's helper, copied: only the launch direction depends on it).
sim::Quat quat_from_axes(const sim::Vec3& x, const sim::Vec3& y, const sim::Vec3& z) {
    const double tr = x.x + y.y + z.z;
    sim::Quat q;
    if (tr > 0.0) {
        const double s = std::sqrt(tr + 1.0) * 2.0;
        q = {0.25 * s, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s};
    } else if (x.x > y.y && x.x > z.z) {
        const double s = std::sqrt(1.0 + x.x - y.y - z.z) * 2.0;
        q = {(y.z - z.y) / s, 0.25 * s, (y.x + x.y) / s, (z.x + x.z) / s};
    } else if (y.y > z.z) {
        const double s = std::sqrt(1.0 + y.y - x.x - z.z) * 2.0;
        q = {(z.x - x.z) / s, (y.x + x.y) / s, 0.25 * s, (z.y + y.z) / s};
    } else {
        const double s = std::sqrt(1.0 + z.z - x.x - y.y) * 2.0;
        q = {(x.y - y.x) / s, (z.x + x.z) / s, (z.y + y.z) / s, 0.25 * s};
    }
    return sim::normalized(q);
}

// A scratch library of one weapon: test_round with the fuze keys above. A
// scratch directory claimed by create_directory (atomic, so never another
// process's), removed once the library has read it.
std::unique_ptr<wp::WeaponLibrary> scratch_library() {
    namespace fs = std::filesystem;
    const std::vector<std::pair<std::string, std::string>> edits = {
        {"reference_area", "1e-6"}, {"trigger_radius", "8"},    {"delay_gain", "4"},
        {"damage_radius", "12"},    {"damage_at_centre", "10"}, {"falloff_shape", "2"},
        {"damage_scatter", "0"},    {"arm_time", "0"},          {"arm_distance", "0"}};
    fs::path root;
    std::error_code ec;
    bool claimed = false;
    for (int attempt = 0; attempt < 64 && !claimed; ++attempt) {
        root = fs::temp_directory_path() / ("viper_proximity_golden_" + std::to_string(attempt));
        claimed = fs::create_directory(root, ec);
        if (!claimed && ec != std::errc::file_exists) {
            break;
        }
    }
    if (!claimed) {
        return nullptr;
    }
    const fs::path data = fs::path(VIPER_DATA_DIR) / "weapons";
    fs::copy(data / "test_round", root / "prox", fs::copy_options::recursive);
    std::ifstream in(root / "prox" / "weapon.csv");
    std::stringstream ss;
    ss << in.rdbuf();
    std::string text = ss.str();
    in.close();
    bool ok = true;
    for (const auto& [key, value] : edits) {
        const std::size_t at = text.find("\n" + key + ",");
        if (at == std::string::npos) {
            ok = false;
            continue;
        }
        const std::size_t from = at + 2 + key.size();
        text.replace(from, text.find(',', from) - from, value);
    }
    {
        // "fuze,0,impact": the kind word is the third column.
        const std::size_t at = text.find("\nfuze,");
        if (at == std::string::npos) {
            ok = false;
        } else {
            const std::size_t word = text.find(',', at + 6) + 1;
            text.replace(word, text.find(',', word) - word, "proximity");
        }
    }
    std::ofstream(root / "prox" / "weapon.csv", std::ios::binary) << text;
    std::unique_ptr<wp::WeaponLibrary> lib;
    if (ok) {
        lib = std::make_unique<wp::WeaponLibrary>(root);
    }
    fs::remove_all(root, ec);
    return lib;
}

struct Frame {
    sim::geo::NedFrame ned;
    sim::Vec3 origin;
    Frame()
        : ned(sim::geo::ned_frame(sim::radians(kLatDeg * kDeg), sim::radians(kLonDeg * kDeg))),
          origin(sim::geo::to_ecef({sim::radians(kLatDeg * kDeg), sim::radians(kLonDeg * kDeg),
                                    sim::metres(kHeight)})) {}
    [[nodiscard]] sim::Vec3 attitude_axes_z(const sim::Vec3& x) const {
        return sim::normalized(ned.down - x * sim::dot(ned.down, x));
    }
};

struct Row {
    const char* outcome = "none";
    double burst_m = -1.0;
    std::uint64_t burst_ticks = 0;
    double damage = 0.0;
};

struct Scene {
    sim::World world{21};
    wd::Environment env;
    std::unique_ptr<wp::MunitionSystem> munitions;
    std::unique_ptr<wp::FuzeSystem> fuze;
    sim::SimId round;
    sim::SimId target;

    Scene(const wp::WeaponLibrary& lib, bool with_fuze) {
        sim::register_engine_components(world.ecs());
        wd::register_components(world.ecs());
        wp::register_components(world.ecs());
        // The mover first: it runs ahead of the dynamics and the fuze, as the
        // flight does in the session.
        world.add_system(sim::RateGroup::Physics, "golden.mover", [](sim::World& w) {
            w.ecs().each<wd::Kinematics, wd::Health>(
                [](sim::Entity, wd::Kinematics& k, wd::Health&) {
                    k.ecef += k.velocity * sim::kTickSeconds;
                });
        });
        munitions = std::make_unique<wp::MunitionSystem>(world, env, lib);
        if (with_fuze) {
            fuze = std::make_unique<wp::FuzeSystem>(world, env, lib, *munitions);
        }
    }

    void spawn_round(const wp::WeaponLibrary& lib, const Frame& f, const sim::Vec3& velocity) {
        const sim::Vec3 x = sim::normalized(velocity);
        const sim::Vec3 z = f.attitude_axes_z(x);
        wp::LaunchState ls;
        ls.ecef = f.origin;
        ls.velocity = velocity;
        ls.attitude = quat_from_axes(x, sim::cross(z, x), z);
        ls.side = 1;
        round = world.ecs().sim_id(wp::spawn_munition(world, lib, 0, ls));
    }

    void spawn_target(const sim::Vec3& pos, const sim::Vec3& velocity) {
        const sim::Entity e = world.ecs().create<wd::Kinematics, wd::Signature, wd::Health>();
        world.ecs().get<wd::Kinematics>(e).ecef = pos;
        world.ecs().get<wd::Kinematics>(e).velocity = velocity;
        wd::Signature& sig = world.ecs().get<wd::Signature>(e);
        sig.size = kTargetSize;
        sig.category = wd::category::kAir;
        sig.hardness = 0;
        world.ecs().get<wd::Health>(e).value = 1000.0;
        target = world.ecs().sim_id(e);
    }
};

// The round's velocity and the target's, for a closing speed and an aspect.
// The relative velocity (round - target) is V due north in all three.
void velocities(const Frame& f, double closing, Aspect aspect, sim::Vec3& round_v,
                sim::Vec3& target_v) {
    const sim::Vec3 rel = f.ned.north * closing;
    switch (aspect) {
        case Aspect::HeadOn: target_v = f.ned.north * -kTargetSpeed; break;
        case Aspect::Beam: target_v = f.ned.east * kTargetSpeed; break;
        case Aspect::Tail: target_v = f.ned.north * kTargetSpeed; break;
    }
    round_v = target_v + rel;
}

Row fly(const wp::WeaponLibrary& lib, const Frame& f, double pass, double closing, Aspect aspect) {
    sim::Vec3 round_v;
    sim::Vec3 target_v;
    velocities(f, closing, aspect, round_v, target_v);

    // The round's path with no target: where it is after kMeetTicks steps.
    sim::Vec3 meet;
    {
        Scene probe(lib, false);
        probe.spawn_round(lib, f, round_v);
        for (int i = 0; i < kMeetTicks; ++i) {
            probe.world.step();
        }
        meet = probe.world.ecs().get<wd::Kinematics>(probe.world.ecs().find(probe.round)).ecef;
    }

    Scene s(lib, true);
    s.spawn_round(lib, f, round_v);
    // After kMeetTicks steps the target (moving straight at its velocity) is
    // `pass` east of the round's probe position.
    s.spawn_target(meet + f.ned.east * pass - target_v * (kMeetTicks * sim::kTickSeconds),
                   target_v);

    Row row;
    for (int i = 1; i <= kRunTicks; ++i) {
        s.world.step();
        const wp::MunitionBody& b =
            s.world.ecs().get<wp::MunitionBody>(s.world.ecs().find(s.round));
        if (b.phase == wp::phase::kDead) {
            row.burst_ticks = static_cast<std::uint64_t>(i);
            break;
        }
    }
    const wp::DamageLog* log = wp::damage_log(s.world);
    if (row.burst_ticks != 0 && log != nullptr && log->size() == 1) {
        const wp::DamageRecord r = log->at(0);
        row.outcome = r.event.direct ? "direct" : "proximity";
        row.burst_m = r.event.distance;
        row.damage = r.amount;
    } else {
        row.burst_ticks = 0;  // nothing burst (or something unexpected: the check sees it)
    }
    return row;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: viper_proximity_regression OUT.csv\n");
        return 2;
    }
    const std::unique_ptr<wp::WeaponLibrary> lib = scratch_library();
    if (!lib || lib->size() != 1 || (*lib)[0].fuze.kind != wp::FuzeKind::Proximity ||
        (*lib)[0].fuze.damage_scatter != 0.0) {
        std::fprintf(stderr, "the scratch proximity weapon could not be built\n");
        return 2;
    }
    const Frame frame;

    std::FILE* out = std::fopen(argv[1], "wb");
    if (!out) {
        return 2;
    }
    std::fprintf(out, "ratio,pass_m,closing,aspect,outcome,burst_m,burst_ticks,damage\n");
    std::size_t rows = 0;
    for (const double ratio : kRatios) {
        for (const double closing : kClosing) {
            for (const Aspect aspect : kAspects) {
                const double pass = ratio * kTriggerRadius;
                const Row r = fly(*lib, frame, pass, closing, aspect);
                std::fprintf(out, "%.2f,%.4f,%.0f,%s,%s,%.6f,%llu,%.8f\n", ratio, pass, closing,
                             aspect_name(aspect), r.outcome, r.burst_m,
                             static_cast<unsigned long long>(r.burst_ticks), r.damage);
                ++rows;
            }
        }
    }
    if (std::fclose(out) != 0) {
        return 2;
    }
    std::printf("proximity regression: %zu passes of the proximity round flown\n", rows);
    return 0;
}
