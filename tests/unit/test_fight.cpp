// The fight scenario (crude-fight slice S10b): the player's F-16 with its
// radar on and a bandit ahead; the radar finds and locks the bandit; the
// ACMI radar points at it; fights replay identically. Plus the W-gate P4
// seam tests: the radar lock feeding launcher support and the rail seeker
// against the live bandit (DR-74, DR-75, review 176 S1).
#include "test_harness.hpp"

#include <viper/fight/fight.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/weapons/munition.hpp>

#include <array>
#include <cmath>
#include <filesystem>
#include <memory>
#include <optional>
#include <vector>

namespace sim = viper::sim;
namespace fl = viper::flight;
namespace av = viper::avionics;
namespace fi = viper::fight;
namespace wp = viper::weapons;
namespace fm = viper::fm;
namespace world = viper::world;

namespace {

struct FightWorld {
    std::unique_ptr<sim::World> world;
    std::unique_ptr<viper::session::Session> session;
    fl::Flight* flight = nullptr;
    std::unique_ptr<fi::Fight> fight;

    explicit FightWorld(bool populate = true, const fi::Setup& setup = {},
                        const std::array<fm::Store, fm::kStations>& loadout = {}) {
        world = std::make_unique<sim::World>(5);
        session = std::make_unique<viper::session::Session>(
            *world, std::filesystem::path{VIPER_DATA_DIR}, nullptr);
        flight = &session->flight;
        fight = std::make_unique<fi::Fight>(*world, *flight, std::filesystem::path{VIPER_DATA_DIR});
        if (populate) {
            fl::Spawn s;
            s.lat_deg = 36.75;
            s.lon_deg = -115.45;
            s.heading_deg = 0.0;
            s.elevation = 1000.0;
            s.altitude = 6096.0;
            s.tas = 206.0;  // 400 kt
            s.loadout = loadout;
            flight->populate(*world, s);
            CHECK(fight->populate(*world, setup));
        }
    }

    [[nodiscard]] sim::SimId jet() const { return fight->player(*world); }
    [[nodiscard]] av::RadarView radar() const { return fight->radar().view(*world, jet()); }

    void run(double seconds) {
        world->run_until(world->tick() + static_cast<sim::Tick>(seconds * sim::kBaseRateHz));
    }
};

std::vector<sim::VehicleState> bandits(const FightWorld& f) {
    std::vector<sim::VehicleState> out;
    for (const sim::VehicleState& v : f.flight->vehicles().states(*f.world)) {
        if (v.kind == fl::kind::kBandit) {
            out.push_back(v);
        }
    }
    return out;
}

// The radar finds the bandit and TMS-up locks it (the fight test's path):
// run up to 60 s for the first contact, designate it, then let the acquire
// finish. True once the mode is Track.
bool lock_bandit(FightWorld& f) {
    for (int i = 0; i < 600; ++i) {  // up to 60 s
        f.run(0.1);
        if (!f.radar().contacts.empty()) {
            const av::RadarView v = f.radar();
            (void)f.world->submit({f.world->tick(), av::command::kRadar,
                                   av::radar_setting::kDesignate,
                                   av::radar::pack_cursor(v.contacts[0].range, v.contacts[0].az)});
            break;
        }
    }
    f.run(2.0);
    return f.radar().mode == av::RadarMode::Track;
}

// A straight-flying bandit close enough for a fast, certain lock: the seam
// tests are about the geometry of the lock, not about the fight AI.
fi::Setup seam_setup() {
    fi::Setup setup;
    setup.range_nm = 15.0;
    setup.behaviour = fl::BanditBehaviour::Straight;
    return setup;
}

}  // namespace

VIPER_TEST("fight: the bandit starts ahead at the set range, coming at the jet") {
    FightWorld f;
    const std::vector<sim::VehicleState> b = bandits(f);
    CHECK(b.size() == 1);
    CHECK(f.jet().valid());
    if (b.size() != 1) {
        return;
    }
    sim::Vec3 jet_pos{};
    for (const sim::VehicleState& v : f.flight->vehicles().states(*f.world)) {
        if (v.id == f.jet()) {
            jet_pos = v.ecef;
        }
    }
    const sim::Vec3 rel = b[0].ecef - jet_pos;
    CHECK(std::abs(sim::norm(rel) - 25.0 * 1852.0) < 300.0);
    CHECK(sim::dot(sim::normalized(b[0].velocity), sim::normalized(rel)) < -0.99);
    CHECK(f.radar().mode == av::RadarMode::Search);
}

VIPER_TEST("fight: the radar finds the bandit, locks it, and ACMI names it") {
    FightWorld f;
    bool found = false;
    for (int i = 0; i < 600 && !found; ++i) {  // up to 60 s
        f.run(0.1);
        found = !f.radar().contacts.empty();
    }
    CHECK(found);
    if (!found) {
        return;
    }
    const av::RadarView v = f.radar();
    CHECK(f.world->submit({f.world->tick(), av::command::kRadar, av::radar_setting::kDesignate,
                           av::radar::pack_cursor(v.contacts[0].range, v.contacts[0].az)}));
    f.run(2.0);
    CHECK(f.radar().mode == av::RadarMode::Track);
    const fl::AcmiRadar a = f.fight->acmi_radar(*f.world);
    CHECK(a.locked);
    const std::vector<sim::VehicleState> b = bandits(f);
    CHECK(b.size() == 1 && a.locked_object == b[0].id.value);
}

VIPER_TEST("fight: no player jet, no fight") {
    FightWorld f{false};
    CHECK(!f.fight->populate(*f.world));
}

// DR-75 (review 176 S3): with the bandit seam-compatible, a radar lock plus
// KESTREL selected lets update_rail_seeker take its designation path — the
// head slaves to the designation and keeps priority over the self-acquisition
// scan. The scan-side counterparts (no designation: the scan runs; a stronger
// undesignated source: the designation still wins) are pinned in
// test_stores.cpp; this is the live path the decision describes.
VIPER_TEST("fight: the radar lock slaved the KESTREL rail seeker to the bandit") {
    std::array<fm::Store, fm::kStations> loadout{};
    loadout[1] = fm::Store::kKestrel;  // station 2, as the stores tests
    FightWorld f(true, seam_setup(), loadout);
    CHECK(lock_bandit(f));
    if (f.radar().mode != av::RadarMode::Track) {
        return;
    }
    const std::vector<sim::VehicleState> b = bandits(f);
    CHECK(b.size() == 1);
    if (b.size() != 1) {
        return;
    }
    // Armed, KESTREL selected: the head is alive and slaved to the lock. The
    // scan cannot be what put the bandit there: at this range its heat is far
    // below the IR sensitivity, so a head that ran the scan would show no
    // target at all — the designation owns it, lockable or not.
    CHECK(f.world->submit({f.world->tick(), fl::command::kMasterArm, 0, 1.0}));
    CHECK(f.world->submit({f.world->tick(), fl::command::kSelectStation, 1, 0.0}));
    f.run(0.1);  // a full Systems period: the head refreshes on it
    const fl::RailSeeker& rs = f.flight->rail_seeker();
    CHECK(rs.alive);
    CHECK(rs.target == b[0].id);
    CHECK(rs.signal > 0.0);  // it evaluates the designation...
    CHECK(!rs.locked);       // ...but 15 nm is far beyond the IR lock range
    // TMS down: the lock is over and the designation cleared — the head falls
    // back to the scan, which finds nothing lockable at this range.
    CHECK(f.world->submit(
        {f.world->tick(), av::command::kRadar, av::radar_setting::kBreakLock, 0.0}));
    f.run(0.1);
    CHECK(f.radar().mode == av::RadarMode::Search);
    const fl::RailSeeker& after = f.flight->rail_seeker();
    CHECK(!after.target.valid());
    CHECK(after.signal == 0.0);
}

// Review 176 S1: the seam end to end — the real radar's lock, the real
// LauncherSupportSystem and a launched round. The target is the live bandit:
// the configuration S1 found broken (support rejected the lock every tick,
// because the bandit carried no world components) is now the tested path.
// The assertion the review asked for: the aim point appears while supported
// and stops on kBreakLock.
VIPER_TEST("fight: the radar lock supports the launched round, and stops on TMS down") {
    FightWorld f(true, seam_setup());
    CHECK(lock_bandit(f));
    if (f.radar().mode != av::RadarMode::Track) {
        return;
    }
    const std::vector<sim::VehicleState> b = bandits(f);
    CHECK(b.size() == 1);
    if (b.size() != 1) {
        return;
    }
    // Launch a test round at the locked bandit, from the jet's state: the
    // launcher is the jet, the intended target the bandit (what the radar's
    // Designation names).
    const sim::SimId jet = f.jet();
    CHECK(jet.valid());
    sim::Vec3 jet_pos{};
    sim::Vec3 jet_vel{};
    sim::Quat jet_att{};
    for (const sim::VehicleState& s : f.flight->vehicles().states(*f.world)) {
        if (s.id == jet) {
            jet_pos = s.ecef;
            jet_vel = s.velocity;
            jet_att = s.attitude;
        }
    }
    const std::optional<std::uint16_t> type = f.session->library.find("test_missile");
    CHECK(type.has_value());
    if (!type.has_value()) {
        return;
    }
    wp::LaunchState ls;
    ls.ecef = jet_pos;
    ls.velocity = jet_vel;
    ls.attitude = jet_att;
    ls.launcher = jet;
    ls.target = b[0].id;
    const sim::SimId munition = f.world->ecs().sim_id(
        wp::spawn_munition(*f.world, f.session->library, type.value_or(0), ls, nullptr));
    // Re-fetched by id at every read: a new entity may have moved the chunk
    // storage (the stores tests carry the same caution).
    const auto guidance = [&]() -> const wp::MunitionGuidance& {
        return f.world->ecs().get<wp::MunitionGuidance>(f.world->ecs().find(munition));
    };
    // The first support refresh: the aim point appears. It is the
    // designation's point — up to one support interval (0.5 s) old when read,
    // so within the bandit's travel over that long — not the launch point.
    f.run(1.0);
    const sim::Vec3 aim1 = guidance().aim_point;
    CHECK(sim::norm_squared(aim1) > 0.0);
    world::Designation* des = nullptr;
    f.world->ecs().each<fl::StoresControl, world::Designation>(
        [&](sim::Entity, fl::StoresControl&, world::Designation& d) { des = &d; });
    CHECK(des != nullptr);
    if (des == nullptr) {
        return;
    }
    CHECK(des->kind == world::designation::kTrack);
    CHECK(des->target == b[0].id);
    CHECK(sim::norm(aim1 - des->point_ecef) < 200.0);
    // It keeps refreshing while the lock holds: the bandit moves, the
    // designation point moves with it.
    f.run(1.0);
    const sim::Vec3 aim2 = guidance().aim_point;
    CHECK(aim2 != aim1);
    // TMS down: the lock is over, the designation cleared — the refresh
    // stops where it stood.
    CHECK(f.world->submit(
        {f.world->tick(), av::command::kRadar, av::radar_setting::kBreakLock, 0.0}));
    f.run(0.5);  // the command lands; at most one last refresh before it does
    const std::uint32_t frozen_tick = guidance().last_support_tick;
    const sim::Vec3 frozen_aim = guidance().aim_point;
    f.run(2.0);  // four support intervals with no lock
    CHECK(f.radar().mode == av::RadarMode::Search);
    CHECK(guidance().last_support_tick == frozen_tick);
    CHECK(guidance().aim_point == frozen_aim);
}

VIPER_TEST("fight: snapshots carry the fight; runs stay identical") {
    FightWorld a;
    a.run(20.0);
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(*a.world);
    FightWorld b{false};
    CHECK(sim::load_snapshot(*b.world, bytes).ok);
    CHECK(b.world->state_hash() == a.world->state_hash());
    a.run(40.0);
    b.run(40.0);
    CHECK(b.world->state_hash() == a.world->state_hash());
    FightWorld c;
    c.run(60.0);
    CHECK(c.world->state_hash() == a.world->state_hash());
}
