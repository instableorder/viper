// The fight scenario (crude-fight slice S10b): the player's F-16 with its
// radar on and a bandit ahead; the radar finds and locks the bandit; the
// ACMI radar points at it; fights replay identically.
#include "test_harness.hpp"

#include <viper/fight/fight.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>

#include <cmath>
#include <filesystem>
#include <memory>
#include <vector>

namespace sim = viper::sim;
namespace fl = viper::flight;
namespace av = viper::avionics;
namespace fi = viper::fight;

namespace {

struct FightWorld {
    std::unique_ptr<sim::World> world;
    std::unique_ptr<viper::session::Session> session;
    fl::Flight* flight = nullptr;
    std::unique_ptr<fi::Fight> fight;

    explicit FightWorld(bool populate = true, const fi::Setup& setup = {}) {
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
