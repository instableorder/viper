// The vehicle interface (engine/sim/vehicle.hpp) with a toy vehicle type,
// and the F-16 on it (game/flight).
#include "test_harness.hpp"

#include <viper/flight/flight.hpp>
#include <viper/session/session.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/vehicle.hpp>
#include <viper/sim/world.hpp>

#include <array>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace sim = viper::sim;
namespace flight = viper::flight;
namespace session = viper::session;

namespace {

// A ball that moves along ECEF x at a commanded speed.
struct Ball {
    static constexpr sim::ComponentId kComponentId = 40;
    static constexpr std::string_view kComponentName = "test.Ball";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;

    double x = 0.0;
    double speed = 0.0;

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("x", s.x);
        v("speed", s.speed);
    }
};

constexpr sim::CommandType kSetSpeed = sim::kFirstGameCommand + 500;
constexpr std::array<sim::CommandType, 1> kBallCommands{kSetSpeed};

class BallType final : public sim::VehicleType {
public:
    BallType(sim::World& world, std::string* log) : log_(log) {
        world.ecs().register_component<Ball>();
    }
    [[nodiscard]] std::string_view name() const noexcept override { return "ball"; }
    [[nodiscard]] std::span<const sim::CommandType> command_types() const noexcept override {
        return kBallCommands;
    }
    void control(sim::World& world, const sim::Command& c) override {
        world.ecs().each<Ball>([&](sim::Entity, Ball& b) { b.speed = c.value; });
        *log_ += 'c';
    }
    void step(sim::World& world) override {
        world.ecs().each<Ball>([](sim::Entity, Ball& b) { b.x += b.speed * sim::kTickSeconds; });
        *log_ += 'b';
    }
    void restore(sim::World&) override {
        ++restores;
        *log_ += 'r';
    }
    void collect(const sim::World& world, std::vector<sim::VehicleState>& out) const override {
        const sim::Ecs& ecs = world.ecs();
        ecs.each_chunk<Ball>([&](std::uint32_t n, const sim::Entity* es, const Ball* rows) {
            for (std::uint32_t i = 0; i < n; ++i) {
                out.push_back(
                    {ecs.sim_id(es[i]), 7, {rows[i].x, 0.0, 0.0}, {rows[i].speed, 0.0, 0.0}, {}});
            }
        });
    }
    int restores = 0;

private:
    std::string* log_;
};

// A second type that only logs its steps.
class Marker final : public sim::VehicleType {
public:
    explicit Marker(std::string* log) : log_(log) {}
    [[nodiscard]] std::string_view name() const noexcept override { return "marker"; }
    void step(sim::World&) override { *log_ += 'm'; }
    void collect(const sim::World&, std::vector<sim::VehicleState>&) const override {}

private:
    std::string* log_;
};

struct BallWorld {
    std::string log;
    std::unique_ptr<sim::World> world = std::make_unique<sim::World>(42);
    std::unique_ptr<sim::Vehicles> vehicles = std::make_unique<sim::Vehicles>(*world);
    BallType& balls = vehicles->add(std::make_unique<BallType>(*world, &log));
    Marker& marker = vehicles->add(std::make_unique<Marker>(&log));
};

}  // namespace

VIPER_TEST("vehicles: commands in, types step in order, states out sorted by SimId") {
    BallWorld b;
    sim::World& w = *b.world;
    for (int i = 0; i < 3; ++i) {
        (void)w.ecs().create<Ball>();
    }
    CHECK(b.vehicles->type_count() == 2);
    CHECK(b.vehicles->type(0).name() == "ball");
    CHECK(w.submit({0, kSetSpeed, 0, 100.0}));
    w.run_until(400);
    // The command applies before the first physics step; ball, then marker.
    CHECK(b.log.substr(0, 5) == "cbmbm");
    const std::vector<sim::VehicleState> s = b.vehicles->states(w);
    CHECK(s.size() == 3);
    for (std::size_t i = 0; i + 1 < s.size(); ++i) {
        CHECK(s[i].id.value < s[i + 1].id.value);
    }
    CHECK(s[0].kind == 7);
    CHECK(s[0].ecef.x > 99.99 && s[0].ecef.x < 100.01);  // one second at 100 m/s
}

VIPER_TEST("vehicles: restore runs after a snapshot load and the hash carries over") {
    BallWorld a;
    (void)a.world->ecs().create<Ball>();
    CHECK(a.world->submit({0, kSetSpeed, 0, 3.0}));
    a.world->run_until(1000);
    const std::vector<std::uint8_t> bytes = sim::save_snapshot(*a.world);

    BallWorld b;
    CHECK(sim::load_snapshot(*b.world, bytes).ok);
    CHECK(b.balls.restores == 1);
    CHECK(b.world->state_hash() == a.world->state_hash());
    a.world->run_until(2000);
    b.world->run_until(2000);
    CHECK(b.world->state_hash() == a.world->state_hash());
}

VIPER_TEST("vehicles: the F-16 is the flight world's one vehicle type") {
    sim::World w{1};
    session::Session f_session{w, std::filesystem::path(VIPER_DATA_DIR), nullptr};
    flight::Flight& f = f_session.flight;
    CHECK(f.vehicles().type_count() == 1);
    CHECK(f.vehicles().type(0).name() == "f16");
    f.populate(w);
    w.run_until(40);
    const std::vector<sim::VehicleState> s = f.vehicles().states(w);
    CHECK(s.size() == 1);
    CHECK(s[0].kind == flight::kind::kF16);
    const std::vector<sim::Entity> jets = w.ecs().entities(sim::mask_of<flight::FmState>());
    CHECK(jets.size() == 1);
    CHECK(s[0].id.value == w.ecs().sim_id(jets[0]).value);
    const std::vector<sim::EntityPose> poses = f.entities(w);
    CHECK(poses.size() == 1);
    CHECK(poses[0].id == s[0].id.value);
    CHECK(poses[0].ecef.x == f.view(w).ecef.x);
    // One F-16 per world for now: a second one is refused.
    f.populate(w);
    CHECK(w.ecs().entities(sim::mask_of<flight::FmState>()).size() == 1);
    CHECK(w.ecs().alive_count() == 3);  // the jet, the clock and the weapons data
}
