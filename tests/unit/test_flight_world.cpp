// One world, many flights (viper/fight/flight_world.hpp, apps/viper/flights.hpp):
// a start is loaded over whatever flew before, and from there everything is the
// same, bit for bit, as in a world that has never seen another flight.
#include "flights.hpp"
#include "test_harness.hpp"

#include <viper/ai/pilot.hpp>
#include <viper/ai/radio.hpp>
#include <viper/avionics/navigation.hpp>
#include <viper/avionics/radar.hpp>
#include <viper/fight/fight.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/flight/flight.hpp>
#include <viper/flight/route_check.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/replay.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/world.hpp>
#include <viper/terrain/service.hpp>
#include <viper/terrain/theatre.hpp>
#include <viper/world/components.hpp>
#include <viper/world/decoys.hpp>
#include <viper/world/ids.hpp>
#include <viper/world/runway.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace sim = viper::sim;
namespace fl = viper::flight;
namespace fi = viper::fight;
namespace fm = viper::fm;
namespace av = viper::avionics;
namespace fs = std::filesystem;
using viper::app::Flights;

namespace {

// MERLIN launches test_round here: with the shipped data it launches nothing.
constexpr std::array<fl::StoreWeapon, 1> kReplace{{{fm::Store::kMerlin, "test_round"}}};

struct Game {
    sim::World world{99};
    fi::FlightWorld flying;

    explicit Game(const sim::Ground* ground = nullptr)
        : flying(world, fs::path{VIPER_DATA_DIR}, ground, kReplace) {}

    [[nodiscard]] bool load(const std::vector<std::uint8_t>& state) {
        return flying.session.load_snapshot(world, state).ok;
    }

    // Moves the stick now and then, so that a flight has commands of its own.
    void fly(std::uint32_t seconds, Flights* flights = nullptr) {
        for (std::uint32_t i = 0; i < seconds * sim::kBaseRateHz; ++i) {
            if (i % 100 == 0) {
                const double pull = 0.1 * static_cast<double>(i / 100 % 5);
                (void)world.submit({world.tick(), fl::command::kAxis, fl::axis::kPitch, pull});
                (void)world.submit({world.tick(), fl::command::kAxis, fl::axis::kThrottle, 0.77});
            }
            world.step();
            if (flights != nullptr) {
                flights->sample(flying.session.flight.view(world));
            }
        }
    }

    [[nodiscard]] std::ptrdiff_t count(std::uint32_t from_kind, std::uint32_t to_kind) const {
        const std::vector<sim::EntityPose> all = flying.session.entities(world);
        return std::ranges::count_if(all, [&](const sim::EntityPose& e) {
            return e.kind >= from_kind && e.kind <= to_kind;
        });
    }
};

fi::Start on_the_runway(const viper::terrain::EnvironmentService* ground = nullptr) {
    fi::Start start;
    start.seed = 20261215;
    if (ground != nullptr) {
        const sim::Angle latitude = sim::degrees(start.spawn.lat_deg);
        const sim::Angle longitude = sim::degrees(start.spawn.lon_deg);
        start.spawn.elevation = ground->height(latitude, longitude);
        start.geoid_undulation = ground->geoid_undulation(latitude, longitude);
    }
    return start;
}

// With another wind and sea level than the runway's, so that a value left
// behind shows.
fi::Start intercept() {
    fi::Start start;
    start.seed = 7;
    start.geoid_undulation = -28.0;
    start.spawn.lat_deg = 36.75;
    start.spawn.lon_deg = -115.45;
    start.spawn.heading_deg = 0.0;
    start.spawn.altitude = 6096.0;
    start.spawn.tas = 206.0;
    start.spawn.wind_from_deg = 230.0;
    start.spawn.wind_kt = 25.0;
    start.spawn.loadout[1] = fm::Store::kMerlin;
    start.spawn.loadout[7] = fm::Store::kMerlin;
    start.bandit = fi::Setup{};
    return start;
}

std::vector<std::uint8_t> state_of(const fi::Start& start, const sim::Ground* ground = nullptr) {
    return fi::start_state(start, fs::path{VIPER_DATA_DIR}, ground);
}

// A state saved now goes on as this flight does.
void check_goes_on_the_same(Game& game) {
    Game saved;
    CHECK(saved.load(sim::save_snapshot(game.world)));
    game.fly(5);
    saved.fly(5);
    CHECK(saved.world.state_hash() == game.world.state_hash());
}

void check_start_over_another_flight(const viper::terrain::EnvironmentService* ground) {
    const std::vector<std::uint8_t> runway = state_of(on_the_runway(ground), ground);
    const std::vector<std::uint8_t> air = state_of(intercept(), ground);

    Game fresh(ground);
    CHECK(fresh.load(air));
    fresh.fly(10);

    Game used(ground);
    CHECK(used.load(runway));
    used.fly(5);
    CHECK(used.load(air));
    // Leave a mess behind: a round and flares in the air, commands for later, a changed tunable.
    const auto submit = [&](double seconds, sim::CommandType type, std::uint32_t target) {
        CHECK(used.world.submit(
            {used.world.tick() + static_cast<sim::Tick>(seconds * sim::kBaseRateHz), type, target,
             1.0}));
    };
    submit(0.0, fl::command::kMasterArm, 0);
    submit(0.0, fl::command::kSelectStation, 1);
    submit(4.0, fl::command::kRelease, 1);
    submit(3.0, fl::command::kDispense, viper::world::decoy::kFlare);
    submit(3.5, fl::command::kDispense, viper::world::decoy::kFlare);
    submit(60.0, fl::command::kDispense, viper::world::decoy::kFlare);
    used.world.tunables().set(0, 1.0);
    used.fly(5);
    CHECK(used.count(viper::world::kind::kMunitionBase, ~0U) == 1);
    CHECK(used.count(viper::world::kind::kFlare, viper::world::kind::kFlare) > 0);
    CHECK(used.world.state_hash() != fresh.world.state_hash());

    CHECK(used.load(air));
    used.fly(10);
    CHECK(used.world.state_hash() == fresh.world.state_hash());
}

// A directory of its own: two build trees may run the tests at the same time.
struct ScratchDir {
    fs::path path;

    ScratchDir() {
        int n = 0;
        do {
            path = fs::temp_directory_path() / std::format("viper_test_flights_{}", n++);
        } while (!fs::create_directory(path));
    }
    ScratchDir(const ScratchDir&) = delete;
    ScratchDir& operator=(const ScratchDir&) = delete;
    ScratchDir(ScratchDir&&) = delete;
    ScratchDir& operator=(ScratchDir&&) = delete;
    ~ScratchDir() {
        std::error_code ignored;
        fs::remove_all(path, ignored);
    }
};

bool has(const std::string& text, const char* part) {
    return text.find(part) != std::string::npos;
}

std::string text_of(const fs::path& file) {
    std::ostringstream text;
    text << std::ifstream{file}.rdbuf();
    return text.str();
}

}  // namespace

VIPER_TEST("flight world: a start over another flight flies like one in a new world") {
    check_start_over_another_flight(nullptr);
}

VIPER_TEST("flight world: the same over terrain") {
    viper::terrain::Theatre theatre;
    std::string error;
    CHECK(theatre.open(fs::path{VIPER_DATA_DIR} / "terrain" / "nellis-test", error));
    const viper::terrain::EnvironmentService ground{theatre};
    check_start_over_another_flight(&ground);
}

// The state hash does not cover what the jet's view shows but nobody saves.
VIPER_TEST("flight world: after a load the view shows nothing of the last flight") {
    Game selected;  // a store with a predicted impact, in the intercept's wind
    CHECK(selected.load(state_of(intercept())));
    CHECK(selected.world.submit({selected.world.tick(), fl::command::kSelectStation, 1, 1.0}));
    selected.fly(1);
    const std::vector<std::uint8_t> state = sim::save_snapshot(selected.world);

    Game fresh;
    CHECK(fresh.load(state));
    const fl::JetView want = fresh.flying.session.flight.view(fresh.world);
    CHECK(want.impact_valid);

    Game used;
    fi::Start stormy = on_the_runway();
    stormy.spawn.wind_from_deg = 90.0;
    stormy.spawn.wind_kt = 60.0;
    CHECK(used.load(state_of(stormy)));
    used.world.ecs().each<fl::PilotControls, viper::world::Health>(
        [](sim::Entity, const fl::PilotControls&, viper::world::Health& h) { h.dead = 1; });
    used.fly(1);
    CHECK(used.flying.session.flight.view(used.world).dead);
    CHECK(used.load(state));
    const fl::JetView view = used.flying.session.flight.view(used.world);
    CHECK(!view.dead);
    CHECK(view.impact_valid);
    CHECK(view.impact_point == want.impact_point);
}

VIPER_TEST("flight world: a start brings its seed, air, stores, radar and bandit") {
    Game game;
    const fm::Atmosphere& air = game.flying.session.environment.atmosphere();
    const auto radar = [&] {
        return game.flying.fight.radar().view(game.world, game.flying.fight.player(game.world));
    };
    CHECK(game.load(state_of(intercept())));
    CHECK(game.world.seed() == 7);
    CHECK(air.geoid_undulation == -28.0);
    CHECK(sim::norm(air.wind_ned) > 12.0);
    CHECK(game.flying.session.flight.view(game.world).stores[1] == fm::Store::kMerlin);
    CHECK(radar().mode == av::RadarMode::Search);
    CHECK(game.count(fl::kind::kBandit, fl::kind::kBandit) == 1);

    CHECK(game.load(state_of(on_the_runway())));
    CHECK(game.world.seed() == 20261215);
    CHECK(air.geoid_undulation == 0.0);
    CHECK(sim::norm(air.wind_ned) == 0.0);
    CHECK(game.flying.session.flight.view(game.world).stores[1] == fm::Store::kNone);
    CHECK(radar().mode == av::RadarMode::Search);
    CHECK(game.count(fl::kind::kBandit, fl::kind::kBandit) == 0);
}

VIPER_TEST("flight world: wingmen begin in a wedge, 2 on the left, 3 on the right, 4 follows 3") {
    fi::Start start = intercept();
    start.spawn.heading_deg = 90.0;
    start.wingmen = 3;
    Game game;
    CHECK(game.load(state_of(start)));
    CHECK(game.count(fl::kind::kF16, fl::kind::kF16) == 4);
    const auto& ecs = game.world.ecs();
    const auto motion = [&](sim::Entity e) { return ecs.get<viper::world::Kinematics>(e); };
    const sim::SimId player = game.flying.session.flight.player();
    const viper::world::Kinematics lead = motion(ecs.find(player));
    const sim::geo::Geodetic at = sim::geo::to_geodetic(lead.ecef);
    const sim::geo::NedFrame ned = sim::geo::ned_frame(at.latitude, at.longitude);
    constexpr double kAway = 2830.0 * 0.3048;
    const std::array<std::array<double, 2>, 3> places{{{1.0, -1.0}, {1.0, 1.0}, {2.0, 2.0}}};
    const std::vector<sim::Entity> wingmen = ecs.entities(sim::mask_of<viper::ai::Following>());
    CHECK(wingmen.size() == 3);
    for (std::size_t i = 0; i < wingmen.size(); ++i) {
        const sim::Vec3 away = motion(wingmen[i]).ecef - lead.ecef;
        // East is ahead, so south is to the right.
        CHECK(std::abs(sim::dot(away, ned.east) + kAway * places[i][0]) < 3.0);
        CHECK(std::abs(sim::dot(away, ned.north) + kAway * places[i][1]) < 3.0);
        CHECK(std::abs(sim::dot(away, ned.down)) < 3.0);
        CHECK(sim::norm(motion(wingmen[i]).velocity - lead.velocity) < 1.0);
        const sim::SimId whom = ecs.get<viper::ai::Following>(wingmen[i]).lead;
        CHECK(whom == (i < 2 ? player : ecs.sim_id(wingmen[1])));
    }
}

VIPER_TEST(
    "flight world: without the player number 3 leads to the steerpoint he named last, then number "
    "2") {
    fi::Start start = intercept();
    start.wingmen = 3;
    for (int i = 0; i < 4; ++i) {
        viper::mission::Steerpoint s;
        s.lat_deg = 36.75 + 0.5 * i;
        s.lon_deg = -115.45;
        s.altitude_ft = 20000.0;
        start.route.push_back(s);
    }
    // 90 miles in 12 minutes since it began, of which 4 have passed.
    start.flown_s = 240.0;
    start.route[3].time_s =
        static_cast<int>(std::fmod(fl::seconds_of_day(start.spawn) + 480.0, 86'400.0));
    start.steerpoint = 3;

    Game game;
    CHECK(game.load(state_of(start)));
    sim::Ecs& ecs = game.world.ecs();
    using viper::ai::Task;
    const std::vector<sim::Entity> wingmen = ecs.entities(sim::mask_of<viper::ai::Following>());
    CHECK(wingmen.size() == 3);
    const auto tasks = [&] {
        std::array<Task, 3> all{};
        for (std::size_t i = 0; i < all.size(); ++i) {
            all[i] = ecs.get<viper::ai::Pilot>(wingmen[i]).task;
        }
        return all;
    };
    for (const sim::Entity e : wingmen) {
        const av::NavigationState* nav = av::Navigation::of(game.world, ecs.sim_id(e));
        CHECK(nav != nullptr && nav->count == 4 && nav->selected == 2);
        CHECK(nav != nullptr && std::abs(nav->speed_kt[2] - 449.5) < 1.5);
    }
    game.fly(1);
    CHECK(tasks() == (std::array{Task::Follow, Task::Follow, Task::Follow}));
    CHECK(game.world.submit({game.world.tick(), viper::world::command::kSteerpoint,
                             viper::world::command::steerpoint::kNext, 1.0}));
    game.fly(1);
    const auto die = [&](sim::Entity e) { ecs.get<viper::world::Health>(e).dead = 1; };
    die(ecs.find(game.flying.session.flight.player()));
    game.fly(1);
    CHECK(tasks() == (std::array{Task::Follow, Task::Route, Task::Follow}));
    const auto lead_of = [&](std::size_t i) {
        return ecs.get<viper::ai::Following>(wingmen[i]).lead;
    };
    const auto next = [&](std::size_t i) {
        return av::Navigation::of(game.world, ecs.sim_id(wingmen[i]))->selected;
    };
    CHECK(lead_of(0) == ecs.sim_id(wingmen[1]) && lead_of(2) == ecs.sim_id(wingmen[1]));
    CHECK(next(1) == 3);
    check_goes_on_the_same(game);

    die(wingmen[1]);
    game.fly(1);
    CHECK(tasks()[0] == Task::Route && tasks()[2] == Task::Follow);
    CHECK(lead_of(2) == ecs.sim_id(wingmen[0]) && next(0) == 3);
    die(wingmen[0]);  // 4 has nobody left
    game.fly(1);
    CHECK(tasks()[2] == Task::Route && next(2) == 3);

    std::vector<std::string> said;
    for (const viper::ai::Call& call : viper::ai::calls_since(ecs, 0)) {
        said.push_back(viper::ai::text_of(call));
    }
    CHECK(said == (std::vector<std::string>{"1 is down", "3 has the lead", "3 is down",
                                            "2 has the lead", "2 is down"}));
}

VIPER_TEST("flight world: wingmen go on bit for bit from a state saved in flight") {
    fi::Start start = intercept();
    start.wingmen = 3;
    Game game;
    CHECK(game.load(state_of(start)));
    game.fly(5);
    Game saved;
    CHECK(saved.load(sim::save_snapshot(game.world)));
    game.fly(5);
    saved.fly(5);
    CHECK(saved.world.state_hash() == game.world.state_hash());
    // The hash covers only saved fields, so also compare where everybody is.
    const std::vector<sim::EntityPose> want = game.flying.session.entities(game.world);
    const std::vector<sim::EntityPose> got = saved.flying.session.entities(saved.world);
    CHECK(got.size() == want.size());
    for (std::size_t i = 0; i < std::min(got.size(), want.size()); ++i) {
        CHECK(got[i].id == want[i].id && got[i].ecef == want[i].ecef);
    }
}

VIPER_TEST("flight world: a flight with wingmen starts again the same") {
    fi::Start start = intercept();
    start.wingmen = 3;
    Game game;
    CHECK(game.load(state_of(start)));
    game.fly(5);
    Game again;
    CHECK(again.load(state_of(start)));
    again.fly(5);
    CHECK(again.world.state_hash() == game.world.state_hash());
}

namespace {

// On 03L, or `before` metres before it on the final, `height` metres above it.
fi::Start at_nellis(double along, double height = 0.0) {
    const viper::world::RunwayLine line{viper::world::kNellis03L};
    const sim::geo::Geodetic at = sim::geo::to_geodetic(line.ecef_of({along, 0.0}));
    constexpr double kDegPerRad = 57.29577951308232;
    fi::Start start;
    start.seed = 3;
    start.wingmen = 3;
    start.spawn.lat_deg = at.latitude.si() * kDegPerRad;
    start.spawn.lon_deg = at.longitude.si() * kDegPerRad;
    start.spawn.heading_deg = line.heading * kDegPerRad;
    if (height > 0.0) {
        start.spawn.altitude = start.spawn.elevation + height;
        start.spawn.tas = 150.0;
    }
    return start;
}

std::array<viper::ai::Task, 3> tasks_of(const Game& game) {
    std::array<viper::ai::Task, 3> all{};
    const auto& ecs = game.world.ecs();
    const std::vector<sim::Entity> wingmen = ecs.entities(sim::mask_of<viper::ai::Following>());
    for (std::size_t i = 0; i < std::min(all.size(), wingmen.size()); ++i) {
        all[i] = ecs.get<viper::ai::Pilot>(wingmen[i]).task;
    }
    return all;
}

}  // namespace

VIPER_TEST("flight world: wingmen on the runway wait behind the player until he goes") {
    using viper::ai::RunwayPhase;
    using viper::ai::Task;
    Game game;
    CHECK(game.load(state_of(at_nellis(100.0))));
    const auto& ecs = game.world.ecs();
    const std::vector<sim::Entity> wingmen = ecs.entities(sim::mask_of<viper::ai::Following>());
    CHECK(wingmen.size() == 3);
    const viper::world::RunwayLine line{viper::world::kNellis03L};
    const auto at = [&](std::size_t i) {
        return line.where(ecs.get<viper::world::Kinematics>(wingmen[i]).ecef);
    };
    const auto phase = [&](std::size_t i) { return ecs.get<viper::ai::Pilot>(wingmen[i]).phase; };
    game.world.run_until(sim::Tick{5} * sim::kBaseRateHz);
    CHECK(tasks_of(game) == (std::array{Task::TakeOff, Task::TakeOff, Task::TakeOff}));
    CHECK(std::abs(at(0).along - 60.0) < 2.0 && std::abs(at(0).across + 15.0) < 1.0);
    CHECK(std::abs(at(2).along - 20.0) < 2.0 && std::abs(at(2).across - 15.0) < 1.0);

    game.fly(16);  // he rolls
    CHECK(phase(0) == RunwayPhase::Roll && phase(1) == RunwayPhase::Wait);
    check_goes_on_the_same(game);
}

VIPER_TEST("flight world: near the runway wingmen leave a player who lowers the gear, and return") {
    using viper::ai::Task;
    constexpr std::array kFollow{Task::Follow, Task::Follow, Task::Follow};
    constexpr std::array kLand{Task::Land, Task::Land, Task::Land};
    const auto gear = [](Game& game, std::uint32_t handle) {
        CHECK(game.world.submit({game.world.tick(), fl::command::kAction, handle, 1.0}));
    };
    Game near_it;
    CHECK(near_it.load(state_of(at_nellis(-12'000.0, 900.0))));
    near_it.fly(2);
    CHECK(tasks_of(near_it) == kFollow);
    gear(near_it, fl::action::kGearDown);
    near_it.fly(1);
    CHECK(tasks_of(near_it) == kLand);
    check_goes_on_the_same(near_it);
    gear(near_it, fl::action::kGearUp);
    near_it.fly(1);
    CHECK(tasks_of(near_it) == kFollow);

    Game far_away;
    CHECK(far_away.load(state_of(at_nellis(-25'000.0, 900.0))));
    far_away.fly(2);
    gear(far_away, fl::action::kGearDown);
    far_away.fly(1);
    CHECK(tasks_of(far_away) == kFollow);
}

VIPER_TEST("flight world: no wingman is left from the last flight") {
    fi::Start air = intercept();
    air.wingmen = 3;
    Game game;
    CHECK(game.load(state_of(air)));
    game.fly(1);
    CHECK(game.load(state_of(on_the_runway())));
    CHECK(game.count(fl::kind::kF16, fl::kind::kF16) == 1);
    game.fly(1);

    CHECK(game.load(state_of(air)));
    game.fly(5);
    Game fresh;
    CHECK(fresh.load(state_of(air)));
    fresh.fly(5);
    CHECK(game.world.state_hash() == fresh.world.state_hash());
}

VIPER_TEST("flight world: a start brings its route, and the steerpoint goes round by command") {
    namespace steerpoint = viper::world::command::steerpoint;
    fi::Start start = on_the_runway();
    for (int i = 0; i < 3; ++i) {
        viper::mission::Steerpoint s;
        s.lat_deg = 36.5 + i;
        s.lon_deg = -115.0;
        s.altitude_ft = 1000.0 * i;
        start.route.push_back(s);
    }
    start.route[2].time_s = 67'800;
    start.route[2].kind = viper::mission::Steerpoint::Kind::Target;

    const ScratchDir scratch;
    Game game;
    Flights flights{game.world, game.flying, {scratch.path / "f.vrec", {}}};
    CHECK(flights.begin(state_of(start)).ok);
    const auto number = [&] {
        const auto to = game.flying.fight.destination(game.world);
        return to ? to->number : 0;
    };
    const auto after = [&](std::uint32_t target, double value) {
        CHECK(game.world.submit(
            {game.world.tick(), viper::world::command::kSteerpoint, target, value}));
        game.world.step();
        return number();
    };
    CHECK(number() == 2);  // one stands at the first
    CHECK(after(steerpoint::kNext, 1.0) == 3);
    const auto target = game.flying.fight.destination(game.world);
    CHECK(target && target->steerpoint == start.route[2]);
    CHECK(game.flying.fight.route(game.world) == start.route);
    CHECK(after(steerpoint::kNext, 1.0) == 1);
    CHECK(after(steerpoint::kPrevious, 1.0) == 3);
    CHECK(after(steerpoint::kNumber, 2.0) == 2);
    CHECK(after(steerpoint::kNumber, 4.0) == 2);
    CHECK(after(steerpoint::kNumber, 0.0) == 2);
    CHECK(after(steerpoint::kNext, 1.0) == 3);
    game.fly(1);
    flights.end();

    sim::Recording recording;
    std::string error;
    CHECK(sim::load_recording_file(scratch.path / "f.vrec", recording, error));
    Game other;
    CHECK(sim::replay(other.world, recording).ok);
    const auto replayed = other.flying.fight.destination(other.world);
    CHECK(replayed && replayed->number == 3);

    // In the air one goes to the first; the next flight has no route.
    fi::Start air = intercept();
    air.route = start.route;
    CHECK(game.load(state_of(air)));
    CHECK(number() == 1);
    CHECK(game.load(state_of(intercept())));
    CHECK(number() == 0);
}

VIPER_TEST("flights: each has a recording that replays, and an ACMI file") {
    const ScratchDir scratch;
    Game game;
    Flights flights{game.world, game.flying, {scratch.path / "f.vrec", scratch.path / "f.acmi"}};
    CHECK(flights.begin(state_of(on_the_runway())).ok);
    game.fly(3, &flights);
    CHECK(flights.begin(state_of(intercept())).ok);
    CHECK(game.world.submit({0, fl::command::kMasterArm, 0, 1.0}));
    CHECK(game.world.submit({0, fl::command::kSelectStation, 1, 1.0}));
    CHECK(game.world.submit({sim::kBaseRateHz, fl::command::kRelease, 1, 1.0}));
    game.fly(2, &flights);
    CHECK(flights.again().ok);
    game.fly(1, &flights);
    flights.end();
    CHECK(!fs::exists(scratch.path / "f-4.vrec"));

    const std::array<const char*, 3> names{"f", "f-2", "f-3"};
    for (std::size_t i = 0; i < names.size(); ++i) {
        sim::Recording recording;
        std::string error;
        CHECK(sim::load_recording_file(scratch.path / std::format("{}.vrec", names[i]), recording,
                                       error));
        Game other;
        const sim::ReplayResult replayed = sim::replay(other.world, recording);
        CHECK(replayed.ok);
        CHECK(replayed.start_tick == 0);
        CHECK(replayed.end_tick == (names.size() - i) * sim::kBaseRateHz);

        const std::string acmi = text_of(scratch.path / std::format("{}.acmi", names[i]));
        CHECK(has(acmi, "ReferenceTime=2026-10-15T18:30:00Z"));
        CHECK(has(acmi, "\n#0.10\n"));
        CHECK(has(acmi, "RadarMode=1"));
        CHECK(has(acmi, "Name=Bandit") == (i > 0));
        CHECK(has(acmi, "Type=Weapon+Missile,Name=TEST_ROUND,Coalition=Allies") == (i == 1));
    }
}

VIPER_TEST("flights: a state that cannot be loaded leaves the world as it was") {
    Game game;
    Flights flights{game.world, game.flying, {}};
    CHECK(!flights.again().ok);  // none yet
    CHECK(flights.begin(state_of(intercept())).ok);
    const std::uint64_t start = game.world.state_hash();
    game.fly(1, &flights);
    const std::uint64_t flown = game.world.state_hash();
    std::vector<std::uint8_t> broken = state_of(on_the_runway());
    broken.resize(broken.size() / 2);
    const sim::LoadResult refused = flights.begin(broken);
    CHECK(!refused.ok);
    CHECK(!refused.error.empty());
    CHECK(game.world.state_hash() == flown);
    CHECK(flights.again().ok);  // the last one that could be loaded
    CHECK(game.world.state_hash() == start);
}

VIPER_TEST("fight: a bandit in words is a range, an altitude and a behaviour") {
    const fi::Setup weaving = fi::parse_bandit("30,15000,weave").value_or(fi::Setup{});
    CHECK(weaving.range_nm == 30.0);
    CHECK(weaving.altitude == 15000.0 * 0.3048);
    CHECK(weaving.behaviour == fl::BanditBehaviour::Weave);
    const fi::Setup fighting = fi::parse_bandit("12.5,20000").value_or(fi::Setup{});
    CHECK(fighting.range_nm == 12.5);
    CHECK(fighting.behaviour == fl::BanditBehaviour::Fight);
    for (const char* wrong : {"", "30", "30,", ",15000", "0,15000", "-5,15000", "nan,15000",
                              "30,15000,", "30,15000,dance", "30,15000,weave,1", "30 ,15000"}) {
        CHECK(!fi::parse_bandit(wrong).has_value());
    }
}
