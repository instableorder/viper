// What AI pilots see and hear of others, and what they say (viper/ai/senses.hpp, radio.hpp).
#include "test_harness.hpp"

#include <viper/ai/formation.hpp>
#include <viper/ai/pilot.hpp>
#include <viper/ai/radio.hpp>
#include <viper/ai/senses.hpp>
#include <viper/avionics/navigation.hpp>
#include <viper/fight/flight_world.hpp>
#include <viper/mission/route.hpp>
#include <viper/sim/geo.hpp>
#include <viper/sim/ground.hpp>
#include <viper/sim/snapshot.hpp>
#include <viper/sim/track.hpp>
#include <viper/sim/world.hpp>
#include <viper/world/components.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <vector>

namespace ai = viper::ai;
namespace fi = viper::fight;
namespace fl = viper::flight;
namespace sim = viper::sim;

namespace {

constexpr double kDegree = 0.017453292519943295;
constexpr double kMile = 1852.0;

bool near(double a, double b, double within) {
    return std::abs(a - b) < within;
}

ai::PilotData pilot_data() {
    return ai::PilotData::load(std::filesystem::path(VIPER_DATA_DIR) / "ai");
}

// Flat ground with a wall along a meridian that nobody sees through, and that stands in nobody's
// way.
class Wall final : public sim::Ground {
public:
    double lon_deg = 0.0;
    bool stands = true;
    [[nodiscard]] double height_above(const sim::Vec3& ecef, sim::Vec3& up) const override {
        return flat_.height_above(ecef, up);
    }
    [[nodiscard]] bool line_of_sight(const sim::Vec3& a, const sim::Vec3& b) const override {
        const auto west = [this](const sim::Vec3& ecef) {
            return sim::to_degrees(sim::geo::to_geodetic(ecef).longitude) < lon_deg;
        };
        return !stands || west(a) == west(b);
    }
    [[nodiscard]] sim::SurfaceKind surface_kind(const sim::Vec3& ecef) const override {
        return flat_.surface_kind(ecef);
    }

private:
    sim::FlatGround flat_{570.0};
};

constexpr double kLon = -115.0;

struct Game {
    Wall wall;
    sim::World world{5};
    fi::FlightWorld flying{world, std::filesystem::path(VIPER_DATA_DIR), &wall};

    // The player is far away.
    Game() {
        wall.lon_deg = kLon;
        fl::Spawn player = at(200'000.0, 0.0);
        flying.session.flight.populate(world, player);
    }
    static fl::Spawn at(double north, double east) {
        fl::Spawn spawn;
        spawn.lat_deg = 36.0 + north / 110'950.0;
        spawn.lon_deg = kLon + east / 90'160.0;
        spawn.altitude = 6000.0;
        spawn.tas = 220.0;
        spawn.heading_deg = 0.0;
        return spawn;
    }
    void run(double seconds) {
        world.run_until(world.tick() +
                        static_cast<sim::Tick>(seconds * static_cast<double>(sim::kBaseRateHz)));
    }
    [[nodiscard]] std::vector<sim::Track> tracks(sim::Entity jet) const {
        return sim::tracks_of(world, world.ecs().sim_id(jet));
    }
};

std::vector<ai::Word> words(const Game& game) {
    std::vector<ai::Word> all;
    for (const ai::Call& call : ai::calls_since(game.world.ecs(), 0)) {
        all.push_back(call.word);
    }
    return all;
}

}  // namespace

VIPER_TEST("eyes: how far one sees depends on size, side and light") {
    const ai::SensesData d = pilot_data().senses;
    const double side = 90.0 * kDegree;
    CHECK(near(ai::seen_from(d.size, side, false, 1.0, d), 6.0 * kMile, 1.0));
    CHECK(near(ai::seen_from(d.size, 0.0, false, 1.0, d), 3.0 * kMile, 1.0));
    CHECK(near(ai::seen_from(d.size, 2.0 * side, false, 1.0, d), 3.0 * kMile, 1.0));
    CHECK(near(ai::seen_from(0.5 * d.size, side, false, 1.0, d), 3.0 * kMile, 1.0));
    // In the dark only friends, by their lights.
    CHECK(ai::seen_from(d.size, side, false, 0.0, d) == 0.0);
    CHECK(near(ai::seen_from(d.size, side, true, 0.0, d), 2.0 * kMile, 1.0));
}

VIPER_TEST("eyes: the own jet hides what is below the nose and straight behind") {
    const ai::SensesData d = pilot_data().senses;
    const auto hidden = [&d](double to_the_right, double down) {
        const double level = std::cos(down * kDegree);
        return ai::behind_own_jet(
            {level * std::cos(to_the_right * kDegree), level * std::sin(to_the_right * kDegree),
             std::sin(down * kDegree)},
            d);
    };
    CHECK(!hidden(0.0, 10.0) && hidden(0.0, 20.0));
    CHECK(!hidden(90.0, 30.0) && hidden(90.0, 50.0));
    CHECK(!hidden(-90.0, 30.0) && hidden(-90.0, 50.0));
    CHECK(hidden(180.0, 0.0) && !hidden(180.0, -20.0));
    CHECK(!hidden(0.0, -80.0));
}

VIPER_TEST("eyes: strangers are noticed after a while, kept in mind, and forgotten") {
    constexpr std::size_t kStrangers = 20;
    Game game;
    const sim::Entity jet = game.flying.pilots.spawn(game.world, Game::at(0.0, -1000.0));
    for (std::size_t i = 0; i < kStrangers; ++i) {
        (void)game.flying.pilots.spawn(game.world,
                                       Game::at(3000.0 + 200.0 * static_cast<double>(i), 1000.0));
    }
    game.run(60.0);
    CHECK(game.tracks(jet).empty());  // behind the wall

    game.wall.stands = false;
    game.run(1.0);
    CHECK(game.tracks(jet).size() < kStrangers / 2);
    game.run(10.0);
    CHECK(game.tracks(jet).size() > kStrangers / 2);
    game.run(60.0);
    CHECK(game.tracks(jet).size() == kStrangers);
    CHECK(game.tracks(jet)[0].sensor == sim::SensorKind::Visual);

    game.wall.stands = true;
    game.run(8.0);
    CHECK(game.tracks(jet).size() == kStrangers);
    game.run(4.0);
    CHECK(game.tracks(jet).empty());
}

VIPER_TEST("senses: a wingman who loses the lead says so, hears where he is, and finds him again") {
    Game game;
    sim::Ecs& ecs = game.world.ecs();
    const sim::Entity lead = game.flying.pilots.spawn(game.world, Game::at(0.0, 1000.0));
    const sim::Entity jet = game.flying.pilots.spawn(game.world, Game::at(-800.0, -400.0));
    game.flying.pilots.follow(game.world, jet, ecs.sim_id(lead), {.back = 800.0, .right = -1400.0});
    const ai::Following& f = ecs.get<ai::Following>(jet);
    game.wall.stands = false;
    game.run(1.0);
    CHECK(!f.blind && words(game).empty());

    game.wall.stands = true;
    game.run(2.0);
    CHECK(!f.blind);  // only for a moment, as far as they know
    game.run(2.0);
    CHECK(f.blind && words(game) == std::vector{ai::Word::Blind});
    for (int i = 0; i < 5; ++i) {
        game.run(0.7);
        const std::vector<sim::Track> tracks = game.tracks(jet);
        const auto report =
            std::ranges::find(tracks, sim::SensorKind::Datalink, &sim::Track::sensor);
        CHECK(report != tracks.end());
        CHECK(report != tracks.end() && sim::seconds(game.world.tick() - report->last_seen) <= 2.1);
    }

    Game saved;
    CHECK(saved.flying.session.load_snapshot(saved.world, sim::save_snapshot(game.world)).ok);
    game.run(5.0);
    saved.run(5.0);
    CHECK(saved.world.state_hash() == game.world.state_hash());

    game.wall.stands = false;
    game.run(3.0);
    CHECK(!f.blind && words(game) == (std::vector{ai::Word::Blind, ai::Word::Visual}));
}

VIPER_TEST("implied radio: a wingman hears where the lead goes, also behind a mountain") {
    viper::mission::Route route(4);
    for (std::size_t i = 0; i < route.size(); ++i) {
        route[i].lat_deg = 36.3 + 0.3 * static_cast<double>(i);
        route[i].lon_deg = kLon;
        route[i].altitude_ft = 20'000.0;
    }
    viper::mission::Route other = route;
    other[3].lon_deg = kLon + 1.0;
    // Nobody sees the lead die. His last word counts, if one has the steerpoint.
    const auto next_without_lead = [&](const viper::mission::Route& own) {
        Game game;
        sim::Ecs& ecs = game.world.ecs();
        const sim::Entity lead = game.flying.pilots.spawn(game.world, Game::at(0.0, 400.0));
        game.flying.pilots.fly_route(game.world, lead, route, 4, 0.0);
        const sim::Entity jet = game.flying.pilots.spawn(game.world, Game::at(-900.0, -400.0));
        ai::Pilots::give_route(game.world, jet, own, 1);
        game.flying.pilots.follow(game.world, jet, ecs.sim_id(lead), {.back = 900.0});
        const sim::Entity stranger =
            game.flying.pilots.spawn(game.world, Game::at(-2700.0, -400.0));
        game.run(1.0);
        const auto heard = [&](sim::Entity who) {
            const ai::HeardOfFlight& all = ecs.get<ai::Senses>(who).heard;
            return std::ranges::find(all, ecs.sim_id(lead), &ai::Heard::from) != all.end();
        };
        CHECK(heard(jet) && !heard(stranger));
        ecs.get<viper::world::Health>(lead).dead = 1;
        game.run(7.0);
        CHECK(!ecs.get<ai::Senses>(jet).down[0]);
        game.run(6.0);
        CHECK(ecs.get<ai::Senses>(jet).down[0]);
        CHECK(ecs.get<ai::Pilot>(jet).task == ai::Task::Route);
        return viper::avionics::Navigation::of(game.world, ecs.sim_id(jet))->selected + 1;
    };
    CHECK(next_without_lead(route) == 4);
    CHECK(next_without_lead(other) == 1);
}

VIPER_TEST("radio: calls as text, and only the last ones are kept") {
    ai::Call call{
        .tick = 5, .number = 3, .word = ai::Word::Tally, .about = {}, .clock = 2, .miles = 6};
    CHECK(ai::text_of(call) == "3, tally, two o'clock, 6 miles");
    call.clock = 12;
    call.miles = 1;
    CHECK(ai::text_of(call) == "3, tally, twelve o'clock, 1 mile");
    call.word = ai::Word::Blind;
    CHECK(ai::text_of(call) == "3, blind");
    call.word = ai::Word::Lead;
    CHECK(ai::text_of(call) == "3 has the lead");
    call.word = ai::Word::Down;
    call.whom = 1;
    CHECK(ai::text_of(call) == "1 is down");

    sim::Ecs ecs;
    ecs.register_component<ai::Radio>();
    ai::say(ecs, call);  // nobody listens
    CHECK(ai::calls_since(ecs, 0).empty());
    (void)ecs.create<ai::Radio>();
    for (std::uint32_t i = 1; i <= 10; ++i) {
        call.tick = i;
        ai::say(ecs, call);
    }
    CHECK(ai::calls_since(ecs, 0).size() == ai::Radio::kMost);
    CHECK(ai::calls_since(ecs, 9).size() == 2 && ai::calls_since(ecs, 9)[0].tick == 9);
}

VIPER_TEST("radio: one of the flight calls out a bandit, and the others do not repeat it") {
    fi::Start start;
    start.seed = 7;
    start.spawn.altitude = 6000.0;
    start.spawn.tas = 220.0;
    start.wingmen = 3;
    start.bandit = fi::Setup{.range_nm = 3.0, .behaviour = fl::BanditBehaviour::Straight};
    Game game;
    CHECK(game.flying.session
              .load_snapshot(game.world,
                             fi::start_state(start, std::filesystem::path(VIPER_DATA_DIR), nullptr))
              .ok);
    game.wall.stands = false;
    game.run(15.0);
    CHECK(words(game) == std::vector{ai::Word::Tally});
}
