// What the pilots of a flight say to each other, as text. The last calls are kept in the world, so
// that a saved flight goes on with them.
#pragma once

#include <viper/sim/ecs.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/tick.hpp>
#include <viper/world/ids.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace viper::ai {

enum class Word : std::uint8_t {
    Blind = 0,   // I do not see my lead
    Visual = 1,  // I see him again
    Tally = 2,   // I see an enemy
    Down = 3,    // somebody of the flight is shot down or has crashed
    Lead = 4,    // I lead now
};

struct Call {
    sim::Tick tick = 0;
    int number = 0;  // of the flight, who speaks
    Word word = Word::Blind;
    // Word::Tally
    sim::SimId about;
    int clock = 12;  // from the nose of who speaks
    int miles = 0;
    // Word::Down
    int whom = 0;  // the number
};

// One for the world, on an entity of its own.
struct Radio {
    static constexpr sim::ComponentId kComponentId = world::component::kRadio;
    static constexpr std::string_view kComponentName = "ai.Radio";
    static constexpr sim::Persistence kPersistence = sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 2;  // 2: whom
    static constexpr std::size_t kMost = 8;

    std::uint32_t said = 0;           // of `calls`
    std::array<Call, kMost> calls{};  // the newest last

    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("said", s.said);
        for (auto& c : s.calls) {
            v("tick", c.tick);
            v("number", c.number);
            v("word", c.word);
            v("about", c.about);
            v("clock", c.clock);
            v("miles", c.miles);
            v("whom", c.whom);
        }
    }
};

// Nothing happens in a world without a Radio.
void say(sim::Ecs& ecs, const Call& call);

// The calls since `since`, the oldest first; of older ones only the last Radio::kMost are known.
[[nodiscard]] std::vector<Call> calls_since(const sim::Ecs& ecs, sim::Tick since);

// "3, tally, two o'clock, 6 miles"
[[nodiscard]] std::string text_of(const Call& call);

}  // namespace viper::ai
