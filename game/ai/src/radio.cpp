#include <viper/ai/radio.hpp>
#include <viper/core/log.hpp>

#include <algorithm>
#include <format>
#include <iterator>

namespace viper::ai {

void say(sim::Ecs& ecs, const Call& call) {
    ecs.each<Radio>([&](sim::Entity, Radio& r) {
        std::shift_left(r.calls.begin(), r.calls.end(), 1);
        r.calls.back() = call;
        r.said = std::min<std::uint32_t>(r.said + 1, Radio::kMost);
        VIPER_LOG_INFO("radio", "{}", text_of(call));
    });
}

std::vector<Call> calls_since(const sim::Ecs& ecs, sim::Tick since) {
    std::vector<Call> calls;
    ecs.each<Radio>([&](sim::Entity, const Radio& r) {
        std::copy_if(r.calls.end() - static_cast<std::ptrdiff_t>(r.said), r.calls.end(),
                     std::back_inserter(calls), [&](const Call& c) { return c.tick >= since; });
    });
    return calls;
}

std::string text_of(const Call& call) {
    constexpr std::array<std::string_view, 12> kHours{"one",  "two", "three",  "four",
                                                      "five", "six", "seven",  "eight",
                                                      "nine", "ten", "eleven", "twelve"};
    switch (call.word) {
        case Word::Blind: return std::format("{}, blind", call.number);
        case Word::Visual: return std::format("{}, visual", call.number);
        case Word::Down: return std::format("{} is down", call.whom);
        case Word::Lead: return std::format("{} has the lead", call.number);
        case Word::Tally: break;
    }
    const auto hour = static_cast<std::size_t>(std::clamp(call.clock, 1, 12) - 1);
    return std::format("{}, tally, {} o'clock, {} {}", call.number, kHours[hour], call.miles,
                       call.miles == 1 ? "mile" : "miles");
}

}  // namespace viper::ai
