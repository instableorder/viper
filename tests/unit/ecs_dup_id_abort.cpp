// Registers two different components on one id. Ecs::register_component must
// abort ("used twice") in every build type. CTest counts a signal death as a
// failure, so the SIGABRT is turned into a clean exit; the test passes only if
// the diagnostic was printed and "NOT ABORTED" was not (CTest regexes).
#include <viper/sim/ecs.hpp>

#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string_view>

namespace {

struct First {
    static constexpr viper::sim::ComponentId kComponentId = 8;
    static constexpr std::string_view kComponentName = "test.First";
    static constexpr viper::sim::Persistence kPersistence = viper::sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;
    double x = 0.0;
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("x", s.x);
    }
};

struct Second {
    static constexpr viper::sim::ComponentId kComponentId = 8;
    static constexpr std::string_view kComponentName = "test.Second";
    static constexpr viper::sim::Persistence kPersistence = viper::sim::Persistence::Saved;
    static constexpr std::uint32_t kVersion = 1;
    double y = 0.0;
    template <typename S, typename V>
    static void fields(S& s, V&& v) {
        v("y", s.y);
    }
};

}  // namespace

int main() {
    std::signal(SIGABRT, [](int) { std::_Exit(0); });
    viper::sim::Ecs ecs;
    ecs.register_component<First>();
    ecs.register_component<Second>();  // must abort here
    std::fputs("NOT ABORTED\n", stderr);
    return 0;
}
