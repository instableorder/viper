#include "test_harness.hpp"

#include <cstdio>
#include <string_view>

int main(int argc, char** argv) {
    const std::string_view filter = argc > 1 ? std::string_view{argv[1]} : std::string_view{};
    int run = 0;
    for (const auto& c : viper::test::registry()) {
        if (!filter.empty() && c.name.find(filter) == std::string_view::npos) {
            continue;
        }
        const int before = viper::test::failures();
        c.body();
        ++run;
        std::printf("%s %.*s\n", viper::test::failures() == before ? "PASS" : "FAIL",
                    static_cast<int>(c.name.size()), c.name.data());
    }
    std::printf("%d test(s), %d failed check(s)\n", run, viper::test::failures());
    return viper::test::failures() == 0 && run > 0 ? 0 : 1;
}
