// Minimal in-repo test harness, so M1 needs no third-party packages.
// M2 may replace it with a vcpkg-provided framework once vcpkg is wired up.
#pragma once

#include <cstdio>
#include <functional>
#include <string_view>
#include <vector>

namespace viper::test {

struct Case {
    std::string_view name;
    std::function<void()> body;
};

inline std::vector<Case>& registry() {
    static std::vector<Case> cases;
    return cases;
}

inline int& failures() {
    static int count = 0;
    return count;
}

struct Registrar {
    Registrar(std::string_view name, std::function<void()> body) {
        registry().push_back({name, std::move(body)});
    }
};

inline void report_failure(const char* file, int line, const char* expr) {
    std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", file, line, expr);
    ++failures();
}

}  // namespace viper::test

#define VIPER_TEST_CONCAT2(a, b) a##b
#define VIPER_TEST_CONCAT(a, b) VIPER_TEST_CONCAT2(a, b)

#define VIPER_TEST(name)                                                                \
    static void VIPER_TEST_CONCAT(viper_test_fn_, __LINE__)();                          \
    static const ::viper::test::Registrar VIPER_TEST_CONCAT(viper_test_reg_, __LINE__){ \
        name, &VIPER_TEST_CONCAT(viper_test_fn_, __LINE__)};                            \
    static void VIPER_TEST_CONCAT(viper_test_fn_, __LINE__)()

#define CHECK(expr)                                                   \
    do {                                                              \
        if (!(expr)) {                                                \
            ::viper::test::report_failure(__FILE__, __LINE__, #expr); \
        }                                                             \
    } while (false)
