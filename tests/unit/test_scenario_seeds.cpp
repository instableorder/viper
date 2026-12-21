// The scenario runner's seed selection (W08 P1, review 137 W1): the "seed N"
// and "seeds N" statements decide which world seeds run. The bug was that
// run_scenario looped 1..seeds and never ran sc.seed — a scenario saying
// "seed 42" ran seed 1 while the report claimed "(seed 42)". The acceptance
// scenario draws no RNG, so its verdict cannot see the difference; the
// selection itself is what is tested here (the runner's runs and its report
// both come from seeds_to_run).
#include "../weapons/scenario_seeds.hpp"
#include "test_harness.hpp"

#include <cstdint>
#include <vector>

VIPER_TEST(
    "scenario seeds: seed 42 runs 42, seeds 16 runs 1..16, seeds supersedes seed, neither runs 1") {
    using viper::scenario::seeds_to_run;
    using viper::scenario::SeedSpec;

    // "seed 42" alone: the one run is seed 42 (the bug ran seed 1).
    CHECK(seeds_to_run(SeedSpec{42, 1, false}) == (std::vector<std::uint64_t>{42}));
    // "seeds 16": the 1..16 agreement run.
    std::vector<std::uint64_t> range16;
    for (std::uint64_t v = 1; v <= 16; ++v) {
        range16.push_back(v);
    }
    CHECK(seeds_to_run(SeedSpec{1, 16, true}) == range16);
    // "seed 42" + "seeds 16": seeds supersedes seed — still 1..16.
    CHECK(seeds_to_run(SeedSpec{42, 16, true}) == range16);
    // Neither statement: the default seed 1.
    CHECK(seeds_to_run(SeedSpec{1, 1, false}) == (std::vector<std::uint64_t>{1}));
    // "seeds 1" with a "seed 7": seeds is present, so the range runs — seed 1.
    CHECK(seeds_to_run(SeedSpec{7, 1, true}) == (std::vector<std::uint64_t>{1}));
}
