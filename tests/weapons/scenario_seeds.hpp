// Which world seeds a scenario runs (W08 P1, review 137 W1): the runner's
// seed selection, factored out of tests/weapons/scenario_runner.cpp so a
// unit test can check it without building the whole scenario. The runner
// runs exactly what seeds_to_run returns and names the seeds it ran in its
// report.
//
// The bug this fixes: run_scenario looped the 1..seeds range and never read
// sc.seed, so a scenario saying "seed 42" ran world seed 1 while the report
// claimed "(seed 42)".
#pragma once

#include <cstdint>
#include <vector>

namespace viper::scenario {

// The seed statements of a scenario (the runner's Scenario seed fields).
struct SeedSpec {
    std::uint64_t seed = 1;   // the "seed N" directive (default 1)
    std::uint32_t seeds = 1;  // the "seeds N" directive's count
    bool seeds_set = false;   // was a "seeds" statement present?
};

// The seeds a scenario runs: "seeds N" (when present) supersedes "seed" and
// runs seeds 1..N; "seed N" alone runs just N; with neither, seed 1.
inline std::vector<std::uint64_t> seeds_to_run(const SeedSpec& spec) {
    std::vector<std::uint64_t> seeds;
    if (spec.seeds_set) {
        seeds.reserve(spec.seeds);
        for (std::uint64_t v = 1; v <= spec.seeds; ++v) {
            seeds.push_back(v);
        }
    } else {
        seeds.push_back(spec.seed);
    }
    return seeds;
}

}  // namespace viper::scenario
