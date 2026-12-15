#include "test_harness.hpp"

#include <viper/sim/tick.hpp>

using viper::sim::RateGroup;
using viper::sim::Tick;

VIPER_TEST("rate groups fire at their rates over one second") {
    int physics = 0;
    int systems = 0;
    int tactical = 0;
    int campaign = 0;
    for (Tick t = 0; t < viper::sim::kBaseRateHz; ++t) {
        physics += viper::sim::is_due(t, RateGroup::Physics) ? 1 : 0;
        systems += viper::sim::is_due(t, RateGroup::Systems) ? 1 : 0;
        tactical += viper::sim::is_due(t, RateGroup::Tactical) ? 1 : 0;
        campaign += viper::sim::is_due(t, RateGroup::Campaign) ? 1 : 0;
    }
    CHECK(physics == 400);
    CHECK(systems == 100);
    CHECK(tactical == 10);
    CHECK(campaign == 1);
}

VIPER_TEST("sim time is computed from the tick, not accumulated") {
    CHECK(viper::sim::seconds(400) == 1.0);
    CHECK(viper::sim::seconds(24000) == 60.0);
    CHECK(viper::sim::seconds(400ULL * 3600ULL * 24ULL * 365ULL) == 31536000.0);
}
