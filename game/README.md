# game

Aircraft and mission content code: the F-16 (flight model glue, FLCS, HUD)
arrives in M3 and M5.

`testbed/` (M2) is a stand-in world for the engine: 1,000 dummy aircraft
integrated in ECEF with WGS-84 gravity, fuel and stock records in the registry,
work in every rate group, a player entity driven by commands, and tunables for
the console. The M2 acceptance tests, the determinism check and both apps run
it. It goes away once the F-16 can take its place.
