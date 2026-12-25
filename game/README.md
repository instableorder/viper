# game

Aircraft and mission content code.

`flight/` (M6) is the F-16 world: one jet (the M3 flight model in
`engine/fm`) on the Nellis runway, flown by pilot commands from the input
layer. The jet is the first vehicle type on the engine's vehicle interface
(`engine/sim/include/viper/sim/vehicle.hpp`, `f16_vehicle.hpp`); `Flight`
keeps the ground and air all vehicles share. It defines the F-16's controls (axes and actions), the keyboard
default bindings, the trim, gear, speed brake and wheel brake logic, and
keeps the flight model's whole dynamic state in a saved component, so
snapshots, state hashes and replays cover the jet. The ground is flat at
field elevation until the M4 terrain service; the HUD arrives in M5.

`avionics/` (crude-fight slice) is the fire-control radar: a horizon-stabilised
search scan that reads other vehicles through `sim::Vehicles::states()` and
writes search tracks into the platform's track table
(`engine/sim/include/viper/sim/track.hpp`). Lock and single target track come
next; the FCR page and HUD draw from the tracks.

`testbed/` (M2) is a stand-in world for the engine: 1,000 dummy aircraft
integrated in ECEF with WGS-84 gravity, fuel and stock records in the registry,
work in every rate group, a player entity driven by commands, and tunables for
the console. The M2 acceptance tests, the determinism check and both apps run
it. It goes away once the F-16 can take its place.

`threats/` (W17) is the threat feed: for each aircraft, the radars, seekers and
laser spots its receiver notices, as plain derived data (in `JetView` for the
jet), plus a ring of recent launches. No display or sound uses it yet. The
drone script triggers apply the same rules to the drone.
