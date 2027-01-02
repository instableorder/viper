# game

Aircraft and mission content code.

`flight/` (M6) is the F-16 world: the player's jet (the M3 flight model in
`engine/fm`) on the Nellis runway, flown by pilot commands from the input
layer. The jet is the first vehicle type on the engine's vehicle interface
(`engine/sim/include/viper/sim/vehicle.hpp`, `f16_vehicle.hpp`); `Flight`
keeps the ground and air all vehicles share. It defines the F-16's controls (axes and actions), the keyboard
default bindings, the trim, gear, speed brake and wheel brake logic, and
keeps the flight model's whole dynamic state in a saved component, so
snapshots, state hashes and replays cover the jet. The ground is flat at
field elevation until the M4 terrain service; the HUD arrives in M5.

A jet that hits the ground with its hull, or lands far too hard, is a wreck and stays there (`crash.hpp`; the limits are in
`data/fm/estimated/f16_crash.csv`). One that is shot down falls.

`mission/` holds routes: up to 25 steerpoints, their text file (`route.hpp`), and the
course, distance, speed and time of each leg (`timetable.hpp`). A steerpoint may have a
speed or a time; legs without a speed share the one that meets the next time. It knows
no jet: `flight::check_route()` asks the flight model whether the speeds can be flown.
`viper_headless --check-route data/routes/ranges.route` prints it all.

`avionics/` (crude-fight slice) is the fire-control radar: a horizon-stabilised
search scan that reads other vehicles through `sim::Vehicles::states()` and
writes search tracks into the platform's track table
(`engine/sim/include/viper/sim/track.hpp`). Lock and single target track come
next; the FCR page and HUD draw from the tracks.

`ai/` is the AI pilots. Ten times a second each decides where its jet should go and how fast
(`pilot.hpp`): it holds a track, an altitude and a speed, flies the route in its own navigation
computer and over the ground that is in the way, or follows a lead in its place of a formation
(`formation.hpp`; the places are in `data/ai/formations.csv`). It takes off after its lead
and lands after them (`runway.hpp`). How it flies is in `data/ai/f16_pilot.csv`. Of other aircraft it knows only what
`senses.hpp` tells it: what its eyes see, and the datalink of its own flight. What the flight would tell each
other by radio, such as where the lead goes next, is taken as said (`implied_radio.hpp`). What the pilots say on
the radio is in `radio.hpp`. `traffic.hpp` keeps it apart from the aircraft it knows of. `steer.hpp` makes a lift direction and a load
factor of that, and `ground.hpp` takes the jet if it would come too close to the ground. From there
`flight/manoeuvre.hpp` takes them to the stick of an F-16 with the same flight model as the
player's. `viper_ai_bench` (`tests/ai`) flies them without a window and says how well; `--acmi
PREFIX` writes what it flew for Tacview, `--only PART`
and `--flight NAME` fly some of it. After a change of the flight model its check of
`data/ai/f16_load.csv` may fail: `viper_ai_bench --measure` writes that file anew.

`testbed/` (M2) is a stand-in world for the engine: 1,000 dummy aircraft
integrated in ECEF with WGS-84 gravity, fuel and stock records in the registry,
work in every rate group, a player entity driven by commands, and tunables for
the console. The M2 acceptance tests, the determinism check and both apps run
it. It goes away once the F-16 can take its place.
