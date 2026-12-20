# External stores

Weights, dimensions and positions of the stores the jet can carry, and of the
nine store stations. Step 6 of the flight model roadmap, decision DR-53: the
fuel tank's weight and dimensions come from public documents, the two missile
stores are invented for the game, and drag is estimated by a published
textbook method and marked as such.

| File | Content | Source |
|---|---|---|
| `kestrel.csv` | KESTREL, the short-range infrared air-to-air store: weight, length, diameter, fin span | invented for Viper (tuning values) |
| `merlin.csv` | MERLIN, the medium-range radar air-to-air store: weight, length, diameter, span | invented for Viper (tuning values) |
| `tank370.csv` | 370 gallon wing tank: fuel capacity | USAF fact sheet F-16 |
| `tank370_outline.csv` | Plan-view outline of the tank as drawn | NASA TM-87634, figure 7 |
| `stations.csv` | Butt lines of stations 6 to 9 (mirrored to 4 to 1) | NASA TM 4646 figure 5; NASA CR-172354 table 11 |

## The `weapon` key

Each store file ends with a row `weapon,<codename>,text,...`: the codename in
`data/weapons` of the weapon the store launches, or an empty value for a store
that launches nothing (the tank). Rows with unit `text` are names, not numbers:
`fm::load_constants` skips them and `fm::load_text` reads them, and the
provenance check does not read their value as a number. `fm` only keeps the
string and does not depend on the weapons module; the flight game resolves it
through `WeaponLibrary::find` when it connects the jet to the weapons
(`Flight::arm`) and fails there if a named weapon does not exist.
`merlin.csv` has an empty `weapon` until a MERLIN weapon is added to
`data/weapons`; today only `kestrel` names one.

## The missile stores are invented

`kestrel.csv` and `merlin.csv` are fictional stores. Viper names no real
weapon anywhere: their mass, length, diameter and span are round tuning
values invented for the game (status `tuning`, basis "invented for Viper"),
chosen for feel and not taken from any document about a real weapon. They
are not placeholders for real data. The codenames and the weapons data
conventions live in `data/weapons/README.md`.

## What is not from a public document yet

These values are marked `estimated`, `review` or `tuning` in the files, each
with its basis. The `tuning` values are the invented missile stores covered
above. The `estimated` and `review` ones are placeholders to be replaced when
a public figure is found, and none was chosen to make a validation row pass.

- Empty weight of the 370 gallon tank: 160.8 kg, derived from the published
  weight of a part-filled tank (NASA CR-172354 table 2) and the fuel gauge
  reading in that state (NASA TM-87634); good to about 50 kg.
- Length, diameter and wetted area of the tank: no public dimension found.
  They come from the outline drawn in NASA TM-87634 figure 7, scaled so that
  the body holds the published 370 gallons (5.49 m long, 0.67 m wide).
- Fore-aft and vertical position of every store (carried at the fuel-free
  centre of gravity fore-aft; 0.45 m below the wing plane on pylons).
- Pylons, launchers and racks have no weight of their own. NASA CR-172354
  gives about 262 lb for a production weapon pylon with its MAU-12 rack at
  station 3 or 7; not used yet because no store here needs that pylon.
- Order of fuel use: external tanks empty first, in equal shares.

## How the model uses it

Each store is a point mass at its station, with the inertia of a slender body
of its length about its own centre. `mass_properties()` adds them to the clean
jet with the parallel-axis rule; an uneven load moves the centre of gravity
sideways and the forces then give a rolling and yawing moment. With no stores
the result is the clean jet bit for bit.

## Drag

No measured drag of these stores on the F-16 is public (DR-53). The tables
`estimated/store_drag_<store>.csv` give the drag area of one store over Mach
number, estimated by the component build-up of Raymer, "Aircraft Design: A
Conceptual Approach", chapter 12: skin friction with form and interference
factors, base drag for the missiles, and Sears-Haack wave drag times an
efficiency factor above Mach 1. `tools/fm_stores/store_drag.py` writes them;
its header lists the equations and every assumption, and CI checks that the
tables match it. Missile fins, pylons and launchers are left out (the
invented stores have no fin dimensions), so the estimate is on the low side. The
stores add drag only: their lift, pitching moment and interference with the
wing are not modelled. The equations were entered from memory and are to be
checked against the printed book.

Whether the wind tunnel model behind the clean aerodynamics (NASA TP-1538)
carried tip missiles is not stated in its text; a missile on station 1 or 9
gets its own drag here.
