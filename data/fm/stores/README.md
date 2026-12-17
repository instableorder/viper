# External stores

Weights, dimensions and positions of the stores the jet can carry, and of the
nine store stations. Step 6 of the flight model roadmap, decision DR-53:
weights and dimensions come from public documents; drag is estimated by a
published method in a later step and marked as such.

| File | Content | Source |
|---|---|---|
| `aim120.csv` | AIM-120 AMRAAM: weight, length, diameter, span | USAF fact sheet AIM-120 |
| `aim9.csv` | AIM-9 Sidewinder: weight, length, diameter, fin span | USAF fact sheet AIM-9 |
| `tank370.csv` | 370 gallon wing tank: fuel capacity | USAF fact sheet F-16 |
| `stations.csv` | Butt lines of stations 6 to 9 (mirrored to 4 to 1) | NASA TM 4646 figure 5; NASA CR-172354 table 11 |

## What is not from a public document yet

These values are marked `estimated` or `review` in the files, each with its
basis. They are placeholders to be replaced when a public figure is found, and
none was chosen to make a validation row pass.

- Empty weight of the 370 gallon tank: 160.8 kg, derived from the published
  weight of a part-filled tank (NASA CR-172354 table 2) and the fuel gauge
  reading in that state (NASA TM-87634); good to about 50 kg.
- Length and diameter of the tank (left at 0; needed only for the drag step).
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
