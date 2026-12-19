# Weapon definitions

One directory per codename under `data/weapons/`, holding the definition
files of that fictional munition. **Every weapon value in Viper is a tuning
value**: invented for the game, chosen for feel, and never taken from any
document about a real weapon. No real weapon is named anywhere in the
repository; the codenames below are the only weapon identities Viper uses.
The aircraft and the fuel tank keep their real names and sources — they are
not weapons.

## Codenames

| Class | Codename | Design role (in-game) |
|---|---|---|
| Infrared short-range AAM | **KESTREL** | short-range infrared air-to-air |
| Radar medium-range AAM | **MERLIN** | mid-range radar-guided air-to-air |
| Radar very-long-range AAM (stretch) | **PEREGRINE** | long-reach radar air-to-air |
| Anti-radiation (homes on emitters) | **EEL** | homes on radar emissions |
| Air-to-surface missile (light) | **TALON** | light air-to-surface store |
| Shoulder-launched short-range SAM | **WASP** | man-ported infrared short-range SAM |
| Short-range point defence (gun-launched/short SAM) | **ADDER** | short-range point defence |
| Medium-altitude area SAM (truck/site) | **MAMBA** | site-based medium-area defence |
| Long-range area SAM (stretch) | **COBRA** | long-reach area defence |
| Unguided gravity bomb | **GRAVEL** (light/medium/heavy) | unguided in-game bomb |
| Laser-guided bomb | **BEAM** (light/heavy) | laser-homing gravity store |
| Satellite/inertial glide munition | **DRIFT** | glide-extension add-on |

KESTREL and MERLIN already exist as carried stores in the flight model
(`data/fm/stores/kestrel.csv`, `data/fm/stores/merlin.csv`), with the same
`tuning` convention.

## Format

The definition format is filled in when the first weapon definitions land;
this skeleton fixes only what every file must already obey:

* plain text, one row per parameter: `key,value,unit,page,status,basis`,
  the same shape as the flight-model CSVs;
* `status` is `tuning` on every row — the only status allowed here; a
  sourced status is an error;
* `page` is empty (there is no page to cite); `basis` is non-empty and
  says the value is invented for Viper;
* a comment header naming the file and its codename.

CI (`tools/ci/check_fm_provenance.py data/weapons`, test
`weapons_provenance`) enforces these rules on every CSV under this
directory.