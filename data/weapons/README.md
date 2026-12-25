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

Four directories are test weapons rather than carried stores: `test_round`
(the unguided dummy of the W05 dynamics regression), `test_z_kestrel_low` and
`test_z_kestrel_high` (W12 copies of `kestrel` that see decoys, resistance 0 and
0.8; named to sort after the other test weapons) and `test_missile`
(the W09 guidance-scenario weapon: midcourse-then-ProNav, no seeker of its
own so the test-side truth seeker can stand in for one, a loft table and
loss timers for the ballistic cases). Their design intent and per-value
reasoning live in the `basis` column of their `weapon.csv` files, for W18
to retune against.

## Format

Every file must obey:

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

## Definition files

One directory per codename (lowercase: `data/weapons/kestrel/`). The loader
is `game/weapons` (`weapons::load_weapon_params`). It is strict: a missing
key, an unknown key, an unknown kind word, a non-ascending table axis or a
non-finite value is an error naming the file and the key.

| File | Content |
|---|---|
| `weapon.csv` | `key,value,unit,page,status,basis`: every scalar and the kind selectors |
| `cd0_on.csv`, `cd0_off.csv`, `induced_k.csv`, `cl_max.csv` | tables over Mach: first column `mach`, then `value` and the provenance columns |
| `thrust.csv` | thrust (N) over time since ignition (s); an unpowered body has one row `0,0` |
| `loft.csv` | optional: climb angle (rad) over range to go (m) |
| `imaging_sun.csv` | optional: sun factor over sun elevation (rad); 0 at the horizon crossover, rising away from it |

Table files have one key column before `value`, break points strictly
ascending, as `data/fm` tables.

`weapon.csv` keys (all required): `mass_launch`, `mass_burnout`,
`reference_area`, `n_max`, `alpha_max`, `alpha_max_burning`, `cl_alpha`,
`autopilot_tau`, `accel_rate_limit`, `exit_area`, `recovery_drag_gain`,
`recovery_drag_time`, `burn_time`, `thrust_vectoring`, `nav_gain`,
`unlock_time`, `g_ramp_time`, `gravity_compensation`, `target_accel_term`,
`support_interval`, `inertial_drift`, `track_noise`, `track_noise_range`,
`bang_bang`, `laser_dead_band`, `impact_angle_bias`, `field_of_view`,
`gimbal_limit`, `track_rate_limit`, `track_tau`, `memory_time`,
`reacquire_time`, `lock_time`, `activation_range`, `search_half_angle`,
`search_time`,
`run_time`, `ir_sensitivity`, `ir_atmosphere_loss`,
`ir_ground_clutter_<surface>` (surface: `unknown`, `water`, `bare`,
`vegetation`, `urban`, `paved`, `snow`), `ir_sun_strength`,
`ir_sun_half_angle`, `radar_reference_range`, `radar_reference_rcs`,
`radar_notch_speed`, `radar_gimbal_limit`, `radar_filter_without_clutter`,
`radar_multipath_height`, `imaging_sensitivity`, `imaging_min_angle`,
`imaging_background_<surface>` (surface: `unknown`, `water`, `bare`,
`vegetation`, `urban`, `paved`, `snow`), `imaging_search_radius`,
`imaging_parked_speed`, `lock_before_launch`, `decoy_resistance`, `rise_gate`,
`separation_gate`, `track_fov_factor`, `target_categories`, `arm_time`, `arm_distance`,
`trigger_radius`, `delay_gain`, `damage_radius`, `damage_at_centre`,
`falloff_shape`, `damage_scatter`,
`hardness_factor_0..3`, `category_factor_0..3`, `max_flight_time`,
`min_speed`, `no_escape_g`, `min_g_available`, `self_destruct_after_loss`,
`max_off_boresight`, `eject_speed`, plus the five kind selectors below.

`no_escape_g` (g) is the escape target's turn g for the W07 launch-zone
`r_no_escape` bisection: the g a designated target turns away with at launch
before it runs. `min_g_available` (g) is the `g_available` floor of `reaches`:
a closest approach only counts when the round still has at least this much lift
authority (the W07 plan's third `reaches` clause). Both are 0 for the unguided
`test_round` (it never reads the launch zone); `test_missile` holds `min_g_available`
0 because its fly-out acceptance includes a long-coast loft intercept at ~0.9 g
that must still count as a reach.

`max_off_boresight` is how far from the nose a cue may be and still be
followed before launch; the head is slaved to it, so it must not exceed the
seeker's `gimbal_limit` (the head cannot point further). The loader does not
enforce the relation yet; the unit test checks it for the shipped weapons.

`imaging_*` (W16) are the imaging seeker's data: `imaging_sensitivity`
(contrast needed), `imaging_min_angle` (rad, `Signature.size / range`),
`imaging_background_<surface>` (background level by surface), the optional
`imaging_sun.csv` sun-factor table, `imaging_search_radius` (m from the aim
point), `imaging_parked_speed` (m/s, Air admitted only below it). Non-imaging
weapons carry 0/neutral values. A missing `imaging_sun.csv` means a sun
factor of 1. `lock_before_launch` (flag, no default: the strict loader
requires the key in every file) is whether a lock is required before launch;
existing weapons carry 1, TALON is 0. Before launch the imaging head looks
within `max_off_boresight` of the nose and takes the lockable candidate
nearest the designated point; with the flag off a designation alone releases,
and the round still inherits the lock when the head has one.

`lock_time` (W10b P5) is the in-flight Search dwell: in `Search` the
strongest candidate above threshold must stay strongest for `lock_time`
before the seeker enters `Track`; 0 is the immediate lock (the W10 door). It
does not apply before launch — the rail seeker locks immediately — and not
to a Memory re-acquisition, which waits `reacquire_time` from the loss.

The decoy keys (W12, infrared only) act in `Track` on decoy-category
sources, each compared with itself at the previous update.
`rise_gate` (1/s): the decoy brightened by more than this relative rate; once
tripped it stays discounted until it leaves the view or the track is lost.
`separation_gate` (rad/s): the decoy's line-of-sight rate differs from the
track's by more than this. 0 disables a gate. A tripped decoy's signal is
multiplied once by `1 - decoy_resistance` (0 to 1). `track_fov_factor`
(above 0, at most 1) scales `field_of_view` in `Track` and on a Memory
re-acquisition; `Search` uses the full view and no gates.

Flags (`thrust_vectoring`, `gravity_compensation`, `target_accel_term`,
`bang_bang`, `radar_filter_without_clutter`) have value 0 or 1. `target_categories` is
an integer 0..15, a bit mask over the `world::category` values (bit 0 air,
1 ground, 2 decoy, 3 munition).

The P2 law options: `bang_bang` selects the laser-home mode (0 = proportional
navigation on the spot, 1 = bang-bang with `laser_dead_band`); `laser_dead_band`
(rad) is the pointing error inside which bang-bang commands nothing;
`impact_angle_bias` (rad) is the fixed-point dive-steering bias (0 = no bias);
`track_noise_range` (m) is the range below which the `track_noise` error scales
up as the target stops being a point (0 = no scaling region). A seeker that
cannot measure range must leave this at 0: the munition's `range` defaults to 0
with no unknown sentinel, which the scaler reads as "inside the region" and pins
at the 16x cap (W10's IR and an unsupported W13 semi-active cannot measure
range). Every shipped weapon.csv carries the keys; the values above are the
defaults.

`accel_rate_limit` is the autopilot's slew cap, in m/s^3: a value of 0
freezes the autopilot (the achieved acceleration never changes); it does
not mean "unlimited".

`self_destruct_after_loss` is how long a guided round flies after losing
its target before it self-destructs (`LostTarget`). A guided round's
seeker starts in `Search` at launch (W09): a round whose seeker never
acquires does not self-destruct until it goes ballistic (seeker `Off`
with no aim point, or `Memory` past `memory_time`), so the limit counts
from the loss, not from launch. A value of 0 therefore means "self-destruct
as soon as it goes ballistic" — not "at launch".

`falloff_shape` (W11) is the exponent of the blast's falloff: the damage at
distance d is `damage_at_centre * (1 - d / damage_radius)^falloff_shape`, so 1
is linear and a larger value drops faster; it must be above 0 (the shipped
default is 1). `damage_scatter` is the half-width s of the random factor in
`[1 - s, 1 + s]` the fuze multiplies each damage event by, drawn from the
munition's own random stream; it must be from 0 to 1, and the shipped default
0 draws nothing (the only random number in the outcome, and it never changes
whether guidance succeeded).

`hardness_factor_i` multiplies the damage against a target of hardness
class i (0 soft, 1 medium, 2 hard, 3 very hard); `category_factor_i`
multiplies it against a target of category i in `world::category` order
(0 air, 1 ground, 2 decoy, 3 munition). The fuze applies both
(`docs/plans/W11-fuze-and-damage.md`).

### Kind selectors

A selector is a row with `value` 0 and the lowercase word in the `unit`
column, e.g. `seeker,0,infrared,,tuning,invented for Viper`.

| Key | Accepted words |
|---|---|
| `propulsion` | `none`, `rocket` |
| `guidance` | `none`, `pronav`, `midcourse_pronav`, `fixed_point`, `laser_home` |
| `seeker` | `none`, `infrared`, `radar_active`, `radar_semi_active`, `anti_radiation`, `laser`, `imaging_infrared` |
| `fuze` | `impact`, `proximity` |
| `launch` | `rail`, `eject`, `ground_tube` |

### Shared tables

A table may come from another codename: add a row `<table>_from` with
value 0 and the codename in the `unit` column
(`cd0_on_from,0,gravel_medium,,tuning,invented for Viper`) and leave out
the local `<table>.csv` (having both is an error). The file read is
`data/weapons/<codename>/<table>.csv`; sharing does not chain, and only
the table files can be shared, not `weapon.csv`.

## Live tuning

Edit the files and restart. The console command `weapons.reload` (viper and
viper_headless) rebuilds the weapon library from this directory and prints the
number of weapons and the library fingerprint, or the loader error (it names the
file, and the key where the defect is in a row). It never changes a running world, because that would break replay; the
session compares the new fingerprint with the running world's library and
reports the result. A world that uses the library must be restarted to pick
up the new numbers.
