# tools/aircraft

`f16_exterior.py` builds an original F-16C Block 50/52 exterior in Blender
from numbers in the script and exports it as glTF 2.0. `f16_paint.py` paints
its livery textures (numpy only).

```sh
# Blender 4.2 or newer
blender -b --python-exit-code 1 -P tools/aircraft/f16_exterior.py -- --out build/f16
# with preview renders (Cycles; --gpu picks OptiX/CUDA/HIP when present)
blender -b --python-exit-code 1 -P tools/aircraft/f16_exterior.py -- \
    --out build/f16 --render --gpu --samples 128 --res 2560x1440
# --tex 0 skips the painted livery, --subdiv sets the subdivision level
# or with the bpy wheel from PyPI: python tools/aircraft/f16_exterior.py --out build/f16
```

The export follows the modelling guide: every moving surface (stabilators,
flaperons, leading-edge flaps, rudder) hangs under a `hinge_*` empty at its
pivot with the arrow along the hinge axis, meshes carry a `_lod0` suffix, the
nav lights are `light_nav_l/r` empties and the nozzle exit is `pt_exhaust`.
Check it, and look at it:

```sh
python3 tools/art/check_model.py build/f16/f16c.glb
build/viper --model build/f16/f16c.glb      # Tab picks a hinge, -/= moves it
```

Not in the model yet, so the checker lists them as info: LODs 1-3, gear and
speed-brake hinges, gear/canopy/nozzle/hook animations, landing and taxi
lights, stores points. The pitot boom puts the nose 0.7 m ahead of the
guide's radome tip, a warning only. Materials are folded to the guide's
eight (`MATERIAL_ALIAS`).

Outputs in `--out`: `f16c.glb` (textures embedded), `f16c.blend`,
`f16c_base.png` / `f16c_normal.png` / `f16c_orm.png`, `f16c_rig.json` (hinge
pivot, axis and travel of stabilators, flaperons, LEFs and rudder, gear
contact heights and static pitch) and, with `--render`, PNG previews.

## How it is built

One quad control cage for Catmull-Clark subdivision: fuselage rings with
named feature vertices (spine, canopy sill, strake edge, trunk corner, keel),
with the wing and fin grown out of ring vertices so body, strake, wing and
fin are one skin. Canopy, flaps, flaperons and rudder are cut along edge
loops. The intake is a free-standing cowl with splitter plate and a diverter
slot that closes in a wedge. Nozzle, gear, pylons and small details are
separate named objects. The skin is unrolled into one square atlas (top,
mirrored bottom, fin sides, stabilators) and painted procedurally.

## Sources

* NASA TP-1538 figure 2 three-view and table I (US Government work, public
  domain): span 9.144 m, wing area 27.87 m², MAC 3.45 m, CG 0.35 MAC; plan
  and side outlines. The drawing's 15.09 m includes the pitot boom; radome
  tip to nozzle exit is 14.35 m.
* Published planform data: 40° leading-edge sweep, taper 0.2275, NACA 64A204.
* Public-domain USAF photographs (front, side, top, intake), used only to
  measure: side profile, intake size and lip rake, gear stations, static
  ground attitude (2.2° nose up), body and strake cross-section character.
* The paint follows public descriptions of the USAF two-grey scheme
  (FS 36118 / 36270 / 36375). Panel lines are plausible, not surveyed.

No geometry, texture or value comes from another simulator or 3D model.

## Frame

Origin at the FM reference CG. glTF: +Y up, nose toward +Z, pilot's right
toward -X. FM body axes (x fwd, y right, z down) = (gz, -gx, -gy).

## Limits

* Gear wells are not cut into the skin; the gear and open doors are separate
  objects to hide in flight.
* Gear stations come from the side photo (nose 4.68 m, main 9.08 m aft of
  the radome tip) and may differ slightly from `data/fm/estimated/f16_gear.csv`.
* Cockpit is a dark tub with a seat and pilot block, stabilators and ventral
  fins are simple aerofoil slabs, no speed-brake or gear animation rig yet.
* First paint pass: one 4096 atlas (about 4 mm per texel), underside
  mirrored, some lower-forebody panel lines wander.
