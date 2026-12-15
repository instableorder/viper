# tools/aircraft

`f16_exterior.py` builds an original mid-detail F-16C Block 50/52 exterior
in Blender from numbers in the script, and exports it as glTF 2.0.

```sh
# Blender 4.2 or newer
blender -b --python-exit-code 1 -P tools/aircraft/f16_exterior.py -- --out build/f16
# with preview renders (Cycles; --gpu picks OptiX/CUDA/HIP when present)
blender -b --python-exit-code 1 -P tools/aircraft/f16_exterior.py -- \
    --out build/f16 --render --gpu --samples 128 --res 2560x1440
# or with the bpy wheel from PyPI: python tools/aircraft/f16_exterior.py --out build/f16
```

Outputs in `--out`: `f16c.glb`, `f16c.blend`, `f16c_rig.json` (hinge pivot,
axis and travel of each moving part: stabilators, flaperons, LEFs, rudder,
speed brakes) and, with `--render`, PNG previews.

## Sources

* NASA TP-1538 figure 2 three-view (US Government work, public domain):
  overall length 15.09 m, plan and side outlines read at 300 dpi.
* NASA TP-1538 table I: span 9.144 m, wing area 27.87 m², MAC 3.45 m,
  reference CG 0.35 MAC. With the published taper (0.2275) and 40° sweep
  this gives a 4.97 m centreline chord and a straight trailing edge, which
  matches the three-view.
* `data/fm/estimated/f16_gear.csv` for gear stations and track, so the
  model's wheels sit on the flight model's contact points.

No geometry, texture or value comes from another simulator or 3D model.

## Frame

Origin at the FM reference CG. glTF: +Y up, nose toward +Z, pilot's right
toward -X. FM body axes (x fwd, y right, z down) = (gz, -gx, -gy).

## Limits

Mid detail (about 41k triangles), no textures, panel lines or cockpit
interior; wing and fuselage are separate overlapping meshes, not one
watertight skin. It is a placeholder and a dimensional reference, not a
final art asset.
