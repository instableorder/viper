# Art tools

## check_model.py

Validates a `.glb` against the modelling guide (frame and scale, names,
unapplied transforms, hinge arrow directions, budgets, textures, materials,
animations, cockpit controls and displays). Python standard library only.

```
python3 tools/art/check_model.py assets/aircraft/f16c/f16c_exterior.glb
python3 tools/art/check_model.py cockpit.glb --kind cockpit --complete
```

* `--complete` makes missing LODs, hinges, animations, lights and reference
  points errors; without it they are only listed as info, so a work in
  progress can pass.
* `--strict` fails on warnings too. `--json` for machine output.
* Exit 0 clean, 1 errors, 2 unreadable file.

`python3 tools/art/test_check_model.py` runs the tests (models built in
memory; no binary fixtures in the repository).

## import_f16.py

Makes the two models the game flies with from the modelling agent's
deliveries (not in the repository) and puts them into `~/.cache/viper/models`,
where `viper` finds them: the cockpit with the jet around it, and the jet for
the bandit and the main menu. Needs numpy, Pillow and etcpak (all three are in
`tools/terrain/requirements.txt`).

```
python3 tools/art/import_f16.py \
    --cockpit F16C_Cockpit_LOD0.glb --airframe F16C_Block50_LOD0.glb
viper --fly              # the new cockpit; --cockpit none: the placeholder
viper --fight            # the bandit is the new jet
```

Nothing moves yet: the parts are merged by material and the gear is up.
The pilot's eye is the delivery's `pt_eye_design`; in flight, F6 moves the seat.

## cockpit_blockout.py

Builds the F-16 cockpit blockout (greybox, crude fight step S8) in Blender
and exports it: design eye, MFD and DED display quads, HUD frame and
`glass_hud` combiner, consoles, seat, stick, throttle, pedals, gear handle,
MFD and ICP buttons as `ctl_` pivots with `hit_` boxes, all named by the
modelling guide. Positions are estimates from public photos around the
measured design eye; it stands in until the hand-made cockpit replaces it.

```
blender --background --python tools/art/cockpit_blockout.py -- \
    --out build/cockpit/f16c_cockpit_blockout.glb --blend build/cockpit/f16c_cockpit_blockout.blend
python3 tools/art/check_model.py build/cockpit/f16c_cockpit_blockout.glb --kind cockpit
viper --fly --cockpit build/cockpit/f16c_cockpit_blockout.glb
```

`python3 tools/art/cockpit_blockout.py ...` works too with the `bpy` module
from pip (Blender 5.x). The `.glb` is not committed (binary art location is
still open); the script makes it in a second.
