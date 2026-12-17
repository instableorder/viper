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
