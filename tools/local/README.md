# Local checks

`tools/local/check.sh` runs, on the owner's machine, the checks CI cannot:
real GPU with validation layers, the headset, and a capped terrain bake
(DR-62; the repository is public, so there is no self-hosted runner).

```
tools/local/check.sh              # build test lint models gpu
tools/local/check.sh gpu          # one step
tools/local/check.sh vr           # asks first; SteamVR running, headset on
tools/local/check.sh bake         # asks first; shows memory and disk, caps workers and memory
tools/local/check.sh --help
```

Each step logs to `build/local-check/<time>/<step>.log`; the run ends with a
PASS/FAIL/SKIP table and exits 1 if a step failed. Checks that a checkout does
not have yet are skipped with a note, so the script works on any branch.
The bake defaults (4 workers, 22 GB cap) come from the 30 GB machine that
froze on a 16-worker level-13 bake; override with `VIPER_CHECK_BAKE_JOBS` and
`VIPER_CHECK_MEM_GB`.
