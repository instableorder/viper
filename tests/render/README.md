# Renderer checks

CI takes two screenshots of the committed Nellis test theatre with lavapipe
(Mesa's software Vulkan driver) under Xvfb, with the validation layers on,
and compares them with the reference pictures in `golden/` using
`viper_image_diff` (built from `image_diff.cpp`):

| Picture | Command line |
| --- | --- |
| `runway.png` | `viper --screenshot runway.png` (on the runway, engine running) |
| `air.png` | `viper --air 36.20,-115.08,6000,30,350 --screenshot air.png` |

Both are 1600 x 900 (the default window). The sim runs in real time while
the screenshot is taken, so two runs differ slightly (HUD digits, terrain
streaming); the comparison allows a mean difference of 1/255 and 0.5 % of
pixels differing by more than 16/255.

When a change is meant to alter the picture, take the two screenshots the
same way (see the "Screenshots" step in `.github/workflows/ci.yml`; on a
machine without lavapipe, CI's uploaded `screenshots` artifact has them),
look at them, and commit them here with the change.
