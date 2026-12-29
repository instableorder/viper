# Renderer checks

CI takes two screenshots of the committed Nellis test theatre with lavapipe
(Mesa's software Vulkan driver) under Xvfb, with the validation layers on,
and compares them with the reference pictures in `golden/` using
`viper_image_diff` (built from `image_diff.cpp`):

| Picture | Command line |
| --- | --- |
| `runway.png` | `viper --paused --screenshot runway.png` (on the runway, engine running) |
| `air.png` | `viper --paused --air 36.20,-115.08,6000,30,350 --screenshot air.png` |

Both are 1600 x 900 (the default window), taken with the sim paused at its
first state so the picture does not depend on how fast the machine renders;
two runs on the same machine give the same pixels. The comparison still
allows a mean difference of 0.5/255 and 0.1 % of pixels differing by more
than 16/255, for small differences between Mesa versions. Both pictures use
the default 4x MSAA. The present ones were taken on a GeForce RTX 5090, whose
pictures are 0.34 (runway) and 0.14 (air) away from lavapipe's.

When a change is meant to alter the picture, take the two screenshots the
same way (see the "Screenshots" step in `.github/workflows/ci.yml`; on a
machine without lavapipe, CI's uploaded `screenshots` artifact has them),
look at them, and commit them here with the change.
