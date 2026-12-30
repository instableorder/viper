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

## Many views in one run

`viper --views FILE --views-out DIR` works through a list of views and quits. For each it waits until terrain and
clouds have settled, times 60 frames and writes `NAME.png` and a row of GPU times into `DIR/rows.jsonl` (the rows of
`--bench`, tests/bench/README.md). A view takes a few tenths of a second, a new sky up to three seconds more: its light
is made anew.

A line of the file is a name, and what is different from the command line:

```
# comments
decks-low   --clouds-weather decks --view 36.12,-115.18,3600,250,10 --exposure 13.5
decks-dusk  --clouds-weather decks --view 36.12,-115.18,3600,250,10 --utc 2026-06-22T02:15
```

`--two-eyes` draws both eyes of a headset, 3560 x 3560 each, without there being one, and shows the left: pictures and
times as in VR, but without cockpit and hidden-area mask.

Two runs of one build give the same pictures but for single pixels, so the pictures of a change can be judged by a run
before and one after it:

```sh
tests/render/compare_views.py BEFORE AFTER --sheet changes.jpg    # needs numpy and Pillow
```

The times of two such runs mostly agree to a few hundredths of a millisecond, but now and then a run comes out a
millisecond or more slower with nothing in it to show that: for what a change costs, run both programs in turn with
`tools/bench/ab.py` (tools/bench/README.md).

`skies.views` has every sky, from under or beside its clouds and from above. `tools/local/check.sh skies` runs it, with
validation layers, and shows what has changed since the last time: once before a change to the renderer, once after it.
CI has no graphics card and cannot make most skies in any useful time: `ci.views` has one small one, for the passes.

## A picture knows its view

Every picture that F12, `--screenshot` or `--views` writes holds the options that show it again: place, direction, field
of view, date and time, exposure and sky (PNG text `viper`; everything behind a `#` is for people). `viper --like
PICTURE` starts there, without the cockpit; options behind it change the view, `--exposure 0` gives back the automatic
exposure. In a list of views `--like` works, too.
