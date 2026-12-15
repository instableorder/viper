# engine/render

Vulkan renderer. M2 has a single pass: clear the swapchain image (dynamic
rendering, synchronization2 barriers, two frames in flight) and draw the
Dear ImGui debug UI on top:

* an overlay with sim tick, tick rate, tick and frame time, frame rate,
  entity count, the interpolated player state and the validation counters;
* the tuning console (` or F1): the `sim::Console` commands plus the app's
  own (`save`, `load`, `pause`, `resume`, `timescale`, `fullscreen`, `quit`),
  tab completion, history, and the live session log.

The renderer reads presentation snapshots (`sim::PresentationBuffer`) and
never sim state (DR-02). The render graph of views (DR-10) replaces the pass
in M5.
