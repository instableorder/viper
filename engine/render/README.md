# engine/render

Vulkan 1.3 renderer (M5, DR-10): dynamic rendering, synchronization2, two
frames in flight, and a small render graph. The app hands it a `Scene` each
frame: one view for the flat screen (two for VR later, drawn in one pass
with multiview), the sun, and the aircraft's cockpit and HUD lines.

Passes, in order (timed with GPU timestamps, shown with F3):

| Pass | What |
| --- | --- |
| terrain upload | new terrain nodes: vertices and imagery from the staging buffer |
| transmittance + multiple scattering | atmosphere tables, only when the haze setting changes |
| sky view | sky radiance by direction for the eye (192 x 108) |
| aerial perspective | in-scattering and transmittance along each view's pixels, 32 x 32 x 32 per view |
| scene | terrain, sky, HUD, cockpit, combiner glass into an HDR target (RGBA16F, D32) |
| tonemap | exposure and ACES fit to the swapchain |
| debug ui | Dear ImGui overlay and console |

Conventions: positions are ECEF doubles on the CPU and reach the GPU
relative to the first view's eye (camera-relative, DR-03); depth is reverse-Z
with an infinite far plane (clear 0, test GREATER); lengths in the
atmosphere shaders are km.

* `terrain_renderer.*`: a quadtree on the theatre's geographic tiles. Every
  node is 64 x 64 cells (65 x 65 posts plus skirts) with one 256 x 256
  texture layer; a node splits while a cell would cover more than
  `lod_pixels` pixels and all four children are loaded. Nodes are built on
  worker threads from the baked heights and imagery (JPEG, stb_image), with
  material colours where there is no imagery, and evicted least recently
  used. Outside the theatre box the edge is extended (the sim's ground there
  is the ellipsoid, DR-12).
* Atmosphere: Hillaire, "A Scalable and Production Ready Sky and Atmosphere
  Rendering Technique" (EGSR 2020), Earth reference constituents; the sun
  from `sim/sun.hpp` (Astronomical Almanac low-precision formulae).
* `cockpit.*`: a placeholder cockpit built in code (glareshield, panel, HUD
  frame, sills, consoles, canopy arch), relative to the design eye.
* HUD (`game/hud` builds the lines): segments between body-axis directions,
  drawn at infinity (collimated), widened to constant pixel width, clipped
  to the combiner's field, before the cockpit so the frame covers them.
* Screenshots: `request_screenshot(png)` copies the next swapchain image
  (without the debug UI) and writes it once the GPU is done.

Shaders are GLSL in `shaders/`, compiled to SPIR-V at build time
(`viper_add_shaders` in `cmake/ViperDependencies.cmake`) and embedded.

The renderer reads presentation snapshots and never writes sim state (DR-02).
