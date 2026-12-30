# engine/render

Vulkan 1.3 renderer (M5, DR-10): dynamic rendering, synchronization2, two
frames in flight, and a small render graph. The app hands it a `Scene` each
frame: one view for the flat screen (two for VR, drawn in one pass with
multiview), the sun, and the aircraft's cockpit and HUD lines. For VR the app
also hands it the two eye images of the OpenXR swapchains (`EyeOutput`,
from `engine/xr`): each layer of the scene target is tonemapped into its eye
with its own HUD, and the window shows the left eye (a blit, cropped to the
window's shape). The headset sets the pace, so the window only gets a
frame when one of its images is free.

Views (R1): besides the main view (the window, or both eyes), a `Scene`
can carry `extra_views`: `ViewSpec`s with a name, a camera, the features to
draw, a size, a quality (render scale) and a refresh rate. Each gets its own
scene target, frame uniforms and an RGBA8 output image, drawn when due
(`rate_hz`, 0 = every frame) and shown in the debug UI with
`view_texture(name)` (an ImGui texture id). Work that does not depend on the
view (atmosphere tables, terrain uploads, the exposure) runs once per frame;
the sky frame and the haze volume follow the main view's eye. Pipelines are
cached per target format, so a view with another format costs one build the
first time. The app's `--mirror` (console `render mirror on|off`) adds a
rear-view mirror as the test case. The number of passes is not limited (the
timestamp pool grows).

*Counting triangles* (`--count-triangles`, console `render count-triangles on`, or F5): the GPU counts for the ground, the city
(`stress`), the cockpit and so on what it was given, how many of these were in view of each eye, and how many pixels it shaded: in F3,
F5, the log every 5 s and the rows of `--views` (`counts`). What the GPU itself picked to draw is in it, and so is what lies hidden
behind something nearer: that takes vertices, but no pixels. Few pixels for each triangle in view mean that detail is too fine to be
seen. A feature is counted by itself through `RenderGraph::count`.

*Seeing triangles:* the debug views `lines` (the mesh over the picture; it fades where triangles get smaller than some 60 pixels) and
`triangle-size` (red: a pixel or less, yellow: 11, green: 128 and more), with `--debug-view`, the console or F5. The ground, the
city, the cockpit and models are then drawn by versions of their own fragment shaders (`+TRIANGLES`, `triangles.glsl`), which know where
in its triangle a pixel lies (`VK_KHR_fragment_shader_barycentric`; without it the picture stays as it is). A new mesh gets
both by naming its shader through `TargetFormat::mesh_shader` and ending it with `with_triangles`.

Passes, in order (timed with GPU timestamps, shown with F3):

| Pass | What |
| --- | --- |
| displays | the cockpit display images (`Scene::displays`), once a frame before the views |
| terrain upload | new terrain nodes: slot records, heights and imagery from the staging buffer |
| terrain shadows | horizon-angle cache of new nodes and of drawn nodes whose sun azimuth has moved half a degree, at most 32 jobs a frame in total (`terrain_horizon.comp`) |
| stress clear, stress cull, stress readback | with `--stress`: the commands and counts of the stress scene's GPU cull, one cull against the union of the main view's eye frusta (`stress_cull.comp`), and its counts copied back for the overlay and the bench |
| shadow clear, shadow cull N, shadow draw N, shadow readback | with `--stress-shadows`: per level of the sun maps a cull of the casters and a depth-only draw; no pass in a frozen frame, below 3 degrees of sun or above the maps' reach |
| transmittance + multiple scattering | atmosphere tables, only when the haze setting changes |
| clouds light | with clouds: a part of their light volumes, while the sun moves (below); their shade on the ground (`clouds_shade.comp`), read by every lit surface of the scene (`cloud_shade.glsl`) |
| clouds made | with the clouds around the aircraft: a piece of what comes into one of their boxes, or of what the weather has changed (below) |
| sky view | sky radiance by direction for the eye (512 x 192, all round, rows concentrated at the horizon) |
| sky irradiance | ambient light from the sky and ground, as spherical harmonics (9 coefficients) |
| aerial perspective | the haze volume: in-scattering and transmittance by direction and distance from the eye, 128 x 64 x 32, aligned with the sky (azimuth from the sun, elevation from the horizon) and shared by all views |
| scene | the cockpit, the stress scene (`--stress`), terrain, backdrop, models, sky into an HDR target (RGBA16F, D32), 4x MSAA, what hides much before what it hides; then a blended phase, the nearest last: fires, model blend parts, cockpit glass |
| clouds march, clouds far, clouds far keep, clouds tiles, clouds behind, clouds upsample | with clouds, on the main view: near clouds ray marched at a fraction of the target's size; a ninth of the far ones, once for all eyes, and the rest found again from the last frame (a compute job: a few rays at the horizon look several hundred times, one look after the other, and pixels, which are finished in order, had to wait for them; `QualityNumbers::far_steps` is the most, with fewer small clouds at the horizon fray); which tiles of the picture show any of that; the scene behind them, small and blurred; then all laid over the scene colour by its resolved depth (below) |
| clouds shared | in a headset, after `clouds march`, which then ends 400 m from each eye: near clouds from there to the far view, once for both eyes (`clouds_shared.frag`). They see them a quarter of a pixel apart there, and less beyond |
| clouds march, clouds smooth, clouds behind, clouds upsample | the same without a far view (`--no-clouds-far-view`, and the qualities `film` and `reference`): one march sees all clouds, far ones are collected over the last frames |
| fires | with `Scene::fires`: the smoke and flames of fires on the ground, laid over the clouds; for an eye higher than where clouds begin they are drawn in the scene pass instead, in its blended phase, under the clouds (below) |
| resolve | MSAA samples averaged with weights that keep bright edges smooth (Karis 2014); velocity takes sample 0. After the clouds, so that edges in front of them are smooth, too |
| tonemap | ACES fit and dither to the swapchain |
| hud | HUD lines on the swapchain at full resolution, where the combiner glass is seen |
| (per extra view) scene, resolve, tonemap | the same passes into the view's target and output |
| exposure | meters the scene (luminance histogram) and sets the next frame's exposure; last of the scene passes, so it sees the clouds |
| ui | the product UI (RmlUi documents: menus), when the app rendered any this frame |
| debug ui | Dear ImGui overlay and console |

Code layout: `renderer.cpp` owns the frames in flight, the views (target,
uniforms, frame sets) and puts the passes in order. Terrain, atmosphere,
cockpit and HUD implement one interface (`src/feature.hpp`, R2): `extract`
(copy what they need from the scene, cull per view), `prepare` (once per
frame, within a CPU time and upload budget), `scene_uses`, `draw_scene` and
`draw_blended` (inside each view's scene pass; every feature's blended draws
come after all opaque ones), `add_overlay_passes` (over the scene colour, whose depth is resolved by then,
before the colour is) and
`add_output_passes` (after tonemapping, on the window or an eye). Each feature has a bit (`features::kTerrain`, ...)
that views select. Modules in `src/` own their GPU resources, pipelines and
descriptor sets:

| Module | What |
| --- | --- |
| `context` | shared device helpers: frame set layout, descriptor pool, samplers, `TargetFormat`, `FormatCache` (pipelines per format), the material table |
| `feature` | the feature interface and the contexts passed to it |
| `material_table` | the bindless material table (set 2): texture slots, fixed samplers, material records |
| `view_target` | the scene target: HDR colour, depth (kept, resolved with MSAA) and optional velocity, one layer per view, sized by the render scale |
| `atmosphere` | the four atmosphere tables, sky irradiance, their compute passes, the sky |
| `exposure` | automatic exposure: metering pass and the exposure buffer every shader reads |
| `resolve_pass` | the MSAA resolve |
| `terrain_pass` | the terrain streamer (`terrain_renderer`), its upload pass and pipeline |
| `hud_pass` | HUD segment buffers and the line pipeline (drawn on the output) |
| `stress_pass` | the stress scene (`features::kStress`, `--stress`): one vertex and index buffer of meshes, an instance table, one GPU cull per frame and indirect draws (below) |
| `edge_rate` | coarser shading towards the edge of a headset's view (below) |
| `clouds_around` | the clouds of a weather that is not the same everywhere, in boxes around the aircraft (below) |
| `clouds_field`, `clouds_kit` | what the march reads, whoever has made it; what makes it: the compute shaders and their sets |
| `clouds_pass`, `clouds_weather_pass` | the clouds of one sky (`features::kClouds`, `Renderer::set_sky`): the field and its light volumes; the march, the far view and the depth-aware upsample (below) |
| `fire_pass` | fires on the ground and their smoke (`features::kFires`, `Scene::fires`): volumes marched ray by ray (below) |
| `display_pass` | cockpit display images (`Scene::displays`: MFDs, DED): 2D lines drawn into mipmapped images in the material table, before the views |
| `cockpit_pass` | the placeholder cockpit mesh, opaque and glass pipelines; its screens show the display images |
| `tonemap_pass` | scene target layer to an output image (the window's swapchain or a VR eye), or a debug view |
| `screenshot` | copy of the output before the debug UI, written as PNG |
| `ui_layer` | the Dear ImGui backends |
| `rml_pass` | RmlUi's render interface for the product UI (`engine/ui`): geometry and texture uploads, draws recorded during `Rml::Context::Render()`, one `ui` pass on the window; no clip masks, layers or filters yet |

The stress scene (`stress_pass`, PR 1 of the visual-fidelity slice, DR-56) is the renderer's first
GPU-driven draw path, built to be what `ModelPass` later moves onto. `StressContent`
(`stress_content.hpp`) holds meshes and instances with no idea where they came from; the stress
scene file (`stress_scene.hpp`, written by `tools/stress/extract_osm.py`) is the first thing that
builds one. Meshes are *unique* (a building, a piece of road) or *instanced* (a tree
crown: one `vkCmdDrawIndexedIndirect` whose instance count the cull writes, a visible list the
vertex shader reads). The unique ones are culled and drawn in blocks of up to 64 neighbours of like
size (`stress_blocks.hpp`), one indirect draw for each kept block, compacted by the
cull into `vkCmdDrawIndexedIndirectCount`; every vertex names its instance. With a draw for each
building, up to 218,000 in view, a city cost 0.6 to 1.3 ms more, nearly all of it for the draws
themselves. One cull per frame against the union of the main view's eye frusta, with a
distance limit and fade for instanced meshes (`RenderSettings::stress_tree_distance_m`, reported
in `StressStats` and the bench row), and a size limit for buildings and ribbons
(`RenderSettings::stress_min_pixels`): one that would cover fewer pixels than that is not drawn,
since the aerial photo under it shows it already; buildings sink into the ground just before. The cull
drops a block once that holds for all of it, the vertex shader what is too small in a block that stays.
An instanced mesh may name a *far mesh*: the cull
sends instances shorter than `RenderSettings::stress_tree_far_pixels` on screen to that mesh's
draw instead (a 6-triangle crown for the 24-triangle one). Faces are flat and take the normal of
their triangles' first vertex (`flat` in the shaders), so triangles share vertices: a box has 8.
Extra views (`--mirror`) do not
select the feature. Instances
are in the scene anchor's tangent frame (east, north, up, floats, DR-03) and reach the GPU with
the frame's rotation and its offset from the view's reference eye in the push constants.
`stress_cull.cpp` is the CPU form of the cull's arithmetic, and `--stress-verify` compares the
two every frame. The device features: `multiDrawIndirect` (core)
and `VK_KHR_draw_indirect_count` are enabled where the GPU has them and required by nothing at
start; `Renderer::add_stress_scene` fails loudly (exit 5) without the first if there are unique
meshes, and without the count extension the blocks' draws are one fixed-size
indirect draw of every block's slot, the unused ones empty.

Sun shadows of the scene (`--stress-shadows`, off by default) are maps looked along the sun over
the scene's ground plane (`stress_shadow.hpp`, the CPU form of the projection, the cull and the
lookup): up to six depth levels of 512 m to 16 km around the eye, snapped to their own texels
(`stress_sun_maps`, D16, D32 where D16 does not filter). All levels in use are drawn every frame
(`--stress-shadow-freeze` draws them once), each with its own cull (`stress_cull.comp` built with
`SUN_CASTERS`: blocks with buildings whose shadow is at least a texel, in the
farthest level `--stress-shadow-far-texels` (more is cheaper, but distant suburbs get visibly
brighter); in the two farthest levels buildings under 15 m only within 200 m of the view
(`--no-stress-shadow-view-cull`: all around); trees only with
`--stress-shadow-trees` and in the four fine levels) and a depth-only draw (`stress_shadow.vert`).
The terrain and the scene's surfaces receive them through variants of their fragment shaders
(`sun_visibility.glsl`: four comparison fetches along the pixel's long axis), used in the main view
only while there is a map to read; the default shaders are unchanged. Trees receive nothing: they are
drawn with the default shader.

The clouds (`clouds_pass`, DR-56) are laid over the scene (`add_overlay_passes`). `Renderer::set_sky` makes the field of one
sky (`clouds::Weather`, `clouds_weather.hpp`) on the GPU, which takes 0.3 to 0.7 seconds: at start (`--clouds`,
`--clouds-weather`) or in flight (console `render sky NAME`, F5), where the frame stands still that long and the old
field goes first. The same sky is the same every time.

*Where it lies.* The field is flat. A point of the world is brought straight down to the ellipsoid and
from there onto the plane that touches it at the anchor over Las Vegas (`CloudRay` in
`shaders/clouds_ray.h`, `field_eye` in `clouds.hpp`). Each eye's place on it is worked out in doubles,
less whole repeats, and is in the view uniforms, so a cloud has one place whatever eye looks at it. The planet is the
atmosphere's sphere.

*The field* (`clouds_weather_pass`) holds water. The GPU spreads water in the air by eddies of every size, 20 km to 40 m, and cloud is where there is
more than the air can hold. That is the turbulon cascade of STEAM (MIT, `licenses/STEAM.txt`), on the GPU in about
0.3 s (`clouds_weather_eddies.comp`): large eddies are flat, small ones round, each weaker than the last. Every
kind of cloud has its own way on top of that, all in `clouds_weather_store.comp` unless said otherwise:

| Clouds | How |
| --- | --- |
| banks, layers, broken cloud | the eddies alone; where the air lies still small ones are held down, so banks stay smooth; in the moist air round them hangs thin cloud, torn to wisps (`smoke`, `Weather::wisps`) |
| a sky that closes (`changing`) | shapes, by place: a map (`clouds::places`) says how many cumulus there are, how high they grow and begin, and how far a sheet of low heads has closed (`Low`, `opened`; `PLACES` in the shader). Cumulus begin small, the sheet opens along its seams |
| closed stratus, stratocumulus | rolls with thin seams between them that are bright from below, and broad swells. `overcast`, `decks`: shapes, the rolls are made of low round heads side by side, as on cumulus but pressed flat (`rolled`), and stand out twice as far where clouds grow (`Weather::growth`); `high-fog`: a top and a base with heads on them, which the eddies roughen (`deck`) |
| cumulus, congestus, streets | shapes, see below: clusters of turrets on one base, as many and as high as the eddies wider than 500 m have made the air wet there; most stay flat, few grow into towers |
| a closed field of congestus | shapes: ranges some kilometres wide with deep valleys that end in cloud, the same turrets on them, mist in the valleys |
| cumulonimbus | shapes: a column of heads and an anvil that runs into it, silky and without small eddies; sheets of what is left of dried-out towers round it; a lone storm stands in every other repeat of the field only |
| nimbostratus | as `overcast`, but calmer, 2.3 km deep and so dark from below, over mist |
| altostratus | a second storey of the same field, whole inside whatever the eddies do; its base is nearly level, its top goes up and down in folds some kilometres long, so light comes through in soft patches where it is thin (`folded`, `Weather::bank_folds`); the clear air under it is not stored (`air` in `clouds_weather.glsl`) |
| altocumulus | in the second storey: small heads in waves across the wind, thinner towards their rims (`small_heads`) |
| altocumulus castellanus | in the second storey: turrets of unequal height on level bands along the wind (`castles`) |
| lenticularis | in the second storey: plates one above the other, blunt against the wind, streaming out behind (`lenses`); they fade out up to 170 km away (`Weather::reach`) |
| cirrus, cirrostratus, cirrocumulus | what they scatter mostly goes on down, so clouds under a closed veil are lit white, not left to the blue sky (`veils_let_through`). No volume: maps of how deep the ice is (`clouds_veil.comp`: threads that trail from heads), one look for each pixel of the far view that is marched, or in the last step for those under the eye (`clouds_veil_ray.glsl`), and a shade on all below (`clouds_veils.glsl`). Half of what meets ice goes on within a degree or two of the sun, the rest is spread wide (`veil_lit`): so the sun is a small bright disc behind a thin veil, and a pale one in an evenly grey sky behind a thick sheet. The ring of 22 degrees that some crystals make is mostly faint, and left out |

The field is 2048 x 2048 x 128 voxels of 20 x 20 x 25 m, or 1024 x 1024 x 256 of 40 x 40 x 45 m for deep skies
(`coarse=4`: a 64th of that, made in a fifth of the time, for tests without a graphics card), and repeats every 41 km. Eddies too small for it are added near the eye from a small tile. Beside it there are maps of how far it is to
the next cloud (`clouds_weather_clear.comp`), and volumes of the light, which repeat with it, so nothing scrolls with the aircraft: how much
cloud there is towards the sun, how open each place is to the sky and the ground (`clouds_weather_sun.comp`, `clouds_weather_open.comp`), and
light that has met many droplets (below). While the sun moves a part of them is renewed in each frame; when it jumps, all.

*Heights* (`Weather::base`) go by the ground of southern Nevada, where valleys lie at 2,000 ft and the highest peak at 11,800 ft. Cumulus
begin at 9,000 to 10,500 ft, as over a desert: hardly any mountain reaches them. Closed decks lie at 4,900 to 6,600 ft, so that peaks stand
out of them and there is room below; `high-fog` fills the lowest valleys only. Clouds do not know of the ground: where it is higher
it cuts through them.

*Cumulus as shapes* (`Shape` in `clouds_weather_store.comp`, `CLOUD_SHAPES` in the march). Water that thins out over a
voxel or two cannot make a hard rim, so of these clouds the field holds a shape instead of water: how far inside a cloud
a place lies, and how crisp the cloud is there: 1 heads that still grow, dense right behind their rim; a half calm walls;
0.09 remains that dissolve, thin and in fibres. Each is a pile of balls on balls (after Bouthors and Neyret, 2004): six
turrets some hundred metres wide share a flat base, three stand high and apart, with clefts between their heads, the others
lean on them; a turret is a pile of a few bubbles, each of them carries lobes, and those
carry knobs, wide ones narrower knobs again. A large cloud is many turrets grown together, not wide ones (`Weather::size`: how wide
groups are). They are not blended into each other: sharp creases
between round heads make puffs, soft joints look molten. Crowns are fresh and stand far out, flanks and old turrets are
flatter and softer. Knobs too small for the field come out of the small tile, twice as fine again right before the eye.
The skies without cumulus are drawn by a shader without any of this.

*Light that glows* (`Weather::glows`, `CLOUD_GLOWS` in the march; cumulus always have it, and broken cloud, banks, layers,
`overcast`, `decks`, `rain` and the sheet of `front-near`) follows what light does in droplets. Its numbers are fitted to pictures of the same clouds made by following light from
droplet to droplet, thousands of ways to a pixel: cumulus agree to 3 to 8 of 255 levels, sheets to 4 to 12 (with `weather_lit`, which the
other skies have, 9 to 28). It has two parts. Sunlight that has met up to four droplets shows what is small (`weather_glow_lit`): each
meeting spreads it as Draine's phase function says. Light that has met many goes every way alike (`clouds_weather_thrown.comp`): a volume
holds how much of it there is of the sun, of the sky and of the ground, gathered anew from around each cell until it has got everywhere.
It begins with a guess. Flat closed layers begin with the light in sheets as wide as the sky (`in_layers`): between two decks light goes to
and fro so often that it would take hundreds of rounds to find out how bright it is there. Not so towers, whose sides let light out.
It reaches the eye from far deeper than one sees, which is what lets a cloud glow and keeps shade grey instead of blue. Through a thin rim
it comes from all sides, most of them open sky or ground: so a head is greyer at its rim than the cloud behind it
(`weather_glow_through`). Half of the light that meets a droplet goes on within a few degrees: it shows what lies behind a thin cloud,
but blurred. The march does not know the ground, so its transmittance holds all that shows through, and the last step takes a part of that
from a blurred image of the scene (`clouds_behind.frag`). With an average ground instead, thin cloud was a dark stain on light desert. At start that takes 14 frames; then, while the sun moves, a 512th of it in each frame. Sheets lit like this hold four times as
much water, up to what rising air can give, or thin ones would be grey and see-through.

*Thin soft cloud* (`Weather::soft`) is air that lacks less than 0.9 g/kg to be cloud: it takes a little light, the
less the drier it is. So it lies round banks and storms and in the gaps of a layer. How much there is stands in a
coarse volume of its own (`clouds_weather_soft.comp`). A ray lays it down after the other clouds, in a loop of its own
(`weather_add_soft`): with it in the march every step of that took longer. The pieces it is laid down in end at the
same distances for the rays beside it, and a second map of clear air says where there is none.

*The sky at the horizon* is a little green in clear air: blue has been scattered out of light from far away, and of red hardly any was
scattered to begin with. The three colours the tables are made with are not to blame, the whole spectrum gives the same. Pictures show less of
it, so far away air sends less green (`less_green` in `atmosphere.glsl`), for the sky and for the haze before mountains and clouds alike.

*Mist* (`Weather::sight`: how far one sees through it and the air together; clear air alone ends at some 220 km) is part of the air (`atmosphere.glsl`, `FrameUniforms::mist`), not of the
clouds: it is as thick everywhere up to the clouds' base and ends at their tops, in all tables, so sky, ground, sun
and clouds agree. Under closed cloud the light on the air is what gets through, and comes from all sides
(`FrameUniforms::air_shade`). The automatic exposure goes by how bright white is under what the clouds leave of
the light (`exposure.comp`): by the picture alone a closed deck comes out grey, as snow does in a camera. Between two closed decks it is
brighter than that says, for light goes to and fro (`LightLeft::again`). In thick mist, where all is as bright as the mist, the picture
alone is right. The air between two decks gets that light, too, or far clouds would vanish in a dark blue band. The haze volume is too coarse to know that a cloud's base hides the bright air over it: for an eye under closed cloud
that air is as dark in it as under the cloud (`atmo_aerial.comp`).

*By place.* Where the sky is not the same everywhere, neither is the light on the air: `clouds::air_over` says for each place of the map what the
clouds over it leave and how much mist there is, and the haze volume and the sky-view table look it up along their way
(`air_places.glsl`). The frame's own numbers are those over the eye: the exposure goes by them. All other skies use only these.

*Around the aircraft* (`Weather::around`, `clouds_around`, `CLOUD_BOXES`). A square that repeats after 41 km cannot hold fair weather here and rain
there. These skies lie in six boxes, one in the other, all around the first eye (`shaders/clouds_boxes.h`). Each is twice as wide as the one in it and its
voxels are, too, from 20 m within 8 km to 640 m at 260 km: what is farther away is stored more coarsely and looks equally fine, no voxel wider than some
9 pixels of a headset. One volume holds all of them, one over the other, 1.1 GB, as much as one of the other skies takes. At its rim each is blended with the next.

- *What stands where* comes from a map of 64 x 64 places over 655 km (`clouds::Place`: how many cumulus, how closed a sheet, how high and deep, how far one
  sees, the same for middle cloud, how much veil above). It is the app that fills it from the weather model (`apps/viper/weather_sky.*`). All clouds are shapes that need no more
  than the numbers of their place (`clouds_low_shapes.glsl`), so any part of any box can be made at any time, and always comes out the same.
  No two groups of them begin at quite the same height (`uneven_base`): some 100 ft from one to the next, at times 300, less where clouds are low, and the
  bases of old ones lie higher and are frayed. A closed sheet is nearly level. In the map a place without clouds has the height of those next to it
  (`app::with_heights`), or they would sink to the ground at the edge of every field.
- *Flat banks* (`Place::banks`, `clouds_banks.glsl`) are cut out of air that eddies have stirred, as in the skies `banks` and `broken`: the eddies fray the rims
  and leave the middle calm. One square of it is made at the start (`clouds_boxes_stirred.comp`) and looked up like noise, bent another way at every place so
  that nothing repeats. How dry it has to be for a share of the sky to be cloud is known from many columns of it (`CloudsAround::as_stored`). Their tops are
  so smooth that the cells of light would show as ripples: right under the rim it is taken from a cell lower (`weather_calm`).
- *They move with the aircraft* a tile at a time. Along the ground each box repeats after its own width, so what comes in on one side overwrites what is left
  behind on the other. A strip is made in small pieces over some seconds, clouds first, then their light, before it is used (`VIPER_BOX_USED`). That takes
  0.16 ms a frame on average at 500 kt. After a jump all of it is made at once, about a second.
- *The weather goes on* (`Renderer::set_places`): strips in which the map has changed by what one could see are made anew in their place, one after the other.
  Cumulus begin small, so nothing pops up. The wind carries all of them over the ground (`Scene::cloud_drift`).
- *Light.* A box begins with what the next wider one holds and refines that, which takes a tenth of the work. Its cells are four voxels wide: in the wide boxes
  crests of cloud lie between them and would be dark, so there the light is corrected by how far a place lies behind the true rim, and
  behind the one the cells know (`weather_glow_thrown`).
- *Middle cloud* is a second sheet at a height of its own (`middle_sheet`): flocks of small heads at first, one smooth grey layer where it covers the sky. Before rain the
  cirrostratus over it gets so thick (`Place::lid`) that the sun is a pale patch. What several sheets hold back of the light adds up as resistances do, as light goes
  to and fro between them (`clouds::air_over`).
- *Missing:* storms with anvils, fog on the ground, rain one can see falling.

*Far clouds* (beyond 3.5 km) are marched into one image for both eyes that is as fine as the middle of a headset's
image and stays where it is while the head turns; one in nine of its pixels is marched in each frame, the others
are found again by their distance. The last step lays it behind the near clouds at full size
(`clouds_upsample.frag+FAR`). A ray may be in the midst of a cloud there: it goes on with what the near clouds have left of the light
(`weather_left_before`), or a line would show at that distance. Only in a cloud that does go on: behind the rim of one that has ended, the
next would shine in a white line. Pixels that wait for their turn are looked up anew in each frame, by a cubic that is kept within the
four it lies between: it overshoots, and from frame to frame that adds up to white dots.

*The march* (`clouds_march.glsl`, `weather_march` in `clouds_weather_march.glsl`) is a fullscreen fragment pass in the multiview path, smaller than the target
(in a view with several cameras by angle: as fine as that scale on a 1080p, 60 degree screen,
`march_extent_by_angle`; the first 400 m in front of the picture both eyes share coarser still, `QualityNumbers::close_scale`), from the layer's entry to the resolved depth, the layer's exit or the end of the clouds' range (`Weather::reach`). The
time it takes hangs first on the few rays that look most often, level ones that pass close to many clouds
on their way to the horizon. So there is a hard limit of looks (`QualityNumbers::steps`). In clear air a ray goes on as far as the
map says that there is no cloud; its steps grow with the distance, as the size of a march pixel does; and one that falls
behind takes longer steps, just long enough to get to its end (`cloud_pace`).

*The ray inspector* (`clouds_rays.hpp`, `clouds_rays.glsl`) shows what the rays do. Debug view `rays` (`--debug-view`, console
`render view`, or F5): red for steps in cloud, green for looks for cloud in clear air, blue for looks at the light. `waiting`: green for work the rays
of a pixel needed, red for what the card did there because others in their group needed it. Every 5 s the log has the counts of each
march, and with `--views` the row has them (`clouds.rays`): looks of each kind per ray, how often groups did them (`runs`, what the
time hangs on), and how many of a group needed them (`busy`). The marches are other shaders then, with counters: their times mean
nothing, the clouds are the same. Only for the weather's clouds with a far view.
The haze volume is applied at the cloud's mean distance. Only the ray's first piece in the
layer is marched: seen from inside or above, cloud that a ray would meet again beyond the horizon's dip
is missing.

*Qualities* are the same shader with other numbers (`clouds::quality_numbers`): `film` and `reference` for pictures, `high`,
`target` (the default) and `low` to fly with. `--clouds-scale` and `--clouds-steps` (the most looks) change single ones.

`clouds upsample` weights the four nearest march pixels by how well
the distance each ray stopped at fits the pixel's own depth, looks one march pixel further where none of the four fits
(beside a ridge or the cockpit's edge, where all four stopped at the edge), and blends the result into the scene colour with the alpha
(the HUD mask) left alone. With a far view it is drawn in tiles of 32 x 32 pixels (`clouds_tiles.vert`), and those without cloud are
left out: that is about two thirds of a picture, and to find nothing in each of their pixels took longer than the clouds. `clouds tiles`
finds where there is cloud, in cells of each image. The far view is too large for that in every frame: a cell of it counts down from the
last time that a pixel marched in it met cloud. The clouds are composited after the scene pass, so they lie over the cockpit glass;
the cockpit itself is nearer than the layer and stays clear. `render clouds off` takes the passes out of the frame.

The layer, the pace of a ray and the upsample's weights are in headers that C++ can include too (`clouds_ray.h`,
`clouds_upsample.h`): `test_clouds` runs the shader's own code.

*Towards the edge of a headset's view* (`edge_rate`, `RenderSettings::sharp_to`, `--vr-sharp`, F5; off by default) the GPU can shade blocks of
2 x 2 pixels at once, in the scene pass, the march of near clouds and their last step (`VK_KHR_fragment_shading_rate`; without it nothing
changes). Edges of triangles stay as fine as they are. At 0.75 a frame over Red Rock takes a sixth less, at 0.6 a quarter.

Fires on the ground (`fire_pass`, `Scene::fires`; the app's `--fires`) are volumes, not sprites, marched ray by ray (`fire.frag`). The
smoke's axis is a parabola that leans with the square of the wind (`fires::rise`); around it the smoke widens with the way it has come
(`shaders/fire_shape.h`, which `test_fires` runs as it is). Its surface is pushed in and out by billows from a small tile of noise, as
wide as the smoke is there, that move up along the axis with the sim's time, so it stands still with a paused sim. It is lit by the sun
(three looks towards it), the sky and the clouds' shade, flames are as bright as a black body of 1,500 to 1,600 K, and haze lies over all of
it. A ray's first smoke is its depth, which is tested against each sample of the scene.

*What it costs.* Eight boxes hold a fire and its smoke (`fires::Boxes`). They only say which pixels to look at: the first one on a pixel's ray
does all of the ray, which ends where nothing more shows, and the others drop out. The noise has all sizes of billows in it, each bent by
the last (`fires::bake_noise`): looked up one after the other they took more than twice as long. In a headset, blocks of 2 x 2 pixels are
shaded at once (`GraphicsPipelineDesc::coarse`, where the GPU can). On an RTX 5090 with two eyes of 3560 x 3560 nine fires, three of
them close together, take 0.1 to 0.2 ms from 6 km away on, 0.4 ms from 3 km, 0.7 from 1.5 km and 1.4 from 700 m; right beside a fire it is 2.5, inside
its smoke 1.8.

*Before or behind clouds.* Smoke leaves no depth, and clouds are laid over the scene up to the solid surface on each ray, so they would cover
smoke in front of them, too. But this smoke thins out to nothing below the height where clouds begin at that place. For an eye under that height all
clouds are behind it: it is drawn after them. For an eye higher up all are in front: it is drawn in the scene pass, before them. What rises
to where clouds are (trails of missiles) cannot be sorted like that; it needs to know how much cloud lies before it.

*Not there yet:* smoke casts no shadow on the ground, and flames do not light it. Smoke that begins in front of something also hides it with what lies
behind it. The mirror (`--mirror`) does not show fires.

Light is in physical units: the sun is 128,000 lux at the top of the
atmosphere, surfaces are Lambertian (luminance in cd/m2). Every shader that
writes the scene target multiplies by the pre-exposure (`exposure.pre_exposure`
in `common.glsl`), so the HDR target holds values near display range. The
exposure is metered like a camera (EV100 from the average luminance, 30th to
95th percentile, centre-weighted) and adapts with a time constant of about
0.7 s; the console
sets a fixed value (`render ev100 15`) or a compensation (`render ev 0.5`).
The HUD is written already exposed, so its brightness only follows its knob.

Descriptor sets: set 0 is the frame set (uniforms, atmosphere tables, the
exposure and the sky irradiance,
`shaders/common.glsl`), bound for every pipeline; set 1 belongs to the module
that draws (terrain imagery, HUD segments, tonemap source, the atmosphere's
storage images); set 2, for pipelines that ask for it, is the bindless
material table (`shaders/materials.glsl`): up to 4096 sampled textures by
slot, the fixed samplers and the material records, written while frames are
in flight (slots are freed `kFramesInFlight` frames after removal). The
backdrop's ground is its first material. Every structure the C++ side and the shaders share (frame
uniforms, exposure state, HUD segments, push constants) is declared once in
`shaders/shared.h`, which both languages include; `src/shader_types.hpp`
checks its std140/std430 layout at compile time. Scene pipelines are built for a
`TargetFormat` (formats, view count, samples, velocity) and rebuilt only when
it changes, not on a resize; old pipelines, images and buffers go to the
GPU's deferred destruction queue and are destroyed `kFramesInFlight` frames
later, so a rebuild never waits for the device to idle. Pipelines come from
an on-disk pipeline cache (`~/.cache/viper/pipelines/<vendor>-<device>.bin`,
checked against the driver's cache UUID). Memory comes from the Vulkan Memory
Allocator (VMA, with `VK_EXT_memory_budget` where available; the F3 overlay
shows use and budget). A pipeline or resource that cannot be made is logged
with its `VkResult` and stops the renderer (the app exits with code 5)
instead of drawing a wrong picture. MSAA (`--msaa 1|2|4|8`, default 4, the largest the GPU
supports at or below that) draws into multisampled colour and depth; the
resolve pass averages the colour into the target. The render scale (`--render-scale`, console `render scale`)
sizes the scene target relative to the window; the tonemap pass resamples.

Depth is kept after the scene pass: stored without MSAA, resolved with MSAA
into a single-sample image (`ViewTarget::resolved_depth`, maximum of the
samples where the GPU supports it). The velocity target (RG16F, screen
pixels to last frame, off unless asked for) is written by moving geometry
(the cockpit, zero) and holds `kVelocityNone` elsewhere, where static
geometry will be reprojected from depth; it is groundwork for an upscaler.

Debug views (`--debug-view NAME`, console `render view NAME`): `final`,
`depth` (log ramp, 10 cm to 1,000 km), `velocity` (hue = direction,
saturation = length up to 63 px, mid grey = still, dark grey = none), `luminance` (false colour, EV100 -2 to
18) and `photos` (the picture with the terrain tinted by its imagery's metres per pixel: 0.6 blue, 1.2
green, 2.4 yellow, 4.8 orange, coarser red; darker where a smaller mip is read). Every graph pass has a debug label (RenderDoc, validation messages) and
`render passes` in the console lists the frame's passes with their images.

Render graph (R4): a pass declares the images it uses (`ImageUse`) and the
buffers (`BufferAccess`: vertex, index, uniform, storage read or write in
graphics or compute, transfer, host read); the graph derives every image
and buffer barrier from the state each resource carries
(`derive_barriers`, which needs no device and is unit-tested in
`tests/unit/test_render_graph.cpp`). There are no hand-written barriers in
the passes. The graph does not cull, reorder or alias memory.

To add a feature: a class deriving from `Feature` with its pipelines in a
`FormatCache`, registered in `list_features` in `renderer.cpp` with a new
bit in `features`. Screenshots in CI are compared
with `tests/render/golden` (see `tests/render/README.md`).

Conventions: positions are ECEF doubles on the CPU and reach the GPU
relative to the first view's eye (camera-relative, DR-03); depth is reverse-Z
with an infinite far plane (clear 0, test GREATER); lengths in the
atmosphere shaders are km.

* `terrain_renderer.*`, `terrain_lod.*`: a quadtree on the theatre's
  geographic tiles (terrain plan PR 3). A node is textures: heights (R16,
  259 x 259: four samples per mesh cell and a one-sample border) and a
  256 x 256 albedo layer (with `--terrain-sharp-photos`, the headset's default, also a
  512 x 512 one of the next finer level's photos), plus its curved frame (a biquadratic patch through
  nine ellipsoid points) in a slot table. Nodes are drawn by an implicit
  grid with skirts, one instanced draw per grid density, the finest first
  (`terrain.vert`): no vertex buffer, the vertex shader places each post from
  the frame and the heights. A node takes the coarsest grid (16, 32 or 64
  cells) whose vertical error, computed by the worker that builds it, is at
  most `--terrain-mesh-pixels` (default 1) at its nearest point, so flat ground
  costs few triangles. `--terrain-mesh fixed` draws every node with 64
  cells; `fine` also gives the nearest ridges 128, as long as a view stays
  within 1.5 times the triangles of `fixed`. Level of detail is by distance from the middle
  of the main view's eyes: level z is drawn out to `range(z)`, half as far
  for each finer level (about `lod_pixels` pixels per mesh cell, at least
  320 cells), and across the outer 30 % of that range heights, albedo and
  normals blend to the parent's (the 64 grid's odd posts also slide onto the
  parent's grid, so where both have 64 cells the two meet exactly).
  Neighbours along an edge
  are apart by at most their two errors, about two `terrain-mesh-pixels`,
  which the skirts cover (checked in `test_terrain_lod.cpp`). Normals are per pixel from the height texture
  (`terrain.frag`); haze, the sunlight the air lets through and the place in the
  clouds' shade are worked out at the vertices, how much the ground shines per node when it is
  uploaded, and runways are only looked for in nodes that one may touch. Nodes are built on worker threads from the theatre's
  surface function S (`terrain::Surface`, the sim's own ground) and imagery (JPEG,
  stb_image), with material colours where there is no imagery, refine down
  to four levels below the finest heights (or the finest imagery; level 18
  where S has detail), at most level 18, and are evicted least recently
  used. Cast shadows come from a per-node 128 x 128 R8 cache of the terrain
  horizon angle towards the sun's azimuth (terrain plan PR 6), marched
  through the node's heights and a theatre-wide 40 m R16 field out to 60 km;
  the fragment shader compares it with the sun's elevation over a 0.012 rad
  penumbra and adds a little bounce light in shadow. It needs storage images
  in r8 (`shaderStorageImageExtendedFormats`); without it there are no cast
  shadows. Outside the theatre box the
  edge is extended (the sim's ground there is the ellipsoid, DR-12). Around
  the root tiles, the backdrop: one mesh on the ellipsoid out to 8 degrees
  (about 900 km), its heights starting at the terrain's edge and settling to
  the mean height around the theatre within about 20 km, shaded with the
  uniform ground albedo and hazed like the terrain (`backdrop.vert`,
  `backdrop.frag`), so the ground reaches the horizon at any height.
* Atmosphere: Hillaire, "A Scalable and Production Ready Sky and Atmosphere
  Rendering Technique" (EGSR 2020), Earth reference constituents; the sun
  from `sim/sun.hpp` (Astronomical Almanac low-precision formulae). The
  sky-view table and the haze volume are laid out in the sky frame at the
  reference eye (x towards the sun's azimuth, z up; `frame.sky_frame`), so
  turning or rolling the head does not change them and both eyes share one
  haze volume. The volume reaches past the horizon and the summits beyond it
  (`Atmosphere::aerial_range_km`), so all visible ground is inside it.
* `cockpit.*`: a placeholder cockpit built in code (glareshield, panel, HUD
  frame, sills, consoles, canopy arch), relative to the design eye.
* HUD (`game/hud` builds the lines): segments between body-axis directions,
  drawn at infinity (collimated), widened to constant pixel width, clipped
  to the combiner's field. They are drawn on the output after tonemapping,
  at full resolution, so the render scale (or a future upscaler) never
  blurs them; the scene target's alpha marks where the combiner glass is
  seen (the glass is drawn last and writes it), and symbols show only
  there, so the canopy frame and glareshield hide them in every view.
* Screenshots: `request_screenshot(png, about)` copies the next swapchain image
  (without the debug UI) and writes it once the GPU is done.

Shaders are GLSL in `shaders/`, compiled to SPIR-V at build time
(`viper_add_shaders` in `cmake/ViperDependencies.cmake`) and embedded.

The renderer reads presentation snapshots and never writes sim state (DR-02).
The sim publishes after each tick a list of entities (id, kind, position,
velocity, attitude) plus the player's own data into a short history
(`sim/presentation.hpp`, R3). The app samples it under the sim mutex and
builds the scene and the overlay after releasing it: on a monitor between
the last two ticks, in VR at the headset's predicted display time
(converted to the monotonic clock with `XR_KHR_convert_timespec_time` or
its Win32 counterpart) less a smoothed lead, so the sim time shown steps
with the display.
