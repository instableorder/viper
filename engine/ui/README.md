# engine/ui

The product UI (master plan, Plan F): menus, settings and later the
briefing and debriefing screens, written as [RmlUi](https://github.com/mikke89/RmlUi)
documents. RML is XML close to HTML, RCSS is close to CSS, so screens are
laid out and styled like web pages. Dear ImGui stays for developer tools
(console, overlay, tuning, binding screen for now).

* `viper::ui::Ui` owns RmlUi's lifetime and its context, loads the fonts and
  feeds SDL3 events to it (RmlUi's own `RmlUi_Platform_SDL.cpp`).
* What the screens show and do is the app's: `apps/viper/menu.*` has the main
  menu, the pause menu, the map and the cover while a flight loads, each a document
  bound to the data model `menu`. `planner.*` has the mission planner, with a model of
  its own; what one can do to a plan is `mission::PlanEditor`'s, without any UI. The class needs only a context, so the game, the
  tool below and `tests/unit/test_menu.cpp` run the same code.
* `<map>` (`map_element.hpp`) draws the map of the theatre from `engine/map`: the
  ground, grid and runways, and with `show()` marks and courses, such as those of a
  flight. With `tell()` someone hears of clicks and of steerpoints that are dragged. A coarser tile fills in for one that is not painted yet. `look="night"` has
  the relief alone. It exists once a `MapInstancer` is registered with RmlUi.
* `<profile>` (`profile_element.hpp`) draws a route from the side over the ground.
* Drawing is the renderer's (`engine/render/src/rml_pass.*`), through
  `Renderer::ui_render_interface()`: one `ui` pass on the window, above the
  HUD, below the debug UI, included in screenshots. New textures go up within that
  pass, so nothing waits for the GPU.
* Screens live in `data/ui/`: colours in `theme.rcss`, parts in `kit.rcss`,
  and a document for each screen. Fonts are in `data/fonts/`. `tools/ui/make_images.py`
  makes the images: the contour lines from the baked theatre, and `shapes.png`, one
  sheet of white shapes that the styles colour.
* `viper_ui_shot` (`tests/ui/`) draws every screen, and a page with every part
  of the kit, to `screenshots/ui-*.png` in the build directory, without a GPU, once
  as in a window of 1920 x 1080 and once as in one of 960 x 600. It
  runs as the test `ui_screens` and fails on any complaint of RmlUi's and on
  anything `rml_pass` cannot draw.

While working on a screen, `ui reload` in the game's console reads the documents
and style sheets again. `viper --self-test --menu` goes through all menus by
itself, key by key.

## The look: paper and night

A pilot's desk: paper with contour lines and indigo ink, and on it a window into the
night with the map. On the desk one chooses, in the window one sees what was chosen.

1. Two grounds. Paper (`--paper`) carries menus and lists in ink; night (`--night`)
   carries the map and the flight that is selected, in periwinkle and white. Between
   them there is only the slab of ink that carries the ribbons.
2. One accent, amber (`--go`): the key that begins the flight, a mark on what is
   selected, and the enemy on the map. Never for decoration. Red is for what cannot
   be taken back.
3. Selected means inverted: ink with white lettering on paper.
4. Flat: no shadows, glow, gradients or blur. Paper sheets may let a little of the
   contour lines through. Corners are square or cut, never round, but for the pill
   that says what kind of thing is selected.
5. Contour lines are the desk's ornament, faint enough to read over. The map has
   relief instead: at night on the start screen, over aerial photographs where one
   plans (`map::Look`).
6. On the map the route comes first: white, 1.8dp, with a circle for a steerpoint, a square for the
   initial point and a triangle for the target. The ground stays darker than it, the
   grid is the faintest line. Labels stand clear of the route.
7. The jet's words and units: STPT, ALT FT, HDG, NM, Z. A position as on the DED,
   N 36°14.2'; at a line of the grid 116°00'W.
8. No text below 16dp: the smallest that stayed readable in a picture shrunk to a
   headset's resolution (20 pixels per degree; not tried in a headset yet).

Names and titles are set in Montserrat, longer text in Barlow Semi Condensed, values
in B612. Over the world, as in the pause menu, there is only the slab with its ribbons.

## What to know about RmlUi

* It has no style sheet of its own: every tag needs a `display` (`kit.rcss`).
  There is no grid and no `!important`; variables work.
* Text directly inside a flex container is not drawn, without a message. Wrap it
  in an element (`ui_screens` finds it).
* `overflow: hidden` clips only when RmlUi knows that something overflows.
  Around an element that draws itself, add `clip: always`.
* `text-transform: capitalize` is accepted and does nothing.
* A shape that is stretched (`tiled-horizontal`) must not touch what is transparent in
  its image, or its edges fade.
* Not in `rml_pass`: clip masks (`overflow: hidden` with rounded corners or under
  a transform), layers and filters (shadows, blur, opacity of groups), shaders
  (gradients), 3D transforms, and images that repeat.
* The arrows move the focus between elements with `tab-index: auto` and
  `nav: auto`, and Enter clicks. `:focus-visible` shows where one is. Inside of an
  element that scrolls they stay there, unless told where to go (`nav-left: #id`).
  Where they lead otherwise depends on the layout, and so on the window's size.
* `data-for` makes its elements with the context's next `Update()`: until then
  there is nothing to focus.
* In a `data-for`, a class or attribute of the repeated element itself must not depend on
  the item (`data-class-bad="line.bad"`): when the list gets shorter, RmlUi still asks for
  the items that are gone and complains. On the elements inside of it that is fine.
* Enter clicks what has the focus after the screen's own handler: one that moves the
  focus has to wait for the next frame.
* A hidden document keeps the focus, and would still get the keys.
  `Ui::handle_event()` passes none on while nothing is shown.
* Fonts are loaded by `ui::load_fonts()`. `@font-face` takes paths from the
  working directory, not from the style sheet.

Not done yet: the menus in VR (planned as an OpenXR quad layer that RmlUi draws
into), and working them with the HOTAS.
