# engine/ui

The product UI (master plan, Plan F): menus, settings and later the
briefing and debriefing screens, written as [RmlUi](https://github.com/mikke89/RmlUi)
documents. RML is XML close to HTML, RCSS is close to CSS, so screens are
laid out and styled like web pages. Dear ImGui stays for developer tools
(console, overlay, tuning, binding screen for now).

* `viper::ui::Ui` owns RmlUi's lifetime and its context, loads the fonts and
  feeds SDL3 events to it (RmlUi's own `RmlUi_Platform_SDL.cpp`).
* What the screens show and do is the app's: `apps/viper/menu.*` has the main
  menu, the pause menu, the map and the cover while a flight loads, each a document bound
  to the data model `menu`. The class needs only a context, so the game, the tool
  below and `tests/unit/test_menu.cpp` run the same code.
* `<map>` (`map_element.hpp`) draws the map of the theatre from `engine/map`: relief,
  grid and runways, with a coarser tile wherever one is not painted yet. It exists
  once a `MapInstancer` is registered with RmlUi.
* Drawing is the renderer's (`engine/render/src/rml_pass.*`), through
  `Renderer::ui_render_interface()`: one `ui` pass on the window, above the
  HUD, below the debug UI, included in screenshots. New textures go up within that
  pass, so nothing waits for the GPU.
* Screens live in `data/ui/`: colours in `theme.rcss`, parts in `kit.rcss`,
  and a document for each screen. Fonts are in `data/fonts/`.
* `viper_ui_shot` (`tests/ui/`) draws every screen, and a page with every part
  of the kit, to `screenshots/ui-*.png` in the build directory, without a GPU. It
  runs as the test `ui_screens` and fails on any complaint of RmlUi's and on
  anything `rml_pass` cannot draw.

While working on a screen, `ui reload` in the game's console reads the documents
and style sheets again. `viper --self-test --menu` goes through all menus by
itself, key by key.

## The look: the jet's panels

What one operates looks like the panels of the F-16's cockpit. What one reads,
the briefing and the kneeboard, will look like the paper a pilot flies with.

1. Every part has a model in the cockpit or in a pilot's work. No model, no part.
2. No accent colour. Selected means lit: light plate, dark lettering. Green,
   amber and red only with the jet's meaning: ready, caution, warning.
3. Flat and solid: no transparency, shadows, gradients or glow. Corners are
   square, keys slightly rounded as on the up-front controls.
4. Lines group, boxes do not nest: a white line, broken by the group's name.
5. Values sit in windows, their name above.
6. The jet's words and units: STPT, ALT FT, HDG, NM, TOS, Z.
7. Yellow and black frames only around what cannot be undone.
8. No text below 16dp: the smallest that stayed readable in a picture shrunk to a
   headset's resolution (20 pixels per degree; not tried in a headset yet).

Names and keys are set in Routed Gothic, in capitals. Values, and anything with
a 1 in it, are set in B612: the 1 of Routed Gothic reads as an I.

## What to know about RmlUi

* It has no style sheet of its own: every tag needs a `display` (`kit.rcss`).
  There is no grid and no `!important`; variables work.
* Text directly inside a flex container is not drawn, without a message. Wrap it
  in an element (`ui_screens` finds it).
* `overflow: hidden` clips only when RmlUi knows that something overflows.
  Around an element that draws itself, add `clip: always`.
* Not in `rml_pass`: clip masks (`overflow: hidden` with rounded corners or under
  a transform), layers and filters (shadows, blur, opacity of groups), shaders
  (gradients), 3D transforms, and images that repeat.
* The arrows move the focus between elements with `tab-index: auto` and
  `nav: auto` (`kit.rcss`), and Enter clicks. `:focus-visible` shows where one is.
* `data-for` makes its elements with the context's next `Update()`: until then
  there is nothing to focus.
* A hidden document keeps the focus, and would still get the keys.
  `Ui::handle_event()` passes none on while nothing is shown.
* Fonts are loaded by `ui::load_fonts()`. `@font-face` takes paths from the
  working directory, not from the style sheet.

Not done yet: the menus in VR (planned as an OpenXR quad layer that RmlUi draws
into), and working them with the HOTAS.
