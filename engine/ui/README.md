# engine/ui

The product UI (master plan, Plan F): menus, settings and later the
briefing and debriefing screens, written as [RmlUi](https://github.com/mikke89/RmlUi)
documents. RML is XML close to HTML, RCSS is close to CSS, so screens are
laid out and styled like web pages. Dear ImGui stays for developer tools
(console, overlay, tuning, binding screen for now).

* `viper::ui::Ui` owns RmlUi's lifetime, loads fonts and documents, feeds
  SDL3 events to the context (RmlUi's own `RmlUi_Platform_SDL.cpp`) and
  reports clicks by element id.
* Drawing is the renderer's (`engine/render/src/rml_pass.*`), through
  `Renderer::ui_render_interface()`: one `ui` pass on the window, above the
  HUD, below the debug UI, included in screenshots.
* Documents and styles live in `data/ui/` (`viper.rcss` is the shared style
  sheet; RmlUi has no built-in one), fonts in `data/fonts/` (B612, OFL).

Try it: `viper --menu` (Esc hides and shows the menu, Exit quits).

Not done yet: clip masks, layers and filters in the render interface
(rounded overflow clipping, blur, drop shadows), the menu in VR (planned as
an OpenXR quad layer that RmlUi draws into), gamepad/HOTAS navigation,
data bindings for settings, and wiring the start presets (F2).
