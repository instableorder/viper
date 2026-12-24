# The renderer (M5, DR-10): render graph, terrain streaming, atmosphere, HUD,
# placeholder cockpit, tonemapping, and the Dear ImGui debug UI on top.
add_library(viper_render STATIC
  src/atmosphere.cpp
  src/clouds.cpp
  src/clouds_pass.cpp
  src/cockpit.cpp
  src/cockpit_pass.cpp
  src/context.cpp
  src/debug_ui.cpp
  src/display_pass.cpp
  src/exposure.cpp
  src/eye_mask_pass.cpp
  src/gpu.cpp
  src/material_table.cpp
  src/model_pass.cpp
  src/graph.cpp
  src/hud_pass.cpp
  src/renderer.cpp
  src/resolve_pass.cpp
  src/rml_pass.cpp
  src/screenshot.cpp
  src/stb.cpp
  src/stress_content.cpp
  src/stress_cull.cpp
  src/stress_pass.cpp
  src/stress_scene.cpp
  src/stress_shadow.cpp
  src/stress_sun_maps.cpp
  src/terrain_pass.cpp
  src/terrain_lod.cpp
  src/terrain_materials.cpp
  src/terrain_renderer.cpp
  src/tonemap_pass.cpp
  src/ui_layer.cpp
  src/vma.cpp
  src/view_target.cpp)
add_library(viper::render ALIAS viper_render)
target_include_directories(viper_render PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include"
  PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/shaders")
target_link_libraries(viper_render PUBLIC viper::platform_window viper::sim viper::terrain viper::asset viper_imgui
  PRIVATE viper_stb viper_vma RmlUi::Core)
viper_target(viper_render)
viper_add_shaders(viper_render "${CMAKE_CURRENT_SOURCE_DIR}/shaders"
  atmo_aerial.comp
  atmo_irradiance.comp
  atmo_multiscatter.comp
  atmo_skyview.comp
  atmo_transmittance.comp
  backdrop.frag
  backdrop.vert
  clouds_march.frag
  clouds_march_target.frag
  clouds_upsample.frag
  cockpit.frag
  cockpit.vert
  cockpit_velocity.frag
  display.frag
  display.vert
  exposure.comp
  eye_mask.frag
  eye_mask.vert
  fullscreen.vert
  hud.frag
  hud.vert
  model.frag
  model_hud_glass.frag
  model.vert
  resolve.frag
  resolve_velocity.frag
  rml.frag
  rml.vert
  sky.frag
  stress.frag
  stress.frag+SUN_SHADOWS
  stress.frag+SUN_SHADOWS+SUN_MIXED
  stress.frag+SUN_SHADOWS+SUN_NARROW
  stress.frag+SUN_SHADOWS+SUN_TWO
  stress.vert
  stress_cull.comp
  stress_cull.comp+SUN_CASTERS
  stress_shadow.vert
  terrain.frag
  terrain.frag+SUN_SHADOWS
  terrain.frag+SUN_SHADOWS+SUN_MIXED
  terrain.frag+SUN_SHADOWS+SUN_NARROW
  terrain.frag+SUN_SHADOWS+SUN_TWO
  terrain_horizon.comp
  terrain.vert
  tonemap.frag
  tonemap_debug.frag)
