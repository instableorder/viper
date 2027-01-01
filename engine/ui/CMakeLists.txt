# The product UI (Plan F): RmlUi documents (menus, settings) with SDL3 input.
# Drawn by the renderer's RmlUi pass (engine/render/src/rml_pass.*). The
# SDL glue (system interface, key and mouse conversion) is RmlUi's own
# platform file, compiled here; its renderer backends are not used.
add_library(viper_ui STATIC
  src/chart_lines.cpp
  src/map_element.cpp
  src/profile_element.cpp
  src/ui.cpp
  "${rmlui_SOURCE_DIR}/Backends/RmlUi_Platform_SDL.cpp")
add_library(viper::ui ALIAS viper_ui)
target_include_directories(viper_ui PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_include_directories(viper_ui SYSTEM PRIVATE "${rmlui_SOURCE_DIR}/Backends")
target_compile_definitions(viper_ui PRIVATE RMLUI_SDL_VERSION_MAJOR=3)
target_link_libraries(viper_ui PUBLIC viper::map RmlUi::Core SDL3::SDL3 PRIVATE viper::core)
viper_target(viper_ui)
# RmlUi's file is not ours to keep warning-free.
set_source_files_properties("${rmlui_SOURCE_DIR}/Backends/RmlUi_Platform_SDL.cpp"
  PROPERTIES COMPILE_OPTIONS "-w")
