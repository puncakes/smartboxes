cmake_minimum_required(VERSION 3.16)

# Windows: dependencies (glfw3, box2d — see vcpkg.json) come from vcpkg in manifest mode.
# Uses $VCPKG_ROOT unless a toolchain file was passed explicitly (e.g. by CMakePresets.json).
if(CMAKE_HOST_WIN32 AND NOT CMAKE_TOOLCHAIN_FILE AND DEFINED ENV{VCPKG_ROOT})
  file(TO_CMAKE_PATH "$ENV{VCPKG_ROOT}" _vcpkg_root)
  set(CMAKE_TOOLCHAIN_FILE "${_vcpkg_root}/scripts/buildsystems/vcpkg.cmake" CACHE FILEPATH "vcpkg toolchain")
endif()
# vcpkg defaults to MSVC triplets; use the static MinGW one when building with GCC/MinGW.
if(CMAKE_HOST_WIN32 AND CMAKE_TOOLCHAIN_FILE MATCHES "vcpkg\\.cmake$" AND NOT DEFINED VCPKG_TARGET_TRIPLET)
  if(CMAKE_GENERATOR MATCHES "MinGW|MSYS" OR CMAKE_CXX_COMPILER MATCHES "g\\+\\+" OR "$ENV{CXX}" MATCHES "g\\+\\+")
    set(VCPKG_TARGET_TRIPLET "x64-mingw-static" CACHE STRING "vcpkg target triplet")
    set(VCPKG_HOST_TRIPLET "x64-mingw-static" CACHE STRING "vcpkg host triplet")
  endif()
endif()
project(NeuralMechCPP LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(glfw3 REQUIRED)
find_package(box2d CONFIG REQUIRED)
find_package(Threads REQUIRED)

set(SOURCES
  src/main.cpp
  src/app/cli_options.cpp
  src/app/design_setup.cpp
  src/app/check_campaign.cpp
  src/app/check_design.cpp
  src/app/bench_sessions.cpp
  src/app/run_headless.cpp
  src/app/run_attempt.cpp
  src/app/run_editor.cpp
  src/mech_math.cpp
  src/util/mini_json.cpp
  src/util/key_names.cpp
  src/util/profile.cpp
  src/game/campaign.cpp
  src/game/level_catalog.cpp
  src/game/progress.cpp
  src/util/thread_pool.cpp
  src/util/png_writer.cpp
  src/util/png_decode.cpp
  src/physics/physics.cpp
  src/evolution/neat/neat_genome.cpp
  src/evolution/neat/roulette_wheel.cpp
  src/evolution/neat/specie.cpp
  src/evolution/neat/kmeans_speciation.cpp
  src/evolution/neat/genetic_algorithm.cpp
  src/robot/robot.cpp
  src/robot/part_catalog.cpp
  src/robot/robot_brain.cpp
  src/robot/controller_layout.cpp
  src/robot/input_layout.cpp
  src/terrain/terrain.cpp
  src/terrain/terrain_generator.cpp
  src/terrain/level_data.cpp
  src/terrain/level_events.cpp
  src/terrain/level_story.cpp
  src/terrain/level_check.cpp
  src/terrain/level_progress.cpp
  src/render/renderer.cpp
  src/render/terrain_renderer.cpp
  src/render/robot_painter.cpp
  src/render/tileset.cpp
  src/render/sprite.cpp
  src/render/render_settings.cpp
  src/sim/simulation_runner.cpp
  src/sim/champion_replay.cpp
  src/robot/robot_design.cpp
  src/robot/robot_design_parts.cpp
  src/robot/robot_pack.cpp
  src/robot/robot_design_fragments.cpp
  src/robot/robot_design_controllers.cpp
  src/robot/robot_design_json.cpp
  src/editor/ui/ui_text.cpp
  src/editor/editor.cpp
  src/editor/canvas/part_manipulator.cpp
  src/editor/canvas/part_snap.cpp
  src/editor/commands/property_edit.cpp
  src/editor/commands/property_fields.cpp
  src/editor/commands/actions.cpp
  src/editor/debug/screenshot_driver.cpp
  src/editor/shell/game_shell.cpp
  src/editor/shell/game_shell_explore.cpp
  src/editor/canvas/canvas_tools.cpp
  src/editor/training/slot_controller.cpp
  src/editor/training/test_drive.cpp
  src/training/training_session.cpp
  src/training/slot_setup.cpp
  src/editor/training/slot_sessions.cpp
  src/editor/editor_input.cpp
  src/editor/editor_render.cpp
  src/editor/training/preview_window.cpp
  src/editor/terrain/terrain_editor.cpp
  src/editor/terrain/terrain_edit_tools.cpp
  src/editor/document/design_history.cpp
  src/editor/ui/ui_widgets.cpp
  src/editor/ui/text_edit.cpp
  src/editor/ui/ui_file_dialog.cpp
  src/editor/ui/ui_confirm_dialog.cpp
  src/editor/ui/library_layout.cpp
  src/editor/ui/properties_layout.cpp
  src/editor/ui/properties_train_tab.cpp
  src/editor/ui/properties_terrain_tab.cpp
  src/editor/ui/properties_designer.cpp
  src/editor/ui/ui_talk_editor.cpp
  src/editor/terrain/scenery_edit.cpp
  src/editor/terrain/story_edit.cpp
  src/terrain/level_scenery.cpp
  src/terrain/level_talk.cpp
  src/terrain/level_shop.cpp
  src/terrain/story_script.cpp
  src/game/story_save.cpp
  src/game/avatar.cpp
  src/game/explore.cpp
  src/game/shop.cpp
  src/game/world_check.cpp
  src/app/run_explore.cpp
  src/render/scenery_renderer.cpp
  src/render/character_sprite.cpp
  src/editor/ui/properties_robot_tab.cpp
  src/editor/ui/properties_controllers.cpp
  src/editor/ui/test_panel_layout.cpp
  src/editor/ui/ui_menu_bar.cpp
  src/editor/ui/ui_library_panel.cpp
  src/editor/ui/ui_status_bar.cpp
  src/editor/ui/ui_properties_panel.cpp
  src/editor/ui/ui_help.cpp
  src/editor/ui/ui_manager.cpp
  src/evolution/neat/neat_strategy.cpp
  src/evolution/openai_es/mlp_network.cpp
  src/evolution/openai_es/openai_es_strategy.cpp
  src/evolution/strategy_factory.cpp
  src/evolution/fitness_config.cpp
  src/evolution/evolution_config.cpp
  src/evolution/network_io.cpp
  src/editor/ui/ui_fitness_editor.cpp
  src/editor/ui/ui_skill_trainer.cpp
  src/editor/ui/ui_skill_trainer_layout.cpp
  src/editor/ui/render_panel_layout.cpp
  src/editor/ui/ui_render_panel.cpp
)

add_executable(neuralmech ${SOURCES})

target_include_directories(neuralmech PRIVATE src)
target_link_libraries(neuralmech PRIVATE Threads::Threads)

if(WIN32)
  # M_PI etc. are not defined by <cmath> on Windows without this (MSVC, and MinGW in strict C++17 mode).
  target_compile_definitions(neuralmech PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()

if(APPLE)
  # Immediate-mode OpenGL is deprecated on macOS; silence the per-call warnings so real ones stay visible.
  target_compile_definitions(neuralmech PRIVATE GL_SILENCE_DEPRECATION)
  target_link_libraries(neuralmech PRIVATE glfw box2d::box2d)
  target_link_options(neuralmech PRIVATE
    "-framework" "OpenGL"
  )
else()
  find_package(OpenGL REQUIRED)
  target_link_libraries(neuralmech PRIVATE
    OpenGL::GL
    glfw
    box2d::box2d
  )
endif()

set_target_properties(neuralmech PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(MSVC)
  target_compile_options(neuralmech PRIVATE /W4)
else()
  target_compile_options(neuralmech PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Make the example design and terrains available next to the binary, so examples/... paths
# (and the editor's default design) resolve whether the binary is run from the repo root or from build/.
# examples/ only copies files that are newer than the binary dir's copy: designs saved there survive builds.
add_custom_command(TARGET neuralmech POST_BUILD
  COMMAND ${CMAKE_COMMAND} -DSRC=${CMAKE_SOURCE_DIR}/examples
          -DDST=$<TARGET_FILE_DIR:neuralmech>/examples -P ${CMAKE_SOURCE_DIR}/cmake/copy_newer.cmake
  COMMAND ${CMAKE_COMMAND} -E copy_directory
          "${CMAKE_SOURCE_DIR}/gfx" "$<TARGET_FILE_DIR:neuralmech>/gfx"
  # levels/ and robots/ are replaced, not merged: a renamed campaign level must not leave its old file behind.
  COMMAND ${CMAKE_COMMAND} -E remove_directory "$<TARGET_FILE_DIR:neuralmech>/levels"
  COMMAND ${CMAKE_COMMAND} -E remove_directory "$<TARGET_FILE_DIR:neuralmech>/robots"
  COMMAND ${CMAKE_COMMAND} -E copy_directory
          "${CMAKE_SOURCE_DIR}/levels" "$<TARGET_FILE_DIR:neuralmech>/levels"
  COMMAND ${CMAKE_COMMAND} -E copy_directory
          "${CMAKE_SOURCE_DIR}/robots" "$<TARGET_FILE_DIR:neuralmech>/robots"
  COMMAND ${CMAKE_COMMAND} -E copy_directory
          "${CMAKE_SOURCE_DIR}/parts" "$<TARGET_FILE_DIR:neuralmech>/parts"
  COMMENT "Copying examples/, gfx/, levels/, robots/ and parts/ to binary dir")

# Art tool, not part of the game: draws the placeholder part sprites into gfx/parts (see tools/gen_part_sprites.cpp).
#   cmake --build --preset windows-debug --target gen_part_sprites && <build dir>/gen_part_sprites gfx/parts
add_executable(gen_part_sprites EXCLUDE_FROM_ALL tools/gen_part_sprites.cpp src/util/png_writer.cpp)
target_include_directories(gen_part_sprites PRIVATE src)
if(WIN32)
  target_compile_definitions(gen_part_sprites PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()

# Art tool, not part of the game: draws the placeholder scenery pictures into gfx/scenery (see tools/gen_scenery_sprites.cpp).
#   cmake --build --preset windows-debug --target gen_scenery_sprites && <build dir>/gen_scenery_sprites gfx/scenery
add_executable(gen_scenery_sprites EXCLUDE_FROM_ALL tools/gen_scenery_sprites.cpp src/util/png_writer.cpp)
target_include_directories(gen_scenery_sprites PRIVATE src)
if(WIN32)
  target_compile_definitions(gen_scenery_sprites PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()

# Art tool, not part of the game: draws the placeholder character sheets into gfx/characters (see tools/gen_character_sprites.cpp).
#   cmake --build --preset windows-debug --target gen_character_sprites && <build dir>/gen_character_sprites gfx/characters
add_executable(gen_character_sprites EXCLUDE_FROM_ALL tools/gen_character_sprites.cpp src/util/png_writer.cpp)
target_include_directories(gen_character_sprites PRIVATE src)
if(WIN32)
  target_compile_definitions(gen_character_sprites PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()

# Art tool, not part of the game: draws the biome atlases and their descriptors into gfx (see tools/gen_biome_tilesets.cpp).
#   cmake --build --preset windows-debug --target gen_biome_tilesets && <build dir>/gen_biome_tilesets gfx
add_executable(gen_biome_tilesets EXCLUDE_FROM_ALL tools/gen_biome_tilesets.cpp src/util/png_writer.cpp)
target_include_directories(gen_biome_tilesets PRIVATE src)
if(WIN32)
  target_compile_definitions(gen_biome_tilesets PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()
