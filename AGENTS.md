# AGENTS.md — NeuralMech-CPP

Persistent context for AI coding agents. Read this first; see `README.md` for user-facing docs.

## What this is
C++17 / OpenGL port of a Unity NEAT project: evolves neural-network controllers for 2D
physics robots. Includes a real-time viewer, headless trainer, and an in-app robot editor
(with fitness-function editor and live/champion replay preview).

## Build & run
```bash
brew install cmake glfw box2d        # macOS deps
cmake -S . -B build && cmake --build build -j
./build/neuralmech                   # real-time (G = fast-forward, E = editor, ESC = quit)
./build/neuralmech --editor          # editor directly
./build/neuralmech --headless --generations 100
./build/neuralmech --headless --generations 100 --save-network n.json   # then --load-network n.json to continue
```
- Dependencies: **GLFW**, **Box2D** (`find_package(box2d CONFIG)`), system OpenGL. Nothing else — keep it that way.
- Windows: deps via vcpkg manifest (`vcpkg.json`, baseline in `vcpkg-configuration.json`), `VCPKG_ROOT` must be set;
  `cmake --preset windows-debug && cmake --build --preset windows-debug` (MinGW + Ninja, `x64-mingw-static`).
  Keep code portable: no POSIX-only calls (e.g. `localtime_r`) without a `_WIN32` branch.
- `src/physics/` is a thin **Box2D 3.x wrapper** (also static terrain chains, ray casts, ground-contact counting).
- **New .cpp files must be added to `SOURCES` in `CMakeLists.txt`** (no globbing).
- No test suite; verify by building and running (headless mode is the quickest smoke test).
  Visual check without interacting: `./build/neuralmech --design X --terrain-gen stairs --screenshot out.png [--screenshot-run --screenshot-frames 300]`; `--screenshot-select ID[:HANDLE:DX:DY]` pre-selects a part (and simulates dragging a resize/rotate/vertex handle; ids in `editor_handles.cpp`); `tID[:DX:DY]` does the same for a thruster's rotate handle, `jID[:DX:DY]` for a piston/wheel axis handle; `xID`/`yID`/`sID` select a contact sensor / ray sensor / scanner, `cID` a controller (0 = main).
  `--check-design F` prints a design's input/output channels (plus every controller's layout and file status) and its re-saved JSON (round-trip checks).
  `--train-target SUB[:master|:skill:NAME]` picks the network headless training evolves (example: `examples/example_robot_skills.json`).
  `--screenshot-tab robot|train|terrain|render` and `--screenshot-menu file|edit|simulate|view|terrain` show a right-panel tab / open a top menu.
  `--screenshot-tooltip NAME` shows the tooltip of that properties field or button id as if hovered; a trailing `:open` on `--screenshot-select` opens the parent chooser.
- UI colours: use the named `Theme::` colours (`Color` in `editor/ui/ui_types.h`) and the `Color` / `UIRect` overloads of `drawUIRect` / `drawUIRectOutline` / `drawUILine` / `drawText` (`ui_text.h`); `ui::mousePos()` gives the cursor in UI space. Top-menu items are `{label, action}` entries in `MenuBar::items()` (`ui_menu_bar.cpp`).
- Hover tooltips live in `editor/ui/ui_help.cpp`: `fieldHelp` (properties text fields, by field name), `buttonHelp` (properties buttons, by id), `renderWidgetHelp` (Render tab), `fitnessButtonHelp` (fitness editor). Add an entry when adding a field or button.

## Layout (`src/`)
| Path | Purpose |
|------|---------|
| `main.cpp` | CLI parsing, mode selection (real-time / headless / editor) |
| `mech_math.*` | Vec2/Mat3/Mat4/Rng |
| `physics/` | Body/Joint/Thruster over Box2D; `ownerId != -1` robots don't collide with each other |
| `robot/` | `robot_design` (the editable blueprint: parts/joints/sensors, presets; JSON in `robot_design_json.cpp`) and the Robot built from it; sensors → network → motors/thrusters. `input_layout.*` is the single source of the robot's input **and output** count/order/names (`buildInputLayout`, `buildOutputLayout`). `controller_layout.*`: per-controller layouts (index maps into those + controller extras) and `TrainTarget`; `robot_brain.*`: `BrainTemplate` (frozen networks, loaded once per run) + per-robot `RobotBrain` (master skill switching, signals) |
| `terrain/` | `TerrainDesign` (polylines, obstacles, spawn/finish/killY, JSON) and seeded `terrain_generator` |
| `sim/` | Population sim loop, runner, best-genome replay |
| `evolution/` | Strategy abstraction: `IEvolutionStrategy`, `INetwork`, `strategy_factory`, `EvoStrategyType` (NEAT, OpenAI-ES), `fitness_config` |
| `evolution/neat/` | NEAT genome, k-means speciation, roulette wheel, GA, plus strategy adapter |
| `evolution/openai_es/` | OpenAI-ES strategy with `mlp_network` |
| `render/renderer.*` | Immediate-mode GL drawing helpers (unified draw helpers live here) |
| `render/tileset.*` | Terrain tilesets: `gfx/<name>_tileset.png` (atlas made by `tools/gen_underground_tileset.py`, regions sliced into `GL_REPEAT` textures); picked per terrain by its optional `"tileset"` key, drawn with world-projected UVs + edge strips along surfaces (no tile grid). Missing file → flat colours. 2.5D look (Render tab "2.5D depth", render-only): the physics line is the walkway's front edge; `Renderer::setDepthView()` per view sets a vanishing point that top faces / obstacle sides / the corridor wall are projected toward, plus layered parallax, `queueContactShadow` (queue before `drawTerrain`, which paints back-to-front and draws shadows at floor depth) and `drawTerrainForeground` ("Foreground props"). Robots are drawn mid-walkway: `drawTerrainBack` -> robots inside `beginActors()`/`endActors()` -> `drawTerrainFront` + ground markers; screen-space overlays tied to a robot must map through `actorTransform()` (the editor keeps `_mainActorXf`). The design being edited is drawn the same way (`Editor::designXf()`): `screenToWorld()` returns design coordinates through its inverse and `worldPerPixel()` is in design units; terrain editing must use `screenToCanvas()` (raw world) |
| `render/render_settings.*` | GL-free `RenderSettings` (per-layer visible/opacity, population/color modes, overlays), JSON persisted to `render_settings.json` |
| `editor/` | Editor app split by concern: `editor` (lifecycle, selection, file I/O, undo, run loop), `editor_input`, `editor_render`, `editor_preview` (best-robot window), `editor_terrain` (terrain edit mode), `editor_handles` (canvas handles), `editor_actions` (properties-panel `act:` buttons and numeric field edits), `editor_controllers` (subsystems, skill libraries, train target, slot files, per-skill fitness) |
| `editor/ui/` | Side-panel widths/collapse live in `LayoutMetrics` (from `RenderSettings`, set by `UIManager`): always use `leftPanelW()` / `rightPanelW()` / `canvas*()`, never fixed fractions. Hand-rolled UI: bitmap font (`ui_text`), widgets, menu bar, toolbar, properties/library panels, render panel (Render tab of the right panel), file dialog, fitness editor, status bar; `*_layout` files compute geometry |
| `evolution/network_io.*` | Save/load a single network (NEAT genome or ES MLP) as `neuralmech-network` JSON |
| `util/mini_json.*` | Self-written JSON parser/writer |
| `util/png_decode.*` | Self-written PNG reader (inflate + filters) for tilesets |

Example JSON files in `examples/`: `robot.json` / `example_robot.json` / `example_robot_vision.json` / `example_robot_advanced.json` (robot designs; the last uses every part/sensor/actuator type), `example_robot_skills.json` (main = master + walk/hop skills, plus an independent tail controller; networks go to `examples/skills/` once trained), `fitness_*.json` (fitness configs), `terrain_*.json` (terrains; `terrain_underground.json` is the tileset test level, Terrain > Load Underground Test). `gfx/` is copied next to the binary like `examples/`.

## Conventions
- Namespace `mech`, `#pragma once`, snake_case filenames, PascalCase types, camelCase methods.
- Rendering is OpenGL immediate mode (`glBegin/glEnd`); UI is custom, DPI-scaled via `uiScale`.
- Adding an evolution algorithm: implement `IEvolutionStrategy` (+ `INetwork`), add enum value in
  `evolution_strategy_type.h` (name + string parsing), register in `strategy_factory.cpp`, add to CMake.
  To support saved networks, also add the network type to `network_io.cpp` and override `seedFrom()`.
- Network inputs: add a channel kind in `robot/input_layout.h`, emit it in `buildInputLayout()`, compute
  it in `Robot::getInputs()`. Outputs likewise: `OutputChannel` / `buildOutputLayout()` /
  `Robot::applyOutputs()`. Optional channels are appended after the original ones and only emitted
  when enabled, so designs without them keep the exact old layout (no version bump needed). If the
  meaning of existing inputs changes, bump `kInputLayoutVersion` (saved networks record it and
  mismatches are rejected).
- Controllers (`RobotDesign::mainSub` + `subsystems`): main (id 0) owns every item no subsystem
  lists; each controller is a single network or a master + skill library. `classicController()`
  designs (no subsystems, main single, scope All) take the original one-network path everywhere
  (`Robot::think()` → `network().compute(getInputs())`), so their layouts/files never change.
  Otherwise `Robot::network()` is the **trainee** (the `TrainTarget`: one slot evolves, all others
  are frozen files in the shared `BrainTemplate`); call `Robot::setBrain()` after `setNetwork()`
  wherever robots are built, and drive them with `Robot::think()`. Controller layouts are index
  maps into the robot layouts; their `hash()` (kinds + item ids, not names) is saved as
  `layoutHash` in network files and checked on load. Network paths live in the design (resolved on
  load, written relative by `saveToFile`); embedded objects inside `subsystems` use keys that never
  collide with top-level ones (`skillFitness`, `own*`), since `mini_json` lookups are first-match.
- Per-step robot state (clock, energy, cooldowns, grips, joint breaking) advances in
  `Robot::applyOutputs()`, which every loop calls once per step; `ChampionReplay` never calls
  `updateScore()`.
- `world->joints` entries are never removed at runtime (robots hold indices): broken joints and grip
  welds use `PhysicsWorld::breakJoint()` / `reviveJoint()`.
- Properties-panel toggles/cycles for design items use button ids `act:<name>`, handled by
  `Editor::designAction()` / `designActionOn()` in `editor/editor_actions.cpp`.
- Design files embed the fitness config (`"fitness": {...}`, `FitnessConfig::toJson`) and training params
  (`"training": {...}`, `trainingParamsToJson` in `evolution/evolution_config.cpp`; editor side
  `SimParams::setTraining`) and carry optional
  `link*` keys (`DesignLinks`: last network / terrain file, or a `formatGeneratorSpec` string). Both are
  written by `RobotDesign::saveToFile` only, never by
  `toJsonString()` (which drives undo and the dirty check). `Editor::currentLinks()` builds them;
  `main.cpp` folds them into the CLI paths where no flag was given.
- Robots spawn at `TerrainDesign::spawnOffset()`; designs are authored relative to the legacy ground top
  (`kLegacyGroundTop = -0.1`). Height/fall fitness terms are terrain-relative via `FitnessSample::groundOffset`.
- Loaded NEAT genomes must go through `NEATGenome::claimFreshInnovations()` before joining a population
  (innovation IDs are global statics and would otherwise collide).
- Prefer self-written code over new libraries.

## Git
- Never `git add` or `git commit` (or push). Leave all changes unstaged in the working tree; the user reviews and commits them.
