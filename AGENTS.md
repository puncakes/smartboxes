# AGENTS.md — NeuralMech-CPP

Context for AI coding agents. User-facing docs: `README.md`.

C++17 / OpenGL port of a Unity NEAT project: evolves neural-network controllers for 2D physics
robots. Real-time viewer, headless trainer, and an in-app editor (robot, terrain, fitness,
controllers/skills, background training sessions, champion replay).

## Rules
- **Never `git add` / `commit` / `push`.** Leave changes unstaged; the user reviews and commits.
- Dependencies are **GLFW, Box2D 3.x, system OpenGL only**. Prefer self-written code over new libraries.
- **New .cpp files go in `SOURCES` in `CMakeLists.txt`** (no globbing).
- Stay portable (Windows/MinGW + macOS): no POSIX-only calls (e.g. `localtime_r`) without a `_WIN32` branch.
- Style: namespace `mech`, `#pragma once`, snake_case files, PascalCase types, camelCase methods.

## Token economy
- Don't read `build/`, `cmake-build-*/`, `vcpkg_installed/`, `gfx/*.png`; skip `README.md` (user docs, duplicated here).
- Navigate with the Layout table + Grep; read files by line range. Biggest: `part_manipulator.cpp`,
  `robot_design_json.cpp`, `slot_sessions.cpp`, `robot.cpp`, `physics.cpp`, `terrain_renderer.cpp` (700–1000 lines).
- Build quietly: `cmake --build --preset windows-debug 2>&1 | grep -E "error|warning:" | head -40`
  (full log only if that is empty but the build failed).
- Keep smoke tests small and filtered: `--headless --generations 5 --population 30 | grep Generation`;
  compare before/after with `diff` rather than pasting both outputs.
- Use `--check-design F` instead of reading design JSON / `robot_design_json.cpp` to check round-trips.
- Screenshots cost the most: only for visual changes, one per change; frame the relevant part with
  `--screenshot-select` / `--screenshot-tab` instead of taking several full shots.
- Don't re-read a file after editing it; scope `git diff` to the paths you touched (many files are modified).

## Build & run
```bash
# Windows (vcpkg manifest, VCPKG_ROOT set; MinGW + Ninja, x64-mingw-static)
cmake --preset windows-debug && cmake --build --preset windows-debug
# macOS
brew install cmake glfw box2d && cmake -S . -B build && cmake --build build -j

./build/neuralmech                       # robot editor (the default mode; --editor is accepted too)
./build/neuralmech --headless --generations 100 [--save-network n.json | --load-network n.json]
```

## Verifying changes (no test suite)
- **Headless smoke test**; runs are deterministic for any `--threads` count, so diff the
  `Generation ...` lines before/after a change that should not alter evolution.
- `--check-design F`: prints input/output channels, every controller's layout + file status, and the
  re-saved JSON (round-trip check).
- `--train-target SUB[:master|:skill:NAME]`: which network headless training evolves.
- `--bench-sessions N --population P [--bench-seconds S]`: N sessions of P vs one runner of N×P, in
  robot-steps/s (use a release build).
- Run smoke tests and screenshots from a throwaway copy (binary + `examples/` + `gfx/`), not from `build/`: session
  runs auto-save networks next to the design. Before/after screenshots only compare when taken back to back (the
  framebuffer follows the display's DPI; hover, the status bar's mouse position and simulated drags follow the real mouse).
- **Screenshots** (no interaction): `--design X --terrain-gen stairs --screenshot out.png
  [--screenshot-run --screenshot-frames 300]`, plus:
  - `--screenshot-select SEL[:open]` — `ID[:HANDLE:DX:DY]` part (optionally dragging a handle; ids in
    `canvas/part_manipulator.h`), `[t|j|x|y|s]ID:m:DX:DY` snapped move drag of a part / thruster / joint anchor / sensor
    (`canvas/part_snap.cpp`), `tID[:DX:DY]` thruster rotate, `jID[:DX:DY]` piston/wheel axis,
    `xID`/`yID`/`sID` contact sensor / ray sensor / scanner, `cID` controller (0 = main).
    `:open` opens the parent chooser.
  - `--screenshot-tab robot|train|terrain|render`, `--screenshot-menu file|edit|simulate|view|terrain`
  - `--screenshot-tooltip NAME` — tooltip of a properties field / button id (or the Skills window help strip)
  - `--screenshot-sessions N` (train first N skills in background sessions, auto-save on),
    `--screenshot-view K` (show session K), `--screenshot-skills SEL` (Skills & Sessions window with
    slot `main:skill:walk` or session `s1` selected; `-` = default)
  - `--screenshot-test K1,K2` (start a test drive, press those test keys at evenly spaced frames)
  - `--screenshot-fitness P` (open the fitness editor; `P` = a preset to load first, e.g. `Jump`, or `-`)

## Layout (`src/`)
| Path | Purpose |
|------|---------|
| `main.cpp` | Mode selection only: parse options, build the terrain, call one mode from `app/` |
| `app/` | Command line: `cli_options` (flags → `CliOptions`, usage text), `design_setup` (a `--design`'s saved training params / links / slot course as defaults, terrain building), `modes.h` + `run_headless`, `run_editor` (also applies `--screenshot*`), `check_design`, `bench_sessions` |
| `mech_math.*` | Vec2/Mat3/Mat4/Rng |
| `physics/` | Thin Box2D 3.x wrapper: bodies/joints/thrusters, terrain chains, ray casts, ground contacts. `ownerId != -1` robots don't collide with each other |
| `robot/` | `robot_design` (editable blueprint; `robot_design.cpp` = add/remove/find/pick, `_parts` = part geometry, `_fragments` = copy/paste, re-parenting, presets, `_controllers` = subsystems + test-drive setup, `_json` = one read/write function per item kind) → `Robot` (sensors → network → motors/thrusters). `input_layout.*`: single source of input **and** output count/order/names. `controller_layout.*`: per-controller layouts + `TrainTarget`. `robot_brain.*`: `BrainTemplate` (frozen networks, loaded once per run) + per-robot `RobotBrain` (skill switching, signals) |
| `terrain/` | `TerrainDesign` (polylines, obstacles, spawn/finish/killY, JSON), seeded `terrain_generator` |
| `sim/` | `SimulationRunner` (population sim loop, evolution timing, playback, test drive), best-genome replay |
| `training/` | `training_session` (`SessionManager`, one thread per session), `slot_setup` (controller-slot lookups in a design, course flipping, default network paths; shared by the editor and `app/`) |
| `evolution/` | `IEvolutionStrategy` / `INetwork`, `strategy_factory`, `EvoStrategyType`, `fitness_config`, `evolution_config`, `network_io` (one network as `neuralmech-network` JSON) |
| `evolution/neat/`, `evolution/openai_es/` | NEAT (genome, k-means speciation, GA) and OpenAI-ES (`mlp_network`) |
| `render/` | `Renderer` in two files: `renderer` (window, frames, primitives) and `terrain_renderer` (terrain, 2.5D depth, shadows, markers); `color.h` (`Color`, taken by every draw call), `robot_painter` (`RobotPainter`: robots and design items drawn the same way in every view), `tileset` (terrain textures, 2.5D), `render_settings` (GL-free, persisted to `render_settings.json`) |
| `editor/` | `Editor` = coordinator: window, core objects, run loop and the steps that cut across components (selection changes, file I/O, undo, starting runs). `editor.cpp`, `editor_input` (event routing, canvas press / release / click), `editor_render` (the frame; `renderWorld` = the draw order below), `editor_types.h` (`SelType`, `Tool`). The Train tab's parameters, gravity and the fitness being edited are one `EvolutionConfig` (`Editor::training()`; `baseRunConfig()` = what a run uses). Components hold references to the core objects they use plus `Editor& _ed` for coordinator calls; reach one from outside via `editor.<accessor>()` |
| `editor/document/` | `DesignDocument` (design + undo history + dirty state), `design_history` |
| `editor/canvas/` | `EditorCamera`, `Selection`, `CanvasTools` (`tools()`: active tool, placing items, clipboard, re-parenting), `PartManipulator` (`manipulator()`: hover, handles, drags; snapping in `part_snap.cpp`) |
| `editor/terrain/` | `TerrainEditor` (`terrainEditor()`: the terrain, generator settings, terrain edit mode, its own undo history) |
| `editor/training/` | `SlotController` (`slots()`: train target, slot files, per-slot setup, sessions, Skills & Sessions commands; `slot_controller.cpp` + `slot_sessions.cpp`), `TestDrive` (`testDrive()`: test keys + defaults → `RobotBrain::Override`), `PreviewWindow` (`preview()`: best-robot window, session views) |
| `editor/commands/` | `property_fields` (one table row per numeric field: label, format, clamping setter, tooltip), `property_edit.cpp` (`Editor::commitPropertyEdit`: which object a field belongs to + after-edit steps), `actions` (one table row per button: click, shows-as-on, tooltip; plus the order in which the area dispatches are tried) |
| `editor/debug/` | `ScreenshotDriver` (`screenshots()`: everything behind `--screenshot*`) |
| `editor/ui/` | Hand-rolled UI: bitmap font (`ui_text`), widgets, menu bar, panels, file dialog, fitness editor, Skills & Sessions window (`ui_skill_trainer` = drawing + input, `ui_skill_trainer_layout` = geometry; K), status bar; `*_layout` files compute geometry. Right panel: `properties_builder.h` (`props::Builder` building blocks) + one file per tab / page (`properties_robot_tab`, `properties_controllers`, `properties_train_tab`, `properties_terrain_tab`, `test_panel_layout`), clipped by `properties_layout.cpp` |
| `util/` | `mini_json` (JSON parser/writer), `png_decode` (PNG reader), `thread_pool`, `key_names` (GLFW-free key names for test keys) |

`examples/` (copied next to the binary, like `gfx/`): `example_robot.json` (the default
walker, opened by the editor at startup) and `terrain_*.json` (`terrain_underground.json` = tileset test
level). No example fitness files or designs with controllers/skills are shipped: build those in the editor
or a scratch file when a test needs one.

## How-tos
- **Evolution algorithm**: implement `IEvolutionStrategy` + `INetwork`, add the enum value (name +
  parsing) in `evolution_strategy_type.h`, register in `strategy_factory.cpp`, add to CMake. For saved
  networks also add the type to `network_io.cpp` and override `seedFrom()`. Default strategy is
  OpenAI-ES (`EvolutionConfig::strategy`); saved settings / loaded networks keep theirs.
- **Network input/output**: channel kind in `robot/input_layout.h` → emit in `buildInputLayout()` →
  compute in `Robot::sensorInputs()` (a `case`, or a `*Input()` helper if it needs more than a line; outputs:
  `OutputChannel` / `buildOutputLayout()` / `Robot::applyOutputs()` with its `drive*()` helpers). Append optional channels after existing ones, emitted only when enabled, so
  old layouts are unchanged. If the meaning of existing inputs changes, bump `kInputLayoutVersion`.
- **Properties-panel field**: a row in the table of its object type in `editor/commands/property_fields.cpp`
  (name, label, decimals, getter, clamping setter, tooltip) + `fieldRow(object, "name", id)` in the layout
  (`properties_*_tab.cpp`). Follow-up work (joints staying attached, live sim updates) goes in the after-edit step of
  `Editor::commitPropertyEdit` (`property_edit.cpp`).
- **Properties-panel button**: a row in `kActions` (`editor/commands/actions.cpp`: id, click, shows-as-on, tooltip) + the
  button in the layout. Buttons of sessions / controllers / the test drive are dispatched inside those components
  (`SlotController::sessionAction` / `controllerAction`, `TestDrive::action`); `runAction()` tries them first, in that order.
- **Tooltip** (required for every new field/button): fields and table buttons carry theirs in their row. The rest is in
  `editor/ui/ui_help.cpp`: `buttonHelp` (area-dispatched `act:` buttons), `renderWidgetHelp`, `fitnessButtonHelp`,
  `skillTrainerHelp`.
- **Editor behaviour**: put it in the component that owns the state it changes (see `editor/` rows of the Layout table);
  add a method to `Editor` only for a step that involves several components. A component reaches others through
  `_ed.<accessor>()`, never by including another component's internals.
- **Top-menu item**: `{label, action}` in `MenuBar::items()` (`ui_menu_bar.cpp`).
- **UI drawing**: named `Theme::` colours (`editor/ui/ui_types.h`; `Color` is in `render/color.h`) with the `Color`/`UIRect`
  overloads of `drawUIRect` / `drawUIRectOutline` / `drawUILine` / `drawText` (`ui_text.h`);
  `ui::mousePos()` is in UI space. Panel sizes come from `LayoutMetrics`: use `leftPanelW()` /
  `rightPanelW()` / `canvas*()`, never fixed fractions. UI is DPI-scaled via `uiScale`.

## Invariants & gotchas
**Controllers** (`RobotDesign::mainSub` + `subsystems`)
- Main (id 0) owns every item no subsystem lists; each controller is a single network or master + skills.
- `classicController()` designs (no subsystems, main single, scope All) use the original one-network
  path (`Robot::think()` → `network().compute(getInputs())`); their layouts/files must never change.
- Otherwise `Robot::network()` is the trainee (`TrainTarget`); all other slots are frozen files in the
  shared `BrainTemplate`. Wherever robots are built call `Robot::setBrain()` after `setNetwork()`, and
  drive them with `Robot::think()`.
- Controller layouts are index maps into the robot layouts; `hash()` (kinds + item ids, not names) is
  saved as `layoutHash` in network files and checked on load.
- Per-slot course/training params are a `SlotSetup` (`DesignSkill::setup`, `DesignSubsystem::ctrlSetup`;
  keys `skillTerrain*`/`skillTraining`, `ctrlTerrain*`/`ctrlTraining`, written only when set). Resolve
  via `SlotController::slotTerrain` / `slotConfig`; never flip the editor's terrain for a slot.

**Design JSON**
- `mini_json` lookups are first-match: keys of objects embedded in `subsystems` must not collide with
  top-level keys (hence `skillFitness`, `own*`).
- `"fitness"`, `"training"` and `link*` keys (`DesignLinks`, built by `Editor::currentLinks()`; `app/design_setup.cpp`
  uses them when no CLI flag is given) are written by `RobotDesign::saveToFile` only, never by
  `toJsonString()` (which drives undo and the dirty check). Network paths are stored relative.

**Threads** (each training session steps its own `SimulationRunner` on its own thread)
- Touch a session's runner only under `TrainingSession::lockForUi()` (or while swapped into the
  editor's `_simRunner` by `SessionManager::focus`). `SlotController` (which owns the sessions) must stay declared
  after `_simRunner` in `Editor`: sessions join their threads on destruction.
- Process-wide state must stay thread-safe: Box2D world create/destroy via the `PhysicsWorld` mutex
  (max 128 worlds: `PhysicsWorld::liveCount()`, `SimulationRunner::setWorldCap`); NEAT innovation
  statics via their mutex in `neat_genome.cpp`; `mech::rng` is `thread_local`.
- Network files are written atomically (temp + rename).
- `ThreadPool::shared()` accepts concurrent `parallelFor` calls. Sessions get ~`kRobotsPerWorld`
  robots per world (cost is ~quadratic per world). `stepBatch` / `stepWorlds(k)` must give the same
  fitness as k single steps.

**Simulation**
- Per-step robot state (clock, energy, cooldowns, grips, joint breaking) advances in
  `Robot::applyOutputs()`, called once per step by every loop. `ChampionReplay` never calls `updateScore()`.
- Episode layout: call `Robot::setEpisode(fitness, duration)` after building a robot wherever it runs scored
  episodes or replays one (never for test drives). It sets up the fitness' scoring rounds (`FitnessConfig::rounds`:
  fresh `FitnessStats` per round, fitness = mean) and hands-off score delay (`handsOffDelay`: `think()` idles the
  trainee). Both count steps per robot, so batched stepping gives the same result; at their defaults nothing changes.
- Test drive (`SimulationRunner::startTest` / `refreshTest`, `BrainTemplate::buildTest`): every network frozen.
  `RobotDesign::testKeys` (JSON `testKeys`, `tk*` keys; target = skill by name, network file, or `tkAuto` = master /
  own network) and `testDefaults` (JSON `testDefaults`, `td*` keys; driver per controller while no key is active:
  auto, skill, file or none = idle) map to per-controller `RobotBrain::Override`s. Both are edited only from the
  test panel (`Builder::testPanel`, replaces the right panel while driving; `act:test*` in `editor/training/test_drive.cpp`).
  Only test drives call `setOverrides`; training never does, so its results are unchanged.
- `world->joints` entries are never removed (robots hold indices): use `PhysicsWorld::breakJoint()` /
  `reviveJoint()`.
- Loaded NEAT genomes must go through `NEATGenome::claimFreshInnovations()` before joining a population.
- Robots spawn at `TerrainDesign::spawnOffset()`; designs are authored relative to
  `kLegacyGroundTop = -0.1`. Height/fall fitness is terrain-relative (`FitnessSample::groundOffset`).
- Direction: fitness has `move_right` / `move_left` (legacy `forward_distance` loads as `move_right`);
  course terms follow `FitnessStats::courseDir` (towards the finish). Mirror terrains with
  `TerrainDesign::mirrorX` / generator `dir=left`.

**Rendering** (OpenGL immediate mode)
- Tilesets: `gfx/<name>_tileset.png` (made by `tools/gen_underground_tileset.py`), chosen by a terrain's
  `"tileset"` key (missing = `TerrainDesign::kDefaultTileset`, so 2.5D is the default; `"none"` = flat); world-projected UVs + edge strips. Missing file → flat colours.
- 2.5D depth is render-only: the physics line is the walkway's front edge; `Renderer::setDepthView()`
  sets the vanishing point per view. Draw order: `queueContactShadow` → `drawTerrainBack` → robots
  inside `beginActors()`/`endActors()` → `drawTerrainFront` + ground markers → `drawTerrainForeground`.
- Screen-space overlays tied to a robot map through `actorTransform()` (editor: `Editor::mainActorXf()`, UI pixels via `canvasToUi()`). The
  edited design is drawn via `Editor::designXf()`: `screenToWorld()` / `worldPerPixel()` are in design
  coordinates; terrain editing must use `screenToCanvas()` (raw world).
