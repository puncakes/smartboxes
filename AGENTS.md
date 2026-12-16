# AGENTS.md — NeuralMech-CPP

Context for AI coding agents. User-facing docs: `README.md`.

C++17 / OpenGL port of a Unity NEAT project: evolves neural-network controllers for 2D physics
robots. Real-time viewer, headless trainer, and an in-app editor (robot, terrain, fitness,
controllers/skills, background training sessions, champion replay), around it a game: a campaign of
levels that robots trained in the workshop are attempted on.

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

./build/neuralmech                       # the game: main menu → levels / workshop (`--editor` = straight to the workshop)
./build/neuralmech --headless --generations 100 [--save-network n.json | --load-network n.json]
```
`levels/`, `robots/`, `parts/` and `gfx/` are copied next to the binary only when it is relinked (`levels/` and
`robots/` are replaced, not merged). After editing only those, run from the repo root or copy them by hand.

## Verifying changes (no test suite)
- **Headless smoke test**; runs are deterministic for any `--threads` count, so diff the
  `Generation ...` lines before/after a change that should not alter evolution.
- `--check-design F`: prints input/output channels, every controller's layout + file status, and the
  re-saved JSON (round-trip check).
- `--train-target SUB[:master|:skill:NAME]`: which network headless training evolves.
- `--attempt` (with `--design`, `--terrain F` and `--load-network F` or the design's slot files): one judged run at
  the terrain's objectives, nothing trained. Prints `Attempt: WON|LOST(fell|hazard|timeout|destroyed|cargo) time=…
  objectives=k/n items=a/b stars=0..3 help=none|assisted|piloted` (+ ` enemies=k/n hull=0..1` on a level with enemies,
  ` crates=intact/n` on one with crates); exit code 0 won / 1 lost / 2 could not start (e.g. no required
  objective, or `Attempt: REFUSED(budget) cost=… budget=…` when the robot costs more than the level's budget).
  `--attempt-seed N` picks the level's variation (same seed = same run);
  `--attempt-assists "1.5:waypoint:6:1,2:air_strike:9:1,4:recover,5:extra_time"` spends assists at those attempt times
  (refusals are printed). Both also apply to `--screenshot-attempt`.
  `--attempt-pilot "0:walk_left,4:-,5.5:walk_right"` forces skills at those times, as a player's test keys would on a
  piloted level (`TIME:[CONTROLLER/]SKILL`, `-` = hands off; marks the attempt as piloted). `--attempt` applies the
  design's test defaults (`td*`) like the game does.
- `--fitness F`: a fitness file, or a preset's name (`--fitness Objectives`, `--fitness "Walk 1m/s"`).
- `--es-rank-ties`, `--es-obs-norm`, `--hidden2 N`: the optional OpenAI-ES settings (all off by default; see
  OpenAI-ES options below). A run without them must stay bit-identical.
- `--terrain-gen "TYPE,items=N,goal=1,enemies=N,crates=N,spawners=N"`: generated course with N collectibles, a goal zone, N
  practice targets, N crates to deliver to the end (+ their objectives) and N target spawners (pop-up targets). The ground is the same as without them,
  and each kind has its own RNG stream.
- `--check-level F`: what is wrong with a terrain file's level (`problem: …` = cannot be won like this, `remark: …`)
  and `verified: yes|no|stale` (the author's winning playtest, see Level designer); exit code 0 fine / 1 a problem.
  A level with events also prints one `spawner: …` / `event: …` / `actor: …` line each; `--attempt` then adds
  ` events=fired/n` and ` cues=n` (presentation actions that came due).
- `--check-campaign`: one line per campaign level (`n | chapter | file | title | control | stars | rewards | starter |
  courses`) plus `problem: …` (a listed level that is missing or cannot be won, an unknown reward part, a bad course
  spec or fitness preset, an unreadable starter pack, more stars needed than can be had) / `remark: …`; exit code
  0 fine / 1 a problem. Run it from a folder that has `levels/`, `robots/` and `parts/`.
- `--unlock-all`: every campaign level open and every catalog part free (testing; nothing is written).
- `--design F --pack-robot OUT` / `--unpack-robot PACK` (into the profile's `robots/`, so pass `--profile DIR`): a
  robot as one file and back. `--check-design` on both designs (paths aside) must print the same.
- `--check-catalog`: one line per part-catalog entry (`id | category | label | root|mounted | cost | parts …`) plus
  `problem: …` (entry cannot be placed, art without a file) / `remark: …`; exit code 0 fine / 1 a problem.
  `--check-design F` also prints the design's `cost` (stderr).
- `--check-biomes`: one line per tileset of `gfx/` (`name | label | atlas WxH | descriptor … | sky | sun | back wall |
  layers n | decor n`) plus `problem: …` (unreadable atlas, a picture outside it, a bad descriptor entry); exit code
  0 fine / 1 a problem.
- `--biome NAME`: the look of the terrain, whatever built it (`--terrain`, `--terrain-gen`; kept by `--save-terrain`):
  a tileset name, or `none` for flat colours. Never changes a run's result.
- `--check-art`: one line per scenery picture of `gfx/scenery` (`scenery | name | WxH px | w x h m`) plus
  `problem: …` (unreadable file) / `remark: …`; exit code 0 fine / 1 a problem. `--check-level F` on a terrain with
  scenery adds `scenery: n pictures on m layers` and a `remark:` per picture file that is missing. Also one line per
  character sheet of `gfx/characters` (`character | name | label | WxH px | frame WxH (m) | anim:frames ...`).
- `--explore F [--explore-script "right:2;run:right:1;jump:right:1;use;next;choose:1;wait:1;print"] [--explore-door NAME]
  [--talk-story EFFECTS]`: a location file walked by script with a scratch story, no window (`right:S` / `left:S` =
  walk for S seconds, `use` = [E], `print` = the status line now). Prints each conversation line as it comes up and
  ends with `Explore: location=NAME pos=x,y ground=0|1 falls=n items=n talk=id use=PROMPT [request=goto:town#gate]
  flags=... credits=... quests=... parts=... robots=...`. The same script always prints the same lines.
  `--check-level F` on a location prints `location: yes` instead of `verified:`. An event's Dialog line prints as
  `Says: ...`; with a `campaign.json` next to the file its quests are on (`Quest done: ID`). Shops: the script ops `shop` (lists
  the open shop: `K) item | label | price | for sale|owned|problem: ...`), `buy:K` (`Bought: ...` / `Refused: ...`),
  `leave`. `--explore-story` (needs `--profile DIR`) uses and writes the profile's `story.json` instead of a scratch
  story and installs what was bought into the profile's `robots/` (`Install: ...` lines).
- `--play-talk F [--talk-id N] [--talk-choices "2,1"] [--talk-story "set:met, credits:+5"]`: a conversation of a level
  file played as text against a scratch story (effects of `--talk-story` applied first; the reply taken at each choice,
  default the first). Prints `Name: text` per line, the replies on offer, `Talk: ended lines=n`, `Request: …` (where an
  effect would send the player) and `Story: flags=… credits=… quests=… parts=… robots=…`.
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
    `xID`/`yID`/`sID` contact sensor / ray sensor / scanner, `cID` controller (0 = main),
    `gID,ID,…[:HANDLE:DX:DY]` multi-selection of parts (optionally dragging a handle of the box around it),
    `zN` / `iN` / `eN` / `pN` level zone / item / enemy / prop by index (enters terrain edit mode).
    `:open` opens the parent chooser.
  - `--screenshot-edit "OP;OP;…"` — Level Designer gestures, in order (`TerrainEditor::debugScript`; positions are
    raw world): `mode:ground|gameplay|scenery|story|settings` (`place:` and `select:` switch to their element's mode themselves),
    `pick:LIST:VALUE` (a pick list of the right panel: `pick:zoneKind:2`, `pick:objType.0:3`, `pick:eventWhen:3`,
    `pick:actTarget.0:n1`, `pick:addAction:dialog`, `pick:levelUse:level`; lists and values are the `kChoosers` rows
    of `actions.cpp`), `select:REF` / `add:REF` (`zN iN eN pN oN wN tN nN dN` = zone / item / enemy / prop / obstacle / spawner / event / story actor / scenery picture index, `vS.V` =
    vertex, `spawn`, `finish`), `grab:HANDLE:DX:DY` (`move`, or a handle of the single selection: `ne nw sw se rot
    travel radius patrol link point.K`; `link` = an event's knob, dropped on an enemy / item / spawner / actor; `point.K` =
    the point of its action K), `place:WHAT:X:Y[:shift]` (a Level Library id), `arm:WHAT`, `click:X:Y[:shift]`,
    `drag:X0:Y0:X1:Y1[:shift]`, `move:X:Y`, `key:copy|paste|dup|all|del|enter|esc|left|right|up|down|undo|redo|mark`
    (`mark` = an undo step here), `do:ACTION` (a button id of the designer's right panel, e.g. `do:addObjective`,
    `do:pick:addAction` = open that list), `snap:STEP`, `talk:CMD` (the dialog editor's commands: `talk:new`,
    `talk:open:ID`, `talk:close`, `talk:name:TEXT`, `talk:line` = a new line below the selected one, `talk:select:N`,
    `talk:says:TEXT`, `talk:speaker:ACTORID|you|none`, `talk:then:N|end|below`, `talk:if:COND`, `talk:does:EFFECTS`,
    `talk:reply:TEXT>N|end`, `talk:replyif:K:COND`; N = a line's number; no `;` in texts),
    `set:FIELD=VALUE` (a text or number field of the right panel typed in: `set:tNpcName=Mara`,
    `set:tZoneTarget=town#gate`, `set:tShopId:0=parts`),
    `save:FILE`. Check an edit by grepping the saved file rather than by a screenshot.
  - `--screenshot-place "OP;OP;…"` — catalog parts, in order (`CanvasTools::placeCatalog`; design coordinates):
    `ID:X:Y` (a click at X,Y with entry ID armed: mounts on the part there, snaps to a socket), `clear` (an empty
    design to build on), `arm:ID` (ID armed: its row lit, sockets shown), `find:TEXT` (the library filter),
    `save:FILE`. Check what was built by grepping the saved file or `--check-design` on it.
  - `--screenshot-camera X:Y:H` — the canvas looks at X,Y and shows H metres above and below (frame a robot: `0:1:1.3`)
  - `--screenshot-tab robot|train|terrain|render`, `--screenshot-menu file|edit|simulate|view|terrain` (with
    `--screenshot-edit`, i.e. in the Level Designer: `level|edit|view`)
  - `--screenshot-tooltip NAME` — tooltip of a properties field / button id (or the Skills window help strip)
  - `--screenshot-sessions N` (train first N skills in background sessions, auto-save on),
    `--screenshot-view K` (show session K), `--screenshot-skills SEL` (Skills & Sessions window with
    slot `main:skill:walk` or session `s1` selected; `-` = default)
  - `--screenshot-test K1,K2` (start a test drive, press those test keys at evenly spaced frames)
  - `--screenshot-attempt` (attempt the terrain's level; `--load-network F` stands in for an empty slot. Give it
    enough `--screenshot-frames` to see the result banner: 60 frames = 1 s)
  - `--screenshot-fitness P[:part:ROW]` (open the fitness editor; `P` = a preset to load first, e.g. `Jump`, or `-`;
    `:part:ROW` opens the part chooser of that term row; `--fitness F` loads a file first)
  - `--screenshot-screen menu|levels|brief:L|play:L` (a game screen; `L` = level id such as `campaign/01_first_steps`
    or its number in the list; `play` attempts it, so give it frames and usually `--attempt-seed`; briefing buttons
    to click first follow the level: `brief:1:starter`, `brief:2:course:0`, `play:1:starter`; `import:FILE` = Terrain > Import Level of that file,
    then the list; `explore:FILE[:EXPLORE SCRIPT]` = that location walked as a playtest, the script run first;
    `story[:EXPLORE SCRIPT]` = the main menu's Start / Continue Story with the profile's story, the script run first:
    what it asks for, e.g. a level's briefing, is then on screen). Every other
    `--screenshot*` flag starts in the workshop.
- **Always pass `--profile DIR`** (a scratch folder) when a windowed run could reach the game screens: attempts made
  there write `progress.json` into the profile, which otherwise is the real per-user folder. The profile also decides
  which catalog parts the Parts Library locks (a fresh one locks every campaign reward; `--unlock-all` lifts that).

## Layout (`src/`)
| Path | Purpose |
|------|---------|
| `main.cpp` | Mode selection only: parse options, build the terrain, call one mode from `app/` |
| `app/` | Command line: `cli_options` (flags → `CliOptions`, usage text), `design_setup` (a `--design`'s saved training params / links / slot course as defaults, terrain building), `modes.h` + `run_headless`, `run_attempt` (`--attempt`), `run_editor` (also applies `--screenshot*`), `check_design`, `check_campaign` (`--check-campaign`, `--pack-robot`, `--unpack-robot`), `run_explore` (`--explore`), `bench_sessions` |
| `mech_math.*` | Vec2/Mat3/Mat4/Rng |
| `physics/` | Thin Box2D 3.x wrapper: bodies/joints/thrusters, terrain chains, ray casts, ground contacts, kinematic bodies. `ownerId != -1` robots don't collide with each other; `privateSlot` = a robot's private collision group with its level props |
| `robot/` | `robot_design` (editable blueprint; `robot_design.cpp` = add/remove/find/pick, `_parts` = part geometry, `_fragments` = copy/paste, `attachFragment` (a fragment mounted on a host part), re-parenting, `_controllers` = subsystems + test-drive setup, `_json` = one read/write function per item kind) → `Robot` (sensors → network → motors/thrusters). `part_catalog.*`: the part catalog (`parts/*.json` → `CatalogEntry`, `placeCatalogEntry`, sockets) and `designCost` (what a design costs to build). `robot_pack.*`: a design plus every file it links to as one file (`RobotPack`, `packRobot` / `unpackRobot`). `input_layout.*`: single source of input **and** output count/order/names. `controller_layout.*`: per-controller layouts + `TrainTarget`. `robot_brain.*`: `BrainTemplate` (frozen networks, loaded once per run) + per-robot `RobotBrain` (skill switching, signals) |
| `terrain/` | `TerrainDesign` (polylines, obstacles, spawn/finish/killY, JSON; `level_scenery` = `Scenery`, the `TerrainDesign::scenery` member: hand-placed pictures on draw layers, a look only), seeded `terrain_generator`. `level_data` (`LevelData`, the `TerrainDesign::level` member: zones, items, enemies, props (crates, platforms, doors), objectives, time limit, control mode; a terrain with objectives is a level or a training course) and `level_progress` (`LevelProgress`: one robot's items / objectives / win-lose state its own copy of the enemies (hit points, cooldowns) and the mirrored state of its props), `level_check` (`checkLevel`: what is wrong with a level as authored; `levelContentHash` / `levelVerified`: the author's proof), `level_talk` (conversations, `TalkRunner`), `story_script` (the conditions / effects language), `level_shop` (`LevelShop`, `ShopItem`: a location's shops) |
| `sim/` | `SimulationRunner` (population sim loop, evolution timing, playback, test drive, judged level attempt → `AttemptResult`), best-genome replay |
| `training/` | `training_session` (`SessionManager`, one thread per session), `slot_setup` (controller-slot lookups in a design, course flipping, default network paths; shared by the editor and `app/`) |
| `evolution/` | `IEvolutionStrategy` / `INetwork`, `strategy_factory`, `EvoStrategyType`, `fitness_config`, `evolution_config`, `network_io` (one network as `neuralmech-network` JSON) |
| `evolution/neat/`, `evolution/openai_es/` | NEAT (genome, k-means speciation, GA) and OpenAI-ES (`mlp_network`) |
| `render/` | `Renderer` in three files: `renderer` (window, frames, primitives), `scenery_renderer` (`drawScenery`: the hand-placed pictures of one layer slot), `character_sprite` (`CharacterSheet`, `findCharacter`, `Renderer::drawCharacter`: animated people) and `terrain_renderer` (terrain, 2.5D depth, shadows, markers, the biome's sky / parallax layers / ground decor); `color.h` (`Color`, taken by every draw call), `robot_painter` (`RobotPainter`: robots and design items drawn the same way in every view), `tileset` (terrain textures, 2.5D), `sprite` (`findSprite`: part art `gfx/parts/<name>.png`, `Renderer::drawSprite`), `render_settings` (GL-free, persisted to `render_settings.json`) |
| `editor/` | `Editor` = coordinator: window, core objects, run loop and the steps that cut across components (selection changes, file I/O, undo, starting runs). `editor.cpp`, `editor_input` (event routing, canvas press / release / click), `editor_render` (the frame; `renderWorld` = the draw order below), `editor_types.h` (`SelType`, `Tool`). The Train tab's parameters, gravity and the fitness being edited are one `EvolutionConfig` (`Editor::training()`; `baseRunConfig()` = what a run uses). Components hold references to the core objects they use plus `Editor& _ed` for coordinator calls; reach one from outside via `editor.<accessor>()` |
| `editor/document/` | `DesignDocument` (design + undo history + dirty state), `design_history` |
| `editor/canvas/` | `EditorCamera`, `Selection`, `CanvasTools` (`tools()`: active tool, placing items, clipboard, re-parenting), `PartManipulator` (`manipulator()`: hover, handles, drags; snapping in `part_snap.cpp`) |
| `editor/terrain/` | `TerrainEditor` (`terrainEditor()`): `scenery_edit.cpp` = scenery layers and pictures (layer list, placing, handles, outlines); `terrain_editor.cpp` = the terrain, generator settings, the level's settings, new elements (`createElement`), its own undo history; `terrain_edit_tools.cpp` = terrain edit mode on the canvas, i.e. the level designer (picking, selection, handles, placing from the Level Library, surface drawing, snapping, clipboard, overlay, scripted gestures) |
| `editor/training/` | `SlotController` (`slots()`: train target, slot files, per-slot setup, sessions, Skills & Sessions commands; `slot_controller.cpp` + `slot_sessions.cpp`), `TestDrive` (`testDrive()`: test keys + defaults → `RobotBrain::Override`; also starts level attempts), `PreviewWindow` (`preview()`: best-robot window, session views) |
| `editor/commands/` | `property_fields` (one table row per numeric field: label, format, clamping setter, tooltip), `property_edit.cpp` (`Editor::commitPropertyEdit`: which object a field belongs to + after-edit steps), `actions` (one table row per button: click, shows-as-on, tooltip; plus the order in which the area dispatches are tried) |
| `editor/debug/` | `ScreenshotDriver` (`screenshots()`: everything behind `--screenshot*`) |
| `editor/shell/` | `GameShell` (`shell()`: main menu, level select, briefing, attempt screen; `game_shell_explore.cpp` = `Screen::Explore`, the player's character in a location). While a game screen is open it draws the whole frame (`renderWorld` + `renderUi`) and takes all input; `Screen::Workshop` = the editor |
| `game/` | Editor-free game data: `shop` (`shopOffers`, `buyOffer`, `installOwned`), `world_check` (`checkWorld`), `avatar` (`Avatar`: the player's character, a kinematic walker), `explore` (`ExploreSession`: a location being walked: the level's events, using things, conversations, doors), `story_save` (`StorySave`: the player's story in the profile's `story.json`: flags, quests, credits, owned parts / robots, location; answers story conditions and applies effects), `campaign` (`Campaign`: `levels/campaign.json` → chapters, level order, unlock rule, part rewards, suggested training courses, starter robots; `checkCampaign`), `level_catalog` (`scanLevels`: campaign `levels/` in campaign order + the profile's `levels/` → `LevelEntry`), `progress` (`Progress`: per-level attempts / wins / stars / best time in the profile's `progress.json`) |
| `editor/ui/` | Hand-rolled UI: bitmap font (`ui_text`), widgets, menu bar, panels, file dialog, fitness editor, Skills & Sessions window (`ui_skill_trainer` = drawing + input, `ui_skill_trainer_layout` = geometry; K), dialog editor (`ui_talk_editor`), status bar; `*_layout` files compute geometry. Right panel: `properties_builder.h` (`props::Builder` building blocks) + one file per tab / page (`properties_robot_tab`, `properties_controllers`, `properties_train_tab`, `properties_terrain_tab`, `properties_designer` = the Level Designer's pages and element cards, `test_panel_layout`), clipped by `properties_layout.cpp` |
| `util/` | `mini_json` (JSON parser/writer), `png_decode` (PNG reader), `thread_pool`, `key_names` (GLFW-free key names for test keys), `profile` (the player's folder: `profile::path(rel)`, `--profile DIR`) |

`levels/` (copied next to the binary): the campaign, one terrain file per level plus `campaign.json`, which lists
them by chapter in play order (file names are numbered to match, but the list decides) with what each adds: a lesson,
training courses, a starter robot, part rewards, stars needed. A level file the list does not name is shown after
the campaign, always open; a file without a required objective is skipped. Without `campaign.json` every level is
open, in file-name order, and no part is locked. `loc_*.json` are the story's locations (`loc_town` = Rustwater,
`loc_trail`, `loc_outpost`): `campaign.json` names the first one as `start` and lists the `quests` their people hand
out; each quest's goal is a won level, and a conversation's reply leads to that level's briefing.

`robots/` (copied next to the binary): the campaign's starter robots, one robot pack each (`<name>.robot.json`: the
design and its trained networks in one file). They were trained with this build's physics: after a change that
alters simulation results, re-check them with `--attempt` on their levels and retrain if they no longer win.

`parts/` (copied next to the binary): the part catalog, one design file per entry (see Part catalog below).
`gfx/parts/`: one sprite per catalog part plus `boxes.txt` (where the part's box is inside each picture), drawn by
`tools/gen_part_sprites.cpp` in the style of `concepts/robots/` (its own CMake target, not part of
the game: `cmake --build --preset windows-debug --target gen_part_sprites`, then
`build/windows-debug/gen_part_sprites gfx/parts [--sheet FILE]`; the sheet is every sprite on one enlarged picture
with the part boxes marked: look at that one file instead of the sprites).

`gfx/<name>_tileset.png` + `gfx/<name>_biome.json`: one biome each (see Biomes below). Desert, arctic, lava and
scrapyard are drawn by `tools/gen_biome_tilesets.cpp`, which writes the atlas and its descriptor together (its own
CMake target: `cmake --build --preset windows-debug --target gen_biome_tilesets`, then
`build/windows-debug/gen_biome_tilesets gfx [NAME]`; write into a scratch folder and look at the one atlas instead
of taking screenshots). `underground` has no descriptor and comes from the older `tools/gen_underground_tileset.py`.

`gfx/scenery/<category>_<what>.png`: the pictures the Level Designer's Scenery mode places (64 pixels per metre,
standing on their bottom edge). The shipped ones (town, wild, far) are drawn by `tools/gen_scenery_sprites.cpp` (its
own CMake target: `cmake --build --preset windows-debug --target gen_scenery_sprites`, then
`build/windows-debug/gen_scenery_sprites gfx/scenery [--sheet FILE]`; the sheet is every picture on one enlarged
picture: look at that one file instead of the pictures).

`gfx/characters/<name>.png` + `<name>.json`: animated people (the player = `player`, story actors by their `art`):
a grid of frames facing right plus a descriptor (`frameW` / `frameH`, `pxPerMetre`, `feetX` / `feetY`, `anims`: `anim`,
`row`, `count`, `fps`; the game asks for idle, walk, run, jump, fall, talk). Drawn by
`tools/gen_character_sprites.cpp` (target `gen_character_sprites`, then
`build/windows-debug/gen_character_sprites gfx/characters [--sheet FILE]`; the sheet shows a few frames of everyone).

`examples/` (copied next to the binary, like `gfx/`): `example_robot.json` (the default
walker, opened by the editor at startup) and `terrain_*.json` (`terrain_underground.json` = tileset test
level, `terrain_desert.json` = a biome with a sky). No example fitness files are shipped; the only shipped designs
with trained networks / skills are the packs in `robots/` (`--unpack-robot` one into a scratch profile when a test
needs a trained walker or a robot with two skills and test keys).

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
- **Level objective type**: enum value + name in `terrain/level_data.*` (`usesZone()` / `usesSeconds()`, `describe()`),
  its done-test, target point and partial progress in `LevelProgress` (`level_progress.cpp`), its pick-list label
  (`kObjectiveLabels`) and row controls in `Builder::objectiveList()` (`properties_designer.cpp`). Fitness, compass,
  HUD and attempts follow from those.
  A new zone kind / item kind: `level_data.*` + `Renderer::drawLevelElements` + `TerrainEditor::addZone` / `addItem`.
- **Enemy kind**: `LevelEnemy::Kind` + name in `level_data.*` (`shoots()`, `posAt()` = where it is at a level time),
  its look in `Renderer::drawLevelElements`, its field rows (`enemyStats`) and pick-list option (`enemyKinds`) in
  `Builder::elementCard()`, a Level Library row. Behaviour that needs the robot's parts or the terrain (who it shoots, line of sight) goes in
  `Robot::enemiesFire()`; state that is the enemy's own (hit points, cooldown) in `LevelProgress`.
- **Prop kind** (physical level object): `LevelProp::Kind` + name in `level_data.*` (`moves()`, JSON keys written only
  for that kind), where it belongs each step in `LevelProgress::propGoal()`, its body in `Robot::buildProps()` (kinematic
  if it moves; `Robot::moveProps()` drives it there), its look in `Renderer::drawLevelElements`, defaults in
  `propDefaults()` (`terrain_editor.cpp`), its field rows and `propKind` option in `Builder::elementCard()`, a Level
  Library row.
- **Weapon / thruster mode**: `DesignThruster::Mode` (+ its JSON `mode` name and extra keys, written only for that
  mode), its firing in `Robot::driveThruster`, its look in `RobotPainter` (`drawGun`), a library tool
  (`Tool::Add*` → `CanvasTools::addThrusterAt`) and its field rows in `Builder::thrusterProps()`. A mode reuses the
  thruster's output and cooldown input, so layouts of older designs are untouched.
- **Catalog part**: a design file `parts/<id>.json` (build it in the editor on a dummy part named `@host`, save, then
  add the header keys by hand: `catCategory`, `catAbout`, optional `catOrient: "away"`; the design's name is the
  label and must stay the first `name` in the file). Parts name their sprite with `art`; a core lists `sockets`.
  No code: the library, thumbnails and costs follow from the file. Check with `--check-catalog`.
- **Part sprite**: a recipe in `tools/gen_part_sprites.cpp` (a `Canvas` of the part's size in metres plus pixel
  margins for what overhangs it; layered `plate()`s, then `finish()`; add it to `all[]`), regenerate `gfx/parts`,
  name it in the part's `art`. Real art replaces a PNG without code changes: keep its line in `boxes.txt` in step
  with the picture (or delete the line: the picture is then stretched over the part as a whole).
- **Seeing the art in a screenshot**: the editor's joint and sensor markers cover it. Run from a folder whose
  `render_settings.json` hides them (`"jointsVisible": 0, "sensorsVisible": 0, "thrustersVisible": 0,
  "raysVisible": 0`) and use `--screenshot-run --screenshot-frames 3`.
- **Cost of a new item kind / setting**: a term in `designCost` (`robot/part_catalog.cpp`).
- **Biome**: a function in `tools/gen_biome_tilesets.cpp` (a `Theme` of colour ramps paints the standard regions via
  `Biome::standard`; extra pictures go anywhere outside the top-left 256x256 with `place()`, and `strip()` /
  `props()` / `stand()` write their descriptor entries; add it to `all[]`), regenerate into `gfx/`. No game code: the
  Terrain tab's picker, `--biome` and the menu's Next Biome find it by its file. Hand-made art works the same way:
  an atlas with the standard regions plus a descriptor. Check with `--check-biomes`.
- **Character**: a sheet + descriptor in `gfx/characters` (no code: the actor card's Looks list and `--check-art` find
  it). A generated one is a `Look` row in `tools/gen_character_sprites.cpp` (one rig, posed per frame by the `Anim`
  table, dressed per look); a new animation is a pose function + a row of `kAnims` there and whoever asks for it by
  name (`Renderer::drawLevelElements` for actors, `GameShell::renderExploreWorld` for the player).
- **Location** (a place the player walks): a terrain file with Use = Location (`lvLocation`), authored in the Level
  Designer like a level: ground, scenery, story actors with conversations, Door / Exit zones (`zName` = the door's
  name, `zTarget` = `LOCATION#DOOR` / `level:ID` / `workshop` / `shop:ID`), Interact Spots with their event. No code.
  Check with `--check-level`, walk it with F5 or `--explore`. A locked door is a door with a "When used" event that
  has a condition and says why (`!flag:gate_open` + a Dialog action): while an event fires for it the door stays shut.
  In a script, give elements their place by field after placing them (`place:npc:5:0;set:tNpcX=5`): a canvas click
  lands in the element's own coordinates, which are not the raw world's away from the view centre.
- **Shop**: Story page > Shops in a location (`lvShops`: `shId`, `shName`, `shStock` = "part:ID, robot:PACK,
  skill:PACK:SKILL", each with an optional `=PRICE`); whatever applies the effect `shop:ID` opens it. A new kind of
  item: `ShopItem::Kind` + its syntax in `terrain/level_shop.cpp`, its label / default price / problem in
  `shopOffers`, what owning it means in `buyOffer` and the files it brings in `installOwned` (`game/shop.cpp`).
- **Quest**: an entry of `quests` in `levels/campaign.json` (`quest` id, `questTitle`, `questText`, `questGoal` =
  conditions that complete it, `questReward` = effects), started by the effect `quest:start:ID` somewhere in the
  world. Credits for levels: `credits` (first win) and `starCredits` (per new star) on the level's campaign entry.
  Check with `--check-campaign`.
- **Scenery picture**: a PNG in `gfx/scenery` named `<category>_<what>` (no code: the Scenery palette lists every
  file under its category, `--check-art` checks them). A generated one is a function in
  `tools/gen_scenery_sprites.cpp` (an `Img` of its size in metres, painted at 32 px/m and written at twice that;
  call it from `main`). What a layer or a picture can be told (a new field): the member + JSON key in
  `terrain/level_scenery.*` (written only when not the default), its use in `Renderer::drawScenery`, a `tLay*` /
  `tDec*` case in `TerrainEditor::applySceneryField`, its tooltip in `findInfo` (`property_fields.cpp`) and its
  row in `Builder::sceneryPage()` / the `Sel::Decor` card.
- **Level Library element** (what the Level Designer can place): its id and defaults in `TerrainEditor::createElement`
  (`terrain_editor.cpp`), a row in `LibraryPanel::buildLevelCategories` under its mode + its colour in
  `libraryItemColor`, its mode in `TerrainEditor::modeOfPlace` / `modeOf`. An element
  of a new kind also needs a `TerrainEditor::Sel` value with its cases in `terrain_edit_tools.cpp` (`exists`, `posOf` /
  `setPos`, `boxOf` or `circleOf` for outline and handles, `pick`, `selectInRect`, delete, clipboard, `refFromTag`),
  its card in `Builder::elementCard()` and a check in `checkLevel` (`terrain/level_check.cpp`) for whatever can make
  it pointless.
- **Pick list** (a choice among named options in the designer's right panel): a row in `kChoosers`
  (`editor/commands/actions.cpp`: name, what is chosen now, choosing a value, tooltip) + `chooserRow(id, label,
  options)` in the layout; the setter it calls lives in `TerrainEditor` (`setZoneKind`, `setEventWhen`, …). A list per
  row of something is `name.<index>` (`objType.2`). Scripts choose with `pick:LIST:VALUE`.
- **Story condition / effect** (the script of conversations and events): a `StoryTerm::Verb` + its parsing in
  `parseStoryCond` / `parseStoryEffect` (`terrain/story_script.cpp`; the help texts `storyCondHelp` /
  `storyEffectHelp` and the tooltips that list the language: `tEvIf`, `tActDo` in `property_fields.cpp`, `cond` /
  `effects` in `TalkEditor::help`), what it asks in `StoryFacts` + `storyHolds`, or what it changes in
  `StorySave::apply`. An effect that sends the player somewhere is a `StoryRequest` kind, acted on by whoever plays
  the conversation.
- **Level event action** (what an event does): `LevelAction::Type` (before `Other`) + its JSON name and label in
  `terrain/level_events.cpp`, `kLevelActionTypeCount`. One that changes the run: add it to `gameplay()` and act in
  `LevelProgress::runAction` (per robot, batch-step safe). One that is only shown (camera, dialog): leave it out of
  `gameplay()`; it is then recorded as a cue and played for the watched robot (`Editor::drawLevelHud` shows Dialog).
  A presentation action is played in `storyAt`; one with a point (`hasPoint()`) gets a `Handle::Point` diamond on
  the canvas and `tActX` / `tActY` rows for free; its entry goes in the "Add action..." list of the event card
  (`Builder::elementCard()`, made by `TerrainEditor::addAction`).
  What the link handle makes when dropped on an element: `TerrainEditor::dropLink`. A new trigger: `LevelEvent::When`
  + `LevelProgress::eventCondition`, `TerrainEditor::eventRefChoices` (what it may wait for; `refLabel` names them).
- **Level assist type** (lifeline): `LevelAssist::Type` + name / label in `level_data.*`, its effect in
  `SimulationRunner::useAssist`, a uses field (`tAssist*` row of `kLevelFields`) in `Builder::gameplayPage()`, its
  button in `Builder::testPanel()` (`act:testAssist:<name>`, tooltip in `buttonHelp`) and in `GameShell::drawPlay`.
  The HUD line, the limit of uses, the assist log and `--attempt-assists` follow from those. One that needs a point
  (`levelAssistNeedsPoint`) is spent by a click: `TestDrive::canvasClick` (a waypoint unless a strike is armed).
- **Campaign level**: the terrain file in `levels/` (authored like any level, `lvAttemptOnly` set), then its entry in
  `levels/campaign.json` under its chapter: `file` (stem), `lesson`, optional `starter`, `needStars`, `rewards`
  ("id, id" of catalog parts) and `courses` (`course` name, `gen` spec, `fitness` preset, `random`, `tip`). No code.
  Check with `--check-campaign`, and prove the level can be won by a robot trained on its suggested courses
  (`--headless … --terrain-gen SPEC --terrain-random --fitness PRESET`, then `--attempt`). Keep brief + lesson to
  about nine lines of the briefing (roughly 700 characters together): what does not fit is cut.
- **Starter robot**: build and train the design in a scratch folder (its networks in `<name>_networks/`, the main
  network named in the design's `main` object), `--design F --pack-robot robots/<name>.robot.json`, name it as a
  level's `starter`. Skills meant to be switched by test keys are trained in rounds with a hands-off score delay
  (`rounds`, `scoreDelay`, `handsOffDelay` in the skill's fitness), or they only work from the spawn pose.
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

**Part catalog & art** (`robot/part_catalog.*`, `render/sprite.*`)
- `DesignPart::art` (sprite name) and `sockets` (part-local snap points) are looks / editing aids only: never
  physics, never layouts or `layoutHash`. Both are written to the design JSON after `hp` and only when set, so older
  designs round-trip unchanged. A sprite is drawn in the part's frame with its box rectangle (`gfx/parts/boxes.txt`
  → `Sprite::box*`) stretched over the part's box (`artSize()`): the rest of the picture overhangs the part, so
  art is wider than the collision shape and resizing a part scales its art. Callers of `Renderer::drawSprite` pass
  the part's size, never the picture's. Parts are drawn in design order (a limb over its parent), so a sprite
  carries the joint housing at its own root end.
  A missing file falls back to the flat shape (reported once). `RenderSettings::partArt` turns art off.
- A `Robot` copies its parts' art names (`partArt(k)`, parallel to `bodyIdList()`; empty when no part has art):
  painters must not look them up in the edited design, which a session's robots may no longer match.
- A catalog entry is a design fragment. Its `@host` part is a placeholder: `RobotDesign::attachFragment` maps it to
  the clicked part, so the entry's mount is an ordinary joint of the fragment (a rigid mount = a passive hinge with
  limits 0..0). The mount point is the anchor of the first joint on `@host`. Entries without `@host` are roots
  (cores): placed freely, or dropped on a part, which then takes their shape / physics / art / sockets
  (`applyCatalogRoot`). `pasteFragment` is `attachFragment` without a host plus the `_copy` names.
- The catalog is loaded once (`partCatalog()`, main thread, first use) from `parts/` next to the binary (or the
  source tree when run from a build folder). `LibraryItem::entry` points into it.
- Cost is computed from the design itself (`designCost`: parts by mass and extra hit points, motors, thrusters,
  guns, sensors), never stored: hand-built and catalog parts are priced alike and tweaking a part re-prices it.
  A level's `budget` (`lvBudget`, written after `lvProof*` only when set, so existing proofs stay valid) refuses
  attempts by costlier robots: `TestDrive::start` (toast), `--attempt` (`REFUSED(budget)`, exit 2).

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

**OpenAI-ES options** (`EvolutionConfig::es`: `tieAwareRanks`, `obsNormalization`, `hiddenSize2`; all off by default)
- With all three off, training and network files are bit-identical to before they existed (plain files stay
  `"version": 1`). A network with a second hidden layer or input statistics is written as version 2.
- Input statistics (`obsMean` / `obsStd` / `obsCount`) are part of an `MlpNetwork`: cloned and saved with it, so a
  trained network behaves the same in replays, attempts and as a frozen slot. A generation runs on the statistics
  frozen at its start; the strategy merges what its robots saw in index order afterwards (thread- and batch-safe).
- Only the training population's robots collect: they get `INetwork::cloneForTraining()` (`rebuildFromGa`). Every
  other copy (champion, validation, replay, frozen slot) must come from `clone()`, which never collects.
- A seed network decides its own shape: `createPopulation` takes `hiddenSize`, `hiddenSize2` and whether inputs are
  normalised from the seed file, whatever the Train tab says.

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
  `kLegacyGroundTop = -0.1`. Height/fall fitness is terrain-relative (`BodySample::groundOffset`).
- Fitness terms per part: a term whose info has `perPart()` measures `FitnessTerm::part` (design part id; -1 = the
  chest; JSON `"part"` written only when set, so older files round-trip unchanged). `FitnessConfig::scoredParts()`
  lists the parts terms name (first-appearance order): index k is `FitnessSample::parts[k]` (filled by
  `Robot::updateScore`; a part the robot lacks gets the chest's sample) and `FitnessStats::parts[k]` (`BodyStats`;
  `bodyOf()` finds a term's). Per-body params (fall height, target speed, stuck window, goal scale) come from the
  first term of that type on that part, else the first anywhere. The robot's fall (`FitnessStats::fallen`, stop on
  fall, the Stuck remainder) is the body of `fallPart()` (first Fall Penalty / Survival Time term); idle death watches
  the Idle term's part. With every term on the chest, `parts` is empty and results are bit-identical.
- Direction: fitness has `move_right` / `move_left` (legacy `forward_distance` loads as `move_right`);
  course terms follow `FitnessStats::courseDir` (towards the finish). Mirror terrains with
  `TerrainDesign::mirrorX` / generator `dir=left`.

**Levels** (game direction: robots are trained on training courses, then *attempted* on levels they never saw)
- Level state is per robot, never per world: a population shares the world, so each `Robot` owns a `LevelProgress`
  and a copy of the `LevelData` (the runner is movable and swaps terrains: robots must not point into it). Zones and
  items are geometric tests against the robot's own bodies, not physics bodies.
- `Robot::buildFromDesignOffset` takes the terrain (`nullptr` = no finish line, no level). Progress is stepped at the
  end of `Robot::applyOutputs()`, so test drives and `ChampionReplay` track it too; it must stay batch-step safe.
- A won / lost level ends the robot's scoring (`isDead()`); fitness terms `objective_progress`, `items_collected`,
  `level_complete`, `level_failed` (preset "Objectives"). The goal compass points at `LevelProgress::target()` when
  there is one; without objectives or items it is the unchanged finish-line formula (old runs stay bit-identical).
- Terrain JSON: `lvZones` / `lvItems` / `lvObjectives` / `lvTimeLimit` / `lvSequential` / `lvControl` /
  `lvVariation` / `lvParTime` / `lvBudget` / `lvAssists` / `lvEnemies` / `lvProps`, written after
  every older key and only when set (plain terrains round-trip unchanged); generator `genItems` / `genGoal` /
  `genEnemies` / `genCrates`.
- Attempts (`SimulationRunner::startAttempt`) are test drives that are judged: frozen networks, one robot, ends on
  win / loss / the run duration (`AttemptResult`). Test keys act only when `LevelData::control` is piloted.
- Per-attempt variation (`LevelData::variation`, `TerrainDesign::varyLevel(seed)`): during an attempt the runner's
  `terrain()` is the varied copy (items and spawn only, never the ground, so no terrain version bump); the authored
  level comes back on `stop()`. `reset()` tries again on the next seed. Draw level elements from the watched robot's
  own `LevelProgress::level()` (as `drawLevelElements` does), not from the editor's terrain.
- Assists (`LevelData::assists`, usable unless control is autonomous) go through `SimulationRunner::useAssist` only:
  it counts uses, logs an `AssistEvent` and marks the attempt as helped. A waypoint overrides
  `LevelProgress::target()` (the compass) but never `progress()`; training never sets one, so fitness is unaffected.
  Recover rebuilds the robot (last checkpoint zone, else spawn) and copies its `LevelProgress` over.
- Stars (`AttemptResult`): 1 won + 1 unaided (no assist spent, no test key pressed: `noteAttemptPiloted`) + 1 mastery
  (every bonus objective and the par time, where the level has them). A level's own time limit rules an attempt;
  the run duration only ends levels without one.
- Zones and items are drawn at the robots' depth (`beginActors`), so terrain-edit picking maps the mouse through
  `Editor::designXf()` for them (unlike vertices and obstacles, which are raw world).

**Combat** (enemies, guns, hit points)
- Enemies are per robot and not physics bodies, like items: each robot's `LevelProgress` holds its own copy (hit
  points, cooldowns; drones move by `LevelEnemy::posAt(level time)`), so a population in one world never shares a
  kill and batched stepping gives the same result. Shots are ray tests: against enemy circles
  (`LevelProgress::enemyOnRay`) for guns, against the terrain (`PhysicsWorld::rayCast`) for cover both ways.
- The split: `LevelProgress` owns what the enemies are; `Robot` owns its parts' hit points and resolves every shot
  (`fireGun` from `driveThruster`, `enemiesFire` from `stepLevel`), because only it has the bodies and the world.
- Enemy fire never misses: it hits the nearest live part in range that terrain does not hide. A part at 0 hit points
  falls off (`PhysicsWorld::breakJoint` on its joints); the chest at 0 loses the level (`LoseReason::Destroyed`).
  `DesignPart::hp` 0 = automatic from the mass; written to the design JSON only when set.
- A gun is a thruster (`DesignThruster::Mode::Gun`): it shoots along the nozzle direction (the arrow), the recoil
  pushes the other way, a gimbal aims it. It fires on any terrain (cooldown, recoil, energy), at nothing without enemies.
- New input kinds (`EnemySin/Cos/Dist` = `BrainConfig::enemyCompass`, `GunAim` per gun, `RayHitEnemy` =
  `DesignRaySensor::senseEnemy`) are **appended to the end of `InputChannel::Kind`** and emitted after every older
  channel: `ControllerLayout::hash()` uses the kind numbers, so inserting one in the middle would orphan saved
  networks. Rays stop at enemies only for sensors with `senseEnemy`, so older designs see the same world.
- Fitness terms `damage_dealt`, `enemies_destroyed`, `damage_taken` (preset "Combat"); `objective_progress` follows a
  Destroy objective (enemies down + closeness to the nearest one + how worn it is). The air strike is an assist: it
  goes through `SimulationRunner::useAssist` and is never part of training.
- `LevelEnemy::robot` is reserved (an enemy driven by a robot design + network): read and written, not used yet.

**Props** (crates, moving platforms, doors: the only level elements that are physics bodies)
- One copy per robot, in that robot's **private collision group**: `Body::privateSlot` (the robot's slot in its world)
  gives the robot's parts, its sensors and its props (`Body::isProp`) one filter bit, so props collide with static
  geometry, their own robot and each other, and with nothing of any other robot. The group is used only when the
  terrain has props (`Robot::buildFromDesignOffset`), so every other run keeps its old filters and stays bit-identical.
  A world has `kMaxCollisionSlots` (60) slots: a robot beyond that gets no bodies (its crates never move) and touches
  static geometry only. Sessions put ~10 robots in a world, headless runs fewer.
- To the robot a prop is ground: contact sensors, `groundContact()` (so a sticky grip can weld to a crate), foot
  contacts and its rays (`_rayMask` = `PhysicsWorld::privateRayMask`: ray sensors report it as an obstacle, the scanner
  and gun rays stop at it, and it is cover from enemy fire).
- The split, as for combat: the `Robot` owns the bodies; each step `stepLevel` mirrors their poses into its
  `LevelProgress` (`setPropPose`), which owns what they mean (crate hit points / lost, switch → door, deliveries) and
  says where movers belong (`propGoal`); `moveProps` then sets the kinematic velocities. Everything is drawn from the
  `LevelProgress`, never from the bodies. A lost crate's body is disabled, not removed (robots hold `Body*`).
- Platforms follow the level clock (`LevelProp::posAt`), doors their switch zone (`LevelZone::Kind::Switch`: pressed
  while the chest or a live crate is inside; `latch` = stays open), both batch-step safe.
- Objectives: Deliver (that many live crates inside the zone at once; the compass points at the nearest crate, then,
  once the robot is at it, at the zone) and Protect (settled when every other required objective is done, or when the
  clock runs out if nothing else is open: `LevelProgress::clockRanOut`). A crate with hit points is a target for enemy
  fire; one that is shot to pieces or falls below `killY` is lost, and a required Deliver / Protect that can no longer
  be met loses the level (`LoseReason::CargoLost`).
- Recover copies the `LevelProgress` to the new robot and calls `Robot::restoreProps()`: crates stay where they were.

**Events** (`terrain/level_events.*`: spawners, triggers, actions)
- Two audiences. A training course gets **spawners** only: a `LevelSpawner` is an area with its own schedule (`atStart`,
  `every`, `alive`, `max`) and needs no wiring. A level (`lvAttemptOnly`, set by New Level) also gets **events**
  (`LevelEvent`: one trigger + ordered `LevelAction`s) and trigger zones. The split is in what the editor offers
  (`TerrainEditor::offersEvents()` → the Level Library's Events category, the zone-kind cycle); events found in a
  course file still run and can be selected and deleted.
- Spawning = revealing: nothing is created while a level runs. `expandEvents` (called on the robot's own `LevelData`
  copy in `Robot::buildFromDesignOffset`) turns every spawner into its `max` ordinary enemies / items at seeded
  places, all `hidden`; an authored enemy / item some Show action names starts hidden too (derived, never stored).
  `LevelProgress` only flips "here" flags, so arrays stay parallel and batched stepping stays exact. A hidden element
  does not exist for rays, targeting, enemy fire, pickups or drawing, but counts in totals ("destroy all" waits).
- Triggers are tested per robot in `LevelProgress::stepEvents` from level time and that robot's own state only.
- Randomness comes from `LevelData::eventSeed` (runtime only, never saved): spawn places and `chance` rolls. Training
  sets a new one per generation, shared by the population (`SimulationRunner::rebuildFromGa`); the champion is then
  picked on fixed validation draws (`usesValidation()`), as for procedural terrains. An attempt uses its attempt seed.
  A level without events or spawners takes none of these paths (runs stay bit-identical).
- Presentation actions (Dialog, Camera, MoveNpc, Show / Hide of a story actor; Wait is reserved) never change a run:
  `LevelProgress` records them as `cues()` and nothing else. `storyAt` (`terrain/level_story.*`, a pure function of
  the level, the cue list and the level time) turns the watched robot's cues into what to show: where each actor is,
  the camera move that is on, the dialog line and its speaker. Every view calls it; no view stores story state.
  `levelContentHash` ignores these actions, story actors, the marker position and the name.
- Story actors (`LevelNpc`, `LevelData::npcs`, JSON `lvNpcs` with `np*` keys) are shown only: no body, no rays, not in
  `LevelProgress`. Anything done to one is a cue (`LevelAction::gameplay()` is false for `Target::Npc`). They are
  drawn by `Renderer::drawLevelElements`; a speaker gets a small bubble there, the words go in the HUD box
  (`Editor::drawLevelHud`).
- Camera moves apply to attempts only, in two places: `PreviewWindow::drawRunView` (the shell's follow camera) and
  `Editor::applyStoryCamera` (the workshop canvas has no follow camera, so the real `_cam` glides there and back;
  pan / zoom takes it back). Enter skips (`Editor::skipStoryCamera` → `storySkip()`, passed to `storyAt`).
- `MoveEnemy` is gameplay: `LevelProgress` keeps an offset track per enemy (`enemyOffset`, a function of level time),
  added in `enemyPos()`, which everything already asks. Only authored enemies can be named.
- JSON after `lvProps`, only when set: `lvEvents` (`ev*` keys, actions `ac*`) and `lvSpawners` (`sp*`); unknown
  action types are kept as read; a Talk action's conversation is `acTarget` without `acKind`. Events name objectives by index: remove / reorder them through
  `LevelData::removeObjective` / `TerrainEditor::moveObjectiveUp`. Deleting an element calls `LevelData::forgetTarget`
  (a watching `ref` becomes -1 = nothing; 0 means "none left" for enemies / items).
- Editor: spawners and event markers are drawn only by `TerrainEditor::drawOverlay` (solid arrows = actions, dashed =
  what an event waits for, a violet ring = not there at the start). Generator: `spawners=N` / `genSpawners`.

**Level designer** (`TerrainEditor::editMode()`, `terrain_edit_tools.cpp`; Tab, the main menu, a briefing's "Edit level")
- It is a workspace of its own: while it is open nothing of the robot workshop is shown. `UIManager::designerOpen()`
  swaps the right panel's tabs for the mode strip and its page for `RightTab::Designer` (`Builder::designerPage()`,
  `properties_designer.cpp`), the menu bar for Level / Edit / View (`MenuBar::items(…, designer)`), the left panel for
  the mode's palette (`LibraryPanel::setLevelPalette`); the canvas draws a faint silhouette of the design at the
  spawn instead of the design and its handles (`Editor::renderWorld`), and the robot's tool keys are off.
- Modes (`TerrainEditor::Mode`: Ground, Gameplay, Scenery, Story, Settings; keys 1-5): each element belongs to one
  (`modeOf`: vertices, obstacles, markers = Ground; zones, items, enemies, props, spawners = Gameplay; scenery
  pictures = Scenery; events, story actors, trigger zones = Story). Only the mode's elements are picked, box-selected and outlined; the rest is dimmed
  (`Renderer::LevelFade`, the overlay's alphas). A double-click on another mode's element, placing from a palette,
  `selectTag` (the `sel:<tag>` list buttons) and an event's link knob (`dropLink` picks across modes) switch modes.
- The right panel shows the selected element's card (`elementCard()`), a count while several are selected, else the
  mode's page. Choices among named options are pick lists (`chooserRow`, `kChoosers`; the open one is
  `TerrainEditor::chooser()`, closed by any canvas click, Esc or a mode change); the older `*Cycle` actions remain
  for scripts. The workshop's Terrain tab keeps only generator, biome, course markers and a summary of the level.
- A click on the canvas places the armed palette element under the mouse; whatever stands on
  the ground is lifted out of it (`createElement`). Item ids are what `TerrainEditor::armPlace` takes.
- An attempt-only file can be opened from the designer (Level > Open, Ctrl+O): `TerrainEditor::load` hands it to
  `editLevel` while `editMode()` is on, and still refuses it in the workshop.
- The selection is a list of `TerrainEditor::Ref` (`selection()`); `selType()` / `selA()` / `selB()` describe it only
  while exactly one element is selected, which is when the right panel shows its card and the canvas its handles.
- Two coordinate spaces: vertices, obstacles and the markers are raw world; zones, items, enemies and props are in
  design coordinates (drawn through `Editor::designXf()`, whose offset grows away from the view centre). Go through
  `toOwn` / `toWorld` / `ownScale`; snapping happens in the element's own coordinates, so its fields show round numbers.
- A drag never accumulates: every mouse move re-applies itself to `_dragBase` (the terrain at the press). Sizes set by
  handles go through the Terrain tab's field setters (`setField`), so dragging and typing share their limits.
- Pasted / duplicated elements get new ids; a door copied with its switch zone follows the copy. Deleting a zone
  removes the objectives that named it and clears the `zoneId` of its doors (ids are reused: a stale one would bind
  the door to the next zone made).
- Check (`checkLevel`): shown by the designer's Gameplay and Settings pages (`Builder::levelCheck()`) and by `--check-level`. Proof
  (`LevelData::proof`, keys `lvProofHash` / `lvProofTime` / `lvProofHelp` after `lvAttemptOnly`): a won attempt of the
  workshop's own terrain stores `levelContentHash()` (`TestDrive::update` → `TerrainEditor::noteWin`; never for a
  level of the game shell). The hash covers everything but the name, briefing and proof, so any edit that changes how
  the level plays makes it "not verified" again; the level list and briefing show that for the player's own levels.
- `TerrainEditor::newLevel` / `editLevel` (briefing's "Edit level", own levels only) replace the workshop's terrain
  without resetting its undo history: Ctrl+Z brings the old one back. `editLevel` clears the terrain's file name so
  the level does not become the design's course link.

**Scenery** (`terrain/level_scenery.*`, `render/scenery_renderer.cpp`, `editor/terrain/scenery_edit.cpp`)
- A look only, like the biome: `Scenery` (`TerrainDesign::scenery`) is layers (`SceneLayer`: id, name, slot, parallax,
  shade, opacity) and pictures on them (`SceneDecor`: id, layer, art, position = the middle of its bottom edge, scale,
  angle, flip, name). Nothing collides with it, no `sim/` / `robot/` / `physics/` code may read it, `levelContentHash`
  ignores it (decorating keeps a level verified) and regenerating the ground keeps it (`generateKeepingLook`). JSON
  `scLayers` (`sl*`) / `scDecor` (`dc*`) after every level key, only when set.
- Slots, in draw order (several layers per slot, drawn in list order; pictures in list order within a layer): sky and
  biome layers → **Backdrop** (parallax below 1) → `drawTerrainBack` → **Behind** (the walkway's far edge) →
  **Actors** (the robots' depth, drawn before them) → robots → `drawTerrainFront` → **Front** → level elements →
  `drawTerrainForeground` → **Foreground** (parallax above 1). `Renderer::drawScenery(terrain, slot, SceneDraw)` is
  called at those points by `Editor::renderWorld` and `PreviewWindow::drawWorldView`; the workshop canvas leaves
  the Foreground out outside the designer (it would cover the robot being built). A backdrop is drawn behind a
  biome's back wall: a scene with a far distance needs a biome with a sky.
- A picture's position is in its layer's coordinates: `SceneTransform` (`Renderer::sceneTransformFor`: the view's
  eye, the slot's depth, the layer's parallax) maps it to the world, so every layer has its own. The designer goes
  through `Editor::sceneXf(layer)` and the `Ref` overloads of `toOwn` / `toWorld` / `ownScale`. Moving a picture to
  another layer or a layer to another slot keeps it where it is on the canvas (the coordinates are converted).
- Designer (Scenery mode): the palette is every file of `gfx/scenery` (ids `scene_<art>`), a click places it on the
  active layer (`activeLayer()`; the first picture makes the five standard layers), standing on the ground under the
  mouse. Corner handles scale about the bottom centre, the knob turns, `[` / `]` reorder within the layer. Hidden and
  locked layers are editor-only state (never saved). Scenery edits go through `sceneEdited()`, not `handEdited()`:
  they do not turn a generated course into a hand-edited one.
- Events: `LevelAction::Target::Decor` (Show / Hide, and `MoveNpc` with that kind) is presentation only, like story
  actors: recorded as cues, played by `storyAt(…, &scenery)` into `StoryState::decor` (`DecorPose`), which
  `sceneryPoses()` hands to `drawScenery`. A picture some Show names is not there at the start (derived, as for
  enemies); the designer draws it faintly (`SceneDraw::ghostAlpha`).

**Story** (`terrain/level_talk.*`, `terrain/story_script.*`, `game/story_save.*`, `editor/terrain/story_edit.cpp`)
- Conversations (`LevelData::talks`, JSON `lvTalks` with `tl*` / lines `tn*` / replies `tc*`, written after `lvNpcs`)
  are shown only: `levelContentHash` ignores them, as it ignores an event's condition and every Interact event.
  A line (`TalkNode`): speaker (a story actor's id, `kTalkNarrator`, `kTalkPlayer`), text, `cond`, `effects`, `next`
  (`kTalkNext` = the line below, `kTalkEnd`, or a line's id) and up to four replies (`TalkChoice`: text, `next`,
  `cond`). A line whose condition fails is skipped and the line below gets its turn (special case above, usual
  case below); a line without text only applies its effects.
- `TalkRunner` is the one place that plays a conversation (the dialog editor's preview, `--play-talk`, the game):
  it takes "does this condition hold" and "apply this effect" as callbacks and knows nothing about saves.
- Story script is strings: conditions and effects as comma-separated terms (`story_script.h` lists the language).
  Whatever stores one checks it first (`checkStoryConds` / `checkStoryEffects`: the designer refuses script that
  does not parse with a toast), so stored script always parses; `checkLevel` still remarks on files edited by hand.
- A robot's run never depends on a story: `LevelProgress` never evaluates a condition (an event's `cond` is ignored
  there), Interact events never fire, a Talk action is a cue that `storyAt` plays by itself (the conversation's first
  path, `talkFirstPath`, each line up for `talkLineSeconds`), an Effect action is a cue nothing acts on.
- `StorySave` (`game/`, editor-free) is the player's story: it implements `StoryFacts` (what conditions ask) and
  `apply()` (effects; a shop / level / goto / workshop effect changes nothing and comes back as a `StoryRequest`).
  Without a file it is a scratch story (previews, playtests, `--play-talk`): same behaviour, never written. Lists
  are stored as one comma-separated string each (names never hold a comma).
- Designer: a story actor's "When used" (`LevelNpc::talk`, `npTalk`) starts a conversation; an event's Talk action
  does too; `event_use` places an Interact event (`evRefKind` + `evRef`: the actor / zone / scenery object used).
  The dialog editor (`TalkEditor`, `ui_talk_editor.*`) is a modal window open while `TerrainEditor::talkOpen()`;
  every edit goes through `story_edit.cpp`, so undo and saving need nothing of their own. Deleting a line makes
  whatever led to it end the conversation; deleting a conversation clears the actors and Talk actions that named it.

**Locations** (`game/avatar.*`, `game/explore.*`, `editor/shell/game_shell_explore.cpp`)
- A location is a terrain file with `lvLocation` (always `lvAttemptOnly` too): its level data is its content. It has
  no required objective, so `scanLevels` never lists it as a level. Zone kinds `Exit` and `Interact` (appended;
  `LevelZone::name` / `target`, JSON `zName` / `zTarget` only when set) belong to the designer's Story mode, are never
  shown to a run and do nothing in a robot level.
- No physics: `Avatar` asks the `TerrainDesign` for the ground (`groundBelow`, `solidAt`, `walkRangeX`: surfaces and
  obstacle tops; the ends of the surfaces are walls) at a fixed 1/60 s step, so a walk is exactly repeatable. Props
  (crates, platforms, doors) have no bodies in a location.
- `ExploreSession` runs the place with the level's own machinery: a `LevelProgress` on a copy of the level without
  objectives, time limit and hazard zones, stepped with the character where a robot's chest would be (trigger zones,
  timers, pickups, Show / Hide, cues). What a location adds is judged in the session only: story conditions
  (`LevelProgress::setEventAllowed`), using things (`LevelProgress::interact`, then an actor's own conversation or a
  door), Talk cues as answered conversations (`TalkRunner`), Effect cues applied to the `StorySave`. With neither
  call used, `LevelProgress` behaves as before (robot runs are untouched). The world waits while a conversation is on.
- Whoever owns the session acts on `request()` (a door or an effect: another location, a level's briefing, the
  workshop, a shop) once the conversation is over, and saves the story when `takeStoryChanged()`. Never copy a
  session while a conversation is on (its callbacks point at it).
- The shell (`Screen::Explore`) is the only owner in the game: real time to fixed steps, keys, the follow camera,
  the player's sheet, the HUD. `Renderer::storyView` tells `drawLevelElements` what only the owner knows (the
  animation clock, who speaks, where the player is so actors turn to them). `WorldExtras` lets
  `PreviewWindow::drawWorldView` show a level's state without a robot and draw the player.
- A briefing or the workshop reached from the world leads back there (`GameShell::backToWorld`, `MenuBar::backTo`).
  The designer's Playtest [F5] of a location is `GameShell::playtestLocation`: a scratch story, nothing written, and
  requests are only told (a toast).

**Shops, credits, quests** (`terrain/level_shop.*`, `game/shop.*`, `game/world_check.cpp`)
- The story owns things by name (`StorySave`: parts by catalog id, robots by pack name, skills as `PACK:SKILL`);
  buying (`buyOffer`) only changes the story. Files follow from it: `installOwned` unpacks every owned robot that
  has no copy in the profile's `robots/` (a copy that exists is the player's and is never replaced) and adds every
  owned skill that is on no robot yet to a design whose controller has the same driver layout hash as in the pack
  (the skill entry, its network into `<name>_networks/`, its test key); a skill that fits no robot stays owned and
  is tried again at the next purchase. Robots handed out by an effect (`robot:PACK`) are installed the same way.
- Part locks (`GameShell::partLockReason`): free when the story owns the part; else locked by an unwon reward level
  (as before), else by any shop of any location file that sells it (`"$<shop> (<place>)"`). A part no level
  rewards and no shop sells is free. `--unlock-all` lifts everything.
- Credits come from `campaign.json` (a level's `credits` / `starCredits`, paid in `GameShell::update` when the
  attempt is recorded), quest rewards and effects. Quests complete themselves (`StorySave::updateQuests`, called by
  the explore session whenever the story changed, and when coming back from a level).
- `--check-campaign` also checks the world (`checkWorld`): `place | …`, `shop | …`, `quest | …` lines; a door or
  effect that leads to something that is not there, a location that cannot be reached from `start` are problems.
- `--profile` is applied before any mode runs (`main.cpp`): every mode that touches the profile must stay behind it.

**Game shell** (`GameShell`, `game/`)
- A level is attempted with the workshop's current design on the level's own terrain: `TestDrive::start(true, &level)`.
  The workshop's terrain (the training course) is never replaced by a level, and the shell never offers a level as a
  course. `lvAttemptOnly` files are refused by `TerrainEditor::load` (the workshop's dialog and design links); the
  command line (`--terrain`) still opens them, for authoring.
- The shell has no simulation of its own: `Editor::render()` steps the runner, then hands the frame to the shell.
  Its views go through `PreviewWindow::drawWorldView` / `drawRunView` (the `WorldView` they return maps a click back
  to the world), the HUD through `Editor::drawLevelHud(area, hint)`.
- A finished attempt is recorded once (`GameShell::update` → `Progress::record`, kept best: stars, then time) and
  saved at once (temp + rename). Level ids are `campaign/<file stem>` / `user/<file stem>`: renaming a level file
  orphans its record.
- New top-level level keys `lvBrief` / `lvAttemptOnly` / `lvProof*` follow `lvParTime` (written only when set).
- Shell buttons are immediate-mode (`GameShell::button`: id, label, rect, tooltip; clicks in `GameShell::click`).

**Campaign** (`game/campaign.*`, `GameShell`)
- `campaign.json` keys differ per nesting level (`chapter` / `chapterAbout`, `file` / `lesson` / …, `course` / `gen` /
  …) because `mini_json` lookups are first-match. `scanLevels` drops listed levels that have no playable file, so a
  missing file never locks what follows it; `LevelEntry::campaignIndex` indexes `Campaign::levels` after that.
- Unlock rule (`Campaign::unlocked`): the first level is open; a later one once the level before it is won and the
  player has its `needStars` stars on campaign levels. The player's own levels and unlisted files are always open.
  `GameShell::levelOpen` is the one test (list rows, the briefing's Attempt, `play()`, "Next level").
- Story mode (`GameShell::storyMode()`: the campaign names a `start` location that exists) replaces that rule: the
  main menu offers Start / Continue Story (`enterLocation` at the story's saved location and door) and Free Play (the
  level list). A campaign level is then open when it was won, or when the world sent the player to it
  (`_worldLevel`, set by a `level:ID` request and by `--screenshot-screen brief|play`); `needStars` is not asked.
  A briefing, attempt or workshop reached from the world leads back there ("Back to <place>", `backToWorld`), where
  the win completes its quest. Without `start` nothing changes.
- Part rewards lock catalog entries in the Parts Library only (`LibraryPanel::lockReason` → `GameShell::partLockReason`):
  a part that is some level's reward cannot be armed from the library until that level is won. Designs are never
  checked (a loaded or pasted design may hold locked parts), and `CanvasTools::placeCatalog` (`--screenshot-place`)
  is not affected. Parts no level rewards are free from the start.
- Suggested courses never touch a level: `GameShell::setUpCourse` generates the course into the workshop
  (`TerrainEditor::setCourse`), sets the fitness being edited to the preset and opens the Train tab.
- Starter robots are copied, never opened in place: `GameShell::useStarter` unpacks the pack into the profile's
  `robots/` once (an existing copy is the player's and is opened as it is) and loads it through
  `Editor::requestOpenDesign` (the workshop's unsaved-changes prompt).
- The design loaded or saved last is kept in the profile (`last_robot.txt`) and reopened by a plain launch (no
  `--design` / `--terrain*` / `--load-network`), with its links. Scripted workshop screenshots (`--screenshot*`
  without `--screenshot-screen`) neither read nor write it (`Editor::setRememberRobot`).
- Robot packs (`robot/robot_pack.*`): file texts are stored as JSON strings, the design's links inside a pack are
  `packfiles/<name>`, and unpacking rewrites them to `<name>_networks/<file>` next to the design (where slot networks
  live by default). `Editor::loadDesign` of a pack imports it into the profile's `robots/` under a free name first;
  export (`Editor::exportRobot`) packs the saved file, so it asks for a save while the design is dirty or untitled.
- A level is shared as its own file: Terrain > Import Level copies one into the profile's `levels/` unchanged (its
  proof stays valid) under a free name.

**Rendering** (OpenGL immediate mode)
- Tilesets: `gfx/<name>_tileset.png`, chosen by a terrain's
  `"tileset"` key (missing = `TerrainDesign::kDefaultTileset`, so 2.5D is the default; `"none"` = flat); world-projected UVs + edge strips. Missing file → flat colours.
  `tilesetNames()` is every such file in `gfx/` (flat first, then the default); `tilesetLabel()` names one for the UI.
- Biomes (`render/tileset.*`, `Tileset::biome`): the atlas's top-left 256x256 holds the standard regions (rim, wall,
  crate, deep, plate, panel, background, top, side, pillar, foreground, farwall; 64 px/m); a larger atlas carries
  the biome's own pictures. The optional `gfx/<name>_biome.json` says what is drawn around the ground: `label`,
  `skyTop` / `skyHorizon` / `skyHorizonAt` and `sun` [x, y, radius in view fractions] + `sunColor`, `layers`
  (`kind` tile / strip / props, a `region` name or a `rect` [x, y, w, h] in atlas pixels, `speed`, `speedY`, `scale`, `y`,
  `tint`, `fill` = colour below a strip, `column` = a prop repeated from the bottom of the view to the top, `gap` / `jitter` / `skip` / `seed` for props, `when` always / depth / flat,
  `front`), `decor` (pictures standing on the ground: `rect`, `edge` back / front, `scale`, `gap`, `jitter`, `skip`,
  `seed`, `sink`), and the corridor switches `backWall`, `backWallHeight`, `backWallTint`, `ceiling`, `rimDepth`,
  `panelBand`, `plateMaxHeight`, `topTint`, `sideTint`. Without a descriptor a tileset gets `defaultBiome()`: the
  underground corridor exactly as it was drawn before descriptors existed (keep it bit-identical).
- A layer's coordinate is world − view centre × (1 − `speed`): 0 = fixed to the screen (sky), 1 = moves with the
  ground, above 1 = in front of it. Props and decor are placed by a hash of their index and `seed`, so they never
  move between frames or runs. Decor is render-only and automatic (no file lists it, nothing collides with it).
- The biome is a look: `levelContentHash` ignores the tileset, so switching it keeps a level verified, and no
  simulation code may read it.
- 2.5D depth is render-only: the physics line is the walkway's front edge; `Renderer::setDepthView()`
  sets the vanishing point per view. Draw order: `queueContactShadow` → `drawTerrainBack` → robots
  inside `beginActors()`/`endActors()` → `drawTerrainFront` + ground markers → `drawTerrainForeground`.
- Screen-space overlays tied to a robot map through `actorTransform()` (editor: `Editor::mainActorXf()`, UI pixels via `canvasToUi()`). The
  edited design is drawn via `Editor::designXf()`: `screenToWorld()` / `worldPerPixel()` are in design
  coordinates; terrain editing must use `screenToCanvas()` (raw world).
