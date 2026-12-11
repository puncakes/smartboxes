# From editor to game: roadmap + Milestone 1 (Level core)

## Context

NeuralMech-CPP is a robot designer/trainer with a terrain editor bolted on. The goal is a game:
design and train robots to complete levels (campaign + user-made), with varied completion
criteria, a level designer, several biomes (desert first) and art-backed robot parts.

What exists today (explored): solid design → fitness → train → replay → test-drive flow; terrains
are static polylines + static boxes + spawn x + a finish *line* + kill height; one tileset with
hard-coded underground parallax. What does not exist: any objective/win/lose state, regions,
items, enemies, health, weapons, dynamic level objects, sprites, part catalog, screens/menus,
profile/progression. Physics sensors cannot see robots, and many robots share one world while
ignoring each other.

Decisions taken with the user:
- **Levels are the exam, not the classroom.** Players train robots *outside* campaign/user levels
  (on their own training courses), then attempt a level to see whether the training generalised.
  Robots are never trained on the level being attempted.
- **Control is per level**: autonomous, piloted (player triggers trained skills), or **assisted**
  (player helps without direct control: waypoints, air strikes, other limited-use lifelines).
- **Enemies**: scripted first; format leaves room for an enemy that references a robot design + network.
- **Parts**: art-backed catalog parts are the main way to build; free-form shapes stay for sandbox /
  levels that allow them. Levels can restrict parts and set a budget.
- **First implementation pass: Level core** (this plan's Milestone 1).

## Key design ideas (apply to the whole roadmap)

0. **Train elsewhere, prove it on the level.** Two kinds of content share one file format and one
   set of building blocks (zones, items, later enemies): **training courses** (player-built or
   procedurally generated, usable as a slot's course) and **levels** (campaign/user, attempt-only:
   the game shell shows a briefing — preview, objectives, restrictions — but never offers a level as
   a training course). Consequences: generalisation is the core challenge, so (a) the *generator*
   must be able to scatter level elements so courses vary every generation (existing
   "new seed each gen" + validation set), (b) robots need to *sense* objectives (compass target now,
   ray hit kinds for items/hazards/enemies later), and (c) piloted/assisted modes matter: the player
   composes general trained skills on a level the robot has never seen.
1. **A level is a terrain file with level data.** Add a `LevelData level` member to `TerrainDesign`
   instead of a wrapper type: everything that already carries a terrain (runner, `SlotSetup::terrain`,
   `evaluateOn`, `ChampionReplay`, sessions, `--terrain`) then carries level elements for free, so
   training courses with zones/items work through the existing per-slot course mechanism.
2. **Level state is per robot, not per world.** Population training keeps many robots per world, so
   each robot owns a `LevelProgress` (items collected, objectives done, outcome). Zones and items are
   geometric tests against the robot's bodies — no physics bodies, no wrapper changes, deterministic,
   batch-step safe. Later dynamic entities (crates, enemies, projectiles) are spawned **per robot
   with the robot's `ownerId`**, so each robot gets a private copy inside the shared world.
3. **Objectives double as fitness.** Every objective type yields a dense "progress" signal and the
   compass input points at the current objective target, so one "Objectives" fitness preset works
   on any training course that has objectives. Training time and generalisation are the main UX
   risks; this plus randomised courses is the mitigation.
4. **Deterministic attempts.** An autonomous attempt is reproducible, which later enables ghost
   replays and "author must beat their own level" validation for user levels.
5. **Art**: the files in `concepts/` are third-party works (stock, signed artist pieces) — reference
   only, never shipped. Game art is produced as original atlases behind data-driven formats, with
   procedural pixel-art placeholders (like `tools/gen_underground_tileset.py`) that can be replaced.

## Roadmap

### Status (2026-12-11) — read this first in a new session

- **Done: milestones 1–8** (the whole roadmap table). M1–M7 were committed on branch `game-roadmap` on 2026-12-11
  at the user's request, with this file as `PLAN.md`; **M8 is in the working tree, uncommitted** (project rule: the
  user commits). `AGENTS.md` describes everything that exists (layout, how-tos, invariants incl. Levels / Combat /
  Props / Level designer / Game shell / Campaign / Part catalog & art / Biomes under Rendering).
- **M8 as built:** `levels/campaign.json` (5 chapters, 9 levels in play order; per level a lesson, suggested training
  courses = generator spec + fitness preset, optional starter robot, part rewards, stars needed), read by
  `game/campaign.*`. Unlock rule: previous level won + `needStars`. Part rewards lock catalog entries in the Parts
  Library until their level is won (11 of the 20 parts are rewards). Level list by chapter with locks; briefing
  shows the lesson, a "Train for it" button per course (sets the workshop's course + fitness, opens the Train tab),
  a "Starter robot" button and the reward; main menu "Start / Continue: <level>"; unlock notice after a first win.
  Tutorial arc: First Steps (walk) → Mind the Gap (new, gaps) → Scrap Run (collect) → Remote Control (new, piloted,
  two skills on keys) → Second Wind (assisted) → Proving Ground (new, autonomous exam on a short clock) → Target
  Practice → Gauntlet → Special Delivery. Level files were renumbered to that order (old progress records of the
  renamed files are orphaned). Starter robots in `robots/` as robot packs: `starter_walker` (wins level 1 in 4.7 s)
  and `starter_pilot` (walk_left / walk_right on A / D, wins level 4 piloted). Sharing: a robot pack is the design +
  every linked file in one `.robot.json` (File > Export Robot / Import Robot, Load also takes one; `--pack-robot`,
  `--unpack-robot`); a level is its own file (Terrain > Import Level copies one into My Levels). New checks:
  `--check-campaign`, `--attempt-pilot`, `--unlock-all`, `--fitness <preset name>`,
  `--screenshot-screen brief:L:starter|course:K`.
- **M8 verification (2026-12-11, macOS):** every level was won headless by a robot trained only on that level's
  suggested course(s) (default walker; + goal compass from level 3; + a gun and the enemy compass for 7 / 8), see the
  table in the session summary; the flat-ground starter loses levels 2 and 6. `regress.sh` (headless runs, attempts,
  check-design / catalog / biomes, terrain round-trips against the pre-M8 binary): all "same". Level 8 was won
  unaided with 2 stars; level 9 only with its recover assist (the hauler trained for 300 generations was weak).
  The profile also remembers the last robot (`last_robot.txt`): a plain launch reopens it.
- **Left open from M8:** locked parts are only locked in the library (a loaded
  design may contain them, and no level lists "allowed parts"); starter robots are the plain box walker, not
  catalog-built, and their gait is a shuffle; no campaign level sets a budget; a "build" step is only the level 1
  lesson text (no interactive tutorial); chapter training courses are per level, not per chapter; the import /
  export dialogs and the unsaved-changes path of "Starter robot" were exercised through code paths and scripted
  clicks, not by hand; `README.md` does not describe the campaign, robot packs or the catalog.
- **M7 as built:** `gfx/<name>_biome.json` next to each atlas (sky gradient + sun, parallax layers tile / strip /
  props, automatic ground decor, back wall on / off and the corridor's band sizes and tints); a tileset without one
  gets the underground corridor defaults (screenshots identical to before). `tilesetNames()` scans `gfx/`. Four
  biomes from `tools/gen_biome_tilesets.cpp` (C++, writes atlas + descriptor together): desert, arctic, lava
  ("Volcano"), scrapyard. Terrain tab section "Biome" (one button per tileset), menu "Next Biome", `--biome NAME`,
  `--check-biomes`, `examples/terrain_desert.json`. The proof hash no longer covers the tileset. Campaign levels
  02 / 03 / 04 / 05 now use scrapyard / desert / arctic / lava (01 and 06 stay underground).
- **Left open from M7:** real art; hand-placed decor in the level designer (decor is automatic, from the
  descriptor); a biome choice in the terrain generator's own settings; weather / particles; the underground atlas
  still comes from the old Python script (no Python on this machine, so it cannot be regenerated here); of the
  game screens only one briefing (level 4, arctic) was looked at in a new biome.
- **M6 as built:** `parts/*.json` (20 entries: design fragments with an `@host` placeholder part), `gfx/parts/*.png`
  (22 sprites from `tools/gen_part_sprites.cpp`, a C++ tool because the machine has no Python; redrawn on
  2026-12-11 after `concepts/robots/`: cream armour over gunmetal, olive / tan plates, red markings, glowing lamps,
  and pictures that overhang their part via `gfx/parts/boxes.txt`),
  `DesignPart::art` / `sockets`, `Renderer::drawSprite` + `findSprite`, library thumbnails, cost computed from the
  design (`designCost`, not stored per catalog entry), per-level `lvBudget` (refuses costlier robots).
- **Left open from M6:** real art; "allowed parts" level restriction (only the budget exists); mirrored placement
  (parts face right, no flip of fragment or sprite); treads (the bogie has wheels); melee (the blade arm is a plain
  limb) and missiles (the pod is a slow, strong gun); player-made catalog entries from the profile folder; no
  campaign level sets a budget yet; joint / sensor gizmos cover the art at default render settings; `README.md`
  does not mention the catalog; the briefing's budget line and real mouse placement were not exercised by hand.
- **Left open from M4:** projectiles (shots are instant rays), enemies driven by a robot design (`LevelEnemy::robot`
  is only reserved), ray sensors telling items and hazards apart, platforms / doors in the generator (only crates).
- **Left open from M5:** hand-placed decor (M7 added automatic decor only). The level designer's real mouse /
  keyboard routing was never exercised by hand, only through
  `--screenshot-edit` scripts.
- **Test setup:** scratch folders are per machine and per session (the Windows one from M1–M7 and the macOS one
  from M8 are both temp folders: expect them gone). Rebuild it before changing anything: `base/` = the pre-change
  binary + `examples/ gfx/ levels/ parts/ robots/`; `work/` = the same with the current binary; test robots are
  trained in minutes: a compass walker (`examples/example_robot.json` + `"brainGoalCompass": 1`) on
  `mixed,difficulty=0.3,length=16,items=3,goal=1 --terrain-random --fitness Objectives` (300 generations, population
  120), a gunner (the same + `"brainEnemyCompass": 1` and a gun thruster) on `flat,length=20,enemies=3` with
  `--fitness Combat`; `--unpack-robot robots/starter_pilot.robot.json --profile DIR` gives a robot with skills and
  test keys. A `regress.sh` then diffs `Generation` / `Attempt` lines and the `--check-*` outputs of both binaries.
- On macOS zsh, write `"${T}:skill"` in loops: `$T:w…` is a history modifier. Running the Windows exe from Git Bash
  needs the MinGW `bin` on `PATH` in the same command (see the build-environment memory), otherwise it exits silently.

| # | Milestone | Content |
|---|-----------|---------|
| 1 | **Level core** | Level data in terrain files, zones + collectibles, objectives, per-robot progress, objective fitness terms + compass target, generator scatters items / goal zone for varied training courses, judged attempt (win/lose) on an unseen level, minimal authoring + HUD. Detailed below. |
| 2 | Control modes & assists | Optional per-attempt variation of a level (seeded jitter of items/spawn) so a hand-copied replica of a level is not a sure pass. Attempt honours `control`; assisted mode: click-to-place waypoint (overrides the compass target; a "Go To"-trained robot follows it), limited-use lifelines defined per level (`lvAssists`); air strike arrives with M4. Star rating (autonomous > assisted > piloted, time, bonus objectives). |
| 3 | Game shell | `App` owns window/`Renderer`/GLFW callbacks; `Editor::run()` split into `frame()`; `Screen`s: main menu, level select (campaign + user levels), level briefing (preview, objectives, restrictions; attempt-only), workshop (= current editor + training courses; cannot open levels as courses), attempt/result. Profile dir (`%APPDATA%` / `~/Library/Application Support`): progress, robots, levels, settings (moves `render_settings.json`). Level restrictions (allowed parts, budget). Larger bitmap font. |
| 4 | Dynamic entities & combat | Per-robot private bodies (`ownerId`), kinematic movers, sensor events with visitor; crates, doors/switches, moving platforms; part hit points (chest destroyed = lose); weapon parts (`Fire` output; hitscan first, projectiles later); scripted enemies (target, turret, patrol drone) with optional `robot` reference for later; ray hit kinds enemy/item/hazard, nearest-enemy compass; objectives destroy-all / destroy-N / deliver / protect; damage fitness terms; air-strike assist. |
| 5 | Level designer | New-surface tool, obstacle rotate/resize handles, zone handles, snapping, multi-select, copy/paste, entity palette in the left panel, objective editor, decor layer, biome picker, playtest button, publish check (author's recorded winning run). |
| 6 | Part catalog & sprites | `Renderer::drawSprite` + texture cache (modelled on `findTileset`); catalog entries as data (fragment JSON via `pasteFragment` + sprite refs + category + cost + hp + attach sockets) replacing hard-coded `insertPreset`; `DesignPart::art`; thumbnails in the library panel; budget readout. First set inspired by the concepts: visor head / sensor dome, antenna, torso cores (light/heavy), shoulder missile pod, arm cannon, gatling, claw hand (grip), blade arm, biped leg, reverse-knee leg, clawed foot, tread/wheel bogie, jump jet, rotor (drone), tail stabiliser. |
| 7 | Biomes | Per-biome descriptor JSON next to the atlas (sky gradient/sun, parallax layer list with speed/scale/tint, back wall on/off, band depths, decor props); `tilesetNames()` discovered from `gfx/`. Desert: sky + sun, far mesas/arches, mid dunes, ruined pillars, sandstone rim/wall, foreground scrub (`tools/gen_desert_tileset.py`). Then arctic / scrapyard / lava reuse the descriptor. |
| 8 | Campaign | `campaign/campaign.json` (order, unlocks, part rewards), tutorial arc (build → walk → gaps → collect → piloted multi-skill → assisted → autonomous → combat), each chapter shipping suggested training-course generators for the skills it tests, starter pre-trained skills so nobody waits on level 1, level/robot sharing as single files. |

Order after M1 is a recommendation; M6/M7 are independent of M2–M5 and can be pulled forward for visual progress.

## Milestone 1 — Level core (implementation plan)

### Data (`src/terrain/level_data.{h,cpp}`, new)
- `LevelZone { id, name, pos, w, h, kind: Goal | Hazard | Checkpoint }` (axis-aligned box).
- `LevelItem { id, pos, radius, kind: Collectible }`.
- `Objective { type: ReachZone | CollectItems | Survive | StayInZone, zoneId, count (0 = all), seconds, optional }`.
- `LevelData { zones, items, objectives, timeLimit (0 = run duration), sequential, control: Autonomous|Piloted|Assisted, assists (reserved for M2) }`, `empty()`, `mirrorX()`, JSON.
- `TerrainDesign` gets `LevelData level`; `toJson`/`fromJson`/`mirrorX` in `src/terrain/terrain.cpp` extended.
  `mini_json` is first-match, so all new top-level keys are prefixed and written **after** existing
  ones: `lvZones`, `lvItems`, `lvObjectives`, `lvTimeLimit`, `lvSequential`, `lvControl`, `lvAssists`.
  Written only when the level is non-empty, so existing terrain files round-trip unchanged.
  The legacy `finishX` stays as is (levels without objectives behave exactly as today).

### Varied training courses (`src/terrain/terrain_generator.cpp`, `terrain.h`)
- `GeneratorParams` += `items` (count, default 0) and `goalZone` (default false); JSON `genItems` / `genGoal`,
  spec keys `items=N`, `goal=1` (`parseGeneratorSpec` / `formatGeneratorSpec`).
- `generateTerrain` scatters that many collectibles at seeded positions/heights along the course, puts a goal
  zone at the end, and fills matching objectives. With both at their defaults the output is identical to today.
- Works with the existing "new seed each gen", curriculum and validation set, so a robot can be trained to
  collect / reach on ever-changing courses and then be tested on a level it has never seen.

### Per-robot progress (`src/terrain/level_progress.{h,cpp}`, new)
- `LevelProgress`: collected flags, per-objective done/dwell time, `Outcome { Running, Won, Lost }`,
  lose reason (fell / hazard / timeout), time, `target()` (point of the current objective: next
  zone centre or nearest remaining item), `progress01()` (completed required objectives + shaped
  closeness to `target()`, monotone max).
- `step(level, bodies, dt)`: item pickup = circle vs. any robot body's bounding circle; zones = chest inside box.
- `Robot` (`src/robot/robot.{h,cpp}`): owns a `LevelProgress`, reset on spawn; stepped once per step in
  `Robot::applyOutputs()` (so test drives and `ChampionReplay`, which never call `updateScore`, track it too)
  from a `const LevelData*` handed over where `finishX` is passed today (`robot.cpp:88/234`) — check its
  lifetime against the runner's deferred terrain swap and `terrainForGeneration`.
- Compass (`Robot::compassInput`, `robot.cpp:419`): when the level has objectives, target = `LevelProgress::target()`
  (2D) instead of the finish line. No layout change; terrains without objectives are untouched, so no
  `kInputLayoutVersion` bump.

### Fitness (`src/evolution/fitness_config.{h,cpp}`)
- `FitnessSample` += level progress, items collected/total, won, lost; `FitnessStats` += the accumulated values + `winTime`.
- Appended terms (ids stable, enum appended): `objective_progress`, `items_collected`, `level_complete`
  (bonus + time bonus, like `FinishBonus`), `level_failed`.
- `isDead()` also true once the level outcome is Won/Lost, reusing the existing early-stop path
  (`_scoringStopped`, `allScoringStopped`, `padToSteps`).
- New preset "Objectives" in `FitnessConfig::preset`.

### Judged attempt (`src/sim/simulation_runner.{h,cpp}`)
- `startAttempt(design, cfg)`: built like `startTest` (every network frozen via `BrainTemplate::buildTest`),
  scored episode, never loops. Ends when the robot's outcome leaves Running or the time limit passes.
  `AttemptResult { outcome, reason, time, objectivesDone/Total, items }` via `attemptResult()`.
  Manual overrides are accepted only when `level.control == Piloted` (M2 adds Assisted).
- Headless: `--attempt` (`src/app/cli_options.*`, new `src/app/run_attempt.cpp`, `modes.h`, `main.cpp`, CMake `SOURCES`):
  prints `Attempt: WON|LOST(reason) time=… objectives=k/n items=a/b`, exit code 0/1.

### Minimal authoring + feedback (editor)
- `TerrainEditor` (`src/editor/terrain/terrain_editor.*`): `Sel::Zone`, `Sel::Item`; `addZone()`, `addItem()`, drag, delete
  (undo is free: whole-terrain JSON snapshots).
- Terrain tab (`properties_terrain_tab.cpp`) "Level" section: selected zone/item fields, zone-kind cycle,
  time limit, objective rows (type cycle, target, count/seconds, optional, remove), Add Objective.
  Field rows in `commands/property_fields.cpp`, buttons in `commands/actions.cpp`, tooltips for all.
- Menu (`ui_menu_bar.cpp`): Terrain → Add Goal Zone / Add Item; Simulate → Attempt Level.
- Rendering: zones and items in `drawTerrainMarkers` (`render/terrain_renderer.cpp`), items dimmed once the
  viewed robot collected them; objectives HUD + result banner as a UI-pass overlay (pattern: `drawSessionBanner`).
- `AGENTS.md`: layout rows, a "Level objective type" how-to, invariants (per-robot level state, `lv*` keys).

### Verification
1. Quiet build: `cmake --build --preset windows-debug 2>&1 | grep -E "error|warning:" | head -40`.
2. No regression: from a throwaway copy, `--headless --generations 5 --population 30 | grep Generation`
   before/after on a shipped terrain → `diff` empty; `--save-terrain` of `examples/terrain_*.json` unchanged.
3. Train headless on generated courses (`--terrain-gen "hills,items=3,goal=1"`, new seed each generation) with the
   Objectives preset: fitness rises; identical `Generation` lines for `--threads 1` vs default (determinism, batch
   stepping); the same spec without `items`/`goal` gives the same terrain as before.
4. `--attempt` with the saved network on a hand-made scratch level it never trained on (3 items + goal zone) prints
   the outcome; a level with a hazard zone on the path prints LOST(hazard); time limit 1 s prints LOST(timeout).
5. One screenshot: scratch level with `--screenshot-tab terrain` showing zones, items and the Level section.

## Open questions (not blocking M1)
- Art direction: pixel art (recommended; matches the 64 px/m atlas and procedural placeholders) vs painterly.
- Audio needs a new dependency (the repo rule is GLFW/Box2D/OpenGL only) — allow one small library later?
- Level/robot sharing: files only (assumed) or an online browser eventually?
- Nothing stops a player from rebuilding a level by hand as a training course. Accept that as "studying for
  the test", or counter it with per-attempt variation (planned as a per-level option in M2)?
- How much of a level does the briefing reveal before an attempt: everything (assumed), or only objectives + biome?
