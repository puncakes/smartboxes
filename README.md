# NeuralMech CPP — NEAT Robot Evolution in C++ & OpenGL

A C++/OpenGL port of the Unity NEAT project: neuroevolution of augmenting topologies
evolving neural networks that control 2D physics-based robots.

## Design philosophy — minimal external dependencies

| Concern | Implementation | External lib |
|---------|----------------|--------------|
| Window / input | GLFW | glfw (1) |
| Rendering | OpenGL immediate mode (glBegin/glEnd) | none (system OpenGL) |
| Math | Custom Vec2/Mat3/Mat4/Rng | none |
| Physics | Thin wrapper over Box2D 3.x (bodies, hinge motors, thrusters, terrain chains, ray casts) | box2d |
| Neural networks | Custom NEAT genome + feed-forward net | none |
| Genetic algorithm | Custom NEAT speciation (k-means), crossover, mutation | none |

External dependencies are **GLFW** (window/input) and **Box2D** (physics). Everything else —
rendering, terrain, neural networks, evolution, JSON, UI — is self-written.

## Build

Requires CMake and GLFW:

```bash
# macOS (Homebrew)
brew install cmake glfw box2d

# Linux (Ubuntu/Debian)
sudo apt-get install cmake libglfw3-dev libgl1-mesa-dev

cd NeuralMech-CPP
mkdir build && cd build
cmake ..
make -j
```

### Windows (vcpkg)

Dependencies come from [vcpkg](https://github.com/microsoft/vcpkg) in manifest mode (`vcpkg.json`);
CMake installs them automatically on configure. Set `VCPKG_ROOT` to your vcpkg checkout, then:

```bash
cmake --preset windows-debug          # or windows-release (MinGW + Ninja, static x64-mingw-static triplet)
cmake --build --preset windows-debug
build/windows-debug/neuralmech.exe
```

Without presets, `cmake -S . -B build` also picks up vcpkg from `VCPKG_ROOT` on Windows (MinGW builds
get the `x64-mingw-static` triplet, MSVC builds vcpkg's default). CLion: enable the `windows-debug` /
`windows-release` presets under Settings → Build → CMake.

## Run

### Real-time (visual, interactive)
```bash
./neuralmech
```
- Steps physics + evaluates networks + renders each frame at 60fps (vsync).
- Press `G` to toggle fast-forward CPU mode (same 60fps sim rate, but runs as fast as possible without vsync throttling), `ESC` to quit.

### Headless training (fast, CPU)
```bash
./neuralmech --headless --generations 100
```
Runs 100 generations of evolution without a window, on the CPU as fast as possible
(stepping at 60fps dt without rendering or throttling). Reports the best fitness at the end.
The default algorithm is OpenAI-ES; `--strategy neat` uses NEAT. A design that saved its
training settings keeps the strategy it was saved with.

Save the best network and continue from it later:
```bash
./neuralmech --headless --generations 100 --save-network walker.json
./neuralmech --headless --generations 100 --load-network walker.json --save-network walker2.json
```
`--load-network` seeds the population from the saved network: one exact copy plus mutated copies
for NEAT, or the saved weights as the mean for OpenAI-ES. The strategy switches to the one stored in the file.
The network's input/output counts must match the design (`--design`); if they don't, it exits with an error.

Other flags: `--fitness FILE`, `--duration S`, `--population N`, `--width N`, `--height N`, `--help`.
NEAT breeding (also under *Train → NEAT Settings → Advanced breeding*, collapsed by default):
`--mutation P` (chance a crossover child is also mutated, default 1), `--crossover P` (share of
offspring made by crossover, the rest are mutated copies, default 0.7), `--parent-pool P` (best share
of each species that may be a parent, default 0.5).

## The game: story, levels and the Level Designer

`./neuralmech` opens the main menu:

- **Start / Continue Story** puts your character (not a robot) in Rustwater, a scrapyard town. Walk with `A` / `D`,
  run with `Shift`, jump with `Space`, use things and talk with `E`, answer with `1`-`4`, `J` opens the quest log.
  People hand out jobs: each job is a robot level, opened from the conversation. The garage door leads to the
  workshop, where the robots are built and trained. Wins pay credits; shops sell parts, trained robots and
  trained skills for them. The story is kept in `story.json` in your profile folder.
- **Free Play** is the level list: levels you have won, and levels of your own.
- **Workshop** is the robot editor and trainer described below.
- **Level Designer** builds levels and locations. Its five modes show only their own tools: Ground, Gameplay
  (zones, pickups, enemies, crates), Scenery (pictures from `gfx/scenery` on draw layers with parallax), Story
  (actors, conversations, events, doors, shops) and Settings. `F5` playtests: a level is attempted by the
  workshop's robot, a location is walked by your character.

A location is a level file with Use = Location; `levels/campaign.json` names the one the story starts in and the
quests. `--check-campaign` checks the whole world (doors that lead nowhere, quests nothing starts, shop stock),
`--explore FILE --explore-script "right:2;use;choose:1"` walks a location without a window.

## Terrain and vision

Robots can train on more than flat ground. The default is the legacy flat 40 m ground.

```bash
# Generated terrain: flat | hills | stairs | gaps | rubble | slope | mixed
./neuralmech --headless --generations 100 --terrain-gen stairs,seed=3,difficulty=0.5,length=40 \
             --design my_robot.json --fitness my_fitness.json   # your own design / fitness files
# A saved terrain file (see examples/terrain_*.json), or write a generated one out:
./neuralmech --terrain examples/terrain_gaps.json
./neuralmech --terrain-gen hills,seed=9 --save-terrain my_hills.json
# Generalization: a new terrain every generation, difficulty ramping 0 -> 0.8 over 150
# generations; the champion is chosen on fixed validation terrains
./neuralmech --headless --generations 200 --terrain-random --terrain-gen mixed,length=30 \
             --curriculum 0:0.8:150 --validate-every 5 --design my_robot.json \
             --fitness my_fitness.json --save-network terrain_walker.json
```

- **Terrain** (`neuralmech-terrain` JSON): ground polylines (solid below, Box2D one-sided chains),
  static box obstacles, a spawn point, an optional finish line, and `killY` (falling below it,
  e.g. into a gap, counts as a fall). Generated terrains store their generator params and are
  rebuilt from them; hand-edited ones store the geometry.
- **Ray sensor** (editor: *Sensors → Ray Sensor*, key **Y**): a fan of rays from a point on a part.
  Each ray is one network input, `1 - distance/range` (1 = touching, 0 = nothing in range). Rays
  see terrain only, never other robots. *Gimballed* (default) keeps the fan level; *Body* rotates
  it with the part. The *Vision rays* render layer shows the leader's rays and hit points.
- **Network inputs** are robot-relative and normalized (layout v2): joint angles/speeds, part
  poses and velocities in the chest frame, chest tilt as sin/cos, thrusters, contact sensors, ray
  sensors, and chest height above the terrain. Networks saved by older builds (layout v1) are
  rejected on load and need retraining.
- **Fitness on terrain**: height terms and the fall test are measured relative to the ground
  under the part they measure. Terrain terms: *Course Progress* (fraction of spawn→finish covered), *Finish
  Bonus*, *Stuck* (time without progress), *Ground Contact*. Use the *Terrain* preset. With *Stop scoring on fall*, a generation ends early once every robot
  has fallen (scores are unaffected).
- **Fitness on any part**: terms that measure a body (distance, speed, height, upright, spin, falling, ground
  contact, idle death, …) have a *part* column in the fitness editor: the chest unless you pick another part, e.g.
  *Max Height* of the head or *Ground Contact* of a foot (positive weight). Such a term can be added again to measure
  several parts. The first *Fall Penalty* / *Survival Time* term's part decides when the robot has fallen (and so
  *Stop scoring on fall*), *Idle Death* watches its own term's part. Fitness files store the part as `"part": id`;
  a part the design does not have is measured on the chest (`--check-design` remarks on it).
- **Going to a spot**: *Goal Proximity* (Terrain term) is the mean closeness to the finish line, 1 on it and 0.5
  at *half dist* metres away on either side (0 = the spawn-to-finish distance, at least 1 m), so it also works with
  the finish line at the spawn ("stay here"). Use the *Go To* preset. *Drift* (Stability term) is the mean
  horizontal distance from where scoring started; give it a negative weight to keep a jump or a stand in place.
- **Repeatable skills (jumping)**: in the fitness editor, *Hands-off* keeps the network being trained from driving
  the robot during the *Score delay* (its outputs are 0, like an idle controller in the test drive), so it cannot
  pre-crouch and starts the way it does when a test key hands it the robot. *Rounds* splits the episode into that
  many rounds without respawning, each starting with the delay and scored on its own (fitness = mean), so every
  jump starts from where the last one landed. The *Jump* preset uses both (3 rounds, 0.5 s delay). In the test
  drive, set the controller's default driver to *None* so a key press finds the same idle robot.
- **Idle Death** (Survival term): a robot whose chest stays within *min move* metres of one spot
  for *window* seconds dies — its score freezes and it is drawn as dead, whatever *Stop scoring on
  fall* says. The term is 1 once dead (use a negative weight, or 0 to only cull idle robots); a
  generation ends early once every robot is dead. Robots past the finish line are exempt.
- **Robot options**: per-joint angle limits (*Limits* in joint properties) and design-level
  *Self-collision* (a robot's own parts collide; hinged pairs excepted).
- `--screenshot FILE [--screenshot-frames N] [--screenshot-run]` renders the editor and saves a PNG
  (handy for checking terrain/sensor setups without interacting). `--screenshot-select` pre-selects
  an item: `ID[:H:DX:DY]` part (optionally dragging handle H), `tID[:DX:DY]` thruster,
  `jID[:DX:DY]` piston/wheel joint (drags its axis handle), `xID` / `yID` / `sID` contact sensor /
  ray sensor / terrain scanner.
- `--check-design FILE` prints a design's network input/output channels (stderr) and its re-saved
  JSON (stdout), then exits.

## Parts, actuators and sensors

Everything below is configured in the editor's right panel (*Robot* tab) after selecting the
item; buttons cycle modes or toggle options, and each page ends with the network cost
("Network: +N inputs, +M outputs").

- **Part shapes**: Box, Circle, **Capsule** (length × diameter) and convex **Polygon** (3–8
  corners; drag the round corner handles, *Sides* resets it to a regular polygon). *Shape: Next*
  cycles the shape. **Materials** (Rubber, Metal, Wood, Ice) set friction/restitution; *Auto* sets
  the mass from area × the material's density.
- **Joint types**: **Hinge**, **Piston** (B slides along an axis without rotating; stroke limits in
  metres) and **Wheel** (B spins freely on a sprung suspension). Pick them in the library or cycle
  *Type* on a joint; drag the round handle to aim a piston/wheel axis.
- **Joint control**: *Speed* (network sets motor speed — the original behaviour), *Servo* (network
  sets a target angle/extension within the limits; P-controller with *Servo gain*), *Spring*
  (spring-damper; the network shifts its rest position — on wheels it's the suspension and the
  network drives the motor), *Passive* (spring only, no network output). *Break (N)* makes a joint
  snap when overloaded; *Sense load* adds a motor torque/force input.
- **Thrusters**: *Gimbal deg* > 0 adds a steering output. *Mode: Jump (impulse)* fires a one-shot
  impulse when the output is > 0, then waits *Cooldown* seconds (library: *Jump Pad*); its input
  becomes the remaining cooldown.
- **Contact sensors** can also sense the host part's *contact force*, *ground slope*, *height above
  ground* and *acceleration* (2 inputs), and drive a **grip**: *Variable friction* (output sets the
  part's friction between min and max) or *Sticky* (output > 0 while touching welds the part to the
  ground; it lets go when the output drops or the hold force is exceeded).
- **Ray sensors**: *Hit types* adds two inputs per ray (hit an obstacle / hit past the finish line).
- **Terrain scanner** (library: *Sensors*): vertical probes ahead of a part, each reporting the
  ground height relative to the part.
- **Brain extras** (Robot tab with nothing selected): *Clocks* (sin/cos pairs at *Clock Hz* × 1..N,
  optionally with an evolved rate output), *Memory* cells (outputs fed back as inputs next step),
  *Goal compass* (direction and distance to the finish line), *Energy budget* (motors, thrusters
  and jumps drain a battery that regenerates; when empty, actuators stop).
- **Presets** (library): Tail, Wheel Pair, Piston Leg, Spring Foot — click a part to attach.
- **Parents**: the Robot tab's *Structure* tree shows each part with its attachments and the joints
  it parents (joint body A), with the child part (body B) nested below. On a joint or attachment
  page, the *Parent* button (joints: *Parent A* / *Child B*, plus *Swap parent / child*) opens a
  list of parts, or *Pick on canvas...* to click one (Esc cancels). Re-parenting keeps the item
  where it is in the world. The canvas outlines the selection's parent in orange and a joint's
  child in cyan.
- **Fitness terms**: *Energy Used*, *Joints Broken*, *Grip Time*.
- **Compatibility**: new inputs/outputs only appear when enabled and are appended after the
  original ones, so existing designs and saved networks behave exactly as before.
- **Editor**: the *Terrain* menu picks a generator type (New Seed, Harder/Easier, Load/Save). The
  properties panel has seed/difficulty/length and *Training: new seed each gen*. **Tab** (or
  *Terrain → Edit Terrain*) switches the canvas to terrain editing: drag vertices, obstacles and the
  spawn/finish markers, Shift+click a surface to add a vertex, Del to remove. Terrain edits have
  their own undo history.

## Controllers: skill libraries, masters and subsystems

By default one network drives the whole robot. A design can split its control instead:

- **Controllers.** The implicit *main* controller drives every item that no other controller
  claims. *Add Controller* (Robot tab → *Controllers*) creates a *subsystem*. You assign parts,
  joints and attachments to it with *Driven by* on each item's page; a part brings along its
  attachments and the joint that attaches it. Each controller runs independently of main. Its
  *Inputs* are either all robot sensors, or only its own items (plus chest orientation and height,
  clocks, compass and energy).
- **Single network or master + skills.** A *single* controller runs one network. A *switched*
  controller has a library of skill networks, each trained for one task, plus a master network.
  Every step the master scores the skills, and the highest-scoring skill drives the outputs.
  A switch only happens once the current skill has run for *Hold* seconds. The master's inputs are
  the controller's inputs, plus which skill is active and the time since the last switch. All of
  a controller's skills share its input/output layout.
- **Signals.** A controller can have extra *Signal* outputs. Another controller that enables
  *Reads from* on it gets those signals, from the previous step, as inputs, plus the peer's active
  skill if the peer is switched.
- **Training.** A run evolves exactly one network, the *train target*, chosen in the Train tab
  (or with *Train* next to any slot). Every other network is frozen and loaded from its file:
  - A skill trains alone, without the master, using its own fitness function. While a skill is
    the target, the Train tab edits that function.
  - The master trains with its skills frozen.
  - A single controller trains while everything else keeps running its saved networks.
  - *Save best* writes the champion into the target's file. If the slot has no file yet, it creates
    one in `<design>_networks/`.
  - *Watch saved* plays the whole robot with the target's saved network.
  - A slot whose file is unset or not trained yet idles. A master without a file runs the first skill.
  - A file trained on a different layout is refused. Every network file records its `layoutHash`,
    so this check catches items moved between controllers and changed library sizes.

Headless, the same workflow uses `--train-target`. `--save-network` defaults to the target's file
in the design:

```bash
D=my_robot.json     # your design, e.g. main: master + walk/hop skills; tail: single network
./neuralmech --headless --design $D --train-target main:skill:walk --generations 50
./neuralmech --headless --design $D --train-target main:skill:hop  --generations 50
./neuralmech --headless --design $D --train-target tail             --generations 30
./neuralmech --headless --design $D --train-target main:master      --generations 50
./neuralmech --check-design $D          # every controller's layout and the state of its files
```

Designs without controllers keep the classic single network: their layouts, files and saved
networks are unchanged.

### Skills & Sessions window

Open it with **K**, *Simulate → Skills & Sessions*, the button in the Train tab, or the
"N sessions training" text in the status bar. It is a modal window: close it (Esc) to edit the
design. Background sessions keep training while it is closed. The strip at the bottom
describes whatever control is under the mouse.

**Left side**, two lists:
- **Networks of \<controller\>**: the master and each skill, or the controller's single network.
  Each row shows *not trained*, *trained* (with the saved fitness) or *training, gen N*.
  *Controller* (top right) switches between controllers.
  - *+ Add skill* adds a skill. On a single network it is *Make skill library*, and that network becomes skill 1.
  - *Train all untrained* starts a session for every skill without a saved network.
- **Training sessions**: every session, with its state, generation and best fitness.

**A network selected** shows its setup:
- **Name**, editable for skills.
- **Saved network**: its file, with the fitness and generation it was saved at.
- **Goal (fitness)**: what it is rewarded for. A skill has its own; *Edit fitness...* opens the
  fitness editor for it and comes back here when you close it.
- **Course (terrain)**: what it trains on and which way the course runs.
  - Every network can use *Same as design* or *Use editor's terrain* (a copy of the terrain now in the editor).
  - *Flip direction* mirrors this network's course only. The design's terrain and the other networks keep
    their direction, so two skills can train in opposite directions at the same time.
  - A warning appears when the fitness rewards moving one way and the course runs the other.
- **Training settings**: *Same as Train tab*, or *Own settings* for this network: strategy, population,
  generations, seconds per robot, time step, gravity, and *New seed each gen* on generated courses.
  Editing any value switches to own settings. A session reads them when it starts, and its details
  show the settings it runs with. `--headless --train-target` uses them too.
- **Train**:
  - *Start training* runs a background session on its own thread. It uses a snapshot of the
    design, so you keep editing. The caption says whether it continues from the saved file
    or starts from random networks. Every other network stays frozen, read from its file.
  - *Play saved network* watches the saved network without training.
  - *Remove skill* asks for a second click; its file stays on disk.

**A session selected** shows it live:
- A view of the *current leader* or a *replay of the best so far*, and a best/mean graph per generation.
- **Run**: *Pause/Resume*, *Stop* (the best network is kept), *Restart*, and *Train fast*
  (unchecked: real time).
- **Results**: *Save best now* and *Auto-save each new best*, both to the network's file.
- *Watch in main window* closes the window and shows the session full size; it keeps
  training. Esc returns to the design.
- *Close session* asks again if the best network is not saved.

The Train tab can also move the main window's own run into a session (*Continue in background*).

**Limits.** Box2D allows 128 physics worlds per process, so the number of sessions is limited:
- Each session uses at most 8 worlds, and at most 8 sessions train at once.
- The main window's run gets what is left.

**Files.** Sessions write network files atomically (temp file + rename), so a session starting
while another saves never reads half a file.

Typical workflow:
1. *Train all untrained* with *Auto-save* on.
2. Watch each skill by selecting its session.
3. *Start training* on the master once every skill has a file.

### Moving left

Fitness and terrain both have a direction:
- **Fitness:** *Move Right* and *Move Left* (`move_right` / `move_left`) reward net travel
  either way. The old `forward_distance` loads as *Move Right*. *Target Speed* counts
  horizontal speed in either direction.
- **Course terms** follow the terrain's finish line, which may lie left of the spawn: *Max
  Course Dist*, *Avg Course Speed*, *Course Progress*, *Finish Bonus* and *Stuck*.
- **Mirroring a terrain:** *Terrain → Mirror* or *Course runs* (Terrain tab). A generated
  terrain keeps generating mirrored (`dir=left`); a hand-made one is flipped about its spawn
  point. In a generator spec:

```bash
./neuralmech --headless --design robot.json --fitness left.json --terrain-gen "stairs,dir=left"
```

## Robot Editor

A visual editor to design custom robot morphologies and test them with physics:

```bash
./neuralmech --editor        # launch editor directly (opens examples/example_robot.json as untitled if present, so saving asks for a name; --design X opens a file for editing)
./neuralmech                 # then press E in real-time mode to switch to editor
```

### Editor features

- **Canvas (center)**: mouse-driven design. Left-click to **select** body parts / hinges / thrusters, **drag** to move them. Right-drag to pan, scroll to zoom. **Drag-to-select** a marquee rectangle to select multiple parts at once; **Shift+click** toggles parts in the multi-selection.
- **Toolbar (below menu)**: `Select | Box | Circle | Joint | Thruster | Delete | Save | Load | Run` — click a tool, then click the canvas. `Box`/`Circle` place new body parts; `Joint` creates a hinge between two bodies (two clicks); `Thruster` attaches a thruster to the clicked body.
- **Top menu bar (text-based hierarchical menu)**: `File | Edit | Simulate | View`. Each opens a dropdown with sub-items:
  - *File*: New, Save As..., Save (to the last saved/loaded file, `robot.json` by default), Load..., Quit (below a separator).
    A saved design always includes the current fitness function (a `fitness` object, same format as a fitness file),
    the training parameters (a `training` object: strategy, population, duration, time step, generations, NEAT/ES
    settings, terrain randomize) and links to the files last used with it: `linkNetwork` and `linkTerrain` (or `linkTerrainGen`, the generator
    settings, when the terrain was generated and never saved). Paths are relative to the design file. Loading the
    design (in the editor or with `--design`) restores all of them; missing files are skipped with a warning, and
    `--fitness` / `--terrain` / `--terrain-gen` / `--load-network` and the training flags (`--population`,
    `--generations`, `--strategy`, ...) override them. New, Load... and Quit (also the window close button) ask to **Save / Don't Save / Cancel** when there are unsaved changes; the properties panel marks an unsaved design with `*`.
  - *Edit*: Undo / Redo, Copy (Ctrl+C) / Paste (Ctrl+V) / Duplicate (Ctrl+D), Select All (Ctrl+A), Delete. Copy takes the selected part(s) with the joints between them and their attachments (also onto the system clipboard, so it pastes into another editor window); Paste drops them centred on the mouse when it's over the canvas, otherwise offset from the originals. Parts, joints and sensors are added from the library panel (or the tool keys B/C/J/T/X/Y).
  - *Simulate*: Run / Stop physics, Reset, Gravity presets, Fitness Function..., and network files:
    **Save Best Network...** (the best-ever network of the current or last run; it's still available after Stop),
    **Load Network...** (the next Run seeds evolution from it; the status bar shows `Seed: <file>`),
    **Watch Loaded Network** (plays it on the robot with no evolution, looping every generation duration),
    **Clear Loaded Network**
  - *View*: Home (reset camera), Zoom In/Out, Toggle Preview, Reset Preview Window, Render Options... (opens the Render tab)
- **Preview window** (best robot, shown while a run is active): drag its title bar to move it and
  its edges or corners to resize it. Its placement is remembered (relative to the canvas) in
  `render_settings.json`; *View → Reset Preview Window* puts it back in the bottom-right corner.
- **Right panel tabs**: **Robot** (selection editor; with nothing selected, robot settings plus collapsible *Parts* / *Attachments* lists), **Train** (simulation, NEAT/ES and fitness settings; switches here automatically to show live stats while a run is active), **Terrain** (generator, course markers, geometry editing; selected automatically by **Tab**), **Render**. Section headers collapse on click; the mouse wheel scrolls a tab when it overflows.
- **Right properties panel (hierarchical, context-sensitive)**: shows a text-based tree for the currently selected part. When nothing is selected it lists all parts/joints/thrusters (click to select) and a **Simulation Params** section (population, duration, time step, generations, mutation chance, strategy). When a part is selected it shows collapsible sections (`Transform`, `Physics`, `Size`) with editable numeric fields (click a value to type a new number, **Enter** to commit, **Esc** to cancel). When multiple parts are selected it shows bulk-edit fields (mass/friction for all) and group delete/move. Joints show anchor, motor `Max Force`/`Max Speed` and `Enabled`; thrusters show local offset/direction and `Max Force`. All edits are applied live.
- **Render tab** (right panel, next to *Properties*): live drawing options, usable while the sim runs. Every layer (ground, ground markers, grid/axes, bodies, joints, thrusters, thruster flames, sensors) has a **Visible** checkbox and an **Opacity** slider. *Population*: show all / leader only / top N robots, plus a ghost-opacity slider for non-leaders. *Dead robots* (fitness no longer updating: the robot fell with *Stop scoring on fall* on in the fitness editor): Show / Fade (own opacity slider) / Hide; optional grey-red tint; hide their joints/thrusters/sensors/overlays; *Count fallen as dead* also treats fallen robots as dead when scoring continues. Hidden dead robots don't count toward Top N, and the leader is always shown. While running, the Properties tab shows a `Dead: n / N` count. *Bodies*: color by default / fitness (heatmap) / per robot, plus optional outlines. *Overlays*: leader trail, velocity vectors, joint motor-speed coloring (blue = reverse, red = forward), center-of-mass markers. *Scale*: thruster flame length and joint line width. Settings are saved to `render_settings.json` in the working directory and restored on the next launch; **Reset to defaults** restores the original look. Selected design items are always drawn, even when their layer is hidden.
- **Save / Load**: designs are serialized to JSON (`robot.json` by default, any path via the dialog). Example: `File → Save As...` then type `mybot.json`, `File → Load...`. The JSON contains parts, joints, thrusters, gravity and is human-readable.
- **Run Simulation**: toolbar `Run` (or menu *Simulate → Run* or press **Space**) spawns a **population** of the current design with different genomes, runs the selected evolution strategy (duration per generation, mutation chance, generations configurable), and visualizes the whole population with the best highlighted. **Space** stops, **R** resets. The status bar and right panel show fitness/generation/time.
- **Side panels**: drag the inner edge of the parts library or the right panel to resize it; the
  `<` / `>` button at its top collapses it to a thin strip (and expands it again). Dragging a panel
  well past its minimum width also collapses it. Widths and collapsed state are remembered in
  `render_settings.json` (not affected by the Render tab's *Reset to defaults*).
- **Tooltips**: hover a text field (or its label) or a button in the right panel, the Render tab or the fitness editor for a short explanation of what it does.
- **Resolution-independent UI**: all panels, buttons and text scale automatically with window size and HiDPI content scale (DPI-aware), so the editor looks correct on 1080p, 1440p, 4K and Retina displays and when the window is resized. The layout recomputes `uiScale = clamp(min(winW/1000, winH/700) * dpiBoost, 0.65, 2.0)`.

Workflow: design → Save → Run to test → tweak properties → re-Run.

### Controls summary

- **Left click**: select (Select tool) or place (Add tools); **Shift+click**: toggle in multi-select; **drag empty**: marquee select multiple; **Ctrl+A**: select all
- **Drag selected part(s)/anchor/thruster**: move (multi-selected parts move together, preserving joint offsets)
- **Hover**: the part or attachment a click would pick is outlined in cyan; hovering a row in the Robot tab's lists highlights it in the canvas (and vice versa)
- **Selection wins**: a click on the selected item (or its handles) always acts on it, even where another part overlaps or a joint sits inside a part
- **Resize / rotate handles** (single selected part): drag a corner or edge square to resize (the opposite side stays put; attached joints, thrusters and sensors scale along), the round handle above the part to rotate. **Shift** while dragging: rotate snaps to 15°, resize is symmetric about the centre (corners keep aspect). The size/angle readout follows the cursor
- **Thruster rotate handle**: a selected thruster shows a round handle past its arrow tip; drag it to aim the thrust (**Shift** snaps to 15° relative to the host part)
- **Right-drag**: pan camera; **Scroll**: zoom; **H** or *View → Home*: reset view
- **Delete / Backspace**: delete selected (or all multi-selected)
- **Ctrl+S / Ctrl+O**: Save / Load dialogs
- **Ctrl+Z / Ctrl+Y** (or Ctrl+Shift+Z; Cmd on macOS): undo / redo design edits (a whole drag or field edit is one step)
- **Space**: Start/Stop simulation, **R**: Reset
- **Ctrl+D**: duplicate selected part(s)
- **Ctrl+Z**: (reserved) undo placeholder

## Project layout

```
src/
  main.cpp                — picks a mode from the command line
  app/                    — command line: options, design defaults / links, headless training,
                            editor startup (incl. --screenshot*), --check-design, --bench-sessions
  mech_math.{h,cpp}       — Vec2, Mat3, Mat4, Xorshift RNG
  physics/                — thin Box2D 3.x wrapper (bodies, joints, thrusters, terrain chains, ray casts)
  robot/
    robot_design*.{h,cpp} — editable blueprint: items, part geometry, copy/paste + presets,
                            controllers, JSON save/load
    input_layout.{h,cpp}  — network input/output channel order and names
    controller_layout.{h,cpp} — per-controller layouts (subsystems, skills, master), train targets
    robot_brain.{h,cpp}   — runs the controllers: frozen networks, master skill switching, signals
    robot.{h,cpp}         — robot built from a design: sensors -> network -> motors/thrusters
  terrain/                — TerrainDesign (polylines, obstacles, JSON) + seeded terrain generator
  sim/                    — SimulationRunner (population loop, evolution timing), champion replay
  training/               — background training sessions (one thread each), controller-slot helpers
  evolution/              — strategy abstraction, fitness config, network save/load
    neat/                 — NEAT genome, k-means speciation, roulette wheel, GA
    openai_es/            — OpenAI-ES strategy + MLP network
  render/                 — immediate-mode OpenGL renderer (primitives, terrain), robot drawing,
                            persisted render settings
  editor/
    editor.{h,cpp}        — the coordinator: window, run loop, selection, file I/O, undo
    editor_input.cpp      — mouse / keyboard routing
    editor_render.cpp     — the frame and the canvas draw order
    document/             — the design with its undo history and unsaved-changes state
    canvas/               — camera, selection, tools + clipboard, handles / drags / snapping
    terrain/              — the terrain and terrain edit mode
    training/             — train target, slot files, sessions, test drive, best-robot preview
    commands/             — field table (labels, limits, tooltips), button table, field commits
    debug/                — the --screenshot* driver
    ui/                   — hand-rolled UI: panels, menus, dialogs, widgets, bitmap font
  util/                   — JSON parser/writer, PNG reader/writer, thread pool, key names
examples/                 — the default robot design and example terrains
```

## Two execution modes

1. **Real-time**: `Simulation::runRealTimeFrame()` — each frame reads robot sensor
   inputs, computes network outputs on the CPU, applies them to hinge motors and
   thrusters, steps the physics world at 1/60s, updates fitness, and renders. Capped to 60fps via vsync.

2. **Fast-forward (CPU)**: `Simulation::trainGenerationCpu()` / `runTraining(N)` — runs
   many generations as fast as possible on the CPU. Physics still steps at 1/60s (as if
   running at 60fps) but without any vsync/sleep throttling — the loop is unthrottled and
   vsync is disabled. Press `G` in real-time mode to toggle into this mode. After each
   generation, the strategy produces the next population: OpenAI-ES (default) updates its
   mean weights from the scored samples; NEAT uses speciation + crossover + mutation.
