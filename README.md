# NeuralMech CPP — NEAT Robot Evolution in C++ & OpenGL

A C++/OpenGL port of the Unity NEAT project: neuroevolution of augmenting topologies
evolving neural networks that control 2D physics-based robots.

## Design philosophy — minimal external dependencies

| Concern | Implementation | External lib |
|---------|----------------|--------------|
| Window / input | GLFW | glfw (1) |
| Rendering | OpenGL immediate mode (glBegin/glEnd) | none (system OpenGL) |
| Math | Custom Vec2/Mat3/Mat4/Rng | none |
| Physics | Custom 2D rigid-body engine (contacts, joints, thrusters) | none |
| Neural networks | Custom NEAT genome + feed-forward net | none |
| Genetic algorithm | Custom NEAT speciation (k-means), crossover, mutation | none |

Only **GLFW** is an external dependency (for window creation and input). Everything else —
physics, rendering, neural networks, evolution — is self-written.

## Build

Requires CMake and GLFW:

```bash
# macOS (Homebrew)
brew install cmake glfw

# Linux (Ubuntu/Debian)
sudo apt-get install cmake libglfw3-dev libgl1-mesa-dev

cd NeuralMech-CPP
mkdir build && cd build
cmake ..
make -j
```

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
Runs 100 generations of NEAT evolution without a window, on the CPU as fast as possible
(stepping at 60fps dt without rendering or throttling). Reports the best fitness at the end.

Save the best network and continue from it later:
```bash
./neuralmech --headless --generations 100 --save-network walker.json
./neuralmech --headless --generations 100 --load-network walker.json --save-network walker2.json
```
`--load-network` seeds the population from the saved network: one exact copy plus mutated copies
for NEAT, or the saved weights as the mean for OpenAI-ES. The strategy switches to the one stored in the file.
The network's input/output counts must match the design (`--design`); if they don't, it exits with an error.

Other flags: `--width N`, `--height N`, `--help`.

## Robot Editor

A visual editor to design custom robot morphologies and test them with physics:

```bash
./neuralmech --editor        # launch editor directly
./neuralmech                 # then press E in real-time mode to switch to editor
```

### Editor features

- **Canvas (center)**: mouse-driven design. Left-click to **select** body parts / hinges / thrusters, **drag** to move them. Right-drag to pan, scroll to zoom. **Drag-to-select** a marquee rectangle to select multiple parts at once; **Shift+click** toggles parts in the multi-selection.
- **Toolbar (below menu)**: `Select | Box | Circle | Joint | Thruster | Delete | Save | Load | Run` — click a tool, then click the canvas. `Box`/`Circle` place new body parts; `Joint` creates a hinge between two bodies (two clicks); `Thruster` attaches a thruster to the clicked body.
- **Top menu bar (text-based hierarchical menu)**: `File | Edit | Simulate | View`. Each opens a dropdown with sub-items:
  - *File*: New, Save As..., Save (to the last saved/loaded file, `robot.json` by default), Load..., Quit (below a separator). New, Load... and Quit (also the window close button) ask to **Save / Don't Save / Cancel** when there are unsaved changes; the properties panel marks an unsaved design with `*`.
  - *Edit*: Undo / Redo, tool selection + Delete, Select All (Ctrl+A), Duplicate (Ctrl+D)
  - *Simulate*: Run / Stop physics, Reset, Gravity presets, Fitness Function..., and network files:
    **Save Best Network...** (the best-ever network of the current or last run; it's still available after Stop),
    **Load Network...** (the next Run seeds evolution from it; the status bar shows `Seed: <file>`),
    **Watch Loaded Network** (plays it on the robot with no evolution, looping every generation duration),
    **Clear Loaded Network**
  - *View*: Home (reset camera), Zoom In/Out, Toggle Preview, Render Options... (opens the Render tab)
- **Right properties panel (hierarchical, context-sensitive)**: shows a text-based tree for the currently selected part. When nothing is selected it lists all parts/joints/thrusters (click to select) and a **Simulation Params** section (population, duration, time step, generations, mutation chance, strategy). When a part is selected it shows collapsible sections (`Transform`, `Physics`, `Size`) with editable numeric fields (click a value to type a new number, **Enter** to commit, **Esc** to cancel). When multiple parts are selected it shows bulk-edit fields (mass/friction for all) and group delete/move. Joints show anchor, motor `Max Force`/`Max Speed` and `Enabled`; thrusters show local offset/direction and `Max Force`. All edits are applied live.
- **Render tab** (right panel, next to *Properties*): live drawing options, usable while the sim runs. Every layer (ground, ground markers, grid/axes, bodies, joints, thrusters, thruster flames, sensors) has a **Visible** checkbox and an **Opacity** slider. *Population*: show all / leader only / top N robots, plus a ghost-opacity slider for non-leaders. *Dead robots* (fitness no longer updating: the robot fell with *Stop scoring on fall* on in the fitness editor): Show / Fade (own opacity slider) / Hide; optional grey-red tint; hide their joints/thrusters/sensors/overlays; *Count fallen as dead* also treats fallen robots as dead when scoring continues. Hidden dead robots don't count toward Top N, and the leader is always shown. While running, the Properties tab shows a `Dead: n / N` count. *Bodies*: color by default / fitness (heatmap) / per robot, plus optional outlines. *Overlays*: leader trail, velocity vectors, joint motor-speed coloring (blue = reverse, red = forward), center-of-mass markers. *Scale*: thruster flame length and joint line width. Settings are saved to `render_settings.json` in the working directory and restored on the next launch; **Reset to defaults** restores the original look. Selected design items are always drawn, even when their layer is hidden.
- **Save / Load**: designs are serialized to JSON (`robot.json` by default, any path via the dialog). Example: `File → Save As...` then type `mybot.json`, `File → Load...`. The JSON contains parts, joints, thrusters, gravity and is human-readable.
- **Run Simulation**: toolbar `Run` (or menu *Simulate → Run* or press **Space**) spawns a **population** of the current design with different genomes, runs the selected evolution strategy (duration per generation, mutation chance, generations configurable), and visualizes the whole population with the best highlighted. **Space** stops, **R** resets. The status bar and right panel show fitness/generation/time.
- **Resolution-independent UI**: all panels, buttons and text scale automatically with window size and HiDPI content scale (DPI-aware), so the editor looks correct on 1080p, 1440p, 4K and Retina displays and when the window is resized. The layout recomputes `uiScale = clamp(min(winW/1000, winH/700) * dpiBoost, 0.65, 2.0)`.

Workflow: design → Save → Run to test → tweak properties → re-Run.

### Controls summary

- **Left click**: select (Select tool) or place (Add tools); **Shift+click**: toggle in multi-select; **drag empty**: marquee select multiple; **Ctrl+A**: select all
- **Drag selected part(s)/anchor/thruster**: move (multi-selected parts move together, preserving joint offsets)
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
  mech_math.{h,cpp}       — Vec2, Mat3, Mat4, Xorshift RNG
  physics.{h,cpp}         — 2D rigid body physics (Box2D wrapper)
  neat/
    neat_genes.h          — NodeGene, ConnectionGene, innovation records
    neat_genome.{h,cpp}   — NEAT genome, feed-forward eval, mutation, crossover
    roulette_wheel.{h,cpp}— fitness-proportionate selection
    specie.{h,cpp}        — Specie + distance/centroid helpers
    kmeans_speciation.{h,cpp}  — k-means speciation strategy
    genetic_algorithm.{h,cpp}  — NEAT evolutionary loop
  robot/
    robot.{h,cpp}         — Robot body + sensor inputs / actuator outputs
  render/
    renderer.{h,cpp}      — OpenGL renderer (boxes, circles, lines, thrusters + UI overlay)
  editor/
    robot_design.{h,cpp}  — Editable blueprint (parts/joints/thrusters) + JSON save/load
    ui_text.{h,cpp}       — Bitmap font + UI primitive helpers (no external deps)
    editor.{h,cpp}        — Interactive editor (mouse tools, hierarchical menu, simulation)
  simulation.{h,cpp}      — ties physics/NEAT/rendering together
  main.cpp                — entry point (supports --editor / E toggle)
shaders/
  simple.vert / simple.frag — basic fixed-pipeline shaders (not used in immediate mode)
```

## Two execution modes

1. **Real-time**: `Simulation::runRealTimeFrame()` — each frame reads robot sensor
   inputs, computes network outputs on the CPU, applies them to hinge motors and
   thrusters, steps the physics world at 1/60s, updates fitness, and renders. Capped to 60fps via vsync.

2. **Fast-forward (CPU)**: `Simulation::trainGenerationCpu()` / `runTraining(N)` — runs
   many generations as fast as possible on the CPU. Physics still steps at 1/60s (as if
   running at 60fps) but without any vsync/sleep throttling — the loop is unthrottled and
   vsync is disabled. Press `G` in real-time mode to toggle into this mode. After each
   generation, NEAT speciation + crossover + mutation produces the next population.
