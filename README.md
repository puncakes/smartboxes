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
| GPU training | OpenGL compute shaders (SSBO) with CPU fallback | none (system OpenGL) |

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

Options:
- `-DBUILD_GPU=OFF` — disable the OpenGL compute-shader GPU evaluator (useful on systems without compute shader support, e.g. macOS OpenGL 4.1, where a CPU fallback is used automatically).

## Run

### Real-time (visual, interactive)
```bash
./neuralmech
```
- Steps physics + evaluates networks + renders each frame.
- Press `G` to toggle GPU training mode, `ESC` to quit.

### Headless GPU training (fast)
```bash
./neuralmech --headless --gpu --generations 100
```
Runs 100 generations of NEAT evolution without a window, using the GPU compute-shader
evaluator (CPU fallback on macOS). Reports the best fitness at the end.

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
  - *File*: New, Save..., Load..., Quick Save/Load (JSON to `robot.json`)
  - *Edit*: tool selection + Delete, Select All (Ctrl+A), Duplicate (Ctrl+D)
  - *Simulate*: Run / Run Evolution / Stop physics, Reset, Gravity presets
  - *View*: Home (reset camera), Zoom In/Out
- **Right properties panel (hierarchical, context-sensitive)**: shows a text-based tree for the currently selected part. When nothing is selected it lists all parts/joints/thrusters (click to select) and a **Simulation Params** section (population, duration, time step, generations, mutation chance, mode toggle). When a part is selected it shows collapsible sections (`Transform`, `Physics`, `Size`) with editable numeric fields (click a value to type a new number, **Enter** to commit, **Esc** to cancel). When multiple parts are selected it shows bulk-edit fields (mass/friction for all) and group delete/move. Joints show anchor, motor `Max Force`/`Max Speed` and `Enabled`; thrusters show local offset/direction and `Max Force`. All edits are applied live.
- **Save / Load**: designs are serialized to JSON (`robot.json` by default, any path via the dialog). Example: `File → Save...` then type `mybot.json`, `File → Load...`. The JSON contains parts, joints, thrusters, gravity and is human-readable.
- **Run Simulation**: toolbar `Run` (or menu *Simulate → Run* or press **Space**) builds the current design into the Box2D physics world and steps it. Two modes via the Simulation Params toggle:
  - *Single Test* (default): single robot with sine-blended NEAT controller; thrusters fire and hinges oscillate.
  - *Evolution* (toggle in panel or use `Run Evolution`): spawns a **population** (e.g. 50) of the same morphology with different NEAT genomes, runs the genetic algorithm (duration per generation, mutation chance, generations configurable), and visualizes the whole population with the best highlighted. **Space** stops, **R** resets, **W/Up** adds thrust. The status bar and right panel show fitness/generation/time.
- **Resolution-independent UI**: all panels, buttons and text scale automatically with window size and HiDPI content scale (DPI-aware), so the editor looks correct on 1080p, 1440p, 4K and Retina displays and when the window is resized. The layout recomputes `uiScale = clamp(min(winW/1000, winH/700) * dpiBoost, 0.65, 2.0)`.

Workflow: design → Save → Run to test → tweak properties → re-Run.

### Controls summary

- **Left click**: select (Select tool) or place (Add tools); **Shift+click**: toggle in multi-select; **drag empty**: marquee select multiple; **Ctrl+A**: select all
- **Drag selected part(s)/anchor/thruster**: move (multi-selected parts move together, preserving joint offsets)
- **Right-drag**: pan camera; **Scroll**: zoom; **H** or *View → Home*: reset view
- **Delete / Backspace**: delete selected (or all multi-selected)
- **Ctrl+S / Ctrl+O**: Save / Load dialogs
- **Space**: Start/Stop simulation (respects Evolution toggle), **R**: Reset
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
    nn_gpu.{h,cpp}        — OpenGL compute-shader batch evaluator (CPU fallback)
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
  nn_eval.comp            — OpenGL compute shader for batched GPU network eval
```

## Two execution modes

1. **Real-time**: `Simulation::runRealTimeFrame()` — each frame reads robot sensor
   inputs, computes network outputs on the CPU, applies them to hinge motors and
   thrusters, steps the physics world, updates fitness, and renders. Slow but visual.

2. **GPU training**: `Simulation::trainGenerationGpu()` / `runGpuTraining(N)` — runs
   many generations quickly. All genomes' forward passes are evaluated in parallel on
   the GPU via an OpenGL compute shader (SSBO-packed weights/inputs/outputs). On
   platforms without compute-shader support (macOS OpenGL 4.1), it automatically falls
   back to per-genome CPU evaluation. After each generation, NEAT speciation + crossover
   + mutation produces the next population.
