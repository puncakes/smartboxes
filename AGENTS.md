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
- `src/physics.*` is a thin **Box2D 3.x wrapper** (also static terrain chains, ray casts, ground-contact counting).
- **New .cpp files must be added to `SOURCES` in `CMakeLists.txt`** (no globbing).
- No test suite; verify by building and running (headless mode is the quickest smoke test).
  Visual check without interacting: `./build/neuralmech --design X --terrain-gen stairs --screenshot out.png [--screenshot-run --screenshot-frames 300]`; `--screenshot-select ID[:HANDLE:DX:DY]` pre-selects a part (and simulates dragging a resize/rotate handle; ids in `editor_handles.cpp`); `tID[:DX:DY]` does the same for a thruster's rotate handle.

## Layout (`src/`)
| Path | Purpose |
|------|---------|
| `main.cpp` | CLI parsing, mode selection (real-time / headless / editor) |
| `mech_math.*` | Vec2/Mat3/Mat4/Rng |
| `physics.*` | Body/Joint/Thruster over Box2D; `ownerId != -1` robots don't collide with each other |
| `robot/` | Robot built from a design; sensors → network → motors/thrusters. `input_layout.*` is the single source of network input count/order/names |
| `terrain/` | `TerrainDesign` (polylines, obstacles, spawn/finish/killY, JSON) and seeded `terrain_generator` |
| `simulation*.*`, `champion_replay.*` | Population sim loop, runner, best-genome replay |
| `evolution/` | Strategy abstraction: `IEvolutionStrategy`, `INetwork`, `strategy_factory`, `EvoStrategyType` (NEAT, OpenAI-ES), `fitness_config` |
| `evolution/neat/` | NEAT genome, k-means speciation, roulette wheel, GA, plus strategy adapter |
| `evolution/openai_es/` | OpenAI-ES strategy with `mlp_network` |
| `render/renderer.*` | Immediate-mode GL drawing helpers (unified draw helpers live here) |
| `render/render_settings.*` | GL-free `RenderSettings` (per-layer visible/opacity, population/color modes, overlays), JSON persisted to `render_settings.json` |
| `editor/` | Editor app, `robot_design` (JSON serialization), `ui_text` |
| `editor/ui/` | Hand-rolled UI: widgets, menu bar, toolbar, properties/library panels, render panel (Render tab of the right panel), file dialog, fitness editor, status bar; `*_layout` files compute geometry |
| `evolution/network_io.*` | Save/load a single network (NEAT genome or ES MLP) as `neuralmech-network` JSON |
| `util/mini_json.*` | Self-written JSON parser/writer |

Root JSON files: `robot.json` / `example_robot.json` / `example_robot_vision.json` (robot designs), `fitness_*.json` (fitness configs), `terrain_*.json` (terrains).

## Conventions
- Namespace `mech`, `#pragma once`, snake_case filenames, PascalCase types, camelCase methods.
- Rendering is OpenGL immediate mode (`glBegin/glEnd`); UI is custom, DPI-scaled via `uiScale`.
- Adding an evolution algorithm: implement `IEvolutionStrategy` (+ `INetwork`), add enum value in
  `evolution_strategy_type.h` (name + string parsing), register in `strategy_factory.cpp`, add to CMake.
  To support saved networks, also add the network type to `network_io.cpp` and override `seedFrom()`.
- Network inputs: add a channel kind in `robot/input_layout.h`, emit it in `buildInputLayout()`, compute
  it in `Robot::getInputs()`. If the meaning of existing inputs changes, bump `kInputLayoutVersion`
  (saved networks record it and mismatches are rejected).
- Robots spawn at `TerrainDesign::spawnOffset()`; designs are authored relative to the legacy ground top
  (`kLegacyGroundTop = -0.1`). Height/fall fitness terms are terrain-relative via `FitnessSample::groundOffset`.
- Loaded NEAT genomes must go through `NEATGenome::claimFreshInnovations()` before joining a population
  (innovation IDs are global statics and would otherwise collide).
- Prefer self-written code over new libraries.