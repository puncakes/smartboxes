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

## Project layout

```
src/
  mech_math.{h,cpp}       — Vec2, Mat3, Mat4, Xorshift RNG
  physics.{h,cpp}         — 2D rigid body physics (contacts, joints, thrusters)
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
    renderer.{h,cpp}      — OpenGL renderer (boxes, circles, lines, thrusters)
  simulation.{h,cpp}      — ties physics/NEAT/rendering together
  main.cpp                — entry point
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
