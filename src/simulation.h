#pragma once

#include "physics.h"
#include "render/renderer.h"
#include "simulation_runner.h"
#include <vector>

namespace mech {

enum class SimMode { RealTime, FastForward };

class Simulation {
public:
    Simulation();
    ~Simulation();

    bool init(int width, int height, bool headless, const EvolutionConfig* cfg = nullptr);
    void shutdown();

    void runRealTimeFrame();
    void runFastForwardFrame();
    void runTraining(int generations);
    void toggleMode();

    // Exposed for the interactive loop in main.cpp
    void trainGenerationCpu();
    void renderRealTime();

    SimMode mode() const { return _mode; }
    Renderer& renderer() { return _renderer; }
    PhysicsWorld& physics() { return _world; }
    GeneticAlgorithm& ga() { return _runner.ga(); }
    SimulationRunner& runner() { return _runner; }
    const SimulationRunner& runner() const { return _runner; }

private:
    SimMode _mode = SimMode::RealTime;

    PhysicsWorld _world;
    Renderer _renderer;
    SimulationRunner _runner;
    EvolutionConfig _config;
    bool _headless = false;

    void stepRealTime(double dt);
};

} // namespace mech
