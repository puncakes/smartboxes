#pragma once

#include "physics/physics.h"
#include "render/renderer.h"
#include "sim/simulation_runner.h"
#include <vector>

namespace mech {

enum class SimMode { RealTime, FastForward };

class Simulation {
public:
    Simulation();
    ~Simulation();

    // design == nullptr uses the default walker (RobotDesign::buildDefault).
    // cfg == nullptr uses the defaults (population 150, 7 s episodes); a given
    // cfg is used as-is. Set the terrain via runner().setTerrain() before init.
    bool init(int width, int height, bool headless, const EvolutionConfig* cfg = nullptr,
              const RobotDesign* design = nullptr);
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
    GeneticAlgorithm& ga() { return _runner.ga(); }
    SimulationRunner& runner() { return _runner; }
    const SimulationRunner& runner() const { return _runner; }

private:
    SimMode _mode = SimMode::RealTime;

    Renderer _renderer;
    SimulationRunner _runner;
    EvolutionConfig _config;
    bool _headless = false;
    double _camX = 0.0, _camY = 1.0;  // real-time follow camera

    void stepRealTime(double dt);
};

}  // namespace mech
