#pragma once

#include "physics.h"
#include "neat/genetic_algorithm.h"
#include "robot/robot.h"
#include "render/renderer.h"
#include "neat/nn_gpu.h"
#include <vector>

namespace mech {

enum class SimMode { RealTime, GpuTrain };

class Simulation {
public:
    Simulation();
    ~Simulation();

    bool init(int width, int height, bool headless);
    void shutdown();

    void runRealTimeFrame();
    void runGpuTraining(int generations);
    void toggleMode();

    // Exposed for the interactive loop in main.cpp
    void trainGenerationGpu();
    void renderRealTime();

    SimMode mode() const { return _mode; }
    Renderer& renderer() { return _renderer; }
    PhysicsWorld& physics() { return _world; }
    GeneticAlgorithm& ga() { return _ga; }

private:
    SimMode _mode = SimMode::RealTime;

    PhysicsWorld _world;
    Renderer _renderer;
    GeneticAlgorithm _ga;

    std::vector<Robot> _robots;
    int _popSize = 150;
    double _generationTime = 0.0;
    double _maxGenerationTime = 7.0;
    int _inputCount = 20;
    int _outputCount = 4;
    bool _headless = false;

    GpuNeuralEvaluator _gpuEval;
    bool _gpuReady = false;

    void createPopulation();
    void resetRobot(Robot& robot, double x);
    void copyFitnessToGa();
    void rebuildFromGa();
    void evolveGeneration();
    void stepRealTime(double dt);
};

} // namespace mech
