#pragma once

#include "physics.h"
#include "neat/neat_genome.h"
#include "neat/genetic_algorithm.h"
#include "robot/robot.h"
#include "render/renderer.h"
#include "neat/nn_gpu.h"
#include <vector>
#include <memory>

namespace mech {

enum class SimMode {
    RealTime,   // step simulation + render each frame (slow, visual)
    GpuTrain    // run many generations on GPU, headless-fast (can still render)
};

class Simulation {
public:
    Simulation();
    ~Simulation();

    bool init(int width, int height, bool headless);
    void shutdown();

    // Run one frame of real-time simulation (renders + steps physics)
    void runRealTimeFrame();

    // Run N generations of fast GPU training (no rendering or optional minimal render)
    void runGpuTraining(int generations);

    void toggleMode();

    // Public step/render helpers for the interactive loop
    void trainGenerationGpu();
    void renderRealTime();

    // Accessors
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
    int _popSize = 12;
    double _generationTime = 0.0;
    double _maxGenerationTime = 20.0; // seconds per generation in real-time
    int _inputCount = 20;
    int _outputCount = 4;

    bool _headless = false;

    // GPU training
    GpuNeuralEvaluator _gpuEval;
    bool _gpuReady = false;
    int _gpuGenerationsCompleted = 0;

    void createPopulation();
    void resetRobot(Robot& robot, double x);
    void stepRealTime(double dt);
};

} // namespace mech
