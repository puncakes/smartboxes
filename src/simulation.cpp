#include "simulation.h"
#include "mech_math.h"
#include <iostream>
#include <algorithm>
#include <cmath>

namespace mech {

namespace {
constexpr double kGroundY = -0.6;
constexpr double kGroundW = 40.0;
constexpr double kGroundH = 1.0;
constexpr double kSpawnX  = 0.0;
constexpr double kSpawnY  = 1.0;
} // namespace

Simulation::Simulation() = default;
Simulation::~Simulation() { shutdown(); }

bool Simulation::init(int width, int height, bool headless) {
    _headless = headless;
    if (!headless && !_renderer.init(width, height, "NeuralMech CPP - NEAT Robot Evolution"))
        return false;

    _world.gravity = Vec2(0, -9.81);
    _world.timeStep = 1.0 / 60.0;

    auto ground = std::make_unique<Body>(0.0);
    ground->shape = Body::Box;
    ground->width = kGroundW; ground->height = kGroundH;
    ground->position = Vec2(0.0, kGroundY);
    ground->isStatic = true;
    ground->friction = 0.95;
    ground->restitution = 0.0;
    _world.addBody(std::move(ground));

    NEATGenome seed(_inputCount, _outputCount);
    GeneticAlgorithmParams params;
    params.populationSize = _popSize;
    params.mutationChance = 0.15;
    params.percentBreeding = 0.3;
    params.breedingPoolPercentage = 0.5;
    params.elitism = true;
    _ga.initialize(seed, params);
    createPopulation();

#if defined(__APPLE__)
    _gpuReady = false;
#else
    _gpuReady = _gpuEval.init(_popSize, _inputCount, _outputCount, 1024);
#endif
    return true;
}

void Simulation::shutdown() {
    if (!_headless) _renderer.shutdown();
}

// ---------------------------------------------------------------------------
// Population helpers — single source of truth for spawning and evolving.
// ---------------------------------------------------------------------------

void Simulation::createPopulation() {
    _world.clearDynamic();
    _robots.clear();
    _robots.reserve(_popSize);
    for (int i = 0; i < _popSize; ++i) {
        Robot robot(_inputCount, _outputCount);
        robot.network() = _ga.genomes()[i];
        robot.buildDefault(_world, kSpawnX, kSpawnY, i);
        _robots.push_back(std::move(robot));
    }
}

void Simulation::resetRobot(Robot& robot, double x) {
    int oid = -1;
    if (!robot.bodyIdList().empty())
        if (auto* b = robot.bodyById(robot.bodyIdList()[0])) oid = b->ownerId;
    robot.buildDefault(_world, x, 4.0, oid);
    robot.setFitness(0.0);
}

void Simulation::copyFitnessToGa() {
    auto& gList = _ga.genomes();
    for (int i = 0; i < _popSize && i < (int)gList.size(); ++i)
        gList[i].setFitness(_robots[i].fitness());
}

void Simulation::rebuildFromGa() {
    _world.clearDynamic();
    _robots.clear();
    _robots.reserve(_popSize);
    for (int i = 0; i < _popSize; ++i) {
        Robot robot(_inputCount, _outputCount);
        if (i < (int)_ga.genomes().size()) robot.network() = _ga.genomes()[i];
        robot.buildDefault(_world, kSpawnX, kSpawnY, i);
        _robots.push_back(std::move(robot));
    }
}

void Simulation::evolveGeneration() {
    for (auto& r : _robots) r.finalizeScore();
    copyFitnessToGa();
    _ga.nextGeneration();
    rebuildFromGa();
    _generationTime = 0.0;
}

// ---------------------------------------------------------------------------
// Per-frame stepping
// ---------------------------------------------------------------------------

void Simulation::stepRealTime(double dt) {
    _generationTime += dt;
    if (_generationTime < _maxGenerationTime) {
        for (auto& robot : _robots) {
            auto inputs = robot.getInputs();
            auto outputs = robot.network().compute(inputs);
            robot.applyOutputs(outputs);
            robot.updateScore();
        }
        _world.step();
    } else {
        evolveGeneration();
    }
}

void Simulation::renderRealTime() {
    _renderer.beginFrame();
    _renderer.drawBox(Vec2(0, kGroundY), 0.0, kGroundW, kGroundH, 0.3, 0.4, 0.5, 1.0);
    _renderer.drawGroundMarkers(kGroundY + kGroundH * 0.5, -20.0, 20.0);

    for (auto& robot : _robots) {
        const double intensity = 0.4 + std::min(robot.fitness() * 0.01, 0.6);
        for (uint32_t id : robot.bodyIdList()) {
            if (auto* body = robot.bodyById(id)) {
                const bool isChest = (id == robot.chestId());
                const double r = isChest ? 0.4 : 0.6;
                const double g = isChest ? intensity : 0.6;
                const double bb = isChest ? 0.4 : 0.6;
                _renderer.drawBox(body->position, body->angle, body->width, body->height, r, g, bb, 1.0);
            }
        }
    }

    // Follow-camera inset on the best robot.
    const Robot* bestRobot = nullptr;
    double bestFit = -1.0;
    for (auto& r : _robots)
        if (r.fitness() > bestFit) { bestFit = r.fitness(); bestRobot = &r; }

    if (bestRobot) {
        if (auto* chest = bestRobot->bodyById(bestRobot->chestId())) {
            const int vpW = _renderer.width() * 3 / 10;
            const int vpH = _renderer.height() * 3 / 10;
            const int vpX = _renderer.width() - vpW - 10;
            const int vpY = 10;
            constexpr double halfSize = 4.0;
            const double cx = chest->position.x, cy = chest->position.y;

            _renderer.pushSubViewport(vpX, vpY, vpW, vpH,
                                      cx - halfSize, cx + halfSize,
                                      cy - halfSize, cy + halfSize);
            _renderer.drawBox(Vec2(0, kGroundY), 0.0, kGroundW, kGroundH, 0.2, 0.25, 0.35, 1.0);
            _renderer.drawGroundMarkers(kGroundY + kGroundH * 0.5, cx - halfSize, cx + halfSize);

            const double intensity = 0.4 + std::min(bestFit * 0.01, 0.6);
            for (uint32_t id : bestRobot->bodyIdList()) {
                if (auto* body = bestRobot->bodyById(id)) {
                    const bool isChest = (id == bestRobot->chestId());
                    const double r = isChest ? 1.0 : 0.6;
                    const double g = isChest ? intensity : 0.6;
                    const double bb = isChest ? 1.0 : 0.6;
                    _renderer.drawBox(body->position, body->angle, body->width, body->height, r, g, bb, 1.0);
                }
            }
            _renderer.popSubViewport();
        }
    }

    _renderer.endFrame();
}

void Simulation::runRealTimeFrame() {
    stepRealTime(_world.timeStep);
    if (!_headless) renderRealTime();
}

void Simulation::runGpuTraining(int generations) {
    for (int g = 0; g < generations; ++g) {
        trainGenerationGpu();
        if (!_headless && g % 10 == 0) { _renderer.beginFrame(); _renderer.endFrame(); }
    }
}

void Simulation::trainGenerationGpu() {
    if (!_gpuReady) {
        for (int sub = 0; sub < 60 * 20; ++sub) stepRealTime(_world.timeStep);
        return;
    }

    double acc = 0.0;
    while (acc < _maxGenerationTime) {
        std::vector<const NEATGenome*> genomes;
        genomes.reserve(_popSize);
        std::vector<std::vector<double>> allInputs(_popSize);
        for (int i = 0; i < _popSize; ++i) {
            genomes.push_back(&_robots[i].network());
            allInputs[i] = _robots[i].getInputs();
        }
        std::vector<std::vector<double>> allOutputs;
        _gpuEval.evaluate(genomes, allInputs, allOutputs);

        for (int i = 0; i < _popSize; ++i) {
            _robots[i].applyOutputs(allOutputs[i]);
            _robots[i].updateScore();
        }
        _world.step();
        acc += _world.timeStep;
    }
    evolveGeneration();
}

void Simulation::toggleMode() {
    _mode = (_mode == SimMode::RealTime) ? SimMode::GpuTrain : SimMode::RealTime;
}

} // namespace mech
