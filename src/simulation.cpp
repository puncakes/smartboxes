#include "simulation.h"
#include "mech_math.h"
#include <iostream>
#include <algorithm>
#include <cmath>

namespace mech {

Simulation::Simulation() = default;
Simulation::~Simulation() { shutdown(); }

bool Simulation::init(int width, int height, bool headless) {
    _headless = headless;

    if (!headless) {
        if (!_renderer.init(width, height, "NeuralMech CPP - NEAT Robot Evolution")) {
            return false;
        }
    }

    // setup physics world
    _world.gravity = Vec2(0, -9.81);
    _world.timeStep = 1.0 / 60.0;

    // static ground body so robots land and stay visible
    auto ground = std::make_unique<Body>(0.0);
    ground->shape = Body::Box;
    ground->width = 40.0;
    ground->height = 1.0;
    ground->position = Vec2(0.0, -0.6);
    ground->isStatic = true;
    ground->friction = 0.95;
    ground->restitution = 0.0;
    _world.addBody(std::move(ground));

    // seed network topology
    NEATGenome seed(_inputCount, _outputCount);

    GeneticAlgorithmParams params;
    params.populationSize = _popSize;
    params.mutationChance = 0.15;
    params.percentBreeding = 0.3;
    params.breedingPoolPercentage = 0.5;
    params.elitism = true;

    _ga.initialize(seed, params);
    createPopulation();

    // init GPU evaluator (only available on platforms with compute shaders)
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

void Simulation::createPopulation() {
    _world.clearDynamic();
    _robots.clear();
    // all robots now spawn at the same position so they experience identical
    // initial conditions; collision filtering (Body::ownerId) prevents them
    // from colliding with each other
    const double spawnX = 0.0;
    const double spawnY = 1.0;
    for (int i = 0; i < _popSize; i++) {
        Robot robot(_inputCount, _outputCount);
        robot.network() = _ga.genomes()[i];
        robot.buildDefault(_world, spawnX, spawnY, i);
        _robots.push_back(std::move(robot));
    }
}

void Simulation::resetRobot(Robot& robot, double x) {
    // rebuild robot at new x — preserve ownerId if possible
    int oid = -1;
    if (!robot.bodyIdList().empty()) {
        if (auto* b = robot.bodyById(robot.bodyIdList()[0])) oid = b->ownerId;
    }
    robot.buildDefault(_world, x, 4.0, oid);
    robot.setFitness(0.0);
}

void Simulation::stepRealTime(double dt) {
    _generationTime += dt;

    if (_generationTime < _maxGenerationTime) {
        // gather inputs + compute networks + act
        for (auto& robot : _robots) {
            auto inputs = robot.getInputs();
            auto outputs = robot.network().compute(inputs);
            robot.applyOutputs(outputs);
            robot.updateScore();
        }
        _world.step();
        } else {
        // generation over: finalize scores + evolve
        for (auto& robot : _robots) {
            robot.finalizeScore();
        }

        // Copy robot fitness back to GA genomes before evolving
        auto& gList = _ga.genomes();
        for (int i = 0; i < _popSize && i < (int)gList.size(); i++) {
            gList[i].setFitness(_robots[i].fitness());
        }

        _ga.nextGeneration();

        // rebuild robots with new genomes — clear old physics bodies first
        _world.clearDynamic();
        _robots.clear();
        const double spawnX = 0.0;
        const double spawnY = 1.0;
        for (int i = 0; i < _popSize; i++) {
            Robot robot(_inputCount, _outputCount);
            if (i < (int)_ga.genomes().size())
                robot.network() = _ga.genomes()[i];
            robot.buildDefault(_world, spawnX, spawnY, i);
            _robots.push_back(std::move(robot));
        }

        _generationTime = 0.0;
    }
}

void Simulation::renderRealTime() {
    _renderer.beginFrame();

    // draw ground — height 1.0 matches physics ground body (40×1 at y -0.6)
    _renderer.drawBox(Vec2(0, -0.6), 0.0, 40.0, 1.0, 0.3, 0.4, 0.5, 1.0);
    // measurement ticks so motion is readable (minor every 1 m, major every 5 m, origin gold)
    {
        const double groundTopY = -0.6 + 0.5; // centre.y + half-height
        _renderer.drawGroundMarkers(groundTopY, -20.0, 20.0);
    }

    // draw robots (all bodies: chest + legs)
    for (auto& robot : _robots) {
        double fitness = robot.fitness();
        double intensity = 0.4 + std::min(fitness * 0.01, 0.6);
        for (uint32_t id : robot.bodyIdList()) {
            if (auto* body = robot.bodyById(id)) {
                // chest body gets a tint by fitness; legs are neutral gray
                bool isChest = (id == robot.chestId());
                double r = isChest ? 0.4 : 0.6;
                double g = isChest ? intensity : 0.6;
                double bb = isChest ? 0.4 : 0.6;
                _renderer.drawBox(body->position, body->angle, body->width, body->height, r, g, bb, 1.0);
            }
        }
    }

    // ---- follow-camera viewport on the best robot ----
    // find best robot by fitness
    const Robot* bestRobot = nullptr;
    double bestFit = -1.0;
    for (auto& r : _robots) {
        if (r.fitness() > bestFit) {
            bestFit = r.fitness();
            bestRobot = &r;
        }
    }

    if (bestRobot) {
        auto* chest = bestRobot->bodyById(bestRobot->chestId());
        if (chest) {
            // corner viewport: top-right of screen, ~30% of width/height
            int vpW = _renderer.width() * 3 / 10;
            int vpH = _renderer.height() * 3 / 10;
            int vpX = _renderer.width() - vpW - 10;
            int vpY = 10;

            // zoomed window around the chest: +/- 4 units, centered on robot
            double cx = chest->position.x;
            double cy = chest->position.y;
            double halfSize = 4.0;

            _renderer.pushSubViewport(vpX, vpY, vpW, vpH,
                                      cx - halfSize, cx + halfSize,
                                      cy - halfSize, cy + halfSize);

            // re-draw ground inside viewport for context
            _renderer.drawBox(Vec2(0, -0.6), 0.0, 40.0, 1.0, 0.2, 0.25, 0.35, 1.0);
            // ticks clipped to the viewport's visible ground range
            {
                const double groundTopY = -0.6 + 0.5;
                _renderer.drawGroundMarkers(groundTopY, cx - halfSize, cx + halfSize);
            }

            // draw only the best robot (highlighted)
            double intensity = 0.4 + std::min(bestFit * 0.01, 0.6);
            for (uint32_t id : bestRobot->bodyIdList()) {
                if (auto* body = bestRobot->bodyById(id)) {
                    bool isChest = (id == bestRobot->chestId());
                    double r = isChest ? 1.0 : 0.6;
                    double g = isChest ? intensity : 0.6;
                    double bb = isChest ? 1.0 : 0.6;
                    _renderer.drawBox(body->position, body->angle, body->width, body->height, r, g, bb, 1.0);
                }
            }

            _renderer.popSubViewport();
        }
    }

    // UI text
    char buf[256];
    snprintf(buf, sizeof(buf), "Mode: %s | Generation fitness best: %.2f",
             _mode == SimMode::RealTime ? "REALTIME" : "GPU TRAIN",
             _ga.bestGenome() ? _ga.bestGenome()->fitness : 0.0);

    // note: drawText removed (needs GLUT). Skip text rendering for minimal deps.
    (void)buf;

    _renderer.endFrame();
}

void Simulation::runRealTimeFrame() {
    double dt = _world.timeStep;
    stepRealTime(dt);
    if (!_headless) renderRealTime();
}

void Simulation::runGpuTraining(int generations) {
    // Fast headless training on GPU. One call to trainGenerationGpu() == one full generation.
    for (int g = 0; g < generations; g++) {
        trainGenerationGpu();
        if (!_headless && g % 10 == 0) {
            _renderer.beginFrame();
            _renderer.endFrame();
        }
    }
}

void Simulation::trainGenerationGpu() {
    if (!_gpuReady) {
        // fall back to CPU step for a generation
        for (int sub = 0; sub < 60 * 20; sub++) stepRealTime(_world.timeStep);
        return;
    }

    // Run a full generation's worth of physics steps
    double acc = 0.0;
    while (acc < _maxGenerationTime) {
        // Collect inputs & run all robots through GPU (CPU fallback on macOS)
        std::vector<const NEATGenome*> genomes;
        std::vector<std::vector<double>> allInputs(_popSize);
        for (int i = 0; i < _popSize; i++) {
            genomes.push_back(&_robots[i].network());
            allInputs[i] = _robots[i].getInputs();
        }

        std::vector<std::vector<double>> allOutputs;
        _gpuEval.evaluate(genomes, allInputs, allOutputs);

        for (int i = 0; i < _popSize; i++) {
            _robots[i].applyOutputs(allOutputs[i]);
            _robots[i].updateScore();
        }
        _world.step();
        acc += _world.timeStep;
    }

    // Generation over: finalize scores + evolve
    for (auto& r : _robots) r.finalizeScore();

    // Copy robot fitness back to GA genomes
    auto& gList = _ga.genomes();
    for (int i = 0; i < _popSize && i < (int)gList.size(); i++) {
        gList[i].setFitness(_robots[i].fitness());
    }

    _ga.nextGeneration();

    _world.clearDynamic();
    _robots.clear();
    const double spawnX = 0.0;
    const double spawnY = 1.0;
    for (int i = 0; i < _popSize; i++) {
        Robot r(_inputCount, _outputCount);
        if (i < (int)_ga.genomes().size()) r.network() = _ga.genomes()[i];
        r.buildDefault(_world, spawnX, spawnY, i);
        _robots.push_back(std::move(r));
    }
}

void Simulation::toggleMode() {
    _mode = (_mode == SimMode::RealTime) ? SimMode::GpuTrain : SimMode::RealTime;
}

} // namespace mech
