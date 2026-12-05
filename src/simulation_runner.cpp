#include "simulation_runner.h"
#include <iostream>
#include <algorithm>
#include <cmath>
#include <GLFW/glfw3.h> // for W key check in single mode (optional)

namespace mech {

void SimulationRunner::ensureGround(PhysicsWorld& world) {
    bool hasGround = false;
    for (auto& b : world.bodies) if (b->isStatic) { hasGround = true; break; }
    if (!hasGround) {
        auto ground = std::make_unique<Body>(0.0);
        ground->shape = Body::Box;
        ground->width = 40.0; ground->height = 1.0;
        ground->position = Vec2(0.0, -0.6);
        ground->isStatic = true;
        ground->friction = 0.95;
        ground->restitution = 0.0;
        world.addBody(std::move(ground));
    }
}

void SimulationRunner::clearWorldDynamics(PhysicsWorld& world) {
    world.clearDynamic();
    ensureGround(world);
}

void SimulationRunner::computeCountsFromDesign() {
    _inputCount = _design.inputCountNeeded();
    _outputCount = _design.outputCountNeeded();
    if (_inputCount < 4) _inputCount = 4;
    if (_outputCount < 1) _outputCount = 1;
    // For default design the above yields 20/4-like values; keep fixed for backward compat
    // if design is default walker the counts match Simulation's historical 20/4.
}

void SimulationRunner::createSingle(PhysicsWorld& world) {
    computeCountsFromDesign();
    _singleRobot = std::make_unique<Robot>(_inputCount, _outputCount);
    _singleRobot->buildFromDesignOffset(world, _design, Vec2(0, 0), 0);
}

void SimulationRunner::createPopulation(PhysicsWorld& world) {
    computeCountsFromDesign();

    NEATGenome seed(_inputCount, _outputCount);
    GeneticAlgorithmParams params;
    params.populationSize = _config.population;
    params.mutationChance = _config.mutationChance;
    params.percentBreeding = _config.percentBreeding;
    params.breedingPoolPercentage = _config.breedingPoolPercentage;
    params.elitism = _config.elitism;
    _ga.initialize(seed, params);

    _population.clear();
    _population.reserve(_config.population);
    for (int i = 0; i < _config.population; ++i) {
        Robot r(_inputCount, _outputCount);
        r.network() = _ga.genomes()[i].get();
        r.buildFromDesignOffset(world, _design, Vec2(0, 1), i);
        _population.push_back(std::move(r));
    }
}

void SimulationRunner::rebuildFromGa(PhysicsWorld& world) {
    clearWorldDynamics(world);
    _population.clear();
    _population.reserve(_config.population);
    for (int i = 0; i < _config.population; ++i) {
        Robot r(_inputCount, _outputCount);
        if (i < (int)_ga.genomes().size()) r.network() = _ga.genomes()[i].get();
        r.buildFromDesignOffset(world, _design, Vec2(0, 1), i);
        _population.push_back(std::move(r));
    }
}

void SimulationRunner::evolvePopulation(PhysicsWorld& world) {
    for (auto& r : _population) r.finalizeScore();
    auto gList = _ga.genomes();
    for (int i = 0; i < (int)_population.size() && i < (int)gList.size(); ++i)
        gList[i].get().setFitness(_population[i].fitness());
    _ga.nextGeneration();
    rebuildFromGa(world);
    _genTime = 0.0;
    _generation++;
    std::cout << "Generation " << _generation
              << " best fitness " << (_ga.bestGenome() ? _ga.bestGenome()->fitness : 0) << "\n";
}

// ---------------------------------------------------------------------------
// Public start/stop/step
// ---------------------------------------------------------------------------

void SimulationRunner::startSingle(PhysicsWorld& world, const RobotDesign& design, const EvolutionConfig& cfg) {
    if (_running) stop(world);
    _config = cfg;
    _design = design;
    _isPopulation = false;
    _running = true;
    _totalTime = 0.0;
    _genTime = 0.0;
    _generation = 0;

    world.gravity = _config.gravity;
    world.timeStep = _config.timeStep;
    clearWorldDynamics(world);

    createSingle(world);
    std::cout << "Simulation started (single) with " << _design.parts.size() << " parts, "
              << _design.joints.size() << " joints, " << _design.thrusters.size() << " thrusters.\n";
}

void SimulationRunner::startPopulation(PhysicsWorld& world, const RobotDesign& design, const EvolutionConfig& cfg) {
    if (_running) stop(world);
    _config = cfg;
    _design = design;
    _isPopulation = true;
    _running = true;
    _totalTime = 0.0;
    _genTime = 0.0;
    _generation = 0;

    world.gravity = _config.gravity;
    world.timeStep = _config.timeStep;
    clearWorldDynamics(world);

    createPopulation(world);
    std::cout << "Population simulation started: pop=" << _config.population
              << " inputs=" << _inputCount << " outputs=" << _outputCount << "\n";
}

void SimulationRunner::startDefaultPopulation(PhysicsWorld& world, const EvolutionConfig& cfg) {
    RobotDesign def;
    def.buildDefault();
    // Historical Simulation used fixed 20/4; but default design yields similar counts
    // Keep cfg population etc. as passed
    startPopulation(world, def, cfg);
}

void SimulationRunner::stop(PhysicsWorld& world) {
    if (!_running) return;
    _running = false;
    _isPopulation = false;
    clearWorldDynamics(world);
    _singleRobot.reset();
    _population.clear();
    _genTime = 0.0;
    std::cout << "Simulation stopped, back to editing.\n";
}

void SimulationRunner::reset(PhysicsWorld& world) {
    if (!_running) return;
    bool wasPop = _isPopulation;
    EvolutionConfig savedCfg = _config;
    RobotDesign savedDesign = _design;
    stop(world);
    if (wasPop) startPopulation(world, savedDesign, savedCfg);
    else        startSingle(world, savedDesign, savedCfg);
}

bool SimulationRunner::step(PhysicsWorld& world, double dt) {
    return stepWithInput(world, dt, false);
}

bool SimulationRunner::stepWithInput(PhysicsWorld& world, double dt, bool wPressed) {
    if (!_running) return false;

    if (_isPopulation) {
        _totalTime += dt;
        _genTime += dt;
        if (_genTime < _config.duration) {
            for (auto& robot : _population) {
                auto inputs = robot.getInputs();
                auto outputs = robot.network().compute(inputs);
                robot.applyOutputs(outputs);
                robot.updateScore();
            }
            world.step();
        } else {
            evolvePopulation(world);
            if (_config.generations > 0 && _generation >= _config.generations) {
                std::cout << "Reached max generations (" << _config.generations << "), stopping.\n";
                stop(world);
                return false;
            }
        }
    } else {
        // Single robot - with optional sine blend for editor demo
        if (!_singleRobot) return false;
        auto inputs = _singleRobot->getInputs();
        auto outputs = _singleRobot->network().compute(inputs);

        if (_config.useSineBlend) {
            double t = _totalTime;
            for (size_t i = 0; i < outputs.size(); ++i) {
                double sine = std::sin(t * 1.8 + i * 1.1) * 0.8;
                outputs[i] = outputs[i] * 0.6 + sine * 0.7;
            }
            // W thrust boost (handled via wPressed flag from caller when available)
            if (wPressed) {
                for (size_t i = _design.joints.size(); i < outputs.size() && i < _design.joints.size() + _design.thrusters.size(); ++i)
                    outputs[i] += 1.0;
            }
        }

        _singleRobot->applyOutputs(outputs);
        _singleRobot->updateScore();
        world.step();
        _totalTime += dt;
    }
    return _running;
}

void SimulationRunner::runGenerations(PhysicsWorld& world, int count) {
    // Assumes startPopulation already called
    for (int g = 0; g < count; ++g) {
        // Fast CPU batch: run until next evolution without rendering
        double acc = 0.0;
        while (acc < _config.duration) {
            for (auto& robot : _population) {
                auto inputs = robot.getInputs();
                auto outputs = robot.network().compute(inputs);
                robot.applyOutputs(outputs);
                robot.updateScore();
            }
            world.step();
            acc += world.timeStep;
            _genTime += world.timeStep;
            _totalTime += world.timeStep;
        }
        evolvePopulation(world);
        if (_config.generations > 0 && _generation >= _config.generations) break;
        if (!_running) break;
    }
}

} // namespace mech
