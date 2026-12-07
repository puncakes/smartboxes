#include "simulation_runner.h"
#include "evolution/strategy_factory.h"
#include "evolution/neat/neat_strategy.h"
#include "evolution/openai_es/openai_es_strategy.h"
#include "util/thread_pool.h"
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

// ---------------------------------------------------------------------------
// Physics worlds
// ---------------------------------------------------------------------------

// Robots never collide with each other, so a population is spread over several
// independent worlds. This removes the O(N^2) broadphase work of N robots
// stacked in one spot and lets worlds be stepped in parallel.
// The world count depends only on the population size (never on the thread
// count), so results are identical for any --threads value.
static constexpr int kMaxWorlds = 64; // Box2D allows B2_MAX_WORLDS (128) in total

static int worldCountFor(size_t robots) {
    return (int)std::max<size_t>(1, std::min<size_t>(robots, kMaxWorlds));
}

void SimulationRunner::resetWorlds(int count) {
    if ((int)_worlds.size() != count) {
        _worlds.clear();
        for (int i = 0; i < count; ++i) _worlds.push_back(std::make_unique<PhysicsWorld>());
    }
    for (auto& w : _worlds) {
        w->clearDynamic();
        w->gravity = _config.gravity;
        w->timeStep = _config.timeStep;
        ensureGround(*w);
    }
}

void SimulationRunner::setGravity(Vec2 g) {
    _config.gravity = g;
    for (auto& w : _worlds) w->gravity = g;
}

void SimulationRunner::setTimeStep(double dt) {
    _config.timeStep = dt;
    for (auto& w : _worlds) w->timeStep = dt;
}

void SimulationRunner::computeCountsFromDesign() {
    _inputCount = _design.inputCountNeeded();
    _outputCount = _design.outputCountNeeded();
    if (_inputCount < 4) _inputCount = 4;
    if (_outputCount < 1) _outputCount = 1;
}

void SimulationRunner::createSingle() {
    computeCountsFromDesign();
    resetWorlds(1);
    _singleRobot = std::make_unique<Robot>(_inputCount, _outputCount);
    _singleRobot->setNetwork(std::make_unique<NeatNetworkAdapter>(_inputCount, _outputCount));
    _singleRobot->buildFromDesignOffset(*_worlds[0], _design, Vec2(0, 0), 0);
}

void SimulationRunner::createPopulation() {
    computeCountsFromDesign();

    _strategy = makeStrategy(_config.strategy);
    _strategy->initialize(_inputCount, _outputCount, _config);
    // Allow strategy to adjust population (e.g., mirrored ES needs even)
    _config.population = (int)_strategy->populationSize();
    rebuildFromGa();
}

// Robots are assigned to worlds in contiguous blocks:
// world s holds robots [s*N/K, (s+1)*N/K).
void SimulationRunner::rebuildFromGa() {
    if (!_strategy) return;
    const size_t n = _strategy->populationSize();
    const int k = worldCountFor(n);
    resetWorlds(k);
    _worldBegin.assign(k + 1, 0);
    for (int s = 0; s <= k; ++s) _worldBegin[s] = s * n / k;

    _population.clear();
    _population.reserve(n);
    for (int s = 0; s < k; ++s) {
        for (size_t i = _worldBegin[s]; i < _worldBegin[s + 1]; ++i) {
            Robot r(_inputCount, _outputCount);
            r.setNetwork(_strategy->networkAt(i).clone());
            r.buildFromDesignOffset(*_worlds[s], _design, Vec2(0, 0), (int)i);
            _population.push_back(std::move(r));
        }
    }
}

void SimulationRunner::evolvePopulation() {
    for (auto& r : _population) r.finalizeScore(_config.fitness);
    std::vector<double> fits;
    fits.reserve(_population.size());
    for (auto& r : _population) fits.push_back(r.fitness());
    // Capture the best-ever network before the strategy replaces the population.
    // _championGen uses the same numbering as generation() (the gen being evaluated).
    bool newChampion = false;
    for (auto& r : _population) {
        if (r.hasNetwork() && r.fitness() > _championFitness) {
            _championFitness = r.fitness();
            _champion = r.network().clone();
            _championGen = _generation;
            newChampion = true;
        }
    }
    if (newChampion) ++_championVersion;
    if (_strategy) _strategy->setFitnesses(fits);
    if (_strategy) _strategy->nextGeneration();
    rebuildFromGa();
    _genTime = 0.0;
    _generation++;
    double best = _strategy ? _strategy->bestFitness() : 0;
    std::cout << "Generation " << _generation
              << " [" << (_strategy ? _strategy->name() : "?") << "] best fitness " << best << "\n";
}

// ---------------------------------------------------------------------------
// Public start/stop/step
// ---------------------------------------------------------------------------

void SimulationRunner::startSingle(const RobotDesign& design, const EvolutionConfig& cfg) {
    if (_running) stop();
    _config = cfg;
    _design = design;
    _isPopulation = false;
    _running = true;
    _totalTime = 0.0;
    _genTime = 0.0;
    _generation = 0;

    createSingle();
    std::cout << "Simulation started (single) with " << _design.parts.size() << " parts, "
              << _design.joints.size() << " joints, " << _design.thrusters.size() << " thrusters.\n";
}

void SimulationRunner::startPopulation(const RobotDesign& design, const EvolutionConfig& cfg) {
    if (_running) stop();
    _config = cfg;
    _design = design;
    _isPopulation = true;
    _running = true;
    _totalTime = 0.0;
    _genTime = 0.0;
    _generation = 0;

    createPopulation();
    std::cout << "Population simulation started: pop=" << _config.population
              << " strategy=" << strategyName(_config.strategy)
              << " inputs=" << _inputCount << " outputs=" << _outputCount
              << " worlds=" << _worlds.size() << "\n";
}

void SimulationRunner::startDefaultPopulation(const EvolutionConfig& cfg) {
    RobotDesign def;
    def.buildDefault();
    startPopulation(def, cfg);
}

void SimulationRunner::stop() {
    if (!_running) return;
    _running = false;
    _isPopulation = false;
    // Robots hold pointers into the worlds: drop them first.
    _singleRobot.reset();
    _population.clear();
    _worlds.clear();
    _worldBegin.clear();
    _strategy.reset();
    _champion.reset();
    _championFitness = -1e100;
    _championGen = -1;
    ++_championVersion;
    _genTime = 0.0;
    std::cout << "Simulation stopped, back to editing.\n";
}

void SimulationRunner::reset() {
    if (!_running) return;
    bool wasPop = _isPopulation;
    EvolutionConfig savedCfg = _config;
    RobotDesign savedDesign = _design;
    stop();
    if (wasPop) startPopulation(savedDesign, savedCfg);
    else        startSingle(savedDesign, savedCfg);
}

// One parallel pass per step. Each world is independent: its robots read only
// their own mirrored Body state (refreshed by the previous step) and write only
// their own joints/thrusters/network/stats, then the world steps.
void SimulationRunner::stepWorlds() {
    const FitnessConfig& fitness = _config.fitness;
    ThreadPool::shared().parallelFor(_worlds.size(), 1, [&](size_t begin, size_t end) {
        for (size_t s = begin; s < end; ++s) {
            for (size_t i = _worldBegin[s]; i < _worldBegin[s + 1]; ++i) {
                Robot& robot = _population[i];
                auto outputs = robot.network().compute(robot.getInputs());
                robot.applyOutputs(outputs);
                robot.updateScore(fitness);
            }
            _worlds[s]->step();
        }
    });
}

bool SimulationRunner::step(double dt) {
    return stepWithInput(dt, false);
}

bool SimulationRunner::stepWithInput(double dt, bool wPressed) {
    if (!_running) return false;

    if (_isPopulation) {
        _totalTime += dt;
        _genTime += dt;
        if (_genTime < _config.duration) {
            stepWorlds();
        } else {
            evolvePopulation();
            if (_config.generations > 0 && _generation >= _config.generations) {
                std::cout << "Reached max generations (" << _config.generations << "), stopping.\n";
                stop();
                return false;
            }
        }
    } else {
        if (!_singleRobot) return false;
        auto inputs = _singleRobot->getInputs();
        auto outputs = _singleRobot->network().compute(inputs);

        if (_config.useSineBlend) {
            double t = _totalTime;
            for (size_t i = 0; i < outputs.size(); ++i) {
                double sine = std::sin(t * 1.8 + i * 1.1) * 0.8;
                outputs[i] = outputs[i] * 0.6 + sine * 0.7;
            }
            if (wPressed) {
                for (size_t i = _design.joints.size(); i < outputs.size() && i < _design.joints.size() + _design.thrusters.size(); ++i)
                    outputs[i] += 1.0;
            }
        }

        _singleRobot->applyOutputs(outputs);
        _singleRobot->updateScore(_config.fitness);
        _worlds[0]->step();
        _totalTime += dt;
    }
    return _running;
}

void SimulationRunner::runGenerations(int count) {
    for (int g = 0; g < count; ++g) {
        double acc = 0.0;
        while (acc < _config.duration) {
            stepWorlds();
            acc += _config.timeStep;
            _genTime += _config.timeStep;
            _totalTime += _config.timeStep;
        }
        evolvePopulation();
        if (_config.generations > 0 && _generation >= _config.generations) break;
        if (!_running) break;
    }
}

GeneticAlgorithm& SimulationRunner::ga() {
    auto* neat = dynamic_cast<NeatStrategy*>(_strategy.get());
    static GeneticAlgorithm dummy;
    if (neat) return neat->ga();
    return dummy;
}
const GeneticAlgorithm& SimulationRunner::ga() const {
    auto* neat = dynamic_cast<const NeatStrategy*>(_strategy.get());
    static GeneticAlgorithm dummy;
    if (neat) return neat->ga();
    return dummy;
}

} // namespace mech
