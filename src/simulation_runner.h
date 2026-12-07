#pragma once

#include "physics.h"
#include "robot/robot.h"
#include "editor/robot_design.h"
#include "evolution/evolution_config.h"
#include "evolution/i_evolution_strategy.h"
#include "evolution/neat/genetic_algorithm.h"
#include "mech_math.h"
#include <vector>
#include <memory>

namespace mech {



// Single unified runner that encapsulates "starting the simulation".
// Used by both Simulation (program start / headless) and Editor
// so ground creation, GA init, robot spawning and evolution are not duplicated.
class SimulationRunner {
public:
    SimulationRunner() = default;
    ~SimulationRunner() = default;

    // Start evolving a population of the given design. The runner owns its
    // physics worlds (a population is spread over several).
    void startPopulation(const RobotDesign& design, const EvolutionConfig& cfg);

    void stop();
    void reset(); // restart with same design/config

    // Live edits; also applied to every world of a running simulation.
    void setGravity(Vec2 g);
    void setTimeStep(double dt);

    // Step one dt (evaluation + evolution timing); returns true if still running,
    // false if auto-stopped at generation limit.
    bool step(double dt);

    // Fast batch for headless training (no rendering)
    void runGenerations(int count);

    bool isRunning() const { return _running; }
    int generation() const { return _generation; }
    double genTime() const { return _genTime; }
    double totalTime() const { return _totalTime; }
    const EvolutionConfig& config() const { return _config; }
    EvolutionConfig& config() { return _config; }

    GeneticAlgorithm& ga();
    const GeneticAlgorithm& ga() const;

    IEvolutionStrategy* strategy() { return _strategy.get(); }
    const IEvolutionStrategy* strategy() const { return _strategy.get(); }

    std::vector<Robot>& population() { return _population; }
    const std::vector<Robot>& population() const { return _population; }

    // Best-ever network captured at the end of each generation.
    const INetwork* champion() const { return _champion.get(); }
    double championFitness() const { return _championFitness; }
    int championGeneration() const { return _championGen; }
    int championVersion() const { return _championVersion; }

    const RobotDesign& design() const { return _design; }
    int inputCount() const { return _inputCount; }
    int outputCount() const { return _outputCount; }

    // Ground helper - shared by both callers
    static void ensureGround(PhysicsWorld& world);

private:
    bool _running = false;
    EvolutionConfig _config;
    RobotDesign _design; // copy for reset/rebuild
    int _inputCount = 20;
    int _outputCount = 4;

    std::vector<std::unique_ptr<PhysicsWorld>> _worlds;
    std::vector<size_t> _worldBegin; // world s holds robots [_worldBegin[s], _worldBegin[s+1])

    std::unique_ptr<IEvolutionStrategy> _strategy;
    std::vector<Robot> _population;

    double _totalTime = 0.0;
    double _genTime = 0.0;
    int _generation = 0;

    std::unique_ptr<INetwork> _champion;
    double _championFitness = -1e100;
    int _championGen = -1;
    int _championVersion = 0;

    void resetWorlds(int count);
    void createPopulation();
    void evolvePopulation();
    void rebuildFromGa();
    void computeCountsFromDesign();
    // controllers + physics step for every world, worlds in parallel.
    void stepWorlds();
};

} // namespace mech
