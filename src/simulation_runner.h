#pragma once

#include "physics.h"
#include "robot/robot.h"
#include "editor/robot_design.h"
#include "neat/genetic_algorithm.h"
#include "mech_math.h"
#include <vector>
#include <memory>

namespace mech {

// Unified config for both main simulation and editor.
// Mirrors Editor::SimParams and Simulation's hardcoded params.
struct EvolutionConfig {
    int population = 150;
    double duration = 7.0;
    double timeStep = 1.0 / 60.0;
    Vec2 gravity = Vec2(0, -9.81);
    double mutationChance = 0.15;
    double percentBreeding = 0.3;
    double breedingPoolPercentage = 0.5;
    bool elitism = true;
    int generations = 0;        // 0 = run forever
    bool useSineBlend = false;  // for editor single-robot demo (blends sine wave into outputs)
};

// Single unified runner that encapsulates "starting the simulation".
// Used by both Simulation (program start / headless) and Editor
// so ground creation, GA init, robot spawning and evolution are not duplicated.
class SimulationRunner {
public:
    SimulationRunner() = default;
    ~SimulationRunner() = default;

    // Start modes - the unified entry points that replace Simulation::createPopulation
    // and Editor::startSimulation / startPopulationSimulation.
    void startSingle(PhysicsWorld& world, const RobotDesign& design, const EvolutionConfig& cfg);
    void startPopulation(PhysicsWorld& world, const RobotDesign& design, const EvolutionConfig& cfg);

    // Convenience for main simulation that historically used buildDefault()
    // (equivalent to passing a default-constructed RobotDesign).
    void startDefaultPopulation(PhysicsWorld& world, const EvolutionConfig& cfg);

    void stop(PhysicsWorld& world);
    void reset(PhysicsWorld& world); // restart with same design/config/mode

    // Step one dt; returns true if still running, false if auto-stopped at generation limit.
    // For population mode this handles NEAT evaluation + evolution timing.
    // For single mode this handles single-robot sine-blended stepping.
    bool step(PhysicsWorld& world, double dt);
    bool stepWithInput(PhysicsWorld& world, double dt, bool wPressed);

    // Fast batch for headless training (no rendering)
    void runGenerations(PhysicsWorld& world, int count);

    bool isRunning() const { return _running; }
    bool isPopulationMode() const { return _isPopulation; }
    int generation() const { return _generation; }
    double genTime() const { return _genTime; }
    double totalTime() const { return _totalTime; }
    const EvolutionConfig& config() const { return _config; }
    EvolutionConfig& config() { return _config; }

    GeneticAlgorithm& ga() { return _ga; }
    const GeneticAlgorithm& ga() const { return _ga; }

    std::vector<Robot>& population() { return _population; }
    const std::vector<Robot>& population() const { return _population; }

    Robot* singleRobot() { return _singleRobot.get(); }
    const Robot* singleRobot() const { return _singleRobot.get(); }

    // Ground helper - shared by both callers
    static void ensureGround(PhysicsWorld& world);

private:
    bool _running = false;
    bool _isPopulation = false;
    EvolutionConfig _config;
    RobotDesign _design; // copy for reset/rebuild
    int _inputCount = 20;
    int _outputCount = 4;

    GeneticAlgorithm _ga;
    std::unique_ptr<Robot> _singleRobot;
    std::vector<Robot> _population;

    double _totalTime = 0.0;
    double _genTime = 0.0;
    int _generation = 0;

    void clearWorldDynamics(PhysicsWorld& world);
    void createSingle(PhysicsWorld& world);
    void createPopulation(PhysicsWorld& world);
    void evolvePopulation(PhysicsWorld& world);
    void rebuildFromGa(PhysicsWorld& world);
    void computeCountsFromDesign();
};

} // namespace mech
