#pragma once

#include "physics/physics.h"
#include "robot/robot.h"
#include "robot/robot_design.h"
#include "evolution/evolution_config.h"
#include "evolution/i_evolution_strategy.h"
#include "evolution/neat/genetic_algorithm.h"
#include "evolution/network_io.h"
#include "mech_math.h"
#include "terrain/terrain.h"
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

    // Watch a single network drive the design with no evolution. Loops every
    // cfg.duration seconds. isRunning() is true; stop() ends it.
    void startPlayback(const RobotDesign& design, const EvolutionConfig& cfg,
                       std::unique_ptr<INetwork> net);
    bool isPlayback() const { return _playback; }

    // Saved network used to seed the next startPopulation() (kept across
    // stop/reset until cleared). The strategy is switched to match the file.
    void setSeedNetwork(std::unique_ptr<INetwork> net, const NetworkFileInfo& info);
    void clearSeedNetwork() { _seed.reset(); _seedInfo = NetworkFileInfo(); }
    bool hasSeedNetwork() const { return (bool)_seed; }
    const INetwork* seedNetwork() const { return _seed.get(); }
    const NetworkFileInfo& seedInfo() const { return _seedInfo; }

    // Writes the best-ever network of the current/last run (kept after stop()).
    bool saveChampion(const std::string& path, std::string* err = nullptr) const;
    // Metadata saveChampion writes (fitness, generation, controller role/layout).
    NetworkFileInfo championInfo() const;

    // Which network of the design evolves (designs with subsystems / skills);
    // every other network is frozen and loaded from its file. Used by the next
    // start; main Single (the default) is the classic single network.
    void setTrainTarget(const TrainTarget& t) { _target = t; }
    const TrainTarget& trainTarget() const { return _target; }
    // Why the last start failed (missing or mismatched frozen network...).
    const std::string& lastError() const { return _lastError; }
    const std::shared_ptr<const BrainTemplate>& brainTemplate() const { return _brainTpl; }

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

    // Best-ever network captured at the end of each generation. Kept after stop()
    // so it can still be saved; cleared when a new run starts.
    const INetwork* champion() const { return _champion.get(); }
    double championFitness() const { return _championFitness; }
    int championGeneration() const { return _championGen; }
    int championVersion() const { return _championVersion; }
    // Procedural runs: champion is picked by mean fitness on fixed validation
    // terrains (lastValidation is the most recent generation-best score).
    bool usesValidation() const { return _config.env.procedural; }
    double lastValidation() const { return _lastValidation; }
    double currentDifficulty() const { return _difficulty; }

    // Fitness of `net` driving the design for one full episode on `terrain`,
    // simulated in `world` (its contents are replaced). Worlds must be created
    // on one thread (Box2D's world table), but distinct worlds may run in parallel.
    double evaluateOn(PhysicsWorld& world, const INetwork& net, const TerrainDesign& terrain) const;

    const RobotDesign& design() const { return _design; }
    int inputCount() const { return _inputCount; }
    int outputCount() const { return _outputCount; }

    // Terrain every world is built on. While running, a new terrain takes
    // effect at the next generation boundary (robots are respawned on it).
    void setTerrain(const TerrainDesign& terrain);
    const TerrainDesign& terrain() const { return _terrain; }
    int terrainVersion() const { return _terrainVersion; }

private:
    bool _running = false;
    EvolutionConfig _config;
    RobotDesign _design; // copy for reset/rebuild
    int _inputCount = 20;
    int _outputCount = 4;
    TrainTarget _target;
    std::shared_ptr<const BrainTemplate> _brainTpl;
    std::string _lastError;

    TerrainDesign _terrain = TerrainDesign::flatDefault();
    std::unique_ptr<TerrainDesign> _pendingTerrain;
    int _terrainVersion = 0;
    std::vector<int> _worldTerrainVer; // terrain version instantiated in each world

    std::vector<std::unique_ptr<PhysicsWorld>> _worlds;
    std::vector<size_t> _worldBegin; // world s holds robots [_worldBegin[s], _worldBegin[s+1])

    std::unique_ptr<IEvolutionStrategy> _strategy;
    std::vector<Robot> _population;

    double _totalTime = 0.0;
    double _genTime = 0.0;
    int _generation = 0;

    std::unique_ptr<INetwork> _seed;
    NetworkFileInfo _seedInfo;
    std::unique_ptr<INetwork> _playbackNet;
    bool _playback = false;

    std::unique_ptr<INetwork> _champion;
    double _championFitness = -1e100;
    int _championGen = -1;
    int _championVersion = 0;
    double _lastValidation = NAN;
    double _difficulty = 0.0;
    std::vector<TerrainDesign> _validationSet;
    std::vector<std::unique_ptr<PhysicsWorld>> _validationWorlds;

    // Procedural env: terrain for a generation / the validation set.
    TerrainDesign terrainForGeneration(int generation);
    void buildValidationSet();

    void resetWorlds(int count);
    void createPopulation();
    void evolvePopulation();
    void rebuildFromGa();
    void computeCountsFromDesign();
    bool prepareBrain(); // builds _brainTpl and the trainee counts; false = cannot start
    void rebuildPlayback();
    // controllers + physics step for every world, worlds in parallel.
    void stepWorlds();
    bool allScoringStopped() const;
};

} // namespace mech
