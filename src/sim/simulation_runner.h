#pragma once

#include "physics/physics.h"
#include "robot/robot.h"
#include "robot/robot_design.h"
#include "evolution/evolution_config.h"
#include "evolution/i_evolution_strategy.h"
#include "evolution/network_io.h"
#include "mech_math.h"
#include "terrain/terrain.h"
#include <vector>
#include <memory>

namespace mech {

// Per-generation result (evolvePopulation), for progress graphs.
struct GenStats {
    int generation = 0;  // the generation evaluated
    double best = 0.0, mean = 0.0;
    double champion = 0.0;  // best-ever (validated on procedural runs)
};

// The most help a player gave during an attempt: none, assists only, or piloting with test keys.
enum class AttemptHelp { None, Assisted, Piloted };
const char* attemptHelpName(AttemptHelp h);  // "none", "assisted", "piloted"

// How a judged attempt at a level ended (SimulationRunner::startAttempt).
struct AttemptResult {
    bool finished = false;  // false while the attempt is still running
    LevelProgress::Outcome outcome = LevelProgress::Outcome::Running;
    LevelProgress::LoseReason reason = LevelProgress::LoseReason::None;
    double time = 0.0;  // level time when it ended
    int objectivesDone = 0, objectivesRequired = 0;
    int items = 0, itemsTotal = 0;
    int enemies = 0, enemiesTotal = 0;  // destroyed / on the level
    int events = 0, eventsTotal = 0;  // scripted events that fired / the level has
    int cues = 0;  // presentation actions (camera, dialog, story actors) that came due
    int crates = 0, cratesTotal = 0;  // still intact / on the level
    double hull = 1.0;  // the chest's health at the end
    int bonusDone = 0, bonusTotal = 0;  // optional objectives
    AttemptHelp help = AttemptHelp::None;  // the most help the player gave
    int assistsUsed = 0;
    double parTime = 0.0;  // the level's (0 = none)
    uint64_t seed = 0;  // of the level's per-attempt variation
    // 0 when lost. Won: 1 + unaided() + mastery().
    int stars = 0;
    bool won() const { return finished && outcome == LevelProgress::Outcome::Won; }
    bool unaided() const { return help == AttemptHelp::None; }  // no assist spent, no test key pressed
    // Everything the level asks beyond winning: every bonus objective and the par time, where it has them.
    bool mastery() const { return bonusDone >= bonusTotal && (parTime <= 0.0 || time <= parTime + 1e-9); }
    // "WON time=12.3 objectives=2/2 items=3/3 stars=3 help=none", "LOST(hazard) ...". On a level
    // with enemies " enemies=2/3 hull=0.85" follows.
    std::string summary() const;
};

// One assist the player spent (in order; enough to play an attempt back).
struct AssistEvent {
    double time = 0.0;  // attempt time
    LevelAssist::Type type = LevelAssist::Type::Waypoint;
    Vec2 pos;  // waypoint / air strike position
};

// Single unified runner that encapsulates "starting the simulation".
// Used by both Simulation (program start / headless) and Editor
// so ground creation, GA init, robot spawning and evolution are not duplicated.
class SimulationRunner {
public:
    SimulationRunner() = default;
    ~SimulationRunner() = default;
    // Movable: the editor swaps a training session's runner into its main view
    // (robots point into heap-owned worlds, never back at the runner).
    SimulationRunner(SimulationRunner&&) = default;
    SimulationRunner& operator=(SimulationRunner&&) = default;

    // Most physics worlds the population is spread over (Box2D allows 128 in
    // total, shared by every runner of the process). Used by the next start.
    void setWorldCap(int cap) { _worldCap = cap; }
    int worldCap() const { return _worldCap; }
    // Worlds the next start needs at most (population worlds + validation worlds).
    int worldsNeeded(const EvolutionConfig& cfg) const;
    // Quiet runners (background training sessions) print nothing.
    void setQuiet(bool q) { _quiet = q; }
    // Exchange saved seed networks (the seed stays with the editor's main view).
    void swapSeed(SimulationRunner& other) {
        std::swap(_seed, other._seed);
        std::swap(_seedInfo, other._seedInfo);
    }
    // best / mean / champion of every generation evaluated so far (cleared on start).
    const std::vector<GenStats>& history() const { return _history; }

    // Start evolving a population of the given design. The runner owns its
    // physics worlds (a population is spread over several).
    void startPopulation(const RobotDesign& design, const EvolutionConfig& cfg);

    // Watch a single network drive the design with no evolution. Loops every
    // cfg.duration seconds. isRunning() is true; stop() ends it.
    void startPlayback(const RobotDesign& design, const EvolutionConfig& cfg, std::unique_ptr<INetwork> net);
    bool isPlayback() const { return _playback; }

    // Test drive: one robot, every network frozen (BrainTemplate::buildTest),
    // driven by manual overrides (hotkeys). Never loops or evolves; reset()
    // respawns. isPlayback() is true as well.
    void startTest(const RobotDesign& design, const EvolutionConfig& cfg);
    bool isTest() const { return _test; }
    // Test drive: reload the networks after the design's test keys / defaults
    // changed, without respawning the robot. False (lastError) keeps the old ones.
    bool refreshTest(const RobotDesign& design);
    // Per controller (indexed like brainTemplate()->ctrls); applied at once and after respawns.
    void setManualOverrides(const std::vector<RobotBrain::Override>& o);

    // Judged attempt at the runner's terrain, which must have a required objective: one robot,
    // every network frozen as in a test drive (isTest() is true as well, and manual overrides
    // work: the caller decides whether the level's control mode allows keys). Nothing is trained.
    // Ends when the robot wins or loses, or as a timeout after cfg.duration seconds on a level
    // without a time limit of its own; the world then stands still until reset() or stop().
    // Not running afterwards = it could not start (lastError).
    // `seed` picks the level's per-attempt variation (TerrainDesign::varyLevel; terrain() is the
    // varied level until stop()); reset() tries again with the next seed.
    void startAttempt(const RobotDesign& design, const EvolutionConfig& cfg, uint64_t seed = 1);
    bool isAttempt() const { return _attempt; }
    const AttemptResult& attemptResult() const { return _attemptResult; }
    // Assists of a running attempt (the level's LevelData::assists, unless its control is
    // autonomous). useAssist spends one: false (lastError) when the level has none left. `pos` is
    // the waypoint. Recover rebuilds the robot at its last checkpoint and keeps its progress.
    int assistsLeft(LevelAssist::Type type) const;
    bool useAssist(LevelAssist::Type type, Vec2 pos = Vec2());
    const std::vector<AssistEvent>& assistLog() const { return _assistLog; }
    // The player drove the robot with a test key (costs the "unaided" star).
    void noteAttemptPiloted();
    // Seconds the attempt may take in all: the level's time limit (else the run duration) plus extra time.
    double attemptTimeLimit() const;

    // Saved network used to seed the next startPopulation() (kept across
    // stop/reset until cleared). The strategy is switched to match the file.
    void setSeedNetwork(std::unique_ptr<INetwork> net, const NetworkFileInfo& info);
    void clearSeedNetwork() {
        _seed.reset();
        _seedInfo = NetworkFileInfo();
    }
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
    void reset();  // restart with same design/config

    // Live edits; also applied to every world of a running simulation.
    void setGravity(Vec2 g);
    void setTimeStep(double dt);

    // Step one dt (evaluation + evolution timing); returns true if still running,
    // false if auto-stopped at generation limit.
    bool step(double dt);
    // Fast stepping: up to maxSteps steps of config().timeStep in one parallel
    // pass, never past the end of the generation (the step that ends it evolves,
    // like step()). Fitness results match step() called that many times.
    bool stepBatch(int maxSteps);

    // Fast batch for headless training (no rendering)
    void runGenerations(int count);

    bool isRunning() const { return _running; }
    int generation() const { return _generation; }
    double genTime() const { return _genTime; }
    double totalTime() const { return _totalTime; }
    // Robot steps simulated since the run started (population x physics steps; benchmarks).
    long long robotSteps() const { return _robotSteps; }
    const EvolutionConfig& config() const { return _config; }
    EvolutionConfig& config() { return _config; }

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
    // Raw fitness cannot be compared across generations: the terrain changes, or the level's events
    // are drawn anew each generation. The champion is then the best on a fixed validation set.
    bool usesValidation() const { return _config.env.procedural || _terrain.level.hasRandomEvents(); }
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
    int _worldCap = 64;
    bool _quiet = false;
    std::vector<GenStats> _history;
    std::ostream& log() const;
    EvolutionConfig _config;
    RobotDesign _design;  // copy for reset/rebuild
    int _inputCount = 20;
    int _outputCount = 4;
    TrainTarget _target;
    std::shared_ptr<const BrainTemplate> _brainTpl;
    std::string _lastError;

    TerrainDesign _terrain = TerrainDesign::flatDefault();
    std::unique_ptr<TerrainDesign> _pendingTerrain;
    int _terrainVersion = 0;
    std::vector<int> _worldTerrainVer;  // terrain version instantiated in each world

    std::vector<std::unique_ptr<PhysicsWorld>> _worlds;
    std::vector<size_t> _worldBegin;  // world s holds robots [_worldBegin[s], _worldBegin[s+1])

    std::unique_ptr<IEvolutionStrategy> _strategy;
    std::vector<Robot> _population;

    double _totalTime = 0.0;
    long long _robotSteps = 0;
    double _genTime = 0.0;
    int _generation = 0;

    std::unique_ptr<INetwork> _seed;
    NetworkFileInfo _seedInfo;
    std::unique_ptr<INetwork> _playbackNet;
    bool _playback = false;
    bool _test = false;
    bool _attempt = false;  // a test drive that is judged (startAttempt)
    AttemptResult _attemptResult;
    uint64_t _attemptSeed = 1;
    std::unique_ptr<TerrainDesign> _attemptBase;  // the level as authored, while _terrain is a varied copy
    int _assistsUsed[kLevelAssistCount] = {};
    AttemptHelp _attemptHelp = AttemptHelp::None;
    double _attemptExtraTime = 0.0;
    std::vector<AssistEvent> _assistLog;
    std::vector<RobotBrain::Override> _overrides;

    std::unique_ptr<INetwork> _champion;
    double _championFitness = -1e100;
    int _championGen = -1;
    int _championVersion = 0;
    double _lastValidation = NAN;
    int _eventGeneration = 0;  // the generation rebuildFromGa draws the level's random events for
    int _validationVersion = -1;  // _terrainVersion the validation set of a level with random events was built for
    double _difficulty = 0.0;
    std::vector<TerrainDesign> _validationSet;
    std::vector<std::unique_ptr<PhysicsWorld>> _validationWorlds;

    // Procedural env: terrain for a generation / the validation set.
    TerrainDesign terrainForGeneration(int generation);
    void buildValidationSet();

    void resetWorlds(int count);
    void createPopulation();
    void evolvePopulation();
    void loopPlayback();
    bool updateChampion();
    void reportGeneration(const std::vector<double>& fits, double evaluatedDifficulty);
    void rebuildFromGa();
    void computeCountsFromDesign();
    bool prepareBrain(bool test = false);  // builds _brainTpl and the trainee counts; false = cannot start
    void rebuildPlayback(const Vec2* spawn = nullptr);  // spawn: instead of the terrain's spawn offset
    void beginAttemptRun();  // a fresh try: the level's variation for _attemptSeed, assists restored
    void startFrozen(const RobotDesign& design, const EvolutionConfig& cfg, bool attempt);  // test drive / attempt
    void stepAttempt();
    // controllers + physics step for every world, worlds in parallel (each world
    // runs `steps` steps in a row inside one parallel pass).
    void stepWorlds(int steps = 1);
    bool allScoringStopped() const;
};

}  // namespace mech
