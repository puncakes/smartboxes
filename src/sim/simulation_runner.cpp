#include "sim/simulation_runner.h"
#include "evolution/strategy_factory.h"
#include "evolution/neat/neat_strategy.h"
#include "evolution/openai_es/openai_es_strategy.h"
#include "util/thread_pool.h"
#include "terrain/terrain_generator.h"
#include <iostream>
#include <algorithm>
#include <cmath>
#include <sstream>

namespace mech {

void SimulationRunner::setTerrain(const TerrainDesign& terrain) {
    if (_running) {
        _pendingTerrain = std::make_unique<TerrainDesign>(terrain);
        return;
    }
    _terrain = terrain;
    ++_terrainVersion;
}

// ---------------------------------------------------------------------------
// Physics worlds
// ---------------------------------------------------------------------------

// Robots never collide with each other, so a population is spread over several
// independent worlds. This removes the O(N^2) broadphase work of N robots
// stacked in one spot and lets worlds be stepped in parallel.
// The world count depends only on the population size (never on the thread
// count), so results are identical for any --threads value.
static constexpr int kMaxWorlds = 64;  // Box2D allows B2_MAX_WORLDS (128) in total

static int worldCountFor(size_t robots, int cap) {
    return (int)std::max<size_t>(1, std::min<size_t>(robots, (size_t)std::clamp(cap, 1, kMaxWorlds)));
}

void SimulationRunner::resetWorlds(int count) {
    if (_pendingTerrain) {
        _terrain = std::move(*_pendingTerrain);
        _pendingTerrain.reset();
        ++_terrainVersion;
    }
    if ((int)_worlds.size() != count) {
        _worlds.clear();
        for (int i = 0; i < count; ++i) _worlds.push_back(std::make_unique<PhysicsWorld>());
        _worldTerrainVer.assign(count, -1);
    }
    for (size_t i = 0; i < _worlds.size(); ++i) {
        auto& w = _worlds[i];
        w->clearDynamic();
        w->gravity = _config.gravity;
        w->timeStep = _config.timeStep;
        if (_worldTerrainVer[i] != _terrainVersion) {
            _terrain.instantiate(*w);
            _worldTerrainVer[i] = _terrainVersion;
        }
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
    if (_brainTpl && !_brainTpl->classic) {
        const ControllerLayout L = trainTargetLayout(_design, _target);
        _inputCount = L.networkInputs();
        _outputCount = L.networkOutputs();
        return;
    }
    _inputCount = _design.inputCountNeeded();
    _outputCount = _design.outputCountNeeded();
    if (_inputCount < 4) _inputCount = 4;
    if (_outputCount < 1) _outputCount = 1;
}

bool SimulationRunner::prepareBrain(bool test) {
    _lastError.clear();
    if (_design.parts.empty()) {
        _lastError = "The robot has no parts: add one from the Parts Library first";
        return false;
    }
    std::string err;
    auto tpl = test ? BrainTemplate::buildTest(_design, &err) : BrainTemplate::build(_design, _target, true, &err);
    if (!tpl) {
        _lastError = err;
        std::cerr << "Cannot start: " << err << "\n";
        return false;
    }
    for (const auto& w : tpl->warnings) log() << "Note: " << w << "\n";
    _brainTpl = tpl;
    computeCountsFromDesign();
    if (!tpl->classic)
        log() << "Training " << trainTargetLabel(_design, _target) << " (" << _inputCount << " inputs, " << _outputCount
              << " outputs); other networks frozen.\n";
    return true;
}

void SimulationRunner::createPopulation() {
    bool seeded = false;
    if (_seed) {
        if (_seed->inputCount() != _inputCount || _seed->outputCount() != _outputCount) {
            std::cerr << "Seed network has " << _seed->inputCount() << " inputs/" << _seed->outputCount()
                      << " outputs but the design needs " << _inputCount << "/" << _outputCount
                      << "; starting from random networks.\n";
        } else {
            // The saved network decides the strategy (and MLP size).
            _config.strategy = _seedInfo.strategy;
            if (_seedInfo.strategy == EvoStrategyType::OpenAI_ES) {
                _config.es.hiddenSize = _seedInfo.hidden;
                _config.es.hiddenSize2 = _seedInfo.hidden2;
                // A network trained on normalised inputs needs them; one trained without must not get them.
                _config.es.obsNormalization = _seedInfo.obsNorm;
            }
            seeded = true;
        }
    }

    _strategy = makeStrategy(_config.strategy);
    _strategy->initialize(_inputCount, _outputCount, _config);
    if (seeded) {
        if (_strategy->seedFrom(*_seed))
            log() << "Seeded population from " << (_seedInfo.path.empty() ? "saved network" : _seedInfo.path)
                  << " (saved fitness " << _seedInfo.fitness << ")\n";
        else
            std::cerr << "Seed network does not fit the " << _strategy->name()
                      << " strategy; starting from random networks.\n";
    }
    // Allow strategy to adjust population (e.g., mirrored ES needs even)
    _config.population = (int)_strategy->populationSize();
    _eventGeneration = _generation;
    _validationVersion = -1;
    rebuildFromGa();
}

static uint64_t mixSeed(uint64_t a, uint64_t b) {
    uint64_t z = a * 0x9E3779B97F4A7C15ULL + b + 0x632BE59BD9B4E019ULL;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

TerrainDesign SimulationRunner::terrainForGeneration(int generation) {
    GeneratorParams gp = _config.env.gen;
    gp.enabled = true;
    gp.difficulty = _config.env.difficultyAt(generation);
    gp.seed = mixSeed(_config.env.seed, (uint64_t)generation) % 1000000007ULL;
    _difficulty = gp.difficulty;
    return generateTerrain(gp);
}

void SimulationRunner::buildValidationSet() {
    _validationSet.clear();
    for (int k = 0; k < std::max(1, _config.env.validationTerrains); ++k) {
        const uint64_t seed = mixSeed(_config.env.seed ^ 0x5A17D47EULL, (uint64_t)k);
        if (_config.env.procedural) {
            GeneratorParams gp = _config.env.gen;
            gp.enabled = true;
            gp.difficulty = _config.env.finalDifficulty();
            gp.seed = seed % 1000000007ULL;
            _validationSet.push_back(generateTerrain(gp));
        } else {
            _validationSet.push_back(_terrain);  // a fixed course whose events are random: fixed draws of it
        }
        _validationSet.back().level.eventSeed = seed | 1;
    }
    _validationWorlds.clear();
    for (size_t k = 0; k < _validationSet.size(); ++k) _validationWorlds.push_back(std::make_unique<PhysicsWorld>());
}

double SimulationRunner::evaluateOn(PhysicsWorld& world, const INetwork& net, const TerrainDesign& terrain) const {
    world.clearDynamic();
    world.gravity = _config.gravity;
    world.timeStep = _config.timeStep;
    terrain.instantiate(world);
    Robot r(_inputCount, _outputCount);
    r.setNetwork(net.clone());
    r.setBrain(_brainTpl);
    r.buildFromDesignOffset(world, _design, terrain.spawnOffset(_design), 0, 0, &terrain);
    r.setEpisode(_config.fitness, _config.duration);
    const int steps = FitnessConfig::episodeSteps(_config.duration, _config.timeStep);
    for (int i = 0; i < steps; ++i) {
        r.think();
        r.updateScore(_config.fitness, &terrain);
        if (r.scoringStopped()) break;
        world.step();
    }
    r.finalizeScore(_config.fitness, _config.duration);
    return r.fitness();
}

// Robots are assigned to worlds in contiguous blocks:
// world s holds robots [s*N/K, (s+1)*N/K).
void SimulationRunner::rebuildFromGa() {
    if (!_strategy) return;
    const size_t n = _strategy->populationSize();
    const int k = worldCountFor(n, _worldCap);
    resetWorlds(k);
    _worldBegin.assign(k + 1, 0);
    for (int s = 0; s <= k; ++s) _worldBegin[s] = s * n / k;
    // Random events: the whole generation shares one draw (a fair comparison), the next gets another.
    if (_terrain.level.hasRandomEvents()) {
        _terrain.level.eventSeed = mixSeed(_config.env.seed ^ 0xE7E47D2A11ULL, (uint64_t)_eventGeneration) | 1;
        if (!_config.env.procedural && _validationVersion != _terrainVersion) {
            buildValidationSet();
            _validationVersion = _terrainVersion;
        }
    }

    _population.clear();
    _population.reserve(n);
    const Vec2 spawn = _terrain.spawnOffset(_design);
    for (int s = 0; s < k; ++s) {
        for (size_t i = _worldBegin[s]; i < _worldBegin[s + 1]; ++i) {
            Robot r(_inputCount, _outputCount);
            r.setNetwork(_strategy->networkAt(i).cloneForTraining());
            r.setBrain(_brainTpl);
            r.buildFromDesignOffset(*_worlds[s], _design, spawn, (int)i, (int)(i - _worldBegin[s]), &_terrain);
            r.setEpisode(_config.fitness, _config.duration);
            _population.push_back(std::move(r));
        }
    }
}

void SimulationRunner::rebuildPlayback(const Vec2* spawn) {
    resetWorlds(1);
    _worldBegin = {0, 1};
    _population.clear();
    Robot r(_inputCount, _outputCount);
    if (_playbackNet) r.setNetwork(_playbackNet->clone());  // test drive: no trainee
    r.setBrain(_brainTpl);
    r.buildFromDesignOffset(*_worlds[0], _design, spawn ? *spawn : _terrain.spawnOffset(_design), 0, 0, &_terrain);
    if (!_test) r.setEpisode(_config.fitness, _config.duration);  // a test drive has no episodes
    _population.push_back(std::move(r));
    if (_test) _population[0].controller().setOverrides(_overrides);
}

void SimulationRunner::startFrozen(const RobotDesign& design, const EvolutionConfig& cfg, bool attempt) {
    if (_running) stop();
    _config = cfg;
    _config.generations = 0;
    _design = design;
    if (!prepareBrain(true)) return;
    _playbackNet.reset();
    _playback = true;
    _test = true;
    _attempt = attempt;
    _attemptResult = AttemptResult{};
    _overrides.clear();
    _running = true;
    _totalTime = 0.0;
    _robotSteps = 0;
    _genTime = 0.0;
    _generation = 0;
    _history.clear();
    if (attempt) beginAttemptRun();
    rebuildPlayback();
}

// The level as this try plays it. Only items and the spawn point vary, never the ground, so the
// worlds keep their terrain (no terrain version bump).
void SimulationRunner::beginAttemptRun() {
    _attemptResult = AttemptResult{};
    std::fill(std::begin(_assistsUsed), std::end(_assistsUsed), 0);
    _attemptHelp = AttemptHelp::None;
    _attemptExtraTime = 0.0;
    _assistLog.clear();
    if (_pendingTerrain) {  // edited while the last try ran: this try plays the new level
        _terrain = std::move(*_pendingTerrain);
        _pendingTerrain.reset();
        ++_terrainVersion;
        _attemptBase.reset();
    }
    if (_attemptBase) _terrain = *_attemptBase;
    if (_terrain.level.variation > 0.0) {
        if (!_attemptBase) _attemptBase = std::make_unique<TerrainDesign>(_terrain);
        _terrain.varyLevel(_attemptSeed);
    }
    _terrain.level.eventSeed = _attemptSeed | 1;  // the same seed plays the same events
}

void SimulationRunner::startTest(const RobotDesign& design, const EvolutionConfig& cfg) {
    startFrozen(design, cfg, false);
    if (_running) log() << "Test drive started (hotkeys pick the networks).\n";
}

void SimulationRunner::startAttempt(const RobotDesign& design, const EvolutionConfig& cfg, uint64_t seed) {
    if (_running) stop();  // also applies a terrain that was waiting for the next generation
    if (_terrain.level.requiredCount() == 0) {
        _lastError = "Nothing to attempt: the terrain has no required objective";
        std::cerr << "Cannot start: " << _lastError << "\n";
        return;
    }
    _attemptSeed = seed;
    startFrozen(design, cfg, true);
    if (_running) log() << "Attempt started on " << _terrain.name << ".\n";
}

double SimulationRunner::attemptTimeLimit() const {
    const double limit = _terrain.level.timeLimit > 0.0 ? _terrain.level.timeLimit : _config.duration;
    return limit + _attemptExtraTime;
}

int SimulationRunner::assistsLeft(LevelAssist::Type type) const {
    if (!_attempt || _terrain.level.control == LevelControl::Autonomous) return 0;
    return std::max(0, _terrain.level.assistUses(type) - _assistsUsed[(int)type]);
}

bool SimulationRunner::useAssist(LevelAssist::Type type, Vec2 pos) {
    _lastError.clear();
    if (!_running || !_attempt || _attemptResult.finished || _population.empty())
        _lastError = "No attempt is running";
    else if (_terrain.level.control == LevelControl::Autonomous)
        _lastError = "This level is autonomous: no assists";
    else if (assistsLeft(type) <= 0)
        _lastError = std::string("No '") + levelAssistLabel(type) + "' assist left";
    if (!_lastError.empty()) return false;

    LevelProgress& lp = _population[0].level();
    switch (type) {
        case LevelAssist::Type::Waypoint: lp.setWaypoint(pos); break;
        case LevelAssist::Type::AirStrike: lp.airStrike(pos); break;
        case LevelAssist::Type::ExtraTime:
            lp.addTime(kAssistExtraSeconds);  // levels with a time limit
            _attemptExtraTime += kAssistExtraSeconds;  // and those that end with the run duration
            break;
        case LevelAssist::Type::Recover: {
            // A new robot at the last checkpoint (the spawn until one was reached, or when the
            // checkpoint has no ground under it); what it achieved so far carries over.
            const LevelProgress saved = lp;
            const auto& zones = saved.level().zones;
            const int cp = saved.lastCheckpoint();
            double x = _terrain.spawnX;
            if (cp >= 0 && cp < (int)zones.size() && _terrain.heightAt(zones[cp].pos.x) > _terrain.killY)
                x = zones[cp].pos.x;
            const Vec2 at = _terrain.spawnOffsetAt(_design, x);
            rebuildPlayback(&at);
            _population[0].level() = saved;
            _population[0].restoreProps();  // crates stay where they were
            break;
        }
    }
    ++_assistsUsed[(int)type];
    _attemptHelp = std::max(_attemptHelp, AttemptHelp::Assisted);
    _assistLog.push_back(AssistEvent{_genTime, type, pos});
    return true;
}

void SimulationRunner::noteAttemptPiloted() {
    if (_attempt && !_attemptResult.finished) _attemptHelp = AttemptHelp::Piloted;
}

// One step of a judged attempt; records the result on the step that decides it.
void SimulationRunner::stepAttempt() {
    stepWorlds();
    if (_population.empty()) return;
    LevelProgress& lp = _population[0].level();
    const bool running = lp.outcome() == LevelProgress::Outcome::Running;
    // A level without a time limit of its own ends with the run duration.
    if (running && lp.level().timeLimit <= 0.0 && _genTime >= _config.duration + _attemptExtraTime - 1e-9)
        lp.timeOut();
    if (lp.outcome() == LevelProgress::Outcome::Running) return;
    AttemptResult& r = _attemptResult;
    r.finished = true;
    r.outcome = lp.outcome();
    r.reason = lp.loseReason();
    r.time = lp.time();
    r.objectivesDone = lp.requiredDone();
    r.objectivesRequired = lp.requiredTotal();
    r.items = lp.itemsCollected();
    r.itemsTotal = lp.itemsTotal();
    r.enemies = lp.enemiesDestroyed();
    r.enemiesTotal = lp.enemyCount();
    r.events = lp.eventsFired();
    r.eventsTotal = lp.eventCount();
    r.cues = (int)lp.cues().size();
    r.crates = lp.cratesAlive();
    r.cratesTotal = lp.level().crateCount();
    r.hull = _population[0].hull();
    const LevelData& lv = lp.level();
    for (size_t i = 0; i < lv.objectives.size(); ++i)
        if (lv.objectives[i].optional) {
            ++r.bonusTotal;
            if (lp.objectiveDone(i)) ++r.bonusDone;
        }
    r.help = _attemptHelp;
    for (int n : _assistsUsed) r.assistsUsed += n;
    r.parTime = lv.parTime;
    r.seed = _attemptSeed;
    r.stars = r.won() ? 1 + (r.unaided() ? 1 : 0) + (r.mastery() ? 1 : 0) : 0;
    log() << "Attempt: " << r.summary() << "\n";
}

const char* attemptHelpName(AttemptHelp h) {
    switch (h) {
        case AttemptHelp::Assisted: return "assisted";
        case AttemptHelp::Piloted: return "piloted";
        case AttemptHelp::None: break;
    }
    return "none";
}

std::string AttemptResult::summary() const {
    if (!finished) return "running";
    std::ostringstream o;
    o.precision(4);
    if (outcome == LevelProgress::Outcome::Won)
        o << "WON";
    else
        o << "LOST(" << loseReasonName(reason) << ")";
    o << " time=" << time << " objectives=" << objectivesDone << "/" << objectivesRequired << " items=" << items
      << "/" << itemsTotal << " stars=" << stars << " help=" << attemptHelpName(help);
    if (enemiesTotal > 0) o << " enemies=" << enemies << "/" << enemiesTotal << " hull=" << hull;
    if (cratesTotal > 0) o << " crates=" << crates << "/" << cratesTotal;
    if (eventsTotal > 0) o << " events=" << events << "/" << eventsTotal;
    if (cues > 0) o << " cues=" << cues;
    return o.str();
}

bool SimulationRunner::refreshTest(const RobotDesign& design) {
    if (!_running || !_test) return false;
    const RobotDesign prev = _design;
    _design = design;
    if (!prepareBrain(true)) {
        _design = prev;
        return false;
    }  // _brainTpl is only replaced on success
    _overrides.clear();  // indices into the old alternates
    if (!_population.empty()) _population[0].setBrain(_brainTpl);
    return true;
}

void SimulationRunner::setManualOverrides(const std::vector<RobotBrain::Override>& o) {
    if (o == _overrides) return;
    _overrides = o;
    if (_test && !_population.empty()) _population[0].controller().setOverrides(_overrides);
}

// Playback has no evolution: report the run's score and loop.
void SimulationRunner::loopPlayback() {
    _population[0].finalizeScore(_config.fitness, _config.duration);
    log() << "Playback loop " << (_generation + 1) << " fitness " << _population[0].fitness() << "\n";
    rebuildPlayback();
    _genTime = 0.0;
    _generation++;
}

// Captures the best-ever network before the strategy replaces the population; true if it changed.
// _championGen uses the same numbering as generation() (the gen being evaluated).
bool SimulationRunner::updateChampion() {
    bool newChampion = false;
    if (usesValidation()) {
        // Raw fitness depends on this generation's terrain: validate the
        // generation's best on fixed terrains and keep the best validated.
        const EnvironmentConfig& env = _config.env;
        if (env.validateEvery <= 1 || _generation % env.validateEvery == 0) {
            const Robot* genBest = nullptr;
            for (auto& r : _population)
                if (r.hasNetwork() && (!genBest || r.fitness() > genBest->fitness())) genBest = &r;
            if (genBest) {
                std::vector<double> scores(_validationSet.size(), 0.0);
                ThreadPool::shared().parallelFor(_validationSet.size(), 1, [&](size_t b, size_t e) {
                    for (size_t k = b; k < e; ++k)
                        scores[k] = evaluateOn(*_validationWorlds[k], genBest->network(), _validationSet[k]);
                });
                double mean = 0.0;
                for (double v : scores) mean += v;
                mean /= std::max<size_t>(1, scores.size());
                _lastValidation = mean;
                if (mean > _championFitness) {
                    _championFitness = mean;
                    _champion = genBest->network().clone();
                    _champion->setFitness(mean);
                    _championGen = _generation;
                    newChampion = true;
                }
            }
        }
    } else {
        for (auto& r : _population) {
            if (r.hasNetwork() && r.fitness() > _championFitness) {
                _championFitness = r.fitness();
                _champion = r.network().clone();
                _championGen = _generation;
                newChampion = true;
            }
        }
    }
    return newChampion;
}

// Logs and records the generation just evaluated (_generation was already advanced).
void SimulationRunner::reportGeneration(const std::vector<double>& fits, double evaluatedDifficulty) {
    double best = -1e300, mean = 0.0;
    for (double f : fits) {
        best = std::max(best, f);
        mean += f;
    }
    if (!fits.empty()) mean /= (double)fits.size();
    _history.push_back(GenStats{_generation - 1, best, mean, _championFitness});
    log() << "Generation " << _generation << " [" << (_strategy ? _strategy->name() : "?") << "] best fitness " << best
          << " mean " << mean << " champion " << _championFitness;
    if (_config.env.procedural) log() << " difficulty " << evaluatedDifficulty;
    if (usesValidation() &&
        ((_generation - 1) % std::max(1, _config.env.validateEvery) == 0 || _config.env.validateEvery <= 1))
        log() << " validation " << _lastValidation;
    log() << "\n";
}

void SimulationRunner::evolvePopulation() {
    if (_playback) {
        loopPlayback();
        return;
    }
    for (auto& r : _population) r.finalizeScore(_config.fitness, _config.duration);
    std::vector<double> fits;
    fits.reserve(_population.size());
    for (auto& r : _population) fits.push_back(r.fitness());
    if (updateChampion()) ++_championVersion;
    if (_strategy) _strategy->setFitnesses(fits);
    if (_strategy) _strategy->nextGeneration();
    const double evaluatedDifficulty = _difficulty;
    if (_config.env.procedural) setTerrain(terrainForGeneration(_generation + 1));  // applied by rebuild
    _eventGeneration = _generation + 1;
    rebuildFromGa();
    _genTime = 0.0;
    _generation++;
    // The strategy's own best is taken after breeding, when fresh offspring have fitness 0:
    // report from the fitnesses evaluated above.
    reportGeneration(fits, evaluatedDifficulty);
}

// ---------------------------------------------------------------------------
// Public start/stop/step
// ---------------------------------------------------------------------------

void SimulationRunner::startPopulation(const RobotDesign& design, const EvolutionConfig& cfg) {
    if (_running) stop();
    _config = cfg;
    _design = design;
    if (!prepareBrain()) return;
    _running = true;
    _totalTime = 0.0;
    _robotSteps = 0;
    _genTime = 0.0;
    _generation = 0;
    _history.clear();
    _playback = false;
    _champion.reset();
    _championFitness = -1e100;
    _championGen = -1;
    _lastValidation = NAN;
    ++_championVersion;

    if (_config.env.procedural) {
        buildValidationSet();
        setTerrain(terrainForGeneration(0));  // applied when the worlds are built
    }
    createPopulation();
    log() << "Population simulation started: pop=" << _config.population
          << " strategy=" << strategyName(_config.strategy) << " inputs=" << _inputCount << " outputs=" << _outputCount
          << " worlds=" << _worlds.size() << "\n";
}

void SimulationRunner::startPlayback(const RobotDesign& design, const EvolutionConfig& cfg,
                                     std::unique_ptr<INetwork> net) {
    if (_running) stop();
    if (!net) return;
    _config = cfg;
    _config.generations = 0;  // loop until stopped
    _design = design;
    if (!prepareBrain()) return;
    if (net->inputCount() != _inputCount || net->outputCount() != _outputCount) {
        std::cerr << "Network has " << net->inputCount() << " inputs/" << net->outputCount()
                  << " outputs but the design needs " << _inputCount << "/" << _outputCount << "\n";
        return;
    }
    _playbackNet = std::move(net);
    _playback = true;
    _running = true;
    _totalTime = 0.0;
    _robotSteps = 0;
    _genTime = 0.0;
    _generation = 0;
    _history.clear();
    rebuildPlayback();
    log() << "Playback started (no evolution).\n";
}

void SimulationRunner::setSeedNetwork(std::unique_ptr<INetwork> net, const NetworkFileInfo& info) {
    _seed = std::move(net);
    _seedInfo = info;
}

bool SimulationRunner::saveChampion(const std::string& path, std::string* err) const {
    if (!_champion) {
        if (err) *err = "no champion yet (run at least one generation)";
        return false;
    }
    NetworkFileInfo info = championInfo();
    return saveNetwork(path, *_champion, info, err);
}

NetworkFileInfo SimulationRunner::championInfo() const {
    NetworkFileInfo info;
    info.fitness = _championFitness;
    info.generation = _championGen;
    info.design = _design.name;
    if (const DesignSubsystem* s = _design.findSubsystem(_target.subsystem)) {
        info.subsystem = s->name;
        switch (_target.role) {
            case TrainTarget::Role::Single: info.role = "single"; break;
            case TrainTarget::Role::Master: info.role = "master"; break;
            case TrainTarget::Role::Skill:
                info.role = "skill";
                if (_target.skill >= 0 && _target.skill < (int)s->skills.size())
                    info.skill = s->skills[_target.skill].name;
                break;
        }
        if (validTrainTarget(_design, _target)) info.layoutHash = trainTargetLayout(_design, _target).hash();
    }
    return info;
}

void SimulationRunner::stop() {
    if (!_running) return;
    _running = false;
    // Robots hold pointers into the worlds: drop them first.
    _population.clear();
    _worlds.clear();
    _validationWorlds.clear();
    _worldTerrainVer.clear();
    _worldBegin.clear();
    if (_attemptBase) {  // back to the level as authored
        _terrain = std::move(*_attemptBase);
        _attemptBase.reset();
    }
    if (_pendingTerrain) {
        _terrain = std::move(*_pendingTerrain);
        _pendingTerrain.reset();
        ++_terrainVersion;
    }
    _strategy.reset();
    _playback = false;
    _test = false;
    _attempt = false;
    _attemptResult = AttemptResult{};
    _overrides.clear();
    _playbackNet.reset();
    ++_championVersion;
    _genTime = 0.0;
    log() << "Simulation stopped, back to editing.\n";
}

void SimulationRunner::reset() {
    if (!_running) return;
    EvolutionConfig savedCfg = _config;
    RobotDesign savedDesign = _design;
    if (_test) {
        // Respawn only: the template (and its loaded files) and the keys stay.
        _totalTime = _genTime = 0.0;
        if (_attempt) {  // an attempt starts over, on the next variation of the level
            ++_attemptSeed;
            beginAttemptRun();
        }
        rebuildPlayback();
        return;
    }
    if (_playback) {
        auto net = _playbackNet->clone();
        stop();
        startPlayback(savedDesign, savedCfg, std::move(net));
        return;
    }
    stop();
    startPopulation(savedDesign, savedCfg);
}

// One parallel pass for `steps` steps. Each world is independent: its robots
// read only their own mirrored Body state (refreshed by the previous step) and
// write only their own joints/thrusters/network/stats, then the world steps.
// So a world can run several steps in a row without syncing with the others:
// the results are the same as `steps` separate passes, with one fork-join.
void SimulationRunner::stepWorlds(int steps) {
    const FitnessConfig& fitness = _config.fitness;
    ThreadPool::shared().parallelFor(_worlds.size(), 1, [&](size_t begin, size_t end) {
        for (size_t s = begin; s < end; ++s) {
            for (int t = 0; t < steps; ++t) {
                for (size_t i = _worldBegin[s]; i < _worldBegin[s + 1]; ++i) {
                    Robot& robot = _population[i];
                    robot.think();
                    robot.updateScore(fitness, &_terrain);
                }
                _worlds[s]->step();
            }
        }
    });
    _robotSteps += (long long)_population.size() * steps;
}

bool SimulationRunner::stepBatch(int maxSteps) {
    if (!_running) return false;
    const double dt = _config.timeStep;
    if (_playback || maxSteps <= 1) return step(dt);
    // Steps step(dt) would take before the generation ends (same accumulation).
    int k = 0;
    for (double g = _genTime; k < maxSteps && (g += dt) < _config.duration;) ++k;
    if (k == 0 || allScoringStopped()) return step(dt);  // this one ends the generation
    stepWorlds(k);
    for (int i = 0; i < k; ++i) {
        _totalTime += dt;
        _genTime += dt;
    }
    return _running;
}

bool SimulationRunner::step(double dt) {
    if (!_running) return false;
    if (_attempt && _attemptResult.finished) return true;  // decided: the world stands still

    _totalTime += dt;
    _genTime += dt;
    if (_attempt) {
        stepAttempt();
        return true;
    }
    if (_test) {
        stepWorlds();
        return true;
    }  // no episode end: drive until stopped / reset
    if (_genTime < _config.duration && !allScoringStopped()) {
        stepWorlds();
    } else {
        evolvePopulation();
        if (_config.generations > 0 && _generation >= _config.generations) {
            log() << "Reached max generations (" << _config.generations << "), stopping.\n";
            stop();
            return false;
        }
    }
    return _running;
}

void SimulationRunner::runGenerations(int count) {
    if (!_running) return;
    for (int g = 0; g < count; ++g) {
        double acc = 0.0;
        while (acc < _config.duration && !allScoringStopped()) {
            // The steps this loop would take one by one (all-stopped is only
            // checked between batches: frozen robots keep their scores).
            constexpr int kBatch = 16;
            int k = 0;
            for (double a = acc; k < kBatch && a < _config.duration; a += _config.timeStep) ++k;
            stepWorlds(k);
            for (int i = 0; i < k; ++i) {
                acc += _config.timeStep;
                _genTime += _config.timeStep;
                _totalTime += _config.timeStep;
            }
        }
        evolvePopulation();
        if (_config.generations > 0 && _generation >= _config.generations) break;
        if (!_running) break;
    }
}

// Dead robots (fallen with stop-on-fall, or idle death) are frozen; once all
// are, the rest of the episode cannot change any score (finalizeScore pads the remainder).
bool SimulationRunner::allScoringStopped() const {
    if (_population.empty()) return false;
    for (const auto& r : _population)
        if (!r.scoringStopped()) return false;
    return true;
}

}  // namespace mech

namespace mech {

std::ostream& SimulationRunner::log() const {
    // A stream with no buffer swallows output (per thread: sessions log concurrently).
    thread_local std::ostream sink(nullptr);
    return _quiet ? sink : std::cout;
}

int SimulationRunner::worldsNeeded(const EvolutionConfig& cfg) const {
    const int pop = std::max(1, cfg.population);
    int n = std::max(1, std::min({pop, std::clamp(_worldCap, 1, kMaxWorlds)}));
    if (cfg.env.procedural || _terrain.level.hasRandomEvents()) n += std::max(1, cfg.env.validationTerrains);
    return n;
}

}  // namespace mech
