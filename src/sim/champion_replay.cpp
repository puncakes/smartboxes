#include "sim/champion_replay.h"
#include "sim/simulation_runner.h"

namespace mech {

void ChampionReplay::clear() {
    if (!_robot && _seenVersion == -1) return;
    _robot.reset();
    _world.clearDynamic();
    _seenVersion = -1;
    _t = 0.0;
}

void ChampionReplay::rebuild(const SimulationRunner& runner) {
    _robot.reset();
    _world.clearDynamic();
    _world.gravity = runner.config().gravity;
    _world.timeStep = runner.config().timeStep;
    if (_seenTerrain != runner.terrainVersion()) {
        runner.terrain().instantiate(_world);
        _seenTerrain = runner.terrainVersion();
    }

    _robot = std::make_unique<Robot>(runner.inputCount(), runner.outputCount());
    _robot->setNetwork(runner.champion()->clone());
    _robot->setBrain(runner.brainTemplate());
    _robot->buildFromDesignOffset(_world, runner.design(), runner.terrain().spawnOffset(runner.design()), 0, 0,
                                  runner.terrain().finishX);
    _robot->setEpisode(runner.config().fitness, runner.config().duration);  // hands-off delays, as trained
    _seenVersion = runner.championVersion();
    _t = 0.0;
}

void ChampionReplay::update(const SimulationRunner& runner, double dt) {
    if (!runner.isRunning() || runner.isPlayback() || !runner.champion()) {
        clear();
        return;
    }
    if (!_robot || runner.championVersion() != _seenVersion || runner.terrainVersion() != _seenTerrain ||
        _t >= runner.config().duration) {
        rebuild(runner);
    }

    _robot->think();
    _world.step();
    _t += dt;
}

}  // namespace mech
