#pragma once

#include "physics/physics.h"
#include "robot/robot.h"
#include <memory>

namespace mech {

class SimulationRunner;

// Replays the runner's best-ever network in its own small physics world so it
// can be watched in isolation (preview window) while evolution continues.
// Loops every config().duration seconds and restarts when a new champion appears.
class ChampionReplay {
public:
    ChampionReplay() = default;
    ChampionReplay(const ChampionReplay&) = delete;
    ChampionReplay& operator=(const ChampionReplay&) = delete;

    void update(const SimulationRunner& runner, double dt);
    void clear();

    bool active() const { return (bool)_robot; }
    const Robot* robot() const { return _robot.get(); }
    const PhysicsWorld& world() const { return _world; }
    double time() const { return _t; }

private:
    PhysicsWorld _world;
    std::unique_ptr<Robot> _robot;
    int _seenVersion = -1;
    int _seenTerrain = -1;
    double _t = 0.0;

    void rebuild(const SimulationRunner& runner);
};

}  // namespace mech
