#include "simulation.h"
#include "mech_math.h"
#include <iostream>
#include <algorithm>
#include <cmath>

namespace mech {

Simulation::Simulation() = default;
Simulation::~Simulation() { shutdown(); }

bool Simulation::init(int width, int height, bool headless, const EvolutionConfig* cfg,
                      const RobotDesign* design) {
    _headless = headless;
    if (!headless && !_renderer.init(width, height, "NeuralMech CPP - NEAT Robot Evolution"))
        return false;

    // Unified start via SimulationRunner
    if (cfg) _config = *cfg;
    else _config = EvolutionConfig();
    _config.population = 150;
    _config.duration = 7.0;
    _config.timeStep = 1.0 / 60.0;
    _config.gravity = Vec2(0, -9.81);
    _config.neat.mutationChance = 0.15;
    _config.neat.percentBreeding = 0.3;
    _config.neat.breedingPoolPercentage = 0.5;
    _config.neat.elitism = true;
    _config.generations = 0;

    if (design) _runner.startPopulation(*design, _config);
    else        _runner.startDefaultPopulation(_config);
    return true;
}

void Simulation::shutdown() {
    if (_runner.isRunning()) _runner.stop();
    if (!_headless) _renderer.shutdown();
}

void Simulation::stepRealTime(double dt) {
    _runner.step(dt);
}

void Simulation::renderRealTime() {
    _renderer.beginFrame();
    _renderer.drawBox(Vec2(0, -0.6), 0.0, 40.0, 1.0, 0.3, 0.4, 0.5, 1.0);
    _renderer.drawGroundMarkers(-0.6 + 0.5, -20.0, 20.0);

    const auto& robots = _runner.population();
    // Fallback to single robot if somehow in single mode
    if (_runner.isPopulationMode()) {
        for (auto& robot : robots) {
            const double intensity = 0.4 + std::min(robot.fitness() * 0.01, 0.6);
            for (uint32_t id : robot.bodyIdList()) {
                if (auto* body = robot.bodyById(id)) {
                    const bool isChest = (id == robot.chestId());
                    const double r = isChest ? 0.4 : 0.6;
                    const double g = isChest ? intensity : 0.6;
                    const double bb = isChest ? 0.4 : 0.6;
                    _renderer.drawBox(body->position, body->angle, body->width, body->height, r, g, bb, 1.0);
                }
            }
        }
    } else if (_runner.singleRobot()) {
        auto* robot = _runner.singleRobot();
        for (uint32_t id : robot->bodyIdList()) {
            if (auto* body = robot->bodyById(id)) {
                _renderer.drawBox(body->position, body->angle, body->width, body->height, 0.6, 0.7, 0.9, 1.0);
            }
        }
    }

    // Follow-camera inset on the best robot.
    const Robot* bestRobot = nullptr;
    double bestFit = -1.0;
    if (_runner.isPopulationMode()) {
        for (auto& r : robots)
            if (r.fitness() > bestFit) { bestFit = r.fitness(); bestRobot = &r; }
    } else if (_runner.singleRobot()) {
        bestRobot = _runner.singleRobot();
        bestFit = bestRobot->fitness();
    }

    if (bestRobot) {
        if (auto* chest = bestRobot->bodyById(bestRobot->chestId())) {
            const int vpW = _renderer.width() * 3 / 10;
            const int vpH = _renderer.height() * 3 / 10;
            const int vpX = _renderer.width() - vpW - 10;
            const int vpY = 10;
            constexpr double halfSize = 4.0;
            const double cx = chest->position.x, cy = chest->position.y;

            _renderer.pushSubViewport(vpX, vpY, vpW, vpH,
                                      cx - halfSize, cx + halfSize,
                                      cy - halfSize, cy + halfSize);
            _renderer.drawBox(Vec2(0, -0.6), 0.0, 40.0, 1.0, 0.2, 0.25, 0.35, 1.0);
            _renderer.drawGroundMarkers(-0.6 + 0.5, cx - halfSize, cx + halfSize);

            const double intensity = 0.4 + std::min(bestFit * 0.01, 0.6);
            for (uint32_t id : bestRobot->bodyIdList()) {
                if (auto* body = bestRobot->bodyById(id)) {
                    const bool isChest = (id == bestRobot->chestId());
                    const double r = isChest ? 1.0 : 0.6;
                    const double g = isChest ? intensity : 0.6;
                    const double bb = isChest ? 1.0 : 0.6;
                    _renderer.drawBox(body->position, body->angle, body->width, body->height, r, g, bb, 1.0);
                }
            }
            _renderer.popSubViewport();
        }
    }

    _renderer.endFrame();
}

void Simulation::runRealTimeFrame() {
    stepRealTime(_runner.config().timeStep);
    if (!_headless) renderRealTime();
}

void Simulation::runFastForwardFrame() {
    constexpr int kStepsPerFrame = 6;
    for (int i = 0; i < kStepsPerFrame; ++i) {
        stepRealTime(_runner.config().timeStep);
    }
    if (!_headless) renderRealTime();
}

void Simulation::runTraining(int generations) {
    // Headless fast path uses runner's batch
    _runner.runGenerations(generations);
    // Keep occasional dummy frames for compatibility when not headless
    if (!_headless) {
        for (int g = 0; g < generations; ++g) {
            if (g % 10 == 0) { _renderer.beginFrame(); _renderer.endFrame(); }
        }
    }
}

void Simulation::trainGenerationCpu() {
    // Unified: run one generation worth of sim time via runner
    // Previously this did ~7s of steps; now delegate to runner's evolution timing.
    double acc = 0.0;
    while (acc < _config.duration) {
        const double dt = _runner.config().timeStep;
        _runner.step(dt);
        acc += dt;
        // If evolution occurred, _runner.genTime was reset; continue until acc covers duration
        // This mimics the old batch behaviour while staying unified.
        if (!_runner.isRunning()) break;
    }
}

void Simulation::toggleMode() {
    _mode = (_mode == SimMode::RealTime) ? SimMode::FastForward : SimMode::RealTime;
    if (!_headless && _renderer.window()) {
        glfwSwapInterval(_mode == SimMode::RealTime ? 1 : 0);
    }
}

} // namespace mech
