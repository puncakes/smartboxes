#include "sim/simulation.h"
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
    if (cfg) {
        _config = *cfg;
    } else {
        _config = EvolutionConfig();
        _config.population = 150;
        _config.duration = 7.0;
        _config.timeStep = 1.0 / 60.0;
        _config.gravity = Vec2(0, -9.81);
        _config.generations = 0;
    }

    _runner.startPopulation(design ? *design : RobotDesign(), _config);
    return _runner.isRunning(); // false: a frozen network is missing or does not fit (see runner().lastError())
}

void Simulation::shutdown() {
    if (_runner.isRunning()) _runner.stop();
    if (!_headless) _renderer.shutdown();
}

void Simulation::stepRealTime(double dt) {
    _runner.step(dt);
}

void Simulation::renderRealTime() {
    const TerrainDesign& terrain = _runner.terrain();
    const auto& robots = _runner.population();

    const Robot* bestRobot = nullptr;
    double bestFit = -1e300;
    for (auto& r : robots)
        if (r.fitness() > bestFit) { bestFit = r.fitness(); bestRobot = &r; }

    // Main camera follows the leader along the course, keeping the framing
    // relative to the terrain under it.
    if (bestRobot) {
        if (auto* chest = bestRobot->bodyById(bestRobot->chestId())) {
            _camX += (chest->position.x - _camX) * 0.05;
            const double ground = terrain.heightAt(_camX);
            const double targetY = (ground > terrain.killY ? ground : kLegacyGroundTop) - kLegacyGroundTop + 1.0;
            _camY += (targetY - _camY) * 0.05;
        }
    }
    constexpr double kHalfH = 7.0;
    const double aspect = _renderer.height() > 0 ? (double)_renderer.width() / _renderer.height() : 1.0;
    _renderer.beginFrameCentered(_camX, _camY, kHalfH);
    _renderer.setDepthView(_camX - kHalfH * aspect, _camX + kHalfH * aspect, _camY - kHalfH, _camY + kHalfH, true);
    _renderer.drawTerrainBackground(terrain, _camX - kHalfH * aspect, _camX + kHalfH * aspect,
                                    _camY - kHalfH, _camY + kHalfH);
    _renderer.drawTerrainBack(terrain, _camY - kHalfH, 0.3, 0.4, 0.5, 1.0);
    _renderer.beginActors();   // robots mid-walkway in the 2.5D look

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
    _renderer.endActors();
    _renderer.drawTerrainFront(terrain, _camY - kHalfH, 1.0);
    _renderer.drawGroundMarkers(terrain, _camX - kHalfH * aspect, _camX + kHalfH * aspect);

    // Follow-camera inset on the best robot.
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
            _renderer.setDepthView(cx - halfSize, cx + halfSize, cy - halfSize, cy + halfSize, true);
            _renderer.drawTerrainBackground(terrain, cx - halfSize, cx + halfSize, cy - halfSize, cy + halfSize);
            _renderer.drawTerrainBack(terrain, cy - halfSize, 0.2, 0.25, 0.35, 1.0);
            _renderer.beginActors();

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
            _renderer.endActors();
            _renderer.drawTerrainFront(terrain, cy - halfSize, 1.0);
            _renderer.drawGroundMarkers(terrain, cx - halfSize, cx + halfSize);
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
