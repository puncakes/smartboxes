// --headless: evolve one network of a design without a window and save the champion.
#include "app/modes.h"
#include "evolution/network_io.h"
#include "robot/robot_design.h"
#include "sim/simulation_runner.h"
#include "training/slot_setup.h"
#include <iostream>

namespace mech {

namespace {

// A skill trains with its own fitness function, and the result goes to the target's own file,
// unless --fitness / --save-network say otherwise.
void applyTrainTargetDefaults(const RobotDesign& design, const TrainTarget& target, CliOptions& o) {
    std::cout << "Train target: " << trainTargetLabel(design, target) << "\n";
    const DesignSkill* skill = skillOf(design, target);
    if (skill && o.fitnessPath.empty() && !skill->fitnessJson.empty()) {
        if (o.config.fitness.fromJson(skill->fitnessJson))
            std::cout << "Using the skill's fitness function\n";
        else
            std::cerr << "Skill's fitness function has an unknown term type, ignored\n";
    }
    if (o.saveNetworkPath.empty()) {
        o.saveNetworkPath = slotPath(design, target);
        if (!o.saveNetworkPath.empty()) std::cout << "Will save the result to " << o.saveNetworkPath << "\n";
    }
}

// Seeds the run from --load-network (or the design's linked network). False: fatal error printed.
bool seedFromNetwork(const RobotDesign& design, const TrainTarget& target, CliOptions& o, SimulationRunner& runner) {
    std::string err;
    NetworkFileInfo info;
    auto net = loadNetwork(o.loadNetworkPath, &info, &err);
    if (!net) {
        std::cerr << "Failed to load network: " << err << "\n";
        return false;
    }
    const ControllerLayout layout = trainTargetLayout(design, target);
    const int needIn = layout.networkInputs();
    const int needOut = layout.networkOutputs();
    if (info.inputs != needIn || info.outputs != needOut) {
        std::cerr << "Network " << o.loadNetworkPath << " has " << info.inputs << " inputs/" << info.outputs
                  << " outputs, but "
                  << (design.classicController() ? std::string("the design") : trainTargetLabel(design, target))
                  << " needs " << needIn << "/" << needOut << "\n";
        // A stale link (e.g. from before subsystems were added) is not fatal.
        if (!o.loadNetworkFromLink) return false;
        std::cerr << "Ignoring the linked network.\n";
        return true;
    }
    o.config.strategy = info.strategy;  // seeding switches strategy to the file's
    runner.setSeedNetwork(std::move(net), info);
    return true;
}

bool saveChampion(const SimulationRunner& runner, const std::string& path) {
    std::string err;
    if (!runner.saveChampion(path, &err)) {
        std::cerr << "Failed to save network: " << err << "\n";
        return false;
    }
    std::cout << "Saved best network (fitness " << runner.championFitness() << ") to " << path << "\n";
    return true;
}

}  // namespace

int runHeadless(CliOptions& o, const TerrainDesign& terrain) {
    RobotDesign design;  // default: the built-in walker
    if (!o.designPath.empty() && !design.loadFromFile(o.designPath)) {
        std::cerr << "Failed to load design " << o.designPath << "\n";
        return 1;
    }

    // Which network evolves (designs with subsystems / skill libraries).
    TrainTarget target = sanitizeTrainTarget(design, TrainTarget{});
    if (!o.trainTargetSpec.empty()) {
        std::string err;
        if (!parseTrainTarget(design, o.trainTargetSpec, target, &err)) {
            std::cerr << "--train-target: " << err << "\n";
            return 1;
        }
    }
    if (!design.classicController()) applyTrainTargetDefaults(design, target, o);

    if (o.benchSessions > 0) return benchSessions(design, target, o.config, terrain, o.benchSessions, o.benchSeconds);

    SimulationRunner runner;
    runner.setTrainTarget(target);
    if (!o.loadNetworkPath.empty() && !seedFromNetwork(design, target, o, runner)) return 1;
    runner.setTerrain(terrain);
    runner.startPopulation(design, o.config);
    if (!runner.isRunning()) {  // a frozen network is missing or does not fit
        std::cerr << "Failed to initialize simulation" << (runner.lastError().empty() ? "" : ": " + runner.lastError())
                  << "\n";
        return 1;
    }

    const EnvironmentConfig& env = o.config.env;
    if (env.procedural)
        std::cout << "Terrain: procedural " << terrainGenTypeName(env.gen.type) << " (new each generation, "
                  << env.validationTerrains << " validation terrains)\n";
    else
        std::cout << "Terrain: " << terrain.name << "\n";
    std::cout << "Running fast CPU training for " << o.generations << " generations ("
              << strategyName(o.config.strategy) << ")...\n";
    runner.runGenerations(o.generations);
    std::cout << "Training complete. Best fitness: " << (runner.strategy() ? runner.strategy()->bestFitness() : 0.0)
              << "\n";

    const bool saved = o.saveNetworkPath.empty() || saveChampion(runner, o.saveNetworkPath);
    runner.stop();
    return saved ? 0 : 1;
}

}  // namespace mech
