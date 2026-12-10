#include "app/design_setup.h"
#include "robot/controller_layout.h"
#include "robot/robot_design.h"
#include "terrain/terrain_generator.h"
#include "training/slot_setup.h"
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iostream>

namespace mech {

namespace {

// Value of the first `flag` on the command line (null if absent).
const char* firstFlagValue(int argc, char** argv, const char* flag) {
    for (int i = 1; i + 1 < argc; ++i)
        if (std::string(argv[i]) == flag) return argv[i + 1];
    return nullptr;
}

// The own settings of the first --train-target that names a slot of `design` (null if none does).
const SlotSetup* trainTargetSetup(int argc, char** argv, const RobotDesign& design) {
    for (int i = 1; i + 1 < argc; ++i) {
        TrainTarget t;
        if (std::string(argv[i]) != "--train-target" || !parseTrainTarget(design, argv[i + 1], t)) continue;
        return slotSetupRef(design, t);
    }
    return nullptr;
}

// Sets `target` to `linked` unless a flag already set it or the linked file is gone.
void useLinkedFile(std::string& target, const std::string& linked, const char* what) {
    if (!target.empty() || linked.empty()) return;
    if (!std::ifstream(linked).good()) {
        std::cerr << "Linked " << what << " " << linked << " not found, skipped\n";
        return;
    }
    std::cout << "Using linked " << what << " " << linked << "\n";
    target = linked;
}

// A train target trains on its slot's own course (and its flip).
void applySlotCourse(const RobotDesign& design, CliOptions& o) {
    TrainTarget t;
    if (!parseTrainTarget(design, o.trainTargetSpec, t)) return;
    const SlotSetup& st = *slotSetupRef(design, t);
    if (!st.terrain.empty())
        useLinkedFile(o.terrainPath, st.terrain, "slot terrain");
    else if (!st.terrainGen.empty()) {
        std::cout << "Using the slot's terrain generator " << st.terrainGen << "\n";
        o.terrainGenSpec = st.terrainGen;
    }
    if (st.terrainFlip) {
        o.slotTerrainFlip = true;
        std::cout << "The slot's course is flipped\n";
    }
}

// --curriculum A:B:N. False: bad spec (error printed).
bool parseCurriculum(const std::string& spec, EnvironmentConfig::Curriculum& c) {
    double a = 0, b = 1;
    int n = 100;
    if (std::sscanf(spec.c_str(), "%lf:%lf:%d", &a, &b, &n) != 3) {
        std::cerr << "Bad --curriculum '" << spec << "' (expected start:end:generations)\n";
        return false;
    }
    c.enabled = true;
    c.start = std::clamp(a, 0.0, 1.0);
    c.end = std::clamp(b, 0.0, 1.0);
    c.generations = std::max(1, n);
    return true;
}

}  // namespace

void applyDesignTrainingDefaults(int argc, char** argv, CliOptions& o) {
    const char* designPath = firstFlagValue(argc, argv, "--design");
    if (!designPath) return;
    RobotDesign design;
    DesignLinks links;
    if (!design.loadFromFile(designPath, &links)) return;

    EvolutionConfig& cfg = o.config;
    bool generated = links.terrain.empty() && !links.terrainGen.empty();
    const char* from = nullptr;
    if (!links.trainingJson.empty() && trainingParamsFromJson(links.trainingJson, cfg)) from = "the design's";
    // A --train-target slot with its own settings (Skills & Sessions) overrides the design's.
    if (const SlotSetup* st = trainTargetSetup(argc, argv, design)) {
        if (st->ownTerrain()) generated = st->terrain.empty();
        if (!st->trainingJson.empty()) {
            cfg.env.procedural = false;  // the slot's own flag, not the design's
            if (trainingParamsFromJson(st->trainingJson, cfg)) from = "the slot's own";
        }
    }
    if (!from) return;

    if (cfg.generations > 0) o.generations = cfg.generations;
    cfg.generations = 0;
    // Editor semantics: randomizing applies to a generated terrain only.
    if (cfg.env.procedural && generated) o.terrainRandom = true;
    cfg.env.procedural = false;  // set up in buildTerrain() from terrainRandom
    std::cout << "Using " << from << " training parameters (population " << cfg.population << ", "
              << strategyName(cfg.strategy) << ")\n";
}

void applyDesignLinks(CliOptions& o) {
    if (o.designPath.empty()) return;
    RobotDesign design;
    DesignLinks links;
    if (!design.loadFromFile(o.designPath, &links)) return;

    if (o.fitnessPath.empty() && !links.fitnessJson.empty()) {
        if (o.config.fitness.fromJson(links.fitnessJson))
            std::cout << "Using the design's fitness function\n";
        else
            std::cerr << "Design's fitness function has an unknown term type, ignored\n";
    }
    if (o.loadNetworkPath.empty()) {
        useLinkedFile(o.loadNetworkPath, links.network, "network");
        o.loadNetworkFromLink = !o.loadNetworkPath.empty();
    }
    const auto noTerrainGiven = [&] { return o.terrainPath.empty() && o.terrainGenSpec.empty(); };
    if (noTerrainGiven() && !o.trainTargetSpec.empty()) applySlotCourse(design, o);
    if (noTerrainGiven()) {
        useLinkedFile(o.terrainPath, links.terrain, "terrain");
        if (o.terrainPath.empty() && links.terrain.empty() && !links.terrainGen.empty()) {
            std::cout << "Using linked terrain generator " << links.terrainGen << "\n";
            o.terrainGenSpec = links.terrainGen;
        }
    }
}

bool buildTerrain(CliOptions& o, TerrainDesign& terrain) {
    terrain = TerrainDesign::flatDefault();
    if (!o.terrainPath.empty()) {
        std::string err;
        if (!terrain.loadFromFile(o.terrainPath, &err)) {
            std::cerr << "Failed to load terrain " << o.terrainPath << ": " << err << "\n";
            return false;
        }
    }
    if (!o.terrainGenSpec.empty()) {
        GeneratorParams gp;
        std::string err;
        if (!parseGeneratorSpec(o.terrainGenSpec, gp, &err)) {
            std::cerr << "Bad --terrain-gen '" << o.terrainGenSpec << "': " << err << "\n";
            return false;
        }
        terrain = generateTerrain(gp);
    }
    if (o.slotTerrainFlip) flipTerrainInPlace(terrain);  // the slot runs its course the other way

    if (!o.terrainRandom) {
        if (o.curriculumSpec.empty()) return true;
        std::cerr << "--curriculum needs --terrain-random\n";
        return false;
    }
    EnvironmentConfig& env = o.config.env;
    env.procedural = true;
    if (!o.terrainGenSpec.empty()) {
        parseGeneratorSpec(o.terrainGenSpec, env.gen);  // already validated above
        if (o.slotTerrainFlip) env.gen.mirror = !env.gen.mirror;
        env.seed = env.gen.seed;
    } else {
        env.gen.type = TerrainGenType::Hills;
    }
    return o.curriculumSpec.empty() || parseCurriculum(o.curriculumSpec, env.curriculum);
}

}  // namespace mech
