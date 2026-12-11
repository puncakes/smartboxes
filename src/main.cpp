// NeuralMech: evolves neural-network controllers for 2D physics robots.
// Modes: robot editor (default), --headless training, --attempt, --check-design, --save-terrain.
#include "app/cli_options.h"
#include "app/design_setup.h"
#include "app/modes.h"
#include "game/campaign.h"
#include "util/profile.h"
#include "util/thread_pool.h"
#include <algorithm>
#include <iostream>

using namespace mech;

int main(int argc, char** argv) {
    CliOptions opts;
    // Precedence, lowest first: built-in defaults, the design's saved setup, explicit flags.
    applyDesignTrainingDefaults(argc, argv, opts);
    switch (parseCliOptions(argc, argv, opts)) {
        case CliAction::Help: printUsage(); return 0;
        case CliAction::CheckDesign: return checkDesign(opts.checkDesignPath);
        case CliAction::CheckLevel: return checkLevelFile(opts.checkDesignPath);
        case CliAction::CheckCatalog: return checkCatalog();
        case CliAction::CheckBiomes: return checkBiomes();
        case CliAction::CheckCampaign: return checkCampaignFiles();
        case CliAction::Run: break;
    }
    if (!opts.profileDir.empty()) profile::setDir(opts.profileDir);
    setCampaignUnlockAll(opts.unlockAll);
    if (!opts.packRobotPath.empty()) return packRobotFile(opts.designPath, opts.packRobotPath);
    if (!opts.unpackRobotPath.empty()) return unpackRobotFile(opts.unpackRobotPath);
    if (opts.threads) ThreadPool::setSharedThreadCount(*opts.threads);
    applyDesignLinks(opts);

    if (opts.strategy == "es" || opts.strategy == "openai_es" || opts.strategy == "OpenAI-ES")
        opts.config.strategy = EvoStrategyType::OpenAI_ES;
    else if (!opts.strategy.empty())
        opts.config.strategy = EvoStrategyType::NEAT;

    TerrainDesign terrain;
    if (!buildTerrain(opts, terrain)) return 1;
    if (!opts.biome.empty()) terrain.tileset = opts.biome == "none" ? std::string() : opts.biome;
    if (!opts.saveTerrainPath.empty()) {  // --save-terrain: write it and exit
        std::string err;
        if (!terrain.saveToFile(opts.saveTerrainPath, &err)) {
            std::cerr << "Failed to save terrain: " << err << "\n";
            return 1;
        }
        std::cout << "Saved terrain '" << terrain.name << "' to " << opts.saveTerrainPath << "\n";
        return 0;
    }
    // --fitness: a file, or the name of a preset ("Walk 1m/s", "Terrain", "Objectives", ...).
    if (!opts.fitnessPath.empty() && !opts.config.fitness.loadFromFile(opts.fitnessPath)) {
        const auto& presets = FitnessConfig::presetNames();
        if (std::find(presets.begin(), presets.end(), opts.fitnessPath) == presets.end()) {
            std::cerr << "Failed to load fitness config " << opts.fitnessPath << "\n";
            return 1;
        }
        opts.config.fitness = FitnessConfig::preset(opts.fitnessPath);
    }

    if (opts.attempt) return runAttempt(opts, terrain);
    return opts.headless ? runHeadless(opts, terrain) : runEditor(opts, terrain);
}
