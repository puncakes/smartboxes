// NeuralMech: evolves neural-network controllers for 2D physics robots.
// Modes: robot editor (default), --headless training, --attempt, --check-design, --save-terrain.
#include "app/cli_options.h"
#include "app/design_setup.h"
#include "app/modes.h"
#include "util/thread_pool.h"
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
        case CliAction::Run: break;
    }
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
    if (!opts.fitnessPath.empty() && !opts.config.fitness.loadFromFile(opts.fitnessPath)) {
        std::cerr << "Failed to load fitness config " << opts.fitnessPath << "\n";
        return 1;
    }

    if (opts.attempt) return runAttempt(opts, terrain);
    return opts.headless ? runHeadless(opts, terrain) : runEditor(opts, terrain);
}
