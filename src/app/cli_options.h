#pragma once
#include "evolution/evolution_config.h"
#include <optional>
#include <string>

namespace mech {

// --screenshot* flags: drive the editor without interaction and save one frame (see AGENTS.md).
struct ScreenshotOptions {
    std::string path;  // "" = no screenshot
    int frames = 60;  // frames to render first
    bool run = false;  // start a run before the screenshot
    std::string select, tooltip, tab, menu, skills, testKeys, fitness;
    int sessions = 0, viewSession = 0;
};

// Everything the command line can set. Paths are "" while not given; design links fill them in
// later (applyDesignLinks) without overriding explicit flags.
struct CliOptions {
    bool headless = false;
    int generations = 100;
    int width = 1000, height = 700;
    std::optional<int> threads;
    std::string strategy;  // "": the design's training strategy; es / openai_es; anything else = NEAT

    std::string designPath, loadNetworkPath, saveNetworkPath, trainTargetSpec, fitnessPath;
    bool loadNetworkFromLink = false;  // loadNetworkPath came from the design, not from a flag

    std::string terrainPath, terrainGenSpec, saveTerrainPath, curriculumSpec;
    bool terrainRandom = false;
    bool slotTerrainFlip = false;  // the --train-target slot runs its course mirrored
    bool editTerrain = false;

    int benchSessions = 0;  // --bench-sessions (> 0 = benchmark mode)
    double benchSeconds = 20.0;
    std::string checkDesignPath;
    ScreenshotOptions shot;

    // Headless training setup: population 150, 7 s episodes, then the design's saved training
    // parameters (applyDesignTrainingDefaults), then flags.
    EvolutionConfig config;

    CliOptions();
};

// What the command line asks for besides a normal run. Help and CheckDesign stop the parse at
// that flag (later flags are not read).
enum class CliAction { Run, Help, CheckDesign };
CliAction parseCliOptions(int argc, char** argv, CliOptions& o);
void printUsage();

}  // namespace mech
