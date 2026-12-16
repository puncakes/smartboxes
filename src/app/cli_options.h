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
    bool attempt = false;  // attempt the terrain's level before the screenshot
    std::string select, tooltip, tab, menu, skills, testKeys, fitness;
    std::string place;  // --screenshot-place: catalog parts to place first (see AGENTS.md)
    std::string camera;  // --screenshot-camera X:Y:H: where the canvas looks
    std::string edit;  // --screenshot-edit: scripted terrain edit gestures (TerrainEditor::debugScript)
    std::string screen;  // --screenshot-screen: game screen to open (menu, levels, brief:L, play:L)
    int sessions = 0, viewSession = 0;
    // Any flag that drives the workshop: the program then starts there, not at the main menu.
    bool workshop() const {
        return !path.empty() || run || attempt || sessions > 0 || !select.empty() || !tooltip.empty() ||
               !tab.empty() || !menu.empty() || !skills.empty() || !testKeys.empty() || !fitness.empty() || !place.empty();
    }
};

// Everything the command line can set. Paths are "" while not given; design links fill them in
// later (applyDesignLinks) without overriding explicit flags.
struct CliOptions {
    bool headless = false;
    bool attempt = false;  // --attempt: one judged run on the terrain's objectives, no training
    unsigned long long attemptSeed = 1;  // --attempt-seed: the level's per-attempt variation
    bool attemptSeedGiven = false;
    std::string attemptAssists;  // --attempt-assists "TIME:TYPE[:X:Y],..."
    std::string attemptPilot;  // --attempt-pilot "TIME:[SUB/]SKILL,TIME:-,...": skills forced at those times
    bool unlockAll = false;  // --unlock-all: every campaign level open, every catalog part free
    std::string packRobotPath;  // --pack-robot OUT: the --design file and its networks as one file, then exit
    std::string unpackRobotPath;  // --unpack-robot PACK: unpack into the profile's robots/, then exit
    int generations = 100;
    int width = 1000, height = 700;
    std::optional<int> threads;
    std::string strategy;  // "": the design's training strategy; es / openai_es; anything else = NEAT

    std::string designPath, loadNetworkPath, saveNetworkPath, trainTargetSpec, fitnessPath;
    bool loadNetworkFromLink = false;  // loadNetworkPath came from the design, not from a flag

    std::string terrainPath, terrainGenSpec, saveTerrainPath, curriculumSpec;
    std::string biome;  // --biome: the terrain's tileset, whatever built it ("none" = flat colours)
    bool terrainRandom = false;
    bool slotTerrainFlip = false;  // the --train-target slot runs its course mirrored
    bool editTerrain = false;
    bool startInWorkshop = false;  // --editor: skip the main menu
    std::string profileDir;  // --profile: the player's folder (default: per platform, see util/profile.h)

    int benchSessions = 0;  // --bench-sessions (> 0 = benchmark mode)
    double benchSeconds = 20.0;
    std::string checkDesignPath;
    std::string explorePath;  // --explore: a location walked by script
    std::string exploreScript, exploreDoor;
    bool exploreStory = false;  // --explore-story: the profile's story.json (read, written) instead of a scratch story
    std::string playTalkPath;  // --play-talk: a level file whose conversation is played as text
    int talkId = 0;  // --talk-id (0 = the first conversation)
    std::string talkChoices;  // --talk-choices "2,1": the reply taken at each choice (1-based; default 1)
    std::string talkStory;  // --talk-story: story effects applied before it starts
    ScreenshotOptions shot;

    // Headless training setup: population 150, 7 s episodes, then the design's saved training
    // parameters (applyDesignTrainingDefaults), then flags.
    EvolutionConfig config;

    CliOptions();
};

// What the command line asks for besides a normal run. Help and CheckDesign stop the parse at
// that flag (later flags are not read).
enum class CliAction { Run, Help, CheckDesign, CheckLevel, CheckCatalog, CheckBiomes, CheckCampaign, CheckArt, PlayTalk, Explore };
CliAction parseCliOptions(int argc, char** argv, CliOptions& o);
void printUsage();

}  // namespace mech
