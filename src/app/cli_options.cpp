#include "app/cli_options.h"
#include <algorithm>
#include <cstdlib>
#include <iostream>

namespace mech {

CliOptions::CliOptions() {
    config.population = 150;
    config.duration = 7.0;
    config.timeStep = 1.0 / 60.0;
    config.gravity = Vec2(0, -9.81);
    config.generations = 0;
}

// Unknown arguments, and value flags given last without a value, are ignored.
CliAction parseCliOptions(int argc, char** argv, CliOptions& o) {
    EvolutionConfig& cfg = o.config;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];

        // Flags without a value.
        if (arg == "--help" || arg == "-h") return CliAction::Help;
        if (arg == "--editor" || arg == "-e") {  // straight to the workshop, past the main menu
            o.startInWorkshop = true;
            continue;
        }
        if (arg == "--headless") {
            o.headless = true;
            continue;
        }
        if (arg == "--check-catalog") return CliAction::CheckCatalog;
        if (arg == "--check-biomes") return CliAction::CheckBiomes;
        if (arg == "--check-art") return CliAction::CheckArt;
        if (arg == "--check-campaign") return CliAction::CheckCampaign;
        if (arg == "--explore-story") {
            o.exploreStory = true;
            continue;
        }
        if (arg == "--unlock-all") {
            o.unlockAll = true;
            continue;
        }
        if (arg == "--attempt") {
            o.attempt = true;
            o.headless = true;
            continue;
        }
        if (arg == "--gpu") {
            o.headless = true;
            std::cerr << "Note: --gpu is deprecated; running fast CPU training instead.\n";
            continue;
        }
        if (arg == "--terrain-random") {
            o.terrainRandom = true;
            continue;
        }
        if (arg == "--es-rank-ties") {
            cfg.es.tieAwareRanks = true;
            continue;
        }
        if (arg == "--es-obs-norm") {
            cfg.es.obsNormalization = true;
            continue;
        }
        if (arg == "--edit-terrain") {
            o.editTerrain = true;
            continue;
        }
        if (arg == "--screenshot-run") {
            o.shot.run = true;
            continue;
        }
        if (arg == "--screenshot-attempt") {
            o.shot.attempt = true;
            continue;
        }

        // Flags with a value: is() consumes it, so at most one line below matches.
        if (i + 1 >= argc) continue;
        const char* value = argv[i + 1];
        auto is = [&](const char* flag) {
            if (arg != flag) return false;
            ++i;
            return true;
        };
        if (is("--check-design")) {
            o.checkDesignPath = value;
            return CliAction::CheckDesign;
        }
        if (is("--check-level")) {
            o.checkDesignPath = value;
            return CliAction::CheckLevel;
        }
        // Mode and window
        if (is("--generations")) o.generations = std::stoi(value);
        if (is("--width")) o.width = std::stoi(value);
        if (is("--height")) o.height = std::stoi(value);
        if (is("--threads")) o.threads = std::stoi(value);
        if (is("--bench-sessions")) {
            o.benchSessions = std::max(1, std::stoi(value));
            o.headless = true;
        }
        if (is("--bench-seconds")) o.benchSeconds = std::max(1.0, std::stod(value));
        // Files
        if (is("--design")) o.designPath = value;
        if (is("--load-network")) o.loadNetworkPath = value;
        if (is("--save-network")) o.saveNetworkPath = value;
        if (is("--train-target")) o.trainTargetSpec = value;
        if (is("--attempt-seed")) {
            o.attemptSeed = std::strtoull(value, nullptr, 10);
            o.attemptSeedGiven = true;
        }
        if (is("--attempt-assists")) o.attemptAssists = value;
        if (is("--attempt-pilot")) o.attemptPilot = value;
        if (is("--pack-robot")) o.packRobotPath = value;
        if (is("--unpack-robot")) o.unpackRobotPath = value;
        if (is("--profile")) o.profileDir = value;
        if (is("--screenshot-screen")) o.shot.screen = value;
        if (is("--fitness")) o.fitnessPath = value;
        // Terrain
        if (is("--terrain")) o.terrainPath = value;
        if (is("--terrain-gen")) o.terrainGenSpec = value;
        if (is("--save-terrain")) o.saveTerrainPath = value;
        if (is("--biome")) o.biome = value;
        if (is("--curriculum")) o.curriculumSpec = value;
        if (is("--validate-every")) cfg.env.validateEvery = std::max(1, std::stoi(value));
        // Training parameters
        if (is("--strategy")) o.strategy = value;
        if (is("--lr")) cfg.es.learningRate = std::stod(value);
        if (is("--sigma")) cfg.es.sigma = std::stod(value);
        if (is("--hidden")) cfg.es.hiddenSize = std::stoi(value);
        if (is("--hidden2")) cfg.es.hiddenSize2 = std::clamp(std::stoi(value), 0, 256);
        if (is("--duration")) cfg.duration = std::max(0.5, std::stod(value));
        if (is("--population")) cfg.population = std::max(2, std::stoi(value));
        if (is("--mutation")) cfg.neat.mutationChance = std::clamp(std::stod(value), 0.0, 1.0);
        if (is("--crossover")) cfg.neat.percentBreeding = std::clamp(std::stod(value), 0.0, 1.0);
        if (is("--parent-pool")) cfg.neat.breedingPoolPercentage = std::clamp(std::stod(value), 0.01, 1.0);
        // Screenshots
        if (is("--screenshot")) o.shot.path = value;
        if (is("--screenshot-frames")) o.shot.frames = std::max(1, std::stoi(value));
        if (is("--screenshot-select")) o.shot.select = value;
        if (is("--screenshot-edit")) o.shot.edit = value;
        if (is("--screenshot-place")) o.shot.place = value;
        if (is("--screenshot-camera")) o.shot.camera = value;
        if (is("--screenshot-tooltip")) o.shot.tooltip = value;
        if (is("--screenshot-tab")) o.shot.tab = value;
        if (is("--screenshot-menu")) o.shot.menu = value;
        if (is("--screenshot-skills")) o.shot.skills = value;
        if (is("--screenshot-fitness")) o.shot.fitness = value;
        if (is("--screenshot-test")) o.shot.testKeys = value;
        if (is("--screenshot-sessions")) o.shot.sessions = std::atoi(value);
        if (is("--screenshot-view")) o.shot.viewSession = std::atoi(value);
        if (is("--play-talk")) o.playTalkPath = value;
        if (is("--explore")) o.explorePath = value;
        if (is("--explore-script")) o.exploreScript = value;
        if (is("--explore-door")) o.exploreDoor = value;
        if (is("--talk-id")) o.talkId = std::atoi(value);
        if (is("--talk-choices")) o.talkChoices = value;
        if (is("--talk-story")) o.talkStory = value;
    }
    if (!o.playTalkPath.empty()) return CliAction::PlayTalk;
    if (!o.explorePath.empty() && o.shot.path.empty()) return CliAction::Explore;
    return CliAction::Run;
}

void printUsage() {
    std::cout << "NeuralMech CPP - NEAT Robot Evolution (OpenGL)\n"
              << "Usage: neuralmech [options]\n"
              << "  --headless       Run without a window (fast CPU training)\n"
              << "  (no mode flag)   The game: main menu, levels (levels/ and the profile's), workshop\n"
              << "  --editor, -e     Start in the workshop (robot editor), past the main menu\n"
              << "  --profile DIR    The player's folder: progress.json, levels/ (default: per-user app data)\n"
              << "  --generations N  Number of generations to train\n"
              << "  --strategy S     Evolution strategy: es/openai_es (default) or neat\n"
              << "  --lr V           ES learning rate (default 0.02)\n"
              << "  --sigma V        ES noise sigma (default 0.1)\n"
              << "  --hidden N       ES hidden size (default 32)\n"
              << "  --hidden2 N      ES second hidden layer (default 0 = none)\n"
              << "  --es-rank-ties   ES: equal fitnesses share one rank (no noise step on a plateau)\n"
              << "  --es-obs-norm    ES: scale inputs by their running mean / std (saved with the network)\n"
              << "  --threads N      Simulation threads (default: performance cores)\n"
              << "  --bench-sessions N  Benchmark N concurrent training sessions (--population each) against\n"
              << "                   one run of their total population; --bench-seconds S (default 20)\n"
              << "  --design FILE    Robot design JSON (default: built-in walker)\n"
              << "  --load-network F Seed --headless training from a saved network JSON\n"
              << "  --save-network F Save the best network to F after --headless training\n"
              << "                   (default with --train-target: the target's file in the design)\n"
              << "  --train-target T Network to evolve in a design with subsystems/skills; others\n"
              << "                   stay frozen: SUB (single network), SUB:master, SUB:skill:NAME\n"
              << "                   (SUB = main or a subsystem name; default main)\n"
              << "  --terrain FILE   Terrain JSON (neuralmech-terrain); default: flat 40 m ground\n"
              << "  --terrain-gen S  Generate terrain, e.g. hills,seed=3,difficulty=0.4,length=40\n"
              << "                   types: flat hills stairs gaps rubble slope mixed\n"
              << "  --biome NAME     Look of the terrain, whatever built it: a gfx/NAME_tileset.png (underground,\n"
              << "                   desert, ...) or none (flat colours)\n"
              << "                   items=N scatters N collectibles, goal=1 adds a goal zone, enemies=N scatters N\n"
              << "                   practice targets, crates=N drops N crates to deliver to the end (each with its\n"
              << "                   objective), spawners=N adds N areas where targets pop up at places that change\n"
              << "                   every generation\n"
              << "  --attempt        Judged run, no training: the design's saved networks (--load-network F =\n"
              << "                   the main / --train-target network) try the terrain's objectives once;\n"
              << "                   prints WON or LOST(reason), exit code 0 = won, 1 = lost, 2 = could not start\n"
              << "  --attempt-seed N Seed of the level's per-attempt variation (default 1; also the editor's\n"
              << "                   first attempt, which otherwise picks one by the clock)\n"
              << "  --attempt-assists LIST  Assists to spend in --attempt, e.g. \"1.5:waypoint:6:1,4:recover,5:extra_time\"\n"
              << "                   (TIME:waypoint:X:Y | TIME:air_strike:X:Y | TIME:recover | TIME:extra_time,\n"
              << "                   times in attempt seconds)\n"
              << "  --attempt-pilot LIST  Skills to force in --attempt on a piloted level, as a player's test keys\n"
              << "                   would: \"0:walk_left,3.5:walk_right,8:-\" (TIME:[CONTROLLER/]SKILL, - = hands off)\n"
              << "  --terrain-random New procedural terrain every generation (type/length from\n"
              << "                   --terrain-gen, default hills); champion picked on fixed\n"
              << "                   validation terrains\n"
              << "  --curriculum A:B:N  With --terrain-random: difficulty A -> B over N generations\n"
              << "  --validate-every N  Generations between validation runs (default 5)\n"
              << "  --edit-terrain   Start the editor in terrain edit mode (Tab toggles)\n"
              << "  --save-terrain F Write the selected/generated terrain to F and exit\n"
              << "  --screenshot F   Editor: save a PNG of the window after N frames, then quit\n"
              << "  --screenshot-frames N  Frames before the screenshot (default 60)\n"
              << "  --screenshot-run Start a run before taking the screenshot\n"
              << "  --screenshot-edit OPS  Level Designer gestures, ';'-separated: mode:NAME select:REF add:REF\n"
              << "                   grab:HANDLE:DX:DY place:WHAT:X:Y click:X:Y drag:X0:Y0:X1:Y1 move:X:Y key:NAME\n"
              << "                   pick:LIST:VALUE do:ACTION snap:STEP save:FILE (see AGENTS.md)\n"
              << "  --screenshot-select ID[:H:DX:DY]  Select part ID (and drag handle H by DX,DY); tID[:DX:DY] = "
                 "thruster;\n"
              << "                   jID[:DX:DY] = piston/wheel joint (drags its axis handle);\n"
              << "                   xID / yID / sID = contact sensor / ray sensor / scanner;\n"
              << "                   cID = controller (0 = main)\n"
              << "  --screenshot-tooltip NAME  Show a properties field/button tooltip (e.g. jointMaxSpeed, "
                 "act:jointType)\n"
              << "  --screenshot-tab T   Show right-panel tab T: robot | train | terrain | render\n"
              << "  --screenshot-sessions N  Train the first N skills/slots in background sessions\n"
              << "  --screenshot-view K  View session K in the main window (halfway through)\n"
              << "  --screenshot-skills SEL  Open the Skills & Sessions window; SEL = a slot (main:skill:walk), sK "
                 "(session K) or -\n"
              << "  --screenshot-fitness P  Open the fitness editor; P = a preset to load first (Jump) or -,\n"
              << "                     P:part:ROW also opens the part chooser of term row ROW\n"
              << "  --screenshot-menu M  Open top menu M: file | edit | simulate | view | terrain; in the Level\n"
              << "                     Designer: level | edit | view\n"
              << "  --screenshot-screen S    Open a game screen: menu, levels, brief:L or play:L (L = level id or number)\n"
              << "  --screenshot-attempt     Attempt the terrain's level (Simulate > Attempt Level) before the screenshot\n"
              << "  --screenshot-test K1,K2  Start a test drive and press those test keys at evenly spaced frames\n"
              << "  --check-design F Print the design's network inputs/outputs (stderr) and its\n"
              << "                   re-saved JSON (stdout), then exit\n"
              << "  --screenshot-place OPS  Place catalog parts first, ';'-separated: ID:X:Y (a click at X,Y with\n"
              << "                   that part armed), clear (empty design), save:FILE, find:TEXT (library filter), arm:ID\n"
              << "  --screenshot-camera X:Y:H  Canvas looks at X,Y and shows H metres above and below it\n"
              << "  --check-catalog  List the part catalog (parts/*.json): cost, parts, art files; exit 1 on a problem\n"
              << "  --check-biomes   List the biomes (gfx/*_tileset.png + *_biome.json): sky, layers, decor; exit 1 on a problem\n"
              << "  --check-art      List the scenery pictures (gfx/scenery/*.png) with their size in metres; exit 1 on a problem\n"
              << "  --check-campaign List the campaign (levels/campaign.json): order, unlocks, part rewards, training\n"
              << "                   courses, starter robots; exit 1 on a problem\n"
              << "  --unlock-all     Every campaign level open and every catalog part free (testing)\n"
              << "  --pack-robot OUT Write the --design file and every file it links to (networks, slot\n"
              << "                   courses) as one shareable file, then exit\n"
              << "  --unpack-robot F Unpack such a file into the profile's robots/ folder (see --profile),\n"
              << "                   print the design's path, then exit\n"
              << "  --check-level F  Print what is wrong with a terrain file's level and whether its author\n"
              << "                   has won it (verified), then exit (0 fine, 1 a problem)\n"
              << "  --explore F      Walk a location file by script, without a window, then exit: --explore-script\n"
              << "                   \"right:2;jump:right:1;use;choose:1;next;wait:1;print\", --explore-door NAME (the\n"
              << "                   exit to arrive at), --talk-story EFFECTS (applied to the story first),\n"
              << "                   --explore-story (the profile's story.json instead of a scratch story: what is\n"
              << "                   bought is written and installed into the profile's robots/)\n"
              << "  --play-talk F    Play a conversation of a level file as text, then exit: --talk-id N (default: the\n"
              << "                   first), --talk-choices \"2,1\" (the reply taken at each choice; default 1),\n"
              << "                   --talk-story \"set:met, credits:+5\" (effects applied to the story first)\n"
              << "  --fitness FILE   Fitness config JSON for --headless, or a preset's name such as Terrain or\n"
              << "                   Objectives (default: max height x10)\n"
              << "  --duration S     Episode length in seconds (default 7)\n"
              << "  --population N   Population size for --headless (default 150)\n"
              << "  --mutation P     NEAT: chance a crossover child is also mutated (default 1)\n"
              << "  --crossover P    NEAT: share of offspring made by crossover (default 0.7)\n"
              << "  --parent-pool P  NEAT: best share of each species used as parents (default 0.5)\n"
              << "  --width N        Window width\n"
              << "  --height N       Window height\n";
}

}  // namespace mech
