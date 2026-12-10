#include <fstream>
#include "sim/simulation.h"
#include "editor/editor.h"
#include "util/thread_pool.h"
#include "terrain/terrain.h"
#include "terrain/terrain_generator.h"
#include "robot/input_layout.h"
#include "robot/controller_layout.h"
#include "robot/robot_brain.h"
#include "util/key_names.h"
#include <iostream>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <thread>

using namespace mech;

// Design the editor opens when no --design is given (if the file exists).
static const char* kDefaultEditorDesign = "examples/example_robot.json";

// --check-design: every controller's layouts and the state of its network files.
static void printControllers(const RobotDesign& d) {
    auto fileState = [](const std::string& path, const ControllerLayout& L) -> std::string {
        if (path.empty()) return "(no file)";
        if (!networkFileExists(path)) return path + "  (not trained yet)";
        std::string err;
        if (!loadControllerNetwork(path, L, &err)) return path + "  INVALID: " + err;
        return path + "  ok";
    };
    auto printLayout = [](const char* what, const ControllerLayout& L) {
        char hex[16];
        std::snprintf(hex, sizeof hex, "%08x", (unsigned)L.hash());
        std::cerr << "  " << what << ": " << L.inputCount() << " inputs, " << L.outputCount() << " outputs (network "
                  << L.networkInputs() << "/" << L.networkOutputs() << "), layout " << hex << "\n";
        for (auto& n : L.inNames) std::cerr << "    in  " << n << "\n";
        for (auto& n : L.outNames) std::cerr << "    out " << n << "\n";
    };
    for (int id : d.subsystemIds()) {
        const DesignSubsystem& s = *d.findSubsystem(id);
        const bool sw = s.mode == DesignSubsystem::Mode::Switched;
        std::cerr << "controller " << s.name << " (id " << id << ", " << (sw ? "switched" : "single") << ", scope "
                  << (s.scope == DesignSubsystem::Scope::All ? "all" : "own") << ")\n";
        const ControllerLayout drv = buildControllerLayout(d, id, ControllerRole::Driver);
        printLayout(sw ? "skills" : "network", drv);
        if (!sw) {
            std::cerr << "  file " << fileState(s.network, drv) << "\n";
            continue;
        }
        const ControllerLayout mst = buildControllerLayout(d, id, ControllerRole::Master);
        printLayout("master", mst);
        std::cerr << "  master file " << fileState(s.master, mst) << "\n";
        for (auto& sk : s.skills) std::cerr << "  skill '" << sk.name << "' " << fileState(sk.network, drv) << "\n";
    }
    for (const TestKey& k : d.testKeys) {
        const DesignSubsystem* s = d.findSubsystem(k.subsystem);
        std::cerr << "test key " << keyName(k.key) << " -> " << (s ? s->name : "?") << " "
                  << (k.isAuto()        ? std::string("auto")
                      : k.skill.empty() ? "file " + k.network
                                        : "skill '" + k.skill + "'")
                  << (k.hold ? " (hold)" : " (latch)");
        if (!k.skill.empty() && s &&
            std::none_of(s->skills.begin(), s->skills.end(), [&](const DesignSkill& sk) { return sk.name == k.skill; }))
            std::cerr << "  UNKNOWN SKILL";
        if (k.skill.empty() && !k.network.empty() && s) {
            const ControllerLayout drv = buildControllerLayout(d, k.subsystem, ControllerRole::Driver);
            std::cerr << "  " << fileState(k.network, drv);
        }
        std::cerr << "\n";
    }
    for (const TestDefault& td : d.testDefaults) {
        const DesignSubsystem* s = d.findSubsystem(td.subsystem);
        std::cerr << "test default " << (s ? s->name : "?") << " -> ";
        if (td.kind == TestDefault::Kind::None)
            std::cerr << "none (idle)";
        else if (td.kind == TestDefault::Kind::Skill) {
            std::cerr << "skill '" << td.skill << "'";
            if (s && std::none_of(s->skills.begin(), s->skills.end(),
                                  [&](const DesignSkill& sk) { return sk.name == td.skill; }))
                std::cerr << "  UNKNOWN SKILL";
        } else if (s) {
            std::cerr << "file " << td.network << "  "
                      << fileState(td.network, buildControllerLayout(d, td.subsystem, ControllerRole::Driver));
        }
        std::cerr << "\n";
    }
    std::cerr << "train targets:";
    for (auto& t : allTrainTargets(d)) std::cerr << " " << trainTargetLabel(d, t);
    std::cerr << "\n";
}

// --bench-sessions N: how fast N concurrent training sessions (the editor's
// Skills & Sessions, Fast) simulate, against one runner with their total population.
static int benchSessions(const RobotDesign& design, const TrainTarget& target, EvolutionConfig cfg,
                         const TerrainDesign& terrain, int sessions, double seconds) {
    using clock = std::chrono::steady_clock;
    cfg.generations = 0;  // run until stopped
    const int pop = cfg.population;
    std::cout << "Benchmark: " << sessions << " sessions x population " << pop << " vs one runner of " << sessions * pop
              << ", " << seconds << " s each, " << ThreadPool::sharedThreadCount() << " threads\n";

    // One runner, like the main window (up to 64 worlds), stepped on this thread.
    double singleRate = 0;
    {
        SimulationRunner r;
        r.setQuiet(true);
        r.setWorldCap(64);
        r.setTerrain(terrain);
        r.setTrainTarget(target);
        EvolutionConfig big = cfg;
        big.population = sessions * pop;
        r.startPopulation(design, big);
        if (!r.isRunning()) {
            std::cerr << "Cannot start: " << r.lastError() << "\n";
            return 1;
        }
        const auto t0 = clock::now();
        double evolveSec = 0;  // steps that ended a generation (serial evolution + respawn)
        const long long steps0 = r.robotSteps();
        while (std::chrono::duration<double>(clock::now() - t0).count() < seconds) {
            const int gen = r.generation();
            const auto s0 = clock::now();
            r.step(r.config().timeStep);
            if (r.generation() != gen) evolveSec += std::chrono::duration<double>(clock::now() - s0).count();
        }
        const double wall = std::chrono::duration<double>(clock::now() - t0).count();
        singleRate = (r.robotSteps() - steps0) / wall;
        std::cout << "  one runner:  " << (long long)singleRate << " robot-steps/s, generation " << r.generation()
                  << " (" << (long long)((r.robotSteps() - steps0) / std::max(1e-9, wall - evolveSec))
                  << " while stepping; evolution " << (int)(100 * evolveSec / wall) << "% of the time)\n";
    }

    // N background sessions, each on its own thread.
    double sesRate = 0;
    {
        SessionManager mgr;
        std::vector<TrainingSession*> list;
        for (int i = 0; i < sessions; ++i) {
            TrainingSession::Setup s;
            s.design = design;
            s.target = target;
            s.config = cfg;
            s.terrain = terrain;
            std::string err;
            TrainingSession* ts =
                mgr.start("bench " + std::to_string(i + 1), std::move(s), TrainingSession::Speed::Fast, &err);
            if (!ts) {
                std::cerr << "Cannot start session " << i + 1 << ": " << err << "\n";
                return 1;
            }
            list.push_back(ts);
        }
        // Time stepping only: wait until every session has built its population.
        for (TrainingSession* ts : list)
            while (ts->snapshot().state == SessionSnapshot::State::Starting)
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
        long long steps = 0;
        for (TrainingSession* ts : list) {
            auto lk = ts->lockForUi();
            steps -= ts->runner().robotSteps();
        }
        const auto t0 = clock::now();
        std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
        std::string gens;
        int worlds = 0;
        for (TrainingSession* ts : list) {
            auto lk = ts->lockForUi();
            steps += ts->runner().robotSteps();
            worlds += ts->runner().worldCap();
            gens += (gens.empty() ? "" : " ") + std::to_string(ts->runner().generation());
            ts->runner().stop();
        }
        const double wall = std::chrono::duration<double>(clock::now() - t0).count();
        sesRate = steps / wall;
        std::cout << "  " << sessions << " sessions: " << (long long)sesRate << " robot-steps/s, generations " << gens
                  << ", world caps total " << worlds << "\n";
        SimulationRunner none;
        mgr.clear(none);
    }
    std::cout << "  sessions / one runner = " << (singleRate > 0 ? sesRate / singleRate : 0) << "\n";
    return 0;
}

int main(int argc, char** argv) {
    bool headless = false;
    int generations = 100, width = 1000, height = 700;
    std::string strategyArg;  // empty: the design's training strategy, else NEAT
    std::string designPath, loadNetworkPath, saveNetworkPath, trainTargetSpec;
    bool loadNetworkFromLink = false;
    std::string terrainPath, terrainGenSpec, fitnessPath, saveTerrainPath, screenshotPath;
    int screenshotFrames = 60;
    bool screenshotRun = false;
    std::string screenshotSelect, screenshotTooltip, screenshotTab, screenshotMenu;
    int screenshotSessions = 0, screenshotView = 0;
    std::string screenshotSkills, screenshotTest;
    bool terrainRandom = false;
    bool slotTerrainFlip = false;  // --train-target slot runs its course mirrored
    int benchSessionCount = 0;  // --bench-sessions
    double benchSeconds = 20.0;
    bool editTerrain = false;
    std::string curriculumSpec;
    EvolutionConfig headlessConfig;
    headlessConfig.population = 150;
    headlessConfig.duration = 7.0;
    headlessConfig.timeStep = 1.0 / 60.0;
    headlessConfig.gravity = Vec2(0, -9.81);
    headlessConfig.generations = 0;

    // Training parameters saved in the design are the defaults; flags parsed below override them.
    for (int i = 1; i + 1 < argc; ++i) {
        if (std::string(argv[i]) != "--design") continue;
        RobotDesign peek;
        DesignLinks links;
        if (!peek.loadFromFile(argv[i + 1], &links)) break;
        bool generated = links.terrain.empty() && !links.terrainGen.empty();
        const char* from = nullptr;
        if (!links.trainingJson.empty() && trainingParamsFromJson(links.trainingJson, headlessConfig))
            from = "the design's";
        // A --train-target slot with its own settings (Skills & Sessions) overrides the design's.
        for (int j = 1; j + 1 < argc; ++j) {
            TrainTarget t;
            if (std::string(argv[j]) != "--train-target" || !parseTrainTarget(peek, argv[j + 1], t)) continue;
            const DesignSubsystem* sub = peek.findSubsystem(t.subsystem);
            const SlotSetup& st = t.role == TrainTarget::Role::Skill ? sub->skills[t.skill].setup : sub->ctrlSetup;
            if (st.ownTerrain()) generated = st.terrain.empty();
            if (!st.trainingJson.empty()) {
                headlessConfig.env.procedural = false;  // the slot's own flag, not the design's
                if (trainingParamsFromJson(st.trainingJson, headlessConfig)) from = "the slot's own";
            }
            break;
        }
        if (from) {
            if (headlessConfig.generations > 0) generations = headlessConfig.generations;
            headlessConfig.generations = 0;
            // Editor semantics: randomizing applies to a generated terrain only.
            if (headlessConfig.env.procedural && generated) terrainRandom = true;
            headlessConfig.env.procedural = false;  // set up below from terrainRandom
            std::cout << "Using " << from << " training parameters (population " << headlessConfig.population << ", "
                      << strategyName(headlessConfig.strategy) << ")\n";
        }
        break;
    }

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--headless")
            headless = true;
        else if (arg == "--gpu") {
            headless = true;
            std::cerr << "Note: --gpu is deprecated; running fast CPU training instead.\n";
        } else if (arg == "--editor" || arg == "-e") {
        } else if (arg == "--generations" && i + 1 < argc)
            generations = std::stoi(argv[++i]);
        else if (arg == "--width" && i + 1 < argc)
            width = std::stoi(argv[++i]);
        else if (arg == "--height" && i + 1 < argc)
            height = std::stoi(argv[++i]);
        else if (arg == "--strategy" && i + 1 < argc)
            strategyArg = argv[++i];
        else if (arg == "--lr" && i + 1 < argc)
            headlessConfig.es.learningRate = std::stod(argv[++i]);
        else if (arg == "--sigma" && i + 1 < argc)
            headlessConfig.es.sigma = std::stod(argv[++i]);
        else if (arg == "--hidden" && i + 1 < argc)
            headlessConfig.es.hiddenSize = std::stoi(argv[++i]);
        else if (arg == "--design" && i + 1 < argc)
            designPath = argv[++i];
        else if (arg == "--load-network" && i + 1 < argc)
            loadNetworkPath = argv[++i];
        else if (arg == "--save-network" && i + 1 < argc)
            saveNetworkPath = argv[++i];
        else if (arg == "--train-target" && i + 1 < argc)
            trainTargetSpec = argv[++i];
        else if (arg == "--threads" && i + 1 < argc)
            ThreadPool::setSharedThreadCount(std::stoi(argv[++i]));
        else if (arg == "--bench-sessions" && i + 1 < argc) {
            benchSessionCount = std::max(1, std::stoi(argv[++i]));
            headless = true;
        } else if (arg == "--bench-seconds" && i + 1 < argc)
            benchSeconds = std::max(1.0, std::stod(argv[++i]));
        else if (arg == "--terrain" && i + 1 < argc)
            terrainPath = argv[++i];
        else if (arg == "--terrain-gen" && i + 1 < argc)
            terrainGenSpec = argv[++i];
        else if (arg == "--fitness" && i + 1 < argc)
            fitnessPath = argv[++i];
        else if (arg == "--save-terrain" && i + 1 < argc)
            saveTerrainPath = argv[++i];
        else if (arg == "--terrain-random")
            terrainRandom = true;
        else if (arg == "--edit-terrain")
            editTerrain = true;
        else if (arg == "--curriculum" && i + 1 < argc)
            curriculumSpec = argv[++i];
        else if (arg == "--validate-every" && i + 1 < argc)
            headlessConfig.env.validateEvery = std::max(1, std::stoi(argv[++i]));
        else if (arg == "--screenshot" && i + 1 < argc)
            screenshotPath = argv[++i];
        else if (arg == "--screenshot-frames" && i + 1 < argc)
            screenshotFrames = std::max(1, std::stoi(argv[++i]));
        else if (arg == "--screenshot-run")
            screenshotRun = true;
        else if (arg == "--screenshot-select" && i + 1 < argc)
            screenshotSelect = argv[++i];
        else if (arg == "--screenshot-tooltip" && i + 1 < argc)
            screenshotTooltip = argv[++i];
        else if (arg == "--screenshot-sessions" && i + 1 < argc)
            screenshotSessions = std::atoi(argv[++i]);
        else if (arg == "--screenshot-view" && i + 1 < argc)
            screenshotView = std::atoi(argv[++i]);
        else if (arg == "--screenshot-skills" && i + 1 < argc)
            screenshotSkills = argv[++i];
        else if (arg == "--screenshot-test" && i + 1 < argc)
            screenshotTest = argv[++i];
        else if (arg == "--screenshot-tab" && i + 1 < argc)
            screenshotTab = argv[++i];
        else if (arg == "--screenshot-menu" && i + 1 < argc)
            screenshotMenu = argv[++i];
        else if (arg == "--duration" && i + 1 < argc)
            headlessConfig.duration = std::max(0.5, std::stod(argv[++i]));
        else if (arg == "--population" && i + 1 < argc)
            headlessConfig.population = std::max(2, std::stoi(argv[++i]));
        else if (arg == "--mutation" && i + 1 < argc)
            headlessConfig.neat.mutationChance = std::clamp(std::stod(argv[++i]), 0.0, 1.0);
        else if (arg == "--crossover" && i + 1 < argc)
            headlessConfig.neat.percentBreeding = std::clamp(std::stod(argv[++i]), 0.0, 1.0);
        else if (arg == "--parent-pool" && i + 1 < argc)
            headlessConfig.neat.breedingPoolPercentage = std::clamp(std::stod(argv[++i]), 0.01, 1.0);
        else if (arg == "--check-design" && i + 1 < argc) {
            // Print a design's network channels to stderr and its re-serialized JSON to stdout.
            RobotDesign d;
            DesignLinks links;
            if (!d.loadFromFile(argv[++i], &links)) return 1;
            if (!links.fitnessJson.empty()) std::cerr << "fitness (embedded) " << links.fitnessJson;
            if (!links.terrain.empty()) std::cerr << "link terrain " << links.terrain << "\n";
            if (!links.terrainGen.empty()) std::cerr << "link terrain-gen " << links.terrainGen << "\n";
            if (!links.network.empty()) std::cerr << "link network " << links.network << "\n";
            const auto in = buildInputLayout(d);
            const auto out = buildOutputLayout(d);
            std::cerr << "inputs " << in.size() << " (network " << std::max(4, d.inputCountNeeded()) << ")\n";
            for (auto& c : in) std::cerr << "  in  " << c.name << "\n";
            std::cerr << "outputs " << out.size() << " (network " << std::max(1, d.outputCountNeeded()) << ")\n";
            for (auto& c : out) std::cerr << "  out " << c.name << "\n";
            if (!d.classicController()) printControllers(d);
            std::cout << d.toJsonString();
            return 0;
        } else if (arg == "--help" || arg == "-h") {
            std::cout
                << "NeuralMech CPP - NEAT Robot Evolution (OpenGL)\n"
                << "Usage: neuralmech [options]\n"
                << "  --headless       Run without a window (fast CPU training)\n"
                << "  --editor, -e     Start in Robot Editor mode\n"
                << "  --generations N  Number of generations to train\n"
                << "  --strategy S     Evolution strategy: es/openai_es (default) or neat\n"
                << "  --lr V           ES learning rate (default 0.02)\n"
                << "  --sigma V        ES noise sigma (default 0.1)\n"
                << "  --hidden N       ES hidden size (default 32)\n"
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
                << "  --screenshot-menu M  Open top menu M: file | edit | simulate | view | terrain\n"
                << "  --screenshot-test K1,K2  Start a test drive and press those test keys at evenly spaced frames\n"
                << "  --check-design F Print the design's network inputs/outputs (stderr) and its\n"
                << "                   re-saved JSON (stdout), then exit\n"
                << "  --fitness FILE   Fitness config JSON for --headless (default: max height x10)\n"
                << "  --duration S     Episode length in seconds (default 7)\n"
                << "  --population N   Population size for --headless (default 150)\n"
                << "  --mutation P     NEAT: chance a crossover child is also mutated (default 1)\n"
                << "  --crossover P    NEAT: share of offspring made by crossover (default 0.7)\n"
                << "  --parent-pool P  NEAT: best share of each species used as parents (default 0.5)\n"
                << "  --width N        Window width\n"
                << "  --height N       Window height\n";
            return 0;
        }
    }
    // Files linked from the design (saved with it by the editor) fill in whatever
    // was not given on the command line; explicit flags win.
    if (!designPath.empty()) {
        RobotDesign peek;
        DesignLinks links;
        if (peek.loadFromFile(designPath, &links)) {
            auto use = [](std::string& target, const std::string& linked, const char* what) {
                if (!target.empty() || linked.empty()) return;
                if (!std::ifstream(linked).good()) {
                    std::cerr << "Linked " << what << " " << linked << " not found, skipped\n";
                    return;
                }
                std::cout << "Using linked " << what << " " << linked << "\n";
                target = linked;
            };
            if (fitnessPath.empty() && !links.fitnessJson.empty()) {
                if (headlessConfig.fitness.fromJson(links.fitnessJson))
                    std::cout << "Using the design's fitness function\n";
                else
                    std::cerr << "Design's fitness function has an unknown term type, ignored\n";
            }
            if (loadNetworkPath.empty()) {
                use(loadNetworkPath, links.network, "network");
                loadNetworkFromLink = !loadNetworkPath.empty();
            }
            // A train target trains on its slot's own course (and its flip) unless a terrain was given.
            if (terrainPath.empty() && terrainGenSpec.empty() && !trainTargetSpec.empty()) {
                TrainTarget t;
                if (parseTrainTarget(peek, trainTargetSpec, t)) {
                    const DesignSubsystem* sub = peek.findSubsystem(t.subsystem);
                    const SlotSetup& st =
                        t.role == TrainTarget::Role::Skill ? sub->skills[t.skill].setup : sub->ctrlSetup;
                    if (!st.terrain.empty())
                        use(terrainPath, st.terrain, "slot terrain");
                    else if (!st.terrainGen.empty()) {
                        std::cout << "Using the slot's terrain generator " << st.terrainGen << "\n";
                        terrainGenSpec = st.terrainGen;
                    }
                    if (st.terrainFlip) {
                        slotTerrainFlip = true;
                        std::cout << "The slot's course is flipped\n";
                    }
                }
            }
            if (terrainPath.empty() && terrainGenSpec.empty()) {
                use(terrainPath, links.terrain, "terrain");
                if (terrainPath.empty() && links.terrain.empty() && !links.terrainGen.empty()) {
                    std::cout << "Using linked terrain generator " << links.terrainGen << "\n";
                    terrainGenSpec = links.terrainGen;
                }
            }
        }
    }

    if (strategyArg == "es" || strategyArg == "openai_es" || strategyArg == "OpenAI-ES")
        headlessConfig.strategy = EvoStrategyType::OpenAI_ES;
    else if (!strategyArg.empty())
        headlessConfig.strategy = EvoStrategyType::NEAT;

    TerrainDesign terrain = TerrainDesign::flatDefault();
    if (!terrainPath.empty()) {
        std::string err;
        if (!terrain.loadFromFile(terrainPath, &err)) {
            std::cerr << "Failed to load terrain " << terrainPath << ": " << err << "\n";
            return 1;
        }
    }
    if (!terrainGenSpec.empty()) {
        GeneratorParams gp;
        std::string err;
        if (!parseGeneratorSpec(terrainGenSpec, gp, &err)) {
            std::cerr << "Bad --terrain-gen '" << terrainGenSpec << "': " << err << "\n";
            return 1;
        }
        terrain = generateTerrain(gp);
    }
    if (slotTerrainFlip) {  // the slot runs its course the other way
        if (terrain.generator.enabled) {
            terrain.generator.mirror = !terrain.generator.mirror;
            const std::string keepName = terrain.name;
            terrain.regenerate();
            terrain.name = keepName;
        } else {
            terrain.mirrorX(terrain.spawnX);
        }
    }
    if (terrainRandom) {
        EnvironmentConfig& env = headlessConfig.env;
        env.procedural = true;
        if (!terrainGenSpec.empty()) {
            parseGeneratorSpec(terrainGenSpec, env.gen);  // already validated above
            if (slotTerrainFlip) env.gen.mirror = !env.gen.mirror;
            env.seed = env.gen.seed;
        } else {
            env.gen.type = TerrainGenType::Hills;
        }
        if (!curriculumSpec.empty()) {
            double a = 0, b = 1;
            int n = 100;
            if (std::sscanf(curriculumSpec.c_str(), "%lf:%lf:%d", &a, &b, &n) != 3) {
                std::cerr << "Bad --curriculum '" << curriculumSpec << "' (expected start:end:generations)\n";
                return 1;
            }
            env.curriculum.enabled = true;
            env.curriculum.start = std::clamp(a, 0.0, 1.0);
            env.curriculum.end = std::clamp(b, 0.0, 1.0);
            env.curriculum.generations = std::max(1, n);
        }
    } else if (!curriculumSpec.empty()) {
        std::cerr << "--curriculum needs --terrain-random\n";
        return 1;
    }
    if (!saveTerrainPath.empty()) {
        std::string err;
        if (!terrain.saveToFile(saveTerrainPath, &err)) {
            std::cerr << "Failed to save terrain: " << err << "\n";
            return 1;
        }
        std::cout << "Saved terrain '" << terrain.name << "' to " << saveTerrainPath << "\n";
        return 0;
    }
    if (!fitnessPath.empty() && !headlessConfig.fitness.loadFromFile(fitnessPath)) {
        std::cerr << "Failed to load fitness config " << fitnessPath << "\n";
        return 1;
    }

    if (headless) {
        RobotDesign design;
        const RobotDesign* designPtr = nullptr;
        if (!designPath.empty()) {
            if (!design.loadFromFile(designPath)) {
                std::cerr << "Failed to load design " << designPath << "\n";
                return 1;
            }
            designPtr = &design;
        }
        Simulation sim;
        const RobotDesign& d = designPtr ? *designPtr : RobotDesign();
        // Which network evolves (designs with subsystems / skill libraries).
        TrainTarget target = sanitizeTrainTarget(d, TrainTarget{});
        if (!trainTargetSpec.empty()) {
            std::string err;
            if (!parseTrainTarget(d, trainTargetSpec, target, &err)) {
                std::cerr << "--train-target: " << err << "\n";
                return 1;
            }
        }
        sim.runner().setTrainTarget(target);
        const ControllerLayout targetLayout = trainTargetLayout(d, target);
        const bool controllerTarget = !d.classicController();
        if (controllerTarget) {
            const DesignSubsystem& sub = *d.findSubsystem(target.subsystem);
            std::cout << "Train target: " << trainTargetLabel(d, target) << "\n";
            // A skill trains with its own fitness unless --fitness was given.
            if (target.role == TrainTarget::Role::Skill && fitnessPath.empty()) {
                const std::string& fj = sub.skills[target.skill].fitnessJson;
                if (!fj.empty()) {
                    if (headlessConfig.fitness.fromJson(fj))
                        std::cout << "Using the skill's fitness function\n";
                    else
                        std::cerr << "Skill's fitness function has an unknown term type, ignored\n";
                }
            }
            // Default output: the target's own file in the design.
            if (saveNetworkPath.empty()) {
                saveNetworkPath = target.role == TrainTarget::Role::Skill    ? sub.skills[target.skill].network
                                  : target.role == TrainTarget::Role::Master ? sub.master
                                                                             : sub.network;
                if (!saveNetworkPath.empty()) std::cout << "Will save the result to " << saveNetworkPath << "\n";
            }
        }
        if (benchSessionCount > 0)
            return benchSessions(d, target, headlessConfig, terrain, benchSessionCount, benchSeconds);
        if (!loadNetworkPath.empty()) {
            std::string err;
            NetworkFileInfo info;
            auto net = loadNetwork(loadNetworkPath, &info, &err);
            if (!net) {
                std::cerr << "Failed to load network: " << err << "\n";
                return 1;
            }
            const int needIn = targetLayout.networkInputs();
            const int needOut = targetLayout.networkOutputs();
            if (info.inputs != needIn || info.outputs != needOut) {
                std::cerr << "Network " << loadNetworkPath << " has " << info.inputs << " inputs/" << info.outputs
                          << " outputs, but "
                          << (controllerTarget ? trainTargetLabel(d, target) : std::string("the design")) << " needs "
                          << needIn << "/" << needOut << "\n";
                // A stale link (e.g. from before subsystems were added) is not fatal.
                if (!loadNetworkFromLink) return 1;
                std::cerr << "Ignoring the linked network.\n";
                net.reset();
            }
            if (net) {
                headlessConfig.strategy = info.strategy;  // seeding switches strategy to the file's
                sim.runner().setSeedNetwork(std::move(net), info);
            }
        }
        sim.runner().setTerrain(terrain);
        if (!sim.init(width, height, headless, &headlessConfig, designPtr)) {
            std::cerr << "Failed to initialize simulation"
                      << (sim.runner().lastError().empty() ? "" : ": " + sim.runner().lastError()) << "\n";
            return 1;
        }
        if (headlessConfig.env.procedural)
            std::cout << "Terrain: procedural " << terrainGenTypeName(headlessConfig.env.gen.type)
                      << " (new each generation, " << headlessConfig.env.validationTerrains
                      << " validation terrains)\n";
        else
            std::cout << "Terrain: " << terrain.name << "\n";
        std::cout << "Running fast CPU training for " << generations << " generations ("
                  << strategyName(headlessConfig.strategy) << ")...\n";
        sim.runTraining(generations);
        double best = 0;
        if (sim.runner().strategy())
            best = sim.runner().strategy()->bestFitness();
        else if (sim.ga().bestGenome())
            best = sim.ga().bestGenome()->fitness;
        std::cout << "Training complete. Best fitness: " << best << "\n";
        if (!saveNetworkPath.empty()) {
            std::string err;
            if (!sim.runner().saveChampion(saveNetworkPath, &err)) {
                std::cerr << "Failed to save network: " << err << "\n";
                return 1;
            }
            std::cout << "Saved best network (fitness " << sim.runner().championFitness() << ") to " << saveNetworkPath
                      << "\n";
        }
        return 0;
    }

    // Default: go straight into the Robot Editor on startup.
    Editor editor;
    if (!editor.init(width, height, "NeuralMech CPP - Robot Editor")) {
        std::cerr << "Failed to initialize editor\n";
        return 1;
    }
    editor.setTerrain(terrain, terrainGenSpec.empty() ? terrainPath : std::string());
    if (!designPath.empty()) {
        // Links were already folded into the CLI paths above.
        editor.loadDesign(designPath, false, /*applyLinks=*/false);
        if (!fitnessPath.empty()) editor.loadFitness(fitnessPath);
        if (!loadNetworkPath.empty()) editor.loadNetwork(loadNetworkPath);
    } else {
        // Same search as RobotDesign::loadFromFile (cwd, then parents, e.g. when run from build/).
        // Opened untitled so saving asks for a name instead of overwriting the example.
        // Missing file: keep the built-in default robot quietly.
        const std::string name = kDefaultEditorDesign;
        for (const std::string& p : {name, "../" + name, "../../" + name, "../../../" + name})
            if (std::ifstream(p).good()) {
                editor.loadDesign(p, /*untitled=*/true);
                break;
            }
    }
    if (editTerrain) editor.toggleTerrainEdit();
    if (!screenshotPath.empty()) editor.setScreenshot(screenshotPath, screenshotFrames, screenshotRun);
    editor.debugTooltipField = screenshotTooltip;
    editor.debugSessions = screenshotSessions;
    editor.debugViewSession = screenshotView;
    editor.debugSkills = screenshotSkills;
    for (size_t p = 0; p < screenshotTest.size();) {
        size_t c = screenshotTest.find(',', p);
        if (c == std::string::npos) c = screenshotTest.size();
        if (int k = parseKeyName(screenshotTest.substr(p, c - p))) editor.debugTestKeys.push_back(k);
        p = c + 1;
    }
    if (!screenshotSelect.empty()) {
        int id = -1, h = -1;
        double dx = 0, dy = 0;
        // Test aid: a trailing ":open" opens the parent chooser of the selection.
        bool openChooser = false;
        if (screenshotSelect.size() > 5 && screenshotSelect.compare(screenshotSelect.size() - 5, 5, ":open") == 0) {
            openChooser = true;
            screenshotSelect.resize(screenshotSelect.size() - 5);
        }
        const char k = screenshotSelect[0];
        const bool alpha = k == 't' || k == 'j' || k == 'x' || k == 'y' || k == 's';
        if (std::sscanf(screenshotSelect.c_str() + (alpha ? 1 : 0), "%d:m:%lf:%lf", &id, &dx, &dy) == 3) {
            // [t|j|x|y|s]ID:m:DX:DY: snapped move drag of a part / thruster / joint anchor / sensor
            const SelType t = k == 't'   ? SelType::Thruster
                              : k == 'j' ? SelType::Joint
                              : k == 'x' ? SelType::Sensor
                              : k == 'y' ? SelType::RaySensor
                              : k == 's' ? SelType::Scanner
                                         : SelType::Part;
            editor.debugMove(t, id, Vec2(dx, dy));
        } else if (k == 'c' && std::sscanf(screenshotSelect.c_str() + 1, "%d", &id) == 1) {
            editor.debugSelect(SelType::Subsystem, id);  // controller (0 = main)
        } else if ((k == 'x' || k == 'y' || k == 's') && std::sscanf(screenshotSelect.c_str() + 1, "%d", &id) == 1) {
            editor.debugSelect(k == 'x' ? SelType::Sensor : k == 'y' ? SelType::RaySensor : SelType::Scanner, id);
        } else if (screenshotSelect[0] == 'j') {  // joint: jID[:DX:DY] drags its axis handle
            const int n = std::sscanf(screenshotSelect.c_str() + 1, "%d:%lf:%lf", &id, &dx, &dy);
            if (n >= 1) editor.debugSelectJoint(id, n >= 3, Vec2(dx, dy));
        } else if (screenshotSelect[0] == 't') {  // thruster: tID[:DX:DY] drags its rotate handle
            const int n = std::sscanf(screenshotSelect.c_str() + 1, "%d:%lf:%lf", &id, &dx, &dy);
            if (n >= 1) editor.debugSelectThruster(id, n >= 3, Vec2(dx, dy));
        } else if (std::sscanf(screenshotSelect.c_str(), "%d:%d:%lf:%lf", &id, &h, &dx, &dy) >= 1)
            editor.debugSelectPart(id, h, Vec2(dx, dy));
        if (openChooser) editor.debugOpenParentChooser();
    }
    if (!screenshotTab.empty()) {
        static const std::pair<const char*, RightTab> kTabs[] = {{"robot", RightTab::Robot},
                                                                 {"train", RightTab::Train},
                                                                 {"terrain", RightTab::Terrain},
                                                                 {"render", RightTab::Render}};
        for (auto& [name, tab] : kTabs)
            if (screenshotTab == name) editor.debugShowTab(tab);
    }
    if (!screenshotMenu.empty()) {
        static const std::pair<const char*, OpenMenu> kMenus[] = {{"file", OpenMenu::File},
                                                                  {"edit", OpenMenu::Edit},
                                                                  {"simulate", OpenMenu::Simulate},
                                                                  {"view", OpenMenu::View},
                                                                  {"terrain", OpenMenu::Terrain}};
        for (auto& [name, menu] : kMenus)
            if (screenshotMenu == name) editor.debugOpenMenu(menu);
    }
    std::cout << "=== Robot Editor Mode ===\n"
              << "Design your robot with mouse clicks/drags.\n"
              << "Top menu / toolbar for adding parts.\n"
              << "Right panel is the hierarchical properties menu for the selected part.\n"
              << "File menu Save/Load (Ctrl+S / Ctrl+O) saves/loads robot design JSON\n"
              << "Press SPACE or Run to simulate the edited robot with physics.\n";
    editor.run();
    editor.shutdown();
    return 0;
}
