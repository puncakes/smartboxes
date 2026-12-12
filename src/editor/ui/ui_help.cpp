#include "editor/ui/ui_help.h"
#include "editor/commands/actions.h"
#include <unordered_map>

namespace mech {

const char* buttonHelp(const std::string& id) {
    // Buttons of the action table carry their tooltip there.
    if (const char* help = actionHelp(id)) return help;
    // The rest belongs to the areas with their own dispatch (sessions, controllers, test drive).
    // Train tab: training sessions.
    if (id == "act:skills")
        return "Open the Skills & Sessions window (K): every network of the robot, what it trains with, and the "
               "background training sessions.";
    if (id == "act:ses:background")
        return "Keep this run training in a background session and go back to the editable design. Find it in Skills & "
               "Sessions.";
    if (id == "act:ses:design")
        return "Go back to the editable design. The session you are watching keeps training in the background.";
    if (id == "act:terrainMirror")
        return "Mirror the terrain so the course runs the other way (generated terrains keep dir=left in their "
               "settings).";
    // Controllers: slot buttons carry "<sub>:<role>" suffixes.
    if (id.rfind("act:train:", 0) == 0)
        return "Make this network the train target: the next Run evolves it while every other network of the robot "
               "stays frozen.";
    if (id == "act:testDrive")
        return "Drive the robot by hand: every saved network runs frozen and hotkeys pick which skill or network file "
               "drives each controller. The keys, and what drives a controller when no key is active, are set in the "
               "test panel while driving. Esc releases latched keys, then stops; R respawns.";
    if (id == "act:testAttempt")
        return "Try the level for real: one robot with its saved networks (nothing is trained) runs until it "
               "completes every required objective, loses (fall, hazard zone, time limit) or the run duration ends. "
               "Test keys only work when the level's control is 'piloted'. R tries again, Esc stops. "
               "Stars: one for completing it, one for doing so unaided (no assist, no test key), one for mastery "
               "(every bonus objective, within the par time).";
    if (id == "act:testAssist:recover")
        return "Assist: put the robot back on its feet at the last checkpoint zone it reached (the spawn point "
               "until then). Items, objectives and the clock are kept. Costs the 'unaided' star.";
    if (id == "act:testAssist:extra_time")
        return "Assist: 10 more seconds on the clock. Costs the 'unaided' star.";
    if (id == "act:testAssist:air_strike")
        return "Assist: arm an air strike, then click the course: every enemy within 1.5 m of the click takes 40 "
               "damage. Click the button again to disarm. Costs the 'unaided' star.";
    if (id == "act:testRespawn")
        return "Put the robot back at the spawn point. Keys and defaults are kept. In a level attempt: try again "
               "from the start, on a new variation of the level if it has one.";
    if (id.rfind("act:testKeySet:", 0) == 0)
        return "Hotkey of this skill / network. Click, then press a letter, digit, arrow, F-key or keypad digit; Esc "
               "cancels, Del removes the key. Lit while its key drives the controller.";
    if (id.rfind("act:testKeyFile:", 0) == 0)
        return "Add another network file trained for this controller (same inputs/outputs), then press the key that "
               "switches to it.";
    if (id.rfind("act:testKeyHold:", 0) == 0)
        return "Hold: the key drives only while it is down, then the controller returns to its 'No key' driver. Latch: "
               "it stays until the key is pressed again (or another latch key of the controller).";
    if (id.rfind("act:testKeyDel:", 0) == 0) return "Remove this test key.";
    if (id.rfind("act:testDefaultOpen:", 0) == 0)
        return "What drives this controller while none of its keys is active: its master / own network, one skill, a "
               "network file, or nothing (idle, outputs stay at 0).";
    if (id.rfind("act:testDefault:", 0) == 0)
        return "Use this as the controller's driver while no key is active. None leaves it idle until a key is "
               "pressed.";
    if (id.rfind("act:slotLoad:", 0) == 0)
        return "Use an existing network file for this slot. It must have been trained on this slot's inputs/outputs.";
    if (id.rfind("act:slotClear:", 0) == 0)
        return "Forget this slot's network file (the file itself is kept). An empty slot idles; an empty master runs "
               "the first skill.";
    if (id.rfind("act:skillRemove:", 0) == 0)
        return "Remove this skill from the library. The master's outputs change, so the master must be retrained.";
    if (id.rfind("act:subPeer:", 0) == 0)
        return "Read that controller's signals from the previous step (and which skill it runs, if it switches) as "
               "extra inputs. Changes this controller's inputs: retrain its networks.";

    static const std::unordered_map<std::string, const char*> kHelp = {
        // Robot (no selection)
        // Controllers
        {"act:subAdd", "Add a controller: a group of items (assigned with 'Driven by') with its own network, or its "
                       "own master and skill library, independent of main."},
        {"act:subsystemCycle", "Which controller drives this item. Click to move it to the next one. A part brings its "
                               "attachments and the joint attaching it along."},
        {"act:subMode", "Single network: one network drives this controller. Master + skills: a library of networks, "
                        "each trained for one task, and a master network that picks which one runs."},
        {"act:subScope", "All: the networks see every robot input. Own: only the inputs of this controller's items, "
                         "plus chest orientation/height, clocks, compass and energy."},
        {"act:subDelete", "Remove this controller. Its items go back to main."},
        {"act:skillAdd",
         "Add an empty skill to the library. Train it (it runs alone, with its own fitness), then retrain the master."},
        {"act:trainTargetCycle",
         "Network the next Run evolves: a controller's single network, its master (skills frozen), or one skill (runs "
         "alone, with its own fitness). Everything else stays frozen."},
        {"act:watchTarget", "Play the target's saved network with every other network frozen, without evolving (e.g. "
                            "watch the master switch skills)."},
        {"act:saveToTarget", "Save the last run's best network into the slot it was trained for (creates a file next "
                             "to the design if the slot has none)."},
        // Part
        // Joint
        // Thruster
        // Contact sensor
        // Ray sensor
        // Train tab
        // Terrain tab
    };
    auto it = kHelp.find(id);
    return it == kHelp.end() ? nullptr : it->second;
}

const char* renderWidgetHelp(const std::string& id) {
    if (id.rfind("vis:", 0) == 0) return "Show or hide this layer.";
    static const std::unordered_map<std::string, const char*> kHelp = {
        {"popMode", "Which robots to draw while training: all of them, only the current leader, or the best N."},
        {"deadMode", "How to draw robots whose score has stopped updating (fallen with 'Stop scoring after fall', or "
                     "killed by the Idle Death fitness term): show, fade or hide them."},
        {"deadTint", "Tint dead robots grey-red so they stand out."},
        {"deadDetails", "Don't draw joints, thrusters, sensors and overlays of dead robots."},
        {"fallenDead", "Also treat robots that have fallen as dead for drawing, even when scoring continues."},
        {"colorMode", "Body colours: default, by fitness (heatmap, hot = better) or a distinct colour per robot."},
        {"partArt", "Draw parts that have art (catalog parts) as their sprite. Off: every part as its plain "
                    "collision shape."},
        {"outlines", "Draw an outline around every body."},
        {"libAdvanced", "Also list the plain building blocks (boxes, circles, joints, pistons, wheels, thrusters, "
                        "guns, sensors) that have no art. Off: only the catalog's ready-made parts. Shortcut keys "
                        "for the tools work either way."},
        {"trail", "Draw the path of the leading robot's chest."},
        {"vel", "Draw the chest velocity as an arrow."},
        {"motor", "Colour joints by motor speed: blue = reverse, red = forward."},
        {"com", "Mark each robot's centre of mass."},
        {"depth", "2.5D look for tileset terrains: walkway top faces and boxes in perspective, layered parallax "
                  "background, contact shadows. Rendering only."},
        {"shadows",
         "Soft shadows on the walkway under each robot part (2.5D). Turn off to speed up drawing large populations."},
        {"fgProps", "Dark pipes and cables passing in front of the camera for extra depth. Can hide robots."},
        {"skills", "Label the leader with the skill each master-switched controller is running."},
        {"reset", "Restore all render settings to their defaults."},
    };
    auto it = kHelp.find(id);
    return it == kHelp.end() ? nullptr : it->second;
}

const char* fitnessButtonHelp(const std::string& key) {
    static const std::unordered_map<std::string, const char*> kHelp = {
        {"enable", "Include this term in the fitness. Unchecked terms are kept but ignored."},
        {"remove", "Remove this term from the fitness."},
        {"part", "Which part of the robot this term measures: the chest (the design's first part) unless you pick "
                 "another, e.g. Max Height of the head or Ground Contact of a foot. Add a term again from the list to "
                 "measure it on several parts. The first Fall Penalty / Survival Time term's part decides when the "
                 "robot has fallen, and Idle Death watches its own term's part."},
        {"stopOnFall", "Once a robot falls (the chest, or the part of the first Fall Penalty / Survival Time term, below "
                       "that term's fall height), freeze its score. Fallen robots stop earning "
                       "or losing points, and a generation ends early once all have fallen."},
        {"scoreDelay",
         "Seconds at the start of each episode that are not scored, so the robot can settle after spawning. "
         "Start position, angle and height are measured when the delay ends (use with Height Gain for jumping). "
         "The delay is part of the episode duration (of every round). 0 = score from the first step."},
        {"handsOffDelay",
         "The network being trained does not drive the robot during the score delay: its outputs are 0, like an idle "
         "controller in the test drive. Scoring then starts from a pose it did not choose, so it cannot crouch first "
         "to cheat Height Gain, and a skill starts the way it does when a test key hands it the robot."},
        {"rounds",
         "Split the episode into this many equal rounds without respawning. Each round starts with the score delay "
         "and is scored on its own; the fitness is the mean. A jump then has to be repeatable from wherever the last "
         "one landed. Height and upright references stay those of round 1. 1 = score the whole episode."},
        {"save", "Save this fitness setup to a JSON file (use it with --fitness for headless training)."},
        {"load", "Load a fitness setup from a JSON file."},
        {"reset", "Go back to the default fitness: Max Height x 10."},
        {"close", "Close the editor. Changes apply on the next Run."},
        {"preset:Walk 1m/s",
         "Walk steadily at about 1 m/s while staying upright; penalizes falling, wobble, bouncing and thruster use."},
        {"preset:Efficient", "Go far while using as little motor effort and thrust as possible; penalizes falling."},
        {"preset:Jump", "Three standing jumps per episode (3 rounds, 0.5 s hands-off delay each): lift the chest above "
                        "its settled height and land upright in place; penalizes falling, drifting and thruster use."},
        {"preset:Go To", "Get to the finish line and stay there (Goal Proximity) while upright; penalizes falling, "
                         "dragging the chest and motor effort."},
        {"preset:Terrain", "Cross the course to the finish line: progress, finish bonus, survival, with penalties for "
                           "getting stuck, falling and dragging the chest."},
        {"preset:Default", "The original objective: Max Height x 10."},
    };
    auto it = kHelp.find(key);
    return it == kHelp.end() ? nullptr : it->second;
}

}  // namespace mech

namespace mech {

const char* skillTrainerHelp(const std::string& id) {
    static const std::unordered_map<std::string, const char*> kHelp = {
        {"ctrl", "Controller whose networks are listed. A robot can have several (Robot tab > Controllers); click for "
                 "the next one."},
        {"close", "Close this window (Esc). Background sessions keep training."},
        {"net", "A network of this controller. Select it to see what it trains with and to start training it."},
        {"ses", "A background training session. Select it to watch it live and control it."},
        {"addSkill", "Add a skill to this controller. A controller with a single network becomes master + skills, and "
                     "that network becomes skill 1."},
        {"trainUntrained", "Start a background session for every skill that has no saved network yet (skills already "
                           "training are skipped)."},
        {"name", "Name of the skill: shown above the robot while it runs, and used in file names and --train-target."},
        {"fitness", "Edit what this network is rewarded for. A skill has its own fitness; the master and a single "
                    "network use the design's."},
        {"terrainDesign", "Train this network on the design's terrain (the one in the editor when training starts)."},
        {"terrainEditor", "Train this network on a copy of the terrain now in the editor (a generated terrain is kept "
                          "as its settings, a saved one by file)."},
        {"flip", "Mirror this network's course only, so the finish is on the other side of the spawn (Move Left / Move "
                 "Right). Other networks and the editor's terrain keep their direction."},
        {"trainSame",
         "Train this network with the Train tab's settings (strategy, population, generations, timing, gravity)."},
        {"trainOwn", "Give this network its own training settings, starting from a copy of the Train tab's. Sessions "
                     "use them when they start."},
        {"trainStrategy",
         "Evolution strategy for this network: NEAT or OpenAI-ES. Its finer settings are copied from the Train tab."},
        {"trainRandom", "Checked: a new terrain seed every generation (generated courses only), so the network does "
                        "not learn one course by heart."},
        {"trainPop", "Robots per generation for this network (2-1000)."},
        {"trainGens", "Generations a session of this network runs (0 = until stopped)."},
        {"trainDur", "Seconds each robot is simulated per generation (0.5-30)."},
        {"trainStep", "Physics time step in seconds (0.005-0.1). Smaller is more accurate and slower."},
        {"trainGrav", "Vertical gravity in m/s^2 for this network's training (negative = down)."},
        {"train", "Train this network in a new background session. You keep editing meanwhile; every other network "
                  "stays frozen."},
        {"play", "Play the saved network in a background session (no training), with every other network frozen. "
                 "Select the session to watch it."},
        {"remove", "Remove this skill from the controller. Its network file stays on disk. Undo with Ctrl+Z."},
        {"removeConfirm", "Click again to remove the skill."},
        {"resetNet",
         "Start this network over: its file is renamed to .bak and the next training starts from random networks."},
        {"resetNetConfirm", "Click again to reset. The old network is kept as a .bak file next to it."},
        {"viewLive", "Show the best robot of the generation being simulated right now."},
        {"viewReplay", "Replay the best robot found so far, from the start of its run."},
        {"pause", "Pause or resume this session. A paused session keeps its population."},
        {"stop", "End this run. The best network is kept, so you can still save it."},
        {"restart",
         "Start this run again from scratch with the same settings. Frozen networks are re-read from their files."},
        {"fast", "Checked: train as fast as the computer allows. Unchecked: real time, for watching."},
        {"autoSave", "Save every new best network to this network's file as soon as it is found."},
        {"save", "Save the best network found so far to this network's file now."},
        {"watchMain",
         "Show this session full size in the main window; it keeps training there. Esc returns to the design."},
        {"closeSession", "End this session and free its worlds. Save the best network first if you want to keep it."},
        {"closeConfirm", "The best network is not saved. Click again to close the session anyway."},
        {"gotoNet", "Select the network this session trains."},
    };
    auto it = kHelp.find(id);
    return it == kHelp.end() ? nullptr : it->second;
}

}  // namespace mech
