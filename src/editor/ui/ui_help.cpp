#include "editor/ui/ui_help.h"
#include <unordered_map>

namespace mech {

const char* fieldHelp(const std::string& name) {
    static const std::unordered_map<std::string, const char*> kHelp = {
        // ---- Robot (no selection) ----
        {"gravityY",
         "Vertical gravity in m/s^2 (negative = down). -9.81 is Earth; smaller magnitudes make robots floatier."},
        // Brain extras
        {"brainClockCount", "Number of clock signals given to the network. Each adds a sin and a cos input at Clock Hz "
                            "x 1, x 2, ... Rhythmic inputs make walking gaits much easier to evolve. 0 = off."},
        {"brainClockHz",
         "Base frequency of the clock inputs, in cycles per second. Roughly the step rate you expect from the gait."},
        {"brainMemory", "Memory cells: each adds a network output whose value is fed back as an input on the next "
                        "step, so the robot can keep simple state."},
        {"brainEnergyCap", "Battery size in joules. Motors, thrusters and jumps drain it; when empty, all actuators "
                           "stop until it regenerates."},
        {"brainEnergyRegen", "Energy recovered per second (J/s), up to the battery size."},
        {"brainThrustEnergy",
         "Energy cost of thrust: joules used per newton-second of thruster force (and per N*s of jump impulse)."},

        // ---- Part ----
        {"partName", "Display name of the part, used in lists and network input names. F2 renames the selected part."},
        {"partPosX", "Horizontal position of the part's centre (m). Attached joints and sensors move with it. Dragging "
                     "snaps the part's edges/centre to other parts and rounds the gap to its neighbour (step depends "
                     "on zoom); hold Alt to drag freely."},
        {"partPosY", "Vertical position of the part's centre (m), relative to the ground the robot spawns on."},
        {"partAngle", "Rotation of the part in radians (counter-clockwise). Drag the round handle above the part to "
                      "rotate it with the mouse."},
        {"partMass", "Mass in kg. Heavier parts need stronger motors to move. 'Auto' sets it from the area and the "
                     "material density."},
        {"partFriction", "Surface friction (0 = ice, ~1 = rubber). Higher values grip the ground better. Editing it "
                         "sets the material to Custom."},
        {"partRestitution", "Bounciness (0 = no bounce, 1 = fully elastic). Editing it sets the material to Custom."},
        {"partWidth", "Box: width. Capsule: full length including the rounded ends. Polygon: bounding width (scales "
                      "the corners). In metres."},
        {"partHeight",
         "Box: height. Capsule: thickness (diameter). Polygon: bounding height (scales the corners). In metres."},
        {"partRadius", "Radius of the circle in metres."},
        {"partSides", "Number of corners (3-8). Entering a value resets the polygon to a regular shape of that many "
                      "sides; drag the round corner handles to reshape it."},
        {"multiMass", "Sets the mass (kg) of every selected part at once."},
        {"multiFriction", "Sets the friction of every selected part at once."},

        // ---- Joint ----
        {"jointAx", "World X of the joint anchor (the pivot point for hinges). You can also drag the anchor in the "
                    "canvas; it snaps to part edges/centres and rounded offsets from them (hold Alt to drag freely)."},
        {"jointAy", "World Y of the joint anchor."},
        {"jointMaxForce", "Strength of the motor: maximum torque (hinge, wheel, N*m) or force (piston, N) it can "
                          "apply. Too low and the limb can't lift itself."},
        {"jointMaxSpeed", "Fastest the motor may turn (rad/s) or slide (m/s, piston). Speed mode: network output 1 = "
                          "this speed. Servo: the cap while moving to the target."},
        {"jointServoGain", "Servo stiffness: motor speed = gain x position error (capped at Max Speed). Higher = "
                           "snappier, too high can jitter."},
        {"jointSpringHz", "Spring stiffness as a natural frequency (cycles/s). Higher = stiffer spring; 0 = no spring. "
                          "For wheels this is the suspension."},
        {"jointSpringDamping",
         "Spring damping ratio: 0 = bouncy, 1 = critically damped (no overshoot), > 1 = sluggish."},
        {"jointLowerDeg", "Hinge lower limit in degrees, relative to the pose in the editor. Servo mode maps the "
                          "network output range onto Lower..Upper."},
        {"jointUpperDeg", "Hinge upper limit in degrees, relative to the pose in the editor."},
        {"jointAxisDeg", "Direction of the slide (piston) or suspension (wheel) axis in degrees, in the parent part's "
                         "frame. 90 = the parent's 'up'. Drag the round handle to aim it."},
        {"jointLowerT", "Piston: shortest extension (m) relative to the editor pose. Wheel: how far the suspension can "
                        "compress. Negative = towards the parent."},
        {"jointUpperT",
         "Piston: longest extension (m) relative to the editor pose. Wheel: how far the suspension can extend."},
        {"jointBreakForce", "The joint snaps if its reaction force exceeds this many newtons. 0 = unbreakable. Use "
                            "with the 'Joints Broken' fitness term."},

        // ---- Thruster ----
        {"thrusterOffX", "Thruster position along the parent part's local X axis (m). Dragging it snaps to part "
                         "edges/centres and rounded insets from them (hold Alt to drag freely)."},
        {"thrusterOffY", "Thruster position along the parent part's local Y axis (m)."},
        {"thrusterDirX", "Nozzle direction X in the parent part's frame. Thrust pushes the opposite way. Normalized "
                         "automatically; you can also drag the rotate handle."},
        {"thrusterDirY", "Nozzle direction Y in the parent part's frame (e.g. -1 = nozzle down, pushes up)."},
        {"thrusterMaxForce", "Maximum thrust in newtons (network output -1..1 maps to 0..max)."},
        {"thrusterImpulse", "Jump mode: kick strength in newton-seconds applied in one step when the network fires."},
        {"thrusterCooldown",
         "Jump mode: seconds before it can fire again. The thruster's input reports the remaining cooldown."},
        {"thrusterGimbalDeg", "Steering range: the nozzle can swivel +- this many degrees, set by an extra network "
                              "output. 0 = fixed nozzle."},

        // ---- Contact sensor ----
        {"sensorOffX", "Sensor position along the parent part's local X axis (m)."},
        {"sensorOffY", "Sensor position along the parent part's local Y axis (m)."},
        {"sensorRadius", "Size of the detection circle (m). It reports 1 while overlapping the terrain."},
        {"sensorGripMinF", "Variable-friction grip: friction of the parent part when the network output is lowest."},
        {"sensorGripMaxF", "Variable-friction grip: friction of the parent part when the network output is highest."},
        {"sensorGripMaxForce", "Sticky grip: the weld to the ground lets go if pulled harder than this many newtons."},

        // ---- Ray sensor ----
        {"rayOffX", "Ray origin along the parent part's local X axis (m)."},
        {"rayOffY", "Ray origin along the parent part's local Y axis (m)."},
        {"rayAngleDeg", "Centre direction of the ray fan in degrees: 0 = forward (+x), -90 = straight down. "
                        "World-relative when gimballed, part-relative otherwise."},
        {"rayFovDeg", "Total spread of the fan in degrees; the rays are evenly spaced across it."},
        {"rayCount", "Number of rays (1-64). Each ray is one network input (more with hit types on)."},
        {"rayRange", "How far each ray sees (m). Input = 1 - distance/range, 0 when nothing is in range."},

        // ---- Terrain scanner ----
        {"scanOffX", "Scanner origin along the parent part's local X axis (m)."},
        {"scanOffY", "Scanner origin along the parent part's local Y axis (m)."},
        {"scanCount", "Number of vertical probes (one network input each)."},
        {"scanSpacing", "Horizontal distance between probes (m)."},
        {"scanAhead", "World-x distance from the scanner to the first probe (m); negative looks behind."},
        {"scanRange", "Vertical reach (m) above and below the scanner; the input is ground height relative to the "
                      "scanner / range, -1 when nothing is found."},

        // ---- Train tab ----
        {"simPop", "Robots per generation. More explores better but each generation takes longer."},
        {"simDuration", "Seconds each generation is simulated before robots are scored."},
        {"simTimeStep", "Physics step in seconds (1/60 = 0.0167). Smaller is more accurate but slower."},
        {"simGenerations", "Generations to run before stopping. 0 = run until you press Stop."},
        {"simMutation",
         "Chance (0-1) that a child made by crossover is also mutated (one random change: weights, or adding/removing "
         "a node or connection). Copies made without crossover are always mutated. Default 1."},
        {"simBreedPct", "Share (0-1) of each generation's new robots made by crossing two parents; the rest are "
                        "mutated copies of one parent. Default 0.7."},
        {"simBreedPool", "Share (0-1) of each species, best first, that may be picked as parents. Lower = stronger "
                         "selection, less diversity. Default 0.5."},
        {"esLearningRate", "OpenAI-ES step size: how far the parameters move each generation."},
        {"esSigma", "OpenAI-ES exploration noise: standard deviation of the random parameter perturbations. Default "
                    "0.1; too small and every sample scores the same, so nothing is learned."},
        {"esWeightDecay", "OpenAI-ES L2 penalty pulling weights towards 0 each step."},
        {"esHiddenSize", "OpenAI-ES network: neurons in the single hidden layer."},

        // ---- Terrain tab ----
        {"terrainSeed", "Random seed of the generated terrain; the same seed gives the same course."},
        {"terrainDifficulty", "Generator difficulty (0 = gentle, 1 = the old maximum, higher allowed). Scales hill "
                              "height, step rise, gap width, obstacle size and density, and slope angle."},
        {"terrainLength", "Length of the generated course in metres."},
        {"tSpawnX", "X position where robots start."},
        {"tFinishX", "X position of the finish line (used by Course Progress / Finish Bonus fitness, the goal compass "
                     "and ray hit types)."},
        {"tKillY", "Robots whose chest falls below this height count as fallen (e.g. into a gap)."},
        {"tObsX", "Obstacle centre X (m)."},
        {"tObsY", "Obstacle centre Y (m)."},
        {"tObsW", "Obstacle width (m)."},
        {"tObsH", "Obstacle height (m)."},
        {"tObsAngle", "Obstacle rotation in degrees."},
        {"tObsFriction", "Obstacle surface friction."},
        {"tVertX", "X of the selected ground vertex (kept between its neighbours)."},
        {"tVertY", "Y of the selected ground vertex."},
        {"tSurfFriction", "Friction of the whole selected ground surface."},

        // ---- Controller (subsystem) ----
        {"subName",
         "Name of this controller. Used in train targets (--train-target NAME), network files and peer input names."},
        {"subHold", "Minimum time (s) a skill keeps running before the master may switch to another. Stops rapid "
                    "flicking between skills."},
        {"subSignals", "Extra outputs of this controller's network that other controllers can read as inputs (enable "
                       "'Reads from' on them). 0 = none."},
    };
    if (name.rfind("skillName:", 0) == 0)
        return "Name of this skill in the library (shown on the canvas while it runs, and used by --train-target "
               "SUB:skill:NAME).";
    auto it = kHelp.find(name);
    return it == kHelp.end() ? nullptr : it->second;
}

const char* buttonHelp(const std::string& id) {
    // Families with variable suffixes.
    if (id.rfind("act:parentOpen:", 0) == 0)
        return id == "act:parentOpen:B"   ? "Child (body B) of this joint: the part that moves relative to the parent. "
                                            "Click to choose another part from a list or on the canvas."
               : id == "act:parentOpen:A" ? "Parent (body A) of this joint. Hinge angles, slide axes and limits are "
                                            "measured relative to it. Click to choose another part."
                                          : "Part this item is attached to; it moves with that part. Click to choose "
                                            "another part (the item stays where it is in the world).";
    if (id.rfind("act:pickParent:", 0) == 0) return "Click a part in the canvas to use it (Esc cancels).";
    if (id.rfind("act:parent:", 0) == 0) return "Use this part. The item keeps its world position and direction.";
    if (id.rfind("delete", 0) == 0)
        return "Remove it from the design (Del key). Deleting a part also removes everything attached to it. Undo with "
               "Ctrl+Z.";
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
    if (id == "act:testRespawn") return "Put the robot back at the spawn point. Keys and defaults are kept.";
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
        {"selfCollisionToggle", "When on, a robot's own parts collide with each other (parts joined directly by a "
                                "joint still don't). Off lets limbs overlap freely."},
        {"act:clockEvolve", "Evolved: adds a network output that speeds the clocks up or down (0.5x to 2x). Fixed: "
                            "clocks always run at Clock Hz."},
        {"act:goalCompass", "Adds 3 inputs: direction to the terrain's finish line (sin, cos in the chest frame) and "
                            "distance to it. Points forward when there is no finish."},
        {"act:energy", "Gives the robot a battery: motors, thrusters and jumps use energy, it regenerates slowly, and "
                       "actuators stop when it is empty. Adds an 'energy' input."},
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
        {"act:shapeCycle", "Switch the part's shape: Box -> Circle -> Capsule -> Polygon. The size is converted so the "
                           "part stays about as big."},
        {"act:materialCycle", "Material preset: sets friction and bounciness (Rubber grips and bounces, Ice slides, "
                              "Metal is dense). Editing either value makes it Custom."},
        {"act:autoMass", "Set the mass from the part's area times the material's density (Custom uses 1 kg/m^2)."},
        // Joint
        {"act:jointType", "Hinge: rotates around the anchor. Piston: the child slides along an axis without rotating. "
                          "Wheel: the child spins freely on a sprung suspension."},
        {"act:jointControl",
         "What the network output does. Speed: motor speed. Servo: target position within the limits. Spring: shifts a "
         "spring's rest position. Passive: nothing (spring only, no output)."},
        {"act:swapAB", "Swap parent and child. Limits and the slide axis are converted so the joint behaves the same."},
        {"jointMotorToggle", "Turn the motor on or off. Off = the joint swings freely (its network output still exists "
                             "but does nothing). On wheels in Spring mode: whether the network drives the wheel."},
        {"jointLimitToggle",
         "Restrict how far the joint can rotate (hinge) or slide (piston), relative to the pose in the editor."},
        {"act:senseLoad", "Adds an input with the motor's current torque/force as a fraction of its maximum, so the "
                          "robot can feel weight on a leg."},
        // Thruster
        {"act:thrusterMode", "Continuous: the network sets the thrust each step. Jump (impulse): a positive output "
                             "fires one kick, then waits for the cooldown."},
        // Contact sensor
        {"act:senseForce",
         "Adds an input: how hard the parent part presses on the ground, relative to the robot's weight (0..1)."},
        {"act:senseSlope", "Adds an input: tilt of the ground the parent part touches (positive = rising ahead)."},
        {"act:senseHeight",
         "Adds an input: the parent part's height above the terrain (1 = nothing within range below)."},
        {"act:senseAccel", "Adds 2 inputs: the parent part's acceleration (x, y) in the chest frame - an accelerometer "
                           "for impacts and falls."},
        {"act:gripCycle", "Grip actuator on the parent part (adds an output). Variable friction: the network sets how "
                          "grippy it is. Sticky: it welds to the ground while touching and the output is positive."},
        // Ray sensor
        {"rayWorldToggle", "Gimballed: the fan keeps its angle in the world (stays level as the part tilts). Body: the "
                           "fan rotates with the part."},
        {"act:rayHitType",
         "Adds 2 inputs per ray: whether the hit is an obstacle, and whether it is past the finish line."},
        // Train tab
        {"strategyToggle", "Evolution algorithm. NEAT evolves network weights and structure. OpenAI-ES tunes a "
                           "fixed-size network with gradient estimates from noise."},
        {"elitismToggle", "Copy the best robots unchanged into the next generation, so the best result is never lost."},
        {"esMirroredToggle", "OpenAI-ES: test each noise sample with + and - sign (mirrored sampling). Reduces noise "
                             "in the gradient estimate."},
        {"esAdamToggle", "OpenAI-ES: use the Adam optimizer for updates instead of plain gradient steps."},
        {"esRankNormToggle",
         "OpenAI-ES: use fitness ranks instead of raw values when estimating the gradient. More robust to outliers."},
        {"openFitness",
         "Open the fitness editor: choose what 'good' means for evolution (distance, speed, staying upright, ...)."},
        {"clearSeed", "Forget the loaded network, so the next Run starts from random networks."},
        // Terrain tab
        {"terrainTypeCycle", "Cycle the generated terrain type (flat, hills, stairs, gaps, rubble, slope, mixed)."},
        {"terrainNewSeed", "Generate a new random variation of the current terrain type."},
        {"terrainRandomToggle", "Training on a new random terrain every generation, so robots learn to handle terrain "
                                "in general. The champion is judged on fixed validation terrains."},
        {"terrainEditToggle",
         "Edit the terrain by hand in the canvas: drag ground vertices, obstacles and the spawn/finish markers (Tab)."},
        {"addObstacle", "Add a box obstacle to the terrain. This switches the terrain to hand-edited."},
        {"addFinish",
         "Add a finish line, used by Course Progress / Finish Bonus fitness, the goal compass and ray hit types."},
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
        {"outlines", "Draw an outline around every body."},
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
        {"stopOnFall", "Once a robot falls (chest below the fall height), freeze its score. Fallen robots stop earning "
                       "or losing points, and a generation ends early once all have fallen."},
        {"scoreDelay",
         "Seconds at the start of each episode that are not scored, so the robot can settle after spawning. "
         "Start position, angle and height are measured when the delay ends (use with Height Gain for jumping). "
         "The delay is part of the episode duration. 0 = score from the first step."},
        {"save", "Save this fitness setup to a JSON file (use it with --fitness for headless training)."},
        {"load", "Load a fitness setup from a JSON file."},
        {"reset", "Go back to the default fitness: Max Height x 10."},
        {"close", "Close the editor. Changes apply on the next Run."},
        {"preset:Walk 1m/s",
         "Walk steadily at about 1 m/s while staying upright; penalizes falling, wobble, bouncing and thruster use."},
        {"preset:Efficient", "Go far while using as little motor effort and thrust as possible; penalizes falling."},
        {"preset:Jump", "Lift the chest as far as possible above its settled height (0.5 s score delay) while staying "
                        "upright; penalizes thruster use."},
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
