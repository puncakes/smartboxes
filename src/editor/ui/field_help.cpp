#include "editor/ui/field_help.h"
#include <unordered_map>

namespace mech {

const char* fieldHelp(const std::string& name) {
    static const std::unordered_map<std::string, const char*> kHelp = {
        // ---- Robot (no selection) ----
        {"gravityY", "Vertical gravity in m/s^2 (negative = down). -9.81 is Earth; smaller magnitudes make robots floatier."},
        // Brain extras
        {"brainClockCount", "Number of clock signals given to the network. Each adds a sin and a cos input at Clock Hz x 1, x 2, ... Rhythmic inputs make walking gaits much easier to evolve. 0 = off."},
        {"brainClockHz", "Base frequency of the clock inputs, in cycles per second. Roughly the step rate you expect from the gait."},
        {"brainMemory", "Memory cells: each adds a network output whose value is fed back as an input on the next step, so the robot can keep simple state."},
        {"brainEnergyCap", "Battery size in joules. Motors, thrusters and jumps drain it; when empty, all actuators stop until it regenerates."},
        {"brainEnergyRegen", "Energy recovered per second (J/s), up to the battery size."},
        {"brainThrustEnergy", "Energy cost of thrust: joules used per newton-second of thruster force (and per N*s of jump impulse)."},

        // ---- Part ----
        {"partName", "Display name of the part, used in lists and network input names. F2 renames the selected part."},
        {"partPosX", "Horizontal position of the part's centre (m). Attached joints and sensors move with it."},
        {"partPosY", "Vertical position of the part's centre (m), relative to the ground the robot spawns on."},
        {"partAngle", "Rotation of the part in radians (counter-clockwise). Drag the round handle above the part to rotate it with the mouse."},
        {"partMass", "Mass in kg. Heavier parts need stronger motors to move. 'Auto' sets it from the area and the material density."},
        {"partFriction", "Surface friction (0 = ice, ~1 = rubber). Higher values grip the ground better. Editing it sets the material to Custom."},
        {"partRestitution", "Bounciness (0 = no bounce, 1 = fully elastic). Editing it sets the material to Custom."},
        {"partWidth", "Box: width. Capsule: full length including the rounded ends. Polygon: bounding width (scales the corners). In metres."},
        {"partHeight", "Box: height. Capsule: thickness (diameter). Polygon: bounding height (scales the corners). In metres."},
        {"partRadius", "Radius of the circle in metres."},
        {"partSides", "Number of corners (3-8). Entering a value resets the polygon to a regular shape of that many sides; drag the round corner handles to reshape it."},
        {"multiMass", "Sets the mass (kg) of every selected part at once."},
        {"multiFriction", "Sets the friction of every selected part at once."},

        // ---- Joint ----
        {"jointAx", "World X of the joint anchor (the pivot point for hinges). You can also drag the anchor in the canvas."},
        {"jointAy", "World Y of the joint anchor."},
        {"jointMaxForce", "Strength of the motor: maximum torque (hinge, wheel, N*m) or force (piston, N) it can apply. Too low and the limb can't lift itself."},
        {"jointMaxSpeed", "Fastest the motor may turn (rad/s) or slide (m/s, piston). Speed mode: network output 1 = this speed. Servo: the cap while moving to the target."},
        {"jointServoGain", "Servo stiffness: motor speed = gain x position error (capped at Max Speed). Higher = snappier, too high can jitter."},
        {"jointSpringHz", "Spring stiffness as a natural frequency (cycles/s). Higher = stiffer spring; 0 = no spring. For wheels this is the suspension."},
        {"jointSpringDamping", "Spring damping ratio: 0 = bouncy, 1 = critically damped (no overshoot), > 1 = sluggish."},
        {"jointLowerDeg", "Hinge lower limit in degrees, relative to the pose in the editor. Servo mode maps the network output range onto Lower..Upper."},
        {"jointUpperDeg", "Hinge upper limit in degrees, relative to the pose in the editor."},
        {"jointAxisDeg", "Direction of the slide (piston) or suspension (wheel) axis in degrees, in the parent part's frame. 90 = the parent's 'up'. Drag the round handle to aim it."},
        {"jointLowerT", "Piston: shortest extension (m) relative to the editor pose. Wheel: how far the suspension can compress. Negative = towards the parent."},
        {"jointUpperT", "Piston: longest extension (m) relative to the editor pose. Wheel: how far the suspension can extend."},
        {"jointBreakForce", "The joint snaps if its reaction force exceeds this many newtons. 0 = unbreakable. Use with the 'Joints Broken' fitness term."},

        // ---- Thruster ----
        {"thrusterOffX", "Thruster position along the parent part's local X axis (m)."},
        {"thrusterOffY", "Thruster position along the parent part's local Y axis (m)."},
        {"thrusterDirX", "Nozzle direction X in the parent part's frame. Thrust pushes the opposite way. Normalized automatically; you can also drag the rotate handle."},
        {"thrusterDirY", "Nozzle direction Y in the parent part's frame (e.g. -1 = nozzle down, pushes up)."},
        {"thrusterMaxForce", "Maximum thrust in newtons (network output -1..1 maps to 0..max)."},
        {"thrusterImpulse", "Jump mode: kick strength in newton-seconds applied in one step when the network fires."},
        {"thrusterCooldown", "Jump mode: seconds before it can fire again. The thruster's input reports the remaining cooldown."},
        {"thrusterGimbalDeg", "Steering range: the nozzle can swivel +- this many degrees, set by an extra network output. 0 = fixed nozzle."},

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
        {"rayAngleDeg", "Centre direction of the ray fan in degrees: 0 = forward (+x), -90 = straight down. World-relative when gimballed, part-relative otherwise."},
        {"rayFovDeg", "Total spread of the fan in degrees; the rays are evenly spaced across it."},
        {"rayCount", "Number of rays (1-64). Each ray is one network input (more with hit types on)."},
        {"rayRange", "How far each ray sees (m). Input = 1 - distance/range, 0 when nothing is in range."},

        // ---- Terrain scanner ----
        {"scanOffX", "Scanner origin along the parent part's local X axis (m)."},
        {"scanOffY", "Scanner origin along the parent part's local Y axis (m)."},
        {"scanCount", "Number of vertical probes (one network input each)."},
        {"scanSpacing", "Horizontal distance between probes (m)."},
        {"scanAhead", "World-x distance from the scanner to the first probe (m); negative looks behind."},
        {"scanRange", "Vertical reach (m) above and below the scanner; the input is ground height relative to the scanner / range, -1 when nothing is found."},

        // ---- Train tab ----
        {"simPop", "Robots per generation. More explores better but each generation takes longer."},
        {"simDuration", "Seconds each generation is simulated before robots are scored."},
        {"simTimeStep", "Physics step in seconds (1/60 = 0.0167). Smaller is more accurate but slower."},
        {"simGenerations", "Generations to run before stopping. 0 = run until you press Stop."},
        {"simMutation", "Stored with the run settings, but the current NEAT mutation ignores it (it uses fixed probabilities)."},
        {"simBreedPct", "Stored with the run settings, but not used by the current NEAT breeding (fixed proportions)."},
        {"simBreedPool", "Stored with the run settings, but not used by the current NEAT breeding (fixed proportions)."},
        {"esLearningRate", "OpenAI-ES step size: how far the parameters move each generation."},
        {"esSigma", "OpenAI-ES exploration noise: standard deviation of the random parameter perturbations."},
        {"esWeightDecay", "OpenAI-ES L2 penalty pulling weights towards 0 each step."},
        {"esHiddenSize", "OpenAI-ES network: neurons in the single hidden layer."},

        // ---- Terrain tab ----
        {"terrainSeed", "Random seed of the generated terrain; the same seed gives the same course."},
        {"terrainDifficulty", "Generator difficulty (0 = gentle, 1 = the old maximum, higher allowed). Scales hill height, step rise, gap width, obstacle size and density, and slope angle."},
        {"terrainLength", "Length of the generated course in metres."},
        {"tSpawnX", "X position where robots start."},
        {"tFinishX", "X position of the finish line (used by Course Progress / Finish Bonus fitness, the goal compass and ray hit types)."},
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
    };
    auto it = kHelp.find(name);
    return it == kHelp.end() ? nullptr : it->second;
}

} // namespace mech
