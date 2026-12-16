#include "editor/commands/property_fields.h"
#include "evolution/evolution_config.h"
#include "robot/robot_design.h"
#include "terrain/terrain.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iterator>
#include <sstream>

namespace mech {

namespace {

struct FieldInfo {
    const char* name;
    const char* label;
    const char* help;
};

// v, but not below lo (NaN passes through, as a plain comparison lets it).
double atLeast(double v, double lo) {
    return v < lo ? lo : v;
}

// Width / height: a polygon's corners scale with its bounds, a capsule is never shorter than thick.
void setPartSize(DesignPart& p, bool width, double v) {
    v = atLeast(v, 0.05);
    double& dim = width ? p.width : p.height;
    if (p.shape == DesignPart::Polygon && dim > 1e-9)
        for (auto& vert : p.verts) (width ? vert.x : vert.y) *= v / dim;
    dim = v;
    if (p.shape == DesignPart::Capsule) p.width = std::max(p.width, p.height);
}

// ---- Part ----
const ItemField<DesignPart> kPartFields[] = {
    {"partPosX", "Pos X:", 2, [](const DesignPart& p) -> double { return p.pos.x; },
     [](DesignPart& p, double v) { p.pos.x = v; },
     "Horizontal position of the part's centre (m). Attached joints and sensors move with it. Dragging snaps the "
     "part's edges/centre to other parts and rounds the gap to its neighbour (step depends on zoom); hold Alt to drag "
     "freely."},
    {"partPosY", "Pos Y:", 2, [](const DesignPart& p) -> double { return p.pos.y; },
     [](DesignPart& p, double v) { p.pos.y = v; },
     "Vertical position of the part's centre (m), relative to the ground the robot spawns on."},
    {"partAngle", "Angle:", 2, [](const DesignPart& p) -> double { return p.angle; },
     [](DesignPart& p, double v) { p.angle = v; },
     "Rotation of the part in radians (counter-clockwise). Drag the round handle above the part to rotate it with the "
     "mouse."},
    {"partMass", "Mass:", 2, [](const DesignPart& p) -> double { return p.mass; },
     [](DesignPart& p, double v) { p.mass = atLeast(v, 0.05); },
     "Mass in kg. Heavier parts need stronger motors to move. 'Auto' sets it from the area and the material density."},
    {"partHp", "Hit points:", 0, [](const DesignPart& p) -> double { return p.hitPoints(); },
     [](DesignPart& p, double v) { p.hp = std::clamp(v, 0.0, 100000.0); },
     "How much enemy fire the part takes on levels with enemies. At 0 it falls off; when the chest reaches 0 the level "
     "is lost. Enter 0 for automatic: 20 + 20 per kg of mass."},
    {"partFriction", "Friction:", 2, [](const DesignPart& p) -> double { return p.friction; },
     [](DesignPart& p, double v) {
         p.friction = std::clamp(v, 0.0, 1.5);
         p.material = PartMaterial::Custom;
     },
     "Surface friction (0 = ice, ~1 = rubber). Higher values grip the ground better. Editing it sets the material to "
     "Custom."},
    {"partRestitution", "Restitution:", 2, [](const DesignPart& p) -> double { return p.restitution; },
     [](DesignPart& p, double v) {
         p.restitution = std::clamp(v, 0.0, 1.0);
         p.material = PartMaterial::Custom;
     },
     "Bounciness (0 = no bounce, 1 = fully elastic). Editing it sets the material to Custom."},
    {"partSides", "Sides:", -1, [](const DesignPart& p) -> double { return (double)p.verts.size(); },
     [](DesignPart& p, double v) { p.makeRegularPolygon((int)std::lround(v)); },
     "Number of corners (3-8). Entering a value resets the polygon to a regular shape of that many sides; drag the "
     "round corner handles to reshape it."},
    {"partWidth", "Width:", 2, [](const DesignPart& p) -> double { return p.width; },
     [](DesignPart& p, double v) { setPartSize(p, true, v); },
     "Box: width. Capsule: full length including the rounded ends. Polygon: bounding width (scales the corners). In "
     "metres."},
    {"partHeight", "Height:", 2, [](const DesignPart& p) -> double { return p.height; },
     [](DesignPart& p, double v) { setPartSize(p, false, v); },
     "Box: height. Capsule: thickness (diameter). Polygon: bounding height (scales the corners). In metres."},
    {"partRadius", "Radius:", 2, [](const DesignPart& p) -> double { return p.radius; },
     [](DesignPart& p, double v) { p.radius = atLeast(v, 0.05); }, "Radius of the circle in metres."},
};

// ---- Joint ----
const ItemField<DesignJoint> kJointFields[] = {
    {"jointAx", "X:", 2, [](const DesignJoint& j) -> double { return j.anchor.x; },
     [](DesignJoint& j, double v) { j.anchor.x = v; },
     "World X of the joint anchor (the pivot point for hinges). You can also drag the anchor in the canvas; it snaps "
     "to part edges/centres and rounded offsets from them (hold Alt to drag freely)."},
    {"jointAy", "Y:", 2, [](const DesignJoint& j) -> double { return j.anchor.y; },
     [](DesignJoint& j, double v) { j.anchor.y = v; }, "World Y of the joint anchor."},
    {"jointMaxForce", "Max Torque:", 1, [](const DesignJoint& j) -> double { return j.maxForce; },
     [](DesignJoint& j, double v) { j.maxForce = std::max(0.0, v); },
     "Strength of the motor: maximum torque (hinge, wheel, N*m) or force (piston, N) it can apply. Too low and the "
     "limb can't lift itself."},
    {"jointMaxSpeed", "Max Speed:", 1, [](const DesignJoint& j) -> double { return j.maxMotorSpeed; },
     [](DesignJoint& j, double v) { j.maxMotorSpeed = std::max(0.0, v); },
     "Fastest the motor may turn (rad/s) or slide (m/s, piston). Speed mode: network output 1 = this speed. Servo: the "
     "cap while moving to the target."},
    {"jointServoGain", "Servo gain:", 1, [](const DesignJoint& j) -> double { return j.servoGain; },
     [](DesignJoint& j, double v) { j.servoGain = std::clamp(v, 0.0, 200.0); },
     "Servo stiffness: motor speed = gain x position error (capped at Max Speed). Higher = snappier, too high can "
     "jitter."},
    {"jointSpringHz", "Spring Hz:", 2, [](const DesignJoint& j) -> double { return j.springHz; },
     [](DesignJoint& j, double v) { j.springHz = std::clamp(v, 0.0, 60.0); },
     "Spring stiffness as a natural frequency (cycles/s). Higher = stiffer spring; 0 = no spring. For wheels this is "
     "the suspension."},
    {"jointSpringDamping", "Damping:", 2, [](const DesignJoint& j) -> double { return j.springDamping; },
     [](DesignJoint& j, double v) { j.springDamping = std::clamp(v, 0.0, 10.0); },
     "Spring damping ratio: 0 = bouncy, 1 = critically damped (no overshoot), > 1 = sluggish."},
    {"jointLowerDeg", "Lower (deg):", 1, [](const DesignJoint& j) -> double { return j.lowerAngle * 180.0 / M_PI; },
     [](DesignJoint& j, double v) { j.lowerAngle = std::clamp(v, -170.0, 170.0) * M_PI / 180.0; },
     "Hinge lower limit in degrees, relative to the pose in the editor. Servo mode maps the network output range onto "
     "Lower..Upper."},
    {"jointUpperDeg", "Upper (deg):", 1, [](const DesignJoint& j) -> double { return j.upperAngle * 180.0 / M_PI; },
     [](DesignJoint& j, double v) { j.upperAngle = std::clamp(v, -170.0, 170.0) * M_PI / 180.0; },
     "Hinge upper limit in degrees, relative to the pose in the editor."},
    {"jointAxisDeg", "Axis (deg):", 1, [](const DesignJoint& j) -> double { return j.axisAngle * 180.0 / M_PI; },
     [](DesignJoint& j, double v) { j.axisAngle = v * M_PI / 180.0; },
     "Direction of the slide (piston) or suspension (wheel) axis in degrees, in the parent part's frame. 90 = the "
     "parent's 'up'. Drag the round handle to aim it."},
    {"jointLowerT", "Lower (m):", 2, [](const DesignJoint& j) -> double { return j.lowerTranslation; },
     [](DesignJoint& j, double v) { j.lowerTranslation = std::clamp(v, -5.0, 5.0); },
     "Piston: shortest extension (m) relative to the editor pose. Wheel: how far the suspension can compress. Negative "
     "= towards the parent."},
    {"jointUpperT", "Upper (m):", 2, [](const DesignJoint& j) -> double { return j.upperTranslation; },
     [](DesignJoint& j, double v) { j.upperTranslation = std::clamp(v, -5.0, 5.0); },
     "Piston: longest extension (m) relative to the editor pose. Wheel: how far the suspension can extend."},
    {"jointBreakForce", "Break (N):", 0, [](const DesignJoint& j) -> double { return j.breakForce; },
     [](DesignJoint& j, double v) { j.breakForce = std::max(0.0, v); },
     "The joint snaps if its reaction force exceeds this many newtons. 0 = unbreakable. Use with the 'Joints Broken' "
     "fitness term."},
};

// ---- Thruster ----
const ItemField<DesignThruster> kThrusterFields[] = {
    {"thrusterOffX", "Off X:", 2, [](const DesignThruster& t) -> double { return t.localOffset.x; },
     [](DesignThruster& t, double v) { t.localOffset.x = v; },
     "Thruster position along the parent part's local X axis (m). Dragging it snaps to part edges/centres and rounded "
     "insets from them (hold Alt to drag freely)."},
    {"thrusterOffY", "Off Y:", 2, [](const DesignThruster& t) -> double { return t.localOffset.y; },
     [](DesignThruster& t, double v) { t.localOffset.y = v; },
     "Thruster position along the parent part's local Y axis (m)."},
    {"thrusterDirX", "Dir X:", 2, [](const DesignThruster& t) -> double { return t.localDirection.x; },
     [](DesignThruster& t, double v) { t.localDirection.x = v; },
     "Nozzle direction X in the parent part's frame. Thrust pushes the opposite way. Normalized automatically; you can "
     "also drag the rotate handle."},
    {"thrusterDirY", "Dir Y:", 2, [](const DesignThruster& t) -> double { return t.localDirection.y; },
     [](DesignThruster& t, double v) { t.localDirection.y = v; },
     "Nozzle direction Y in the parent part's frame (e.g. -1 = nozzle down, pushes up)."},
    {"thrusterMaxForce", "Max Force:", 1, [](const DesignThruster& t) -> double { return t.maxForce; },
     [](DesignThruster& t, double v) { t.maxForce = std::max(0.0, v); },
     "Maximum thrust in newtons (network output -1..1 maps to 0..max)."},
    {"thrusterImpulse", "Impulse:", 2, [](const DesignThruster& t) -> double { return t.impulse; },
     [](DesignThruster& t, double v) { t.impulse = std::clamp(v, 0.0, 500.0); },
     "Jump pad: kick strength in newton-seconds applied in one step when the network fires. Gun: the recoil of a shot "
     "on its part."},
    {"thrusterCooldown", "Cooldown:", 2, [](const DesignThruster& t) -> double { return t.cooldown; },
     [](DesignThruster& t, double v) { t.cooldown = std::clamp(v, 0.05, 60.0); },
     "Jump pad / gun: seconds before it can fire again. Its input reports the remaining cooldown."},
    {"gunDamage", "Damage:", 1, [](const DesignThruster& t) -> double { return t.damage; },
     [](DesignThruster& t, double v) { t.damage = std::clamp(v, 0.0, 10000.0); },
     "Hit points one shot takes off the first enemy in the gun's line of fire. More damage per shot costs more energy "
     "when the energy budget is on."},
    {"gunRange", "Range (m):", 1, [](const DesignThruster& t) -> double { return t.range; },
     [](DesignThruster& t, double v) { t.range = std::clamp(v, 0.1, 200.0); },
     "How far a shot reaches. Terrain stops it sooner. The gun's 'aim' input tells the network when an enemy is in the "
     "line of fire."},
    {"thrusterGimbalDeg", "Gimbal deg:", 1,
     [](const DesignThruster& t) -> double { return t.gimbalRange * 180.0 / M_PI; },
     [](DesignThruster& t, double v) { t.gimbalRange = std::clamp(v, 0.0, 180.0) * M_PI / 180.0; },
     "Steering range: the nozzle can swivel +- this many degrees, set by an extra network output. 0 = fixed nozzle."},
};

// ---- Contact sensor ----
const ItemField<DesignSensor> kSensorFields[] = {
    {"sensorOffX", "Off X:", 2, [](const DesignSensor& s) -> double { return s.localOffset.x; },
     [](DesignSensor& s, double v) { s.localOffset.x = v; },
     "Sensor position along the parent part's local X axis (m)."},
    {"sensorOffY", "Off Y:", 2, [](const DesignSensor& s) -> double { return s.localOffset.y; },
     [](DesignSensor& s, double v) { s.localOffset.y = v; },
     "Sensor position along the parent part's local Y axis (m)."},
    {"sensorRadius", "Radius:", 2, [](const DesignSensor& s) -> double { return s.radius; },
     [](DesignSensor& s, double v) { s.radius = atLeast(v, 0.05); },
     "Size of the detection circle (m). It reports 1 while overlapping the terrain."},
    {"sensorGripMinF", "Min fric.:", 2, [](const DesignSensor& s) -> double { return s.gripMinFriction; },
     [](DesignSensor& s, double v) { s.gripMinFriction = std::clamp(v, 0.0, 3.0); },
     "Variable-friction grip: friction of the parent part when the network output is lowest."},
    {"sensorGripMaxF", "Max fric.:", 2, [](const DesignSensor& s) -> double { return s.gripMaxFriction; },
     [](DesignSensor& s, double v) { s.gripMaxFriction = std::clamp(v, 0.0, 3.0); },
     "Variable-friction grip: friction of the parent part when the network output is highest."},
    {"sensorGripMaxForce", "Hold (N):", 0, [](const DesignSensor& s) -> double { return s.gripMaxForce; },
     [](DesignSensor& s, double v) { s.gripMaxForce = std::max(0.0, v); },
     "Sticky grip: the weld to the ground lets go if pulled harder than this many newtons."},
};

// ---- Ray sensor ----
const ItemField<DesignRaySensor> kRaySensorFields[] = {
    {"rayOffX", "Off X:", 2, [](const DesignRaySensor& s) -> double { return s.localOffset.x; },
     [](DesignRaySensor& s, double v) { s.localOffset.x = v; }, "Ray origin along the parent part's local X axis (m)."},
    {"rayOffY", "Off Y:", 2, [](const DesignRaySensor& s) -> double { return s.localOffset.y; },
     [](DesignRaySensor& s, double v) { s.localOffset.y = v; }, "Ray origin along the parent part's local Y axis (m)."},
    {"rayAngleDeg", "Angle (deg):", 1, [](const DesignRaySensor& s) -> double { return s.angle * 180.0 / M_PI; },
     [](DesignRaySensor& s, double v) { s.angle = v * M_PI / 180.0; },
     "Centre direction of the ray fan in degrees: 0 = forward (+x), -90 = straight down. World-relative when "
     "gimballed, part-relative otherwise."},
    {"rayFovDeg", "Spread (deg):", 1, [](const DesignRaySensor& s) -> double { return s.fov * 180.0 / M_PI; },
     [](DesignRaySensor& s, double v) { s.fov = std::clamp(v, 0.0, 360.0) * M_PI / 180.0; },
     "Total spread of the fan in degrees; the rays are evenly spaced across it."},
    {"rayCount", "Rays:", -1, [](const DesignRaySensor& s) -> double { return s.count; },
     [](DesignRaySensor& s, double v) { s.count = std::clamp((int)std::lround(v), 1, 64); },
     "Number of rays (1-64). Each ray is one network input (more with hit types on)."},
    {"rayRange", "Range (m):", 2, [](const DesignRaySensor& s) -> double { return s.range; },
     [](DesignRaySensor& s, double v) { s.range = std::clamp(v, 0.1, 50.0); },
     "How far each ray sees (m). Input = 1 - distance/range, 0 when nothing is in range."},
};

// ---- Terrain scanner ----
const ItemField<DesignScanner> kScannerFields[] = {
    {"scanOffX", "Off X:", 2, [](const DesignScanner& s) -> double { return s.localOffset.x; },
     [](DesignScanner& s, double v) { s.localOffset.x = v; },
     "Scanner origin along the parent part's local X axis (m)."},
    {"scanOffY", "Off Y:", 2, [](const DesignScanner& s) -> double { return s.localOffset.y; },
     [](DesignScanner& s, double v) { s.localOffset.y = v; },
     "Scanner origin along the parent part's local Y axis (m)."},
    {"scanCount", "Probes:", -1, [](const DesignScanner& s) -> double { return s.count; },
     [](DesignScanner& s, double v) { s.count = std::clamp((int)std::lround(v), 1, 32); },
     "Number of vertical probes (one network input each)."},
    {"scanSpacing", "Spacing:", 2, [](const DesignScanner& s) -> double { return s.spacing; },
     [](DesignScanner& s, double v) { s.spacing = std::clamp(v, 0.05, 5.0); },
     "Horizontal distance between probes (m)."},
    {"scanAhead", "Ahead (m):", 2, [](const DesignScanner& s) -> double { return s.startAhead; },
     [](DesignScanner& s, double v) { s.startAhead = std::clamp(v, -5.0, 10.0); },
     "World-x distance from the scanner to the first probe (m); negative looks behind."},
    {"scanRange", "Range (m):", 2, [](const DesignScanner& s) -> double { return s.range; },
     [](DesignScanner& s, double v) { s.range = std::clamp(v, 0.1, 20.0); },
     "Vertical reach (m) above and below the scanner; the input is ground height relative to the scanner / range, -1 "
     "when nothing is found."},
};

// ---- Robot-wide network extras ----
const ItemField<BrainConfig> kBrainFields[] = {
    {"brainClockCount", "Clocks:", -1, [](const BrainConfig& b) -> double { return b.clockCount; },
     [](BrainConfig& b, double v) { b.clockCount = std::clamp((int)std::lround(v), 0, 8); },
     "Number of clock signals given to the network. Each adds a sin and a cos input at Clock Hz x 1, x 2, ... Rhythmic "
     "inputs make walking gaits much easier to evolve. 0 = off."},
    {"brainClockHz", "Clock Hz:", 2, [](const BrainConfig& b) -> double { return b.clockHz; },
     [](BrainConfig& b, double v) { b.clockHz = std::clamp(v, 0.01, 20.0); },
     "Base frequency of the clock inputs, in cycles per second. Roughly the step rate you expect from the gait."},
    {"brainMemory", "Memory:", -1, [](const BrainConfig& b) -> double { return b.memoryCells; },
     [](BrainConfig& b, double v) { b.memoryCells = std::clamp((int)std::lround(v), 0, 16); },
     "Memory cells: each adds a network output whose value is fed back as an input on the next step, so the robot can "
     "keep simple state."},
    {"brainEnergyCap", "Cap (J):", 0, [](const BrainConfig& b) -> double { return b.energyCapacity; },
     [](BrainConfig& b, double v) { b.energyCapacity = std::max(1.0, v); },
     "Battery size in joules. Motors, thrusters and jumps drain it; when empty, all actuators stop until it "
     "regenerates."},
    {"brainEnergyRegen", "Regen J/s:", 1, [](const BrainConfig& b) -> double { return b.energyRegen; },
     [](BrainConfig& b, double v) { b.energyRegen = std::max(0.0, v); },
     "Energy recovered per second (J/s), up to the battery size."},
    {"brainThrustEnergy", "J/(N*s):", 2, [](const BrainConfig& b) -> double { return b.thrusterEnergy; },
     [](BrainConfig& b, double v) { b.thrusterEnergy = std::max(0.0, v); },
     "Energy cost of thrust: joules used per newton-second of thruster force (and per N*s of jump impulse)."},
};

// ---- Robot ----
const ItemField<RobotDesign> kDesignFields[] = {
    {"gravityY", "Gravity Y:", 2, [](const RobotDesign& d) -> double { return d.gravity.y; },
     [](RobotDesign& d, double v) { d.gravity.y = v; },
     "Vertical gravity in m/s^2 (negative = down). -9.81 is Earth; smaller magnitudes make robots floatier."},
};

// ---- Train tab ----
const ItemField<EvolutionConfig> kTrainingFields[] = {
    {"simPop", "Population:", -1, [](const EvolutionConfig& c) -> double { return c.population; },
     [](EvolutionConfig& c, double v) { c.population = std::clamp((int)v, 2, 1000); },
     "Robots per generation. More explores better but each generation takes longer."},
    {"simDuration", "Duration:", 1, [](const EvolutionConfig& c) -> double { return c.duration; },
     [](EvolutionConfig& c, double v) { c.duration = std::clamp(v, 0.5, 30.0); },
     "Seconds each generation is simulated before robots are scored."},
    {"simTimeStep", "Time Step:", 3, [](const EvolutionConfig& c) -> double { return c.timeStep; },
     [](EvolutionConfig& c, double v) { c.timeStep = std::clamp(v, 0.005, 0.1); },
     "Physics step in seconds (1/60 = 0.0167). Smaller is more accurate but slower."},
    {"simGenerations", "Generations:", -1, [](const EvolutionConfig& c) -> double { return c.generations; },
     [](EvolutionConfig& c, double v) { c.generations = std::clamp((int)v, 0, 1000); },
     "Generations to run before stopping. 0 = run until you press Stop."},
    {"simMutation", "Mutation:", 2, [](const EvolutionConfig& c) -> double { return c.neat.mutationChance; },
     [](EvolutionConfig& c, double v) { c.neat.mutationChance = std::clamp(v, 0.0, 1.0); },
     "Chance (0-1) that a child made by crossover is also mutated (one random change: weights, or adding/removing a "
     "node or connection). Copies made without crossover are always mutated. Default 1."},
    {"simBreedPct", "Crossover:", 2, [](const EvolutionConfig& c) -> double { return c.neat.percentBreeding; },
     [](EvolutionConfig& c, double v) { c.neat.percentBreeding = std::clamp(v, 0.0, 1.0); },
     "Share (0-1) of each generation's new robots made by crossing two parents; the rest are mutated copies of one "
     "parent. Default 0.7."},
    {"simBreedPool", "Parent pool:", 2,
     [](const EvolutionConfig& c) -> double { return c.neat.breedingPoolPercentage; },
     [](EvolutionConfig& c, double v) { c.neat.breedingPoolPercentage = std::clamp(v, 0.01, 1.0); },
     "Share (0-1) of each species, best first, that may be picked as parents. Lower = stronger selection, less "
     "diversity. Default 0.5."},
    {"esLearningRate", "Learn Rate:", 3, [](const EvolutionConfig& c) -> double { return c.es.learningRate; },
     [](EvolutionConfig& c, double v) { c.es.learningRate = std::clamp(v, 0.0001, 0.5); },
     "OpenAI-ES step size: how far the parameters move each generation."},
    {"esSigma", "Sigma:", 3, [](const EvolutionConfig& c) -> double { return c.es.sigma; },
     [](EvolutionConfig& c, double v) { c.es.sigma = std::clamp(v, 0.001, 0.5); },
     "OpenAI-ES exploration noise: standard deviation of the random parameter perturbations. Default 0.1; too small "
     "and every sample scores the same, so nothing is learned."},
    {"esWeightDecay", "Weight Decay:", 3, [](const EvolutionConfig& c) -> double { return c.es.weightDecay; },
     [](EvolutionConfig& c, double v) { c.es.weightDecay = std::clamp(v, 0.0, 0.1); },
     "OpenAI-ES L2 penalty pulling weights towards 0 each step."},
    {"esHiddenSize", "Hidden Size:", -1, [](const EvolutionConfig& c) -> double { return c.es.hiddenSize; },
     [](EvolutionConfig& c, double v) { c.es.hiddenSize = std::clamp((int)v, 4, 256); },
     "OpenAI-ES network: neurons in the (first) hidden layer."},
    {"esHiddenSize2", "Hidden 2:", -1, [](const EvolutionConfig& c) -> double { return c.es.hiddenSize2; },
     [](EvolutionConfig& c, double v) { c.es.hiddenSize2 = std::clamp((int)v, 0, 256); },
     "OpenAI-ES network: neurons in a second hidden layer. 0 = none (default). A deeper network can learn more "
     "involved behaviour but has more parameters to search. Training that continues a saved network keeps that "
     "network's layers."},
};

// ---- Terrain generator ----
const ItemField<GeneratorParams> kGeneratorFields[] = {
    {"terrainSeed", "Seed:", -1, [](const GeneratorParams& g) -> double { return (double)g.seed; },
     [](GeneratorParams& g, double v) { g.seed = (uint64_t)std::max(0.0, std::round(v)); },
     "Random seed of the generated terrain; the same seed gives the same course."},
    {"terrainDifficulty", "Difficulty:", 2, [](const GeneratorParams& g) -> double { return g.difficulty; },
     [](GeneratorParams& g, double v) { g.difficulty = std::max(0.0, v); },
     "Generator difficulty (0 = gentle, 1 = the old maximum, higher allowed). Scales hill height, step rise, gap "
     "width, obstacle size and density, and slope angle."},
    {"terrainLength", "Length (m):", 0, [](const GeneratorParams& g) -> double { return g.length; },
     [](GeneratorParams& g, double v) { g.length = std::clamp(v, 2.0, 500.0); },
     "Length of the generated course in metres."},
    {"terrainItems", "Items:", -1, [](const GeneratorParams& g) -> double { return g.items; },
     [](GeneratorParams& g, double v) { g.items = (int)std::clamp(std::round(v), 0.0, 200.0); },
     "Collectible items scattered along the generated course, with a 'collect all' objective. They move with the "
     "seed, so 'new seed each gen' trains a robot to collect items anywhere, not on one layout. 0 = none."},
    {"terrainEnemies", "Targets:", -1, [](const GeneratorParams& g) -> double { return g.enemies; },
     [](GeneratorParams& g, double v) { g.enemies = (int)std::clamp(std::round(v), 0.0, 200.0); },
     "Practice targets (harmless enemies) scattered along the generated course, with a 'destroy all' objective. "
     "They move with the seed: train a robot with a gun here, then attempt levels with real enemies. 0 = none."},
    {"terrainCrates", "Crates:", -1, [](const GeneratorParams& g) -> double { return g.crates; },
     [](GeneratorParams& g, double v) { g.crates = (int)std::clamp(std::round(v), 0.0, 50.0); },
     "Crates dropped along the generated course, with a drop zone at its end and a 'deliver every crate' objective. "
     "They move with the seed: train a robot to haul cargo here, then attempt delivery levels. 0 = none."},
    {"terrainSpawners", "Pop-up areas:", -1, [](const GeneratorParams& g) -> double { return g.spawners; },
     [](GeneratorParams& g, double v) { g.spawners = (int)std::clamp(std::round(v), 0.0, 20.0); },
     "Target spawners along the generated course: in each area a target pops up at a random place, and the next one "
     "when it is shot (5 in all). The places change every generation even on one terrain, so a robot learns to find "
     "and aim, not to remember. 0 = none."},
};

// ---- Level (zones, items, objectives of a terrain) ----
const ItemField<LevelData> kLevelFields[] = {
    {"tLevelTime", "Time limit:", 1, [](const LevelData& l) -> double { return l.timeLimit; },
     [](LevelData& l, double v) { l.timeLimit = std::clamp(v, 0.0, 3600.0); },
     "Seconds a robot has to complete the objectives; running out loses the level. 0 = no limit of its own (an "
     "attempt then ends after the Train tab's run duration)."},
    {"tLevelPar", "Par time:", 1, [](const LevelData& l) -> double { return l.parTime; },
     [](LevelData& l, double v) { l.parTime = std::clamp(v, 0.0, 3600.0); },
     "Seconds to beat for the mastery star (together with every bonus objective). 0 = no par time."},
    {"tLevelBudget", "Budget:", 0, [](const LevelData& l) -> double { return l.budget; },
     [](LevelData& l, double v) { l.budget = (int)std::clamp(v, 0.0, 100000.0); },
     "The most a robot may cost to attempt this level (the Robot tab shows a design's cost: every part, motor, "
     "weapon and sensor has a price). 0 = no limit."},
    {"tLevelVariation", "Variation:", 2, [](const LevelData& l) -> double { return l.variation; },
     [](LevelData& l, double v) { l.variation = std::clamp(v, 0.0, 50.0); },
     "Every attempt moves each item sideways by up to this many metres (keeping its height above the ground) and "
     "the spawn point by up to half of it, so a robot trained on an exact copy of the level is not a sure pass. "
     "0 = always as drawn."},
    {"tAssistWaypoint", "Waypoints:", -1,
     [](const LevelData& l) -> double { return l.assistUses(LevelAssist::Type::Waypoint); },
     [](LevelData& l, double v) {
         l.setAssistUses(LevelAssist::Type::Waypoint, (int)std::clamp(std::round(v), 0.0, 99.0));
     },
     "Waypoint assists per attempt: the player clicks a point on the course and the robot's goal compass points "
     "there until a part of it touches the point (a robot trained to follow its compass goes there). 0 = none."},
    {"tAssistRecover", "Recovers:", -1,
     [](const LevelData& l) -> double { return l.assistUses(LevelAssist::Type::Recover); },
     [](LevelData& l, double v) {
         l.setAssistUses(LevelAssist::Type::Recover, (int)std::clamp(std::round(v), 0.0, 99.0));
     },
     "Recover assists per attempt: puts the robot back on its feet at the last checkpoint zone it reached (the "
     "spawn point until then). Collected items, objectives and the clock are kept. 0 = none."},
    {"tAssistTime", "+10 s:", -1,
     [](const LevelData& l) -> double { return l.assistUses(LevelAssist::Type::ExtraTime); },
     [](LevelData& l, double v) {
         l.setAssistUses(LevelAssist::Type::ExtraTime, (int)std::clamp(std::round(v), 0.0, 99.0));
     },
     "Extra-time assists per attempt: each adds 10 seconds to the clock. 0 = none."},
    {"tAssistStrike", "Strikes:", -1,
     [](const LevelData& l) -> double { return l.assistUses(LevelAssist::Type::AirStrike); },
     [](LevelData& l, double v) {
         l.setAssistUses(LevelAssist::Type::AirStrike, (int)std::clamp(std::round(v), 0.0, 99.0));
     },
     "Air-strike assists per attempt: the player clicks a point and every enemy within 1.5 m of it takes 40 damage. "
     "0 = none."},
};

const ItemField<LevelZone> kZoneFields[] = {
    {"tZoneX", "X:", 2, [](const LevelZone& z) -> double { return z.pos.x; },
     [](LevelZone& z, double v) { z.pos.x = v; }, "Zone centre X (m)."},
    {"tZoneY", "Y:", 2, [](const LevelZone& z) -> double { return z.pos.y; },
     [](LevelZone& z, double v) { z.pos.y = v; }, "Zone centre Y (m)."},
    {"tZoneW", "Width:", 2, [](const LevelZone& z) -> double { return z.w; },
     [](LevelZone& z, double v) { z.w = std::clamp(v, 0.05, 200.0); }, "Zone width (m)."},
    {"tZoneH", "Height:", 2, [](const LevelZone& z) -> double { return z.h; },
     [](LevelZone& z, double v) { z.h = std::clamp(v, 0.05, 200.0); },
     "Zone height (m). A robot is in a zone while its chest is inside the box."},
};

const ItemField<LevelItem> kItemFields[] = {
    {"tItemX", "X:", 2, [](const LevelItem& i) -> double { return i.pos.x; },
     [](LevelItem& i, double v) { i.pos.x = v; }, "Item centre X (m)."},
    {"tItemY", "Y:", 2, [](const LevelItem& i) -> double { return i.pos.y; },
     [](LevelItem& i, double v) { i.pos.y = v; }, "Item centre Y (m)."},
    {"tItemR", "Radius:", 2, [](const LevelItem& i) -> double { return i.radius; },
     [](LevelItem& i, double v) { i.radius = std::clamp(v, 0.02, 5.0); },
     "Pickup radius (m): the item is collected when any part of the robot comes this close."},
};
const ItemField<LevelEnemy> kEnemyFields[] = {
    {"tEnemyX", "X:", 2, [](const LevelEnemy& e) -> double { return e.pos.x; },
     [](LevelEnemy& e, double v) { e.pos.x = v; }, "Enemy centre X (m). A drone patrols around it."},
    {"tEnemyY", "Y:", 2, [](const LevelEnemy& e) -> double { return e.pos.y; },
     [](LevelEnemy& e, double v) { e.pos.y = v; }, "Enemy centre Y (m)."},
    {"tEnemyR", "Radius:", 2, [](const LevelEnemy& e) -> double { return e.radius; },
     [](LevelEnemy& e, double v) { e.radius = std::clamp(v, 0.05, 5.0); },
     "Size (m): shots hit anywhere inside this circle. Smaller is harder to hit."},
    {"tEnemyHp", "Hit points:", 0, [](const LevelEnemy& e) -> double { return e.hp; },
     [](LevelEnemy& e, double v) { e.hp = std::clamp(v, 1.0, 100000.0); },
     "Damage it takes before it is destroyed. A default gun does 10 per shot."},
    {"tEnemyRange", "Range (m):", 1, [](const LevelEnemy& e) -> double { return e.range; },
     [](LevelEnemy& e, double v) { e.range = std::clamp(v, 0.0, 200.0); },
     "How far it sees and shoots (the faint ring). It fires at the nearest robot part in range that terrain does not "
     "hide: cover and distance are the robot's defences."},
    {"tEnemyDamage", "Damage:", 1, [](const LevelEnemy& e) -> double { return e.damage; },
     [](LevelEnemy& e, double v) { e.damage = std::clamp(v, 0.0, 10000.0); },
     "Hit points one of its shots takes off the part it hits. Its shots never miss."},
    {"tEnemyCooldown", "Cooldown:", 2, [](const LevelEnemy& e) -> double { return e.cooldown; },
     [](LevelEnemy& e, double v) { e.cooldown = std::clamp(v, 0.05, 60.0); },
     "Seconds between its shots (and before its first one)."},
    {"tEnemyPatrol", "Patrol (m):", 1, [](const LevelEnemy& e) -> double { return e.patrol; },
     [](LevelEnemy& e, double v) { e.patrol = std::clamp(v, 0.0, 100.0); },
     "Drone: how far to each side of its X it flies."},
    {"tEnemySpeed", "Speed:", 1, [](const LevelEnemy& e) -> double { return e.speed; },
     [](LevelEnemy& e, double v) { e.speed = std::clamp(v, 0.0, 30.0); }, "Drone: flying speed (m/s)."},
};
// A spawner's own rows; what it makes is edited with the enemy rows above (its template).
const ItemField<LevelSpawner> kSpawnerFields[] = {
    {"tSpnX", "X:", 2, [](const LevelSpawner& s) -> double { return s.pos.x; },
     [](LevelSpawner& s, double v) { s.pos.x = v; }, "Centre X (m) of the area things appear in."},
    {"tSpnY", "Y:", 2, [](const LevelSpawner& s) -> double { return s.pos.y; },
     [](LevelSpawner& s, double v) { s.pos.y = v; }, "Centre Y (m) of the area things appear in."},
    {"tSpnW", "Width:", 2, [](const LevelSpawner& s) -> double { return s.w; },
     [](LevelSpawner& s, double v) { s.w = std::clamp(v, 0.05, 200.0); },
     "Width (m) of the area. Each one appears at a random place inside it: a new place every training generation "
     "and every attempt."},
    {"tSpnH", "Height:", 2, [](const LevelSpawner& s) -> double { return s.h; },
     [](LevelSpawner& s, double v) { s.h = std::clamp(v, 0.05, 200.0); },
     "Height (m) of the area. With 'On the ground' only the width matters."},
    {"tSpnStart", "At start:", -1, [](const LevelSpawner& s) -> double { return s.atStart; },
     [](LevelSpawner& s, double v) { s.atStart = std::clamp((int)std::lround(v), 0, kMaxSpawnerTotal); },
     "How many are there from the first moment."},
    {"tSpnEvery", "Then every (s):", 1, [](const LevelSpawner& s) -> double { return s.every; },
     [](LevelSpawner& s, double v) { s.every = std::clamp(v, 0.0, 3600.0); },
     "Seconds between further ones. 0 = no more after the start (on a level, an event can still bring them in)."},
    {"tSpnAlive", "At most alive:", -1, [](const LevelSpawner& s) -> double { return s.alive; },
     [](LevelSpawner& s, double v) { s.alive = std::clamp((int)std::lround(v), 0, kMaxSpawnerTotal); },
     "No new one appears while this many of its own are still around. 1 = the next one comes when the last is "
     "destroyed (or collected). 0 = no limit."},
    {"tSpnMax", "In total:", -1, [](const LevelSpawner& s) -> double { return s.max; },
     [](LevelSpawner& s, double v) { s.max = std::clamp((int)std::lround(v), 1, kMaxSpawnerTotal); },
     "The most it brings in during one run (1-50). 'Destroy all enemies' and 'Collect all items' count every one "
     "of them."},
    {"tSpnItemR", "Radius:", 2, [](const LevelSpawner& s) -> double { return s.itemRadius; },
     [](LevelSpawner& s, double v) { s.itemRadius = std::clamp(v, 0.02, 5.0); },
     "Pickup radius (m) of the items it makes."},
};
const ItemField<LevelEvent> kEventFields[] = {
    {"tEvX", "Marker X:", 2, [](const LevelEvent& e) -> double { return e.pos.x; },
     [](LevelEvent& e, double v) { e.pos.x = v; }, "Where the event's marker sits. It changes nothing in the level."},
    {"tEvY", "Marker Y:", 2, [](const LevelEvent& e) -> double { return e.pos.y; },
     [](LevelEvent& e, double v) { e.pos.y = v; }, "Where the event's marker sits. It changes nothing in the level."},
    {"tEvSeconds", "Seconds:", 1, [](const LevelEvent& e) -> double { return e.seconds; },
     [](LevelEvent& e, double v) { e.seconds = std::clamp(v, 0.05, 3600.0); },
     "At a time: the level time it fires at. Every so often: the time between firings (the first one after that long)."},
    {"tEvRepeat", "Times:", -1, [](const LevelEvent& e) -> double { return e.repeat; },
     [](LevelEvent& e, double v) { e.repeat = std::clamp((int)std::lround(v), 1, kMaxEventRepeat); },
     "How often it may fire during one run (1-50). A zone or 'none left' event fires again each time that becomes "
     "true anew."},
    {"tEvChance", "Chance (%):", -1, [](const LevelEvent& e) -> double { return e.chance * 100.0; },
     [](LevelEvent& e, double v) { e.chance = std::clamp(v, 0.0, 100.0) / 100.0; },
     "How likely each firing is to happen. Below 100 the level differs from run to run: every training generation "
     "and every attempt draws anew."},
};
const ItemField<LevelNpc> kNpcFields[] = {
    {"tNpcX", "X:", 2, [](const LevelNpc& c) -> double { return c.pos.x; }, [](LevelNpc& c, double v) { c.pos.x = v; },
     "Where the actor stands (its feet), X (m)."},
    {"tNpcY", "Y:", 2, [](const LevelNpc& c) -> double { return c.pos.y; }, [](LevelNpc& c, double v) { c.pos.y = v; },
     "Where the actor stands (its feet), Y (m)."},
    {"tNpcH", "Height:", 2, [](const LevelNpc& c) -> double { return c.height; },
     [](LevelNpc& c, double v) { c.height = std::clamp(v, 0.3, 10.0); },
     "How tall it is drawn (m). A story actor is only shown: nothing collides with it or shoots it."},
};
const ItemField<LevelProp> kPropFields[] = {
    {"tPropX", "X:", 2, [](const LevelProp& p) -> double { return p.pos.x; },
     [](LevelProp& p, double v) { p.pos.x = v; },
     "Centre X (m). A platform starts here, a door is closed here."},
    {"tPropY", "Y:", 2, [](const LevelProp& p) -> double { return p.pos.y; },
     [](LevelProp& p, double v) { p.pos.y = v; }, "Centre Y (m)."},
    {"tPropW", "Width:", 2, [](const LevelProp& p) -> double { return p.w; },
     [](LevelProp& p, double v) { p.w = std::clamp(v, 0.1, 50.0); }, "Width (m)."},
    {"tPropH", "Height:", 2, [](const LevelProp& p) -> double { return p.h; },
     [](LevelProp& p, double v) { p.h = std::clamp(v, 0.1, 50.0); }, "Height (m)."},
    {"tPropMass", "Mass (kg):", 2, [](const LevelProp& p) -> double { return p.mass; },
     [](LevelProp& p, double v) { p.mass = std::clamp(v, 0.05, 1000.0); },
     "Crate: how heavy it is. A robot pushes or carries what its motors and grip can move."},
    {"tPropHp", "Hit points:", 0, [](const LevelProp& p) -> double { return p.hp; },
     [](LevelProp& p, double v) { p.hp = std::clamp(v, 0.0, 100000.0); },
     "Crate: damage it takes before it is destroyed. Enemies shoot whatever is nearest, crate or robot part. "
     "0 = cannot be destroyed (enemies ignore it)."},
    {"tPropDx", "Travel X:", 2, [](const LevelProp& p) -> double { return p.travel.x; },
     [](LevelProp& p, double v) { p.travel.x = std::clamp(v, -200.0, 200.0); },
     "How far it moves sideways (m, the thin outline shows where to). A platform goes there and back forever; a door "
     "goes there while its switch is pressed."},
    {"tPropDy", "Travel Y:", 2, [](const LevelProp& p) -> double { return p.travel.y; },
     [](LevelProp& p, double v) { p.travel.y = std::clamp(v, -200.0, 200.0); },
     "How far it moves up (m, negative = down)."},
    {"tPropSpeed", "Speed:", 2, [](const LevelProp& p) -> double { return p.speed; },
     [](LevelProp& p, double v) { p.speed = std::clamp(v, 0.0, 50.0); },
     "How fast it moves (m/s). 0 = it stays where it is."},
};

// ---- Terrain ----
const ItemField<TerrainDesign> kTerrainFields[] = {
    {"tSpawnX", "Spawn X:", 2, [](const TerrainDesign& t) -> double { return t.spawnX; },
     [](TerrainDesign& t, double v) { t.spawnX = v; }, "X position where robots start."},
    {"tFinishX", "Finish X:", 2, [](const TerrainDesign& t) -> double { return t.finishX; },
     [](TerrainDesign& t, double v) { t.finishX = v; },
     "X position of the finish line (used by Course Progress / Finish Bonus fitness, the goal compass and ray hit "
     "types)."},
    {"tKillY", "Kill Y:", 2, [](const TerrainDesign& t) -> double { return t.killY; },
     [](TerrainDesign& t, double v) { t.killY = v; },
     "Robots whose chest falls below this height count as fallen (e.g. into a gap)."},
};

// ---- Terrain obstacle ----
const ItemField<TerrainObstacle> kObstacleFields[] = {
    {"tObsX", "X:", 2, [](const TerrainObstacle& o) -> double { return o.pos.x; },
     [](TerrainObstacle& o, double v) { o.pos.x = v; }, "Obstacle centre X (m)."},
    {"tObsY", "Y:", 2, [](const TerrainObstacle& o) -> double { return o.pos.y; },
     [](TerrainObstacle& o, double v) { o.pos.y = v; }, "Obstacle centre Y (m)."},
    {"tObsW", "Width:", 2, [](const TerrainObstacle& o) -> double { return o.w; },
     [](TerrainObstacle& o, double v) { o.w = std::clamp(v, 0.02, 50.0); }, "Obstacle width (m)."},
    {"tObsH", "Height:", 2, [](const TerrainObstacle& o) -> double { return o.h; },
     [](TerrainObstacle& o, double v) { o.h = std::clamp(v, 0.02, 50.0); }, "Obstacle height (m)."},
    {"tObsAngle", "Angle (deg):", 1, [](const TerrainObstacle& o) -> double { return o.angle * 180.0 / M_PI; },
     [](TerrainObstacle& o, double v) { o.angle = v * M_PI / 180.0; }, "Obstacle rotation in degrees."},
    {"tObsFriction", "Friction:", 2, [](const TerrainObstacle& o) -> double { return o.friction; },
     [](TerrainObstacle& o, double v) { o.friction = std::clamp(v, 0.0, 2.0); }, "Obstacle surface friction."},
};

// ---- Terrain surface ----
const ItemField<TerrainSurface> kSurfaceFields[] = {
    {"tSurfFriction", "Friction:", 2, [](const TerrainSurface& s) -> double { return s.friction; },
     [](TerrainSurface& s, double v) { s.friction = std::clamp(v, 0.0, 2.0); },
     "Friction of the whole selected ground surface."},
};

// Fields with their own edit code (text, multi-selection, values that depend on neighbours):
// only the label and tooltip live here.
const FieldInfo kOtherFields[] = {
    {"partName",
     "Name:", "Display name of the part, used in lists and network input names. F2 renames the selected part."},
    {"multiMass", "Mass:", "Sets the mass (kg) of every selected part at once."},
    {"multiFriction", "Friction:", "Sets the friction of every selected part at once."},
    {"tVertX", "X:", "X of the selected ground vertex (kept between its neighbours)."},
    {"tVertY", "Y:", "Y of the selected ground vertex."},
    {"tLevelName", "Name:",
     "Name of this terrain: the level's title in Play Levels, and the file name used by Save to My Levels."},
    {"tLevelBrief", "Briefing:",
     "What the level's briefing tells the player before an attempt: the task, a hint about which skills it tests."},
    {"subName", "Name:",
     "Name of this controller. Used in train targets (--train-target NAME), network files and peer input names."},
    {"subHold", "Hold (s):",
     "Minimum time (s) a skill keeps running before the master may switch to another. Stops rapid flicking between "
     "skills."},
    {"subSignals", "Signals:",
     "Extra outputs of this controller's network that other controllers can read as inputs (enable 'Reads from' on "
     "them). 0 = none."},
};

}  // namespace

template <>
const FieldTable<DesignPart>& fieldTable() {
    static const FieldTable<DesignPart> table{kPartFields, std::size(kPartFields)};
    return table;
}
template <>
const FieldTable<DesignJoint>& fieldTable() {
    static const FieldTable<DesignJoint> table{kJointFields, std::size(kJointFields)};
    return table;
}
template <>
const FieldTable<DesignThruster>& fieldTable() {
    static const FieldTable<DesignThruster> table{kThrusterFields, std::size(kThrusterFields)};
    return table;
}
template <>
const FieldTable<DesignSensor>& fieldTable() {
    static const FieldTable<DesignSensor> table{kSensorFields, std::size(kSensorFields)};
    return table;
}
template <>
const FieldTable<DesignRaySensor>& fieldTable() {
    static const FieldTable<DesignRaySensor> table{kRaySensorFields, std::size(kRaySensorFields)};
    return table;
}
template <>
const FieldTable<DesignScanner>& fieldTable() {
    static const FieldTable<DesignScanner> table{kScannerFields, std::size(kScannerFields)};
    return table;
}
template <>
const FieldTable<BrainConfig>& fieldTable() {
    static const FieldTable<BrainConfig> table{kBrainFields, std::size(kBrainFields)};
    return table;
}
template <>
const FieldTable<RobotDesign>& fieldTable() {
    static const FieldTable<RobotDesign> table{kDesignFields, std::size(kDesignFields)};
    return table;
}
template <>
const FieldTable<EvolutionConfig>& fieldTable() {
    static const FieldTable<EvolutionConfig> table{kTrainingFields, std::size(kTrainingFields)};
    return table;
}
template <>
const FieldTable<GeneratorParams>& fieldTable() {
    static const FieldTable<GeneratorParams> table{kGeneratorFields, std::size(kGeneratorFields)};
    return table;
}
template <>
const FieldTable<TerrainDesign>& fieldTable() {
    static const FieldTable<TerrainDesign> table{kTerrainFields, std::size(kTerrainFields)};
    return table;
}
template <>
const FieldTable<TerrainObstacle>& fieldTable() {
    static const FieldTable<TerrainObstacle> table{kObstacleFields, std::size(kObstacleFields)};
    return table;
}
template <>
const FieldTable<TerrainSurface>& fieldTable() {
    static const FieldTable<TerrainSurface> table{kSurfaceFields, std::size(kSurfaceFields)};
    return table;
}
template <>
const FieldTable<LevelData>& fieldTable() {
    static const FieldTable<LevelData> table{kLevelFields, std::size(kLevelFields)};
    return table;
}
template <>
const FieldTable<LevelZone>& fieldTable() {
    static const FieldTable<LevelZone> table{kZoneFields, std::size(kZoneFields)};
    return table;
}
template <>
const FieldTable<LevelItem>& fieldTable() {
    static const FieldTable<LevelItem> table{kItemFields, std::size(kItemFields)};
    return table;
}
template <>
const FieldTable<LevelEnemy>& fieldTable() {
    static const FieldTable<LevelEnemy> table{kEnemyFields, std::size(kEnemyFields)};
    return table;
}
template <>
const FieldTable<LevelProp>& fieldTable() {
    static const FieldTable<LevelProp> table{kPropFields, std::size(kPropFields)};
    return table;
}
template <>
const FieldTable<LevelSpawner>& fieldTable() {
    static const FieldTable<LevelSpawner> table{kSpawnerFields, std::size(kSpawnerFields)};
    return table;
}
template <>
const FieldTable<LevelNpc>& fieldTable() {
    static const FieldTable<LevelNpc> table{kNpcFields, std::size(kNpcFields)};
    return table;
}
template <>
const FieldTable<LevelEvent>& fieldTable() {
    static const FieldTable<LevelEvent> table{kEventFields, std::size(kEventFields)};
    return table;
}

namespace {

// Any field by name: the typed tables, then the label-and-tooltip-only ones.
FieldInfo findInfo(const std::string& name) {
    if (const auto* f = fieldTable<DesignPart>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<DesignJoint>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<DesignThruster>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<DesignSensor>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<DesignRaySensor>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<DesignScanner>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<BrainConfig>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<RobotDesign>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<EvolutionConfig>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<GeneratorParams>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<TerrainDesign>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<TerrainObstacle>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<TerrainSurface>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<LevelData>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<LevelZone>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<LevelItem>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<LevelEnemy>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<LevelProp>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<LevelSpawner>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<LevelEvent>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (const auto* f = fieldTable<LevelNpc>().find(name)) return FieldInfo{f->name, f->label, f->help};
    if (name == "tNpcName")
        return FieldInfo{"tNpcName", "Name:", "The actor's name: shown in front of its dialog lines and in the event rows."};
    if (name.rfind("tActX:", 0) == 0 || name.rfind("tActY:", 0) == 0)
        return FieldInfo{"tActXY", "Point:",
                         "Camera: the point it looks at. Move: where the actor or enemy ends up. Also the violet "
                         "diamond on the canvas while the event is selected: drag it."};
    if (name.rfind("tActSeconds:", 0) == 0)
        return FieldInfo{"tActSeconds", "Seconds:",
                         "Camera: how long it stays on the point before gliding back to the robot. Move: how long "
                         "the way takes (0 = it is there at once). Dialog: how long the line stays up."};
    if (name.rfind("tActZoom:", 0) == 0)
        return FieldInfo{"tActZoom", "Zoom (m):",
                         "Camera: metres shown above and below the point (the frame on the canvas). 0 = the view "
                         "keeps the zoom it has."};
    if (name == "tZoneName")
        return FieldInfo{"tZoneName", "Name:",
                         "A door: the name other doors use to lead here ('town#gate' arrives at the door named gate "
                         "of the location town). A spot: what the prompt says while the player stands in it "
                         "('Read the notice')."};
    if (name == "tZoneTarget")
        return FieldInfo{"tZoneTarget", "Leads to:",
                         "Where the door takes the player: LOCATION#DOOR (a door of another location file; without "
                         "#DOOR: its start), level:ID (a robot level's briefing, e.g. level:campaign/01_first_steps), "
                         "workshop (the robot workshop) or shop:ID (a shop of this location)."};
    if (name.rfind("tActDo:", 0) == 0)
        return FieldInfo{"tActDo", "Does:",
                         "Story effects, separated by commas, in order: set:NAME, clear:NAME, credits:+N, "
                         "quest:start:ID, quest:done:ID, part:ID, robot:PACK, and where the player goes next: shop:ID, "
                         "level:ID, goto:LOCATION#DOOR, workshop. A robot's run ignores them."};
    if (name == "tEvIf")
        return FieldInfo{"tEvIf", "Only if:",
                         "Optional story condition: the event fires only while it holds. flag:NAME, !flag:NAME, "
                         "won:LEVEL, quest:ID=new|active|done, credits>=N, owns:PART, separated by commas. Asked of "
                         "the player's story in a location; a robot's run ignores it."};
    // Scenery: the selected picture, and one set of fields per layer.
    if (name == "tDecName")
        return FieldInfo{"tDecName", "Name:", "Optional: what lists and event rows call this picture."};
    if (name == "tDecX" || name == "tDecY")
        return FieldInfo{"tDecXY", "Place:",
                         "Where the picture stands: the middle of its bottom edge, in its layer's coordinates (m). On "
                         "a parallax layer that is where it is seen when the view is centred on it."};
    if (name == "tDecScale")
        return FieldInfo{"tDecScale", "Scale:", "Size of the picture: 1 = 64 pixels per metre. Its corner handles set this."};
    if (name == "tDecAngle")
        return FieldInfo{"tDecAngle", "Angle (deg):", "Turned about the middle of its bottom edge (the knob above it)."};
    if (name.rfind("tShopId:", 0) == 0)
        return FieldInfo{"tShopId", "Id:", "What the effect shop:ID names: one word. Changing it does not change the effects that open the shop."};
    if (name.rfind("tShopName:", 0) == 0) return FieldInfo{"tShopName", "Name:", "The shop's title on its screen ('Otto's Parts')."};
    if (name.rfind("tShopPrice:", 0) == 0)
        return FieldInfo{"tShopPrice", "Price:",
                         "What it costs in credits. Empty = the default: a part its catalog cost, a robot what its "
                         "design costs to build, a skill 40."};
    if (name.rfind("tLayName:", 0) == 0) return FieldInfo{"tLayName", "Name:", "What the layer is called in the layer list."};
    if (name.rfind("tLayParallax:", 0) == 0)
        return FieldInfo{"tLayParallax", "Parallax:",
                         "How fast the layer follows the camera. Backdrop: 0 = fixed to the screen (the far distance), "
                         "1 = moves with the ground. Foreground: above 1, it sweeps past faster than the ground."};
    if (name.rfind("tLayShade:", 0) == 0)
        return FieldInfo{"tLayShade", "Shade:",
                         "Brightness of everything on the layer: 1 = as painted, 0 = black silhouettes (a dark "
                         "foreground, a hazy distance)."};
    if (name.rfind("tLayOpacity:", 0) == 0)
        return FieldInfo{"tLayOpacity", "Opacity:", "How solid the layer is drawn: 1 = solid, 0 = invisible."};
    // One field per action of the selected event.
    if (name.rfind("tActDelay:", 0) == 0)
        return FieldInfo{"tActDelay", "After (s):", "Seconds between the event firing and this action. 0 = at once."};
    if (name.rfind("tActText:", 0) == 0)
        return FieldInfo{"tActText", "Text:", "What the dialog box says."};
    // One field per objective of the level.
    if (name.rfind("tObjCount:", 0) == 0)
        return FieldInfo{"tObjCount", "Needed:",
                         "How many items (or enemies) this objective asks for. 0 = every one of the course."};
    if (name.rfind("tObjSeconds:", 0) == 0)
        return FieldInfo{"tObjSeconds", "Seconds:",
                         "Survive: the level time to reach without losing. Stay in zone: how long the chest has to "
                         "stay inside without leaving."};
    for (const FieldInfo& f : kOtherFields)
        if (name == f.name) return f;
    // One field per skill of a controller's library.
    if (name.rfind("skillName:", 0) == 0)
        return FieldInfo{"skillName", "Skill:",
                         "Name of this skill in the library (shown on the canvas while it runs, and used by "
                         "--train-target SUB:skill:NAME)."};
    return FieldInfo{nullptr, nullptr, nullptr};
}

}  // namespace

std::string formatFieldValue(double value, int decimals) {
    if (decimals < 0) return std::to_string((long long)std::llround(value));
    std::ostringstream o;
    o << std::fixed << std::setprecision(decimals) << value;
    return o.str();
}

const char* fieldLabel(const std::string& name) {
    return findInfo(name).label;
}

const char* fieldHelp(const std::string& name) {
    return findInfo(name).help;
}

}  // namespace mech
