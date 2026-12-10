#include "editor/commands/actions.h"
#include "editor/editor.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace mech {

namespace {

template <class E>
E cycleEnum(E v, int count) {
    return (E)(((int)v + 1) % count);
}

// ---- The selected item, if it is of that kind ----
DesignPart* selectedPart(Editor& e) {
    return e.selection().is(SelType::Part) ? e.design().findPart(e.selection().id) : nullptr;
}
DesignJoint* selectedJoint(Editor& e) {
    return e.selection().is(SelType::Joint) ? e.design().findJoint(e.selection().id) : nullptr;
}
const DesignJoint* selectedJoint(const Editor& e) {
    return e.selection().is(SelType::Joint) ? e.design().findJoint(e.selection().id) : nullptr;
}
DesignThruster* selectedThruster(Editor& e) {
    return e.selection().is(SelType::Thruster) ? e.design().findThruster(e.selection().id) : nullptr;
}
const DesignThruster* selectedThruster(const Editor& e) {
    return e.selection().is(SelType::Thruster) ? e.design().findThruster(e.selection().id) : nullptr;
}
DesignSensor* selectedSensor(Editor& e) {
    return e.selection().is(SelType::Sensor) ? e.design().findSensor(e.selection().id) : nullptr;
}
const DesignSensor* selectedSensor(const Editor& e) {
    return e.selection().is(SelType::Sensor) ? e.design().findSensor(e.selection().id) : nullptr;
}
DesignRaySensor* selectedRaySensor(Editor& e) {
    return e.selection().is(SelType::RaySensor) ? e.design().findRaySensor(e.selection().id) : nullptr;
}
const DesignRaySensor* selectedRaySensor(const Editor& e) {
    return e.selection().is(SelType::RaySensor) ? e.design().findRaySensor(e.selection().id) : nullptr;
}

// ---- Actions that take more than a line ----

// Next material preset; friction and restitution follow it.
void cycleMaterial(DesignPart& p) {
    p.material = cycleEnum(p.material, kPartMaterialCount);
    double density = 0;
    partMaterialValues(p.material, p.friction, p.restitution, density);
}

// Mass = area x the material's density (1 for a custom material).
void setMassFromMaterial(DesignPart& p) {
    double f, r, density = 1.0;
    if (!partMaterialValues(p.material, f, r, density)) density = 1.0;
    p.mass = std::max(0.05, p.area() * density);
}

// Hinge -> Piston -> Wheel. A new piston slides along A -> B; a wheel's suspension travels along
// world up, and a wheel has no position target, so Servo control falls back to Speed.
void cycleJointType(const RobotDesign& design, DesignJoint& j) {
    j.type = cycleEnum(j.type, 3);
    const DesignPart* pa = design.findPart(j.bodyA);
    if (j.type == DesignJoint::Type::Wheel) {
        j.axisAngle = M_PI / 2 - (pa ? pa->angle : 0.0);
        if (j.control == DesignJoint::Control::Servo) j.control = DesignJoint::Control::Speed;
    } else if (j.type == DesignJoint::Type::Piston) {
        const DesignPart* pb = design.findPart(j.bodyB);
        if (pa && pb) {
            Vec2 d = pb->pos - pa->pos;
            if (d.length() > 1e-6) j.axisAngle = std::atan2(d.y, d.x) - pa->angle;
        }
    }
}

// Speed -> Servo -> Spring -> Passive (wheels skip Servo).
void cycleJointControl(DesignJoint& j) {
    j.control = cycleEnum(j.control, 4);
    if (j.type == DesignJoint::Type::Wheel && j.control == DesignJoint::Control::Servo)
        j.control = DesignJoint::Control::Spring;
}

void toggleParentChooser(Editor& e, const std::string& slot) {
    e.tools().parentChooser = e.tools().parentChooser == slot ? "" : slot;
    e.tools().pickParentSlot.clear();
}

// "act:parent:<slot>:<part id>": a row of an open parent chooser.
void setParentFromArg(Editor& e, const std::string& arg) {
    const size_t c = arg.find(':');
    if (c != std::string::npos) e.tools().setParent(arg.substr(0, c), std::atoi(arg.c_str() + c + 1));
}
bool isCurrentParent(const Editor& e, const std::string& arg) {
    const size_t c = arg.find(':');
    if (c == std::string::npos) return false;
    int parent, child;
    e.tools().selectionParents(parent, child);
    return std::atoi(arg.c_str() + c + 1) == (arg.substr(0, c) == "B" ? child : parent);
}

void cycleTerrainType(Editor& e) {
    const TerrainDesign& t = e.terrain();
    const int cur = t.generator.enabled ? (int)t.generator.type : (int)TerrainGenType::Flat;
    e.terrainEditor().setType((TerrainGenType)((cur + 1) % kTerrainGenTypeCount));
}

// ---------------------------------------------------------------------------
// The table: id, is-prefix, click, shows-as-on, tooltip.
// ---------------------------------------------------------------------------
const ActionSpec kActions[] = {
    // ---- Robot (nothing selected) ----
    {"selfCollisionToggle", false,
     [](Editor& e, const std::string&) { e.design().selfCollision = !e.design().selfCollision; },
     [](const Editor& e, const std::string&) { return e.design().selfCollision; },
     "When on, a robot's own parts collide with each other (parts joined directly by a joint still don't). Off lets "
     "limbs overlap freely."},
    {"act:clockEvolve", false,
     [](Editor& e, const std::string&) { e.design().brain.clockEvolve = !e.design().brain.clockEvolve; },
     [](const Editor& e, const std::string&) { return e.design().brain.clockEvolve; },
     "Evolved: adds a network output that speeds the clocks up or down (0.5x to 2x). Fixed: clocks always run at Clock "
     "Hz."},
    {"act:goalCompass", false,
     [](Editor& e, const std::string&) { e.design().brain.goalCompass = !e.design().brain.goalCompass; },
     [](const Editor& e, const std::string&) { return e.design().brain.goalCompass; },
     "Adds 3 inputs: direction to the terrain's finish line (sin, cos in the chest frame) and distance to it. Points "
     "forward when there is no finish."},
    {"act:energy", false,
     [](Editor& e, const std::string&) { e.design().brain.energyEnabled = !e.design().brain.energyEnabled; },
     [](const Editor& e, const std::string&) { return e.design().brain.energyEnabled; },
     "Gives the robot a battery: motors, thrusters and jumps use energy, it regenerates slowly, and actuators stop "
     "when it is empty. Adds an 'energy' input."},
    // ---- Part ----
    {"toggleShape", false, [](Editor& e, const std::string&) { e.togglePartShape(e.selection().id); }, nullptr,
     nullptr},
    {"act:shapeCycle", false,
     [](Editor& e, const std::string&) {
         if (auto* p = selectedPart(e)) e.togglePartShape(p->id);
     },
     nullptr,
     "Switch the part's shape: Box -> Circle -> Capsule -> Polygon. The size is converted so the part stays about as "
     "big."},
    {"act:materialCycle", false,
     [](Editor& e, const std::string&) {
         if (auto* p = selectedPart(e)) cycleMaterial(*p);
     },
     nullptr,
     "Material preset: sets friction and bounciness (Rubber grips and bounces, Ice slides, Metal is dense). Editing "
     "either value makes it Custom."},
    {"act:autoMass", false,
     [](Editor& e, const std::string&) {
         if (auto* p = selectedPart(e)) setMassFromMaterial(*p);
     },
     nullptr, "Set the mass from the part's area times the material's density (Custom uses 1 kg/m^2)."},
    // ---- Joint ----
    {"jointMotorToggle", false,
     [](Editor& e, const std::string&) {
         if (auto* j = e.design().findJoint(e.selection().id)) j->motorEnabled = !j->motorEnabled;
     },
     [](const Editor& e, const std::string&) {
         auto* j = e.design().findJoint(e.selection().id);
         return j && j->motorEnabled;
     },
     "Turn the motor on or off. Off = the joint swings freely (its network output still exists but does nothing). On "
     "wheels in Spring mode: whether the network drives the wheel."},
    {"jointLimitToggle", false,
     [](Editor& e, const std::string&) {
         if (auto* j = e.design().findJoint(e.selection().id)) j->limitEnabled = !j->limitEnabled;
     },
     [](const Editor& e, const std::string&) {
         auto* j = e.design().findJoint(e.selection().id);
         return j && j->limitEnabled;
     },
     "Restrict how far the joint can rotate (hinge) or slide (piston), relative to the pose in the editor."},
    {"act:jointType", false,
     [](Editor& e, const std::string&) {
         if (auto* j = selectedJoint(e)) cycleJointType(e.design(), *j);
     },
     nullptr,
     "Hinge: rotates around the anchor. Piston: the child slides along an axis without rotating. Wheel: the child "
     "spins freely on a sprung suspension."},
    {"act:jointControl", false,
     [](Editor& e, const std::string&) {
         if (auto* j = selectedJoint(e)) cycleJointControl(*j);
     },
     nullptr,
     "What the network output does. Speed: motor speed. Servo: target position within the limits. Spring: shifts a "
     "spring's rest position. Passive: nothing (spring only, no output)."},
    {"act:senseLoad", false,
     [](Editor& e, const std::string&) {
         if (auto* j = selectedJoint(e)) j->senseLoad = !j->senseLoad;
     },
     [](const Editor& e, const std::string&) {
         auto* j = selectedJoint(e);
         return j && j->senseLoad;
     },
     "Adds an input with the motor's current torque/force as a fraction of its maximum, so the robot can feel weight "
     "on a leg."},
    {"act:swapAB", false,
     [](Editor& e, const std::string&) {
         if (e.selection().is(SelType::Joint) && e.design().swapJointBodies(e.selection().id))
             e.showToast("Swapped parent and child");
     },
     nullptr, "Swap parent and child. Limits and the slide axis are converted so the joint behaves the same."},
    // ---- Thruster ----
    {"act:thrusterMode", false,
     [](Editor& e, const std::string&) {
         if (auto* t = selectedThruster(e)) t->mode = cycleEnum(t->mode, 2);
     },
     [](const Editor& e, const std::string&) {
         auto* t = selectedThruster(e);
         return t && t->mode == DesignThruster::Mode::Impulse;
     },
     "Continuous: the network sets the thrust each step. Jump (impulse): a positive output fires one kick, then waits "
     "for the cooldown."},
    // ---- Contact sensor ----
    {"act:senseForce", false,
     [](Editor& e, const std::string&) {
         if (auto* s = selectedSensor(e)) s->senseForce = !s->senseForce;
     },
     [](const Editor& e, const std::string&) {
         auto* s = selectedSensor(e);
         return s && s->senseForce;
     },
     "Adds an input: how hard the parent part presses on the ground, relative to the robot's weight (0..1)."},
    {"act:senseSlope", false,
     [](Editor& e, const std::string&) {
         if (auto* s = selectedSensor(e)) s->senseSlope = !s->senseSlope;
     },
     [](const Editor& e, const std::string&) {
         auto* s = selectedSensor(e);
         return s && s->senseSlope;
     },
     "Adds an input: tilt of the ground the parent part touches (positive = rising ahead)."},
    {"act:senseHeight", false,
     [](Editor& e, const std::string&) {
         if (auto* s = selectedSensor(e)) s->senseHeight = !s->senseHeight;
     },
     [](const Editor& e, const std::string&) {
         auto* s = selectedSensor(e);
         return s && s->senseHeight;
     },
     "Adds an input: the parent part's height above the terrain (1 = nothing within range below)."},
    {"act:senseAccel", false,
     [](Editor& e, const std::string&) {
         if (auto* s = selectedSensor(e)) s->senseAccel = !s->senseAccel;
     },
     [](const Editor& e, const std::string&) {
         auto* s = selectedSensor(e);
         return s && s->senseAccel;
     },
     "Adds 2 inputs: the parent part's acceleration (x, y) in the chest frame - an accelerometer for impacts and "
     "falls."},
    {"act:gripCycle", false,
     [](Editor& e, const std::string&) {
         if (auto* s = selectedSensor(e)) s->grip = cycleEnum(s->grip, 3);
     },
     [](const Editor& e, const std::string&) {
         auto* s = selectedSensor(e);
         return s && s->grip != DesignSensor::Grip::None;
     },
     "Grip actuator on the parent part (adds an output). Variable friction: the network sets how grippy it is. Sticky: "
     "it welds to the ground while touching and the output is positive."},
    // ---- Ray sensor ----
    {"rayWorldToggle", false,
     [](Editor& e, const std::string&) {
         if (auto* s = e.design().findRaySensor(e.selection().id)) s->worldAligned = !s->worldAligned;
     },
     [](const Editor& e, const std::string&) {
         auto* s = e.design().findRaySensor(e.selection().id);
         return s && s->worldAligned;
     },
     "Gimballed: the fan keeps its angle in the world (stays level as the part tilts). Body: the fan rotates with the "
     "part."},
    {"act:rayHitType", false,
     [](Editor& e, const std::string&) {
         if (auto* r = selectedRaySensor(e)) r->senseHitType = !r->senseHitType;
     },
     [](const Editor& e, const std::string&) {
         auto* r = selectedRaySensor(e);
         return r && r->senseHitType;
     },
     "Adds 2 inputs per ray: whether the hit is an obstacle, and whether it is past the finish line."},
    // ---- Parent of the selected joint / attachment (slots "A", "B", "host") ----
    {"act:parentOpen:A", false, [](Editor& e, const std::string&) { toggleParentChooser(e, "A"); },
     [](const Editor& e, const std::string&) { return e.tools().parentChooser == "A"; },
     "Parent (body A) of this joint. Hinge angles, slide axes and limits are measured relative to it. Click to choose "
     "another part."},
    {"act:parentOpen:B", false, [](Editor& e, const std::string&) { toggleParentChooser(e, "B"); },
     [](const Editor& e, const std::string&) { return e.tools().parentChooser == "B"; },
     "Child (body B) of this joint: the part that moves relative to the parent. Click to choose another part from a "
     "list or on the canvas."},
    {"act:parentOpen:", true, [](Editor& e, const std::string& arg) { toggleParentChooser(e, arg); },
     [](const Editor& e, const std::string& arg) { return e.tools().parentChooser == arg; },
     "Part this item is attached to; it moves with that part. Click to choose another part (the item stays where it is "
     "in the world)."},
    {"act:pickParent:", true,
     [](Editor& e, const std::string& arg) {
         e.tools().pickParentSlot = arg;
         e.tools().parentChooser.clear();
     },
     [](const Editor& e, const std::string& arg) { return e.tools().pickParentSlot == arg; },
     "Click a part in the canvas to use it (Esc cancels)."},
    {"act:parent:", true, setParentFromArg, isCurrentParent,
     "Use this part. The item keeps its world position and direction."},
    {"delete", true, [](Editor& e, const std::string&) { e.deleteSelected(); }, nullptr,
     "Remove it from the design (Del key). Deleting a part also removes everything attached to it. Undo with Ctrl+Z."},
    // ---- Train tab ----
    {"strategyToggle", false,
     [](Editor& e, const std::string&) {
         EvoStrategyType& s = e.training().strategy;
         s = s == EvoStrategyType::NEAT ? EvoStrategyType::OpenAI_ES : EvoStrategyType::NEAT;
     },
     [](const Editor& e, const std::string&) { return e.training().strategy == EvoStrategyType::OpenAI_ES; },
     "Evolution algorithm. NEAT evolves network weights and structure. OpenAI-ES tunes a fixed-size network with "
     "gradient estimates from noise."},
    {"elitismToggle", false,
     [](Editor& e, const std::string&) { e.training().neat.elitism = !e.training().neat.elitism; },
     [](const Editor& e, const std::string&) { return e.training().neat.elitism; },
     "Copy the best robots unchanged into the next generation, so the best result is never lost."},
    {"esMirroredToggle", false,
     [](Editor& e, const std::string&) { e.training().es.mirroredSampling = !e.training().es.mirroredSampling; },
     [](const Editor& e, const std::string&) { return e.training().es.mirroredSampling; },
     "OpenAI-ES: test each noise sample with + and - sign (mirrored sampling). Reduces noise in the gradient "
     "estimate."},
    {"esAdamToggle", false, [](Editor& e, const std::string&) { e.training().es.useAdam = !e.training().es.useAdam; },
     [](const Editor& e, const std::string&) { return e.training().es.useAdam; },
     "OpenAI-ES: use the Adam optimizer for updates instead of plain gradient steps."},
    {"esRankNormToggle", false,
     [](Editor& e, const std::string&) { e.training().es.rankNormalization = !e.training().es.rankNormalization; },
     [](const Editor& e, const std::string&) { return e.training().es.rankNormalization; },
     "OpenAI-ES: use fitness ranks instead of raw values when estimating the gradient. More robust to outliers."},
    {"openFitness", false, [](Editor& e, const std::string&) { e.ui().showFitnessEditor(); }, nullptr,
     "Open the fitness editor: choose what 'good' means for evolution (distance, speed, staying upright, ...)."},
    {"clearSeed", false, [](Editor& e, const std::string&) { e.clearNetwork(); }, nullptr,
     "Forget the loaded network, so the next Run starts from random networks."},
    // ---- Terrain tab ----
    {"terrainTypeCycle", false, [](Editor& e, const std::string&) { cycleTerrainType(e); }, nullptr,
     "Cycle the generated terrain type (flat, hills, stairs, gaps, rubble, slope, mixed)."},
    {"terrainNewSeed", false, [](Editor& e, const std::string&) { e.terrainEditor().newSeed(); }, nullptr,
     "Generate a new random variation of the current terrain type."},
    {"terrainRandomToggle", false, [](Editor& e, const std::string&) { e.terrainEditor().toggleRandomize(); },
     [](const Editor& e, const std::string&) { return e.terrainEditor().randomize(); },
     "Training on a new random terrain every generation, so robots learn to handle terrain in general. The champion is "
     "judged on fixed validation terrains."},
    {"terrainEditToggle", false, [](Editor& e, const std::string&) { e.terrainEditor().toggleEditMode(); },
     [](const Editor& e, const std::string&) { return e.terrainEditor().editMode(); },
     "Edit the terrain by hand in the canvas: drag ground vertices, obstacles and the spawn/finish markers (Tab)."},
    {"addObstacle", false, [](Editor& e, const std::string&) { e.terrainEditor().addObstacle(); }, nullptr,
     "Add a box obstacle to the terrain. This switches the terrain to hand-edited."},
    {"addFinish", false, [](Editor& e, const std::string&) { e.terrainEditor().addFinish(); }, nullptr,
     "Add a finish line, used by Course Progress / Finish Bonus fitness, the goal compass and ray hit types."},
};

}  // namespace

const ActionSpec* findAction(const std::string& id, std::string* arg) {
    for (const ActionSpec& a : kActions)
        if (!a.prefix && id == a.id) {
            if (arg) arg->clear();
            return &a;
        }
    for (const ActionSpec& a : kActions) {
        const std::string prefix = a.id;
        if (a.prefix && id.compare(0, prefix.size(), prefix) == 0) {
            if (arg) *arg = id.substr(prefix.size());
            return &a;
        }
    }
    return nullptr;
}

bool actionAllowedWhileRunning(const std::string& id) {
    return id.rfind("act:ses:", 0) == 0 || id == "act:skills" || id == "act:saveToTarget" ||
           id.rfind("act:test", 0) == 0;  // the test panel edits keys while driving
}

bool runAction(Editor& editor, const std::string& id) {
    const bool running = editor.isSimRunning();
    if (running && !actionAllowedWhileRunning(id)) return false;
    const bool isAct = id.rfind("act:", 0) == 0;
    if (isAct) {
        // Areas with their own dispatch come first.
        const std::string a = id.substr(4);
        if (a == "saveToTarget") {
            editor.slots().saveChampionToTarget();
            return true;
        }
        if (editor.slots().sessionAction(a)) return true;
        if (editor.testDrive().action(a)) return true;
        if (running) return true;
        if (editor.slots().controllerAction(a)) return true;
    }
    std::string arg;
    if (const ActionSpec* spec = findAction(id, &arg)) {
        spec->run(editor, arg);
        return true;
    }
    return isAct;  // an "act:" button always takes the click
}

bool actionIsOn(const Editor& editor, const std::string& id) {
    if (id.rfind("act:", 0) == 0) {
        const std::string a = id.substr(4);
        bool on = false;
        if (editor.testDrive().actionOn(a, on) || editor.slots().controllerActionOn(a, on)) return on;
    }
    std::string arg;
    const ActionSpec* spec = findAction(id, &arg);
    return spec && spec->isOn && spec->isOn(editor, arg);
}

const char* actionHelp(const std::string& id) {
    const ActionSpec* spec = findAction(id);
    return spec ? spec->help : nullptr;
}

}  // namespace mech
