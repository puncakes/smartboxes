// Robot tab: the overview when nothing is selected, and the page of the selected item.
#include "editor/ui/properties_builder.h"
#include "robot/part_catalog.h"

namespace mech {
namespace props {

void Builder::robotTab() {
    if (out.isSimRunning) {
        label("Robot: " + (design ? design->name : ""), lm.fontMedium(), Color{0.85, 0.86, 0.9});
        curY -= lm.gapL();
        note("Simulation running: the design is");
        note("locked. Stats are on the Train tab.");
        if (design)
            note(std::to_string(design->parts.size()) + " parts, " + std::to_string(design->joints.size()) +
                 " hinges, " + std::to_string(design->thrusters.size()) + " thrusters, " +
                 std::to_string(design->sensors.size() + design->raySensors.size()) + " sensors");
        return;
    }
    switch (editor.selection().type) {
        case SelType::None: robotOverview(); break;
        case SelType::Part: partProps(); break;
        case SelType::MultiPart: multiPartProps(); break;
        case SelType::Joint: jointProps(); break;
        case SelType::Thruster: thrusterProps(); break;
        case SelType::Sensor: sensorProps(); break;
        case SelType::RaySensor: raySensorProps(); break;
        case SelType::Scanner: scannerProps(); break;
        case SelType::Subsystem: subsystemProps(); break;
    }
}

// Nothing selected: robot-wide settings, structure tree, brain extras.
void Builder::robotOverview() {
    label("Robot: " + (design ? design->name : ""), lm.fontMedium(), Color{0.85, 0.86, 0.9});
    curY -= lm.gapL();
    addField("gravityY", fieldLabel("gravityY"), curY, fieldText(*design, "gravityY"), -1, lm.wPct(10));
    curY -= lm.gapL();
    fullButton("selfCollisionToggle", design && design->selfCollision ? "Self-collision: On" : "Self-collision: Off");
    label("File: " + editor.displayFilename() + (editor.isDirty() ? " *" : ""), lm.fontSmall(), Theme::CaptionText);
    curY -= lm.gapL();
    if (!design) return;
    // What the robot costs to build (robot/part_catalog.h: designCost), against the course's budget if it has one.
    {
        const int cost = (int)designCost(*design), budget = editor.activeTerrain().level.budget;
        const bool over = budget > 0 && cost > budget;
        label("Cost: " + std::to_string(cost) + (budget > 0 ? " / budget " + std::to_string(budget) : std::string()),
              lm.fontSmall(), over ? Color{1.0, 0.45, 0.35} : Color{0.86, 0.74, 0.38});
        curY -= lm.gapL();
    }
    structureTree();
    curY -= lm.gapXS();
    brainSection();
    curY -= lm.gapXS();
    controllersSection();
    curY -= lm.gapXS();
    note((design->classicController() ? "Inputs " : "Robot inputs ") +
         std::to_string(std::max(4, design->inputCountNeeded())) + "  /  outputs " +
         std::to_string(std::max(1, design->outputCountNeeded())));
}

// Each part with its attachments, then the joints it parents (it is body A)
// followed by the child part (body B), nested.
void Builder::structureTree() {
    const double rowW = lm.rightPanelW() - lm.wPct(20);
    const int nItems = (int)(design->parts.size() + design->joints.size() + design->thrusters.size() +
                             design->sensors.size() + design->raySensors.size() + design->scanners.size());
    if (!section("structure", "Structure", (int)design->parts.size(), 30)) return;
    auto addTreeRow = [&](int depth, int id, SelType type, const std::string& label) {
        const double ind = lm.wPct(12) * depth;
        out.rows.push_back(
            ListRow{UIRect{out.px + lm.wPct(10) + ind, curY - lm.hPct(2), rowW - ind, lm.hPct(16)}, id, type, label});
        curY -= lm.gapL();
    };
    std::vector<int> visited;
    auto seen = [&](int id) { return std::find(visited.begin(), visited.end(), id) != visited.end(); };
    std::function<void(int, int)> visit = [&](int pid, int depth) {
        visited.push_back(pid);
        addTreeRow(depth, pid, SelType::Part,
                   partName(design, pid) + (pid == design->parts.front().id ? "  (chest)" : ""));
        for (auto& t : design->thrusters)
            if (t.body == pid)
                addTreeRow(depth + 1, t.id, SelType::Thruster,
                           t.mode == DesignThruster::Mode::Gun       ? "Gun"
                           : t.mode == DesignThruster::Mode::Impulse ? "Jump pad"
                                                                     : "Thruster");
        for (auto& s : design->sensors)
            if (s.body == pid)
                addTreeRow(depth + 1, s.id, SelType::Sensor,
                           s.senseAccel && !s.senseForce && !s.senseSlope && !s.senseHeight &&
                                   s.grip == DesignSensor::Grip::None
                               ? "Sensor (IMU)"
                               : "Contact sensor");
        for (auto& s : design->raySensors)
            if (s.body == pid) addTreeRow(depth + 1, s.id, SelType::RaySensor, "Rays x" + std::to_string(s.count));
        for (auto& s : design->scanners)
            if (s.body == pid) addTreeRow(depth + 1, s.id, SelType::Scanner, "Scanner x" + std::to_string(s.count));
        for (auto& j : design->joints) {
            if (j.bodyA != pid) continue;
            addTreeRow(depth + 1, j.id, SelType::Joint,
                       std::string(jointTypeName(j.type)) + " -> " + partName(design, j.bodyB));
            if (!seen(j.bodyB) && design->findPart(j.bodyB)) visit(j.bodyB, depth + 2);
        }
    };
    for (auto& p : design->parts)
        if (!seen(p.id)) visit(p.id, 0);
    if (nItems == (int)design->parts.size()) note("Add hinges/sensors from the library.");
}

void Builder::brainSection() {
    const BrainConfig& b = design->brain;
    if (!section("brain", "Brain extras", -1)) return;
    fieldRow(b, "brainClockCount");
    if (b.clockCount > 0) {
        fieldRow(b, "brainClockHz");
        actButton("clockEvolve", b.clockEvolve ? "Clock rate: evolved" : "Clock rate: fixed");
    }
    fieldRow(b, "brainMemory");
    actButton("goalCompass", b.goalCompass ? "Goal compass: On" : "Goal compass: Off");
    actButton("enemyCompass", b.enemyCompass ? "Enemy compass: On" : "Enemy compass: Off");
    actButton("energy", b.energyEnabled ? "Energy budget: On" : "Energy budget: Off");
    if (b.energyEnabled) {
        fieldRow(b, "brainEnergyCap");
        fieldRow(b, "brainEnergyRegen");
        fieldRow(b, "brainThrustEnergy");
        note("Empty battery stops motors/thrust.");
    }
    ioNote(2 * b.clockCount + b.memoryCells + (b.goalCompass ? 3 : 0) + (b.enemyCompass ? 3 : 0) +
               (b.energyEnabled ? 1 : 0),
           b.memoryCells + (b.clockCount > 0 && b.clockEvolve ? 1 : 0));
}

void Builder::partProps() {
    auto* p = design ? design->findPart(editor.selection().id) : nullptr;
    if (!p) return;
    crumb("Robot > Part");
    title(std::to_string(p->id) + ": " + p->name);
    addField("partName", "Name:", curY, p->name, p->id, lm.wPct(10));
    curY -= lm.gapL();
    divider();
    controllerRow();
    label("Shape:", lm.fontSmall(), Theme::LabelText);
    static const char* kShapeName[] = {"Box", "Circle", "Capsule", "Polygon"};
    out.statics.push_back(
        StaticText{kShapeName[p->shape], out.px + lm.wPct(100), curY, lm.fontBody(), Color{0.9, 0.92, 0.95}});
    sideButton("act:shapeCycle", "Next");
    curY -= lm.gapL();
    actButton("artCycle", "Art: " + (p->art.empty() ? std::string("none") : p->art));

    subheadRule("Transform");
    fieldRow(*p, "partPosX", p->id);
    fieldRow(*p, "partPosY", p->id);
    field(*p, "partAngle", p->id);
    curY -= lm.gapXL();

    subheadRule("Physics");
    actButton("materialCycle", std::string("Material: ") + partMaterialName(p->material));
    field(*p, "partMass", p->id);
    sideButton("act:autoMass", "Auto");
    curY -= lm.gapL();
    fieldRow(*p, "partFriction", p->id);
    fieldRow(*p, "partRestitution", p->id);
    field(*p, "partHp", p->id);
    curY -= lm.gapXL();

    subheadRule("Size");
    if (p->shape != DesignPart::Circle) {
        const bool cap = p->shape == DesignPart::Capsule;
        if (p->shape == DesignPart::Polygon) fieldRow(*p, "partSides", p->id);
        fieldRow(*p, "partWidth", p->id, cap ? "Length:" : "Width:");
        fieldRow(*p, "partHeight", p->id, cap ? "Diameter:" : "Height:");
        if (p->shape == DesignPart::Polygon) note("Drag corners; Sides resets.");
    } else {
        fieldRow(*p, "partRadius", p->id);
    }
    curY -= lm.gapS();
    deleteButton("deletePart", "Delete Part");
    curY -= lm.gapL() + lm.gapS();  // the button does not advance
    structureTree();  // Ctrl / Shift+click or drag over its rows to select more parts
}

void Builder::multiPartProps() {
    const std::string n = std::to_string(editor.selection().multiIds.size());
    crumb("Robot > Multi-Select");
    title(n + " parts selected");
    divider();
    controllerRow();
    label("Bulk edit:", lm.fontSmall(), Theme::SubheadText);
    curY -= lm.gapL();
    fieldRow("multiMass", "Mass:", "");
    fieldRow("multiFriction", "Friction:", "");
    curY -= lm.gapS();
    note("Drag to move together; the box");
    note("handles resize / rotate them.");
    note("Ctrl+click toggles a part. In the");
    note("list: Shift+click or drag = range.");
    curY -= lm.gapS();
    deleteButton("deleteMulti", "Delete Selected (" + n + ")");
    curY -= lm.gapL() + lm.gapS();  // the button does not advance
    structureTree();
}

void Builder::jointProps() {
    auto* j = design ? design->findJoint(editor.selection().id) : nullptr;
    if (!j) return;
    crumb("Robot > Joint");
    title("Joint #" + std::to_string(j->id));
    divider();
    controllerRow();
    label("Connects", lm.fontSmall(), Theme::SubheadText);
    curY -= lm.gapM();
    parentRow("A", "Parent A:", j->bodyA, j->bodyB);
    parentRow("B", "Child B:", j->bodyB, j->bodyA);
    actButton("swapAB", "Swap parent / child");
    curY -= lm.gapS();
    subhead("Anchor");
    curY -= lm.gapM();
    fieldRow(*j, "jointAx", j->id);
    field(*j, "jointAy", j->id);
    curY -= lm.gapXL();

    using JT = DesignJoint::Type;
    using JC = DesignJoint::Control;
    const bool piston = j->type == JT::Piston, wheel = j->type == JT::Wheel;
    actButton("jointType", std::string("Type: ") + jointTypeName(j->type));
    actButton("jointControl", std::string("Control: ") + jointControlName(j->control));
    note(j->control == JC::Speed   ? "Network sets the motor speed."
         : j->control == JC::Servo ? "Network sets a target position."
         : j->control == JC::Spring
             ? (wheel ? "Sprung suspension; network drives." : "Spring; network shifts its rest pose.")
             : "Spring only, no network output.");
    curY -= lm.gapS();

    subhead("Motor");
    curY -= lm.gapM();
    if (j->control != JC::Passive) {
        fieldRow(*j, "jointMaxForce", j->id, piston ? "Max Force:" : "Max Torque:");
        fieldRow(*j, "jointMaxSpeed", j->id);
    }
    if (j->control == JC::Speed || (j->control == JC::Spring && wheel))
        toggleRow("jointMotorToggle", "Enabled:", j->motorEnabled);
    if (j->control == JC::Servo) fieldRow(*j, "jointServoGain", j->id);
    if (j->control == JC::Spring || j->control == JC::Passive || wheel) {
        fieldRow(*j, "jointSpringHz", j->id, wheel ? "Susp. Hz:" : "Spring Hz:");
        fieldRow(*j, "jointSpringDamping", j->id);
    }
    curY -= lm.gapS();

    if (piston || wheel) {
        subhead(piston ? "Slide axis" : "Suspension");
        curY -= lm.gapM();
        fieldRow(*j, "jointAxisDeg", j->id);
        if (piston) toggleRow("jointLimitToggle", "Limits:", j->limitEnabled);
        if (wheel || j->limitEnabled) {
            fieldRow(*j, "jointLowerT", j->id);
            fieldRow(*j, "jointUpperT", j->id);
        }
        note("Drag the round handle to aim.");
        curY -= lm.gapS();
    } else {
        toggleRow("jointLimitToggle", "Limits:", j->limitEnabled);
        if (j->limitEnabled) {
            fieldRow(*j, "jointLowerDeg", j->id);
            fieldRow(*j, "jointUpperDeg", j->id);
        }
    }
    curY -= lm.gapS();
    fieldRow(*j, "jointBreakForce", j->id);
    note("0 = unbreakable.");
    actButton("senseLoad", j->senseLoad ? "Sense load: On" : "Sense load: Off");
    ioNote(2 + (j->senseLoad ? 1 : 0), j->hasOutput() ? 1 : 0);
    curY -= lm.gapS();
    label("Drag anchor in canvas to move", lm.fontTiny(), Theme::MutedText);
    curY -= lm.gapL();
    deleteButton("deleteJoint", "Delete Joint");
}

void Builder::thrusterProps() {
    auto* t = design ? design->findThruster(editor.selection().id) : nullptr;
    if (!t) return;
    const bool gun = t->mode == DesignThruster::Mode::Gun;
    crumb(gun ? "Robot > Gun" : "Robot > Thruster");
    title(std::string(gun ? "Gun #" : "Thruster #") + std::to_string(t->id));
    divider();
    controllerRow();
    parentRow("host", "Parent:", t->body, -1);
    subhead("Offset (local)");
    curY -= lm.gapM();
    fieldRow(*t, "thrusterOffX", t->id);
    field(*t, "thrusterOffY", t->id);
    curY -= lm.gapXL();
    subhead("Direction (local)");
    curY -= lm.gapM();
    fieldRow(*t, "thrusterDirX", t->id);
    field(*t, "thrusterDirY", t->id);
    curY -= lm.gapXL();
    if (!gun) fieldRow(*t, "thrusterMaxForce", t->id);
    const bool impulse = t->mode == DesignThruster::Mode::Impulse;
    actButton("thrusterMode", gun ? "Mode: Gun" : impulse ? "Mode: Jump (impulse)" : "Mode: Continuous");
    if (gun) {
        fieldRow(*t, "gunDamage", t->id);
        fieldRow(*t, "gunRange", t->id);
    }
    if (t->fires()) {
        fieldRow(*t, "thrusterImpulse", t->id);
        fieldRow(*t, "thrusterCooldown", t->id);
        note(gun ? "Shoots along the arrow when output > 0." : "Fires when output > 0 and ready.");
        curY -= lm.gapS();
    }
    fieldRow(*t, "thrusterGimbalDeg", t->id);
    note(gun ? "> 0 adds an aiming output." : "> 0 adds a steering output.");
    ioNote(gun ? 2 : 1, 1 + (t->gimbalRange > 0 ? 1 : 0));
    curY -= lm.gapS();
    label("Drag thruster point to move", lm.fontTiny(), Theme::MutedText);
    curY -= lm.gapL();
    deleteButton("deleteThruster", "Delete Thruster");
}

void Builder::sensorProps() {
    auto* s = design ? design->findSensor(editor.selection().id) : nullptr;
    if (!s) return;
    crumb("Robot > Sensor");
    title("Sensor #" + std::to_string(s->id));
    divider();
    controllerRow();
    parentRow("host", "Parent:", s->body, -1);
    subhead("Offset (local)");
    curY -= lm.gapM();
    fieldRow(*s, "sensorOffX", s->id);
    field(*s, "sensorOffY", s->id);
    curY -= lm.gapXL();
    fieldRow(*s, "sensorRadius", s->id);
    curY -= lm.gapS();
    subhead("Senses (host part)");
    curY -= lm.gapL();
    actButton("senseForce", s->senseForce ? "Contact force: On" : "Contact force: Off");
    actButton("senseSlope", s->senseSlope ? "Ground slope: On" : "Ground slope: Off");
    actButton("senseHeight", s->senseHeight ? "Height above ground: On" : "Height above ground: Off");
    actButton("senseAccel", s->senseAccel ? "Accelerometer (2): On" : "Accelerometer (2): Off");
    curY -= lm.gapS();
    subhead("Grip actuator");
    curY -= lm.gapL();
    actButton("gripCycle", s->grip == DesignSensor::Grip::None       ? "Grip: None"
                           : s->grip == DesignSensor::Grip::Friction ? "Grip: Variable friction"
                                                                     : "Grip: Sticky");
    if (s->grip == DesignSensor::Grip::Friction) {
        fieldRow(*s, "sensorGripMinF", s->id);
        fieldRow(*s, "sensorGripMaxF", s->id);
    } else if (s->grip == DesignSensor::Grip::Sticky) {
        fieldRow(*s, "sensorGripMaxForce", s->id);
        note("Output > 0 on ground welds it.");
    }
    ioNote(1 + s->extraInputs(), s->grip != DesignSensor::Grip::None ? 1 : 0);
    curY -= lm.gapS();
    label("Drag sensor point to move", lm.fontTiny(), Theme::MutedText);
    curY -= lm.gapL();
    deleteButton("deleteSensor", "Delete Sensor");
}

void Builder::raySensorProps() {
    auto* s = design ? design->findRaySensor(editor.selection().id) : nullptr;
    if (!s) return;
    crumb("Robot > Ray Sensor");
    title("Ray Sensor #" + std::to_string(s->id));
    divider();
    controllerRow();
    parentRow("host", "Parent:", s->body, -1);
    fieldRow(*s, "rayOffX", s->id);
    fieldRow(*s, "rayOffY", s->id);
    fieldRow(*s, "rayAngleDeg", s->id);
    fieldRow(*s, "rayFovDeg", s->id);
    fieldRow(*s, "rayCount", s->id);
    fieldRow(*s, "rayRange", s->id);
    fullButton("rayWorldToggle", s->worldAligned ? "Mount: Gimballed (level)" : "Mount: Body (rotates)");
    actButton("rayHitType", s->senseHitType ? "Hit types: On (+2/ray)" : "Hit types: Off");
    actButton("rayEnemy", s->senseEnemy ? "Enemies: On (+1/ray)" : "Enemies: Off");
    ioNote(s->count * (1 + (s->senseHitType ? 2 : 0) + (s->senseEnemy ? 1 : 0)), 0);
    label("0 deg = forward, -90 = down. Each ray is", lm.fontTiny(), Theme::MutedText);
    curY -= lm.gapM();
    label("one network input (1 = touching).", lm.fontTiny(), Theme::MutedText);
    curY -= lm.gapL();
    deleteButton("deleteRaySensor", "Delete Ray Sensor");
}

void Builder::scannerProps() {
    auto* s = design ? design->findScanner(editor.selection().id) : nullptr;
    if (!s) return;
    crumb("Robot > Terrain Scanner");
    title("Scanner #" + std::to_string(s->id));
    controllerRow();
    parentRow("host", "Parent:", s->body, -1);
    fieldRow(*s, "scanOffX", s->id);
    fieldRow(*s, "scanOffY", s->id);
    fieldRow(*s, "scanCount", s->id);
    fieldRow(*s, "scanSpacing", s->id);
    fieldRow(*s, "scanAhead", s->id);
    fieldRow(*s, "scanRange", s->id);
    note("Ground height per probe,");
    note("relative to the host.");
    ioNote(s->count, 0);
    curY -= lm.gapS();
    deleteButton("deleteScanner", "Delete Scanner");
}

// ===========================================================================
// Controllers: subsystems, skill libraries, train target
// ===========================================================================

}  // namespace props
}  // namespace mech
