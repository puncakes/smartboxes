// Committing properties-panel fields: which object a field belongs to and what must follow a
// change. The fields themselves (labels, clamping, tooltips) are in commands/property_fields.cpp;
// buttons are in commands/actions.cpp.
#include "editor/editor.h"
#include "editor/commands/property_fields.h"
#include "editor/ui/properties_layout.h"
#include "editor/ui/ui_text.h"
#include "terrain/story_script.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace mech {

void Editor::togglePartShape(int partId) {
    if (auto* p = _doc.design.findPart(partId)) p->cycleShape();
}

void Editor::syncLiveThruster(int designThrusterId) {
    if (!_simRunner.isRunning()) return;
    // Find design thruster index
    int designIdx = -1;
    for (size_t i = 0; i < _doc.design.thrusters.size(); ++i)
        if (_doc.design.thrusters[i].id == designThrusterId) {
            designIdx = (int)i;
            break;
        }
    if (designIdx < 0) return;
    auto* dt = _doc.design.findThruster(designThrusterId);
    if (!dt) return;
    auto syncOneRobot = [&](Robot& robot) {
        auto& tIdx = robot.thrusterIndexList();
        if (designIdx >= (int)tIdx.size()) return;
        Thruster* pt = robot.thrusterByIndex(tIdx[designIdx]);
        if (!pt) return;
        pt->localOffset = dt->localOffset;
        pt->localDirection = dt->localDirection;
        pt->maxForce = dt->maxForce;
    };
    for (auto& r : _simRunner.population()) syncOneRobot(r);
}

// ---------------------------------------------------------------------------
// Committing a properties field. Values are clamped and stored by the field tables
// (commands/property_fields.cpp); this decides which object a field belongs to and does what must
// follow a change (keeping joints attached, updating a running simulation).
// ---------------------------------------------------------------------------

// A part moved or turned: joints keep their world anchor, so their part-local anchors change.
void Editor::afterPartEdit(const DesignPart& p, const std::string& field) {
    if (field != "partPosX" && field != "partPosY" && field != "partAngle") return;
    RobotDesign& d = _doc.design;
    for (auto& j : d.joints)
        if (j.bodyA == p.id || j.bodyB == p.id) refreshJointLocals(j, d.findPart(j.bodyA), d.findPart(j.bodyB));
}

void Editor::afterJointEdit(DesignJoint& j, const std::string& field) {
    if (field == "jointAx" || field == "jointAy")
        refreshJointLocals(j, _doc.design.findPart(j.bodyA), _doc.design.findPart(j.bodyB));
}

// The direction stays a unit vector; a running simulation's thrusters follow the edit.
void Editor::afterThrusterEdit(DesignThruster& t, const std::string& field) {
    if (field == "thrusterDirX" || field == "thrusterDirY") {
        const double len = std::sqrt(t.localDirection.x * t.localDirection.x + t.localDirection.y * t.localDirection.y);
        if (len > 1e-6) {
            t.localDirection.x /= len;
            t.localDirection.y /= len;
        }
    }
    syncLiveThruster(t.id);
}

// Mass / friction of every part of a multi-selection.
void Editor::applyMultiPartEdit(const std::string& field, double v) {
    for (int pid : _sel.multiIds) {
        auto* p = _doc.design.findPart(pid);
        if (!p) continue;
        if (field == "multiMass") {
            if (v >= 0.05) p->mass = v;
        } else if (field == "multiFriction")
            p->friction = std::clamp(v, 0.0, 1.5);
    }
}

void Editor::commitPropertyEdit(const std::string& fieldName, const std::string& value, int itemId) {
    RobotDesign& design = _doc.design;

    // Text fields.
    if (fieldName == "partName") {
        std::string name = trimmed(value);
        if (auto* p = design.findPart(itemId); p && !name.empty()) p->name = name;
        return;
    }
    if (fieldName == "tLevelName" || fieldName == "tLevelBrief") {
        _terrainEditor.setLevelText(fieldName, trimmed(value));
        return;
    }
    if (fieldName == "tNpcName") {
        _terrainEditor.setNpcName(trimmed(value));
        return;
    }
    if (fieldName == "tZoneName" || fieldName == "tZoneTarget") {
        _terrainEditor.setZoneText(fieldName, trimmed(value));
        return;
    }
    if (fieldName.rfind("tActDo:", 0) == 0) {  // an Effect action's script
        const std::string wrong = checkStoryEffects(trimmed(value));
        if (!wrong.empty()) return showToast(wrong);
        _terrainEditor.setActionText(std::atoi(fieldName.c_str() + 7), trimmed(value));
        return;
    }
    if (fieldName == "tEvIf") {  // (a toast says what is wrong with script that does not parse)
        _terrainEditor.setEventCond(trimmed(value));
        return;
    }
    if (fieldName == "tDecName") {
        _terrainEditor.setDecorName(trimmed(value));
        return;
    }
    if (fieldName.rfind("tShopId:", 0) == 0) return _terrainEditor.setShopText(std::atoi(fieldName.c_str() + 8), "id", trimmed(value));
    if (fieldName.rfind("tShopName:", 0) == 0)
        return _terrainEditor.setShopText(std::atoi(fieldName.c_str() + 10), "name", trimmed(value));
    if (fieldName.rfind("tShopPrice:", 0) == 0) {  // "tShopPrice:<shop>.<item>"; empty = the default price
        const size_t dot = fieldName.find('.');
        const std::string v = trimmed(value);
        _terrainEditor.setShopPrice(std::atoi(fieldName.c_str() + 11), dot == std::string::npos ? -1 : std::atoi(fieldName.c_str() + dot + 1),
                                    v.empty() || v.find_first_not_of("0123456789") != std::string::npos ? -1 : std::atoi(v.c_str()));
        return;
    }
    if (fieldName.rfind("tLayName:", 0) == 0) {
        _terrainEditor.setLayerName(std::atoi(fieldName.c_str() + 9), trimmed(value));
        return;
    }
    if (fieldName.rfind("tActText:", 0) == 0) {
        _terrainEditor.setActionText(std::atoi(fieldName.c_str() + 9), trimmed(value));
        return;
    }
    // Selected controller (subsystem) page: name, skill names, hold time, signals.
    if (fieldName == "subName" || fieldName == "subHold" || fieldName == "subSignals" ||
        fieldName.rfind("skillName:", 0) == 0) {
        _slots.applyEditForSubsystem(fieldName, value);
        return;
    }

    double v = 0;
    if (!evalNumber(value, v)) return;

    // Train / Terrain tab and robot-wide fields apply whatever is selected.
    if (fieldName.size() > 1 && fieldName[0] == 't' && std::isupper((unsigned char)fieldName[1])) {
        _terrainEditor.applyFieldEdit(fieldName, v);  // tSpawnX, tObsW, ...: the terrain and its selection
        return;
    }
    if (_terrainEditor.applyGeneratorField(fieldName, v)) return;
    if (setField(_training, fieldName, v)) {
        if (fieldName == "simTimeStep" && _simRunner.isRunning()) _simRunner.setTimeStep(_training.timeStep);
        return;
    }
    if (setField(design, fieldName, v)) {  // gravity: also the run configuration and a running simulation
        _training.gravity = Vec2(0, v);
        if (_simRunner.isRunning()) _simRunner.setGravity(Vec2(_simRunner.config().gravity.x, v));
        return;
    }
    if (setField(design.brain, fieldName, v)) return;

    // Fields of the selected item.
    switch (_sel.type) {
        case SelType::Part:
            if (auto* p = design.findPart(itemId); p && setField(*p, fieldName, v)) afterPartEdit(*p, fieldName);
            break;
        case SelType::Joint:
            if (auto* j = design.findJoint(itemId); j && setField(*j, fieldName, v)) afterJointEdit(*j, fieldName);
            break;
        case SelType::Thruster:
            if (auto* t = design.findThruster(itemId); t && setField(*t, fieldName, v))
                afterThrusterEdit(*t, fieldName);
            break;
        case SelType::Sensor:
            if (auto* s = design.findSensor(itemId)) setField(*s, fieldName, v);
            break;
        case SelType::RaySensor:
            if (auto* s = design.findRaySensor(itemId)) setField(*s, fieldName, v);
            break;
        case SelType::Scanner:
            if (auto* s = design.findScanner(itemId)) setField(*s, fieldName, v);
            break;
        case SelType::MultiPart: applyMultiPartEdit(fieldName, v); break;
        default: break;
    }
}

}  // namespace mech
