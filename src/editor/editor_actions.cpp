// Property-panel actions for the newer design features: generic "act:" buttons
// (toggles and cycles) and numeric fields for joints/thrusters/sensors modes,
// part shapes and materials, terrain scanners, and the robot-wide brain extras.
#include "editor/editor.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace mech {

namespace {
template <class E> E cycleEnum(E v, int count) { return (E)(((int)v + 1) % count); }
} // namespace

// ---------------------------------------------------------------------------
// Copy / paste
// ---------------------------------------------------------------------------

static const char* kClipboardMarker = "\"clipboard\": \"neuralmech-parts\"";

void Editor::showToast(const std::string& msg){ _toast = msg; _toastTime = glfwGetTime(); }
std::string Editor::toast() const { return glfwGetTime() - _toastTime < 2.5 ? _toast : std::string(); }

void Editor::selectPartIds(const std::vector<int>& ids){
    if (ids.empty()) return;
    if (ids.size() == 1) { select(SelType::Part, ids[0]); return; }
    select(SelType::None, -1);
    _multiSelectedIds = ids;
    _selType = SelType::MultiPart; _selId = -1;
}

void Editor::selectAll(){
    if (_tool != Tool::Select || _simRunner.isRunning() || _terrainEdit) return;
    std::vector<int> ids;
    for (auto& p : _design.parts) ids.push_back(p.id);
    selectPartIds(ids);
}

void Editor::copySelection(){
    if (_terrainEdit) return;
    std::vector<int> ids;
    if (_selType == SelType::Part) ids.push_back(_selId);
    else if (_selType == SelType::MultiPart) ids = _multiSelectedIds;
    if (ids.empty()) { showToast("Copy: select one or more parts"); return; }
    RobotDesign frag = _design.copyParts(ids);
    std::string json = frag.toJsonString();
    json.insert(json.find('{') + 1, std::string("\n  ") + kClipboardMarker + ",");
    _clipboard = json;
    _pasteCount = 0;
    glfwSetClipboardString(_renderer.window(), json.c_str());
    showToast("Copied " + std::to_string(frag.parts.size()) + (frag.parts.size() == 1 ? " part" : " parts"));
}

void Editor::pasteClipboard(bool atCursor){
    if (_simRunner.isRunning() || _terrainEdit) return;
    // Prefer the system clipboard (paste between editor windows) when it holds parts.
    std::string json = _clipboard;
    if (const char* sys = glfwGetClipboardString(_renderer.window()))
        if (std::string(sys).find(kClipboardMarker) != std::string::npos) json = sys;
    if (json.empty()) { showToast("Paste: nothing copied yet"); return; }
    RobotDesign frag;
    frag.fromJsonString(json);
    if (frag.parts.empty()) return;

    Vec2 offset;
    bool cursorInCanvas = false;
    if (atCursor) {
        double mx, my;
        glfwGetCursorPos(_renderer.window(), &mx, &my);
        auto lm = _uiManager.layout();
        const double uiY = lm.winH - my;
        cursorInCanvas = mx >= lm.canvasX() && mx < lm.canvasX() + lm.canvasW() &&
                         uiY >= lm.canvasY() && uiY <= lm.canvasY() + lm.canvasH();
    }
    if (cursorInCanvas) {
        // Centre of the copied group's bounds goes to the mouse.
        Vec2 mn, mx;
        frag.bounds(mn, mx);
        offset = screenToWorldCursor() - (mn + mx) * 0.5;
    } else {
        ++_pasteCount;
        offset = Vec2(0.5, 0.5) * (double)_pasteCount;
    }
    auto ids = _design.pasteFragment(frag, offset);
    selectPartIds(ids);
    showToast("Pasted " + std::to_string(ids.size()) + (ids.size() == 1 ? " part" : " parts"));
}

Vec2 Editor::screenToWorldCursor(){
    double mx, my;
    glfwGetCursorPos(_renderer.window(), &mx, &my);
    return screenToWorld(mx, my);
}

void Editor::duplicateSelection(){
    if (_simRunner.isRunning() || _terrainEdit) return;
    std::vector<int> ids;
    if (_selType == SelType::Part) ids.push_back(_selId);
    else if (_selType == SelType::MultiPart) ids = _multiSelectedIds;
    if (ids.empty()) return;
    auto newIds = _design.pasteFragment(_design.copyParts(ids), Vec2(0.5, 0.5));
    selectPartIds(newIds);
    showToast("Duplicated " + std::to_string(newIds.size()) + (newIds.size() == 1 ? " part" : " parts"));
}

void Editor::togglePartShape(int partId){
    auto* p = _design.findPart(partId);
    if (!p) return;
    // Box -> Circle -> Capsule -> Polygon -> Box, keeping roughly the same size.
    switch (p->shape){
    case DesignPart::Box:
        p->radius = std::max(p->width, p->height) * 0.5;
        p->shape = DesignPart::Circle;
        break;
    case DesignPart::Circle:
        p->width = p->radius * 2.0;
        p->height = std::max(0.05, p->radius * 0.8);
        p->shape = DesignPart::Capsule;
        break;
    case DesignPart::Capsule:
        p->shape = DesignPart::Polygon;
        p->height = std::max(p->height, p->width * 0.6);
        p->makeRegularPolygon(5);
        break;
    case DesignPart::Polygon:
        p->shape = DesignPart::Box;
        p->verts.clear();
        break;
    }
}

void Editor::selectionParents(int& parent, int& child) const {
    parent = child = -1;
    switch (_selType) {
    case SelType::Joint:
        if (auto* j = _design.findJoint(_selId)) { parent = j->bodyA; child = j->bodyB; }
        break;
    case SelType::Thruster:  if (auto* t = _design.findThruster(_selId)) parent = t->body; break;
    case SelType::Sensor:    if (auto* s = _design.findSensor(_selId)) parent = s->body; break;
    case SelType::RaySensor: if (auto* s = _design.findRaySensor(_selId)) parent = s->body; break;
    case SelType::Scanner:   if (auto* s = _design.findScanner(_selId)) parent = s->body; break;
    default: break;
    }
}

void Editor::setParent(const std::string& slot, int partId){
    if (_simRunner.isRunning() || !_design.findPart(partId)) return;
    using AK = RobotDesign::AttachKind;
    bool ok = false;
    switch (_selType) {
    case SelType::Joint:
        if (slot == "A" || slot == "B") ok = _design.setJointBody(_selId, slot == "A", partId);
        break;
    case SelType::Thruster:  ok = _design.reparentAttachment(AK::Thruster, _selId, partId); break;
    case SelType::Sensor:    ok = _design.reparentAttachment(AK::Sensor, _selId, partId); break;
    case SelType::RaySensor: ok = _design.reparentAttachment(AK::RaySensor, _selId, partId); break;
    case SelType::Scanner:   ok = _design.reparentAttachment(AK::Scanner, _selId, partId); break;
    default: break;
    }
    _parentChooser.clear();
    const DesignPart* p = _design.findPart(partId);
    if (ok && p) showToast("Parent: " + (p->name.empty() ? "part " + std::to_string(p->id) : p->name));
    else if (!ok) showToast("A joint can't connect a part to itself");
}

void Editor::designAction(const std::string& a){
    if (_simRunner.isRunning()) return;
    // Parent editing: "parentOpen:<slot>", "parent:<slot>:<id>", "pickParent:<slot>", "swapAB".
    if (a.rfind("parentOpen:", 0) == 0) {
        const std::string slot = a.substr(11);
        _parentChooser = _parentChooser == slot ? "" : slot;
        _pickParentSlot.clear();
        return;
    }
    if (a.rfind("parent:", 0) == 0) {
        const size_t c = a.find(':', 7);
        if (c != std::string::npos) setParent(a.substr(7, c - 7), std::atoi(a.c_str() + c + 1));
        return;
    }
    if (a.rfind("pickParent:", 0) == 0) {
        _pickParentSlot = a.substr(11);
        _parentChooser.clear();
        return;
    }
    if (a == "swapAB") {
        if (_selType == SelType::Joint && _design.swapJointBodies(_selId)) showToast("Swapped parent and child");
        return;
    }
    BrainConfig& b = _design.brain;
    // Robot-wide (no selection needed).
    if (a=="clockEvolve"){ b.clockEvolve = !b.clockEvolve; return; }
    if (a=="goalCompass"){ b.goalCompass = !b.goalCompass; return; }
    if (a=="energy"){ b.energyEnabled = !b.energyEnabled; return; }

    if (auto* p = _selType==SelType::Part ? _design.findPart(_selId) : nullptr){
        if (a=="shapeCycle") togglePartShape(p->id);
        else if (a=="materialCycle"){
            p->material = cycleEnum(p->material, kPartMaterialCount);
            double density = 0;
            partMaterialValues(p->material, p->friction, p->restitution, density);
        } else if (a=="autoMass"){
            double f, r, density = 1.0;
            if (!partMaterialValues(p->material, f, r, density)) density = 1.0;
            p->mass = std::max(0.05, p->area() * density);
        }
        return;
    }
    if (auto* j = _selType==SelType::Joint ? _design.findJoint(_selId) : nullptr){
        if (a=="jointType"){
            j->type = cycleEnum(j->type, 3);
            if (j->type == DesignJoint::Type::Wheel) {
                // Suspension along world up, B free to spin.
                auto* pa = _design.findPart(j->bodyA);
                j->axisAngle = M_PI / 2 - (pa ? pa->angle : 0.0);
                if (j->control == DesignJoint::Control::Servo) j->control = DesignJoint::Control::Speed;
            } else if (j->type == DesignJoint::Type::Piston) {
                auto* pa = _design.findPart(j->bodyA); auto* pb = _design.findPart(j->bodyB);
                if (pa && pb){ Vec2 d = pb->pos - pa->pos; if (d.length() > 1e-6) j->axisAngle = std::atan2(d.y, d.x) - pa->angle; }
            }
        }
        else if (a=="jointControl"){
            j->control = cycleEnum(j->control, 4);
            // Wheels have no position target; skip Servo.
            if (j->type == DesignJoint::Type::Wheel && j->control == DesignJoint::Control::Servo) j->control = DesignJoint::Control::Spring;
        }
        else if (a=="senseLoad") j->senseLoad = !j->senseLoad;
        return;
    }
    if (auto* t = _selType==SelType::Thruster ? _design.findThruster(_selId) : nullptr){
        if (a=="thrusterMode") t->mode = cycleEnum(t->mode, 2);
        return;
    }
    if (auto* s = _selType==SelType::Sensor ? _design.findSensor(_selId) : nullptr){
        if (a=="senseForce") s->senseForce = !s->senseForce;
        else if (a=="senseSlope") s->senseSlope = !s->senseSlope;
        else if (a=="senseHeight") s->senseHeight = !s->senseHeight;
        else if (a=="senseAccel") s->senseAccel = !s->senseAccel;
        else if (a=="gripCycle") s->grip = cycleEnum(s->grip, 3);
        return;
    }
    if (auto* r = _selType==SelType::RaySensor ? _design.findRaySensor(_selId) : nullptr){
        if (a=="rayHitType") r->senseHitType = !r->senseHitType;
        return;
    }
}

bool Editor::designActionOn(const std::string& a) const {
    if (a.rfind("parentOpen:", 0) == 0) return _parentChooser == a.substr(11);
    if (a.rfind("pickParent:", 0) == 0) return _pickParentSlot == a.substr(11);
    if (a.rfind("parent:", 0) == 0) {
        // Highlight the current part in an open chooser.
        const size_t c = a.find(':', 7);
        if (c == std::string::npos) return false;
        const std::string slot = a.substr(7, c - 7);
        int parent, child;
        selectionParents(parent, child);
        return std::atoi(a.c_str() + c + 1) == (slot == "B" ? child : parent);
    }
    const BrainConfig& b = _design.brain;
    if (a=="clockEvolve") return b.clockEvolve;
    if (a=="goalCompass") return b.goalCompass;
    if (a=="energy") return b.energyEnabled;
    if (auto* j = _selType==SelType::Joint ? _design.findJoint(_selId) : nullptr)
        if (a=="senseLoad") return j->senseLoad;
    if (auto* t = _selType==SelType::Thruster ? _design.findThruster(_selId) : nullptr)
        if (a=="thrusterMode") return t->mode == DesignThruster::Mode::Impulse;
    if (auto* s = _selType==SelType::Sensor ? _design.findSensor(_selId) : nullptr){
        if (a=="senseForce") return s->senseForce;
        if (a=="senseSlope") return s->senseSlope;
        if (a=="senseHeight") return s->senseHeight;
        if (a=="senseAccel") return s->senseAccel;
        if (a=="gripCycle") return s->grip != DesignSensor::Grip::None;
    }
    if (auto* r = _selType==SelType::RaySensor ? _design.findRaySensor(_selId) : nullptr)
        if (a=="rayHitType") return r->senseHitType;
    return false;
}

void Editor::applyEditForBrain(const std::string& f, double d){
    BrainConfig& b = _design.brain;
    if (f=="brainClockCount") b.clockCount = std::clamp((int)std::lround(d), 0, 8);
    else if (f=="brainClockHz") b.clockHz = std::clamp(d, 0.01, 20.0);
    else if (f=="brainMemory") b.memoryCells = std::clamp((int)std::lround(d), 0, 16);
    else if (f=="brainEnergyCap") b.energyCapacity = std::max(1.0, d);
    else if (f=="brainEnergyRegen") b.energyRegen = std::max(0.0, d);
    else if (f=="brainThrustEnergy") b.thrusterEnergy = std::max(0.0, d);
}

void Editor::applyEditForScanner(DesignScanner* s, const std::string& f, double d){
    if (f=="scanOffX") s->localOffset.x = d;
    else if (f=="scanOffY") s->localOffset.y = d;
    else if (f=="scanCount") s->count = std::clamp((int)std::lround(d), 1, 32);
    else if (f=="scanSpacing") s->spacing = std::clamp(d, 0.05, 5.0);
    else if (f=="scanAhead") s->startAhead = std::clamp(d, -5.0, 10.0);
    else if (f=="scanRange") s->range = std::clamp(d, 0.1, 20.0);
}

} // namespace mech
