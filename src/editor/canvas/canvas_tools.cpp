// Canvas tools: the active tool, copy / paste / duplicate of parts, and re-parenting of the
// selected joint or attachment.
#include "editor/canvas/canvas_tools.h"
#include "editor/editor.h"
#include "robot/part_catalog.h"
#include <GLFW/glfw3.h>
#include <cmath>
#include <iostream>

namespace mech {

// Marks a design JSON fragment on the system clipboard as copied parts.
static const char* kClipboardMarker = "\"clipboard\": \"neuralmech-parts\"";

void CanvasTools::selectAll() {
    if (tool != Tool::Select || _ed.isSimRunning() || _ed.terrainEditor().editMode()) return;
    std::vector<int> ids;
    for (auto& p : _design.parts) ids.push_back(p.id);
    _ed.selectPartIds(ids);
}

void CanvasTools::copySelection() {
    if (_ed.terrainEditor().editMode()) return;
    std::vector<int> ids;
    if (_sel.type == SelType::Part)
        ids.push_back(_sel.id);
    else if (_sel.type == SelType::MultiPart)
        ids = _sel.multiIds;
    if (ids.empty()) {
        _ed.showToast("Copy: select one or more parts");
        return;
    }
    RobotDesign frag = _design.copyParts(ids);
    std::string json = frag.toJsonString();
    json.insert(json.find('{') + 1, std::string("\n  ") + kClipboardMarker + ",");
    _clipboard = json;
    _pasteCount = 0;
    glfwSetClipboardString(_renderer.window(), json.c_str());
    _ed.showToast("Copied " + std::to_string(frag.parts.size()) + (frag.parts.size() == 1 ? " part" : " parts"));
}

void CanvasTools::pasteClipboard(bool atCursor) {
    if (_ed.isSimRunning() || _ed.terrainEditor().editMode()) return;
    // Prefer the system clipboard (paste between editor windows) when it holds parts.
    std::string json = _clipboard;
    if (const char* sys = glfwGetClipboardString(_renderer.window()))
        if (std::string(sys).find(kClipboardMarker) != std::string::npos) json = sys;
    if (json.empty()) {
        _ed.showToast("Paste: nothing copied yet");
        return;
    }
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
        cursorInCanvas = mx >= lm.canvasX() && mx < lm.canvasX() + lm.canvasW() && uiY >= lm.canvasY() &&
                         uiY <= lm.canvasY() + lm.canvasH();
    }
    if (cursorInCanvas) {
        // Centre of the copied group's bounds goes to the mouse.
        Vec2 mn, mx;
        frag.bounds(mn, mx);
        offset = _ed.screenToWorldCursor() - (mn + mx) * 0.5;
    } else {
        ++_pasteCount;
        offset = Vec2(0.5, 0.5) * (double)_pasteCount;
    }
    auto ids = _design.pasteFragment(frag, offset);
    _ed.selectPartIds(ids);
    _ed.showToast("Pasted " + std::to_string(ids.size()) + (ids.size() == 1 ? " part" : " parts"));
}

void CanvasTools::duplicateSelection() {
    if (_ed.isSimRunning() || _ed.terrainEditor().editMode()) return;
    std::vector<int> ids;
    if (_sel.type == SelType::Part)
        ids.push_back(_sel.id);
    else if (_sel.type == SelType::MultiPart)
        ids = _sel.multiIds;
    if (ids.empty()) return;
    auto newIds = _design.pasteFragment(_design.copyParts(ids), Vec2(0.5, 0.5));
    _ed.selectPartIds(newIds);
    _ed.showToast("Duplicated " + std::to_string(newIds.size()) + (newIds.size() == 1 ? " part" : " parts"));
}

void CanvasTools::selectionParents(int& parent, int& child) const {
    parent = child = -1;
    switch (_sel.type) {
        case SelType::Joint:
            if (auto* j = _design.findJoint(_sel.id)) {
                parent = j->bodyA;
                child = j->bodyB;
            }
            break;
        case SelType::Thruster:
            if (auto* t = _design.findThruster(_sel.id)) parent = t->body;
            break;
        case SelType::Sensor:
            if (auto* s = _design.findSensor(_sel.id)) parent = s->body;
            break;
        case SelType::RaySensor:
            if (auto* s = _design.findRaySensor(_sel.id)) parent = s->body;
            break;
        case SelType::Scanner:
            if (auto* s = _design.findScanner(_sel.id)) parent = s->body;
            break;
        default: break;
    }
}

void CanvasTools::setParent(const std::string& slot, int partId) {
    if (_ed.isSimRunning() || !_design.findPart(partId)) return;
    using AK = RobotDesign::AttachKind;
    bool ok = false;
    switch (_sel.type) {
        case SelType::Joint:
            if (slot == "A" || slot == "B") ok = _design.setJointBody(_sel.id, slot == "A", partId);
            break;
        case SelType::Thruster: ok = _design.reparentAttachment(AK::Thruster, _sel.id, partId); break;
        case SelType::Sensor: ok = _design.reparentAttachment(AK::Sensor, _sel.id, partId); break;
        case SelType::RaySensor: ok = _design.reparentAttachment(AK::RaySensor, _sel.id, partId); break;
        case SelType::Scanner: ok = _design.reparentAttachment(AK::Scanner, _sel.id, partId); break;
        default: break;
    }
    parentChooser.clear();
    const DesignPart* p = _design.findPart(partId);
    if (ok && p)
        _ed.showToast("Parent: " + (p->name.empty() ? "part " + std::to_string(p->id) : p->name));
    else if (!ok)
        _ed.showToast("A joint can't connect a part to itself");
}

// ---------------------------------------------------------------------------
// Placing items: a canvas click with any tool but Select. A click that misses (an attachment or
// joint needs a part under the mouse) keeps the tool active; a placed item selects itself and
// returns to the Select tool.
// ---------------------------------------------------------------------------

void CanvasTools::applyTool(Vec2 worldPos) {
    switch (tool) {
        case Tool::Select: break;
        case Tool::AddBox:
        case Tool::AddCircle:
        case Tool::AddCapsule:
        case Tool::AddPolygon: addPartAt(worldPos); break;
        case Tool::AddJoint:
        case Tool::AddPiston:
        case Tool::AddWheel: jointToolClick(worldPos); break;
        case Tool::AddThruster:
        case Tool::AddJumpPad:
        case Tool::AddGun: addThrusterAt(worldPos); break;
        case Tool::AddSensor: addSensorAt(worldPos); break;
        case Tool::AddRaySensor: addRaySensorAt(worldPos); break;
        case Tool::AddScanner: addScannerAt(worldPos); break;
        case Tool::PlacePreset: placePresetAt(worldPos); break;
    }
}

void CanvasTools::addPartAt(Vec2 worldPos) {
    int id = -1;
    switch (tool) {
        case Tool::AddBox: id = _design.addBox(worldPos, 0.6, 0.4, 1.0); break;
        case Tool::AddCircle: id = _design.addCircle(worldPos, 0.4, 0.8); break;
        case Tool::AddCapsule: id = _design.addCapsule(worldPos, 0.8, 0.22, 0.8); break;
        default: id = _design.addPolygon(worldPos, 5, 0.6, 1.0); break;
    }
    _ed.select(SelType::Part, id);
    tool = Tool::Select;
}

// Joint tools take two clicks: the first part, then the second (the click point is the anchor).
void CanvasTools::jointToolClick(Vec2 worldPos) {
    int pid = _design.pickPart(worldPos, 0.12);
    if (pid == -1) return;
    if (jointFirstBody == -1) {
        jointFirstBody = pid;
        std::cout << "Joint tool: selected first body " << pid << ", click second body.\n";
    } else {
        int second = pid;
        if (second != jointFirstBody) {
            auto* a = _design.findPart(jointFirstBody);
            auto* b = _design.findPart(second);
            Vec2 anchor = worldPos;
            if (a && b) {
                double d1 = (anchor - a->pos).length();
                double d2 = (anchor - b->pos).length();
                if (d1 > 3 && d2 > 3) anchor = (a->pos + b->pos) * 0.5;
            }
            int jid = _design.addJoint(jointFirstBody, second, anchor);
            if (auto* j = _design.findJoint(jid); j && a && b && tool != Tool::AddJoint) {
                if (tool == Tool::AddPiston) {
                    // Slide along A -> B (in A's frame), +-0.15 m stroke.
                    Vec2 d = b->pos - a->pos;
                    j->type = DesignJoint::Type::Piston;
                    j->axisAngle = (d.length() > 1e-6 ? std::atan2(d.y, d.x) : -M_PI / 2) - a->angle;
                    j->limitEnabled = true;
                    j->lowerTranslation = -0.15;
                    j->upperTranslation = 0.15;
                    j->maxForce = 100.0;
                    j->maxMotorSpeed = 2.0;
                } else {
                    // Suspension travels along world up; B spins freely.
                    j->type = DesignJoint::Type::Wheel;
                    j->axisAngle = M_PI / 2 - a->angle;
                    j->lowerTranslation = -0.1;
                    j->upperTranslation = 0.1;
                    j->springHz = 5.0;
                    j->springDamping = 0.7;
                    j->maxForce = 20.0;
                    j->maxMotorSpeed = 15.0;
                }
            }
            if (jid != -1) {
                std::cout << "Created joint " << jid << " between " << jointFirstBody << " and " << second << "\n";
                _ed.select(SelType::Joint, jid);
            }
        }
        jointFirstBody = -1;
        tool = Tool::Select;
    }
}

void CanvasTools::addThrusterAt(Vec2 worldPos) {
    int pid = _design.pickPart(worldPos, 0.12);
    if (pid == -1) return;
    auto* part = _design.findPart(pid);
    if (!part) return;
    Vec2 local = toLocalSpace(worldPos - part->pos, part->angle);
    Vec2 dir(0, 1);
    int tid = _design.addThruster(pid, local, dir);
    if (tool == Tool::AddJumpPad)
        if (auto* t = _design.findThruster(tid)) {
            // Nozzle points down in world space, so the kick goes up.
            t->localDirection = Vec2(0, -1).rotated(-part->angle);
            t->mode = DesignThruster::Mode::Impulse;
        }
    if (tool == Tool::AddGun)
        if (auto* t = _design.findThruster(tid)) {
            // Barrel points to the right in world space; a little recoil, a shot every 0.4 s.
            t->localDirection = Vec2(1, 0).rotated(-part->angle);
            t->mode = DesignThruster::Mode::Gun;
            t->impulse = 0.3;
            t->cooldown = 0.4;
        }
    if (tid != -1) {
        _ed.select(SelType::Thruster, tid);
        std::cout << "Added thruster " << tid << " to body " << pid << "\n";
    }
    tool = Tool::Select;
}

void CanvasTools::addSensorAt(Vec2 worldPos) {
    int pid = _design.pickPart(worldPos, 0.12);
    if (pid == -1) return;
    auto* part = _design.findPart(pid);
    if (!part) return;
    Vec2 local = toLocalSpace(worldPos - part->pos, part->angle);
    int sid = _design.addSensor(pid, local, 0.25);
    if (sid != -1) {
        _ed.select(SelType::Part, pid);
        std::cout << "Added contact sensor " << sid << " to body " << pid << "\n";
    }
    tool = Tool::Select;
}

void CanvasTools::addRaySensorAt(Vec2 worldPos) {
    int pid = _design.pickPart(worldPos, 0.12);
    if (pid == -1) return;
    auto* part = _design.findPart(pid);
    if (!part) return;
    Vec2 local = toLocalSpace(worldPos - part->pos, part->angle);
    int rid = _design.addRaySensor(pid, local);
    if (rid != -1) {
        _ed.select(SelType::RaySensor, rid);
        std::cout << "Added ray sensor " << rid << " to body " << pid << "\n";
    }
    tool = Tool::Select;
}

void CanvasTools::addScannerAt(Vec2 worldPos) {
    int pid = _design.pickPart(worldPos, 0.12);
    if (pid == -1) return;
    auto* part = _design.findPart(pid);
    if (!part) return;
    int cid = _design.addScanner(pid, toLocalSpace(worldPos - part->pos, part->angle));
    if (cid != -1) _ed.select(SelType::Scanner, cid);
    tool = Tool::Select;
}

// A catalog part needs a part under the click (or a socket near it); a miss keeps the tool active.
void CanvasTools::placePresetAt(Vec2 worldPos) {
    if (placeCatalog(presetId, worldPos)) tool = Tool::Select;
}

bool CanvasTools::placeCatalog(const std::string& id, Vec2 worldPos) {
    const CatalogEntry* e = findCatalogEntry(id);
    if (!e || !e->problem.empty()) {
        _ed.showToast("Catalog part '" + id + "': " + (e ? e->problem : std::string("not found")));
        return false;
    }
    int host = _design.pickPart(worldPos, 0.12);
    if (e->root()) {
        // Onto a part: it becomes this core (joints and attachments stay). Elsewhere: a new, free part.
        if (host != -1 && applyCatalogRoot(_design, *e, host)) {
            _ed.select(SelType::Part, host);
            _ed.showToast(e->label + ": replaced the part under the click");
            return true;
        }
        const std::vector<int> ids = placeCatalogEntry(_design, *e, -1, worldPos);
        if (ids.empty()) return false;
        _ed.select(SelType::Part, ids.front());
        return true;
    }
    Vec2 at = worldPos;
    int socketPart = -1;
    Vec2 socket;
    if (nearestSocket(_design, worldPos, kSocketSnap, socketPart, socket)) {
        host = socketPart;
        at = socket;
    }
    if (host == -1) return false;
    const std::vector<int> ids = placeCatalogEntry(_design, *e, host, at);
    if (ids.empty()) return false;
    _ed.select(SelType::Part, ids.front());
    return true;
}

}  // namespace mech
