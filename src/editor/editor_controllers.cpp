// Controllers in the editor: subsystems (which items each one drives), skill
// libraries with master networks, the train target (the one network a Run
// evolves) and the network file of every controller slot.
#include "editor/editor.h"
#include "editor/ui/ui_text.h"
#include "editor/ui/text_edit.h"
#include "robot/controller_layout.h"
#include "robot/robot_brain.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>

namespace mech {

namespace {

Vec2 attachPos(const DesignPart& part, Vec2 localOffset) {
    return part.pos + localOffset.rotated(part.angle);
}

// Canvas tint per subsystem (index in RobotDesign::subsystemIds()).
void subsystemColor(int index, double& r, double& g, double& b) {
    static const double kCol[][3] = {{0.95, 0.75, 0.30}, {0.45, 0.85, 0.55}, {0.85, 0.50, 0.95},
                                     {0.40, 0.75, 1.00}, {1.00, 0.55, 0.45}, {0.75, 0.90, 0.35}};
    const auto& c = kCol[index % 6];
    r = c[0];
    g = c[1];
    b = c[2];
}

}  // namespace

// Path for a slot that has none yet: next to the design, in "<design>_networks/".
std::string defaultSlotPath(const RobotDesign& d, const std::string& designFile, const TrainTarget& t) {
    namespace fs = std::filesystem;
    const DesignSubsystem* s = d.findSubsystem(t.subsystem);
    std::string leaf = s ? s->name : "sub" + std::to_string(t.subsystem);
    if (t.role == TrainTarget::Role::Master)
        leaf += "_master";
    else if (t.role == TrainTarget::Role::Skill && s && t.skill < (int)s->skills.size())
        leaf += "_" + s->skills[t.skill].name;
    for (char& ch : leaf)
        if (!std::isalnum((unsigned char)ch) && ch != '_' && ch != '-') ch = '_';
    if (designFile.empty()) return "networks/" + leaf + ".json";
    const fs::path p(designFile);
    return (p.parent_path() / (p.stem().string() + "_networks") / (leaf + ".json")).generic_string();
}

// ---------------------------------------------------------------------------
// Train target + per-skill fitness
// ---------------------------------------------------------------------------

const FitnessConfig& Editor::designFitness() const {
    return _skillFitnessActive ? _designFitness : _simParams.fitness;
}

// Writes the fitness being edited back into the target skill (only if it changed,
// so merely selecting a skill does not dirty the design).
void Editor::storeSkillFitness() {
    if (!_skillFitnessActive) return;
    DesignSubsystem* s = _design.findSubsystem(_trainTarget.subsystem);
    if (!s || _trainTarget.role != TrainTarget::Role::Skill || _trainTarget.skill >= (int)s->skills.size()) return;
    const std::string now = _simParams.fitness.toJson();
    if (now != _skillFitnessLoaded) {
        s->skills[_trainTarget.skill].fitnessJson = now;
        _skillFitnessLoaded = now;
    }
}

void Editor::deactivateSkillFitness(bool store) {
    if (!_skillFitnessActive) return;
    if (store) storeSkillFitness();
    _simParams.fitness = _designFitness;
    _skillFitnessActive = false;
}

void Editor::setTrainTarget(const TrainTarget& t) {
    deactivateSkillFitness(true);
    _trainTarget = sanitizeTrainTarget(_design, t);
    if (_trainTarget.role != TrainTarget::Role::Skill) return;
    const DesignSubsystem* s = _design.findSubsystem(_trainTarget.subsystem);
    if (!s || _trainTarget.skill >= (int)s->skills.size()) return;
    _designFitness = _simParams.fitness;
    FitnessConfig f = _designFitness;
    const std::string& fj = s->skills[_trainTarget.skill].fitnessJson;
    if (!fj.empty() && !f.fromJson(fj)) {
        f = _designFitness;
        showToast("Skill fitness has an unknown term type; using the design's");
    }
    _simParams.fitness = f;
    _skillFitnessLoaded = f.toJson();
    _skillFitnessActive = true;
}

void Editor::resetTrainTarget() {
    deactivateSkillFitness(false);
    setTrainTarget(TrainTarget{});
}

// After undo/redo the design may no longer have the skill: re-derive.
void Editor::refreshTrainTarget() {
    deactivateSkillFitness(false);
    setTrainTarget(_trainTarget);
}

std::string Editor::slotFile(const TrainTarget& slot) const {
    const DesignSubsystem* s = _design.findSubsystem(slot.subsystem);
    if (!s) return "";
    switch (slot.role) {
        case TrainTarget::Role::Single: return s->network;
        case TrainTarget::Role::Master: return s->master;
        case TrainTarget::Role::Skill:
            return slot.skill >= 0 && slot.skill < (int)s->skills.size() ? s->skills[slot.skill].network : "";
    }
    return "";
}

void Editor::setSlotFile(const std::string& spec, const std::string& path, bool save) {
    if (testDriveSlotFile(spec, path)) return;  // files picked from the test panel
    TrainTarget slot;
    if (!parseSlotSpec(spec, slot)) return;
    DesignSubsystem* s = _design.findSubsystem(slot.subsystem);
    if (!s) return;
    std::string* dst =
        slot.role == TrainTarget::Role::Single ? &s->network
        : slot.role == TrainTarget::Role::Master
            ? &s->master
            : (slot.skill >= 0 && slot.skill < (int)s->skills.size() ? &s->skills[slot.skill].network : nullptr);
    if (!dst) return;
    const ControllerLayout layout = trainTargetLayout(_design, slot);
    std::string err;
    if (save) {
        // The champion must have been trained for this very slot and layout.
        if (!_simRunner.champion()) {
            showToast("No champion yet: run at least one generation");
            return;
        }
        if (_simRunner.trainTarget() != slot || _simRunner.championInfo().layoutHash != layout.hash()) {
            showToast("The last run trained " + trainTargetLabel(_simRunner.design(), _simRunner.trainTarget()) +
                      ", not this slot (or the design changed since)");
            return;
        }
        if (!_simRunner.saveChampion(path, &err)) {
            showToast("Save failed: " + err);
            return;
        }
    } else if (!loadControllerNetwork(path, layout, &err)) {
        showToast("Not used: " + err);
        std::cerr << "Network not used: " << err << "\n";
        return;
    }
    *dst = path;
    // Saved, or replaced by another file: either way design saves must not write it again.
    if (TrainingSession* f = _sessions.focused()) {
        if (save && f->slotPath() == path) f->markSaved(path, _simRunner.championVersion());
    } else if (save || _simRunner.trainTarget() == slot) {
        _mainSavedVersion = _simRunner.championVersion();
    }
    showToast(std::string(save ? "Saved best to " : "Using ") + std::filesystem::path(path).filename().string() +
              " for " + trainTargetLabel(_design, slot));
}

void Editor::saveChampionToTarget() {
    if (!_simRunner.champion()) {
        showToast("No champion yet: run at least one generation");
        return;
    }
    const TrainTarget t = _simRunner.trainTarget();
    if (!validTrainTarget(_design, t)) {
        showToast("The trained slot no longer exists");
        return;
    }
    std::string path = slotFile(t);
    if (path.empty()) path = defaultSlotPath(_design, getFilename(), t);
    setSlotFile(slotSpec(t), path, true);
}

void Editor::watchTarget() {
    if (!_simRunner.isRunning()) backToDesign();
    const std::string path = slotFile(_trainTarget);
    if (path.empty() || !networkFileExists(path)) {
        showToast("Nothing to watch: the target has no trained network");
        return;
    }
    std::string err;
    auto net = loadControllerNetwork(path, trainTargetLayout(_design, _trainTarget), &err);
    if (!net) {
        showToast(err);
        return;
    }
    _uiManager.applyEditBuffer();
    EvolutionConfig cfg = _simParams.toEvolutionConfig();
    cfg.gravity = Vec2(0, _simParams.gravityY);
    _simRunner.setTerrain(_terrain);
    _simRunner.setTrainTarget(_trainTarget);
    if (!fitMainRunToWorldBudget(cfg)) return;
    _simRunner.startPlayback(_design, cfg, std::move(net));
    if (!_simRunner.isRunning() && !_simRunner.lastError().empty()) showToast(_simRunner.lastError());
}

// ---------------------------------------------------------------------------
// Subsystem membership
// ---------------------------------------------------------------------------

static bool selectionItem(SelType t, DesignItemKind& k) {
    switch (t) {
        case SelType::Part: k = DesignItemKind::Part; return true;
        case SelType::Joint: k = DesignItemKind::Joint; return true;
        case SelType::Thruster: k = DesignItemKind::Thruster; return true;
        case SelType::Sensor: k = DesignItemKind::Sensor; return true;
        case SelType::RaySensor: k = DesignItemKind::RaySensor; return true;
        case SelType::Scanner: k = DesignItemKind::Scanner; return true;
        default: return false;
    }
}

int Editor::selectionSubsystem() const {
    DesignItemKind k;
    if (_selType == SelType::MultiPart)
        return _multiSelectedIds.empty() ? -1 : _design.subsystemOf(DesignItemKind::Part, _multiSelectedIds.front());
    if (!selectionItem(_selType, k)) return -1;
    return _design.subsystemOf(k, _selId);
}

// A part brings along what hangs on it: its attachments and the joint(s)
// that attach it to its parent (it is body B).
void Editor::assignSelectionToSubsystem(int subId) {
    auto assignPart = [&](int pid) {
        _design.assignToSubsystem(DesignItemKind::Part, pid, subId);
        for (auto& t : _design.thrusters)
            if (t.body == pid) _design.assignToSubsystem(DesignItemKind::Thruster, t.id, subId);
        for (auto& s : _design.sensors)
            if (s.body == pid) _design.assignToSubsystem(DesignItemKind::Sensor, s.id, subId);
        for (auto& s : _design.raySensors)
            if (s.body == pid) _design.assignToSubsystem(DesignItemKind::RaySensor, s.id, subId);
        for (auto& s : _design.scanners)
            if (s.body == pid) _design.assignToSubsystem(DesignItemKind::Scanner, s.id, subId);
        for (auto& j : _design.joints)
            if (j.bodyB == pid) _design.assignToSubsystem(DesignItemKind::Joint, j.id, subId);
    };
    DesignItemKind k;
    if (_selType == SelType::MultiPart)
        for (int pid : _multiSelectedIds) assignPart(pid);
    else if (_selType == SelType::Part)
        assignPart(_selId);
    else if (selectionItem(_selType, k))
        _design.assignToSubsystem(k, _selId, subId);
    else
        return;
    const DesignSubsystem* s = _design.findSubsystem(subId);
    showToast("Driven by " + (s ? s->name : std::string("main")));
    refreshTrainTarget();
}

// ---------------------------------------------------------------------------
// "act:" buttons
// ---------------------------------------------------------------------------

bool Editor::controllerAction(const std::string& a) {
    auto starts = [&](const char* p) { return a.rfind(p, 0) == 0; };
    DesignSubsystem* sel = _selType == SelType::Subsystem ? _design.findSubsystem(_selId) : nullptr;

    if (a == "subAdd") {
        const int id = _design.addSubsystem();
        select(SelType::Subsystem, id);
        showToast("Added controller; assign items from their properties");
        return true;
    }
    if (a == "subsystemCycle") {
        const int cur = selectionSubsystem();
        if (cur < 0) return true;
        auto ids = _design.subsystemIds();
        auto it = std::find(ids.begin(), ids.end(), cur);
        const int next = (it == ids.end() || it + 1 == ids.end()) ? ids.front() : *(it + 1);
        assignSelectionToSubsystem(next);
        return true;
    }
    if (a == "trainTargetCycle") {
        auto all = allTrainTargets(_design);
        if (all.empty()) {
            showToast("Nothing to train: give the switched controller a skill");
            return true;
        }
        auto it = std::find(all.begin(), all.end(), _trainTarget);
        setTrainTarget(it == all.end() || it + 1 == all.end() ? all.front() : *(it + 1));
        return true;
    }
    if (starts("train:")) {
        TrainTarget t;
        if (parseSlotSpec(a.substr(6), t)) {
            setTrainTarget(t);
            if (_trainTarget == t) {
                _uiManager.showTab(RightTab::Train);
                showToast("Train target: " + trainTargetLabel(_design, _trainTarget));
            }
        }
        return true;
    }
    if (a == "saveToTarget") {
        saveChampionToTarget();
        return true;
    }
    if (a == "watchTarget") {
        watchTarget();
        return true;
    }
    if (starts("slotLoad:")) {
        _uiManager.showNetworkSlotDialog(a.substr(9), false);
        return true;
    }
    if (starts("slotClear:")) {
        TrainTarget t;
        if (!parseSlotSpec(a.substr(10), t)) return true;
        if (DesignSubsystem* s = _design.findSubsystem(t.subsystem)) {
            if (t.role == TrainTarget::Role::Single)
                s->network.clear();
            else if (t.role == TrainTarget::Role::Master)
                s->master.clear();
            else if (t.skill >= 0 && t.skill < (int)s->skills.size())
                s->skills[t.skill].network.clear();
        }
        return true;
    }

    if (!sel) return false;
    if (a == "subDelete") {
        if (sel->id == 0) return true;
        deactivateSkillFitness(true);
        _design.removeSubsystem(sel->id);
        select(SelType::None, -1);
        setTrainTarget(_trainTarget);
        return true;
    }
    if (a == "subMode") {
        deactivateSkillFitness(true);
        sel->mode = sel->mode == DesignSubsystem::Mode::Single ? DesignSubsystem::Mode::Switched
                                                               : DesignSubsystem::Mode::Single;
        if (sel->mode == DesignSubsystem::Mode::Switched && sel->skills.empty()) {
            // A switched controller starts with its single network as the first skill.
            sel->skills.push_back(DesignSkill{"skill1", sel->network, "", sel->ctrlSetup});
            sel->ctrlSetup = SlotSetup{};
        }
        setTrainTarget(_trainTarget);
        return true;
    }
    if (a == "subScope") {
        sel->scope =
            sel->scope == DesignSubsystem::Scope::All ? DesignSubsystem::Scope::Own : DesignSubsystem::Scope::All;
        return true;
    }
    if (starts("subPeer:")) {
        const int pid = std::atoi(a.c_str() + 8);
        auto& p = sel->readPeers;
        auto it = std::find(p.begin(), p.end(), pid);
        if (it != p.end())
            p.erase(it);
        else if (pid != sel->id && _design.findSubsystem(pid))
            p.push_back(pid);
        return true;
    }
    if (a == "skillAdd") {
        deactivateSkillFitness(true);
        sel->skills.push_back(DesignSkill{"skill" + std::to_string(sel->skills.size() + 1), "", "", SlotSetup{}});
        setTrainTarget(_trainTarget);
        return true;
    }
    if (starts("skillRemove:")) {
        const int k = std::atoi(a.c_str() + 12);
        if (k < 0 || k >= (int)sel->skills.size()) return true;
        deactivateSkillFitness(true);
        const std::string name = sel->skills[k].name;
        sel->skills.erase(sel->skills.begin() + k);
        _design.testSkillRemoved(sel->id, name);
        // Keep the target on the same skill if it moved down.
        if (_trainTarget.subsystem == sel->id && _trainTarget.role == TrainTarget::Role::Skill &&
            _trainTarget.skill > k)
            --_trainTarget.skill;
        setTrainTarget(_trainTarget);
        return true;
    }
    return false;
}

bool Editor::controllerActionOn(const std::string& a, bool& on) const {
    const DesignSubsystem* sel = _selType == SelType::Subsystem ? _design.findSubsystem(_selId) : nullptr;
    if (a.rfind("train:", 0) == 0) {
        TrainTarget t;
        on = parseSlotSpec(a.substr(6), t) && t == _trainTarget;
        return true;
    }
    if (!sel) return false;
    if (a == "subMode") {
        on = sel->mode == DesignSubsystem::Mode::Switched;
        return true;
    }
    if (a == "subScope") {
        on = sel->scope == DesignSubsystem::Scope::Own;
        return true;
    }
    if (a.rfind("subPeer:", 0) == 0) {
        const int pid = std::atoi(a.c_str() + 8);
        on = std::find(sel->readPeers.begin(), sel->readPeers.end(), pid) != sel->readPeers.end();
        return true;
    }
    return false;
}

void Editor::applyEditForSubsystem(const std::string& f, const std::string& value) {
    DesignSubsystem* s = _selType == SelType::Subsystem ? _design.findSubsystem(_selId) : nullptr;
    if (!s) return;
    if (f == "subName") {
        const std::string n = trimmed(value);
        if (n.empty() || s->id == 0) return;  // main keeps its name
        for (int id : _design.subsystemIds())
            if (id != s->id && _design.findSubsystem(id)->name == n) {
                showToast("Name already used");
                return;
            }
        s->name = n;
        return;
    }
    if (f.rfind("skillName:", 0) == 0) {
        const int k = std::atoi(f.c_str() + 10);
        const std::string n = trimmed(value);
        if (k >= 0 && k < (int)s->skills.size()) renameSkill(TrainTarget{s->id, TrainTarget::Role::Skill, k}, n);
        return;
    }
    double d = 0;
    if (!evalNumber(value, d)) return;
    if (f == "subHold")
        s->holdTime = std::clamp(d, 0.0, 60.0);
    else if (f == "subSignals")
        s->signalCount = std::clamp((int)std::lround(d), 0, 16);
}

// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------

void Editor::drawSubsystemItems(int subId, double alpha) {
    const auto ids = _design.subsystemIds();
    const int index = (int)(std::find(ids.begin(), ids.end(), subId) - ids.begin());
    double r, g, b;
    subsystemColor(index, r, g, b);
    const double ring = 7.0 * worldPerPixel();
    auto owns = [&](DesignItemKind k, int id) { return _design.subsystemOf(k, id) == subId; };
    for (auto& p : _design.parts) {
        if (!owns(DesignItemKind::Part, p.id)) continue;
        drawDesignPart(p, r, g, b, 0.22 * alpha);
        drawDesignPartOutline(p, r, g, b, alpha, 2.5);
    }
    for (auto& j : _design.joints)
        if (owns(DesignItemKind::Joint, j.id)) _renderer.drawCircleOutline(j.anchor, 0.14 + ring, r, g, b, alpha, 2.5);
    auto ringAt = [&](int host, Vec2 off, double rad) {
        if (auto* part = _design.findPart(host))
            _renderer.drawCircleOutline(attachPos(*part, off), rad + ring, r, g, b, alpha, 2.0);
    };
    for (auto& t : _design.thrusters)
        if (owns(DesignItemKind::Thruster, t.id)) ringAt(t.body, t.localOffset, 0.12);
    for (auto& s : _design.sensors)
        if (owns(DesignItemKind::Sensor, s.id)) ringAt(s.body, s.localOffset, s.radius);
    for (auto& s : _design.raySensors)
        if (owns(DesignItemKind::RaySensor, s.id)) ringAt(s.body, s.localOffset, 0.1);
    for (auto& s : _design.scanners)
        if (owns(DesignItemKind::Scanner, s.id)) ringAt(s.body, s.localOffset, 0.1);
}

void Editor::drawSkillLabels() {
    if (!_render.skillLabels || !_simRunner.isRunning()) return;
    const Robot* leader = liveLeader();
    if (!leader || !leader->controller().active()) return;
    const BrainTemplate* tpl = leader->controller().tpl();
    std::vector<std::string> lines;
    for (const auto& c : tpl->ctrls) {
        if (!c.switched) continue;
        const int k = leader->controller().activeSkill(c.subsystem);
        std::string name = k >= 0 && k < (int)c.skillNames.size() ? c.skillNames[k] : "-";
        if (c.traineeSkill >= 0) name += " (training)";
        lines.push_back(c.name + ": " + name);
    }
    const Body* chest = leader->bodyById(leader->chestId());
    if (lines.empty() || !chest) return;
    auto lm = _uiManager.layout();
    const double cw = lm.canvasW(), ch = lm.canvasH();
    if (cw <= 0 || ch <= 0) return;
    const double halfW = _camHalfH * cw / ch;
    const Vec2 p = _mainActorXf.apply(chest->position) + Vec2(0, 0.7);  // robots may be drawn mid-walkway
    double x = lm.canvasX() + (p.x - (_camX - halfW)) / (2 * halfW) * cw;
    double y = lm.canvasY() + (p.y - (_camY - _camHalfH)) / (2 * _camHalfH) * ch;
    if (x < lm.canvasX() || x > lm.canvasX() + cw || y < lm.canvasY() || y > lm.canvasY() + ch) return;
    const double fs = lm.fontSmall(), lh = 7.0 * fs + 4.0, pad = 4.0;
    double w = 0;
    for (auto& l : lines) w = std::max(w, measureText(l, fs));
    x -= w * 0.5;
    const double h = lh * lines.size();
    drawUIRect(_renderer, x - pad, y - pad, w + 2 * pad, h + 2 * pad, Color{0.08, 0.09, 0.11, 0.8});
    for (size_t i = 0; i < lines.size(); ++i)
        drawText(_renderer, x, y + h - lh * (i + 1) + 2.0, fs, lines[i], Theme::SelectionTitle);
}

}  // namespace mech
