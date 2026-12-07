#include "editor/editor.h"
#include "editor/ui_text.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/properties_layout.h"
#include "physics.h"
#include <GLFW/glfw3.h>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <algorithm>

namespace mech {

namespace {
inline void refreshJointLocals(DesignJoint& j, const DesignPart* a, const DesignPart* b) {
    if (!a || !b) return;
    j.localAnchorA = toLocalSpace(j.anchor - a->pos, a->angle);
    j.localAnchorB = toLocalSpace(j.anchor - b->pos, b->angle);
    j.hasLocalAnchors = true;
}
}

Editor::Editor() = default;
Editor::~Editor() { shutdown(); }

void Editor::glfwMouseButtonCb(GLFWwindow* w, int button, int action, int mods){
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (!self) return;
    self->onMouseButton(button, action, mods);
    self->checkpoint();
}
void Editor::glfwCursorPosCb(GLFWwindow* w, double x, double y){
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (self) self->onCursorPos(x,y);
}
void Editor::glfwScrollCb(GLFWwindow* w, double xoff, double yoff){
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (self) self->onScroll(xoff,yoff);
}
void Editor::glfwKeyCb(GLFWwindow* w, int key, int scancode, int action, int mods){
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (!self) return;
    self->onKey(key,scancode,action,mods);
    self->checkpoint();
}
void Editor::glfwCharCb(GLFWwindow* w, unsigned int cp){
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (self) self->onChar(cp);
}
void Editor::glfwWindowCloseCb(GLFWwindow* w){
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (!self) return;
    self->refreshDirty();
    if (self->_dirty){
        glfwSetWindowShouldClose(w, GLFW_FALSE);
        self->requestQuit();
    }
}

bool Editor::init(int width, int height, const char* title){
    _winW = width; _winH = height;
    if (!_renderer.init(width,height,title)){
        std::cerr<<"Editor: renderer init failed\n";
        return false;
    }
    glfwSetWindowUserPointer(_renderer.window(), this);
    glfwSetMouseButtonCallback(_renderer.window(), glfwMouseButtonCb);
    glfwSetCursorPosCallback(_renderer.window(), glfwCursorPosCb);
    glfwSetScrollCallback(_renderer.window(), glfwScrollCb);
    glfwSetKeyCallback(_renderer.window(), glfwKeyCb);
    glfwSetCharCallback(_renderer.window(), glfwCharCb);
    glfwSetWindowCloseCallback(_renderer.window(), glfwWindowCloseCb);

    _design.buildDefault();
    resetHistory();

    _camX = 0; _camY = 1.2; _camHalfH = 7.0;
    updateProjection();

    _simParams.gravityY = _design.gravity.y;
    _simParams.timeStep = 1.0/60.0;

    _uiManager.setRenderer(&_renderer);
    _uiManager.setEditor(this);
    _uiManager.setWindowSize(_winW,_winH);
    _uiManager.updateUIScale();

    std::cout<<"Robot Editor initialized. Controls:\n";
    std::cout<<"  Left click: select / place part\n";
    std::cout<<"  Drag: move part or joint anchor\n";
    std::cout<<"  Right drag: pan camera, Scroll: zoom\n";
    std::cout<<"  Delete: remove selected\n";
    std::cout<<"  SPACE: start/stop simulation, R: reset\n";
    std::cout<<"  Ctrl+S / Ctrl+O: save/load dialog\n";
    std::cout<<"  Ctrl+Z / Ctrl+Y (or Ctrl+Shift+Z): undo / redo\n";
    return true;
}

void Editor::shutdown(){
    if (_renderer.window()){
        glfwSetWindowUserPointer(_renderer.window(), nullptr);
        _renderer.shutdown();
    }
}

void Editor::updateProjection(){
    double aspect = (_winH>0) ? (double)_winW/(double)_winH : 1.0;
    double halfW = _camHalfH * aspect;
    _projLeft = _camX - halfW;
    _projRight = _camX + halfW;
    _projBottom = _camY - _camHalfH;
    _projTop = _camY + _camHalfH;
}

Vec2 Editor::screenToWorld(double sx,double sy) const {
    auto lm = _uiManager.layout();
    double canvasX = lm.canvasX();
    double canvasY = lm.canvasY();
    double canvasW = lm.canvasW();
    double canvasH = lm.canvasH();
    if (canvasW<1) canvasW=1;
    if (canvasH<1) canvasH=1;
    double canvasAspect = canvasW / canvasH;
    double halfW = _camHalfH * canvasAspect;
    double left = _camX - halfW;
    double right = _camX + halfW;
    double bottom = _camY - _camHalfH;
    double top = _camY + _camHalfH;
    double px = sx - canvasX;
    double py = (_winH - sy) - canvasY;
    double nx = px / canvasW;
    double ny = py / canvasH;
    double wx = left + nx * (right-left);
    double wy = bottom + ny * (top-bottom);
    return Vec2(wx,wy);
}

void Editor::select(SelType t, int id){
    // Commit a pending property edit while it still targets the old selection.
    _uiManager.applyEditBuffer();
    _selType = t; _selId = id;
    if (t != SelType::MultiPart) {
        _multiSelectedIds.clear();
        _dragStartMultiPos.clear();
        _dragStartJointAnchors.clear();
        _pendingMultiClickId = -1;
        _pendingCtrl = false;
        _hasDraggedMulti = false;
    }
    if (_uiManager.isEditingField()) _uiManager.cancelEdit();
}
void Editor::deleteSelected(){
    if (_simRunner.isRunning()) return;
    if (_selType==SelType::Part){
        _design.removePart(_selId);
        select(SelType::None,-1);
    } else if (_selType==SelType::Joint){
        _design.removeJoint(_selId);
        select(SelType::None,-1);
    } else if (_selType==SelType::Thruster){
        _design.removeThruster(_selId);
        select(SelType::None,-1);
    } else if (_selType==SelType::Sensor){
        _design.removeSensor(_selId);
        select(SelType::None,-1);
    } else if (_selType==SelType::MultiPart){
        deleteSelectedMulti();
    }
}
void Editor::deleteSelectedMulti(){
    if (_simRunner.isRunning() || _multiSelectedIds.empty()) return;
    for (int id : _multiSelectedIds) _design.removePart(id);
    clearMultiSelection();
    select(SelType::None,-1);
}
bool Editor::isPartMultiSelected(int id) const {
    return std::find(_multiSelectedIds.begin(), _multiSelectedIds.end(), id) != _multiSelectedIds.end();
}
void Editor::clearMultiSelection(){
    _multiSelectedIds.clear();
    _dragStartMultiPos.clear();
    _dragStartJointAnchors.clear();
    _pendingMultiClickId = -1;
    _pendingCtrl = false;
    _hasDraggedMulti = false;
}
void Editor::setSelectionFromMarquee(Vec2 startScreen, Vec2 endScreen){
    double x1 = std::min(startScreen.x, endScreen.x);
    double x2 = std::max(startScreen.x, endScreen.x);
    double y1 = std::min(startScreen.y, endScreen.y);
    double y2 = std::max(startScreen.y, endScreen.y);
    if (std::abs(x2-x1) < 6 && std::abs(y2-y1) < 6) return;
    Vec2 w1 = screenToWorld(x1, y1);
    Vec2 w2 = screenToWorld(x2, y2);
    double minX = std::min(w1.x, w2.x), maxX = std::max(w1.x, w2.x);
    double minY = std::min(w1.y, w2.y), maxY = std::max(w1.y, w2.y);
    _multiSelectedIds.clear();
    for (auto& p : _design.parts){
        bool inside = false;
        if (p.shape == DesignPart::Box){
            double hw = p.width*0.5, hh = p.height*0.5;
            double c = std::cos(p.angle), s = std::sin(p.angle);
            Vec2 corners[4] = { Vec2(-hw,-hh), Vec2(hw,-hh), Vec2(hw,hh), Vec2(-hw,hh) };
            for (auto& co : corners){
                Vec2 wc(p.pos.x + co.x*c - co.y*s, p.pos.y + co.x*s + co.y*c);
                if (wc.x >= minX && wc.x <= maxX && wc.y >= minY && wc.y <= maxY) { inside = true; break; }
            }
            if (!inside && p.pos.x >= minX && p.pos.x <= maxX && p.pos.y >= minY && p.pos.y <= maxY) inside = true;
        } else {
            if (p.pos.x + p.radius >= minX && p.pos.x - p.radius <= maxX && p.pos.y + p.radius >= minY && p.pos.y - p.radius <= maxY) {
                if (p.pos.x >= minX && p.pos.x <= maxX && p.pos.y >= minY && p.pos.y <= maxY) inside = true;
                else {
                    double cx = std::clamp(p.pos.x, minX, maxX);
                    double cy = std::clamp(p.pos.y, minY, maxY);
                    double dx = p.pos.x - cx, dy = p.pos.y - cy;
                    if (std::sqrt(dx*dx+dy*dy) <= p.radius) inside = true;
                }
            }
        }
        if (inside) _multiSelectedIds.push_back(p.id);
    }
    if (!_multiSelectedIds.empty()){
        _selType = SelType::MultiPart;
        _selId = -1;
    } else {
        select(SelType::None,-1);
    }
}
void Editor::handleMarqueeEnd(){ setSelectionFromMarquee(_selectStartScreen, _selectEndScreen); }

void Editor::newDesign(){
    _design.buildDefault(); select(SelType::None,-1);
    _simParams.gravityY = _design.gravity.y;
    resetHistory();
}
void Editor::saveDesign(const std::string& filename){
    if (_design.saveToFile(filename)){
        std::cout<<"Saved design to "<<filename<<"\n";
        _savedJson = _design.toJsonString();
        _history.checkpoint(_savedJson);
        _dirty = false;
        runPending(); // e.g. "Save" chosen in the unsaved-changes prompt before Quit
    } else {
        std::cerr<<"Failed to save "<<filename<<"\n";
    }
}
void Editor::loadDesign(const std::string& filename){
    if (_design.loadFromFile(filename)){
        std::cout<<"Loaded design from "<<filename<<"\n";
        select(SelType::None,-1);
        _simParams.gravityY = _design.gravity.y;
        resetHistory();
    } else {
        std::cerr<<"Failed to load "<<filename<<"\n";
    }
}
void Editor::saveDesignToCurrentFile(){ saveDesign(getFilename()); }
void Editor::quit(){ glfwSetWindowShouldClose(_renderer.window(), GLFW_TRUE); }

// ---------------------------------------------------------------------------
// Unsaved changes + undo/redo
// ---------------------------------------------------------------------------

// Called after every mouse-button / key event. Skipped mid-gesture so a whole
// drag or a whole field edit becomes one undo step.
void Editor::checkpoint(){
    if (_simRunner.isRunning() || _uiManager.isEditingField()) return;
    if (glfwGetMouseButton(_renderer.window(), GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) return;
    std::string json = _design.toJsonString();
    _history.checkpoint(json);
    _dirty = (json != _savedJson);
}
void Editor::refreshDirty(){ _dirty = (_design.toJsonString() != _savedJson); }
void Editor::resetHistory(){
    _savedJson = _design.toJsonString();
    _history.reset(_savedJson);
    _dirty = false;
}

void Editor::requestNew(){
    refreshDirty();
    if (!_dirty) { newDesign(); return; }
    _pending = PendingAction::New;
    _uiManager.showUnsavedPrompt("Save changes to " + getFilename() + " before starting a new design?");
}
void Editor::requestLoad(){
    refreshDirty();
    if (!_dirty) { showLoadDialog(); return; }
    _pending = PendingAction::Load;
    _uiManager.showUnsavedPrompt("Save changes to " + getFilename() + " before loading another design?");
}
void Editor::requestQuit(){
    refreshDirty();
    if (!_dirty) { quit(); return; }
    _pending = PendingAction::Quit;
    _uiManager.showUnsavedPrompt("Save changes to " + getFilename() + " before quitting?");
}
void Editor::resolveUnsavedPrompt(ConfirmDialog::Choice choice){
    switch (choice){
        case ConfirmDialog::Choice::Save:    showSaveDialog(); break; // pending runs after a successful save
        case ConfirmDialog::Choice::Discard: runPending(); break;
        default:                             _pending = PendingAction::None; break;
    }
}
void Editor::runPending(){
    PendingAction a = _pending;
    _pending = PendingAction::None;
    switch (a){
        case PendingAction::Quit: quit(); break;
        case PendingAction::New:  newDesign(); break;
        case PendingAction::Load: showLoadDialog(); break;
        default: break;
    }
}

void Editor::restoreSnapshot(const std::string& json){
    _design.fromJsonString(json);
    _history.replaceCurrent(_design.toJsonString());
    _simParams.gravityY = _design.gravity.y;
    _dirty = (_history.current() != _savedJson);
    _jointFirstBody = -1;
    // Drop selections that no longer exist.
    if (_selType == SelType::MultiPart){
        _multiSelectedIds.erase(std::remove_if(_multiSelectedIds.begin(), _multiSelectedIds.end(),
            [&](int id){ return !_design.findPart(id); }), _multiSelectedIds.end());
        if (_multiSelectedIds.empty()) select(SelType::None,-1);
        else if (_multiSelectedIds.size()==1) select(SelType::Part, _multiSelectedIds[0]);
        return;
    }
    bool exists = true;
    switch (_selType){
        case SelType::Part:     exists = _design.findPart(_selId) != nullptr; break;
        case SelType::Joint:    exists = _design.findJoint(_selId) != nullptr; break;
        case SelType::Thruster: exists = _design.findThruster(_selId) != nullptr; break;
        case SelType::Sensor:   exists = _design.findSensor(_selId) != nullptr; break;
        default: break;
    }
    if (!exists) select(SelType::None,-1);
}
void Editor::undo(){
    if (_simRunner.isRunning()) return;
    _uiManager.applyEditBuffer();
    checkpoint();
    std::string json;
    if (_history.undo(json)) restoreSnapshot(json);
}
void Editor::redo(){
    if (_simRunner.isRunning()) return;
    _uiManager.applyEditBuffer();
    checkpoint();
    std::string json;
    if (_history.redo(json)) restoreSnapshot(json);
}
void Editor::showSaveDialog(){ _uiManager.showSaveDialog(); }
void Editor::showLoadDialog(){ _uiManager.showLoadDialog(); }
std::string Editor::getFilename() const { return _uiManager.getFilename(); }

void Editor::showFitnessEditor(){ _uiManager.showFitnessEditor(); }
void Editor::showFitnessSaveDialog(){ _uiManager.showFitnessSaveDialog(); }
void Editor::showFitnessLoadDialog(){ _uiManager.showFitnessLoadDialog(); }
void Editor::saveFitness(const std::string& filename){
    if (_simParams.fitness.saveToFile(filename)) std::cout<<"Saved fitness function to "<<filename<<"\n";
    else std::cerr<<"Failed to save fitness function "<<filename<<"\n";
}
void Editor::loadFitness(const std::string& filename){
    if (_simParams.fitness.loadFromFile(filename)) std::cout<<"Loaded fitness function from "<<filename<<"\n";
    else std::cerr<<"Failed to load fitness function "<<filename<<" (missing file, or unknown term type)\n";
}

void Editor::setTool(Tool t){
    _tool = t;
    if (t != Tool::AddJoint) _jointFirstBody = -1;
    if (t == Tool::AddJoint) _jointFirstBody = -1;
}
void Editor::setGravity(Vec2 g){
    _design.gravity = g;
    _simParams.gravityY = g.y;
    if (_simRunner.isRunning()) _simRunner.setGravity(g);
}
void Editor::resetCamera(){ _camX=0; _camY=1.2; _camHalfH=7; updateProjection(); }
void Editor::zoomIn(){ _camHalfH*=0.85; if (_camHalfH<1) _camHalfH=1; updateProjection(); }
void Editor::zoomOut(){ _camHalfH*=1.18; if (_camHalfH>25) _camHalfH=25; updateProjection(); }

void Editor::startSimulation(){
    if (_simRunner.isRunning()) return;
    EvolutionConfig cfg = _simParams.toEvolutionConfig();
    cfg.gravity = Vec2(0, _simParams.gravityY);
    _simRunner.startPopulation(_design, cfg);
}
void Editor::stopSimulation(){ _simRunner.stop(); }
void Editor::resetSimulation(){ _simRunner.reset(); }
void Editor::toggleSimulation(){
    if (_simRunner.isRunning()) stopSimulation();
    else startSimulation();
}

void Editor::beginEditField(const std::string& fieldName, const std::string& currentValue, int partId, bool selectAll){
    _uiManager.applyEditBuffer();
    _uiManager.beginEditField(fieldName, currentValue, partId, selectAll);
}
bool Editor::isEditingField() const { return _uiManager.isEditingField(); }
std::string Editor::getEditFieldName() const { return _uiManager.getEditFieldName(); }
TextEdit* Editor::fieldEdit() { return &_uiManager.fieldEdit(); }
int Editor::getEditPartId() const { return _uiManager.getEditPartId(); }

void Editor::togglePartShape(int partId){
    auto* p = _design.findPart(partId);
    if (!p) return;
    if (p->shape==DesignPart::Box){
        double r = std::max(p->width, p->height)*0.5;
        p->shape = DesignPart::Circle;
        p->radius = r;
    } else {
        p->shape = DesignPart::Box;
        p->width = p->radius*2;
        p->height = p->radius*2;
    }
}

void Editor::applyEditForPart(DesignPart* p, const std::string& f, double d){
    if (f=="partPosX") p->pos.x=d;
    else if (f=="partPosY") p->pos.y=d;
    else if (f=="partAngle") p->angle=d;
    else if (f=="partMass") { if (d<0.05) d=0.05; p->mass=d; }
    else if (f=="partFriction") p->friction=std::clamp(d,0.0,1.5);
    else if (f=="partRestitution") p->restitution=std::clamp(d,0.0,1.0);
    else if (f=="partWidth") { if (d<0.05) d=0.05; p->width=d; }
    else if (f=="partHeight") { if (d<0.05) d=0.05; p->height=d; }
    else if (f=="partRadius") { if (d<0.05) d=0.05; p->radius=d; }
    if (f=="partPosX"||f=="partPosY"||f=="partAngle"){
        for (auto& j: _design.joints){
            if (j.bodyA==p->id || j.bodyB==p->id) refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
        }
    }
}
void Editor::applyEditForJoint(DesignJoint* j, const std::string& f, double d){
    if (f=="jointAx") j->anchor.x=d;
    else if (f=="jointAy") j->anchor.y=d;
    else if (f=="jointMaxForce") j->maxForce=std::max(0.0,d);
    else if (f=="jointMaxSpeed") j->maxMotorSpeed=std::max(0.0,d);
    if (f=="jointAx"||f=="jointAy") refreshJointLocals(*j, _design.findPart(j->bodyA), _design.findPart(j->bodyB));
}
void Editor::applyEditForThruster(DesignThruster* t, const std::string& f, double d){
    if (f=="thrusterOffX") t->localOffset.x=d;
    else if (f=="thrusterOffY") t->localOffset.y=d;
    else if (f=="thrusterDirX") t->localDirection.x=d;
    else if (f=="thrusterDirY") t->localDirection.y=d;
    else if (f=="thrusterMaxForce") t->maxForce=std::max(0.0,d);
    if (f=="thrusterDirX"||f=="thrusterDirY"){
        double len = std::sqrt(t->localDirection.x*t->localDirection.x + t->localDirection.y*t->localDirection.y);
        if (len>1e-6){ t->localDirection.x/=len; t->localDirection.y/=len; }
    }
    syncLiveThruster(t->id);
}
void Editor::applyEditForSensor(DesignSensor* s, const std::string& f, double d){
    if (f=="sensorOffX") s->localOffset.x=d;
    else if (f=="sensorOffY") s->localOffset.y=d;
    else if (f=="sensorRadius") { if (d<0.05) d=0.05; s->radius=d; }
}

void Editor::syncLiveThruster(int designThrusterId){
    if (!_simRunner.isRunning()) return;
    // Find design thruster index
    int designIdx = -1;
    for (size_t i=0;i<_design.thrusters.size();++i) if (_design.thrusters[i].id==designThrusterId) { designIdx=(int)i; break; }
    if (designIdx<0) return;
    auto* dt = _design.findThruster(designThrusterId);
    if (!dt) return;
    auto syncOneRobot = [&](Robot& robot){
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

void Editor::applyEditForGlobal(const std::string& f, double d){
    if (f=="gravityY"){
        _design.gravity.y=d; _simParams.gravityY=d;
        if (_simRunner.isRunning()) _simRunner.setGravity(Vec2(_simRunner.config().gravity.x, d));
    }
    else if (f=="simPop") _simParams.population = std::clamp((int)d, 2, 1000);
    else if (f=="simDuration") _simParams.duration = std::clamp(d, 0.5, 30.0);
    else if (f=="simTimeStep"){
        _simParams.timeStep = std::clamp(d, 0.005, 0.1);
        if (_simRunner.isRunning()) _simRunner.setTimeStep(_simParams.timeStep);
    }
    else if (f=="simMutation") _simParams.mutationChance = std::clamp(d, 0.0, 1.0);
    else if (f=="simBreedPct") _simParams.percentBreeding = std::clamp(d, 0.0, 1.0);
    else if (f=="simBreedPool") _simParams.breedingPoolPct = std::clamp(d, 0.0, 1.0);
    else if (f=="simGenerations") _simParams.generations = std::clamp((int)d, 0, 1000);
    else if (f=="simMaxSpeed") _simParams.maxMotorSpeed = std::clamp(d, 0.0, 20.0);
    else if (f=="simMaxForce") _simParams.maxForce = std::clamp(d, 0.0, 200.0);
    // ES specific
    else if (f=="esLearningRate") _simParams.esLearningRate = std::clamp(d, 0.0001, 0.5);
    else if (f=="esSigma") _simParams.esSigma = std::clamp(d, 0.001, 0.5);
    else if (f=="esWeightDecay") _simParams.esWeightDecay = std::clamp(d, 0.0, 0.1);
    else if (f=="esHiddenSize") _simParams.esHiddenSize = std::clamp((int)d, 4, 256);
}

void Editor::commitPropertyEdit(const std::string& fieldName, const std::string& value, int partId){
    if (fieldName=="partName"){
        std::string name = trimmed(value);
        if (auto* p=_design.findPart(partId); p && !name.empty()) p->name = name;
        return;
    }
    double d=0;
    if (!evalNumber(value, d)) return;
    if (_selType==SelType::Part){
        auto* p=_design.findPart(partId);
        if (!p) return;
        applyEditForPart(p, fieldName, d);
    } else if (_selType==SelType::Joint){
        auto* j=_design.findJoint(partId);
        if (!j) return;
        applyEditForJoint(j, fieldName, d);
    } else if (_selType==SelType::Thruster){
        auto* t=_design.findThruster(partId);
        if (!t) return;
        applyEditForThruster(t, fieldName, d);
    } else if (_selType==SelType::Sensor){
        auto* s=_design.findSensor(partId);
        if (!s) return;
        applyEditForSensor(s, fieldName, d);
    } else if (_selType==SelType::None){
        applyEditForGlobal(fieldName, d);
    } else if (_selType==SelType::MultiPart){
        for (int pid : _multiSelectedIds){
            auto* pp=_design.findPart(pid);
            if (!pp) continue;
            if (fieldName=="multiMass"){ if (d>=0.05) pp->mass=d; }
            else if (fieldName=="multiFriction") pp->friction=std::clamp(d,0.0,1.5);
        }
    }
}

// Input handling

void Editor::onMouseButton(int button, int action, int mods){
    double mx,my; glfwGetCursorPos(_renderer.window(), &mx,&my);
    int w,h; glfwGetWindowSize(_renderer.window(), &w,&h); _winW=w; _winH=h;
    _uiManager.setWindowSize(w,h);

    if (_uiManager.onMouseButton(button,action,mods,mx,my)) return;
    if (button==GLFW_MOUSE_BUTTON_LEFT && action==GLFW_PRESS && handlePreviewClick(mx, _winH - my)) return;

    auto lm = _uiManager.layout();
    bool inCanvas = (mx >= lm.canvasX() && mx < lm.canvasX()+lm.canvasW() && (lm.winH - my) >= lm.canvasY() && (lm.winH - my) <= lm.canvasY()+lm.canvasH());
    if (!inCanvas) return;

    Vec2 worldPos = screenToWorld(mx, my);
    _lastWorldPos = worldPos;
    bool isPress = (action==GLFW_PRESS);

    if (button==GLFW_MOUSE_BUTTON_LEFT){
        if (isPress){
            _leftDown = true;
            _draggingPart = false;
            if (_simRunner.isRunning()) return;

            // If we have a multi-selection and click on a selected part, prepare to drag all
            // without changing selection yet. Collapse / toggle is deferred to mouse-up if not dragged.
            if (_tool==Tool::Select && _selType==SelType::MultiPart) {
                int hit = _design.pickPart(worldPos, 0.12);
                bool onSelected = false;
                if (hit != -1) {
                    for (int pid : _multiSelectedIds) if (pid == hit) { onSelected = true; break; }
                    // Fallback to contains check for tolerance (pickPart may miss edge clicks)
                    if (!onSelected) {
                        for (int pid : _multiSelectedIds){
                            auto* pp=_design.findPart(pid);
                            if (pp && pp->contains(worldPos)) { onSelected = true; hit = pid; break; }
                        }
                    }
                } else {
                    // hit==-1 but we might still be inside a selected part (contains is stricter)
                    for (int pid : _multiSelectedIds){
                        auto* pp=_design.findPart(pid);
                        if (pp && pp->contains(worldPos)) { onSelected = true; hit = pid; break; }
                    }
                }
                if (onSelected) {
                    _pendingMultiClickId = hit;
                    _pendingCtrl = (mods & GLFW_MOD_CONTROL) != 0;
                    // Also treat Shift as toggle for familiarity
                    if (mods & GLFW_MOD_SHIFT) _pendingCtrl = true;
                    _hasDraggedMulti = false;
                    _draggingPart = true;
                    _dragStartWorld = worldPos;
                    _dragStartMultiPos.clear();
                    _dragStartJointAnchors.clear();
                    for (int pid : _multiSelectedIds){
                        auto* pp=_design.findPart(pid);
                        if (pp) _dragStartMultiPos[pid] = pp->pos;
                    }
                    for (auto& j : _design.joints){
                        if (isPartMultiSelected(j.bodyA) || isPartMultiSelected(j.bodyB)){
                            _dragStartJointAnchors[j.id] = j.anchor;
                        }
                    }
                    // Do not call handleCanvasClick; keep MultiPart selection for drag
                    return;
                }
            }

            bool wasEmptyClick = (_selType==SelType::None);
            handleCanvasClick(worldPos, mods);
            if (_tool==Tool::Select && _selType==SelType::None && wasEmptyClick) {
                _dragSelecting = true;
                _selectStartScreen = Vec2(mx, my);
                _selectEndScreen = Vec2(mx, my);
            }
            if (_selType==SelType::Part && _tool==Tool::Select){
                auto* p=_design.findPart(_selId);
                if (p && p->contains(worldPos)) {
                    _draggingPart = true;
                    _dragStartWorld = worldPos;
                    _dragStartPartPos = p->pos;
                }
            } else if (_selType==SelType::MultiPart && _tool==Tool::Select){
                bool onSelected = false;
                for (int pid : _multiSelectedIds){
                    auto* pp=_design.findPart(pid);
                    if (pp && pp->contains(worldPos)) { onSelected = true; break; }
                }
                if (onSelected) {
                    _draggingPart = true;
                    _dragStartWorld = worldPos;
                    _dragStartMultiPos.clear();
                    _dragStartJointAnchors.clear();
                    for (int pid : _multiSelectedIds){
                        auto* pp=_design.findPart(pid);
                        if (pp) _dragStartMultiPos[pid] = pp->pos;
                    }
                    for (auto& j : _design.joints){
                        if (isPartMultiSelected(j.bodyA) || isPartMultiSelected(j.bodyB)){
                            _dragStartJointAnchors[j.id] = j.anchor;
                        }
                    }
                }
            } else if (_selType==SelType::Joint) {
                auto* j=_design.findJoint(_selId);
                if (j){
                    double dx=j->anchor.x - worldPos.x, dy=j->anchor.y - worldPos.y;
                    if (std::sqrt(dx*dx+dy*dy)<0.35){
                        _draggingPart = true;
                        _dragStartWorld = worldPos;
                        _dragStartPartPos = j->anchor;
                    }
                }
            } else if (_selType==SelType::Thruster){
                auto* t=_design.findThruster(_selId);
                if (t){
                    auto* part=_design.findPart(t->body);
                    if (part){
                        double c=std::cos(part->angle), s=std::sin(part->angle);
                        Vec2 wOff(t->localOffset.x*c - t->localOffset.y*s, t->localOffset.x*s + t->localOffset.y*c);
                        Vec2 wPos = part->pos + wOff;
                        double dx=wPos.x-worldPos.x, dy=wPos.y-worldPos.y;
                        if (std::sqrt(dx*dx+dy*dy)<0.35){
                            _draggingPart=true;
                            _dragStartWorld=worldPos;
                            _dragStartPartPos=wPos;
                        }
                    }
                }
            } else if (_selType==SelType::Sensor){
                auto* s=_design.findSensor(_selId);
                if (s){
                    auto* part=_design.findPart(s->body);
                    if (part){
                        double c=std::cos(part->angle), s2=std::sin(part->angle);
                        Vec2 wOff(s->localOffset.x*c - s->localOffset.y*s2, s->localOffset.x*s2 + s->localOffset.y*c);
                        Vec2 wPos = part->pos + wOff;
                        double dx=wPos.x-worldPos.x, dy=wPos.y-worldPos.y;
                        if (std::sqrt(dx*dx+dy*dy)<0.35 + s->radius){
                            _draggingPart=true;
                            _dragStartWorld=worldPos;
                            _dragStartPartPos=wPos;
                        }
                    }
                }
            }
        } else {
            // Mouse up - handle pending multi-click collapse/toggle before other logic
            if (_pendingMultiClickId != -1) {
                bool wasDrag = _hasDraggedMulti;
                // Also consider world delta distance as fallback
                if (!wasDrag) {
                    double dx = worldPos.x - _dragStartWorld.x;
                    double dy = worldPos.y - _dragStartWorld.y;
                    if (std::sqrt(dx*dx+dy*dy) > 0.02) wasDrag = true;
                }
                int pendingId = _pendingMultiClickId;
                bool pendingCtrl = _pendingCtrl;
                // Reset pending before select() which clears it
                _pendingMultiClickId = -1;
                _pendingCtrl = false;
                _hasDraggedMulti = false;
                // End drag state
                if (_dragSelecting) { handleMarqueeEnd(); _dragSelecting = false; }
                _leftDown=false; _draggingPart=false;
                if (!wasDrag) {
                    if (pendingCtrl) {
                        auto it = std::find(_multiSelectedIds.begin(), _multiSelectedIds.end(), pendingId);
                        if (it != _multiSelectedIds.end()) _multiSelectedIds.erase(it);
                        else _multiSelectedIds.push_back(pendingId);
                        if (_multiSelectedIds.empty()) select(SelType::None,-1);
                        else if (_multiSelectedIds.size()==1) select(SelType::Part, _multiSelectedIds[0]);
                        else { _selType = SelType::MultiPart; _selId=-1; }
                    } else {
                        select(SelType::Part, pendingId);
                    }
                    // Clean up stored drag starts already cleared via select if collapsed
                    _dragStartMultiPos.clear();
                    _dragStartJointAnchors.clear();
                }
                return;
            }
            if (_dragSelecting) { handleMarqueeEnd(); _dragSelecting = false; }
            _leftDown=false; _draggingPart=false;
        }
    } else if (button==GLFW_MOUSE_BUTTON_RIGHT){
        if (isPress){ _rightDown=true; _panStartScreen = Vec2(mx, my); _panStartCamX=_camX; _panStartCamY=_camY; }
        else _rightDown=false;
    } else if (button==GLFW_MOUSE_BUTTON_MIDDLE){
        if (isPress){ _rightDown=true; _panStartScreen=Vec2(mx,my); _panStartCamX=_camX; _panStartCamY=_camY; }
        else _rightDown=false;
    }
}

void Editor::handleCanvasClick(Vec2 worldPos, int mods){
    bool shift = (mods & GLFW_MOD_SHIFT);
    bool ctrl = (mods & GLFW_MOD_CONTROL);
    bool multiMod = shift || ctrl;
    if (_tool==Tool::Select){
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid!=-1){
            if (multiMod) {
                if (_selType == SelType::MultiPart) {
                    auto it = std::find(_multiSelectedIds.begin(), _multiSelectedIds.end(), pid);
                    if (it != _multiSelectedIds.end()) _multiSelectedIds.erase(it);
                    else _multiSelectedIds.push_back(pid);
                    if (_multiSelectedIds.empty()) select(SelType::None,-1);
                    else if (_multiSelectedIds.size()==1) select(SelType::Part, _multiSelectedIds[0]);
                    else { _selType = SelType::MultiPart; _selId=-1; }
                } else if (_selType==SelType::Part && _selId==pid) {
                    // toggling off single selection - clear
                    select(SelType::None,-1);
                } else if (_selType==SelType::Part) {
                    _multiSelectedIds.clear();
                    _multiSelectedIds.push_back(_selId);
                    _multiSelectedIds.push_back(pid);
                    _selType = SelType::MultiPart; _selId=-1;
                } else {
                    _multiSelectedIds.clear(); _multiSelectedIds.push_back(pid);
                    if (_multiSelectedIds.size()==1) select(SelType::Part, pid);
                }
            } else select(SelType::Part, pid);
            return;
        }
        int jid = _design.pickJoint(worldPos, 0.3);
        if (jid!=-1){ select(SelType::Joint, jid); return; }
        int tid = _design.pickThruster(worldPos, 0.35);
        if (tid!=-1){ select(SelType::Thruster, tid); return; }
        int sid = _design.pickSensor(worldPos, 0.35);
        if (sid!=-1){ select(SelType::Sensor, sid); return; }
        if (!multiMod) select(SelType::None,-1);
    } else if (_tool==Tool::AddBox){
        int id = _design.addBox(worldPos, 0.6, 0.4, 1.0);
        select(SelType::Part, id); _tool=Tool::Select;
    } else if (_tool==Tool::AddCircle){
        int id = _design.addCircle(worldPos, 0.4, 0.8);
        select(SelType::Part, id); _tool=Tool::Select;
    } else if (_tool==Tool::AddJoint){
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid==-1) return;
        if (_jointFirstBody==-1){
            _jointFirstBody = pid;
            std::cout<<"Joint tool: selected first body "<<pid<<", click second body.\n";
        } else {
            int second = pid;
            if (second!=_jointFirstBody){
                auto* a=_design.findPart(_jointFirstBody);
                auto* b=_design.findPart(second);
                Vec2 anchor = worldPos;
                if (a && b) {
                    double d1 = (anchor - a->pos).length();
                    double d2 = (anchor - b->pos).length();
                    if (d1>3 && d2>3) anchor = (a->pos + b->pos)*0.5;
                }
                int jid = _design.addJoint(_jointFirstBody, second, anchor);
                if (jid!=-1){ std::cout<<"Created joint "<<jid<<" between "<<_jointFirstBody<<" and "<<second<<"\n"; select(SelType::Joint, jid); }
            }
            _jointFirstBody=-1; _tool=Tool::Select;
        }
    } else if (_tool==Tool::AddThruster){
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid==-1) return;
        auto* part=_design.findPart(pid); if (!part) return;
        Vec2 local = toLocalSpace(worldPos - part->pos, part->angle);
        Vec2 dir(0,1);
        int tid = _design.addThruster(pid, local, dir);
        if (tid!=-1){ select(SelType::Thruster, tid); std::cout<<"Added thruster "<<tid<<" to body "<<pid<<"\n"; }
        _tool=Tool::Select;
    } else if (_tool==Tool::AddSensor){
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid==-1) return;
        auto* part=_design.findPart(pid); if (!part) return;
        Vec2 local = toLocalSpace(worldPos - part->pos, part->angle);
        int sid = _design.addSensor(pid, local, 0.25);
        if (sid!=-1){ select(SelType::Part, pid); std::cout<<"Added contact sensor "<<sid<<" to body "<<pid<<"\n"; }
        _tool=Tool::Select;
    }
}

void Editor::onCursorPos(double x,double y){
    int w,h; glfwGetWindowSize(_renderer.window(), &w,&h); _winW=w; _winH=h;
    _uiManager.setWindowSize(w,h);
    Vec2 worldPos = screenToWorld(x,y); _lastWorldPos = worldPos;

    if (_rightDown){
        double dx = x - _panStartScreen.x;
        double dy = y - _panStartScreen.y;
        auto lm = _uiManager.layout();
        double canvasW = lm.canvasW();
        double canvasH = lm.canvasH();
        if (canvasW<1) canvasW=1; if (canvasH<1) canvasH=1;
        double canvasAspect = canvasW/canvasH;
        double halfW = _camHalfH * canvasAspect;
        double worldPerPixelX = (halfW*2)/canvasW;
        double worldPerPixelY = (_camHalfH*2)/canvasH;
        _camX = _panStartCamX - dx * worldPerPixelX;
        _camY = _panStartCamY + dy * worldPerPixelY;
        updateProjection(); return;
    }
    if (_dragSelecting && _leftDown) { _selectEndScreen = Vec2(x, y); return; }
    if (_leftDown && _draggingPart && !_simRunner.isRunning()) {
        if (_pendingMultiClickId != -1 && _selType == SelType::MultiPart) {
            double dx = worldPos.x - _dragStartWorld.x;
            double dy = worldPos.y - _dragStartWorld.y;
            if (std::sqrt(dx*dx+dy*dy) > 0.02) _hasDraggedMulti = true;
        }
        updateDrag(worldPos);
    }
}

void Editor::updateDrag(Vec2 worldPos){
    Vec2 delta = worldPos - _dragStartWorld;
    if (_selType==SelType::MultiPart){
        for (int pid : _multiSelectedIds){
            auto* pp=_design.findPart(pid); if (!pp) continue;
            auto it = _dragStartMultiPos.find(pid); if (it==_dragStartMultiPos.end()) continue;
            pp->pos = it->second + delta;
        }
        for (auto& j : _design.joints){
            auto it = _dragStartJointAnchors.find(j.id);
            if (it != _dragStartJointAnchors.end()){
                j.anchor = it->second + delta;
                refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
            }
        }
        // In case joints were created without being in _dragStartJointAnchors (e.g. new joints after drag started)
        // fallback: ensure any joint touching selection that wasn't captured gets moved once
        // We capture all at drag start, so nothing more needed.
        if (_pendingMultiClickId != -1) {
            double dx = delta.x, dy = delta.y;
            if (std::sqrt(dx*dx+dy*dy) > 0.02) _hasDraggedMulti = true;
        }
        return;
    }
    if (_selType==SelType::Part){
        auto* p=_design.findPart(_selId); if (!p) return;
        Vec2 newPos = _dragStartPartPos + delta;
        Vec2 moveDelta = newPos - p->pos; p->pos = newPos;
        for (auto& j: _design.joints) if (j.bodyA==p->id || j.bodyB==p->id){ j.anchor += moveDelta; refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB)); }
    } else if (_selType==SelType::Joint){
        auto* j=_design.findJoint(_selId); if (!j) return;
        j->anchor = _dragStartPartPos + delta;
        refreshJointLocals(*j, _design.findPart(j->bodyA), _design.findPart(j->bodyB));
    } else if (_selType==SelType::Thruster){
        auto* t=_design.findThruster(_selId); if (!t) return;
        auto* part=_design.findPart(t->body); if (!part) return;
        Vec2 newWorldPos = _dragStartPartPos + delta;
        t->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
        syncLiveThruster(t->id);
    } else if (_selType==SelType::Sensor){
        auto* s=_design.findSensor(_selId); if (!s) return;
        auto* part=_design.findPart(s->body); if (!part) return;
        Vec2 newWorldPos = _dragStartPartPos + delta;
        s->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
    }
}

void Editor::onScroll(double xoff, double yoff){
    if (_uiManager.onScroll(xoff,yoff)) return;
    if (_uiManager.isDialogVisible()) return;
    double factor = (yoff>0)? 0.92 : 1.08;
    _camHalfH *= factor;
    if (_camHalfH<1.0) _camHalfH=1.0; if (_camHalfH>30.0) _camHalfH=30.0;
    updateProjection();
}

void Editor::onKey(int key, int scancode, int action, int mods){
    (void)scancode;
    if (action!=GLFW_PRESS && action!=GLFW_REPEAT) return;
    if (_uiManager.onKey(key,scancode,action,mods)) return;

    const bool cmd = (mods & (GLFW_MOD_CONTROL|GLFW_MOD_SUPER)) != 0;
    if (cmd && key==GLFW_KEY_Z){ if (mods & GLFW_MOD_SHIFT) redo(); else undo(); return; }
    if (cmd && key==GLFW_KEY_Y){ redo(); return; }
    if (key==GLFW_KEY_F2 && _selType==SelType::Part && !_simRunner.isRunning()){
        if (auto* p=_design.findPart(_selId)) beginEditField("partName", p->name, p->id, true);
        return;
    }
    if ((mods & GLFW_MOD_CONTROL) && key==GLFW_KEY_S){ showSaveDialog(); return; }
    if ((mods & GLFW_MOD_CONTROL) && key==GLFW_KEY_O){ requestLoad(); return; }
    if (key==GLFW_KEY_DELETE || key==GLFW_KEY_BACKSPACE){ if (!_uiManager.isEditingAny()) deleteSelected(); return; }
    if (key==GLFW_KEY_SPACE){
        toggleSimulation(); return;
    }
    if (key==GLFW_KEY_R){ if (_simRunner.isRunning()) resetSimulation(); return; }
    if (key==GLFW_KEY_ESCAPE){
        if (_uiManager.getOpenMenu()!=OpenMenu::None){ _uiManager.closeMenu(); return; }
        if (_selType==SelType::MultiPart) { clearMultiSelection(); select(SelType::None,-1); return; }
        select(SelType::None,-1); _tool=Tool::Select; _jointFirstBody=-1; return;
    }
    if (key==GLFW_KEY_V) { _tool=Tool::Select; }
    if (key==GLFW_KEY_B) { _tool=Tool::AddBox; }
    if (key==GLFW_KEY_C) { _tool=Tool::AddCircle; }
    if (key==GLFW_KEY_J) { _tool=Tool::AddJoint; _jointFirstBody=-1; }
    if (key==GLFW_KEY_T) { _tool=Tool::AddThruster; }
    if (key==GLFW_KEY_X) { _tool=Tool::AddSensor; }
    if (key==GLFW_KEY_H) { resetCamera(); }
    if (key==GLFW_KEY_P && action==GLFW_PRESS) { togglePreview(); }
    if (key==GLFW_KEY_L && action==GLFW_PRESS) { cyclePreviewMode(); }
    if ((mods & GLFW_MOD_CONTROL) && key==GLFW_KEY_D){
        if (_selType==SelType::Part){
            auto* p=_design.findPart(_selId); if (p){ Vec2 newPos = p->pos + Vec2(0.5,0.5); int nid=-1; if (p->shape==DesignPart::Box) nid=_design.addBox(newPos,p->width,p->height,p->mass); else nid=_design.addCircle(newPos,p->radius,p->mass); auto* np=_design.findPart(nid); if (np){ np->angle=p->angle; np->friction=p->friction; np->restitution=p->restitution; np->name=p->name+"_copy"; } select(SelType::Part,nid); }
        } else if (_selType==SelType::MultiPart){
            std::vector<int> newIds; for (int pid : _multiSelectedIds){ auto* p=_design.findPart(pid); if (!p) continue; Vec2 newPos = p->pos + Vec2(0.5,0.5); int nid=-1; if (p->shape==DesignPart::Box) nid=_design.addBox(newPos,p->width,p->height,p->mass); else nid=_design.addCircle(newPos,p->radius,p->mass); auto* np=_design.findPart(nid); if (np){ np->angle=p->angle; np->friction=p->friction; np->restitution=p->restitution; np->name=p->name+"_copy"; } newIds.push_back(nid); } _multiSelectedIds = newIds; if (newIds.size()==1) select(SelType::Part, newIds[0]);
        }
    }
    if (key==GLFW_KEY_A && (mods & GLFW_MOD_CONTROL)){
        if (_tool==Tool::Select && !_simRunner.isRunning()){
            _multiSelectedIds.clear(); for (auto& pp : _design.parts) _multiSelectedIds.push_back(pp.id);
            if (!_multiSelectedIds.empty()){ _selType=SelType::MultiPart; _selId=-1; }
        } return;
    }
}

void Editor::onChar(unsigned int cp){
    if (_uiManager.onChar(cp)) return;
}

// Rendering

void Editor::render(){
    if (_simRunner.isRunning()) _simRunner.step(_simRunner.config().timeStep);
    // Only simulate the champion replay when it's actually on screen.
    if (_previewVisible && _previewMode == PreviewMode::Replay)
        _replay.update(_simRunner, _simRunner.config().timeStep);
    else if (!_simRunner.isRunning())
        _replay.clear();
    int fbW,fbH; glfwGetFramebufferSize(_renderer.window(), &fbW,&fbH);
    glfwGetWindowSize(_renderer.window(), &_winW,&_winH);
    _renderer.setSize(_winW, _winH);
    _uiManager.setWindowSize(_winW,_winH);
    _uiManager.updateUIScale();

    auto lm = _uiManager.layout();
    double canvasX = lm.canvasX(), canvasY = lm.canvasY();
    double canvasW = lm.canvasW();
    double canvasH = lm.canvasH();
    if (canvasW<lm.wPct(50)) canvasW=lm.wPct(50);
    if (canvasH<lm.hPct(50)) canvasH=lm.hPct(50);
    double canvasAspect = canvasW / canvasH;
    double halfW = _camHalfH * canvasAspect;
    double left = _camX - halfW;
    double right = _camX + halfW;
    double bottom = _camY - _camHalfH;
    double top = _camY + _camHalfH;

    _renderer.beginFrameWithCamera(left,right,bottom,top);
    _renderer.pushSubViewport((int)canvasX,(int)canvasY,(int)canvasW,(int)canvasH, left,right,bottom,top);
    renderWorld();
    _renderer.popSubViewport();
    renderPreview();
    _renderer.pushUI();
    renderPreviewChrome();
    _uiManager.render();
    _renderer.popUI();
    _renderer.endFrame();
}

// Unified draw helpers ----------------------------------------------------

void Editor::drawBody(const Body& b, double r, double g, double bb, double a){
    if (b.shape == Body::Box) _renderer.drawBox(b.position, b.angle, b.width, b.height, r,g,bb,a);
    else _renderer.drawCircle(b.position, b.radius, r,g,bb,a);
}

void Editor::drawDesignPart(const DesignPart& p, double r, double g, double bb, double a){
    if (p.shape == DesignPart::Box) _renderer.drawBox(p.pos, p.angle, p.width, p.height, r,g,bb,a);
    else _renderer.drawCircle(p.pos, p.radius, r,g,bb,a);
}

void Editor::drawJoint(Vec2 anchorA, Vec2 anchorB, double r, double g, double bb, double a,
                       double thickness){
    _renderer.drawLine(anchorA, anchorB, r,g,bb,a,thickness);
}

void Editor::drawThruster(Vec2 pos, Vec2 dir, double force, bool selected){
    Vec2 wDir = dir.normalized();
    // Actual thrust direction accounts for force sign (negative force = reverse thrust).
    Vec2 thrustDir = (force >= 0.0) ? wDir : -wDir;
    double magForce = std::fabs(force);
    // Draw the thruster flame when there's meaningful force. Renderer draws flame
    // opposite its direction arg, so pass -thrustDir to match the arrow below.
    if (magForce > 0.05){
        _renderer.drawThruster(pos, -thrustDir, magForce);
    }
    // Draw the thruster base + direction indicator (shared sim + editor style).
    double baseR = selected ? 0.12 : 0.09;
    double baseG = selected ? 1.0 : 0.9;
    double baseB = selected ? 0.4 : 0.35;
    _renderer.drawCircle(pos, baseR, baseG, baseB, 0.15,1.0);
    // Scale the direction arrow by force magnitude so stronger thrusters draw longer.
    double arrowLen = 0.45 * std::min(magForce / 0.5, 1.0) + 0.15;
    Vec2 tip = pos + thrustDir * arrowLen;
    _renderer.drawLine(pos, tip, selected ? 1.0 : 0.95, selected ? 0.4 : 0.32, 0.1, 1.0,
                       selected ? 3 : 2);
    Vec2 side(-thrustDir.y, thrustDir.x);
    _renderer.drawLine(tip, tip - thrustDir * 0.14 + side * 0.07, 1, 0.5, 0.1, 1, 2);
    _renderer.drawLine(tip, tip - thrustDir * 0.14 - side * 0.07, 1, 0.5, 0.1, 1, 2);
}

void Editor::drawRobotSimDetails(const Robot& robot){
    for (uint32_t ji : robot.jointIndexList()){
        auto* j = robot.jointByIndex(ji);
        if (!j || !j->a || !j->b) continue;
        Vec2 wa = j->a->getWorldPoint(j->localAnchorA);
        drawJoint(wa, j->b->getWorldPoint(j->localAnchorB), 0.5,0.5,0.55,0.6,1.5);
        _renderer.drawCircle(wa, 0.08, 1.0,0.85,0.2,1.0);
    }
    for (uint32_t ti : robot.thrusterIndexList()){
        auto* t = robot.thrusterByIndex(ti);
        if (!t || !t->body) continue;
        drawThruster(t->body->getWorldPoint(t->localOffset),
                     t->body->getWorldVector(t->localDirection), t->force, false);
    }
    for (const Body* s : robot.sensorList()){
        if (s->touching) drawSensor(s->position, s->radius, 0.25,0.95,0.35,1.0);
        else             drawSensor(s->position, s->radius, 0.50,0.52,0.58,1.0);
    }
}

void Editor::drawSensor(Vec2 pos, double radius, double r, double g, double bb, double a){
    _renderer.drawCircle(pos, radius, r,g,bb,a);
    _renderer.drawCircle(pos, 0.05, 0.15,0.15,0.18,1.0);
}

void Editor::renderWorld(){
    _renderer.drawBox(Vec2(0,-0.6), 0.0, 40.0, 1.0, 0.22,0.25,0.30,1.0);
    double groundTopY = -0.6 + 0.5;
    auto lm = _uiManager.layout();
    double canvasW = lm.canvasW();
    double canvasH = lm.canvasH();
    double canvasAspect = canvasW/canvasH;
    double halfW = _camHalfH*canvasAspect;
    _renderer.drawGroundMarkers(groundTopY, _camX-halfW, _camX+halfW);

    // Simulated robots to render.
    std::vector<const Robot*> robots;
    if (_simRunner.isRunning())
        for (auto& r : _simRunner.population()) robots.push_back(&r);

    // Best robot by fitness.
    const Robot* best = liveLeader();

    // One shared loop renders every robot's bodies.
    for (auto* robot : robots){
        bool isBest = (robot == best);
        double alpha = isBest ? 1.0 : 0.18;
        for (uint32_t bid : robot->bodyIdList()){
            if (auto* b = robot->bodyById(bid)){
                bool isChest = (bid == robot->chestId());
                double r = isChest ? (isBest ? 1.0 : 0.6) : 0.5;
                double g = isChest ? (isBest ? 0.85 : 0.5) : 0.5;
                double bb = isChest ? (isBest ? 0.25 : 0.5) : 0.5;
                drawBody(*b, r, g, bb, alpha);
            }
        }
    }

    if (_simRunner.isRunning()){
        for (auto* robot : robots) drawRobotSimDetails(*robot);
        _renderer.drawLine(Vec2(_camX-halfW, groundTopY+0.02), Vec2(_camX+halfW, groundTopY+0.02), 0.15,0.15,0.18,0.5,1.0);
    } else {
        auto isSelectedPart=[&](int id){ if (_selType==SelType::Part && _selId==id) return true; if (_selType==SelType::MultiPart) return isPartMultiSelected(id); return false; };
        auto isSelectedJoint=[&](int id){ return _selType==SelType::Joint && _selId==id; };
        auto isSelectedThruster=[&](int id){ return _selType==SelType::Thruster && _selId==id; };
        auto isSelectedSensor=[&](int id){ return _selType==SelType::Sensor && _selId==id; };
        for (auto& p : _design.parts){
            bool sel = isSelectedPart(p.id);
            double r=0.62,g=0.63,bb=0.68;
            if (sel){ r=1.0; g=0.92; bb=0.35; } else if (p.id==0){ r=0.75; g=0.65; bb=0.85; }
            drawDesignPart(p, r, g, bb, 1.0);
            _renderer.drawCircle(p.pos, 0.05, 0.15,0.15,0.18,1.0);
        }
        for (auto& j: _design.joints){
            bool sel = isSelectedJoint(j.id);
            auto* a=_design.findPart(j.bodyA); auto* b=_design.findPart(j.bodyB); if (!a || !b) continue;
            double lr=0.55,lg=0.58,lb=0.65; if (sel){ lr=1.0; lg=0.85; lb=0.2; }
            drawJoint(a->pos, b->pos, lr,lg,lb,0.7, sel?3.0:1.5);
            _renderer.drawCircle(j.anchor, sel?0.14:0.10, sel?1.0:0.85, sel?0.88:0.85, sel?0.15:0.25,1.0);
            _renderer.drawLine(j.anchor + Vec2(-0.08,-0.08), j.anchor + Vec2(0.08,0.08), 0.1,0.1,0.12,1,1);
            _renderer.drawLine(j.anchor + Vec2(-0.08,0.08), j.anchor + Vec2(0.08,-0.08), 0.1,0.1,0.12,1,1);
        }
        if (_tool==Tool::AddJoint && _jointFirstBody!=-1){
            auto* p=_design.findPart(_jointFirstBody);
            if (p){ _renderer.drawCircle(p->pos, std::max(p->width,p->height)*0.55, 0.2,1.0,0.4,0.6); _renderer.drawLine(p->pos, _lastWorldPos, 0.2,1.0,0.4,0.7,2.0); }
        }
        for (auto& t: _design.thrusters){
            bool sel = isSelectedThruster(t.id);
            auto* part=_design.findPart(t.body); if (!part) continue;
            double c=std::cos(part->angle), s=std::sin(part->angle);
            Vec2 wOff(t.localOffset.x*c - t.localOffset.y*s, t.localOffset.x*s + t.localOffset.y*c);
            Vec2 wPos = part->pos + wOff;
            Vec2 wDir(t.localDirection.x*c - t.localDirection.y*s, t.localDirection.x*s + t.localDirection.y*c);
            // Pass the design maxForce so thruster size reflects its configured force.
            drawThruster(wPos, wDir, t.maxForce, sel);
        }
        for (auto& s : _design.sensors){
            auto* part=_design.findPart(s.body); if (!part) continue;
            double c=std::cos(part->angle), s2=std::sin(part->angle);
            Vec2 wOff(s.localOffset.x*c - s.localOffset.y*s2, s.localOffset.x*s2 + s.localOffset.y*c);
            Vec2 wPos = part->pos + wOff;
            bool sel = isSelectedSensor(s.id);
            drawSensor(wPos, s.radius, sel?1.0:0.9, sel?0.4:0.65, 0.2,1.0);
        }
        if (_selType==SelType::Part){
            auto* p=_design.findPart(_selId);
            if (p){
                if (p->shape==DesignPart::Box){
                    double hw=p->width*0.5, hh=p->height*0.5; double c=std::cos(p->angle), s=std::sin(p->angle);
                    Vec2 corners[4] = { Vec2(-hw,-hh), Vec2(hw,-hh), Vec2(hw,hh), Vec2(-hw,hh) };
                    Vec2 worldCorners[4]; for (int i=0;i<4;++i) worldCorners[i]= Vec2(p->pos.x + corners[i].x*c - corners[i].y*s, p->pos.y + corners[i].x*s + corners[i].y*c);
                    for (int i=0;i<4;++i){ _renderer.drawLine(worldCorners[i], worldCorners[(i+1)%4], 1,0.95,0.3,1,2); _renderer.drawCircle(worldCorners[i], 0.06, 1,1,0.5,1); }
                } else _renderer.drawCircle(p->pos, p->radius+0.04, 1,0.95,0.3,0.6);
            }
        }
        if (_dragSelecting) {
            Vec2 w1 = screenToWorld(_selectStartScreen.x, _selectStartScreen.y);
            Vec2 w2 = screenToWorld(_selectEndScreen.x, _selectEndScreen.y);
            double minX = std::min(w1.x,w2.x), maxX = std::max(w1.x,w2.x);
            double minY = std::min(w1.y,w2.y), maxY = std::max(w1.y,w2.y);
            _renderer.drawLine(Vec2(minX,minY), Vec2(maxX,minY), 0.2,0.7,1.0,0.9,2);
            _renderer.drawLine(Vec2(maxX,minY), Vec2(maxX,maxY), 0.2,0.7,1.0,0.9,2);
            _renderer.drawLine(Vec2(maxX,maxY), Vec2(minX,maxY), 0.2,0.7,1.0,0.9,2);
            _renderer.drawLine(Vec2(minX,maxY), Vec2(minX,minY), 0.2,0.7,1.0,0.9,2);
            Vec2 center((minX+maxX)*0.5,(minY+maxY)*0.5);
            _renderer.drawBox(center,0, maxX-minX, maxY-minY, 0.2,0.5,0.9,0.08);
        }
        {
            auto lm2 = _uiManager.layout();
            double canvasW2 = lm2.canvasW();
            double canvasH2 = lm2.canvasH();
            double canvasAspect2 = canvasW2/canvasH2;
            double halfW2 = _camHalfH*canvasAspect2;
            double left2 = _camX - halfW2; double right2 = _camX + halfW2;
            double bottom2 = _camY - _camHalfH; double top2 = _camY + _camHalfH;
            double startX = std::floor(left2), endX = std::ceil(right2);
            for (double gx=startX; gx<=endX; gx+=1.0){ if (std::fabs(gx)<0.01) continue; _renderer.drawLine(Vec2(gx,bottom2), Vec2(gx,top2), 1,1,1,0.04,1); }
            double startY = std::floor(bottom2), endY = std::ceil(top2);
            for (double gy=startY; gy<=endY; gy+=1.0) _renderer.drawLine(Vec2(left2,gy), Vec2(right2,gy), 1,1,1,0.04,1);
            _renderer.drawLine(Vec2(0,bottom2), Vec2(0,top2), 0.9,0.3,0.3,0.25,1);
            _renderer.drawLine(Vec2(left2,0), Vec2(right2,0), 0.3,0.9,0.4,0.25,1);
        }
    }
}

// Best-robot preview window ----------------------------------------------

const Robot* Editor::liveLeader() const {
    if (!_simRunner.isRunning()) return nullptr;
    const Robot* best = nullptr;
    double bestFit = -1e300;
    for (auto& r : _simRunner.population())
        if (r.fitness() > bestFit){ bestFit = r.fitness(); best = &r; }
    return best;
}

UIRect Editor::previewRect() const {
    auto lm = _uiManager.layout();
    const double margin = 10.0;
    double w = lm.canvasW() * 0.32;
    double h = w * 0.62;
    double maxH = lm.canvasH() * 0.45;
    if (h > maxH){ h = maxH; w = h / 0.62; }
    return UIRect{ lm.canvasX() + lm.canvasW() - w - margin, lm.canvasY() + margin, w, h };
}

void Editor::renderPreview(){
    _previewDrawn = false;
    if (!_previewVisible || !_simRunner.isRunning()) { _previewCamValid = false; return; }

    const bool replay = (_previewMode == PreviewMode::Replay);
    const Robot* robot = replay ? _replay.robot() : liveLeader();

    _previewRect = previewRect();
    const UIRect& r = _previewRect;
    const double titleH = std::max(18.0, _uiManager.layout().rowH());
    const double viewH = r.h - titleH;
    if (r.w < 40 || viewH < 30) return;
    _previewDrawn = true;

    // Smooth follow camera so leader switches glide instead of snapping.
    if (robot){
        if (auto* chest = robot->bodyById(robot->chestId())){
            if (!_previewCamValid){ _previewCam = chest->position; _previewCamValid = true; }
            else _previewCam = _previewCam + (chest->position - _previewCam) * 0.15;
        }
    }

    const double halfH = 2.5;
    const double halfW = halfH * (r.w / viewH);
    const double cx = _previewCam.x, cy = std::max(_previewCam.y, halfH - 1.0);
    const double left = cx - halfW, right = cx + halfW;
    const double bottom = cy - halfH, top = cy + halfH;

    _renderer.pushSubViewport((int)r.x, (int)r.y, (int)r.w, (int)viewH, left, right, bottom, top);
    _renderer.drawBox(Vec2(cx, cy), 0.0, halfW * 2.0, halfH * 2.0, 0.07, 0.08, 0.10, 1.0);
    const double groundTopY = -0.6 + 0.5;
    _renderer.drawBox(Vec2(0,-0.6), 0.0, 40.0, 1.0, 0.22,0.25,0.30,1.0);
    _renderer.drawGroundMarkers(groundTopY, left, right);

    if (robot){
        for (uint32_t bid : robot->bodyIdList()){
            if (auto* b = robot->bodyById(bid)){
                bool isChest = (bid == robot->chestId());
                if (isChest) drawBody(*b, replay ? 0.35 : 1.0, replay ? 0.85 : 0.85, replay ? 1.0 : 0.25, 1.0);
                else drawBody(*b, 0.55, 0.56, 0.60, 1.0);
            }
        }
        drawRobotSimDetails(*robot);
    }
    _renderer.popSubViewport();
}

void Editor::renderPreviewChrome(){
    if (!_previewDrawn) return;
    auto lm = _uiManager.layout();
    const UIRect& r = _previewRect;
    const double titleH = std::max(18.0, lm.rowH());
    const double ts = lm.fontTiny();
    const bool replay = (_previewMode == PreviewMode::Replay);

    UIRect title{ r.x, r.y + r.h - titleH, r.w, titleH };
    ui::fillRect(_renderer, title, 0.11,0.12,0.16,1.0);
    ui::outlineRect(_renderer, r, 0.35,0.38,0.48,1.0, 1.0);

    // Live | Replay tabs on the left, close button on the right.
    const double pad = 3.0;
    const double tabH = titleH - 2*pad;
    const double tabW = std::max(measureText("Replay", lm.fontSmall()) + 12.0, 46.0);
    _previewLiveTab   = UIRect{ title.x + pad, title.y + pad, tabW, tabH };
    _previewReplayTab = UIRect{ _previewLiveTab.x + tabW + pad, title.y + pad, tabW, tabH };
    _previewCloseBtn  = UIRect{ title.x + title.w - tabH - pad, title.y + pad, tabH, tabH };
    ui::drawToggle(_renderer, _previewLiveTab, "Live", !replay, lm.uiScale, _winH);
    ui::drawToggle(_renderer, _previewReplayTab, "Replay", replay, lm.uiScale, _winH);
    ui::drawButton(_renderer, _previewCloseBtn, "x", false, lm.uiScale, _winH);

    // Info line: right of the tabs in the title strip.
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    if (replay){
        if (_simRunner.champion() && _replay.active())
            oss << "Best gen " << _simRunner.championGeneration()
                << " | fit " << _simRunner.championFitness()
                << " | t " << std::setprecision(1) << _replay.time()
                << "/" << _simRunner.config().duration << "s";
        else
            oss << "Waiting for gen " << _simRunner.generation() << " to finish...";
    } else {
        const Robot* lead = liveLeader();
        oss << "Gen " << _simRunner.generation() << " | ";
        oss << "fit " << (lead ? lead->fitness() : 0.0);
    }
    double infoX = _previewReplayTab.x + tabW + 2*pad;
    double infoMaxW = _previewCloseBtn.x - pad - infoX;
    if (infoMaxW > 10){
        ui::drawLabel(_renderer, infoX, title.y + (titleH - 7*ts)*0.5, ts,
                      ui::fitText(oss.str(), ts, infoMaxW), 0.78,0.80,0.88);
    }
}

bool Editor::handlePreviewClick(double mx, double uiY){
    if (!_previewDrawn) return false;
    if (_previewCloseBtn.contains(mx, uiY)) { _previewVisible = false; return true; }
    if (_previewLiveTab.contains(mx, uiY)) { _previewMode = PreviewMode::Live; return true; }
    if (_previewReplayTab.w > 0 && _previewReplayTab.contains(mx, uiY)) { _previewMode = PreviewMode::Replay; return true; }
    // Swallow clicks inside the window so they don't hit the canvas beneath.
    return _previewRect.contains(mx, uiY);
}

void Editor::run(){
    double last = glfwGetTime();
    while (!glfwWindowShouldClose(_renderer.window())){
        glfwPollEvents();
        // A prompt-triggered action is abandoned once its dialogs are gone
        // (e.g. Save As cancelled, or the save failed).
        if (_pending != PendingAction::None && !_uiManager.isConfirmVisible() && !_uiManager.isDialogVisible())
            _pending = PendingAction::None;
        int w,h; glfwGetWindowSize(_renderer.window(), &w,&h);
        if (w!=_winW || h!=_winH){ _winW=w; _winH=h; _renderer.setSize(w,h); _uiManager.setWindowSize(w,h); _uiManager.updateUIScale(); updateProjection(); }
        render();
        double now = glfwGetTime(); double dt = now - last;
        if (dt < 0.016) {}
        last = now;
    }
}

} // namespace mech
