#include "editor/editor.h"
#include "terrain/terrain_generator.h"
#include "util/png_writer.h"
#include <cctype>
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
const char* kRenderSettingsFile = "render_settings.json";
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

    if (_render.load(kRenderSettingsFile)) std::cout<<"Loaded render settings from "<<kRenderSettingsFile<<"\n";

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
    if (_renderDirty){ _render.save(kRenderSettingsFile); _renderDirty = false; }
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
    _parentChooser.clear();
    _pickParentSlot.clear();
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
    } else if (_selType==SelType::RaySensor){
        _design.removeRaySensor(_selId);
        select(SelType::None,-1);
    } else if (_selType==SelType::Scanner){
        _design.removeScanner(_selId);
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
    _uiManager.setDesignUntitled();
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
void Editor::loadDesign(const std::string& filename, bool untitled){
    if (_design.loadFromFile(filename)){
        std::cout<<"Loaded design from "<<filename<<(untitled ? " (untitled)" : "")<<"\n";
        if (untitled) _uiManager.setDesignUntitled();
        else _uiManager.setDesignFilename(filename);
        select(SelType::None,-1);
        _simParams.gravityY = _design.gravity.y;
        resetHistory();
    } else {
        std::cerr<<"Failed to load "<<filename<<"\n";
    }
}
void Editor::saveDesignToCurrentFile(){
    if (getFilename().empty()) showSaveDialog();   // untitled: Save As
    else saveDesign(getFilename());
}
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
    std::string tj = _terrain.toJson();
    if (_terrainHistory.current().empty()) _terrainHistory.reset(tj);
    else _terrainHistory.checkpoint(tj);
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
    _uiManager.showUnsavedPrompt("Save changes to " + displayFilename() + " before starting a new design?");
}
void Editor::requestLoad(){
    refreshDirty();
    if (!_dirty) { showLoadDialog(); return; }
    _pending = PendingAction::Load;
    _uiManager.showUnsavedPrompt("Save changes to " + displayFilename() + " before loading another design?");
}
void Editor::requestQuit(){
    refreshDirty();
    if (!_dirty) { quit(); return; }
    _pending = PendingAction::Quit;
    _uiManager.showUnsavedPrompt("Save changes to " + displayFilename() + " before quitting?");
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
        case SelType::RaySensor: exists = _design.findRaySensor(_selId) != nullptr; break;
        case SelType::Scanner:  exists = _design.findScanner(_selId) != nullptr; break;
        default: break;
    }
    if (!exists) select(SelType::None,-1);
}
void Editor::undo(){
    if (_simRunner.isRunning()) return;
    _uiManager.applyEditBuffer();
    checkpoint();
    std::string json;
    if (_terrainEdit){ if (_terrainHistory.undo(json)) restoreTerrainSnapshot(json); return; }
    if (_history.undo(json)) restoreSnapshot(json);
}
void Editor::redo(){
    if (_simRunner.isRunning()) return;
    _uiManager.applyEditBuffer();
    checkpoint();
    std::string json;
    if (_terrainEdit){ if (_terrainHistory.redo(json)) restoreTerrainSnapshot(json); return; }
    if (_history.redo(json)) restoreSnapshot(json);
}

// ---------------------------------------------------------------------------
// Terrain edit mode
// ---------------------------------------------------------------------------

void Editor::restoreTerrainSnapshot(const std::string& json){
    TerrainDesign t;
    if (!t.fromJson(json)) return;
    _terrain = std::move(t);
    _terrainHistory.replaceCurrent(_terrain.toJson());
    // Drop selections that no longer exist.
    if (_tsel==TerrainSel::Obstacle && (_tselA<0 || _tselA>=(int)_terrain.obstacles.size())) terrainSelect(TerrainSel::None);
    if (_tsel==TerrainSel::Vertex && (_tselA<0 || _tselA>=(int)_terrain.surfaces.size() ||
                                      _tselB<0 || _tselB>=(int)_terrain.surfaces[_tselA].points.size())) terrainSelect(TerrainSel::None);
    if (_tsel==TerrainSel::Finish && !_terrain.hasFinish()) terrainSelect(TerrainSel::None);
}
void Editor::toggleTerrainEdit(){
    if (_simRunner.isRunning()) return;
    _terrainEdit = !_terrainEdit;
    terrainSelect(TerrainSel::None);
    _tdragging = false;
    if (_terrainEdit) { select(SelType::None,-1); _uiManager.showTerrainTab(); }
    else _uiManager.showRobotTabIfTerrain();
    std::cout<<(_terrainEdit ? "Terrain edit mode: drag vertices/obstacles/markers, Shift+click a surface to add a vertex, Del removes, Tab returns.\n"
                             : "Robot edit mode.\n");
}
void Editor::terrainHandEdited(){
    if (_terrain.generator.enabled){
        _terrain.generator.enabled = false;
        _terrain.name += " (edited)";
    }
    _terrainFile.clear();
}
void Editor::addTerrainObstacle(){
    if (_simRunner.isRunning()) return;
    if (!_terrainEdit) toggleTerrainEdit();
    TerrainObstacle o;
    o.w = 0.4; o.h = 0.3;
    double g = _terrain.heightAt(_camX);
    if (g <= _terrain.killY) g = kLegacyGroundTop;
    o.pos = Vec2(_camX, g + o.h*0.5 - 0.01);
    _terrain.obstacles.push_back(o);
    terrainHandEdited();
    terrainSelect(TerrainSel::Obstacle, (int)_terrain.obstacles.size()-1);
}
void Editor::addTerrainFinish(){
    if (_simRunner.isRunning()) return;
    if (!_terrainEdit) toggleTerrainEdit();
    if (!_terrain.hasFinish()){
        double mn, mx; _terrain.extentX(mn, mx);
        _terrain.finishX = std::max(_terrain.spawnX + 1.0, mx - 2.0);
        terrainHandEdited();
    }
    terrainSelect(TerrainSel::Finish);
}
static bool obstacleContains(const TerrainObstacle& o, Vec2 p){
    Vec2 l = (p - o.pos).rotated(-o.angle);
    return std::fabs(l.x) <= o.w*0.5 && std::fabs(l.y) <= o.h*0.5;
}
void Editor::terrainMouseDown(Vec2 wp, int mods){
    const double r = terrainPickRadius();
    _tdragging = false;
    // Markers
    {
        const double sy = _terrain.heightAt(_terrain.spawnX);
        if ((wp - Vec2(_terrain.spawnX, sy)).length() < r*2.0){
            terrainSelect(TerrainSel::Spawn); _tdragging = true; _tdragOffset = Vec2(wp.x - _terrain.spawnX, 0); return;
        }
        if (_terrain.hasFinish()){
            const double fy = _terrain.heightAt(_terrain.finishX);
            if (std::fabs(wp.x - _terrain.finishX) < r && wp.y > fy - r && wp.y < fy + 2.0){
                terrainSelect(TerrainSel::Finish); _tdragging = true; _tdragOffset = Vec2(wp.x - _terrain.finishX, 0); return;
            }
        }
    }
    // Vertices (closest within radius)
    int bs=-1, bv=-1; double bd = r;
    for (int s=0; s<(int)_terrain.surfaces.size(); ++s)
        for (int v=0; v<(int)_terrain.surfaces[s].points.size(); ++v){
            double d = (_terrain.surfaces[s].points[v] - wp).length();
            if (d < bd){ bd = d; bs = s; bv = v; }
        }
    if (bs != -1){
        terrainSelect(TerrainSel::Vertex, bs, bv);
        _tdragging = true; _tdragOffset = wp - _terrain.surfaces[bs].points[bv];
        return;
    }
    // Obstacles (topmost = last)
    for (int i=(int)_terrain.obstacles.size()-1; i>=0; --i){
        if (obstacleContains(_terrain.obstacles[i], wp)){
            terrainSelect(TerrainSel::Obstacle, i);
            _tdragging = true; _tdragOffset = wp - _terrain.obstacles[i].pos;
            return;
        }
    }
    // Shift+click near a segment inserts a vertex.
    if (mods & GLFW_MOD_SHIFT){
        for (int s=0; s<(int)_terrain.surfaces.size(); ++s){
            auto& pts = _terrain.surfaces[s].points;
            for (int i=0; i+1<(int)pts.size(); ++i){
                Vec2 a = pts[i], b = pts[i+1], ab = b - a;
                double len2 = ab.lengthSq(); if (len2 < 1e-12) continue;
                double t = std::clamp(Vec2::dot(wp - a, ab) / len2, 0.0, 1.0);
                Vec2 q = a + ab * t;
                if ((q - wp).length() < r*1.5 && t > 0.02 && t < 0.98){
                    pts.insert(pts.begin() + i + 1, q);
                    terrainHandEdited();
                    terrainSelect(TerrainSel::Vertex, s, i+1);
                    _tdragging = true; _tdragOffset = wp - q;
                    return;
                }
            }
        }
    }
    terrainSelect(TerrainSel::None);
}
void Editor::terrainMouseDrag(Vec2 wp){
    if (!_tdragging) return;
    Vec2 p = wp - _tdragOffset;
    switch (_tsel){
    case TerrainSel::Spawn:  _terrain.spawnX = p.x; break;
    case TerrainSel::Finish: _terrain.finishX = p.x; terrainHandEdited(); break;
    case TerrainSel::Obstacle:
        if (_tselA>=0 && _tselA<(int)_terrain.obstacles.size()){ _terrain.obstacles[_tselA].pos = p; terrainHandEdited(); }
        break;
    case TerrainSel::Vertex:
        if (_tselA>=0 && _tselA<(int)_terrain.surfaces.size()){
            auto& pts = _terrain.surfaces[_tselA].points;
            if (_tselB>=0 && _tselB<(int)pts.size()){
                // Keep x non-decreasing along the surface (equal x = vertical cliff).
                double lo = _tselB>0 ? pts[_tselB-1].x : -1e9;
                double hi = _tselB+1<(int)pts.size() ? pts[_tselB+1].x : 1e9;
                pts[_tselB] = Vec2(std::clamp(p.x, lo, hi), p.y);
                terrainHandEdited();
            }
        }
        break;
    default: break;
    }
}
void Editor::terrainDeleteSelected(){
    switch (_tsel){
    case TerrainSel::Obstacle:
        if (_tselA>=0 && _tselA<(int)_terrain.obstacles.size()){
            _terrain.obstacles.erase(_terrain.obstacles.begin()+_tselA); terrainHandEdited();
        }
        break;
    case TerrainSel::Vertex:
        if (_tselA>=0 && _tselA<(int)_terrain.surfaces.size()){
            auto& pts = _terrain.surfaces[_tselA].points;
            if (pts.size() > 2 && _tselB>=0 && _tselB<(int)pts.size()) pts.erase(pts.begin()+_tselB);
            else if (_terrain.surfaces.size() > 1) _terrain.surfaces.erase(_terrain.surfaces.begin()+_tselA);
            terrainHandEdited();
        }
        break;
    case TerrainSel::Finish: _terrain.finishX = NAN; terrainHandEdited(); break;
    default: return;
    }
    terrainSelect(TerrainSel::None);
}
void Editor::applyEditForTerrain(const std::string& f, double d){
    if (f=="tSpawnX") { _terrain.spawnX = d; return; }
    if (f=="tFinishX") { _terrain.finishX = d; terrainHandEdited(); return; }
    if (f=="tKillY") { _terrain.killY = d; return; }
    if (_tsel==TerrainSel::Obstacle && _tselA>=0 && _tselA<(int)_terrain.obstacles.size()){
        auto& o = _terrain.obstacles[_tselA];
        if (f=="tObsX") o.pos.x = d;
        else if (f=="tObsY") o.pos.y = d;
        else if (f=="tObsW") o.w = std::clamp(d, 0.02, 50.0);
        else if (f=="tObsH") o.h = std::clamp(d, 0.02, 50.0);
        else if (f=="tObsAngle") o.angle = d * M_PI / 180.0;
        else if (f=="tObsFriction") o.friction = std::clamp(d, 0.0, 2.0);
        terrainHandEdited();
    } else if (_tsel==TerrainSel::Vertex && _tselA>=0 && _tselA<(int)_terrain.surfaces.size()){
        auto& s = _terrain.surfaces[_tselA];
        if (_tselB<0 || _tselB>=(int)s.points.size()) return;
        if (f=="tVertX"){
            double lo = _tselB>0 ? s.points[_tselB-1].x : -1e9;
            double hi = _tselB+1<(int)s.points.size() ? s.points[_tselB+1].x : 1e9;
            s.points[_tselB].x = std::clamp(d, lo, hi);
        }
        else if (f=="tVertY") s.points[_tselB].y = d;
        else if (f=="tSurfFriction") s.friction = std::clamp(d, 0.0, 2.0);
        terrainHandEdited();
    }
}
void Editor::drawTerrainEditOverlay(){
    const double r = terrainPickRadius() * 0.5;
    for (int s=0; s<(int)_terrain.surfaces.size(); ++s)
        for (int v=0; v<(int)_terrain.surfaces[s].points.size(); ++v){
            bool sel = _tsel==TerrainSel::Vertex && _tselA==s && _tselB==v;
            const Vec2& p = _terrain.surfaces[s].points[v];
            _renderer.drawBox(p, 0.0, r*2.4, r*2.4, 0.07,0.08,0.10, 1.0);
            _renderer.drawBoxOutline(p, 0.0, r*2.4, r*2.4, sel?1.0:0.3, sel?0.85:0.85, sel?0.2:0.95, 1.0, sel?2.5:1.5);
        }
    for (int i=0; i<(int)_terrain.obstacles.size(); ++i){
        const auto& o = _terrain.obstacles[i];
        bool sel = _tsel==TerrainSel::Obstacle && _tselA==i;
        _renderer.drawBoxOutline(o.pos, o.angle, o.w, o.h, sel?1.0:0.7, sel?0.85:0.75, sel?0.2:0.85, 1.0, sel?2.5:1.0);
    }
    const double sy = _terrain.heightAt(_terrain.spawnX);
    if (_tsel==TerrainSel::Spawn) _renderer.drawCircleOutline(Vec2(_terrain.spawnX, sy), r*4.0, 1.0,0.85,0.2,1.0,2.0);
    if (_terrain.hasFinish() && _tsel==TerrainSel::Finish){
        const double fy = _terrain.heightAt(_terrain.finishX);
        _renderer.drawBoxOutline(Vec2(_terrain.finishX, fy+1.0), 0.0, 0.2, 2.0, 1.0,0.85,0.2,1.0,2.0);
    }
}
void Editor::showSaveDialog(){ _uiManager.showSaveDialog(); }
void Editor::showLoadDialog(){ _uiManager.showLoadDialog(); }
std::string Editor::getFilename() const { return _uiManager.getFilename(); }
std::string Editor::displayFilename() const { auto f = getFilename(); return f.empty() ? "untitled" : f; }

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

void Editor::showNetworkSaveDialog(){ _uiManager.showNetworkSaveDialog(); }
void Editor::showNetworkLoadDialog(){ _uiManager.showNetworkLoadDialog(); }
void Editor::saveNetwork(const std::string& filename){
    std::string err;
    if (_simRunner.saveChampion(filename, &err))
        std::cout<<"Saved best network (fitness "<<_simRunner.championFitness()<<") to "<<filename<<"\n";
    else
        std::cerr<<"Failed to save network: "<<err<<"\n";
}
void Editor::loadNetwork(const std::string& filename){
    std::string err;
    NetworkFileInfo info;
    auto net = mech::loadNetwork(filename, &info, &err);
    if (!net){ std::cerr<<"Failed to load network: "<<err<<"\n"; return; }
    int needIn = std::max(4, _design.inputCountNeeded());
    int needOut = std::max(1, _design.outputCountNeeded());
    if (info.inputs != needIn || info.outputs != needOut){
        std::cerr<<"Network "<<filename<<" has "<<info.inputs<<" inputs/"<<info.outputs
                 <<" outputs, but this design needs "<<needIn<<"/"<<needOut<<" (sensors/motors differ)\n";
        return;
    }
    _simRunner.setSeedNetwork(std::move(net), info);
    std::cout<<"Loaded "<<strategyName(info.strategy)<<" network from "<<filename
             <<" (fitness "<<info.fitness<<"). Run seeds from it; Watch plays it.\n";
}
void Editor::terrainChanged(){
    std::cout<<"Terrain: "<<_terrain.name;
    if (_terrain.generator.enabled)
        std::cout<<" (seed "<<_terrain.generator.seed<<", difficulty "<<_terrain.generator.difficulty
                 <<", length "<<_terrain.generator.length<<" m)";
    if (_simRunner.isRunning()) std::cout<<" - applies from the next run";
    std::cout<<"\n";
}
void Editor::setTerrainType(TerrainGenType type){
    GeneratorParams gp = _terrain.generator;
    if (type == TerrainGenType::Flat){
        _terrain = TerrainDesign::flatDefault();
        gp.enabled = false;
        _terrain.generator = gp; // remember params for switching back
    } else {
        gp.type = type;
        gp.enabled = true;
        _terrain = generateTerrain(gp);
    }
    _terrainFile.clear();
    terrainChanged();
}
void Editor::newTerrainSeed(){
    if (!_terrain.generator.enabled) return;
    GeneratorParams gp = _terrain.generator;
    gp.seed = gp.seed + 1;
    _terrain = generateTerrain(gp);
    terrainChanged();
}
void Editor::adjustTerrainDifficulty(double delta){
    if (!_terrain.generator.enabled) return;
    GeneratorParams gp = _terrain.generator;
    gp.difficulty = std::clamp(std::round((gp.difficulty + delta) * 100.0) / 100.0, 0.0, 1.0);
    _terrain = generateTerrain(gp);
    terrainChanged();
}
void Editor::saveTerrain(const std::string& filename){
    std::string err;
    if (_terrain.saveToFile(filename, &err)){ _terrainFile = filename; std::cout<<"Saved terrain to "<<filename<<"\n"; }
    else std::cerr<<"Failed to save terrain: "<<err<<"\n";
}
void Editor::loadTerrain(const std::string& filename){
    TerrainDesign t;
    std::string err;
    if (!t.loadFromFile(filename, &err)){ std::cerr<<"Failed to load terrain: "<<err<<"\n"; return; }
    _terrain = std::move(t);
    _terrainFile = filename;
    terrainChanged();
}
void Editor::watchNetwork(){
    if (!_simRunner.hasSeedNetwork()){ std::cerr<<"No network loaded (Simulate > Load Network...)\n"; return; }
    _uiManager.applyEditBuffer();
    EvolutionConfig cfg = _simParams.toEvolutionConfig();
    cfg.gravity = Vec2(0, _simParams.gravityY);
    _simRunner.setTerrain(_terrain);
    _simRunner.startPlayback(_design, cfg, _simRunner.seedNetwork()->clone());
}
void Editor::clearNetwork(){
    if (!_simRunner.hasSeedNetwork()) return;
    _simRunner.clearSeedNetwork();
    std::cout<<"Cleared loaded network; Run starts from random networks.\n";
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
    if (_terrainRandomize && _terrain.generator.enabled){
        cfg.env.procedural = true;
        cfg.env.gen = _terrain.generator;
        cfg.env.seed = _terrain.generator.seed;
    }
    _simRunner.setTerrain(_terrain);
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
bool Editor::uiModalOpen() const {
    return (_uiManager.isEditingAny() && !_uiManager.isEditingField()) || _uiManager.getOpenMenu() != OpenMenu::None;
}
std::string Editor::getEditFieldName() const { return _uiManager.getEditFieldName(); }
TextEdit* Editor::fieldEdit() { return &_uiManager.fieldEdit(); }
int Editor::getEditPartId() const { return _uiManager.getEditPartId(); }

void Editor::applyEditForPart(DesignPart* p, const std::string& f, double d){
    if (f=="partPosX") p->pos.x=d;
    else if (f=="partPosY") p->pos.y=d;
    else if (f=="partAngle") p->angle=d;
    else if (f=="partMass") { if (d<0.05) d=0.05; p->mass=d; }
    else if (f=="partFriction") { p->friction=std::clamp(d,0.0,1.5); p->material=PartMaterial::Custom; }
    else if (f=="partRestitution") { p->restitution=std::clamp(d,0.0,1.0); p->material=PartMaterial::Custom; }
    else if (f=="partWidth" || f=="partHeight") {
        if (d<0.05) d=0.05;
        double& dim = f=="partWidth" ? p->width : p->height;
        if (p->shape==DesignPart::Polygon && dim > 1e-9)   // scale the corners with the bounds
            for (auto& v : p->verts) (f=="partWidth" ? v.x : v.y) *= d / dim;
        dim = d;
        if (p->shape==DesignPart::Capsule) p->width = std::max(p->width, p->height);
    }
    else if (f=="partSides") p->makeRegularPolygon((int)std::lround(d));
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
    else if (f=="jointLowerDeg") j->lowerAngle = std::clamp(d, -170.0, 170.0) * M_PI / 180.0;
    else if (f=="jointUpperDeg") j->upperAngle = std::clamp(d, -170.0, 170.0) * M_PI / 180.0;
    else if (f=="jointServoGain") j->servoGain = std::clamp(d, 0.0, 200.0);
    else if (f=="jointSpringHz") j->springHz = std::clamp(d, 0.0, 60.0);
    else if (f=="jointSpringDamping") j->springDamping = std::clamp(d, 0.0, 10.0);
    else if (f=="jointAxisDeg") j->axisAngle = d * M_PI / 180.0;
    else if (f=="jointLowerT") j->lowerTranslation = std::clamp(d, -5.0, 5.0);
    else if (f=="jointUpperT") j->upperTranslation = std::clamp(d, -5.0, 5.0);
    else if (f=="jointBreakForce") j->breakForce = std::max(0.0, d);
    if (f=="jointAx"||f=="jointAy") refreshJointLocals(*j, _design.findPart(j->bodyA), _design.findPart(j->bodyB));
}
void Editor::applyEditForThruster(DesignThruster* t, const std::string& f, double d){
    if (f=="thrusterOffX") t->localOffset.x=d;
    else if (f=="thrusterOffY") t->localOffset.y=d;
    else if (f=="thrusterDirX") t->localDirection.x=d;
    else if (f=="thrusterDirY") t->localDirection.y=d;
    else if (f=="thrusterMaxForce") t->maxForce=std::max(0.0,d);
    else if (f=="thrusterImpulse") t->impulse=std::clamp(d,0.0,500.0);
    else if (f=="thrusterCooldown") t->cooldown=std::clamp(d,0.05,60.0);
    else if (f=="thrusterGimbalDeg") t->gimbalRange=std::clamp(d,0.0,180.0)*M_PI/180.0;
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
    else if (f=="sensorGripMinF") s->gripMinFriction=std::clamp(d,0.0,3.0);
    else if (f=="sensorGripMaxF") s->gripMaxFriction=std::clamp(d,0.0,3.0);
    else if (f=="sensorGripMaxForce") s->gripMaxForce=std::max(0.0,d);
}

void Editor::applyEditForRaySensor(DesignRaySensor* s, const std::string& f, double d){
    if (f=="rayOffX") s->localOffset.x=d;
    else if (f=="rayOffY") s->localOffset.y=d;
    else if (f=="rayAngleDeg") s->angle = d * M_PI / 180.0;
    else if (f=="rayFovDeg") s->fov = std::clamp(d, 0.0, 360.0) * M_PI / 180.0;
    else if (f=="rayCount") s->count = std::clamp((int)std::lround(d), 1, 64);
    else if (f=="rayRange") s->range = std::clamp(d, 0.1, 50.0);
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
    else if (f=="simBreedPool") _simParams.breedingPoolPct = std::clamp(d, 0.01, 1.0);
    else if (f=="simGenerations") _simParams.generations = std::clamp((int)d, 0, 1000);
    else if (f=="simMaxSpeed") _simParams.maxMotorSpeed = std::clamp(d, 0.0, 20.0);
    else if (f=="simMaxForce") _simParams.maxForce = std::clamp(d, 0.0, 200.0);
    // ES specific
    else if (f=="esLearningRate") _simParams.esLearningRate = std::clamp(d, 0.0001, 0.5);
    else if (f=="esSigma") _simParams.esSigma = std::clamp(d, 0.001, 0.5);
    else if (f=="esWeightDecay") _simParams.esWeightDecay = std::clamp(d, 0.0, 0.1);
    else if (f=="esHiddenSize") _simParams.esHiddenSize = std::clamp((int)d, 4, 256);
    // Terrain generator
    else if (f=="terrainSeed" || f=="terrainDifficulty" || f=="terrainLength"){
        if (!_terrain.generator.enabled) return;
        GeneratorParams gp = _terrain.generator;
        if (f=="terrainSeed") gp.seed = (uint64_t)std::max(0.0, std::round(d));
        else if (f=="terrainDifficulty") gp.difficulty = std::max(0.0, d);
        else gp.length = std::clamp(d, 2.0, 500.0);
        _terrain = generateTerrain(gp);
        terrainChanged();
    }
}

void Editor::commitPropertyEdit(const std::string& fieldName, const std::string& value, int partId){
    if (fieldName=="partName"){
        std::string name = trimmed(value);
        if (auto* p=_design.findPart(partId); p && !name.empty()) p->name = name;
        return;
    }
    double d=0;
    if (!evalNumber(value, d)) return;
    if (fieldName.size()>1 && fieldName[0]=='t' && std::isupper((unsigned char)fieldName[1])){ applyEditForTerrain(fieldName, d); return; }
    // Train/Terrain tab fields apply regardless of the current selection.
    auto startsWith = [&](const char* p){ return fieldName.rfind(p, 0) == 0; };
    if (fieldName=="gravityY" || startsWith("sim") || startsWith("es") || startsWith("terrain")){ applyEditForGlobal(fieldName, d); return; }
    if (startsWith("brain")){ applyEditForBrain(fieldName, d); return; }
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
    } else if (_selType==SelType::RaySensor){
        auto* s=_design.findRaySensor(partId);
        if (!s) return;
        applyEditForRaySensor(s, fieldName, d);
    } else if (_selType==SelType::Scanner){
        auto* s=_design.findScanner(partId);
        if (!s) return;
        applyEditForScanner(s, fieldName, d);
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

    // Preview window drag ends wherever the mouse is released (even over a panel).
    if (_previewDragging && button==GLFW_MOUSE_BUTTON_LEFT && action==GLFW_RELEASE){ _previewDragging = false; return; }
    if (_uiManager.onMouseButton(button,action,mods,mx,my)) return;
    if (button==GLFW_MOUSE_BUTTON_LEFT && action==GLFW_PRESS && handlePreviewClick(mx, _winH - my)) return;

    auto lm = _uiManager.layout();
    bool inCanvas = (mx >= lm.canvasX() && mx < lm.canvasX()+lm.canvasW() && (lm.winH - my) >= lm.canvasY() && (lm.winH - my) <= lm.canvasY()+lm.canvasH());
    if (!inCanvas) return;

    Vec2 worldPos = screenToWorld(mx, my);
    _lastWorldPos = worldPos;
    bool isPress = (action==GLFW_PRESS);

    if (_terrainEdit && button==GLFW_MOUSE_BUTTON_LEFT){
        _leftDown = isPress;
        if (isPress && !_simRunner.isRunning()) terrainMouseDown(worldPos, mods);
        if (!isPress) _tdragging = false;
        return;
    }

    if (button==GLFW_MOUSE_BUTTON_LEFT){
        if (isPress){
            _leftDown = true;
            _draggingPart = false;
            _dragMode = DragMode::None;
            if (_simRunner.isRunning()) return;

            // Parent pick mode: a click on a part re-parents the selection;
            // anywhere else cancels. The press is consumed either way.
            if (!_pickParentSlot.empty()) {
                const int pid = _design.pickPart(worldPos, 0.12);
                const std::string slot = _pickParentSlot;
                _pickParentSlot.clear();
                if (pid != -1) setParent(slot, pid);
                _leftDown = false;
                return;
            }

            // The current selection gets first claim on the click: its resize/rotate
            // handles, then the item itself (so overlapping parts can't steal it).
            if (_tool==Tool::Select && !(mods & (GLFW_MOD_SHIFT|GLFW_MOD_CONTROL)) && _selType!=SelType::MultiPart) {
                int h = pickHandle(worldPos);
                if (h >= 0) { beginHandleDrag(h, worldPos); return; }
                if (hitSelected(worldPos)) { beginMoveDrag(worldPos); return; }
            }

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
                    _dragMode = DragMode::Move;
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
            if (_tool==Tool::Select && hitSelected(worldPos)) beginMoveDrag(worldPos);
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
                _leftDown=false; _draggingPart=false; _dragMode=DragMode::None;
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
            if (_dragMode==DragMode::Resize && _dragHandle>=kVertexHandleBase && _selType==SelType::Part)
                if (auto* p=_design.findPart(_selId)) p->normalizePolygon(); // keep it convex
            _leftDown=false; _draggingPart=false; _dragMode=DragMode::None;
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
        int rid = _design.pickRaySensor(worldPos, 0.3);
        if (rid!=-1){ select(SelType::RaySensor, rid); return; }
        int cid = _design.pickScanner(worldPos, 0.3);
        if (cid!=-1){ select(SelType::Scanner, cid); return; }
        if (!multiMod) select(SelType::None,-1);
    } else if (_tool==Tool::AddBox){
        int id = _design.addBox(worldPos, 0.6, 0.4, 1.0);
        select(SelType::Part, id); _tool=Tool::Select;
    } else if (_tool==Tool::AddCircle){
        int id = _design.addCircle(worldPos, 0.4, 0.8);
        select(SelType::Part, id); _tool=Tool::Select;
    } else if (_tool==Tool::AddCapsule){
        int id = _design.addCapsule(worldPos, 0.8, 0.22, 0.8);
        select(SelType::Part, id); _tool=Tool::Select;
    } else if (_tool==Tool::AddPolygon){
        int id = _design.addPolygon(worldPos, 5, 0.6, 1.0);
        select(SelType::Part, id); _tool=Tool::Select;
    } else if (_tool==Tool::AddJoint || _tool==Tool::AddPiston || _tool==Tool::AddWheel){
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
                if (auto* j = _design.findJoint(jid); j && a && b && _tool != Tool::AddJoint){
                    if (_tool == Tool::AddPiston){
                        // Slide along A -> B (in A's frame), +-0.15 m stroke.
                        Vec2 d = b->pos - a->pos;
                        j->type = DesignJoint::Type::Piston;
                        j->axisAngle = (d.length() > 1e-6 ? std::atan2(d.y, d.x) : -M_PI / 2) - a->angle;
                        j->limitEnabled = true;
                        j->lowerTranslation = -0.15; j->upperTranslation = 0.15;
                        j->maxForce = 100.0; j->maxMotorSpeed = 2.0;
                    } else {
                        // Suspension travels along world up; B spins freely.
                        j->type = DesignJoint::Type::Wheel;
                        j->axisAngle = M_PI / 2 - a->angle;
                        j->lowerTranslation = -0.1; j->upperTranslation = 0.1;
                        j->springHz = 5.0; j->springDamping = 0.7;
                        j->maxForce = 20.0; j->maxMotorSpeed = 15.0;
                    }
                }
                if (jid!=-1){ std::cout<<"Created joint "<<jid<<" between "<<_jointFirstBody<<" and "<<second<<"\n"; select(SelType::Joint, jid); }
            }
            _jointFirstBody=-1; _tool=Tool::Select;
        }
    } else if (_tool==Tool::AddThruster || _tool==Tool::AddJumpPad){
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid==-1) return;
        auto* part=_design.findPart(pid); if (!part) return;
        Vec2 local = toLocalSpace(worldPos - part->pos, part->angle);
        Vec2 dir(0,1);
        int tid = _design.addThruster(pid, local, dir);
        if (_tool==Tool::AddJumpPad)
            if (auto* t = _design.findThruster(tid)){
                // Nozzle points down in world space, so the kick goes up.
                t->localDirection = Vec2(0,-1).rotated(-part->angle);
                t->mode = DesignThruster::Mode::Impulse;
            }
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
    } else if (_tool==Tool::AddRaySensor){
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid==-1) return;
        auto* part=_design.findPart(pid); if (!part) return;
        Vec2 local = toLocalSpace(worldPos - part->pos, part->angle);
        int rid = _design.addRaySensor(pid, local);
        if (rid!=-1){ select(SelType::RaySensor, rid); std::cout<<"Added ray sensor "<<rid<<" to body "<<pid<<"\n"; }
        _tool=Tool::Select;
    } else if (_tool==Tool::AddScanner){
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid==-1) return;
        auto* part=_design.findPart(pid); if (!part) return;
        int cid = _design.addScanner(pid, toLocalSpace(worldPos - part->pos, part->angle));
        if (cid!=-1) select(SelType::Scanner, cid);
        _tool=Tool::Select;
    } else if (_tool==Tool::PlacePreset){
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid==-1) return;
        RobotDesign::Preset kind = RobotDesign::Preset::Tail;
        if (_presetId=="preset_wheels") kind = RobotDesign::Preset::WheelPair;
        else if (_presetId=="preset_piston_leg") kind = RobotDesign::Preset::PistonLeg;
        else if (_presetId=="preset_spring_foot") kind = RobotDesign::Preset::SpringFoot;
        int first = _design.insertPreset(kind, pid, worldPos);
        if (first!=-1) select(SelType::Part, first);
        _tool=Tool::Select;
    }
}

void Editor::onCursorPos(double x,double y){
    int w,h; glfwGetWindowSize(_renderer.window(), &w,&h); _winW=w; _winH=h;
    _uiManager.setWindowSize(w,h);
    if (_previewDragging){ updatePreviewDrag(x, _winH - y); return; }
    if (_uiManager.onCursorPos(x,y)) return;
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
    if (_terrainEdit && _leftDown && _tdragging && !_simRunner.isRunning()) { terrainMouseDrag(worldPos); return; }
    if (_dragSelecting && _leftDown) { _selectEndScreen = Vec2(x, y); return; }
    if (_leftDown && _draggingPart && !_simRunner.isRunning()) {
        if (_pendingMultiClickId != -1 && _selType == SelType::MultiPart) {
            double dx = worldPos.x - _dragStartWorld.x;
            double dy = worldPos.y - _dragStartWorld.y;
            if (std::sqrt(dx*dx+dy*dy) > 0.02) _hasDraggedMulti = true;
        }
        if (_dragMode==DragMode::Resize || _dragMode==DragMode::Rotate) {
            GLFWwindow* win = _renderer.window();
            bool shift = glfwGetKey(win, GLFW_KEY_LEFT_SHIFT)==GLFW_PRESS || glfwGetKey(win, GLFW_KEY_RIGHT_SHIFT)==GLFW_PRESS;
            updateHandleDrag(worldPos, shift);
        } else updateDrag(worldPos);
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
    } else if (_selType==SelType::RaySensor){
        auto* s=_design.findRaySensor(_selId); if (!s) return;
        auto* part=_design.findPart(s->body); if (!part) return;
        Vec2 newWorldPos = _dragStartPartPos + delta;
        s->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
    } else if (_selType==SelType::Scanner){
        auto* s=_design.findScanner(_selId); if (!s) return;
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
    // Clipboard / selection shortcuts (Cmd on macOS too); handled before the
    // single-letter tool keys so Ctrl+C doesn't also pick the circle tool.
    if (cmd && key==GLFW_KEY_C){ copySelection(); return; }
    if (cmd && key==GLFW_KEY_V){ pasteClipboard(true); return; }
    if (cmd && key==GLFW_KEY_D){ duplicateSelection(); return; }
    if (cmd && key==GLFW_KEY_A){ selectAll(); return; }
    if ((mods & GLFW_MOD_CONTROL) && key==GLFW_KEY_S){ showSaveDialog(); return; }
    if ((mods & GLFW_MOD_CONTROL) && key==GLFW_KEY_O){ requestLoad(); return; }
    if (key==GLFW_KEY_DELETE || key==GLFW_KEY_BACKSPACE){
        if (_uiManager.isEditingAny()) return;
        if (_terrainEdit) terrainDeleteSelected(); else deleteSelected();
        return;
    }
    if (key==GLFW_KEY_TAB && !_uiManager.isEditingAny()){ toggleTerrainEdit(); return; }
    if (key==GLFW_KEY_SPACE){
        toggleSimulation(); return;
    }
    if (key==GLFW_KEY_R){ if (_simRunner.isRunning()) resetSimulation(); return; }
    if (key==GLFW_KEY_ESCAPE){
        if (_uiManager.getOpenMenu()!=OpenMenu::None){ _uiManager.closeMenu(); return; }
        if (!_pickParentSlot.empty() || !_parentChooser.empty()){ _pickParentSlot.clear(); _parentChooser.clear(); return; }
        if (_selType==SelType::MultiPart) { clearMultiSelection(); select(SelType::None,-1); return; }
        select(SelType::None,-1); _tool=Tool::Select; _jointFirstBody=-1; return;
    }
    if (cmd) return; // no tool keys with Ctrl/Cmd held
    if (key==GLFW_KEY_V) { _tool=Tool::Select; }
    if (key==GLFW_KEY_B) { _tool=Tool::AddBox; }
    if (key==GLFW_KEY_C) { _tool=Tool::AddCircle; }
    if (key==GLFW_KEY_J) { _tool=Tool::AddJoint; _jointFirstBody=-1; }
    if (key==GLFW_KEY_T) { _tool=Tool::AddThruster; }
    if (key==GLFW_KEY_X) { _tool=Tool::AddSensor; }
    if (key==GLFW_KEY_Y) { _tool=Tool::AddRaySensor; }
    if (key==GLFW_KEY_H) { resetCamera(); }
    if (key==GLFW_KEY_P && action==GLFW_PRESS) { togglePreview(); }
    if (key==GLFW_KEY_L && action==GLFW_PRESS) { cyclePreviewMode(); }
}

void Editor::onChar(unsigned int cp){
    if (_uiManager.onChar(cp)) return;
}

// Rendering

void Editor::render(){
    if (_renderDirty){ _render.save(kRenderSettingsFile); _renderDirty = false; }
    if (_simRunner.isRunning()) _simRunner.step(_simRunner.config().timeStep);
    updateTrail();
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

    updateHover();
    _renderer.beginFrameWithCamera(left,right,bottom,top);
    _renderer.pushSubViewport((int)canvasX,(int)canvasY,(int)canvasW,(int)canvasH, left,right,bottom,top);
    renderWorld();
    _renderer.popSubViewport();
    renderPreview();
    _renderer.pushUI();
    renderPreviewChrome();
    _uiHoverType = SelType::None; _uiHoverId = -1;   // the properties panel re-reports it below
    _uiManager.render();
    drawDragLabel();
    _renderer.popUI();
    if (_shotCapture){
        saveScreenshot(_shotPath);
        _shotCapture = false;
        _shotPath.clear();
        glfwSetWindowShouldClose(_renderer.window(), GLFW_TRUE);
    }
    _renderer.endFrame();
}

// Unified draw helpers ----------------------------------------------------

// Shape-agnostic view of a Body or DesignPart for drawing.
namespace {
struct ShapeView {
    enum Kind { Box, Circle, Capsule, Polygon } kind;
    Vec2 pos; double angle, w, h, r;
    const std::vector<Vec2>* verts;
};
ShapeView viewOf(const Body& b) {
    ShapeView::Kind k = b.shape == Body::Box ? ShapeView::Box : b.shape == Body::Capsule ? ShapeView::Capsule
                      : (b.shape == Body::Polygon && b.verts.size() >= 3) ? ShapeView::Polygon : b.shape == Body::Polygon ? ShapeView::Box : ShapeView::Circle;
    return ShapeView{k, b.position, b.angle, b.width, b.height, b.radius, &b.verts};
}
ShapeView viewOf(const DesignPart& p) {
    ShapeView::Kind k = p.shape == DesignPart::Box ? ShapeView::Box : p.shape == DesignPart::Capsule ? ShapeView::Capsule
                      : (p.shape == DesignPart::Polygon && p.verts.size() >= 3) ? ShapeView::Polygon : p.shape == DesignPart::Polygon ? ShapeView::Box : ShapeView::Circle;
    return ShapeView{k, p.pos, p.angle, p.width, p.height, p.radius, &p.verts};
}
void fillShape(Renderer& R, const ShapeView& v, double r, double g, double b, double a) {
    switch (v.kind) {
    case ShapeView::Box: R.drawBox(v.pos, v.angle, v.w, v.h, r, g, b, a); break;
    case ShapeView::Circle: R.drawCircle(v.pos, v.r, r, g, b, a); break;
    case ShapeView::Capsule: R.drawCapsule(v.pos, v.angle, v.w, v.h, r, g, b, a); break;
    case ShapeView::Polygon: R.drawPolygon(v.pos, v.angle, *v.verts, r, g, b, a); break;
    }
}
void outlineShape(Renderer& R, const ShapeView& v, double r, double g, double b, double a, double t) {
    switch (v.kind) {
    case ShapeView::Box: R.drawBoxOutline(v.pos, v.angle, v.w, v.h, r, g, b, a, t); break;
    case ShapeView::Circle: R.drawCircleOutline(v.pos, v.r, r, g, b, a, t); break;
    case ShapeView::Capsule: R.drawCapsuleOutline(v.pos, v.angle, v.w, v.h, r, g, b, a, t); break;
    case ShapeView::Polygon: R.drawPolygonOutline(v.pos, v.angle, *v.verts, r, g, b, a, t); break;
    }
}
} // namespace

void Editor::drawBody(const Body& b, double r, double g, double bb, double a){
    fillShape(_renderer, viewOf(b), r, g, bb, a);
}
void Editor::drawBodyOutline(const Body& b, double r, double g, double bb, double a, double thickness){
    outlineShape(_renderer, viewOf(b), r, g, bb, a, thickness);
}
void Editor::drawDesignPart(const DesignPart& p, double r, double g, double bb, double a){
    fillShape(_renderer, viewOf(p), r, g, bb, a);
}
void Editor::drawDesignPartOutline(const DesignPart& p, double r, double g, double bb, double a, double thickness){
    outlineShape(_renderer, viewOf(p), r, g, bb, a, thickness);
}

void Editor::drawJoint(Vec2 anchorA, Vec2 anchorB, double r, double g, double bb, double a,
                       double thickness){
    _renderer.drawLine(anchorA, anchorB, r,g,bb,a,thickness);
}

void Editor::drawThruster(Vec2 pos, Vec2 dir, double force, bool selected, double alphaMul){
    Vec2 wDir = dir.normalized();
    // Actual thrust direction accounts for force sign (negative force = reverse thrust).
    Vec2 thrustDir = (force >= 0.0) ? wDir : -wDir;
    double magForce = std::fabs(force);
    // Draw the thruster flame when there's meaningful force. Renderer draws flame
    // opposite its direction arg, so pass -thrustDir to match the arrow below.
    double flameA = _render.alpha(RenderLayer::ThrusterFlames, 0.6) * alphaMul;
    if (magForce > 0.05 && flameA > 0.0){
        _renderer.drawThruster(pos, -thrustDir, magForce, _render.flameScale, flameA);
    }
    // Selected thrusters stay visible even when the layer is hidden.
    double a = selected ? 1.0 : _render.alpha(RenderLayer::Thrusters) * alphaMul;
    if (a <= 0.0) return;
    // Draw the thruster base + direction indicator (shared sim + editor style).
    double baseR = selected ? 0.12 : 0.09;
    double baseG = selected ? 1.0 : 0.9;
    double baseB = selected ? 0.4 : 0.35;
    _renderer.drawCircle(pos, baseR, baseG, baseB, 0.15, a);
    // Scale the direction arrow by force magnitude so stronger thrusters draw longer.
    double arrowLen = 0.45 * std::min(magForce / 0.5, 1.0) + 0.15;
    Vec2 tip = pos + thrustDir * arrowLen;
    _renderer.drawLine(pos, tip, selected ? 1.0 : 0.95, selected ? 0.4 : 0.32, 0.1, a,
                       selected ? 3 : 2);
    Vec2 side(-thrustDir.y, thrustDir.x);
    _renderer.drawLine(tip, tip - thrustDir * 0.14 + side * 0.07, 1, 0.5, 0.1, a, 2);
    _renderer.drawLine(tip, tip - thrustDir * 0.14 - side * 0.07, 1, 0.5, 0.1, a, 2);
}

void Editor::drawRobotSimDetails(const Robot& robot, double alphaMul){
    double ja = _render.alpha(RenderLayer::Joints) * alphaMul;
    if (ja > 0.0){
        for (uint32_t ji : robot.jointIndexList()){
            auto* j = robot.jointByIndex(ji);
            if (!j || !j->a || !j->b) continue;
            Vec2 wa = j->a->getWorldPoint(j->localAnchorA);
            if (j->broken){
                // Snapped joint: red X where it was attached.
                const double k = 0.09;
                _renderer.drawLine(wa + Vec2(-k,-k), wa + Vec2(k,k), 1.0,0.25,0.2, ja, 2.5);
                _renderer.drawLine(wa + Vec2(-k,k), wa + Vec2(k,-k), 1.0,0.25,0.2, ja, 2.5);
                continue;
            }
            if (j->type == Joint::Piston || j->type == Joint::Wheel){
                drawSliderJoint(wa, j->b->getWorldPoint(j->localAnchorB), j->a->angle + j->axisAngle,
                                j->type == Joint::Wheel, ja);
                if (j->type == Joint::Wheel){
                    // Spoke shows the wheel's rotation.
                    const Vec2 c = j->b->position;
                    const double r = j->b->shape == Body::Circle ? j->b->radius * 0.8 : 0.1;
                    _renderer.drawLine(c, c + Vec2(std::cos(j->b->angle), std::sin(j->b->angle)) * r, 0.15,0.15,0.18, ja, 2.0);
                }
                continue;
            }
            double lr=0.5, lg=0.5, lb=0.55, la=0.6;
            if (_render.jointMotorColor && j->maxMotorSpeed > 1e-9){
                signedColor(j->motorSpeed / j->maxMotorSpeed, lr, lg, lb);
                la = 0.9;
            }
            drawJoint(wa, j->b->getWorldPoint(j->localAnchorB), lr,lg,lb, la*ja, _render.jointThickness);
            if (_render.jointMotorColor) _renderer.drawCircle(wa, 0.08, lr,lg,lb, ja);
            else _renderer.drawCircle(wa, 0.08, 1.0,0.85,0.2, ja);
        }
    }
    for (uint32_t ti : robot.thrusterIndexList()){
        auto* t = robot.thrusterByIndex(ti);
        if (!t || !t->body) continue;
        drawThruster(t->body->getWorldPoint(t->localOffset), t->worldDirection(), t->force, false, alphaMul);
    }
    double sa = _render.alpha(RenderLayer::Sensors) * alphaMul;
    if (sa > 0.0){
        for (const Body* s : robot.sensorList()){
            if (s->touching) drawSensor(s->position, s->radius, 0.25,0.95,0.35, sa);
            else             drawSensor(s->position, s->radius, 0.50,0.52,0.58, sa);
        }
        // Sticky grips that are holding: bright ring around the gripping part.
        for (const Body* b : robot.grippingBodies())
            _renderer.drawCircleOutline(b->position, 0.18, 0.3,1.0,0.5, sa, 3.0);
    }
    if (robot.energyEnabled()){
        // Energy bar above the chest.
        if (const Body* c = robot.bodyById(robot.chestId())){
            const double w = 0.6, h = 0.06, f = std::clamp(robot.energyFraction(), 0.0, 1.0);
            const Vec2 p = c->position + Vec2(0, 0.55);
            _renderer.drawBox(p, 0, w, h, 0.12,0.12,0.15, 0.8*alphaMul);
            const double fr = f < 0.25 ? 1.0 : 0.3, fg = f < 0.25 ? 0.35 : 0.9;
            if (f > 0) _renderer.drawBox(p + Vec2(-(w - w*f)*0.5, 0), 0, w*f, h, fr,fg,0.3, 0.95*alphaMul);
        }
    }
}

// Piston / wheel: sleeve along the slide axis at A's anchor and a rod to B's
// anchor; wheels show the suspension as a zig-zag spring.
void Editor::drawSliderJoint(Vec2 anchorA, Vec2 anchorB, double axisWorldAngle, bool wheel, double a){
    const Vec2 dir(std::cos(axisWorldAngle), std::sin(axisWorldAngle));
    const Vec2 side(-dir.y, dir.x);
    if (wheel){
        const Vec2 d = anchorB - anchorA;
        const int n = 8;
        Vec2 prev = anchorA;
        for (int i = 1; i <= n; ++i){
            const double t = (double)i / n;
            const Vec2 p = anchorA + d * t + (i < n ? side * ((i % 2) ? 0.05 : -0.05) : Vec2(0,0));
            _renderer.drawLine(prev, p, 0.85,0.85,0.4, a, 1.5);
            prev = p;
        }
        _renderer.drawCircle(anchorB, 0.05, 0.85,0.85,0.4, a);
        return;
    }
    const double ang = std::atan2(dir.y, dir.x);
    const Vec2 mid = (anchorA + anchorB) * 0.5;
    const double len = std::max(0.08, (anchorB - anchorA).length());
    _renderer.drawBox(anchorA + dir * 0.0, ang, 0.22, 0.1, 0.45,0.5,0.6, 0.85*a);        // sleeve
    _renderer.drawBox(mid, ang, len, 0.045, 0.85,0.85,0.9, a);                          // rod
    _renderer.drawCircle(anchorB, 0.045, 0.95,0.8,0.3, a);
}

void Editor::drawRobotBodies(const Robot& robot, bool highlight, double alphaMul,
                             double fitNorm, int index, bool replayTint, bool dead){
    double a = _render.alpha(RenderLayer::Bodies) * alphaMul;
    if (a <= 0.0) return;
    for (uint32_t bid : robot.bodyIdList()){
        auto* b = robot.bodyById(bid);
        if (!b) continue;
        bool isChest = (bid == robot.chestId());
        double r, g, bb;
        switch (_render.colorMode){
            case RenderSettings::BodyColorMode::Fitness:
                heatColor(fitNorm, r, g, bb);
                if (!isChest){ r = r*0.75 + 0.1; g = g*0.75 + 0.1; bb = bb*0.75 + 0.1; }
                break;
            case RenderSettings::BodyColorMode::PerRobot:
                hsvToRgb(index * 0.618033988749895, isChest ? 0.75 : 0.45, isChest ? 1.0 : 0.80, r, g, bb);
                break;
            default:
                if (isChest){
                    if (replayTint){ r=0.35; g=0.85; bb=1.0; }
                    else if (highlight){ r=1.0; g=0.85; bb=0.25; }
                    else { r=0.6; g=0.5; bb=0.5; }
                } else { r=0.5; g=0.5; bb=0.55; }
                break;
        }
        if (dead && _render.deadTint){
            // Desaturate and push toward a dull red so dead robots read at a glance.
            double lum = 0.30*r + 0.59*g + 0.11*bb;
            r = lum*0.55 + 0.30; g = lum*0.45 + 0.08; bb = lum*0.45 + 0.08;
        }
        drawBody(*b, r, g, bb, a);
        if (_render.outlines){
            double orr = std::min(1.0, r*0.5 + 0.5), og = std::min(1.0, g*0.5 + 0.5), ob = std::min(1.0, bb*0.5 + 0.5);
            drawBodyOutline(*b, orr,og,ob, a, _render.outlineThickness);
        }
    }
}

void Editor::drawRobotOverlays(const Robot& robot, double alphaMul){
    if (_render.velocityVectors){
        if (auto* chest = robot.bodyById(robot.chestId())){
            Vec2 p = chest->position;
            Vec2 tip = p + chest->velocity * 0.2;
            Vec2 d = tip - p;
            double len = std::sqrt(d.x*d.x + d.y*d.y);
            double a = 0.9 * alphaMul;
            _renderer.drawLine(p, tip, 0.3,0.9,1.0, a, 2.0);
            if (len > 0.05){
                Vec2 u = d * (1.0/len), side(-u.y, u.x);
                double h = std::min(0.12, len*0.4);
                _renderer.drawLine(tip, tip - u*h + side*h*0.5, 0.3,0.9,1.0, a, 2.0);
                _renderer.drawLine(tip, tip - u*h - side*h*0.5, 0.3,0.9,1.0, a, 2.0);
            }
        }
    }
    if (_render.comMarkers){
        double m = 0; Vec2 c(0,0);
        for (uint32_t bid : robot.bodyIdList())
            if (auto* b = robot.bodyById(bid)){ c = c + b->position * b->mass; m += b->mass; }
        if (m > 1e-9){
            c = c * (1.0/m);
            double a = alphaMul, k = 0.14;
            _renderer.drawCircleOutline(c, k*0.7, 1.0,0.4,0.9, a, 1.5);
            _renderer.drawLine(c + Vec2(-k,0), c + Vec2(k,0), 1.0,0.4,0.9, a, 1.5);
            _renderer.drawLine(c + Vec2(0,-k), c + Vec2(0,k), 1.0,0.4,0.9, a, 1.5);
        }
    }
}

void Editor::updateTrail(){
    if (!_simRunner.isRunning() || !_render.leaderTrail){ _trail.clear(); _trailRobot = nullptr; return; }
    const Robot* lead = liveLeader();
    // Start over each generation and whenever the leader changes, so the trail
    // never jumps between robots.
    if (_simRunner.generation() != _trailGeneration || lead != _trailRobot){
        _trail.clear();
        _trailGeneration = _simRunner.generation();
        _trailRobot = lead;
    }
    if (!lead) return;
    if (auto* chest = lead->bodyById(lead->chestId())) _trail.push_back(chest->position);
    double dt = std::max(1e-4, _simRunner.config().timeStep);
    size_t maxN = (size_t)std::max(2.0, _render.trailSeconds / dt);
    while (_trail.size() > maxN) _trail.pop_front();
}

void Editor::drawRaySensorGizmo(const DesignRaySensor& s, bool selected, double alpha){
    auto* part = _design.findPart(s.body);
    if (!part || alpha <= 0.0) return;
    Vec2 origin = part->pos + s.localOffset.rotated(part->angle);
    for (int i = 0; i < s.count; ++i){
        double a = s.rayAngle(i, part->angle);
        Vec2 end = origin + Vec2(std::cos(a), std::sin(a)) * s.range;
        _renderer.drawLine(origin, end, 0.3, 0.85, 0.95, (selected ? 0.9 : 0.45) * alpha, selected ? 1.5 : 1.0);
        _renderer.drawCircle(end, 0.03, 0.3, 0.85, 0.95, (selected ? 0.9 : 0.5) * alpha);
    }
    _renderer.drawCircle(origin, 0.07, selected?1.0:0.3, selected?0.45:0.85, selected?0.2:0.95, alpha);
    _renderer.drawCircle(origin, 0.03, 0.1, 0.1, 0.12, alpha);
}

void Editor::drawScannerGizmo(const DesignScanner& s, bool selected, double alpha){
    auto* part = _design.findPart(s.body);
    if (!part || alpha <= 0.0) return;
    const Vec2 origin = part->pos + s.localOffset.rotated(part->angle);
    const double cr = selected ? 1.0 : 0.7, cg = selected ? 0.6 : 0.5, cb = 1.0;
    for (int k = 0; k < s.count; ++k){
        const double x = origin.x + s.startAhead + k * s.spacing;
        const Vec2 top(x, origin.y + s.range);
        for (double t = 0; t < 2.0 * s.range; t += 0.12)
            _renderer.drawLine(top - Vec2(0, t), top - Vec2(0, std::min(2.0 * s.range, t + 0.06)), cr,cg,cb, (selected ? 0.8 : 0.4) * alpha, 1.0);
        _renderer.drawLine(Vec2(x - 0.04, origin.y), Vec2(x + 0.04, origin.y), cr,cg,cb, alpha, 1.5);
    }
    _renderer.drawLine(origin, Vec2(origin.x + s.startAhead, origin.y), cr,cg,cb, 0.6 * alpha, 1.0);
    _renderer.drawBox(origin, 0, 0.12, 0.12, cr,cg,cb, alpha);
    _renderer.drawBox(origin, 0, 0.05, 0.05, 0.1,0.1,0.12, alpha);
}

void Editor::drawRobotRays(const Robot& robot, double alphaMul){
    double ra = _render.alpha(RenderLayer::VisionRays) * alphaMul;
    if (ra <= 0.0) return;
    // Terrain scanner probes: dotted columns ending at the ground they found.
    for (const auto& v : robot.scanVis()){
        const double dash = 0.06;
        const Vec2 d = v.to - v.from;
        const double len = d.length();
        if (len < 1e-6) continue;
        const Vec2 u = d * (1.0 / len);
        for (double t = 0; t < len; t += dash * 2) _renderer.drawLine(v.from + u*t, v.from + u*std::min(len, t+dash), 0.7,0.5,1.0, 0.45*ra, 1.0);
        if (v.hit) _renderer.drawBox(v.to, 0, 0.12, 0.025, 0.8,0.55,1.0, ra);
    }
    for (const auto& v : robot.rayVis()){
        // Colour by proximity: far/no hit = dim cyan, near = orange.
        double p = v.proximity;
        _renderer.drawLine(v.from, v.to, 0.3 + 0.7*p, 0.85 - 0.3*p, 0.95 - 0.75*p, (v.hit ? 0.85 : 0.3) * ra, 1.2);
        if (v.hit) _renderer.drawCircle(v.to, 0.04, 1.0, 0.55, 0.2, ra);
    }
}

void Editor::drawSensor(Vec2 pos, double radius, double r, double g, double bb, double a){
    _renderer.drawCircle(pos, radius, r,g,bb,a);
    _renderer.drawCircle(pos, 0.05, 0.15,0.15,0.18,a);
}

void Editor::renderWorld(){
    const TerrainDesign& terrain = activeTerrain();
    double groundA = _render.alpha(RenderLayer::Ground);
    _renderer.drawTerrain(terrain, _camY - _camHalfH, 0.22,0.25,0.30, groundA);
    auto lm = _uiManager.layout();
    double canvasW = lm.canvasW();
    double canvasH = lm.canvasH();
    double canvasAspect = canvasW/canvasH;
    double halfW = _camHalfH*canvasAspect;
    _renderer.drawGroundMarkers(terrain, _camX-halfW, _camX+halfW, _render.alpha(RenderLayer::GroundMarkers));

    if (_simRunner.isRunning()){
        const auto& pop = _simRunner.population();
        const Robot* best = liveLeader();

        auto dead = [&](int i){ return isRobotDead(pop[i]); };
        const bool hideDead = _render.deadMode == RenderSettings::DeadMode::Hide;
        // Candidates: hidden dead robots are dropped before the population mode
        // picks, so "Top N" means the top N still alive. The leader always shows.
        std::vector<int> cand;
        for (size_t i = 0; i < pop.size(); ++i)
            if (!hideDead || !dead((int)i) || &pop[i] == best) cand.push_back((int)i);

        // Which robots to draw, per the population mode.
        std::vector<int> shown;
        switch (_render.populationMode){
            case RenderSettings::PopulationMode::LeaderOnly:
                if (best) shown.push_back((int)(best - pop.data()));
                break;
            case RenderSettings::PopulationMode::TopN: {
                size_t n = std::min(cand.size(), (size_t)_render.topN);
                std::partial_sort(cand.begin(), cand.begin() + n, cand.end(),
                                  [&](int a, int b){ return pop[a].fitness() > pop[b].fitness(); });
                shown.assign(cand.begin(), cand.begin() + n);
                break;
            }
            default:
                shown = cand;
                break;
        }
        // Dead robots first, then living ghosts, leader last, so the leader draws on top.
        std::stable_partition(shown.begin(), shown.end(), [&](int i){ return dead(i); });
        if (best){
            int bi = (int)(best - pop.data());
            auto it = std::find(shown.begin(), shown.end(), bi);
            if (it != shown.end()){ shown.erase(it); shown.push_back(bi); }
        }

        double fMin = 1e300, fMax = -1e300;
        for (auto& r : pop){ fMin = std::min(fMin, r.fitness()); fMax = std::max(fMax, r.fitness()); }
        auto fitNorm = [&](const Robot& r){ return (fMax - fMin) > 1e-9 ? (r.fitness() - fMin) / (fMax - fMin) : 1.0; };
        auto alphaOf = [&](int i){
            if (&pop[i] == best) return 1.0;
            if (dead(i) && _render.deadMode == RenderSettings::DeadMode::Fade) return _render.deadOpacity;
            return _render.ghostOpacity;
        };
        auto showDetails = [&](int i){ return !(_render.deadHideDetails && dead(i)); };

        for (int i : shown) drawRobotBodies(pop[i], &pop[i] == best, alphaOf(i), fitNorm(pop[i]), i, false, dead(i));
        for (int i : shown) if (showDetails(i)) drawRobotSimDetails(pop[i], alphaOf(i));
        for (int i : shown) if (showDetails(i)) drawRobotOverlays(pop[i], alphaOf(i));
        if (best && !(_render.deadHideDetails && isRobotDead(*best))) drawRobotRays(*best, 1.0);

        if (_trail.size() >= 2){
            std::vector<Vec2> pts(_trail.begin(), _trail.end());
            _renderer.drawPolyline(pts, 1.0,0.85,0.25, 0.0, 0.9, 2.0);
        }
    } else {
        auto isSelectedPart=[&](int id){ if (_selType==SelType::Part && _selId==id) return true; if (_selType==SelType::MultiPart) return isPartMultiSelected(id); return false; };
        auto isSelectedJoint=[&](int id){ return _selType==SelType::Joint && _selId==id; };
        auto isSelectedThruster=[&](int id){ return _selType==SelType::Thruster && _selId==id; };
        auto isSelectedSensor=[&](int id){ return _selType==SelType::Sensor && _selId==id; };
        // Selected items always draw (full alpha) so hiding a layer never hides the selection.
        const double partA = _render.alpha(RenderLayer::Bodies);
        for (auto& p : _design.parts){
            bool sel = isSelectedPart(p.id);
            double a = sel ? 1.0 : partA;
            if (a <= 0.0) continue;
            double r=0.62,g=0.63,bb=0.68;
            if (sel){ r=1.0; g=0.92; bb=0.35; } else if (p.id==0){ r=0.75; g=0.65; bb=0.85; }
            drawDesignPart(p, r, g, bb, a);
            if (_render.outlines){
                double orr=std::min(1.0,r*0.5+0.5), og=std::min(1.0,g*0.5+0.5), ob=std::min(1.0,bb*0.5+0.5);
                drawDesignPartOutline(p, orr,og,ob, a, _render.outlineThickness);
            }
            _renderer.drawCircle(p.pos, 0.05, 0.15,0.15,0.18,a);
        }
        const double jointA = _render.alpha(RenderLayer::Joints);
        for (auto& j: _design.joints){
            bool sel = isSelectedJoint(j.id);
            double a = sel ? 1.0 : jointA;
            if (a <= 0.0) continue;
            auto* pa=_design.findPart(j.bodyA); auto* pb=_design.findPart(j.bodyB); if (!pa || !pb) continue;
            double lr=0.55,lg=0.58,lb=0.65; if (sel){ lr=1.0; lg=0.85; lb=0.2; }
            drawJoint(pa->pos, pb->pos, lr,lg,lb,0.7*a, sel ? std::max(3.0, _render.jointThickness) : _render.jointThickness);
            _renderer.drawCircle(j.anchor, sel?0.14:0.10, sel?1.0:0.85, sel?0.88:0.85, sel?0.15:0.25,a);
            _renderer.drawLine(j.anchor + Vec2(-0.08,-0.08), j.anchor + Vec2(0.08,0.08), 0.1,0.1,0.12,a,1);
            _renderer.drawLine(j.anchor + Vec2(-0.08,0.08), j.anchor + Vec2(0.08,-0.08), 0.1,0.1,0.12,a,1);
            if (j.type != DesignJoint::Type::Hinge){
                // Slide axis with stroke / travel ticks.
                const double ang = pa->angle + j.axisAngle;
                const Vec2 dir(std::cos(ang), std::sin(ang)), side(-dir.y, dir.x);
                const double lo = std::min(j.lowerTranslation, j.upperTranslation), hi = std::max(j.lowerTranslation, j.upperTranslation);
                const double cr = j.type == DesignJoint::Type::Wheel ? 0.85 : 0.4, cg = 0.85, cb = j.type == DesignJoint::Type::Wheel ? 0.4 : 1.0;
                _renderer.drawLine(j.anchor + dir*lo, j.anchor + dir*hi, cr,cg,cb, a, sel ? 3.0 : 2.0);
                for (double t : {lo, hi}) _renderer.drawLine(j.anchor + dir*t - side*0.06, j.anchor + dir*t + side*0.06, cr,cg,cb, a, 2.0);
                const Vec2 tip = j.anchor + dir*(hi + 0.12);
                _renderer.drawLine(j.anchor + dir*hi, tip, cr,cg,cb, a, 1.5);
                _renderer.drawLine(tip, tip - dir*0.06 + side*0.04, cr,cg,cb, a, 1.5);
                _renderer.drawLine(tip, tip - dir*0.06 - side*0.04, cr,cg,cb, a, 1.5);
            }
            if (j.breakForce > 0.0) _renderer.drawCircleOutline(j.anchor, 0.17, 1.0,0.35,0.25, 0.7*a, 1.0);
        }
        if ((_tool==Tool::AddJoint || _tool==Tool::AddPiston || _tool==Tool::AddWheel) && _jointFirstBody!=-1){
            auto* p=_design.findPart(_jointFirstBody);
            if (p){ _renderer.drawCircle(p->pos, p->boundRadius()*1.05, 0.2,1.0,0.4,0.6); _renderer.drawLine(p->pos, _lastWorldPos, 0.2,1.0,0.4,0.7,2.0); }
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
            const double ta = sel ? 1.0 : _render.alpha(RenderLayer::Thrusters);
            if (ta > 0.0 && t.gimbalRange > 0.0){
                // Gimbal range: arc around the thrust direction.
                const Vec2 thrust = wDir.normalized() * (t.maxForce >= 0 ? 1.0 : -1.0);
                const double base = std::atan2(thrust.y, thrust.x);
                std::vector<Vec2> arc;
                for (int k = 0; k <= 16; ++k){
                    const double aa = base - t.gimbalRange + 2.0 * t.gimbalRange * k / 16;
                    arc.push_back(wPos + Vec2(std::cos(aa), std::sin(aa)) * 0.35);
                }
                _renderer.drawPolyline(arc, 1.0,0.6,0.2, 0.8*ta, 0.8*ta, 1.5);
            }
            if (ta > 0.0 && t.mode == DesignThruster::Mode::Impulse){
                // Jump pad: double bar across the nozzle.
                const Vec2 d = wDir.normalized(), side(-d.y, d.x);
                for (double off : {0.05, 0.1})
                    _renderer.drawLine(wPos - d*off - side*0.1, wPos - d*off + side*0.1, 1.0,0.85,0.2, ta, 2.0);
            }
        }
        const double sensorA = _render.alpha(RenderLayer::Sensors);
        for (auto& s : _design.sensors){
            bool sel = isSelectedSensor(s.id);
            double a = sel ? 1.0 : sensorA;
            if (a <= 0.0) continue;
            auto* part=_design.findPart(s.body); if (!part) continue;
            double c=std::cos(part->angle), s2=std::sin(part->angle);
            Vec2 wOff(s.localOffset.x*c - s.localOffset.y*s2, s.localOffset.x*s2 + s.localOffset.y*c);
            Vec2 wPos = part->pos + wOff;
            drawSensor(wPos, s.radius, sel?1.0:0.9, sel?0.4:0.65, 0.2, a);
        }
        const double rayA = _render.alpha(RenderLayer::VisionRays);
        for (auto& rs : _design.raySensors){
            bool sel = _selType==SelType::RaySensor && _selId==rs.id;
            drawRaySensorGizmo(rs, sel, sel ? 1.0 : rayA);
        }
        for (auto& sc : _design.scanners){
            bool sel = _selType==SelType::Scanner && _selId==sc.id;
            drawScannerGizmo(sc, sel, sel ? 1.0 : rayA);
        }
        drawHoverHighlight();
        drawParentLinks();
        drawPartHandles();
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
        const double gridA = _render.alpha(RenderLayer::Grid);
        if (gridA > 0.0){
            double left2 = _camX - halfW; double right2 = _camX + halfW;
            double bottom2 = _camY - _camHalfH; double top2 = _camY + _camHalfH;
            double startX = std::floor(left2), endX = std::ceil(right2);
            for (double gx=startX; gx<=endX; gx+=1.0){ if (std::fabs(gx)<0.01) continue; _renderer.drawLine(Vec2(gx,bottom2), Vec2(gx,top2), 1,1,1,0.04*gridA,1); }
            double startY = std::floor(bottom2), endY = std::ceil(top2);
            for (double gy=startY; gy<=endY; gy+=1.0) _renderer.drawLine(Vec2(left2,gy), Vec2(right2,gy), 1,1,1,0.04*gridA,1);
            _renderer.drawLine(Vec2(0,bottom2), Vec2(0,top2), 0.9,0.3,0.3,0.25*gridA,1);
            _renderer.drawLine(Vec2(left2,0), Vec2(right2,0), 0.3,0.9,0.4,0.25*gridA,1);
        }
        if (_terrainEdit) drawTerrainEditOverlay();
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

// Smallest preview window (UI px), and the grab band around its border.
static constexpr double kPreviewMinW = 180.0, kPreviewMinH = 110.0, kPreviewGrab = 6.0;

UIRect Editor::previewRect() const {
    auto lm = _uiManager.layout();
    const double cx = lm.canvasX(), cy = lm.canvasY(), cw = lm.canvasW(), ch = lm.canvasH();
    if (_render.previewW <= 0) {
        // Default: bottom-right corner of the canvas.
        const double margin = 10.0;
        double w = cw * 0.32;
        double h = w * 0.62;
        double maxH = ch * 0.45;
        if (h > maxH){ h = maxH; w = h / 0.62; }
        return UIRect{ cx + cw - w - margin, cy + margin, w, h };
    }
    // User placement, stored relative to the canvas so it follows panel/window resizes.
    double w = std::clamp(_render.previewW * cw, std::min(kPreviewMinW, cw), cw);
    double h = std::clamp(_render.previewH * ch, std::min(kPreviewMinH, ch), ch);
    double x = std::clamp(cx + _render.previewX * cw, cx, cx + cw - w);
    double y = std::clamp(cy + _render.previewY * ch, cy, cy + ch - h);
    return UIRect{ x, y, w, h };
}

int Editor::previewEdgesAt(double mx, double uiY) const {
    if (!_previewDrawn) return 0;
    const UIRect& r = _previewRect;
    if (mx < r.x - kPreviewGrab || mx > r.x + r.w + kPreviewGrab || uiY < r.y - kPreviewGrab || uiY > r.y + r.h + kPreviewGrab) return 0;
    int e = 0;
    if (std::fabs(mx - r.x) <= kPreviewGrab) e |= EdgeL;
    else if (std::fabs(mx - (r.x + r.w)) <= kPreviewGrab) e |= EdgeR;
    if (std::fabs(uiY - r.y) <= kPreviewGrab) e |= EdgeB;
    else if (std::fabs(uiY - (r.y + r.h)) <= kPreviewGrab) e |= EdgeT;
    return e;
}

bool Editor::previewTitleAt(double mx, double uiY) const {
    if (!_previewDrawn) return false;
    const UIRect& r = _previewRect;
    const double titleH = std::max(18.0, _uiManager.layout().rowH());
    const UIRect title{ r.x, r.y + r.h - titleH, r.w, titleH };
    return title.contains(mx, uiY) && !_previewLiveTab.contains(mx, uiY) &&
           !_previewReplayTab.contains(mx, uiY) && !_previewCloseBtn.contains(mx, uiY);
}

void Editor::updatePreviewDrag(double mx, double uiY){
    auto lm = _uiManager.layout();
    const double cx = lm.canvasX(), cy = lm.canvasY(), cw = std::max(1.0, lm.canvasW()), ch = std::max(1.0, lm.canvasH());
    const double dx = mx - _previewDragStart.x, dy = uiY - _previewDragStart.y;
    const UIRect& r0 = _previewDragRect0;
    double x0 = r0.x, x1 = r0.x + r0.w, y0 = r0.y, y1 = r0.y + r0.h;
    const double minW = std::min(kPreviewMinW, cw), minH = std::min(kPreviewMinH, ch);
    if (_previewDragEdges == 0) {
        // Move, kept inside the canvas.
        const double nx = std::clamp(x0 + dx, cx, cx + cw - r0.w), ny = std::clamp(y0 + dy, cy, cy + ch - r0.h);
        x1 = nx + r0.w; y1 = ny + r0.h; x0 = nx; y0 = ny;
    } else {
        // Resize the grabbed edges; the opposite edges stay put.
        if (_previewDragEdges & EdgeL) x0 = std::clamp(x0 + dx, cx, x1 - minW);
        if (_previewDragEdges & EdgeR) x1 = std::clamp(x1 + dx, x0 + minW, cx + cw);
        if (_previewDragEdges & EdgeB) y0 = std::clamp(y0 + dy, cy, y1 - minH);
        if (_previewDragEdges & EdgeT) y1 = std::clamp(y1 + dy, y0 + minH, cy + ch);
    }
    _render.previewX = (x0 - cx) / cw; _render.previewY = (y0 - cy) / ch;
    _render.previewW = (x1 - x0) / cw; _render.previewH = (y1 - y0) / ch;
    _renderDirty = true;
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
    const TerrainDesign& terrain = activeTerrain();
    // Keep the ground in view: bottom edge at most ~0.9 m below the surface.
    const double cx = _previewCam.x;
    const double cy = std::max(_previewCam.y, terrain.heightAt(cx) + halfH - 0.9);
    const double left = cx - halfW, right = cx + halfW;
    const double bottom = cy - halfH, top = cy + halfH;

    _renderer.pushSubViewport((int)r.x, (int)r.y, (int)r.w, (int)viewH, left, right, bottom, top);
    _renderer.drawBox(Vec2(cx, cy), 0.0, halfW * 2.0, halfH * 2.0, 0.07, 0.08, 0.10, 1.0);
    _renderer.drawTerrain(terrain, bottom, 0.22,0.25,0.30, _render.alpha(RenderLayer::Ground));
    _renderer.drawGroundMarkers(terrain, left, right, _render.alpha(RenderLayer::GroundMarkers));

    if (robot){
        // Index only matters for the per-robot colour mode; the replay has none.
        const auto& pop = _simRunner.population();
        int index = (!replay && !pop.empty()) ? (int)(robot - pop.data()) : 0;
        bool isDead = isRobotDead(*robot);
        drawRobotBodies(*robot, true, 1.0, 1.0, index, replay, isDead);
        if (!(_render.deadHideDetails && isDead)){
            drawRobotSimDetails(*robot);
            drawRobotOverlays(*robot, 1.0);
            drawRobotRays(*robot, 1.0);
        }
    }
    _renderer.popSubViewport();
}

void Editor::renderPreviewChrome(){
    if (!_previewDrawn) return;
    auto lm = _uiManager.layout();
    {
        // Cursor: resize arrows on the border, move on the title bar.
        double cmx, cmy; glfwGetCursorPos(_renderer.window(), &cmx, &cmy);
        const double cuy = _winH - cmy;
        const int e = _previewDragging ? _previewDragEdges : previewEdgesAt(cmx, cuy);
        const bool overUI = uiModalOpen();
        if (!overUI && (e || _previewDragging || previewTitleAt(cmx, cuy))) {
            const bool h = e & (EdgeL | EdgeR), v = e & (EdgeB | EdgeT);
            const bool diagA = ((e & EdgeL) && (e & EdgeT)) || ((e & EdgeR) && (e & EdgeB)); // top-left / bottom-right
            _canvasCursor = !e ? GLFW_RESIZE_ALL_CURSOR
                          : (h && v) ? (diagA ? GLFW_RESIZE_NWSE_CURSOR : GLFW_RESIZE_NESW_CURSOR)
                          : h ? GLFW_RESIZE_EW_CURSOR : GLFW_RESIZE_NS_CURSOR;
        }
    }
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
    // Edges/corners resize; the title bar moves the window.
    const int edges = previewEdgesAt(mx, uiY);
    if (edges || previewTitleAt(mx, uiY)) {
        _previewDragging = true;
        _previewDragEdges = edges;
        _previewDragStart = Vec2(mx, uiY);
        _previewDragRect0 = _previewRect;
        return true;
    }
    // Swallow clicks inside the window so they don't hit the canvas beneath.
    return _previewRect.contains(mx, uiY);
}

void Editor::saveScreenshot(const std::string& path){
    int fbW=0, fbH=0;
    glfwGetFramebufferSize(_renderer.window(), &fbW, &fbH);
    std::vector<uint8_t> px((size_t)fbW*fbH*3), flipped(px.size());
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, fbW, fbH, GL_RGB, GL_UNSIGNED_BYTE, px.data());
    for (int y=0; y<fbH; ++y)
        std::copy(px.begin()+(size_t)y*fbW*3, px.begin()+(size_t)(y+1)*fbW*3, flipped.begin()+(size_t)(fbH-1-y)*fbW*3);
    if (writePngRgb(path, fbW, fbH, flipped)) std::cout<<"Saved screenshot "<<path<<"\n";
    else std::cerr<<"Failed to write screenshot "<<path<<"\n";
}

void Editor::run(){
    double last = glfwGetTime();
    int frame = 0;
    if (!_shotPath.empty() && _shotAutoRun) startSimulation();
    while (!glfwWindowShouldClose(_renderer.window())){
        glfwPollEvents();
        // A prompt-triggered action is abandoned once its dialogs are gone
        // (e.g. Save As cancelled, or the save failed).
        if (_pending != PendingAction::None && !_uiManager.isConfirmVisible() && !_uiManager.isDialogVisible())
            _pending = PendingAction::None;
        int w,h; glfwGetWindowSize(_renderer.window(), &w,&h);
        if (w!=_winW || h!=_winH){ _winW=w; _winH=h; _renderer.setSize(w,h); _uiManager.setWindowSize(w,h); _uiManager.updateUIScale(); updateProjection(); }
        if (!_shotPath.empty() && ++frame >= _shotFrames){
            _shotCapture = true;
        }
        render();
        double now = glfwGetTime(); double dt = now - last;
        if (dt < 0.016) {}
        last = now;
    }
}

} // namespace mech
