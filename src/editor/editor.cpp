#include "editor/editor.h"
#include "render/tileset.h"
#include "terrain/terrain_generator.h"
#include <fstream>
#include <GLFW/glfw3.h>
#include <iostream>
#include <cmath>
#include <algorithm>

namespace mech {

Editor::Editor() = default;
Editor::~Editor() {
    shutdown();
}

void Editor::glfwMouseButtonCb(GLFWwindow* w, int button, int action, int mods) {
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (!self) return;
    self->onMouseButton(button, action, mods);
    self->checkpoint();
}
void Editor::glfwCursorPosCb(GLFWwindow* w, double x, double y) {
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (self) self->onCursorPos(x, y);
}
void Editor::glfwScrollCb(GLFWwindow* w, double xoff, double yoff) {
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (self) self->onScroll(xoff, yoff);
}
void Editor::glfwKeyCb(GLFWwindow* w, int key, int scancode, int action, int mods) {
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (!self) return;
    self->onKey(key, scancode, action, mods);
    self->checkpoint();
}
void Editor::glfwCharCb(GLFWwindow* w, unsigned int cp) {
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (self) self->onChar(cp);
}
void Editor::glfwWindowCloseCb(GLFWwindow* w) {
    auto* self = static_cast<Editor*>(glfwGetWindowUserPointer(w));
    if (!self) return;
    self->refreshDirty();
    if (self->_dirty) {
        glfwSetWindowShouldClose(w, GLFW_FALSE);
        self->requestQuit();
    }
}

bool Editor::init(int width, int height, const char* title) {
    _winW = width;
    _winH = height;
    if (!_renderer.init(width, height, title)) {
        std::cerr << "Editor: renderer init failed\n";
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

    _camX = 0;
    _camY = 1.2;
    _camHalfH = 7.0;
    updateProjection();

    _simParams.gravityY = _design.gravity.y;
    _simParams.timeStep = 1.0 / 60.0;

    _uiManager.setRenderer(&_renderer);
    _uiManager.setEditor(this);
    _uiManager.setWindowSize(_winW, _winH);
    _uiManager.updateUIScale();

    if (_render.load(RenderSettings::kDefaultFile))
        std::cout << "Loaded render settings from " << RenderSettings::kDefaultFile << "\n";

    std::cout << "Robot Editor initialized. Controls:\n";
    std::cout << "  Left click: select / place part\n";
    std::cout << "  Drag: move part or joint anchor\n";
    std::cout << "  Right drag: pan camera, Scroll: zoom\n";
    std::cout << "  Delete: remove selected\n";
    std::cout << "  SPACE: start/stop simulation, R: reset\n";
    std::cout << "  Ctrl+S / Ctrl+O: save/load dialog\n";
    std::cout << "  Ctrl+Z / Ctrl+Y (or Ctrl+Shift+Z): undo / redo\n";
    return true;
}

void Editor::shutdown() {
    if (_renderDirty) {
        _render.save(RenderSettings::kDefaultFile);
        _renderDirty = false;
    }
    if (_renderer.window()) {
        glfwSetWindowUserPointer(_renderer.window(), nullptr);
        _renderer.shutdown();
    }
}

void Editor::updateProjection() {
    double aspect = (_winH > 0) ? (double)_winW / (double)_winH : 1.0;
    double halfW = _camHalfH * aspect;
    _projLeft = _camX - halfW;
    _projRight = _camX + halfW;
    _projBottom = _camY - _camHalfH;
    _projTop = _camY + _camHalfH;
}

Renderer::ActorTransform Editor::designXf() const {
    // Same condition as the renderer's mid-walkway actors: 2.5D on, ground drawn, tileset terrain.
    if (!_render.depthEffects || _render.alpha(RenderLayer::Ground) <= 0.0 || !findTileset(activeTerrain().tileset))
        return Renderer::ActorTransform{};
    auto lm = _uiManager.layout();
    const double canvasW = std::max(1.0, lm.canvasW()), canvasH = std::max(1.0, lm.canvasH());
    const double halfW = _camHalfH * canvasW / canvasH;
    return Renderer::actorTransformFor(_camX - halfW, _camX + halfW, _camY - _camHalfH, _camY + _camHalfH);
}

Vec2 Editor::screenToWorld(double sx, double sy) const {
    return designXf().invert(screenToCanvas(sx, sy));
}

Vec2 Editor::screenToCanvas(double sx, double sy) const {
    auto lm = _uiManager.layout();
    double canvasX = lm.canvasX();
    double canvasY = lm.canvasY();
    double canvasW = lm.canvasW();
    double canvasH = lm.canvasH();
    if (canvasW < 1) canvasW = 1;
    if (canvasH < 1) canvasH = 1;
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
    double wx = left + nx * (right - left);
    double wy = bottom + ny * (top - bottom);
    return Vec2(wx, wy);
}

void Editor::select(SelType t, int id) {
    // Commit a pending property edit while it still targets the old selection.
    _uiManager.applyEditBuffer();
    _selType = t;
    _selId = id;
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
void Editor::deleteSelected() {
    if (_simRunner.isRunning()) return;
    if (_selType == SelType::Part) {
        _design.removePart(_selId);
        select(SelType::None, -1);
    } else if (_selType == SelType::Joint) {
        _design.removeJoint(_selId);
        select(SelType::None, -1);
    } else if (_selType == SelType::Thruster) {
        _design.removeThruster(_selId);
        select(SelType::None, -1);
    } else if (_selType == SelType::Sensor) {
        _design.removeSensor(_selId);
        select(SelType::None, -1);
    } else if (_selType == SelType::RaySensor) {
        _design.removeRaySensor(_selId);
        select(SelType::None, -1);
    } else if (_selType == SelType::Scanner) {
        _design.removeScanner(_selId);
        select(SelType::None, -1);
    } else if (_selType == SelType::MultiPart) {
        deleteSelectedMulti();
    }
}
void Editor::deleteSelectedMulti() {
    if (_simRunner.isRunning() || _multiSelectedIds.empty()) return;
    for (int id : _multiSelectedIds) _design.removePart(id);
    clearMultiSelection();
    select(SelType::None, -1);
}
bool Editor::isPartMultiSelected(int id) const {
    return std::find(_multiSelectedIds.begin(), _multiSelectedIds.end(), id) != _multiSelectedIds.end();
}
void Editor::clearMultiSelection() {
    _multiSelectedIds.clear();
    _dragStartMultiPos.clear();
    _dragStartJointAnchors.clear();
    _pendingMultiClickId = -1;
    _pendingCtrl = false;
    _hasDraggedMulti = false;
}
void Editor::setSelectionFromMarquee(Vec2 startScreen, Vec2 endScreen) {
    double x1 = std::min(startScreen.x, endScreen.x);
    double x2 = std::max(startScreen.x, endScreen.x);
    double y1 = std::min(startScreen.y, endScreen.y);
    double y2 = std::max(startScreen.y, endScreen.y);
    if (std::abs(x2 - x1) < 6 && std::abs(y2 - y1) < 6) return;
    Vec2 w1 = screenToWorld(x1, y1);
    Vec2 w2 = screenToWorld(x2, y2);
    double minX = std::min(w1.x, w2.x), maxX = std::max(w1.x, w2.x);
    double minY = std::min(w1.y, w2.y), maxY = std::max(w1.y, w2.y);
    _multiSelectedIds.clear();
    for (auto& p : _design.parts) {
        bool inside = false;
        if (p.shape == DesignPart::Box) {
            double hw = p.width * 0.5, hh = p.height * 0.5;
            double c = std::cos(p.angle), s = std::sin(p.angle);
            Vec2 corners[4] = {Vec2(-hw, -hh), Vec2(hw, -hh), Vec2(hw, hh), Vec2(-hw, hh)};
            for (auto& co : corners) {
                Vec2 wc(p.pos.x + co.x * c - co.y * s, p.pos.y + co.x * s + co.y * c);
                if (wc.x >= minX && wc.x <= maxX && wc.y >= minY && wc.y <= maxY) {
                    inside = true;
                    break;
                }
            }
            if (!inside && p.pos.x >= minX && p.pos.x <= maxX && p.pos.y >= minY && p.pos.y <= maxY) inside = true;
        } else {
            if (p.pos.x + p.radius >= minX && p.pos.x - p.radius <= maxX && p.pos.y + p.radius >= minY &&
                p.pos.y - p.radius <= maxY) {
                if (p.pos.x >= minX && p.pos.x <= maxX && p.pos.y >= minY && p.pos.y <= maxY)
                    inside = true;
                else {
                    double cx = std::clamp(p.pos.x, minX, maxX);
                    double cy = std::clamp(p.pos.y, minY, maxY);
                    double dx = p.pos.x - cx, dy = p.pos.y - cy;
                    if (std::sqrt(dx * dx + dy * dy) <= p.radius) inside = true;
                }
            }
        }
        if (inside) _multiSelectedIds.push_back(p.id);
    }
    if (!_multiSelectedIds.empty()) {
        _selType = SelType::MultiPart;
        _selId = -1;
    } else {
        select(SelType::None, -1);
    }
}
void Editor::handleMarqueeEnd() {
    setSelectionFromMarquee(_selectStartScreen, _selectEndScreen);
}

void Editor::newDesign() {
    _design.buildDefault();
    select(SelType::None, -1);
    _uiManager.setDesignUntitled();
    _designFileOnDisk.clear();
    _mainSavedVersion = _simRunner.championVersion();
    _simParams.gravityY = _design.gravity.y;
    resetHistory();
    resetTrainTarget();
}
void Editor::saveDesign(const std::string& filename) {
    storeSkillFitness();  // a skill's fitness being edited belongs to the design
    // The skills' networks belong to the design too: keep them next to it and
    // write any trained champion not saved yet (before the paths are stored).
    relocateSlotFiles(filename);
    saveSlotNetworks(filename);
    const DesignLinks links = currentLinks();
    if (_design.saveToFile(filename, &links)) {
        std::cout << "Saved design to " << filename << "\n";
        _designFileOnDisk = filename;
        _savedJson = _design.toJsonString();
        _history.checkpoint(_savedJson);
        _dirty = false;
        runPending();  // e.g. "Save" chosen in the unsaved-changes prompt before Quit
    } else {
        std::cerr << "Failed to save " << filename << "\n";
    }
}
void Editor::loadDesign(const std::string& filename, bool untitled, bool applyLinks) {
    DesignLinks links;
    if (!_design.loadFromFile(filename, &links)) {
        std::cerr << "Failed to load " << filename << "\n";
        return;
    }
    std::cout << "Loaded design from " << filename << (untitled ? " (untitled)" : "") << "\n";
    if (untitled)
        _uiManager.setDesignUntitled();
    else
        _uiManager.setDesignFilename(filename);
    _designFileOnDisk = untitled ? "" : filename;
    _mainSavedVersion = _simRunner.championVersion();  // the last design's champion is not this one's
    select(SelType::None, -1);
    deactivateSkillFitness(false);  // the previous design's skill fitness is not this one's
    _simParams.gravityY = _design.gravity.y;
    resetHistory();
    // The embedded fitness function and training parameters are part of the design: always applied.
    if (!links.fitnessJson.empty()) {
        FitnessConfig fc;
        if (fc.fromJson(links.fitnessJson)) {
            _simParams.fitness = fc;
            std::cout << "Loaded fitness function from design\n";
        } else
            std::cerr << "Design's fitness function has an unknown term type, kept the current one\n";
    }
    if (!links.trainingJson.empty()) {
        EvolutionConfig cfg = _simParams.toEvolutionConfig();
        cfg.population = _simParams.population;  // undo the ES even-population bump
        cfg.env.procedural = _terrainRandomize;
        if (trainingParamsFromJson(links.trainingJson, cfg)) {
            _simParams.setTraining(cfg);
            _terrainRandomize = cfg.env.procedural;
            std::cout << "Loaded training parameters from design\n";
        }
    }
    resetTrainTarget();
    if (!applyLinks) return;

    auto exists = [](const std::string& f) {
        if (std::ifstream(f).good()) return true;
        std::cerr << "Linked file " << f << " not found, skipped\n";
        return false;
    };
    if (!links.terrain.empty()) {
        if (exists(links.terrain)) loadTerrain(links.terrain);
    } else if (!links.terrainGen.empty()) {
        GeneratorParams gp;
        std::string err;
        if (parseGeneratorSpec(links.terrainGen, gp, &err)) {
            _terrain = generateTerrain(gp);
            _terrainFile.clear();
            terrainChanged();
        } else {
            std::cerr << "Bad linked terrain generator '" << links.terrainGen << "': " << err << "\n";
        }
    }
    // Last: the input/output count check needs the new design.
    if (!links.network.empty() && exists(links.network)) loadNetwork(links.network);
}
DesignLinks Editor::currentLinks() const {
    DesignLinks l;
    l.network = _networkFile;
    l.fitnessJson = designFitness().toJson();
    EvolutionConfig cfg = _simParams.toEvolutionConfig();
    cfg.population = _simParams.population;
    cfg.env.procedural = _terrainRandomize;
    l.trainingJson = trainingParamsToJson(cfg);
    l.terrain = _terrainFile;
    if (_terrainFile.empty() && _terrain.generator.enabled) l.terrainGen = formatGeneratorSpec(_terrain.generator);
    return l;
}
void Editor::saveDesignToCurrentFile() {
    if (getFilename().empty())
        showSaveDialog();  // untitled: Save As
    else
        saveDesign(getFilename());
}
void Editor::quit() {
    glfwSetWindowShouldClose(_renderer.window(), GLFW_TRUE);
}

// ---------------------------------------------------------------------------
// Unsaved changes + undo/redo
// ---------------------------------------------------------------------------

// Called after every mouse-button / key event. Skipped mid-gesture so a whole
// drag or a whole field edit becomes one undo step.
void Editor::checkpoint() {
    if (_simRunner.isRunning() || _uiManager.isEditingField()) return;
    if (glfwGetMouseButton(_renderer.window(), GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) return;
    std::string json = _design.toJsonString();
    _history.checkpoint(json);
    _dirty = (json != _savedJson);
    std::string tj = _terrain.toJson();
    if (_terrainHistory.current().empty())
        _terrainHistory.reset(tj);
    else
        _terrainHistory.checkpoint(tj);
}
void Editor::refreshDirty() {
    _dirty = (_design.toJsonString() != _savedJson);
}
void Editor::resetHistory() {
    _savedJson = _design.toJsonString();
    _history.reset(_savedJson);
    _dirty = false;
}

void Editor::requestNew() {
    refreshDirty();
    if (!_dirty) {
        newDesign();
        return;
    }
    _pending = PendingAction::New;
    _uiManager.showUnsavedPrompt("Save changes to " + displayFilename() + " before starting a new design?");
}
void Editor::requestLoad() {
    refreshDirty();
    if (!_dirty) {
        showLoadDialog();
        return;
    }
    _pending = PendingAction::Load;
    _uiManager.showUnsavedPrompt("Save changes to " + displayFilename() + " before loading another design?");
}
void Editor::requestQuit() {
    refreshDirty();
    if (!_dirty) {
        quit();
        return;
    }
    _pending = PendingAction::Quit;
    _uiManager.showUnsavedPrompt("Save changes to " + displayFilename() + " before quitting?");
}
void Editor::resolveUnsavedPrompt(ConfirmDialog::Choice choice) {
    switch (choice) {
        case ConfirmDialog::Choice::Save: showSaveDialog(); break;  // pending runs after a successful save
        case ConfirmDialog::Choice::Discard: runPending(); break;
        default: _pending = PendingAction::None; break;
    }
}
void Editor::runPending() {
    PendingAction a = _pending;
    _pending = PendingAction::None;
    switch (a) {
        case PendingAction::Quit: quit(); break;
        case PendingAction::New: newDesign(); break;
        case PendingAction::Load: showLoadDialog(); break;
        default: break;
    }
}

void Editor::restoreSnapshot(const std::string& json) {
    _design.fromJsonString(json);
    _history.replaceCurrent(_design.toJsonString());
    _simParams.gravityY = _design.gravity.y;
    refreshTrainTarget();
    _dirty = (_history.current() != _savedJson);
    _jointFirstBody = -1;
    // Drop selections that no longer exist.
    if (_selType == SelType::MultiPart) {
        _multiSelectedIds.erase(std::remove_if(_multiSelectedIds.begin(), _multiSelectedIds.end(),
                                               [&](int id) { return !_design.findPart(id); }),
                                _multiSelectedIds.end());
        if (_multiSelectedIds.empty())
            select(SelType::None, -1);
        else if (_multiSelectedIds.size() == 1)
            select(SelType::Part, _multiSelectedIds[0]);
        return;
    }
    bool exists = true;
    switch (_selType) {
        case SelType::Part: exists = _design.findPart(_selId) != nullptr; break;
        case SelType::Joint: exists = _design.findJoint(_selId) != nullptr; break;
        case SelType::Thruster: exists = _design.findThruster(_selId) != nullptr; break;
        case SelType::Sensor: exists = _design.findSensor(_selId) != nullptr; break;
        case SelType::RaySensor: exists = _design.findRaySensor(_selId) != nullptr; break;
        case SelType::Scanner: exists = _design.findScanner(_selId) != nullptr; break;
        case SelType::Subsystem: exists = _design.findSubsystem(_selId) != nullptr; break;
        default: break;
    }
    if (!exists) select(SelType::None, -1);
}
void Editor::undo() {
    if (_simRunner.isRunning()) return;
    _uiManager.applyEditBuffer();
    checkpoint();
    std::string json;
    if (_terrainEdit) {
        if (_terrainHistory.undo(json)) restoreTerrainSnapshot(json);
        return;
    }
    if (_history.undo(json)) restoreSnapshot(json);
}
void Editor::redo() {
    if (_simRunner.isRunning()) return;
    _uiManager.applyEditBuffer();
    checkpoint();
    std::string json;
    if (_terrainEdit) {
        if (_terrainHistory.redo(json)) restoreTerrainSnapshot(json);
        return;
    }
    if (_history.redo(json)) restoreSnapshot(json);
}

void Editor::showSaveDialog() {
    _uiManager.showSaveDialog();
}
void Editor::showLoadDialog() {
    _uiManager.showLoadDialog();
}
std::string Editor::getFilename() const {
    return _uiManager.getFilename();
}
std::string Editor::displayFilename() const {
    auto f = getFilename();
    return f.empty() ? "untitled" : f;
}

void Editor::showFitnessEditor() {
    _uiManager.showFitnessEditor();
}
void Editor::showFitnessSaveDialog() {
    _uiManager.showFitnessSaveDialog();
}
void Editor::showFitnessLoadDialog() {
    _uiManager.showFitnessLoadDialog();
}
void Editor::saveFitness(const std::string& filename) {
    if (_simParams.fitness.saveToFile(filename))
        std::cout << "Saved fitness function to " << filename << "\n";
    else
        std::cerr << "Failed to save fitness function " << filename << "\n";
}
void Editor::loadFitness(const std::string& filename) {
    if (_simParams.fitness.loadFromFile(filename)) {
        _uiManager.setDialogPath(FileDialogPurpose::Fitness, filename);
        std::cout << "Loaded fitness function from " << filename << "\n";
    } else
        std::cerr << "Failed to load fitness function " << filename << " (missing file, or unknown term type)\n";
}

void Editor::showNetworkSaveDialog() {
    _uiManager.showNetworkSaveDialog();
}
void Editor::showNetworkLoadDialog() {
    _uiManager.showNetworkLoadDialog();
}
void Editor::saveNetwork(const std::string& filename) {
    std::string err;
    if (_simRunner.saveChampion(filename, &err)) {
        _networkFile = filename;
        std::cout << "Saved best network (fitness " << _simRunner.championFitness() << ") to " << filename << "\n";
    } else
        std::cerr << "Failed to save network: " << err << "\n";
}
void Editor::loadNetwork(const std::string& filename) {
    std::string err;
    NetworkFileInfo info;
    auto net = mech::loadNetwork(filename, &info, &err);
    if (!net) {
        std::cerr << "Failed to load network: " << err << "\n";
        return;
    }
    // Designs with controllers: the network seeds / plays the train target.
    const bool classic = _design.classicController();
    const ControllerLayout L = trainTargetLayout(_design, _trainTarget);
    int needIn = classic ? std::max(4, _design.inputCountNeeded()) : L.networkInputs();
    int needOut = classic ? std::max(1, _design.outputCountNeeded()) : L.networkOutputs();
    if (info.inputs != needIn || info.outputs != needOut) {
        const std::string who = classic ? std::string("this design") : trainTargetLabel(_design, _trainTarget);
        std::cerr << "Network " << filename << " has " << info.inputs << " inputs/" << info.outputs << " outputs, but "
                  << who << " needs " << needIn << "/" << needOut << " (sensors/motors differ)\n";
        showToast("Network does not fit " + who);
        return;
    }
    _simRunner.setSeedNetwork(std::move(net), info);
    _networkFile = filename;
    _uiManager.setDialogPath(FileDialogPurpose::Network, filename);
    std::cout << "Loaded " << strategyName(info.strategy) << " network from " << filename << " (fitness "
              << info.fitness << "). Run seeds from it; Watch plays it.\n";
}
void Editor::watchNetwork() {
    if (!_simRunner.isRunning()) backToDesign();
    if (!_simRunner.hasSeedNetwork()) {
        std::cerr << "No network loaded (Simulate > Load Network...)\n";
        return;
    }
    _uiManager.applyEditBuffer();
    EvolutionConfig cfg = slotConfig(_trainTarget);
    cfg.env.procedural = false;  // playback: the course as shown
    _simRunner.setTerrain(slotTerrain(_trainTarget));
    _simRunner.setTrainTarget(_trainTarget);
    if (!fitMainRunToWorldBudget(cfg)) return;
    _simRunner.startPlayback(_design, cfg, _simRunner.seedNetwork()->clone());
    if (!_simRunner.isRunning() && !_simRunner.lastError().empty()) showToast(_simRunner.lastError());
}
void Editor::clearNetwork() {
    if (!_simRunner.hasSeedNetwork()) return;
    _simRunner.clearSeedNetwork();
    _networkFile.clear();
    std::cout << "Cleared loaded network; Run starts from random networks.\n";
}

void Editor::setTool(Tool t) {
    _tool = t;
    if (t != Tool::AddJoint) _jointFirstBody = -1;
    if (t == Tool::AddJoint) _jointFirstBody = -1;
}
void Editor::setGravity(Vec2 g) {
    _design.gravity = g;
    _simParams.gravityY = g.y;
    if (_simRunner.isRunning()) _simRunner.setGravity(g);
}
void Editor::resetCamera() {
    _camX = 0;
    _camY = 1.2;
    _camHalfH = 7;
    updateProjection();
}
void Editor::zoomIn() {
    _camHalfH *= 0.85;
    if (_camHalfH < 1) _camHalfH = 1;
    updateProjection();
}
void Editor::zoomOut() {
    _camHalfH *= 1.18;
    if (_camHalfH > 25) _camHalfH = 25;
    updateProjection();
}

void Editor::startSimulation() {
    backToDesign();  // a viewed (stopped) session keeps its runner
    if (_simRunner.isRunning()) return;
    storeSkillFitness();
    // The train target's settings: the Train tab's unless the slot has its own
    // (Skills & Sessions), so a run here matches a background session of it.
    const EvolutionConfig cfg = slotConfig(_trainTarget);
    _simRunner.setTerrain(slotTerrain(_trainTarget));
    _simRunner.setTrainTarget(_trainTarget);
    if (!fitMainRunToWorldBudget(cfg)) return;
    _simRunner.startPopulation(_design, cfg);
    if (!_simRunner.isRunning() && !_simRunner.lastError().empty()) showToast(_simRunner.lastError());
}
void Editor::stopSimulation() {
    _simRunner.stop();
}
void Editor::resetSimulation() {
    _simRunner.reset();
}
void Editor::toggleSimulation() {
    if (_simRunner.isRunning())
        stopSimulation();
    else
        startSimulation();
}

void Editor::beginEditField(const std::string& fieldName, const std::string& currentValue, int partId, bool selectAll) {
    _uiManager.applyEditBuffer();
    _uiManager.beginEditField(fieldName, currentValue, partId, selectAll);
}
bool Editor::isEditingField() const {
    return _uiManager.isEditingField();
}
bool Editor::uiModalOpen() const {
    return (_uiManager.isEditingAny() && !_uiManager.isEditingField()) || _uiManager.getOpenMenu() != OpenMenu::None;
}
std::string Editor::getEditFieldName() const {
    return _uiManager.getEditFieldName();
}
TextEdit* Editor::fieldEdit() {
    return &_uiManager.fieldEdit();
}
int Editor::getEditPartId() const {
    return _uiManager.getEditPartId();
}

void Editor::run() {
    double last = glfwGetTime();
    int frame = 0;
    if (!debugTestKeys.empty())
        startTestDrive();
    else if (!_shotPath.empty() && _shotAutoRun)
        startSimulation();
    size_t debugKeyNext = 0;
    if (debugSessions > 0) {
        int n = 0;
        for (const TrainTarget& t : allTrainTargets(_design)) {
            if (n >= debugSessions) break;
            if (t.role == TrainTarget::Role::Master) continue;  // skills first
            if (TrainingSession* s = startSession(t, false)) {
                s->setAutoSave(true);
                ++n;
            }
        }
    }
    if (!debugSkills.empty()) openSkillTrainer(debugSkills == "-" ? "" : debugSkills);
    bool debugViewPending = debugViewSession > 0;
    while (!glfwWindowShouldClose(_renderer.window())) {
        glfwPollEvents();
        // A prompt-triggered action is abandoned once its dialogs are gone
        // (e.g. Save As cancelled, or the save failed).
        if (_pending != PendingAction::None && !_uiManager.isConfirmVisible() && !_uiManager.isDialogVisible())
            _pending = PendingAction::None;
        int w, h;
        glfwGetWindowSize(_renderer.window(), &w, &h);
        if (w != _winW || h != _winH) {
            _winW = w;
            _winH = h;
            _renderer.setSize(w, h);
            _uiManager.setWindowSize(w, h);
            _uiManager.updateUIScale();
            updateProjection();
        }
        if (!_shotPath.empty() && ++frame >= _shotFrames) {
            _shotCapture = true;
        }
        // View a session once it has run a few generations (screenshots).
        if (debugViewPending && frame > _shotFrames / 2) {
            viewSession(debugViewSession);
            debugViewPending = false;
        }
        // Test-drive key presses, evenly spaced over the screenshot frames.
        if (debugKeyNext < debugTestKeys.size() &&
            frame >= (int)((debugKeyNext + 1) * _shotFrames / (debugTestKeys.size() + 1))) {
            const int key = debugTestKeys[debugKeyNext++];
            _debugDown.push_back(key);
            testDriveKey(key, GLFW_PRESS);
        }
        render();
        double now = glfwGetTime();
        double dt = now - last;
        if (dt < 0.016) {}
        last = now;
    }
}

}  // namespace mech
