#include "editor/editor.h"
#include "render/tileset.h"
#include "robot/robot_pack.h"
#include "util/profile.h"
#include "terrain/terrain_generator.h"
#include "training/slot_setup.h"
#include <filesystem>
#include <fstream>
#include <GLFW/glfw3.h>
#include <iostream>
#include <cmath>
#include <algorithm>

namespace mech {

Editor::Editor()
    : _slots(*this, _doc.design, _simRunner, _uiManager, _renderer, _sel, _training),
      _terrainEditor(*this, _renderer, _simRunner, _uiManager, _cam),
      _tools(*this, _doc.design, _renderer, _uiManager, _sel), _painter(_renderer, _render, _doc.design),
      _manip(*this, _doc.design, _renderer, _uiManager, _sel, _cam),
      _testDrive(*this, _doc.design, _simRunner, _uiManager),
      _preview(*this, _renderer, _simRunner, _uiManager, _render), _shell(*this, _renderer, _simRunner, _uiManager) {}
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
    self->_doc.refreshDirty();
    if (self->_doc.dirty) {
        glfwSetWindowShouldClose(w, GLFW_FALSE);
        self->_shell.open(GameShell::Screen::Workshop);  // the unsaved-changes prompt is the workshop's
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

    _doc.design.buildDefault();
    _doc.resetHistory();

    _cam.reset();

    _training.gravity = Vec2(0, _doc.design.gravity.y);
    _training.timeStep = 1.0 / 60.0;
    _training.generations = 30;  // the editor's default (0 = no limit)

    _uiManager.setRenderer(&_renderer);
    _uiManager.setEditor(this);
    _uiManager.libraryPanel().lockReason = [this](const std::string& id) { return _shell.partLockReason(id); };
    _uiManager.libraryPanel().advanced = &_render.advancedParts;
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

Renderer::ActorTransform Editor::designXf() const {
    // Same condition as the renderer's mid-walkway actors: 2.5D on, ground drawn, tileset terrain.
    if (!_render.depthEffects || _render.alpha(RenderLayer::Ground) <= 0.0 || !findTileset(activeTerrain().tileset))
        return Renderer::ActorTransform{};
    auto lm = _uiManager.layout();
    const double canvasW = std::max(1.0, lm.canvasW()), canvasH = std::max(1.0, lm.canvasH());
    const double halfW = _cam.halfH * canvasW / canvasH;
    return Renderer::actorTransformFor(_cam.x - halfW, _cam.x + halfW, _cam.y - _cam.halfH, _cam.y + _cam.halfH);
}

SceneTransform Editor::sceneXf(const SceneLayer& layer) const {
    auto lm = _uiManager.layout();
    const double canvasW = std::max(1.0, lm.canvasW()), canvasH = std::max(1.0, lm.canvasH());
    const double halfW = _cam.halfH * canvasW / canvasH;
    // The depth look is on exactly when the design is drawn mid-walkway.
    return Renderer::sceneTransformFor(layer, _cam.x - halfW, _cam.x + halfW, _cam.y - _cam.halfH, _cam.y + _cam.halfH,
                                       designXf().scale != 1.0);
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
    double halfW = _cam.halfH * canvasAspect;
    double left = _cam.x - halfW;
    double right = _cam.x + halfW;
    double bottom = _cam.y - _cam.halfH;
    double top = _cam.y + _cam.halfH;
    double px = sx - canvasX;
    double py = (_winH - sy) - canvasY;
    double nx = px / canvasW;
    double ny = py / canvasH;
    double wx = left + nx * (right - left);
    double wy = bottom + ny * (top - bottom);
    return Vec2(wx, wy);
}

double Editor::worldPerPixel() const {
    double h = _uiManager.layout().canvasH();
    if (h < 1) h = 1;
    return (_cam.halfH * 2.0) / h / designXf().scale;  // design units (drawn scaled in the 2.5D look)
}

Vec2 Editor::canvasToUi(Vec2 c) const {
    auto lm = _uiManager.layout();
    const double cw = std::max(1.0, lm.canvasW()), ch = std::max(1.0, lm.canvasH());
    const double halfW = _cam.halfH * cw / ch;
    return Vec2(lm.canvasX() + (c.x - (_cam.x - halfW)) / (2.0 * halfW) * cw,
                lm.canvasY() + (c.y - (_cam.y - _cam.halfH)) / (2.0 * _cam.halfH) * ch);
}

Vec2 Editor::designToUi(Vec2 p) const {
    return canvasToUi(designXf().apply(p));
}

void Editor::selectPartIds(const std::vector<int>& ids) {
    if (ids.empty()) return;
    if (ids.size() == 1) {
        select(SelType::Part, ids[0]);
        return;
    }
    select(SelType::None, -1);
    _sel.multiIds = ids;
    _sel.type = SelType::MultiPart;
    _sel.id = -1;
}

void Editor::select(SelType t, int id) {
    // Commit a pending property edit while it still targets the old selection.
    _uiManager.applyEditBuffer();
    _sel.type = t;
    _sel.id = id;
    if (t != SelType::MultiPart) {
        _sel.multiIds.clear();
        _manip.resetMultiDrag();
    }
    if (_uiManager.isEditingField()) _uiManager.cancelEdit();
    _tools.parentChooser.clear();
    _tools.pickParentSlot.clear();
}
void Editor::deleteSelected() {
    if (_simRunner.isRunning()) return;
    if (_sel.type == SelType::Part) {
        _doc.design.removePart(_sel.id);
        select(SelType::None, -1);
    } else if (_sel.type == SelType::Joint) {
        _doc.design.removeJoint(_sel.id);
        select(SelType::None, -1);
    } else if (_sel.type == SelType::Thruster) {
        _doc.design.removeThruster(_sel.id);
        select(SelType::None, -1);
    } else if (_sel.type == SelType::Sensor) {
        _doc.design.removeSensor(_sel.id);
        select(SelType::None, -1);
    } else if (_sel.type == SelType::RaySensor) {
        _doc.design.removeRaySensor(_sel.id);
        select(SelType::None, -1);
    } else if (_sel.type == SelType::Scanner) {
        _doc.design.removeScanner(_sel.id);
        select(SelType::None, -1);
    } else if (_sel.type == SelType::MultiPart) {
        deleteSelectedMulti();
    }
}
void Editor::deleteSelectedMulti() {
    if (_simRunner.isRunning() || _sel.multiIds.empty()) return;
    for (int id : _sel.multiIds) _doc.design.removePart(id);
    clearMultiSelection();
    select(SelType::None, -1);
}
void Editor::clearMultiSelection() {
    _sel.multiIds.clear();
    _manip.resetMultiDrag();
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
    std::vector<int> ids;
    for (auto& p : _doc.design.parts) {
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
        if (inside) ids.push_back(p.id);
    }
    if (!ids.empty())
        selectPartIds(ids);  // a single part becomes a plain selection (its own handles)
    else
        select(SelType::None, -1);
}

void Editor::newDesign() {
    _doc.design.clear();  // a blank canvas: build from the Parts Library
    _doc.design.name = "NewRobot";
    _doc.design.gravity = Vec2(0, -9.81);
    select(SelType::None, -1);
    _uiManager.setDesignUntitled();
    _doc.fileOnDisk.clear();
    _slots.markMainChampionSaved();
    _training.gravity = Vec2(0, _doc.design.gravity.y);
    _doc.resetHistory();
    _slots.resetTrainTarget();
}
void Editor::saveDesign(const std::string& filename) {
    _slots.storeSkillFitness();  // a skill's fitness being edited belongs to the design
    // The skills' networks belong to the design too: keep them next to it and
    // write any trained champion not saved yet (before the paths are stored).
    _slots.relocateSlotFiles(filename);
    _slots.saveSlotNetworks(filename);
    const DesignLinks links = currentLinks();
    if (_doc.design.saveToFile(filename, &links)) {
        std::cout << "Saved design to " << filename << "\n";
        _doc.fileOnDisk = filename;
        rememberRobot(filename);
        _doc.markSaved();
        runPending();  // e.g. "Save" chosen in the unsaved-changes prompt before Quit
    } else {
        std::cerr << "Failed to save " << filename << "\n";
    }
}
std::string Editor::rememberedRobot() const {
    if (!_rememberRobot) return "";
    std::ifstream f(profile::path("last_robot.txt"));
    std::string file;
    std::getline(f, file);
    return !file.empty() && std::ifstream(file).good() ? file : std::string();
}
void Editor::rememberRobot(const std::string& file) const {
    if (!_rememberRobot || file.empty()) return;
    std::error_code ec;
    const std::string abs = std::filesystem::absolute(file, ec).lexically_normal().generic_string();
    std::ofstream f(profile::path("last_robot.txt", true));
    f << (ec ? file : abs) << "\n";
}
void Editor::requestExportRobot() {
    _doc.refreshDirty();
    if (filename().empty() || _doc.dirty) {
        showToast("Save the design first (File > Save): the export packs the saved file and its networks");
        return;
    }
    _uiManager.showRobotExportDialog(robotPackStem(filename()) + kRobotPackExt);
}
void Editor::exportRobot(const std::string& fileIn) {
    // "name" / "name.json" -> "name.robot.json": the extension says what the file is.
    std::string file = fileIn;
    const std::string ext = kRobotPackExt;
    if (file.size() < ext.size() || file.compare(file.size() - ext.size(), ext.size(), ext) != 0) {
        if (file.size() > 5 && file.compare(file.size() - 5, 5, ".json") == 0) file.resize(file.size() - 5);
        file += ext;
    }
    RobotPack pack;
    std::string err;
    std::vector<std::string> notes;
    if (!packRobot(filename(), pack, &err, &notes) || !pack.saveToFile(file, &err)) {
        showToast("Could not export: " + err);
        return;
    }
    for (const std::string& n : notes) std::cout << "Export: " << n << "\n";
    showToast("Exported the robot and " + std::to_string(pack.files.size()) + " linked file" +
              (pack.files.size() == 1 ? "" : "s") + " as one file: " + file);
}
void Editor::loadDesign(const std::string& filenameIn, bool untitled, bool applyLinks) {
    // A robot pack (one shared file) becomes a design of the player's own first.
    std::string filename = filenameIn;
    if (isRobotPack(filename)) {
        RobotPack pack;
        std::string err;
        const std::string dir = profile::path("robots");
        if (pack.loadFromFile(filename, &err))
            filename = unpackRobot(pack, dir, freeRobotName(dir, robotPackStem(filenameIn)), &err);
        if (!err.empty() || filename.empty()) {
            showToast("Could not import the robot: " + err);
            return;
        }
        showToast("Imported into your robots: " + filename);
        untitled = false;
    }
    DesignLinks links;
    if (!_doc.design.loadFromFile(filename, &links)) {
        std::cerr << "Failed to load " << filename << "\n";
        return;
    }
    std::cout << "Loaded design from " << filename << (untitled ? " (untitled)" : "") << "\n";
    if (untitled)
        _uiManager.setDesignUntitled();
    else
        _uiManager.setDesignFilename(filename);
    _doc.fileOnDisk = untitled ? "" : filename;
    if (!untitled) rememberRobot(filename);
    _slots.markMainChampionSaved();  // the last design's champion is not this one's
    select(SelType::None, -1);
    _slots.deactivateSkillFitness(false);  // the previous design's skill fitness is not this one's
    _training.gravity = Vec2(0, _doc.design.gravity.y);
    _doc.resetHistory();
    // The embedded fitness function and training parameters are part of the design: always applied.
    if (!links.fitnessJson.empty()) {
        FitnessConfig fc;
        if (fc.fromJson(links.fitnessJson)) {
            _training.fitness = fc;
            std::cout << "Loaded fitness function from design\n";
        } else
            std::cerr << "Design's fitness function has an unknown term type, kept the current one\n";
    }
    if (!links.trainingJson.empty()) {
        EvolutionConfig cfg = _training;
        cfg.env.procedural = _terrainEditor.randomize();
        if (trainingParamsFromJson(links.trainingJson, cfg)) {
            copyTrainingParams(cfg, _training);
            _terrainEditor.setRandomize(cfg.env.procedural);
            std::cout << "Loaded training parameters from design\n";
        }
    }
    _slots.resetTrainTarget();
    if (!applyLinks) return;

    auto exists = [](const std::string& f) {
        if (std::ifstream(f).good()) return true;
        std::cerr << "Linked file " << f << " not found, skipped\n";
        return false;
    };
    if (!links.terrain.empty()) {
        if (exists(links.terrain)) _terrainEditor.load(links.terrain);
    } else if (!links.terrainGen.empty()) {
        GeneratorParams gp;
        std::string err;
        if (parseGeneratorSpec(links.terrainGen, gp, &err)) {
            _terrainEditor.terrain() = generateTerrain(gp);
            _terrainEditor.clearFilename();
            _terrainEditor.changed();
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
    l.fitnessJson = _slots.designFitness().toJson();
    EvolutionConfig cfg = _training;
    cfg.env.procedural = _terrainEditor.randomize();
    l.trainingJson = trainingParamsToJson(cfg);
    l.terrain = _terrainEditor.filename();
    if (_terrainEditor.filename().empty() && _terrainEditor.terrain().generator.enabled)
        l.terrainGen = formatGeneratorSpec(_terrainEditor.terrain().generator);
    return l;
}
void Editor::saveDesignToCurrentFile() {
    if (filename().empty())
        _uiManager.showSaveDialog();  // untitled: Save As
    else
        saveDesign(filename());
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
    _doc.checkpoint();
    std::string tj = _terrainEditor.terrain().toJson();
    if (_terrainEditor.history().current().empty())
        _terrainEditor.history().reset(tj);
    else
        _terrainEditor.history().checkpoint(tj);
}
void Editor::requestNew() {
    _doc.refreshDirty();
    if (!_doc.dirty) {
        newDesign();
        return;
    }
    _pending = PendingAction::New;
    _uiManager.showUnsavedPrompt("Save changes to " + displayFilename() + " before starting a new design?");
}
void Editor::requestLoad() {
    _doc.refreshDirty();
    if (!_doc.dirty) {
        _uiManager.showLoadDialog();
        return;
    }
    _pending = PendingAction::Load;
    _uiManager.showUnsavedPrompt("Save changes to " + displayFilename() + " before loading another design?");
}
void Editor::requestOpenDesign(const std::string& file) {
    _doc.refreshDirty();
    if (!_doc.dirty) {
        loadDesign(file);
        return;
    }
    _pending = PendingAction::Open;
    _pendingFile = file;
    _uiManager.showUnsavedPrompt("Save changes to " + displayFilename() + " before opening another robot?");
}
void Editor::requestQuit() {
    _doc.refreshDirty();
    if (!_doc.dirty) {
        quit();
        return;
    }
    _pending = PendingAction::Quit;
    _uiManager.showUnsavedPrompt("Save changes to " + displayFilename() + " before quitting?");
}
void Editor::resolveUnsavedPrompt(ConfirmDialog::Choice choice) {
    switch (choice) {
        case ConfirmDialog::Choice::Save: _uiManager.showSaveDialog(); break;  // pending runs after a successful save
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
        case PendingAction::Load: _uiManager.showLoadDialog(); break;
        case PendingAction::Open: loadDesign(_pendingFile); break;
        default: break;
    }
}

void Editor::restoreSnapshot(const std::string& json) {
    _doc.restore(json);
    _training.gravity = Vec2(0, _doc.design.gravity.y);
    _slots.refreshTrainTarget();
    _tools.jointFirstBody = -1;
    // Drop selections that no longer exist.
    if (_sel.type == SelType::MultiPart) {
        _sel.multiIds.erase(std::remove_if(_sel.multiIds.begin(), _sel.multiIds.end(),
                                           [&](int id) { return !_doc.design.findPart(id); }),
                            _sel.multiIds.end());
        if (_sel.multiIds.empty())
            select(SelType::None, -1);
        else if (_sel.multiIds.size() == 1)
            select(SelType::Part, _sel.multiIds[0]);
        return;
    }
    bool exists = true;
    switch (_sel.type) {
        case SelType::Part: exists = _doc.design.findPart(_sel.id) != nullptr; break;
        case SelType::Joint: exists = _doc.design.findJoint(_sel.id) != nullptr; break;
        case SelType::Thruster: exists = _doc.design.findThruster(_sel.id) != nullptr; break;
        case SelType::Sensor: exists = _doc.design.findSensor(_sel.id) != nullptr; break;
        case SelType::RaySensor: exists = _doc.design.findRaySensor(_sel.id) != nullptr; break;
        case SelType::Scanner: exists = _doc.design.findScanner(_sel.id) != nullptr; break;
        case SelType::Subsystem: exists = _doc.design.findSubsystem(_sel.id) != nullptr; break;
        default: break;
    }
    if (!exists) select(SelType::None, -1);
}
void Editor::undo() {
    if (_simRunner.isRunning()) return;
    _uiManager.applyEditBuffer();
    checkpoint();
    std::string json;
    if (_terrainEditor.editMode()) {
        if (_terrainEditor.history().undo(json)) _terrainEditor.restoreSnapshot(json);
        return;
    }
    if (_doc.history.undo(json)) restoreSnapshot(json);
}
void Editor::redo() {
    if (_simRunner.isRunning()) return;
    _uiManager.applyEditBuffer();
    checkpoint();
    std::string json;
    if (_terrainEditor.editMode()) {
        if (_terrainEditor.history().redo(json)) _terrainEditor.restoreSnapshot(json);
        return;
    }
    if (_doc.history.redo(json)) restoreSnapshot(json);
}

std::string Editor::filename() const {
    return _uiManager.getFilename();
}
std::string Editor::displayFilename() const {
    auto f = filename();
    return f.empty() ? "untitled" : f;
}

void Editor::saveFitness(const std::string& filename) {
    if (_training.fitness.saveToFile(filename))
        std::cout << "Saved fitness function to " << filename << "\n";
    else
        std::cerr << "Failed to save fitness function " << filename << "\n";
}
void Editor::loadFitness(const std::string& filename) {
    if (_training.fitness.loadFromFile(filename)) {
        _uiManager.setDialogPath(FileDialogPurpose::Fitness, filename);
        std::cout << "Loaded fitness function from " << filename << "\n";
    } else
        std::cerr << "Failed to load fitness function " << filename << " (missing file, or unknown term type)\n";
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
    const bool classic = _doc.design.classicController();
    const ControllerLayout L = trainTargetLayout(_doc.design, _slots.trainTarget());
    int needIn = classic ? std::max(4, _doc.design.inputCountNeeded()) : L.networkInputs();
    int needOut = classic ? std::max(1, _doc.design.outputCountNeeded()) : L.networkOutputs();
    if (info.inputs != needIn || info.outputs != needOut) {
        const std::string who =
            classic ? std::string("this design") : trainTargetLabel(_doc.design, _slots.trainTarget());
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
    if (!_simRunner.isRunning()) _slots.backToDesign();
    if (!_simRunner.hasSeedNetwork()) {
        std::cerr << "No network loaded (Simulate > Load Network...)\n";
        return;
    }
    _uiManager.applyEditBuffer();
    EvolutionConfig cfg = _slots.slotConfig(_slots.trainTarget());
    cfg.env.procedural = false;  // playback: the course as shown
    _simRunner.setTerrain(_slots.slotTerrain(_slots.trainTarget()));
    _simRunner.setTrainTarget(_slots.trainTarget());
    if (!_slots.fitMainRunToWorldBudget(cfg)) return;
    _simRunner.startPlayback(_doc.design, cfg, _simRunner.seedNetwork()->clone());
    if (!_simRunner.isRunning() && !_simRunner.lastError().empty()) showToast(_simRunner.lastError());
}
void Editor::clearNetwork() {
    if (!_simRunner.hasSeedNetwork()) return;
    _simRunner.clearSeedNetwork();
    _networkFile.clear();
    std::cout << "Cleared loaded network; Run starts from random networks.\n";
}

// Terrain > Mirror: flips the course direction (a generated terrain keeps
// being generated, with dir=left toggled).
void Editor::mirrorTerrain() {
    flipTerrainInPlace(_terrainEditor.terrain());
    _terrainEditor.changed();
    showToast(
        std::string("Terrain mirrored: the course now runs ") +
        (_terrainEditor.terrain().hasFinish() && _terrainEditor.terrain().finishX < _terrainEditor.terrain().spawnX
             ? "left"
             : "right"));
}

void Editor::setGravity(Vec2 g) {
    _doc.design.gravity = g;
    _training.gravity = Vec2(0, g.y);
    if (_simRunner.isRunning()) _simRunner.setGravity(g);
}
void Editor::resetCamera() {
    _cam.reset();
}
void Editor::zoomIn() {
    _cam.zoom(0.85, 1.0, 25.0);
}
void Editor::zoomOut() {
    _cam.zoom(1.18, 1.0, 25.0);
}

void Editor::startSimulation() {
    _slots.backToDesign();  // a viewed (stopped) session keeps its runner
    if (_simRunner.isRunning()) return;
    _slots.storeSkillFitness();
    // The train target's settings: the Train tab's unless the slot has its own
    // (Skills & Sessions), so a run here matches a background session of it.
    const EvolutionConfig cfg = _slots.slotConfig(_slots.trainTarget());
    _simRunner.setTerrain(_slots.slotTerrain(_slots.trainTarget()));
    _simRunner.setTrainTarget(_slots.trainTarget());
    if (!_slots.fitMainRunToWorldBudget(cfg)) return;
    _simRunner.startPopulation(_doc.design, cfg);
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
bool Editor::uiModalOpen() const {
    return (_uiManager.isEditingAny() && !_uiManager.isEditingField()) || _uiManager.getOpenMenu() != OpenMenu::None;
}

void Editor::run() {
    _shot.start(*this);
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
        }
        _shot.beforeFrame(*this);
        render();
    }
}

// ---------------------------------------------------------------------------
// Status message and cursor
// ---------------------------------------------------------------------------

void Editor::showToast(const std::string& msg) {
    _toast = msg;
    _toastTime = glfwGetTime();
}
std::string Editor::toast() const {
    return glfwGetTime() - _toastTime < 2.5 ? _toast : std::string();
}

Vec2 Editor::screenToWorldCursor() {
    double mx, my;
    glfwGetCursorPos(_renderer.window(), &mx, &my);
    return screenToWorld(mx, my);
}

}  // namespace mech
