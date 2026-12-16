// Mouse, scroll and keyboard input for the editor canvas.
#include "editor/editor.h"
#include "editor/commands/actions.h"
#include <GLFW/glfw3.h>
#include <iostream>
#include <cmath>
#include <algorithm>

namespace mech {

void Editor::onMouseButton(int button, int action, int mods) {
    double mx, my;
    glfwGetCursorPos(_renderer.window(), &mx, &my);
    int w, h;
    glfwGetWindowSize(_renderer.window(), &w, &h);
    _winW = w;
    _winH = h;
    _uiManager.setWindowSize(w, h);

    if (_shell.onMouseButton(button, action, mx, _winH - my)) return;  // a game screen takes all input

    // Preview window drag ends wherever the mouse is released (even over a panel).
    if (_preview.isDragging() && button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_RELEASE) {
        _preview.endDrag();
        return;
    }
    if (action == GLFW_PRESS) _testDrive.cancelKeyCapture();  // a click anywhere ends "press a key"
    if (_uiManager.onMouseButton(button, action, mods, mx, my)) return;
    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS && _preview.handleClick(mx, _winH - my)) return;

    auto lm = _uiManager.layout();
    bool inCanvas = (mx >= lm.canvasX() && mx < lm.canvasX() + lm.canvasW() && (lm.winH - my) >= lm.canvasY() &&
                     (lm.winH - my) <= lm.canvasY() + lm.canvasH());
    if (!inCanvas) return;

    Vec2 worldPos = _terrainEditor.editMode() ? screenToCanvas(mx, my) : screenToWorld(mx, my);
    _lastWorldPos = worldPos;
    bool isPress = (action == GLFW_PRESS);

    // An attempt with waypoint assists: a click on the course places one (at the robots' depth).
    if (button == GLFW_MOUSE_BUTTON_LEFT && isPress && _testDrive.canvasClick(_mainActorXf.invert(screenToCanvas(mx, my))))
        return;

    if (_terrainEditor.editMode() && button == GLFW_MOUSE_BUTTON_LEFT) {
        _leftDown = isPress;
        if (isPress && !_simRunner.isRunning()) _terrainEditor.mouseDown(worldPos, mods);
        if (!isPress) _terrainEditor.mouseUp(worldPos);
        return;
    }
    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        if (isPress)
            canvasLeftPress(worldPos, mods, Vec2(mx, my));
        else
            canvasLeftRelease(worldPos);
    } else if (button == GLFW_MOUSE_BUTTON_RIGHT || button == GLFW_MOUSE_BUTTON_MIDDLE) {
        // Pan the view while held.
        _rightDown = isPress;
        if (isPress) {
            _panStartScreen = Vec2(mx, my);
            _panStartCamX = _cam.x;
            _panStartCamY = _cam.y;
        }
    }
}

// Left press on the canvas while editing the design. Claimants, first one wins: parent pick mode,
// the selection's handles, the selection itself (move drag), a multi-selection drag, then a plain
// click (select / place) which may start a marquee or a move drag of what it selected.
void Editor::canvasLeftPress(Vec2 worldPos, int mods, Vec2 mouseScreen) {
    _leftDown = true;
    _manip.draggingPart = false;
    _manip.dragMode = PartManipulator::DragMode::None;
    if (_simRunner.isRunning()) return;

    // Parent pick mode: a click on a part re-parents the selection;
    // anywhere else cancels. The press is consumed either way.
    if (!_tools.pickParentSlot.empty()) {
        const int pid = _doc.design.pickPart(worldPos, 0.12);
        const std::string slot = _tools.pickParentSlot;
        _tools.pickParentSlot.clear();
        if (pid != -1) _tools.setParent(slot, pid);
        _leftDown = false;
        return;
    }

    // The current selection gets first claim on the click: its resize/rotate
    // handles (a multi-selection's are on the box around it), then the item itself
    // (so overlapping parts can't steal it).
    if (_tools.tool == Tool::Select && !(mods & (GLFW_MOD_SHIFT | GLFW_MOD_CONTROL))) {
        int h = _manip.pickHandle(worldPos);
        if (h >= 0) {
            _manip.beginHandleDrag(h, worldPos);
            return;
        }
        if (_sel.type != SelType::MultiPart && _manip.hitSelected(worldPos)) {
            _manip.beginMoveDrag(worldPos);
            return;
        }
    }

    // A press on a part of a multi-selection drags them all; the selection changes on release.
    if (_tools.tool == Tool::Select && _sel.type == SelType::MultiPart &&
        _manip.beginMultiDrag(worldPos, (mods & (GLFW_MOD_CONTROL | GLFW_MOD_SHIFT)) != 0))
        return;

    bool wasEmptyClick = (_sel.type == SelType::None);
    handleCanvasClick(worldPos, mods);
    if (_tools.tool == Tool::Select && _sel.type == SelType::None && wasEmptyClick) {
        _dragSelecting = true;
        _selectStartScreen = mouseScreen;
        _selectEndScreen = mouseScreen;
    }
    if (_tools.tool == Tool::Select && _manip.hitSelected(worldPos)) _manip.beginMoveDrag(worldPos);
}

void Editor::canvasLeftRelease(Vec2 worldPos) {
    // Mouse up - handle pending multi-click collapse/toggle before other logic
    if (_manip.pendingMultiClickId != -1) {
        bool wasDrag = _manip.hasDraggedMulti;
        // Also consider world delta distance as fallback
        if (!wasDrag) {
            double dx = worldPos.x - _manip.dragStartWorld.x;
            double dy = worldPos.y - _manip.dragStartWorld.y;
            if (std::sqrt(dx * dx + dy * dy) > 0.02) wasDrag = true;
        }
        int pendingId = _manip.pendingMultiClickId;
        bool pendingCtrl = _manip.pendingCtrl;
        // Reset pending before select() which clears it
        _manip.pendingMultiClickId = -1;
        _manip.pendingCtrl = false;
        _manip.hasDraggedMulti = false;
        // End drag state
        if (_dragSelecting) {
            setSelectionFromMarquee(_selectStartScreen, _selectEndScreen);
            _dragSelecting = false;
        }
        _leftDown = false;
        _manip.draggingPart = false;
        _manip.dragMode = PartManipulator::DragMode::None;
        if (!wasDrag) {
            if (pendingCtrl) {
                toggleMultiSelected(pendingId);
            } else {
                select(SelType::Part, pendingId);
            }
            // Clean up stored drag starts already cleared via select if collapsed
            _manip.dragStartMultiPos.clear();
            _manip.dragStartJointAnchors.clear();
        }
        return;
    }
    if (_dragSelecting) {
        setSelectionFromMarquee(_selectStartScreen, _selectEndScreen);
        _dragSelecting = false;
    }
    if (_manip.dragMode == PartManipulator::DragMode::Resize &&
        _manip.dragHandle >= PartManipulator::kVertexHandleBase && _sel.type == SelType::Part)
        if (auto* p = _doc.design.findPart(_sel.id)) p->normalizePolygon();  // keep it convex
    _leftDown = false;
    _manip.draggingPart = false;
    _manip.dragMode = PartManipulator::DragMode::None;
}

// A canvas click that no drag claimed: the Select tool picks what is under the mouse (parts first,
// then joints and attachments); every other tool places its item.
void Editor::handleCanvasClick(Vec2 worldPos, int mods) {
    if (_tools.tool != Tool::Select) {
        _tools.applyTool(worldPos);
        return;
    }
    bool shift = (mods & GLFW_MOD_SHIFT);
    bool ctrl = (mods & GLFW_MOD_CONTROL);
    bool multiMod = shift || ctrl;
    int pid = _doc.design.pickPart(worldPos, 0.12);
    if (pid != -1) {
        if (multiMod) {
            if (_sel.type == SelType::MultiPart) {
                toggleMultiSelected(pid);
            } else if (_sel.type == SelType::Part && _sel.id == pid) {
                // toggling off single selection - clear
                select(SelType::None, -1);
            } else if (_sel.type == SelType::Part) {
                _sel.multiIds.clear();
                _sel.multiIds.push_back(_sel.id);
                _sel.multiIds.push_back(pid);
                _sel.type = SelType::MultiPart;
                _sel.id = -1;
            } else {
                _sel.multiIds.clear();
                _sel.multiIds.push_back(pid);
                if (_sel.multiIds.size() == 1) select(SelType::Part, pid);
            }
        } else
            select(SelType::Part, pid);
        return;
    }
    int jid = _doc.design.pickJoint(worldPos, 0.3);
    if (jid != -1) {
        select(SelType::Joint, jid);
        return;
    }
    int tid = _doc.design.pickThruster(worldPos, 0.35);
    if (tid != -1) {
        select(SelType::Thruster, tid);
        return;
    }
    int sid = _doc.design.pickSensor(worldPos, 0.35);
    if (sid != -1) {
        select(SelType::Sensor, sid);
        return;
    }
    int rid = _doc.design.pickRaySensor(worldPos, 0.3);
    if (rid != -1) {
        select(SelType::RaySensor, rid);
        return;
    }
    int cid = _doc.design.pickScanner(worldPos, 0.3);
    if (cid != -1) {
        select(SelType::Scanner, cid);
        return;
    }
    if (!multiMod) select(SelType::None, -1);
}

// Adds a part to the multi-selection or removes it; one part left collapses to a single selection.
void Editor::toggleMultiSelected(int partId) {
    auto it = std::find(_sel.multiIds.begin(), _sel.multiIds.end(), partId);
    if (it != _sel.multiIds.end())
        _sel.multiIds.erase(it);
    else
        _sel.multiIds.push_back(partId);
    if (_sel.multiIds.empty())
        select(SelType::None, -1);
    else if (_sel.multiIds.size() == 1)
        select(SelType::Part, _sel.multiIds[0]);
    else {
        _sel.type = SelType::MultiPart;
        _sel.id = -1;
    }
}

void Editor::onCursorPos(double x, double y) {
    int w, h;
    glfwGetWindowSize(_renderer.window(), &w, &h);
    _winW = w;
    _winH = h;
    _uiManager.setWindowSize(w, h);
    if (_shell.active()) return;
    if (_preview.isDragging()) {
        _preview.updateDrag(x, _winH - y);
        return;
    }
    if (_uiManager.onCursorPos(x, y)) return;
    Vec2 worldPos = _terrainEditor.editMode() ? screenToCanvas(x, y) : screenToWorld(x, y);
    _lastWorldPos = worldPos;

    if (_rightDown) {
        double dx = x - _panStartScreen.x;
        double dy = y - _panStartScreen.y;
        auto lm = _uiManager.layout();
        double canvasW = lm.canvasW();
        double canvasH = lm.canvasH();
        if (canvasW < 1) canvasW = 1;
        if (canvasH < 1) canvasH = 1;
        double canvasAspect = canvasW / canvasH;
        double halfW = _cam.halfH * canvasAspect;
        double worldPerPixelX = (halfW * 2) / canvasW;
        double worldPerPixelY = (_cam.halfH * 2) / canvasH;
        storyCamTouched();
        _cam.x = _panStartCamX - dx * worldPerPixelX;
        _cam.y = _panStartCamY + dy * worldPerPixelY;
        return;
    }
    if (_terrainEditor.editMode() && !_simRunner.isRunning()) {
        _terrainEditor.mouseMove(worldPos);  // drags, and the preview of what is being placed
        if (_leftDown && _terrainEditor.isDragging()) return;
    }
    if (_dragSelecting && _leftDown) {
        _selectEndScreen = Vec2(x, y);
        return;
    }
    if (_leftDown && _manip.draggingPart && !_simRunner.isRunning()) {
        if (_manip.pendingMultiClickId != -1 && _sel.type == SelType::MultiPart) {
            double dx = worldPos.x - _manip.dragStartWorld.x;
            double dy = worldPos.y - _manip.dragStartWorld.y;
            if (std::sqrt(dx * dx + dy * dy) > 0.02) _manip.hasDraggedMulti = true;
        }
        if (_manip.dragMode == PartManipulator::DragMode::Resize ||
            _manip.dragMode == PartManipulator::DragMode::Rotate) {
            GLFWwindow* win = _renderer.window();
            bool shift = glfwGetKey(win, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                         glfwGetKey(win, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
            _manip.updateHandleDrag(worldPos, shift);
        } else
            _manip.updateDrag(worldPos);
    }
}

void Editor::onScroll(double xoff, double yoff) {
    if (_shell.onScroll(yoff)) return;
    if (_uiManager.onScroll(xoff, yoff)) return;
    if (_uiManager.isDialogVisible()) return;
    storyCamTouched();
    double factor = (yoff > 0) ? 0.92 : 1.08;
    _cam.zoom(factor, 1.0, 30.0);
}

void Editor::onKey(int key, int scancode, int action, int mods) {
    (void)scancode;
    // Alt toggles move snapping: re-run the drag so it applies without moving the mouse.
    if ((key == GLFW_KEY_LEFT_ALT || key == GLFW_KEY_RIGHT_ALT) && action != GLFW_REPEAT && _leftDown &&
        _manip.draggingPart && _manip.dragMode == PartManipulator::DragMode::Move && !_simRunner.isRunning()) {
        _manip.updateDrag(_lastWorldPos);
        return;
    }
    if (action != GLFW_PRESS && action != GLFW_REPEAT) return;
    if (_shell.onKey(key, action)) return;  // a game screen takes all input
    if (_testDrive.onKeyCapture(key, action)) return;  // binding a test key: the next key is it
    if (_uiManager.onKey(key, scancode, action, mods)) return;
    if (_testDrive.onKey(key, action)) return;  // test drive: bound keys drive the robot

    const bool cmd = (mods & (GLFW_MOD_CONTROL | GLFW_MOD_SUPER)) != 0;
    if (cmd && key == GLFW_KEY_Z) {
        if (mods & GLFW_MOD_SHIFT)
            redo();
        else
            undo();
        return;
    }
    if (cmd && key == GLFW_KEY_Y) {
        redo();
        return;
    }
    if (key == GLFW_KEY_F2 && _sel.type == SelType::Part && !_simRunner.isRunning()) {
        if (auto* p = _doc.design.findPart(_sel.id)) beginEditField("partName", p->name, p->id, true);
        return;
    }
    // Terrain edit mode has its own clipboard, selection and placing keys.
    if (_terrainEditor.editMode() && !_uiManager.isEditingAny() && _uiManager.getOpenMenu() == OpenMenu::None &&
        _terrainEditor.onKey(key, mods))
        return;
    // Clipboard / selection shortcuts (Cmd on macOS too); handled before the
    // single-letter tool keys so Ctrl+C doesn't also pick the circle tool.
    if (cmd && key == GLFW_KEY_C) {
        _tools.copySelection();
        return;
    }
    if (cmd && key == GLFW_KEY_V) {
        _tools.pasteClipboard(true);
        return;
    }
    if (cmd && key == GLFW_KEY_D) {
        _tools.duplicateSelection();
        return;
    }
    if (cmd && key == GLFW_KEY_A) {
        _tools.selectAll();
        return;
    }
    // The level designer saves and opens levels; the workshop, robots.
    if ((mods & GLFW_MOD_CONTROL) && key == GLFW_KEY_S) {
        if (_terrainEditor.editMode())
            _uiManager.showTerrainSaveDialog();
        else
            _uiManager.showSaveDialog();
        return;
    }
    if ((mods & GLFW_MOD_CONTROL) && key == GLFW_KEY_O) {
        if (_terrainEditor.editMode())
            _uiManager.showTerrainLoadDialog();
        else
            requestLoad();
        return;
    }
    if (key == GLFW_KEY_DELETE || key == GLFW_KEY_BACKSPACE) {
        if (_uiManager.isEditingAny()) return;
        if (_terrainEditor.editMode())
            _terrainEditor.deleteSelected();
        else
            deleteSelected();
        return;
    }
    if (key == GLFW_KEY_TAB && !_uiManager.isEditingAny()) {
        _terrainEditor.toggleEditMode();
        return;
    }
    if ((key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER) && action == GLFW_PRESS && skipStoryCamera()) return;
    if (key == GLFW_KEY_SPACE) {
        toggleSimulation();
        return;
    }
    if (key == GLFW_KEY_F5 && action == GLFW_PRESS) {  // playtest the terrain's level / stop
        runAction(*this, "act:testAttempt");
        return;
    }
    if (key == GLFW_KEY_R) {
        if (_simRunner.isRunning()) resetSimulation();
        return;
    }
    if (key == GLFW_KEY_ESCAPE) {
        if (_uiManager.getOpenMenu() != OpenMenu::None) {
            _uiManager.closeMenu();
            return;
        }
        if (!_tools.pickParentSlot.empty() || !_tools.parentChooser.empty()) {
            _tools.pickParentSlot.clear();
            _tools.parentChooser.clear();
            return;
        }
        if (_slots.sessions().focused() && _simRunner.isRunning()) {
            _slots.backToDesign();
            return;
        }  // viewed session keeps training
        if (_sel.type == SelType::MultiPart) {
            clearMultiSelection();
            select(SelType::None, -1);
            return;
        }
        select(SelType::None, -1);
        _tools.tool = Tool::Select;
        _tools.jointFirstBody = -1;
        return;
    }
    if (cmd) return;  // no tool keys with Ctrl/Cmd held
    if (_terrainEditor.editMode()) {  // the level designer: none of the robot's tool keys
        if (key == GLFW_KEY_H) resetCamera();
        return;
    }
    if (key == GLFW_KEY_V) {
        _tools.tool = Tool::Select;
    }
    if (key == GLFW_KEY_B) {
        _tools.tool = Tool::AddBox;
    }
    if (key == GLFW_KEY_C) {
        _tools.tool = Tool::AddCircle;
    }
    if (key == GLFW_KEY_J) {
        _tools.tool = Tool::AddJoint;
        _tools.jointFirstBody = -1;
    }
    if (key == GLFW_KEY_T) {
        _tools.tool = Tool::AddThruster;
    }
    if (key == GLFW_KEY_X) {
        _tools.tool = Tool::AddSensor;
    }
    if (key == GLFW_KEY_Y) {
        _tools.tool = Tool::AddRaySensor;
    }
    if (key == GLFW_KEY_H) {
        resetCamera();
    }
    if (key == GLFW_KEY_K && action == GLFW_PRESS) {
        _slots.openSkillTrainer();
        return;
    }
    if (key == GLFW_KEY_P && action == GLFW_PRESS) {
        _preview.toggle();
    }
    if (key == GLFW_KEY_L && action == GLFW_PRESS) {
        _preview.cycleMode();
    }
}

void Editor::onChar(unsigned int cp) {
    if (_shell.active()) return;
    if (_uiManager.onChar(cp)) return;
}

}  // namespace mech
