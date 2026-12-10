// Mouse, scroll and keyboard input for the editor canvas.
#include "editor/editor.h"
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

    // Preview window drag ends wherever the mouse is released (even over a panel).
    if (_previewDragging && button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_RELEASE) {
        _previewDragging = false;
        return;
    }
    if (action == GLFW_PRESS) cancelTestKeyCapture();  // a click anywhere ends "press a key"
    if (_uiManager.onMouseButton(button, action, mods, mx, my)) return;
    if (button == GLFW_MOUSE_BUTTON_LEFT && action == GLFW_PRESS && handlePreviewClick(mx, _winH - my)) return;

    auto lm = _uiManager.layout();
    bool inCanvas = (mx >= lm.canvasX() && mx < lm.canvasX() + lm.canvasW() && (lm.winH - my) >= lm.canvasY() &&
                     (lm.winH - my) <= lm.canvasY() + lm.canvasH());
    if (!inCanvas) return;

    Vec2 worldPos = _terrainEdit ? screenToCanvas(mx, my) : screenToWorld(mx, my);
    _lastWorldPos = worldPos;
    bool isPress = (action == GLFW_PRESS);

    if (_terrainEdit && button == GLFW_MOUSE_BUTTON_LEFT) {
        _leftDown = isPress;
        if (isPress && !_simRunner.isRunning()) terrainMouseDown(worldPos, mods);
        if (!isPress) _tdragging = false;
        return;
    }

    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        if (isPress) {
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
            if (_tool == Tool::Select && !(mods & (GLFW_MOD_SHIFT | GLFW_MOD_CONTROL)) &&
                _selType != SelType::MultiPart) {
                int h = pickHandle(worldPos);
                if (h >= 0) {
                    beginHandleDrag(h, worldPos);
                    return;
                }
                if (hitSelected(worldPos)) {
                    beginMoveDrag(worldPos);
                    return;
                }
            }

            // If we have a multi-selection and click on a selected part, prepare to drag all
            // without changing selection yet. Collapse / toggle is deferred to mouse-up if not dragged.
            if (_tool == Tool::Select && _selType == SelType::MultiPart) {
                int hit = _design.pickPart(worldPos, 0.12);
                bool onSelected = false;
                if (hit != -1) {
                    for (int pid : _multiSelectedIds)
                        if (pid == hit) {
                            onSelected = true;
                            break;
                        }
                    // Fallback to contains check for tolerance (pickPart may miss edge clicks)
                    if (!onSelected) {
                        for (int pid : _multiSelectedIds) {
                            auto* pp = _design.findPart(pid);
                            if (pp && pp->contains(worldPos)) {
                                onSelected = true;
                                hit = pid;
                                break;
                            }
                        }
                    }
                } else {
                    // hit==-1 but we might still be inside a selected part (contains is stricter)
                    for (int pid : _multiSelectedIds) {
                        auto* pp = _design.findPart(pid);
                        if (pp && pp->contains(worldPos)) {
                            onSelected = true;
                            hit = pid;
                            break;
                        }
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
                    for (int pid : _multiSelectedIds) {
                        auto* pp = _design.findPart(pid);
                        if (pp) _dragStartMultiPos[pid] = pp->pos;
                    }
                    for (auto& j : _design.joints) {
                        if (isPartMultiSelected(j.bodyA) || isPartMultiSelected(j.bodyB)) {
                            _dragStartJointAnchors[j.id] = j.anchor;
                        }
                    }
                    beginSnap();
                    // Do not call handleCanvasClick; keep MultiPart selection for drag
                    return;
                }
            }

            bool wasEmptyClick = (_selType == SelType::None);
            handleCanvasClick(worldPos, mods);
            if (_tool == Tool::Select && _selType == SelType::None && wasEmptyClick) {
                _dragSelecting = true;
                _selectStartScreen = Vec2(mx, my);
                _selectEndScreen = Vec2(mx, my);
            }
            if (_tool == Tool::Select && hitSelected(worldPos)) beginMoveDrag(worldPos);
        } else {
            // Mouse up - handle pending multi-click collapse/toggle before other logic
            if (_pendingMultiClickId != -1) {
                bool wasDrag = _hasDraggedMulti;
                // Also consider world delta distance as fallback
                if (!wasDrag) {
                    double dx = worldPos.x - _dragStartWorld.x;
                    double dy = worldPos.y - _dragStartWorld.y;
                    if (std::sqrt(dx * dx + dy * dy) > 0.02) wasDrag = true;
                }
                int pendingId = _pendingMultiClickId;
                bool pendingCtrl = _pendingCtrl;
                // Reset pending before select() which clears it
                _pendingMultiClickId = -1;
                _pendingCtrl = false;
                _hasDraggedMulti = false;
                // End drag state
                if (_dragSelecting) {
                    handleMarqueeEnd();
                    _dragSelecting = false;
                }
                _leftDown = false;
                _draggingPart = false;
                _dragMode = DragMode::None;
                if (!wasDrag) {
                    if (pendingCtrl) {
                        auto it = std::find(_multiSelectedIds.begin(), _multiSelectedIds.end(), pendingId);
                        if (it != _multiSelectedIds.end())
                            _multiSelectedIds.erase(it);
                        else
                            _multiSelectedIds.push_back(pendingId);
                        if (_multiSelectedIds.empty())
                            select(SelType::None, -1);
                        else if (_multiSelectedIds.size() == 1)
                            select(SelType::Part, _multiSelectedIds[0]);
                        else {
                            _selType = SelType::MultiPart;
                            _selId = -1;
                        }
                    } else {
                        select(SelType::Part, pendingId);
                    }
                    // Clean up stored drag starts already cleared via select if collapsed
                    _dragStartMultiPos.clear();
                    _dragStartJointAnchors.clear();
                }
                return;
            }
            if (_dragSelecting) {
                handleMarqueeEnd();
                _dragSelecting = false;
            }
            if (_dragMode == DragMode::Resize && _dragHandle >= kVertexHandleBase && _selType == SelType::Part)
                if (auto* p = _design.findPart(_selId)) p->normalizePolygon();  // keep it convex
            _leftDown = false;
            _draggingPart = false;
            _dragMode = DragMode::None;
        }
    } else if (button == GLFW_MOUSE_BUTTON_RIGHT) {
        if (isPress) {
            _rightDown = true;
            _panStartScreen = Vec2(mx, my);
            _panStartCamX = _camX;
            _panStartCamY = _camY;
        } else
            _rightDown = false;
    } else if (button == GLFW_MOUSE_BUTTON_MIDDLE) {
        if (isPress) {
            _rightDown = true;
            _panStartScreen = Vec2(mx, my);
            _panStartCamX = _camX;
            _panStartCamY = _camY;
        } else
            _rightDown = false;
    }
}

void Editor::handleCanvasClick(Vec2 worldPos, int mods) {
    bool shift = (mods & GLFW_MOD_SHIFT);
    bool ctrl = (mods & GLFW_MOD_CONTROL);
    bool multiMod = shift || ctrl;
    if (_tool == Tool::Select) {
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid != -1) {
            if (multiMod) {
                if (_selType == SelType::MultiPart) {
                    auto it = std::find(_multiSelectedIds.begin(), _multiSelectedIds.end(), pid);
                    if (it != _multiSelectedIds.end())
                        _multiSelectedIds.erase(it);
                    else
                        _multiSelectedIds.push_back(pid);
                    if (_multiSelectedIds.empty())
                        select(SelType::None, -1);
                    else if (_multiSelectedIds.size() == 1)
                        select(SelType::Part, _multiSelectedIds[0]);
                    else {
                        _selType = SelType::MultiPart;
                        _selId = -1;
                    }
                } else if (_selType == SelType::Part && _selId == pid) {
                    // toggling off single selection - clear
                    select(SelType::None, -1);
                } else if (_selType == SelType::Part) {
                    _multiSelectedIds.clear();
                    _multiSelectedIds.push_back(_selId);
                    _multiSelectedIds.push_back(pid);
                    _selType = SelType::MultiPart;
                    _selId = -1;
                } else {
                    _multiSelectedIds.clear();
                    _multiSelectedIds.push_back(pid);
                    if (_multiSelectedIds.size() == 1) select(SelType::Part, pid);
                }
            } else
                select(SelType::Part, pid);
            return;
        }
        int jid = _design.pickJoint(worldPos, 0.3);
        if (jid != -1) {
            select(SelType::Joint, jid);
            return;
        }
        int tid = _design.pickThruster(worldPos, 0.35);
        if (tid != -1) {
            select(SelType::Thruster, tid);
            return;
        }
        int sid = _design.pickSensor(worldPos, 0.35);
        if (sid != -1) {
            select(SelType::Sensor, sid);
            return;
        }
        int rid = _design.pickRaySensor(worldPos, 0.3);
        if (rid != -1) {
            select(SelType::RaySensor, rid);
            return;
        }
        int cid = _design.pickScanner(worldPos, 0.3);
        if (cid != -1) {
            select(SelType::Scanner, cid);
            return;
        }
        if (!multiMod) select(SelType::None, -1);
    } else if (_tool == Tool::AddBox) {
        int id = _design.addBox(worldPos, 0.6, 0.4, 1.0);
        select(SelType::Part, id);
        _tool = Tool::Select;
    } else if (_tool == Tool::AddCircle) {
        int id = _design.addCircle(worldPos, 0.4, 0.8);
        select(SelType::Part, id);
        _tool = Tool::Select;
    } else if (_tool == Tool::AddCapsule) {
        int id = _design.addCapsule(worldPos, 0.8, 0.22, 0.8);
        select(SelType::Part, id);
        _tool = Tool::Select;
    } else if (_tool == Tool::AddPolygon) {
        int id = _design.addPolygon(worldPos, 5, 0.6, 1.0);
        select(SelType::Part, id);
        _tool = Tool::Select;
    } else if (_tool == Tool::AddJoint || _tool == Tool::AddPiston || _tool == Tool::AddWheel) {
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid == -1) return;
        if (_jointFirstBody == -1) {
            _jointFirstBody = pid;
            std::cout << "Joint tool: selected first body " << pid << ", click second body.\n";
        } else {
            int second = pid;
            if (second != _jointFirstBody) {
                auto* a = _design.findPart(_jointFirstBody);
                auto* b = _design.findPart(second);
                Vec2 anchor = worldPos;
                if (a && b) {
                    double d1 = (anchor - a->pos).length();
                    double d2 = (anchor - b->pos).length();
                    if (d1 > 3 && d2 > 3) anchor = (a->pos + b->pos) * 0.5;
                }
                int jid = _design.addJoint(_jointFirstBody, second, anchor);
                if (auto* j = _design.findJoint(jid); j && a && b && _tool != Tool::AddJoint) {
                    if (_tool == Tool::AddPiston) {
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
                    std::cout << "Created joint " << jid << " between " << _jointFirstBody << " and " << second << "\n";
                    select(SelType::Joint, jid);
                }
            }
            _jointFirstBody = -1;
            _tool = Tool::Select;
        }
    } else if (_tool == Tool::AddThruster || _tool == Tool::AddJumpPad) {
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid == -1) return;
        auto* part = _design.findPart(pid);
        if (!part) return;
        Vec2 local = toLocalSpace(worldPos - part->pos, part->angle);
        Vec2 dir(0, 1);
        int tid = _design.addThruster(pid, local, dir);
        if (_tool == Tool::AddJumpPad)
            if (auto* t = _design.findThruster(tid)) {
                // Nozzle points down in world space, so the kick goes up.
                t->localDirection = Vec2(0, -1).rotated(-part->angle);
                t->mode = DesignThruster::Mode::Impulse;
            }
        if (tid != -1) {
            select(SelType::Thruster, tid);
            std::cout << "Added thruster " << tid << " to body " << pid << "\n";
        }
        _tool = Tool::Select;
    } else if (_tool == Tool::AddSensor) {
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid == -1) return;
        auto* part = _design.findPart(pid);
        if (!part) return;
        Vec2 local = toLocalSpace(worldPos - part->pos, part->angle);
        int sid = _design.addSensor(pid, local, 0.25);
        if (sid != -1) {
            select(SelType::Part, pid);
            std::cout << "Added contact sensor " << sid << " to body " << pid << "\n";
        }
        _tool = Tool::Select;
    } else if (_tool == Tool::AddRaySensor) {
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid == -1) return;
        auto* part = _design.findPart(pid);
        if (!part) return;
        Vec2 local = toLocalSpace(worldPos - part->pos, part->angle);
        int rid = _design.addRaySensor(pid, local);
        if (rid != -1) {
            select(SelType::RaySensor, rid);
            std::cout << "Added ray sensor " << rid << " to body " << pid << "\n";
        }
        _tool = Tool::Select;
    } else if (_tool == Tool::AddScanner) {
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid == -1) return;
        auto* part = _design.findPart(pid);
        if (!part) return;
        int cid = _design.addScanner(pid, toLocalSpace(worldPos - part->pos, part->angle));
        if (cid != -1) select(SelType::Scanner, cid);
        _tool = Tool::Select;
    } else if (_tool == Tool::PlacePreset) {
        int pid = _design.pickPart(worldPos, 0.12);
        if (pid == -1) return;
        RobotDesign::Preset kind = RobotDesign::Preset::Tail;
        if (_presetId == "preset_wheels")
            kind = RobotDesign::Preset::WheelPair;
        else if (_presetId == "preset_piston_leg")
            kind = RobotDesign::Preset::PistonLeg;
        else if (_presetId == "preset_spring_foot")
            kind = RobotDesign::Preset::SpringFoot;
        int first = _design.insertPreset(kind, pid, worldPos);
        if (first != -1) select(SelType::Part, first);
        _tool = Tool::Select;
    }
}

void Editor::onCursorPos(double x, double y) {
    int w, h;
    glfwGetWindowSize(_renderer.window(), &w, &h);
    _winW = w;
    _winH = h;
    _uiManager.setWindowSize(w, h);
    if (_previewDragging) {
        updatePreviewDrag(x, _winH - y);
        return;
    }
    if (_uiManager.onCursorPos(x, y)) return;
    Vec2 worldPos = _terrainEdit ? screenToCanvas(x, y) : screenToWorld(x, y);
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
        double halfW = _camHalfH * canvasAspect;
        double worldPerPixelX = (halfW * 2) / canvasW;
        double worldPerPixelY = (_camHalfH * 2) / canvasH;
        _camX = _panStartCamX - dx * worldPerPixelX;
        _camY = _panStartCamY + dy * worldPerPixelY;
        updateProjection();
        return;
    }
    if (_terrainEdit && _leftDown && _tdragging && !_simRunner.isRunning()) {
        terrainMouseDrag(worldPos);
        return;
    }
    if (_dragSelecting && _leftDown) {
        _selectEndScreen = Vec2(x, y);
        return;
    }
    if (_leftDown && _draggingPart && !_simRunner.isRunning()) {
        if (_pendingMultiClickId != -1 && _selType == SelType::MultiPart) {
            double dx = worldPos.x - _dragStartWorld.x;
            double dy = worldPos.y - _dragStartWorld.y;
            if (std::sqrt(dx * dx + dy * dy) > 0.02) _hasDraggedMulti = true;
        }
        if (_dragMode == DragMode::Resize || _dragMode == DragMode::Rotate) {
            GLFWwindow* win = _renderer.window();
            bool shift = glfwGetKey(win, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS ||
                         glfwGetKey(win, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;
            updateHandleDrag(worldPos, shift);
        } else
            updateDrag(worldPos);
    }
}

void Editor::updateDrag(Vec2 worldPos) {
    const Vec2 rawDelta = worldPos - _dragStartWorld;
    Vec2 delta = rawDelta;
    delta = snapMove(delta);  // no-op unless beginSnap() set up this selection
    if (_selType == SelType::MultiPart) {
        for (int pid : _multiSelectedIds) {
            auto* pp = _design.findPart(pid);
            if (!pp) continue;
            auto it = _dragStartMultiPos.find(pid);
            if (it == _dragStartMultiPos.end()) continue;
            pp->pos = it->second + delta;
        }
        for (auto& j : _design.joints) {
            auto it = _dragStartJointAnchors.find(j.id);
            if (it != _dragStartJointAnchors.end()) {
                j.anchor = it->second + delta;
                refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
            }
        }
        // In case joints were created without being in _dragStartJointAnchors (e.g. new joints after drag started)
        // fallback: ensure any joint touching selection that wasn't captured gets moved once
        // We capture all at drag start, so nothing more needed.
        if (_pendingMultiClickId != -1) {
            double dx = rawDelta.x, dy = rawDelta.y;
            if (std::sqrt(dx * dx + dy * dy) > 0.02) _hasDraggedMulti = true;
        }
        return;
    }
    if (_selType == SelType::Part) {
        auto* p = _design.findPart(_selId);
        if (!p) return;
        Vec2 newPos = _dragStartPartPos + delta;
        Vec2 moveDelta = newPos - p->pos;
        p->pos = newPos;
        for (auto& j : _design.joints)
            if (j.bodyA == p->id || j.bodyB == p->id) {
                j.anchor += moveDelta;
                refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
            }
    } else if (_selType == SelType::Joint) {
        auto* j = _design.findJoint(_selId);
        if (!j) return;
        j->anchor = _dragStartPartPos + delta;
        refreshJointLocals(*j, _design.findPart(j->bodyA), _design.findPart(j->bodyB));
    } else if (_selType == SelType::Thruster) {
        auto* t = _design.findThruster(_selId);
        if (!t) return;
        auto* part = _design.findPart(t->body);
        if (!part) return;
        Vec2 newWorldPos = _dragStartPartPos + delta;
        t->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
        syncLiveThruster(t->id);
    } else if (_selType == SelType::Sensor) {
        auto* s = _design.findSensor(_selId);
        if (!s) return;
        auto* part = _design.findPart(s->body);
        if (!part) return;
        Vec2 newWorldPos = _dragStartPartPos + delta;
        s->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
    } else if (_selType == SelType::RaySensor) {
        auto* s = _design.findRaySensor(_selId);
        if (!s) return;
        auto* part = _design.findPart(s->body);
        if (!part) return;
        Vec2 newWorldPos = _dragStartPartPos + delta;
        s->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
    } else if (_selType == SelType::Scanner) {
        auto* s = _design.findScanner(_selId);
        if (!s) return;
        auto* part = _design.findPart(s->body);
        if (!part) return;
        Vec2 newWorldPos = _dragStartPartPos + delta;
        s->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
    }
}

void Editor::onScroll(double xoff, double yoff) {
    if (_uiManager.onScroll(xoff, yoff)) return;
    if (_uiManager.isDialogVisible()) return;
    double factor = (yoff > 0) ? 0.92 : 1.08;
    _camHalfH *= factor;
    if (_camHalfH < 1.0) _camHalfH = 1.0;
    if (_camHalfH > 30.0) _camHalfH = 30.0;
    updateProjection();
}

void Editor::onKey(int key, int scancode, int action, int mods) {
    (void)scancode;
    // Alt toggles move snapping: re-run the drag so it applies without moving the mouse.
    if ((key == GLFW_KEY_LEFT_ALT || key == GLFW_KEY_RIGHT_ALT) && action != GLFW_REPEAT && _leftDown &&
        _draggingPart && _dragMode == DragMode::Move && !_simRunner.isRunning()) {
        updateDrag(_lastWorldPos);
        return;
    }
    if (action != GLFW_PRESS && action != GLFW_REPEAT) return;
    if (onTestKeyCapture(key, action)) return;  // binding a test key: the next key is it
    if (_uiManager.onKey(key, scancode, action, mods)) return;
    if (testDriveKey(key, action)) return;  // test drive: bound keys drive the robot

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
    if (key == GLFW_KEY_F2 && _selType == SelType::Part && !_simRunner.isRunning()) {
        if (auto* p = _design.findPart(_selId)) beginEditField("partName", p->name, p->id, true);
        return;
    }
    // Clipboard / selection shortcuts (Cmd on macOS too); handled before the
    // single-letter tool keys so Ctrl+C doesn't also pick the circle tool.
    if (cmd && key == GLFW_KEY_C) {
        copySelection();
        return;
    }
    if (cmd && key == GLFW_KEY_V) {
        pasteClipboard(true);
        return;
    }
    if (cmd && key == GLFW_KEY_D) {
        duplicateSelection();
        return;
    }
    if (cmd && key == GLFW_KEY_A) {
        selectAll();
        return;
    }
    if ((mods & GLFW_MOD_CONTROL) && key == GLFW_KEY_S) {
        showSaveDialog();
        return;
    }
    if ((mods & GLFW_MOD_CONTROL) && key == GLFW_KEY_O) {
        requestLoad();
        return;
    }
    if (key == GLFW_KEY_DELETE || key == GLFW_KEY_BACKSPACE) {
        if (_uiManager.isEditingAny()) return;
        if (_terrainEdit)
            terrainDeleteSelected();
        else
            deleteSelected();
        return;
    }
    if (key == GLFW_KEY_TAB && !_uiManager.isEditingAny()) {
        toggleTerrainEdit();
        return;
    }
    if (key == GLFW_KEY_SPACE) {
        toggleSimulation();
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
        if (!_pickParentSlot.empty() || !_parentChooser.empty()) {
            _pickParentSlot.clear();
            _parentChooser.clear();
            return;
        }
        if (_sessions.focused() && _simRunner.isRunning()) {
            backToDesign();
            return;
        }  // viewed session keeps training
        if (_selType == SelType::MultiPart) {
            clearMultiSelection();
            select(SelType::None, -1);
            return;
        }
        select(SelType::None, -1);
        _tool = Tool::Select;
        _jointFirstBody = -1;
        return;
    }
    if (cmd) return;  // no tool keys with Ctrl/Cmd held
    if (key == GLFW_KEY_V) {
        _tool = Tool::Select;
    }
    if (key == GLFW_KEY_B) {
        _tool = Tool::AddBox;
    }
    if (key == GLFW_KEY_C) {
        _tool = Tool::AddCircle;
    }
    if (key == GLFW_KEY_J) {
        _tool = Tool::AddJoint;
        _jointFirstBody = -1;
    }
    if (key == GLFW_KEY_T) {
        _tool = Tool::AddThruster;
    }
    if (key == GLFW_KEY_X) {
        _tool = Tool::AddSensor;
    }
    if (key == GLFW_KEY_Y) {
        _tool = Tool::AddRaySensor;
    }
    if (key == GLFW_KEY_H) {
        resetCamera();
    }
    if (key == GLFW_KEY_K && action == GLFW_PRESS) {
        openSkillTrainer();
        return;
    }
    if (key == GLFW_KEY_P && action == GLFW_PRESS) {
        togglePreview();
    }
    if (key == GLFW_KEY_L && action == GLFW_PRESS) {
        cyclePreviewMode();
    }
}

void Editor::onChar(unsigned int cp) {
    if (_uiManager.onChar(cp)) return;
}

}  // namespace mech
