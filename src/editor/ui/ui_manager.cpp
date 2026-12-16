#include "editor/ui/ui_manager.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h"
#include "robot/robot_design.h"
#include "editor/ui/properties_layout.h"
#include <algorithm>
#include <cmath>

namespace mech {

void UIManager::setWindowSize(int w, int h) {
    _winW = w;
    _winH = h;
}

void UIManager::updateUIScale() {
    const double baseH = 700.0;
    const double baseW = 1000.0;
    double hScale = _winH / baseH;
    double wScale = _winW / baseW;
    double s = (hScale + wScale) * 0.5;
    if (_renderer && _renderer->window()) {
        float csx = 1.0f, csy = 1.0f;
        glfwGetWindowContentScale(_renderer->window(), &csx, &csy);
        _dpiScaleX = csx;
        _dpiScaleY = csy;
        double dpi = std::clamp(((double)csx + (double)csy) * 0.5, 1.0, 1.35);
        // only a subtle boost on Retina — keep text compact
        double dpiBoost = 1.0 + (dpi - 1.0) * 0.35;
        s *= dpiBoost;
    }
    // gentle, mostly stable typography
    s = std::clamp(s, 0.88, 1.22);
    // soften jump on small resizes
    _uiScale = _uiScale * 0.7 + s * 0.3;
    _uiScale = std::clamp(_uiScale, 0.85, 1.25);
}

LayoutMetrics UIManager::layout() const {
    LayoutMetrics lm;
    lm.winW = _winW;
    lm.winH = _winH;
    lm.uiScale = _uiScale;
    lm.dpiScaleX = _dpiScaleX;
    lm.dpiScaleY = _dpiScaleY;
    if (_editor) {
        const RenderSettings& rs = _editor->renderSettings();
        lm.leftFrac = rs.leftPanelFrac;
        lm.rightFrac = rs.rightPanelFrac;
        lm.leftCollapsed = rs.leftPanelCollapsed;
        lm.rightCollapsed = rs.rightPanelCollapsed;
    }
    return lm;
}

// ---------------------------------------------------------------------------
// Side panels: resize by dragging the inner edge, collapse/expand button
// ---------------------------------------------------------------------------

UIRect UIManager::panelButtonRect(const LayoutMetrics& lm, PanelSide side) const {
    const double b = lm.panelButtonSize(), pad = lm.hPct(4);
    const double y = lm.topBarY0() - b - pad;
    if (side == PanelSide::Left) return UIRect{lm.leftPanelW() - b - pad, y, b, b};
    return UIRect{lm.rightPanelX0() + pad, y, b, b};
}

UIManager::PanelSide UIManager::splitterAt(const LayoutMetrics& lm, double mx, double uiY) const {
    if (uiY < lm.statusH() || uiY > lm.topBarY0()) return PanelSide::None;
    const double grab = lm.hPct(5);
    if (!lm.leftCollapsed && std::fabs(mx - lm.leftPanelW()) <= grab) return PanelSide::Left;
    if (!lm.rightCollapsed && std::fabs(mx - lm.rightPanelX0()) <= grab) return PanelSide::Right;
    return PanelSide::None;
}

void UIManager::setPanelCollapsed(PanelSide side, bool collapsed) {
    if (!_editor) return;
    RenderSettings& rs = _editor->renderSettings();
    if (side == PanelSide::Left) {
        rs.leftPanelCollapsed = collapsed;
        if (collapsed) _libraryPanel.blurSearchIfEditing();
    } else {
        rs.rightPanelCollapsed = collapsed;
        if (collapsed) applyEditBuffer();
    }
    _editor->markRenderSettingsChanged();
}

void UIManager::renderPanelControls(const LayoutMetrics& lm) {
    const auto [mx, uiY] = ui::mousePos(*_renderer, lm.winH);
    const bool modal = _editor->uiModalOpen();
    std::string tip;
    for (PanelSide side : {PanelSide::Left, PanelSide::Right}) {
        const bool collapsed = side == PanelSide::Left ? lm.leftCollapsed : lm.rightCollapsed;
        const UIRect r = panelButtonRect(lm, side);
        const bool hov = !modal && r.contains(mx, uiY);
        // Arrow points the way the panel will move: left panel collapses to the left.
        const bool pointLeft = (side == PanelSide::Left) != collapsed;
        ui::drawButton(*_renderer, r, pointLeft ? "<" : ">", hov, lm.uiScale, lm.winH);
        if (hov) tip = collapsed ? "Expand panel" : "Collapse panel (drag the edge to resize)";
    }
    // The level designer's mode strip (laid out by render() just before).
    if (!modal && designerOpen() && !lm.rightCollapsed) {
        static const char* kModeTips[TerrainEditor::kModeCount] = {
            "Ground [1]: the shape of the place. Surfaces and obstacles, where the robot starts and the course ends, "
            "the terrain generator and the biome.",
            "Gameplay [2]: what the robot deals with. Zones, pickups, enemies, crates, platforms, doors and spawners, "
            "the objectives and the rules of an attempt.",
            "Scenery [3]: what the place looks like. Pictures (houses, trees, signs, ...) placed by hand on draw "
            "layers, from the far background to the foreground. A look only: nothing collides with it.",
            "Story [4]: what is told. Story actors, events (when ..., do ...), trigger zones, dialog and camera moves.",
            "Settings [5]: the level's name and briefing, the check for what would stop it being won, playtest and "
            "save.",
        };
        for (int i = 0; i < TerrainEditor::kModeCount; ++i)
            if (_tabRects[i].contains(mx, uiY)) tip = kModeTips[i];
    }
    // Splitter: highlight + resize cursor when hovered or dragged.
    PanelSide hot = _panelDrag != PanelSide::None
                        ? _panelDrag
                        : (modal || _openMenu != OpenMenu::None ? PanelSide::None : splitterAt(lm, mx, uiY));
    if (hot != PanelSide::None) {
        const double x = hot == PanelSide::Left ? lm.leftPanelW() : lm.rightPanelX0();
        drawUIRect(*_renderer, x - 1.5, lm.statusH(), 3.0, lm.topBarY0() - lm.statusH(), Color{0.45, 0.75, 0.95, 0.8});
        ui::requestCursor(GLFW_RESIZE_EW_CURSOR);
    }
    const double now = glfwGetTime();
    _panelTip.update(tip, now);
    if (_panelTip.ready(now)) ui::drawTooltip(*_renderer, mx, uiY, lm.winW, lm.winH, tip, lm.fontSmall(), lm.uiScale);
}

void UIManager::showSaveDialog() {
    applyEditBuffer();
    _openMenu = OpenMenu::None;
    _fileDialog.show(true, FileDialogPurpose::Design);
}
void UIManager::showLoadDialog() {
    applyEditBuffer();
    _openMenu = OpenMenu::None;
    _fileDialog.show(false, FileDialogPurpose::Design);
}
void UIManager::confirmFileDialog(const std::string& fn, bool save) {
    if (!_editor) return;
    if (_fileDialog.purpose() == FileDialogPurpose::Fitness) {
        if (save)
            _editor->saveFitness(fn);
        else
            _editor->loadFitness(fn);
    } else if (_fileDialog.purpose() == FileDialogPurpose::Network) {
        if (!_networkSlot.empty()) {
            _editor->slots().setSlotFile(_networkSlot, fn, save);
            _networkSlot.clear();
        } else if (save)
            _editor->saveNetwork(fn);
        else
            _editor->loadNetwork(fn);
    } else if (_fileDialog.purpose() == FileDialogPurpose::Terrain) {
        if (save)
            _editor->terrainEditor().save(fn);
        else
            _editor->terrainEditor().load(fn);
    } else if (_fileDialog.purpose() == FileDialogPurpose::RobotPack) {
        if (save)
            _editor->exportRobot(fn);
        else
            _editor->requestOpenDesign(fn);
    } else if (_fileDialog.purpose() == FileDialogPurpose::Level) {
        _editor->shell().importLevel(fn);
    } else {
        if (save)
            _editor->saveDesign(fn);
        else
            _editor->loadDesign(fn);
    }
}

void UIManager::beginEditField(const std::string& fieldName, const std::string& currentValue, int partId,
                               bool selectAll) {
    if (_libraryPanel.isEditingSearch()) _libraryPanel.blurSearchIfEditing();
    _editingField = true;
    _editFieldName = fieldName;
    _edit.begin(currentValue, isTextPropertyField(fieldName) ? TextFilter::Any : TextFilter::Numeric, selectAll);
    _editPartId = partId;
}
void UIManager::cancelEdit() {
    _editingField = false;
    _edit.end();
}
void UIManager::applyEditBuffer() {
    if (!_editingField) return;
    // Clear state first: committing may change selection/layout.
    _editingField = false;
    std::string value = _edit.text;
    _edit.end();
    if (_editor) _editor->commitPropertyEdit(_editFieldName, value, _editPartId);
}
void UIManager::updateFieldValidity() {
    double d;
    if (isTextPropertyField(_editFieldName))
        _edit.invalid = _editFieldName != "tLevelBrief" && trimmed(_edit.text).empty();
    else
        _edit.invalid = !evalNumber(_edit.text, d);
}
bool UIManager::activeFieldRect(UIRect& out) const {
    if (!_editingField || !_editor) return false;
    if (activeTab() == RightTab::Render) return false;
    auto lyt = _propertiesPanel.layout(layout(), *_editor, activeTab());
    for (auto& f : lyt.fields) {
        if (f.name == _editFieldName && f.partId == _editPartId) {
            out = f.rect;
            return true;
        }
    }
    return false;
}
void UIManager::tabField(int dir) {
    std::string name = _editFieldName;
    int pid = _editPartId;
    applyEditBuffer();
    if (!_editor) return;
    if (activeTab() == RightTab::Render) return;
    auto lyt = _propertiesPanel.layout(layout(), *_editor, activeTab());
    int n = (int)lyt.fields.size();
    if (n == 0) return;
    int idx = -1;
    for (int i = 0; i < n; ++i)
        if (lyt.fields[i].name == name && lyt.fields[i].partId == pid) {
            idx = i;
            break;
        }
    int next = idx < 0 ? (dir > 0 ? 0 : n - 1) : ((idx + dir) % n + n) % n;
    const auto& f = lyt.fields[next];
    beginEditField(f.name, f.value, f.partId, true);
}

// ------------------------------------------------------------
// Input handling – delegates to subcomponents in priority order
// ------------------------------------------------------------
// Left click on a side panel's collapse button, its resize edge, or a collapsed strip.
bool UIManager::panelControlsClick(bool isPress, double mx, double uiY, const LayoutMetrics& lm) {
    if (!isPress && _panelDrag != PanelSide::None) {
        _panelDrag = PanelSide::None;
        return true;
    }
    if (isPress) {
        for (PanelSide side : {PanelSide::Left, PanelSide::Right}) {
            if (panelButtonRect(lm, side).contains(mx, uiY)) {
                const bool collapsed = side == PanelSide::Left ? lm.leftCollapsed : lm.rightCollapsed;
                setPanelCollapsed(side, !collapsed);
                closeMenu();
                return true;
            }
        }
        if (_openMenu == OpenMenu::None) {
            PanelSide s = splitterAt(lm, mx, uiY);
            if (s != PanelSide::None) {
                _panelDrag = s;
                applyEditBuffer();
                return true;
            }
        }
        // Collapsed strips swallow clicks (only the button is active).
        if ((lm.leftCollapsed && mx < lm.leftPanelW()) || (lm.rightCollapsed && mx >= lm.rightPanelX0())) return true;
    }
    return false;
}

void UIManager::rightPanelClick(int button, int action, int mods, double mx, double my, const LayoutMetrics& lm) {
    const bool isPress = (action == GLFW_PRESS);
    const double uiY = lm.winH - my;
    if (isPress && button == GLFW_MOUSE_BUTTON_LEFT) {
        layoutRightTabs(lm);
        for (int i = 0; i < stripCount(); ++i) {
            if (_tabRects[i].contains(mx, uiY)) {
                applyEditBuffer();
                if (designerOpen())
                    _editor->terrainEditor().setMode((TerrainEditor::Mode)i);
                else
                    _rightTab = (RightTab)i;
                closeMenu();
                return;
            }
        }
    }
    if (activeTab() == RightTab::Render) {
        bool changed = false;
        if (_renderPanel.handleMouseButton(button, action, mx, my, lm, _editor->renderSettings(), changed)) closeMenu();
        if (changed) _editor->markRenderSettingsChanged();
        return;
    }
    if (isPress && button == GLFW_MOUSE_BUTTON_LEFT) {
        if (_propertiesPanel.handleMouseButton(*_editor, button, action, mods, mx, my, lm, activeTab())) closeMenu();
    }
}

bool UIManager::onMouseButton(int button, int action, int mods, double mx, double my) {
    LayoutMetrics lm = layout();
    bool isPress = (action == GLFW_PRESS);

    // Commit the property being edited when clicking anywhere outside its field.
    if (_editingField && isPress && button == GLFW_MOUSE_BUTTON_LEFT) {
        UIRect fr;
        if (!activeFieldRect(fr) || !fr.contains(mx, lm.winH - my)) applyEditBuffer();
    }

    // A slider drag ends on release wherever the cursor is.
    if (_renderPanel.isDragging() && action == GLFW_RELEASE && button == GLFW_MOUSE_BUTTON_LEFT) {
        bool changed = false;
        _renderPanel.handleMouseButton(button, action, mx, my, lm, _editor->renderSettings(), changed);
        if (changed) _editor->markRenderSettingsChanged();
        return true;
    }

    // A selection gesture in the properties list ends on release wherever the cursor is.
    if (_propertiesPanel.rowGestureActive() && action == GLFW_RELEASE && button == GLFW_MOUSE_BUTTON_LEFT) {
        if (_editor) _propertiesPanel.endRowGesture(*_editor);
        return true;
    }

    // Unsaved-changes prompt sits above everything else.
    if (_confirmDialog.isVisible()) {
        auto choice = _confirmDialog.handleMouseButton(button, action, mx, my, lm);
        if (choice != ConfirmDialog::Choice::None && _editor) _editor->resolveUnsavedPrompt(choice);
        return true;
    }

    // File dialog modal takes absolute priority
    if (_fileDialog.isVisible()) {
        std::string outPath;
        bool save = false, confirmed = false;
        bool consumed = _fileDialog.handleMouseButton(button, action, mods, mx, my, lm, outPath, save, confirmed);
        if (confirmed) confirmFileDialog(outPath, save);
        return consumed;
    }

    // Fitness editor modal
    if (_fitnessEditor.isVisible() && _editor) {
        return _fitnessEditor.handleMouseButton(*_editor, button, action, mods, mx, my, lm);
    }
    if (talkEditorVisible()) return _talkEditor.handleMouseButton(*_editor, button, action, mods, mx, my, lm);
    if (_skillTrainer.isVisible() && _editor) {
        return _skillTrainer.handleMouseButton(*_editor, button, action, mods, mx, my, lm);
    }

    // Status bar: "N sessions training" opens the Skills & Sessions window.
    if (button == GLFW_MOUSE_BUTTON_LEFT && isPress && _statusBar.sessionsRect.w > 0 &&
        _statusBar.sessionsRect.contains(mx, lm.winH - my) && _openMenu == OpenMenu::None) {
        _editor->slots().openSkillTrainer();
        return true;
    }

    // Top bar + dropdown. A click outside an open dropdown closes it and falls through.
    if (_menuBar.handleMouseButton(*_editor, button, action, mx, my, lm, _openMenu)) {  // it asks the editor which bar
        return true;
    }

    // Side panels: collapse/expand buttons and edge dragging.
    if (button == GLFW_MOUSE_BUTTON_LEFT && panelControlsClick(isPress, mx, lm.winH - my, lm)) return true;

    // If library search is being edited and click is outside search field, commit it
    if (_libraryPanel.isEditingSearch() && isPress && button == GLFW_MOUSE_BUTTON_LEFT) {
        UIRect f = _libraryPanel.searchFieldRect(lm);
        double uiY = lm.winH - my;
        if (!f.contains(mx, uiY)) {
            _libraryPanel.blurSearchIfEditing();
        }
        // if click was inside field, let library handler take it (it will keep editing)
        // for clicks outside, we've committed and continue to other handlers
    }

    // Left panel – parts library
    if (mx < lm.leftPanelW()) {
        if (_libraryPanel.handleMouseButton(*_editor, button, action, mods, mx, my, lm)) {
            closeMenu();
            return true;
        }
        return true;
    }

    // Right panel: tabs, then the open tab's content. Never passed on to the canvas.
    if (mx >= lm.rightPanelX0()) {
        rightPanelClick(button, action, mods, mx, my, lm);
        return true;
    }

    // Canvas: a click closes any open menu and is still handled by the canvas.
    if (_openMenu != OpenMenu::None && isPress && button == GLFW_MOUSE_BUTTON_LEFT) _openMenu = OpenMenu::None;
    return false;
}

bool UIManager::onKey(int key, int scancode, int action, int mods) {
    (void)scancode;
    if (action != GLFW_PRESS && action != GLFW_REPEAT) return false;

    // Library search editing has priority over dialog? Actually dialog modal takes absolute
    if (_libraryPanel.isEditingSearch()) {
        if (_libraryPanel.handleKey(key, scancode, action, mods, _renderer ? _renderer->window() : nullptr))
            return true;
    }

    if (_confirmDialog.isVisible()) {
        auto choice = _confirmDialog.handleKey(key);
        if (choice != ConfirmDialog::Choice::None && _editor) _editor->resolveUnsavedPrompt(choice);
        return true;
    }

    // Dialog modal priority
    if (_fileDialog.isVisible()) {
        std::string outPath;
        bool save = false, confirmed = false;
        _fileDialog.handleKey(key, mods, _renderer ? _renderer->window() : nullptr, outPath, save, confirmed);
        if (confirmed) confirmFileDialog(outPath, save);
        return true;  // modal consumes
    }

    if (_fitnessEditor.isVisible() && _editor) {
        return _fitnessEditor.handleKey(*_editor, key, mods, _renderer ? _renderer->window() : nullptr);
    }
    if (talkEditorVisible()) return _talkEditor.handleKey(*_editor, key, mods, _renderer ? _renderer->window() : nullptr);
    if (_skillTrainer.isVisible() && _editor) {
        return _skillTrainer.handleKey(*_editor, key, mods, _renderer ? _renderer->window() : nullptr);
    }

    if (_editingField) {
        // Let save/open shortcuts through after committing the value.
        if ((mods & (GLFW_MOD_CONTROL | GLFW_MOD_SUPER)) && (key == GLFW_KEY_S || key == GLFW_KEY_O)) {
            applyEditBuffer();
            return false;
        }
        switch (_edit.handleKey(_renderer ? _renderer->window() : nullptr, key, mods)) {
            case TextKeyResult::Commit: applyEditBuffer(); break;
            case TextKeyResult::Cancel: cancelEdit(); break;
            case TextKeyResult::TabNext: tabField(+1); break;
            case TextKeyResult::TabPrev: tabField(-1); break;
            case TextKeyResult::Changed: updateFieldValidity(); break;
            default: break;
        }
        return true;
    }

    // ESC handling for menu close – UIManager consumes to avoid Editor double handling
    if (key == GLFW_KEY_ESCAPE) {
        if (_openMenu != OpenMenu::None) {
            _openMenu = OpenMenu::None;
            return true;
        }
        // let Editor handle selection clear / tool reset
        return false;
    }
    return false;
}

bool UIManager::onChar(unsigned int cp) {
    if (_confirmDialog.isVisible()) return true;
    if (_libraryPanel.isEditingSearch()) {
        if (_libraryPanel.handleChar(cp)) return true;
    }
    if (_fileDialog.isVisible()) {
        return _fileDialog.handleChar(cp);
    }
    if (_fitnessEditor.isVisible()) {
        return _fitnessEditor.handleChar(cp);
    }
    if (talkEditorVisible()) return _talkEditor.handleChar(*_editor, cp);
    if (_skillTrainer.isVisible() && _editor) {
        return _skillTrainer.handleChar(*_editor, cp);
    }
    if (_editingField) {
        if (_edit.handleChar(cp)) updateFieldValidity();
        return true;
    }
    return false;
}

bool UIManager::onScroll(double xoff, double yoff) {
    // Let library panel consume scroll when hovering left panel
    if (_renderer && _renderer->window()) {
        double mx, my;
        glfwGetCursorPos(_renderer->window(), &mx, &my);
        if (_confirmDialog.isVisible()) return true;
        if (_fileDialog.isVisible()) return _fileDialog.handleScroll(yoff, mx, my, layout());
        if (_fitnessEditor.isVisible() && _editor) return _fitnessEditor.handleScroll(*_editor, yoff, mx, my, layout());
        if (talkEditorVisible()) return _talkEditor.handleScroll(*_editor, yoff);
        if (_skillTrainer.isVisible() && _editor) return _skillTrainer.handleScroll(*_editor, yoff, mx, my, layout());
        if (_libraryPanel.handleScroll(xoff, yoff, mx, my, layout())) return true;
        LayoutMetrics lm = layout();
        if (_editor && mx >= lm.rightPanelX0() && lm.winH - my >= lm.statusH() && lm.winH - my < lm.rightContentTop()) {
            if (activeTab() == RightTab::Render) return _renderPanel.handleScroll(yoff, lm, _editor->renderSettings());
            return _propertiesPanel.handleScroll(yoff, lm, *_editor, activeTab());
        }
    }
    return false;
}

bool UIManager::onCursorPos(double mx, double my) {
    (void)my;
    if (_editor && _panelDrag != PanelSide::None) {
        // Resize the dragged panel; dragging it well past its minimum collapses it.
        RenderSettings& rs = _editor->renderSettings();
        const double W = std::max(1, _winW);
        if (_panelDrag == PanelSide::Left) {
            double f = mx / W;
            if (f < RenderSettings::kLeftPanelMin * 0.5) {
                rs.leftPanelCollapsed = true;
                _panelDrag = PanelSide::None;
            } else
                rs.leftPanelFrac = std::clamp(
                    f, RenderSettings::kLeftPanelMin,
                    std::min(RenderSettings::kLeftPanelMax, 1.0 - RenderSettings::kMinCanvasFrac -
                                                                (rs.rightPanelCollapsed ? 0.0 : rs.rightPanelFrac)));
        } else {
            double f = (W - mx) / W;
            if (f < RenderSettings::kRightPanelMin * 0.5) {
                rs.rightPanelCollapsed = true;
                _panelDrag = PanelSide::None;
            } else
                rs.rightPanelFrac = std::clamp(
                    f, RenderSettings::kRightPanelMin,
                    std::min(RenderSettings::kRightPanelMax,
                             1.0 - RenderSettings::kMinCanvasFrac - (rs.leftPanelCollapsed ? 0.0 : rs.leftPanelFrac)));
        }
        _editor->markRenderSettingsChanged();
        return true;
    }
    if (_editor && _propertiesPanel.rowGestureActive()) {
        _propertiesPanel.dragRows(*_editor, mx, my, layout(), activeTab());
        return true;
    }
    if (!_editor || !_renderPanel.isDragging()) return false;
    return _renderPanel.handleCursor(mx, layout(), _editor->renderSettings());
}

const char* const UIManager::kTabNames[UIManager::kRightTabCount] = {"Robot", "Train", "Terrain", "Render"};

// The level designer has the right panel while it is open; a training run started from it shows
// the workshop's tabs (its statistics) until it stops.
bool UIManager::designerOpen() const {
    return _editor && _editor->terrainEditor().editMode() && (!_editor->isSimRunning() || _editor->isTestDriving());
}
int UIManager::stripCount() const {
    return designerOpen() ? TerrainEditor::kModeCount : kRightTabCount;
}
const char* UIManager::stripName(int i) const {
    return designerOpen() ? TerrainEditor::modeLabel((TerrainEditor::Mode)i) : kTabNames[i];
}

void UIManager::layoutRightTabs(const LayoutMetrics& lm) {
    const int n = stripCount();
    double pad = lm.hPct(3);
    // Tabs start after the collapse button at the panel's left edge.
    double x = lm.rightPanelX0() + lm.panelButtonSize() + lm.hPct(8);
    const double avail = lm.rightPanelX0() + lm.rightPanelW() - lm.wPct(8) - x - pad * (n - 1);
    // Widths follow the labels; the font shrinks when they don't fit.
    const double fs = Style::FontBody * lm.uiScale, margin = 6.0;
    double textW[kMaxStrip], total = 0.0;
    for (int i = 0; i < n; ++i) {
        textW[i] = measureText(stripName(i), fs);
        total += textW[i];
    }
    _tabScale = lm.uiScale * std::min(1.0, (avail - margin * n) / std::max(1.0, total));
    double y = lm.rightContentTop() + pad;
    double h = lm.rightTabH() - 2 * pad;
    for (int i = 0; i < n; ++i) {
        const double w = avail * textW[i] / std::max(1.0, total);
        _tabRects[i] = UIRect{x, y, w, h};
        x += w + pad;
    }
}

void UIManager::render() {
    if (!_renderer || !_editor) return;
    LayoutMetrics lm = layout();
    ui::beginFrameCursor();
    if (_editor->canvasCursor()) ui::requestCursor(_editor->canvasCursor());

    // Background for top areas already drawn by caller? UIManager draws all UI backgrounds
    drawUIRect(*_renderer, 0, lm.winH - lm.topBarH(), lm.winW, lm.topBarH(), Color{0.13, 0.14, 0.18});
    drawUIRectOutline(*_renderer, 0, lm.winH - lm.topBarH(), lm.winW, lm.topBarH(), Color{0.22, 0.23, 0.28});
    const bool designer = _editor->terrainEditor().editMode();
    _menuBar.render(*_renderer, lm, _openMenu, designer);
    {
        bool sim = _editor->isSimRunning();
        std::string title = _editor->testDrive().isAttempt() ? "LEVEL ATTEMPT  -  [Esc] to stop  |  [R] try again"
                            : _editor->isTestDriving()       ? "TEST DRIVE  -  [Esc] to stop  |  [R] respawn"
                            : sim                            ? "SIMULATING  -  [Space] to stop  |  [R] reset"
                            : designer ? "LEVEL DESIGNER  -  [1-5] modes  |  [F5] playtest  |  [Tab] workshop"
                                       : "EDITOR  -  Click & drag to design";
        double fs = lm.fontTiny();
        double tw = measureText(title, fs);
        double ty = lm.winH - lm.topBarH() + (lm.topBarH() - 7 * fs) * 0.5;
        drawText(*_renderer, lm.winW - tw - lm.wPct(10), ty, fs, title, Color{0.54, 0.55, 0.60});
    }

    // Left panel – parts library
    _libraryPanel.setLevelPalette((int)_editor->terrainEditor().mode(), _editor->terrainEditor().offersEvents());
    if (!lm.leftCollapsed)
        _libraryPanel.render(*_renderer, lm, _editor->tools().tool, _editor->isSimRunning(), _editor->tools().presetId,
                             _editor->terrainEditor().editMode(), _editor->terrainEditor().placing());
    else {
        drawUIRect(*_renderer, 0, lm.statusH(), lm.leftPanelW(), lm.winH - lm.topBarH() - lm.statusH(), Theme::PanelBg);
        drawUIRectOutline(*_renderer, 0, lm.statusH(), lm.leftPanelW(), lm.winH - lm.topBarH() - lm.statusH(),
                          Theme::PanelBorder);
    }

    drawUIRect(*_renderer, lm.winW - lm.rightPanelW(), lm.statusH(), lm.rightPanelW(),
               lm.winH - lm.topBarH() - lm.statusH(), Color{0.13, 0.14, 0.18});
    drawUIRectOutline(*_renderer, lm.winW - lm.rightPanelW(), lm.statusH(), lm.rightPanelW(),
                      lm.winH - lm.topBarH() - lm.statusH(), Color{0.22, 0.23, 0.28});
    // Starting a run shows its stats (Train tab); stopping returns to the previous tab.
    const bool running = _editor->isSimRunning();
    if (running && !_wasRunning && _rightTab != RightTab::Render) {
        _tabBeforeRun = _rightTab;
        _rightTab = RightTab::Train;
    }
    if (!running && _wasRunning && _rightTab == RightTab::Train) _rightTab = _tabBeforeRun;
    _wasRunning = running;
    if (!lm.rightCollapsed) {
        layoutRightTabs(lm);
        const bool modes = designerOpen();
        const int cur = modes ? (int)_editor->terrainEditor().mode() : (int)_rightTab;
        for (int i = 0; i < stripCount(); ++i)
            ui::drawToggle(*_renderer, _tabRects[i], stripName(i), cur == i, _tabScale, lm.winH);
        drawUILine(*_renderer, lm.rightPanelX0(), lm.rightContentTop(), lm.winW, lm.rightContentTop(),
                   Color{0.22, 0.23, 0.28});
        if (activeTab() == RightTab::Render)
            _renderPanel.render(*_renderer, lm, _editor->renderSettings(), !_editor->uiModalOpen());
        else
            _propertiesPanel.render(*_renderer, lm, *_editor, activeTab());
    }
    renderPanelControls(lm);

    drawUIRect(*_renderer, 0, 0, lm.winW, lm.statusH(), Color{0.11, 0.12, 0.15});
    _statusBar.render(*_renderer, lm, *_editor);

    if (_openMenu != OpenMenu::None) {
        _menuBar.renderDropdown(*_renderer, lm, _openMenu, _editor->isSimRunning(), designer);
    }
    if (_reopenSkillTrainer && !_fitnessEditor.isVisible() && !_fileDialog.isVisible()) {
        _reopenSkillTrainer = false;
        _skillTrainer.show("");
    }
    if (_skillTrainer.isVisible()) _skillTrainer.render(*_renderer, lm, *_editor);
    if (talkEditorVisible()) _talkEditor.render(*_renderer, lm, *_editor);
    if (_fitnessEditor.isVisible()) _fitnessEditor.render(*_renderer, lm, *_editor);
    if (_fileDialog.isVisible()) _fileDialog.render(*_renderer, lm);
    if (_confirmDialog.isVisible()) _confirmDialog.render(*_renderer, lm);
    ui::endFrameCursor(_renderer->window());
}

}  // namespace mech
