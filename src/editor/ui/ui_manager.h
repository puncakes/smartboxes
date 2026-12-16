#pragma once
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_types.h"
#include "editor/ui/ui_menu_bar.h"
#include "editor/ui/ui_library_panel.h"
#include "editor/ui/ui_properties_panel.h"
#include "editor/ui/ui_status_bar.h"
#include "editor/ui/ui_file_dialog.h"
#include "editor/ui/ui_confirm_dialog.h"
#include "editor/ui/ui_fitness_editor.h"
#include "editor/ui/ui_skill_trainer.h"
#include "editor/ui/ui_talk_editor.h"
#include "editor/ui/ui_render_panel.h"
#include "editor/ui/text_edit.h"
#include <string>
#include <GLFW/glfw3.h>

namespace mech {
class Renderer;
class Editor;
class RobotDesign;
class SimulationRunner;

class UIManager {
public:
    UIManager() = default;
    ~UIManager() = default;

    void setRenderer(Renderer* r) { _renderer = r; }
    void setEditor(Editor* e) { _editor = e; }

    void setWindowSize(int w, int h);
    void updateUIScale();
    LayoutMetrics layout() const;

    double uiScale() const { return _uiScale; }

    // Dialog controls – called by Editor/menu
    void showSaveDialog();
    void showLoadDialog();
    void showFitnessSaveDialog() { _fileDialog.show(true, FileDialogPurpose::Fitness); }
    void showFitnessLoadDialog() { _fileDialog.show(false, FileDialogPurpose::Fitness); }
    void showNetworkSaveDialog() {
        _openMenu = OpenMenu::None;
        _networkSlot.clear();
        _fileDialog.show(true, FileDialogPurpose::Network);
    }
    void showNetworkLoadDialog() {
        _openMenu = OpenMenu::None;
        _networkSlot.clear();
        _fileDialog.show(false, FileDialogPurpose::Network);
    }
    // Network file for a controller slot ("<sub>:single" / ":master" / ":skill:<k>", see
    // SlotController::setSlotFile): pick one to use, or save the run's champion into it.
    void showNetworkSlotDialog(const std::string& slot, bool save) {
        _openMenu = OpenMenu::None;
        applyEditBuffer();
        _networkSlot = slot;
        _fileDialog.show(save, FileDialogPurpose::Network);
    }
    void showTerrainSaveDialog() {
        _openMenu = OpenMenu::None;
        _fileDialog.show(true, FileDialogPurpose::Terrain);
    }
    void showTerrainLoadDialog() {
        _openMenu = OpenMenu::None;
        _fileDialog.show(false, FileDialogPurpose::Terrain);
    }
    // A robot as one file: `suggested` = the export's file name.
    void showRobotExportDialog(const std::string& suggested) {
        _openMenu = OpenMenu::None;
        applyEditBuffer();
        _fileDialog.setFilename(FileDialogPurpose::RobotPack, suggested);
        _fileDialog.show(true, FileDialogPurpose::RobotPack);
    }
    void showRobotImportDialog() {
        _openMenu = OpenMenu::None;
        applyEditBuffer();
        _fileDialog.show(false, FileDialogPurpose::RobotPack);
    }
    void showLevelImportDialog() {
        _openMenu = OpenMenu::None;
        _fileDialog.show(false, FileDialogPurpose::Level);
    }
    void showFitnessEditor() {
        _openMenu = OpenMenu::None;
        applyEditBuffer();
        _fitnessEditor.show();
    }
    FitnessEditor& fitnessEditor() { return _fitnessEditor; }
    // Skills & Sessions window; `select` preselects a row (see SlotController::openSkillTrainer).
    void showSkillTrainer(const std::string& select) {
        _openMenu = OpenMenu::None;
        _skillTrainer.show(select);
    }
    void hideSkillTrainer() {
        _skillTrainer.hide();
        _reopenSkillTrainer = false;
    }
    bool isSkillTrainerVisible() const { return _skillTrainer.isVisible(); }
    // Fitness editor opened from the Skills & Sessions window: reopen it after.
    void editFitnessFromSkillTrainer() {
        _skillTrainer.hide();
        _reopenSkillTrainer = true;
        showFitnessEditor();
    }
    bool isDialogVisible() const { return _fileDialog.isVisible(); }
    // Unsaved-changes prompt; the choice is routed to Editor::resolveUnsavedPrompt.
    void showUnsavedPrompt(const std::string& message) {
        _openMenu = OpenMenu::None;
        applyEditBuffer();
        _confirmDialog.show(message);
    }
    bool isConfirmVisible() const { return _confirmDialog.isVisible(); }
    std::string getFilename() const { return _fileDialog.designFilename(); }

    // Editing field (properties)
    bool isEditingField() const { return _editingField; }
    bool isEditingAny() const {
        return _editingField || _fileDialog.isVisible() || _fitnessEditor.isVisible() || _skillTrainer.isVisible() ||
               _confirmDialog.isVisible() || talkEditorVisible();
    }
    const std::string& getEditFieldName() const { return _editFieldName; }
    TextEdit& fieldEdit() { return _edit; }
    int getEditPartId() const { return _editPartId; }
    void beginEditField(const std::string& fieldName, const std::string& currentValue, int partId,
                        bool selectAll = true);
    void cancelEdit();
    void applyEditBuffer();  // delegates to Editor

    // Right panel tabs
    void showRenderTab() {
        _openMenu = OpenMenu::None;
        applyEditBuffer();
        _rightTab = RightTab::Render;
    }
    void showTab(RightTab t) {
        applyEditBuffer();
        _rightTab = t;
    }
    void showTerrainTab() {
        applyEditBuffer();
        _rightTab = RightTab::Terrain;
    }
    void showRobotTabIfTerrain() {
        if (_rightTab == RightTab::Terrain) {
            applyEditBuffer();
            _rightTab = RightTab::Robot;
        }
    }
    void setDesignFilename(const std::string& path) { _fileDialog.setLastPath(FileDialogPurpose::Design, path); }
    void setDialogPath(FileDialogPurpose p, const std::string& path) { _fileDialog.setLastPath(p, path); }
    // Design has no file yet: File > Save opens the Save As dialog instead of overwriting.
    void setDesignUntitled() { _fileDialog.setLastPath(FileDialogPurpose::Design, ""); }

    // Menu
    OpenMenu getOpenMenu() const { return _openMenu; }
    void setOpenMenu(OpenMenu m) { _openMenu = m; }
    LibraryPanel& libraryPanel() { return _libraryPanel; }
    void closeMenu() { _openMenu = OpenMenu::None; }

    // Event handling – return true if consumed
    bool onMouseButton(int button, int action, int mods, double mx, double my);
    bool onKey(int key, int scancode, int action, int mods);
    bool onChar(unsigned int codepoint);
    bool onScroll(double xoff, double yoff);  // not consumed by UI, passed through
    bool onCursorPos(double mx, double my);  // true while a UI drag (slider) is active

    // Rendering – pushes UI and renders all panels. Caller must have not pushed UI yet.
    void render();

private:
    Renderer* _renderer = nullptr;
    Editor* _editor = nullptr;

    int _winW = 1000, _winH = 700;
    double _uiScale = 1.0;
    double _dpiScaleX = 1.0, _dpiScaleY = 1.0;

    OpenMenu _openMenu = OpenMenu::None;
    FileDialog _fileDialog;
    std::string _networkSlot;  // controller slot the open network dialog is for ("" = seed / champion)
    ConfirmDialog _confirmDialog;
    FitnessEditor _fitnessEditor;
    SkillTrainer _skillTrainer;
    TalkEditor _talkEditor;  // the Level Designer's dialog editor (open while TerrainEditor::talkOpen())
    bool talkEditorVisible() const { return _editor && TalkEditor::isVisible(*_editor); }
    bool _reopenSkillTrainer = false;

    bool _editingField = false;
    std::string _editFieldName;
    TextEdit _edit;
    int _editPartId = -1;

    MenuBar _menuBar;
    LibraryPanel _libraryPanel;
    mutable PropertiesPanel _propertiesPanel;  // layout() clamps its scroll state
    StatusBar _statusBar;
    RenderPanel _renderPanel;
    RightTab _rightTab = RightTab::Robot;
    static constexpr int kRightTabCount = 4;
    static const char* const kTabNames[kRightTabCount];
    // The strip above the right panel: the workshop's tabs, or (while the level designer is open)
    // its modes, which replace them.
    static constexpr int kMaxStrip = 6;
    bool designerOpen() const;
    RightTab activeTab() const { return designerOpen() ? RightTab::Designer : _rightTab; }
    int stripCount() const;
    const char* stripName(int i) const;
    double _tabScale = 1.0;  // tab label scale (shrinks to fit the tabs)
    UIRect _tabRects[kMaxStrip]{};
    bool _wasRunning = false;
    RightTab _tabBeforeRun = RightTab::Robot;
    void layoutRightTabs(const LayoutMetrics& lm);

    // Side panels: drag the inner edge to resize, button to collapse/expand.
    enum class PanelSide { None, Left, Right };
    PanelSide _panelDrag = PanelSide::None;
    ui::TooltipTimer _panelTip;
    UIRect panelButtonRect(const LayoutMetrics& lm, PanelSide side) const;
    PanelSide splitterAt(const LayoutMetrics& lm, double mx, double uiY) const;
    void setPanelCollapsed(PanelSide side, bool collapsed);
    void renderPanelControls(const LayoutMetrics& lm);

    bool activeFieldRect(UIRect& out) const;  // rect of the field being edited
    void tabField(int dir);  // commit and move to next/prev field
    void updateFieldValidity();
    void confirmFileDialog(const std::string& filename, bool save);  // routes by purpose
    // onMouseButton steps.
    bool panelControlsClick(bool isPress, double mx, double uiY, const LayoutMetrics& lm);
    void rightPanelClick(int button, int action, int mods, double mx, double my, const LayoutMetrics& lm);
    friend class LibraryPanel;
};

}  // namespace mech
