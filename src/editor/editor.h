#pragma once
// The robot editor: one window with a canvas (the design, or a running simulation), side panels
// and dialogs. Editor owns the window, the core objects and the run loop, and coordinates its
// components; each component owns one area's state and logic:
//
//   DesignDocument   the design, undo history, unsaved-changes tracking      (document/)
//   Selection        what is selected on the canvas                          (canvas/)
//   EditorCamera     the canvas view                                         (canvas/)
//   CanvasTools      active tool, placing items, clipboard, re-parenting     (canvas/)
//   PartManipulator  hover, handles, move / resize / rotate drags, snapping  (canvas/)
//   TerrainEditor    the terrain and terrain edit mode                       (terrain/)
//   SlotController   train target, slot files, sessions, Skills & Sessions   (training/)
//   TestDrive        hotkey-driven test of the frozen networks               (training/)
//   PreviewWindow    best-robot preview over the canvas                      (training/)
//   RobotPainter     drawing of robots and design items                      (render/)
//   ScreenshotDriver the --screenshot* flags                                 (debug/)
//
// What stays here are the steps that cut across components: selection changes, file I/O, undo,
// starting and stopping runs, input routing (editor_input.cpp) and the frame (editor_render.cpp).
#include "editor/canvas/canvas_tools.h"
#include "editor/canvas/editor_camera.h"
#include "editor/canvas/part_manipulator.h"
#include "editor/canvas/selection.h"
#include "editor/debug/screenshot_driver.h"
#include "editor/shell/game_shell.h"
#include "editor/document/design_document.h"
#include "editor/terrain/terrain_editor.h"
#include "editor/training/preview_window.h"
#include "editor/training/slot_controller.h"
#include "editor/training/test_drive.h"
#include "editor/ui/ui_manager.h"
#include "editor/ui/ui_types.h"
#include "render/render_settings.h"
#include "render/renderer.h"
#include "render/robot_painter.h"
#include "sim/simulation_runner.h"
#include <deque>
#include <string>
#include <vector>

namespace mech {

class Editor {
public:
    Editor();
    ~Editor();

    bool init(int width, int height, const char* title);
    void run();
    void shutdown();
    void quit();  // close immediately (no unsaved check)

    // ---- Core objects ----
    Renderer& renderer() { return _renderer; }
    RobotDesign& design() { return _doc.design; }
    const RobotDesign& design() const { return _doc.design; }
    SimulationRunner& runner() { return _simRunner; }  // the main window's run (or the viewed session's)
    const SimulationRunner& runner() const { return _simRunner; }
    UIManager& ui() { return _uiManager; }
    const UIManager& ui() const { return _uiManager; }
    // The Train tab's parameters, the design's gravity and the fitness function being edited.
    // Stored as entered; baseRunConfig() is what a run actually uses. `env` is not used here (the
    // course comes from the terrain editor and the slot).
    EvolutionConfig& training() { return _training; }
    const EvolutionConfig& training() const { return _training; }
    // Render tab settings (persisted to render_settings.json).
    RenderSettings& renderSettings() { return _render; }
    const RenderSettings& renderSettings() const { return _render; }
    void markRenderSettingsChanged() { _renderDirty = true; }

    // ---- Components ----
    const Selection& selection() const { return _sel; }
    CanvasTools& tools() { return _tools; }
    const CanvasTools& tools() const { return _tools; }
    PartManipulator& manipulator() { return _manip; }
    const PartManipulator& manipulator() const { return _manip; }
    TerrainEditor& terrainEditor() { return _terrainEditor; }
    const TerrainEditor& terrainEditor() const { return _terrainEditor; }
    SlotController& slots() { return _slots; }
    const SlotController& slots() const { return _slots; }
    TestDrive& testDrive() { return _testDrive; }
    const TestDrive& testDrive() const { return _testDrive; }
    PreviewWindow& preview() { return _preview; }
    const PreviewWindow& preview() const { return _preview; }
    RobotPainter& painter() { return _painter; }
    ScreenshotDriver& screenshots() { return _shot; }
    const ScreenshotDriver& screenshots() const { return _shot; }

    // ---- Selection ----
    // Changing the selection commits a pending field edit and closes the parent chooser.
    void select(SelType t, int id);
    void selectPartIds(const std::vector<int>& ids);  // one part, or several as a multi-selection
    void clearMultiSelection();
    void deleteSelected();

    // ---- Design file ----
    void newDesign();
    void saveDesign(const std::string& filename);
    void saveDesignToCurrentFile();  // Save As while untitled
    // untitled: load the contents but keep no file name, so saving asks where to save (used for
    // the startup example so it isn't overwritten). The design's embedded fitness function and
    // training parameters are always applied; applyLinks also loads the terrain / network files
    // it links to.
    void loadDesign(const std::string& filename, bool untitled = false, bool applyLinks = true);
    // What was last used with this design, written into it on save (RobotDesign::saveToFile).
    DesignLinks currentLinks() const;
    // A robot as one file (robot/robot_pack.h). Export packs the saved design file with every file
    // it links to; loadDesign() of such a file unpacks it into the profile's robots/ folder first.
    void requestExportRobot();  // File > Export Robot: asks where (the design must be saved)
    void exportRobot(const std::string& filename);
    // The design file loaded or saved last is kept in the profile ("last_robot.txt"), so the next
    // launch starts with it. Off (scripted runs): nothing is read or written.
    void setRememberRobot(bool on) { _rememberRobot = on; }
    std::string rememberedRobot() const;  // "" = none, off, or the file is gone
    std::string filename() const;  // the design's file, "" while untitled
    // File the design was last loaded from / saved to ("" = untitled; the dialog may already name another).
    const std::string& designFileOnDisk() const { return _doc.fileOnDisk; }
    std::string displayFilename() const;  // file name, or "untitled"
    bool isDirty() const { return _doc.dirty; }
    // Actions that would discard edits: prompt first when there are unsaved changes.
    void requestNew();
    void requestLoad();
    void requestOpenDesign(const std::string& file);  // that design file (or robot pack), no dialog
    void requestQuit();
    void resolveUnsavedPrompt(ConfirmDialog::Choice choice);

    // ---- Undo / redo (the design, or the terrain while in terrain edit mode) ----
    void undo();
    void redo();
    bool canUndo() const { return _doc.history.canUndo(); }
    bool canRedo() const { return _doc.history.canRedo(); }

    // ---- Fitness and network files ----
    void saveFitness(const std::string& filename);
    void loadFitness(const std::string& filename);
    // Saved networks: save the run's champion, load one to seed the next Run, or watch it drive
    // the robot without evolution.
    void saveNetwork(const std::string& filename);
    void loadNetwork(const std::string& filename);
    void watchNetwork();
    void clearNetwork();

    // ---- Simulation ----
    void startSimulation();
    void stopSimulation();
    void toggleSimulation();
    void resetSimulation();
    bool isSimRunning() const { return _simRunner.isRunning(); }
    bool isTestDriving() const { return _testDrive.isDriving(); }
    void setGravity(Vec2 g);
    // training() as a run uses it: ES with mirrored sampling gets an even population.
    EvolutionConfig baseRunConfig() const {
        EvolutionConfig cfg = _training;
        if (needsEvenPopulation(cfg)) cfg.population++;
        return cfg;
    }
    // Robot the views follow: the generation's best so far (of `runner`, default the main run).
    const Robot* liveLeader(const SimulationRunner* runner = nullptr) const;
    // Story cues of the watched attempt (terrain/level_story.h). storySkip: camera moves that began
    // before this level time are not shown. skipStoryCamera: true if a move was on (it is cut short).
    double storySkip() const { return _storySkip; }
    bool skipStoryCamera();
    void syncLiveThruster(int designThrusterId);  // a thruster edited while a run is going

    // ---- Terrain ----
    const TerrainDesign& terrain() const { return _terrainEditor.terrain(); }
    // Terrain to draw: the running sim's while it runs, else the edited one.
    const TerrainDesign& activeTerrain() const {
        return _simRunner.isRunning() ? _simRunner.terrain() : _terrainEditor.terrain();
    }
    void mirrorTerrain();  // Terrain > Mirror: flips the editor's terrain

    // ---- Properties panel (commands/property_edit.cpp) ----
    void beginEditField(const std::string& fieldName, const std::string& currentValue, int partId,
                        bool selectAll = true);
    void commitPropertyEdit(const std::string& fieldName, const std::string& value, int partId);
    void togglePartShape(int partId);  // cycles Box -> Circle -> Capsule -> Polygon

    // ---- Canvas view ----
    void resetCamera();
    void zoomIn();
    void zoomOut();
    // Mouse -> design coordinates. In the 2.5D look the design is drawn mid-walkway (designXf), so
    // this inverts that; terrain editing uses screenToCanvas (raw world).
    Vec2 screenToWorld(double sx, double sy) const;
    Vec2 screenToCanvas(double sx, double sy) const;
    Vec2 screenToWorldCursor();
    Renderer::ActorTransform designXf() const;
    // The transform the canvas draws a scenery layer with (the level designer maps the mouse back
    // through it: every layer has its own coordinates).
    SceneTransform sceneXf(const SceneLayer& layer) const;
    // Where the main canvas drew robots last frame (2.5D mid-walkway), for overlays tied to them.
    const Renderer::ActorTransform& mainActorXf() const { return _mainActorXf; }
    double worldPerPixel() const;  // design units per screen pixel
    Vec2 canvasToUi(Vec2 canvasWorld) const;  // raw world (as drawn) -> UI pixels
    Vec2 designToUi(Vec2 p) const;  // design coordinates -> UI pixels
    Vec2 lastWorldPos() const { return _lastWorldPos; }  // mouse on the canvas, design coordinates
    int windowHeight() const { return _winH; }
    void clearTrail() { _trail.clear(); }  // the leader's trail belongs to the run that was on screen

    // ---- Mouse and status ----
    bool leftMouseDown() const { return _leftDown; }
    bool rightMouseDown() const { return _rightDown; }
    // GLFW standard cursor shape wanted over the canvas (0 = default arrow); set each frame.
    int canvasCursor() const { return _canvasCursor; }
    void setCanvasCursor(int glfwCursor) { _canvasCursor = glfwCursor; }
    // A dialog (file, fitness, confirm) or menu covers the panels.
    bool uiModalOpen() const;
    // Short status-bar message (e.g. "Copied 3 parts"), shown for a few seconds.
    void showToast(const std::string& msg);
    const std::string& networkFile() const { return _networkFile; }  // last network saved / loaded ("" = none)
    std::string toast() const;

    // UI pass: objectives checklist + attempt result banner of the watched robot, inside `area`
    // (UI px). `hint` is the banner's last line (what the keys do on this screen).
    void drawLevelHud(const UIRect& area, const std::string& hint);
    int windowWidth() const { return _winW; }

    // ---- Game shell ----
    GameShell& shell() { return _shell; }
    const GameShell& shell() const { return _shell; }

    // ---- Screenshot aids (--screenshot-*) ----
    void debugShowTab(RightTab t) { _uiManager.showTab(t); }
    void debugOpenMenu(OpenMenu m) { _uiManager.setOpenMenu(m); }
    // --screenshot-camera: the canvas looks at (x, y) and shows halfH metres above and below it.
    void debugSetView(double x, double y, double halfH) {
        _cam.x = x;
        _cam.y = y;
        _cam.halfH = std::max(0.2, halfH);
    }
    void debugOpenParentChooser() { _tools.parentChooser = _sel.type == SelType::Joint ? "A" : "host"; }
    void debugHoldLeftMouse() { _leftDown = true; }  // keep drag indicators visible

private:
    // Core. Order matters: components below hold references into these, and _slots (training
    // sessions, which join their threads on destruction) must be destroyed before _simRunner.
    Renderer _renderer;
    DesignDocument _doc;
    SimulationRunner _simRunner;  // main window's run (a viewed session's runner is swapped in)
    UIManager _uiManager;
    RenderSettings _render;
    EvolutionConfig _training;
    EditorCamera _cam;
    double _storySkip = -1.0;
    bool _storyCamOn = false;  // a camera cue is moving _cam; _storyCamBase = where it goes back to
    EditorCamera _storyCamBase;
    void applyStoryCamera();
    void storyCamTouched();
    Selection _sel;

    // Components
    SlotController _slots;
    TerrainEditor _terrainEditor;
    CanvasTools _tools;
    RobotPainter _painter;
    PartManipulator _manip;
    TestDrive _testDrive;
    PreviewWindow _preview;
    ScreenshotDriver _shot;
    GameShell _shell;

    // Window and mouse
    int _winW = 1000, _winH = 700;
    int _canvasCursor = 0;
    bool _leftDown = false;
    bool _rightDown = false;  // right or middle button: panning
    Vec2 _panStartScreen;
    double _panStartCamX = 0, _panStartCamY = 0;
    Vec2 _lastWorldPos;
    bool _dragSelecting = false;  // marquee selection in progress
    Vec2 _selectStartScreen, _selectEndScreen;

    // Files, prompts and status
    std::string _networkFile;  // last network saved / loaded (design link); see networkFile()
    enum class PendingAction { None, Quit, New, Load, Open };
    PendingAction _pending = PendingAction::None;  // waiting for the unsaved-changes prompt
    std::string _pendingFile;  // PendingAction::Open: the design to open
    bool _rememberRobot = false;
    void rememberRobot(const std::string& file) const;
    std::string _toast;
    double _toastTime = -1e9;
    bool _renderDirty = false;  // render settings changed: saved on the next frame

    // Running view
    Renderer::ActorTransform _mainActorXf;
    std::deque<Vec2> _trail;  // leader chest positions, newest at back
    int _trailGeneration = -1;
    const Robot* _trailRobot = nullptr;

    // GLFW callbacks -> input routing (editor_input.cpp)
    static void glfwMouseButtonCb(GLFWwindow* w, int button, int action, int mods);
    static void glfwCursorPosCb(GLFWwindow* w, double x, double y);
    static void glfwScrollCb(GLFWwindow* w, double xoff, double yoff);
    static void glfwKeyCb(GLFWwindow* w, int key, int scancode, int action, int mods);
    static void glfwCharCb(GLFWwindow* w, unsigned int codepoint);
    static void glfwWindowCloseCb(GLFWwindow* w);
    void onMouseButton(int button, int action, int mods);
    void onCursorPos(double x, double y);
    void onScroll(double xoff, double yoff);
    void onKey(int key, int scancode, int action, int mods);
    void onChar(unsigned int codepoint);
    void canvasLeftPress(Vec2 worldPos, int mods, Vec2 mouseScreen);
    void canvasLeftRelease(Vec2 worldPos);
    void handleCanvasClick(Vec2 worldPos, int mods);
    void toggleMultiSelected(int partId);
    void setSelectionFromMarquee(Vec2 startScreen, Vec2 endScreen);
    void deleteSelectedMulti();

    // Undo and the unsaved-changes prompt
    void checkpoint();  // after an input event: record a history step if something changed
    void restoreSnapshot(const std::string& json);
    void runPending();

    // What must follow a field edit (commands/property_edit.cpp)
    void afterPartEdit(const DesignPart& p, const std::string& field);
    void afterJointEdit(DesignJoint& j, const std::string& field);
    void afterThrusterEdit(DesignThruster& t, const std::string& field);
    void applyMultiPartEdit(const std::string& field, double v);

    // The frame (editor_render.cpp)
    void render();
    void renderWorld();
    void queueContactShadows(const std::vector<int>& shown, double groundAlpha);
    void drawPopulation(const std::vector<int>& shown);
    void drawDesign();
    void drawJointToolPreview();
    void drawMarquee();
    void drawGrid(Vec2 lo, Vec2 hi);
    std::vector<int> shownRobots() const;  // robots to draw, in draw order (leader last)
    double robotAlpha(int i, const Robot* leader) const;  // opacity of population robot i
    void updateTrail();
};

}  // namespace mech
