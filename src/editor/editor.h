#pragma once
#include "render/renderer.h"
#include "physics/physics.h"
#include "robot/robot.h"
#include "robot/robot_design.h"
#include "editor/design_history.h"
#include "sim/simulation_runner.h"
#include "sim/champion_replay.h"
#include "editor/training_session.h"
#include "render/render_settings.h"
#include "editor/ui/ui_types.h"
#include "editor/ui/ui_manager.h"
#include <string>
#include <vector>
#include <unordered_map>
#include <deque>
#include <filesystem>
#include <map>
#include <functional>

namespace mech {

// Which robot the best-robot preview window shows while simulating.
enum class PreviewMode { Live, Replay };

class Editor {
public:
    Editor();
    ~Editor();

    bool init(int width, int height, const char* title);
    // Terrain used for the next run (and drawn while editing).
    // `filename`: file the terrain was loaded from (recorded as the design's terrain link).
    void setTerrain(const TerrainDesign& t, const std::string& filename = "") {
        _terrain = t; _terrainFile = filename; _terrainHistory.reset(_terrain.toJson());
        if (!filename.empty()) _uiManager.setDialogPath(FileDialogPurpose::Terrain, filename);
    }
    const TerrainDesign& terrain() const { return _terrain; }
    // Debug: after `frames` frames (optionally starting a run first), save the
    // framebuffer to `path` as PNG and quit.
    void setScreenshot(const std::string& path, int frames, bool autoRun) { _shotPath = path; _shotFrames = frames; _shotAutoRun = autoRun; }

    // Hover: the properties panel reports the list row under the mouse each frame;
    // the canvas reports what a click would act on. Either highlights in both places.
    void setUiHover(SelType t, int id) { _uiHoverType = t; _uiHoverId = id; }
    SelType canvasHoverType() const { return _hoverType; }
    int canvasHoverId() const { return _hoverId; }
    // GLFW standard cursor shape wanted over the canvas (0 = default arrow).
    int canvasCursor() const { return _canvasCursor; }
    // Debug (--screenshot-select): select a part and, if handle >= 0, simulate
    // dragging that handle by `delta` (world units) so the indicators show.
    void debugSelectPart(int partId, int handle, Vec2 delta);
    void debugMove(SelType t, int id, Vec2 delta);                    // --screenshot-select [t|j]ID:m:DX:DY (snapped move)
    void debugSelectThruster(int thrusterId, bool drag, Vec2 delta);  // --screenshot-select tID[:DX:DY]
    void debugSelectJoint(int jointId, bool drag, Vec2 delta);        // --screenshot-select jID[:DX:DY]
    void debugSelect(SelType t, int id) { select(t, id); }            // --screenshot-select xID / yID / sID
    // --screenshot-tooltip FIELD: show that field's tooltip as if hovered.
    std::string debugTooltipField;
    // --screenshot-sessions N / --screenshot-view K:
    // train the first N skills (or slots) in background sessions at startup, then
    // view session K in the main window.
    int debugSessions = 0, debugViewSession = 0;
    std::string debugSkills;   // --screenshot-skills: open the Skills & Sessions window
    // --screenshot-test K1,K2,..: start a test drive and press the keys at evenly
    // spaced frames (a pressed hold key stays down).
    std::vector<int> debugTestKeys;
    void debugShowTab(RightTab t) { _uiManager.showTab(t); }          // --screenshot-tab
    void debugOpenMenu(OpenMenu m) { _uiManager.setOpenMenu(m); }     // --screenshot-menu
    void debugOpenParentChooser() { _parentChooser = _selType == SelType::Joint ? "A" : "host"; } // suffix ":open"
    // Flat = the legacy flat ground; other types enable the generator.
    void setTerrainType(TerrainGenType type);
    void cycleTerrainTileset();   // none -> underground -> ... (render-only look)
    void newTerrainSeed();
    // Generated terrains only: train on a new seed every generation.
    bool terrainRandomize() const { return _terrainRandomize; }

    // Terrain edit mode (Tab): canvas edits the terrain instead of the robot.
    enum class TerrainSel { None, Vertex, Obstacle, Spawn, Finish };
    bool terrainEditMode() const { return _terrainEdit; }
    void toggleTerrainEdit();
    void addTerrainObstacle();
    void addTerrainFinish();
    TerrainSel terrainSelType() const { return _tsel; }
    int terrainSelA() const { return _tselA; }   // surface or obstacle index
    int terrainSelB() const { return _tselB; }   // vertex index
    void applyEditForTerrain(const std::string& f, double d);
    void toggleTerrainRandomize() { _terrainRandomize = !_terrainRandomize; }
    void adjustTerrainDifficulty(double delta);
    void showTerrainSaveDialog() { _uiManager.showTerrainSaveDialog(); }
    void showTerrainLoadDialog() { _uiManager.showTerrainLoadDialog(); }
    void saveTerrain(const std::string& filename);
    void loadTerrain(const std::string& filename);
    const std::string& terrainFilename() const { return _terrainFile; }
    void run();
    void shutdown();

    // Called by UIManager (friend)
    void select(SelType t, int id);
    void deleteSelected();
    void newDesign();
    void saveDesign(const std::string& filename);
    // untitled: load the contents but keep no file name, so saving asks where to
    // save (used for the startup example so it isn't overwritten).
    // The design's embedded fitness function is always applied; applyLinks also
    // loads the terrain / network files it links to.
    void loadDesign(const std::string& filename, bool untitled = false, bool applyLinks = true);
    // Files last used with this design, written into it on save (RobotDesign::saveToFile).
    DesignLinks currentLinks() const;
    void saveDesignToCurrentFile(); // last file saved/loaded via a dialog
    void quit();                    // close immediately (no unsaved check)

    // Actions that would discard edits: prompt first when there are unsaved changes.
    void requestNew();
    void requestLoad();
    void requestQuit();
    void resolveUnsavedPrompt(ConfirmDialog::Choice choice);
    bool isDirty() const { return _dirty; }

    // Undo/redo of design edits (snapshot based, see DesignHistory).
    void undo();
    void redo();
    bool canUndo() const { return _history.canUndo(); }
    bool canRedo() const { return _history.canRedo(); }
    void showSaveDialog();
    void showLoadDialog();
    void showFitnessEditor();
    void showFitnessSaveDialog();
    void showFitnessLoadDialog();
    void saveFitness(const std::string& filename);
    void loadFitness(const std::string& filename);
    // Saved networks: save the run's champion, load one to seed the next Run,
    // or watch it drive the robot without evolution.
    void showNetworkSaveDialog();
    void showNetworkLoadDialog();
    void saveNetwork(const std::string& filename);
    void loadNetwork(const std::string& filename);
    void watchNetwork();
    void clearNetwork();
    void setTool(Tool t);
    void toggleSimulation();
    void resetSimulation();
    void setGravity(Vec2 g);
    void resetCamera();
    void zoomIn();
    void zoomOut();
    void commitPropertyEdit(const std::string& fieldName, const std::string& value, int partId);
    void beginEditField(const std::string& fieldName, const std::string& currentValue, int partId, bool selectAll = true);
    void togglePartShape(int partId);   // cycles Box -> Circle -> Capsule -> Polygon
    // Copy/paste of the selected part(s) with their joints and attachments
    // (editor_actions.cpp). atCursor: paste centred on the mouse if it is over the canvas.
    void copySelection();
    void pasteClipboard(bool atCursor);
    void duplicateSelection();
    void selectAll();
    // Short status-bar message (e.g. "Copied 3 parts"), shown for a few seconds.
    void showToast(const std::string& msg);
    Vec2 screenToWorldCursor();
    void setParent(const std::string& slot, int partId);
    const std::string& parentChooserSlot() const { return _parentChooser; }
    const std::string& pickParentSlot() const { return _pickParentSlot; }
    // Parent part ids of the current selection: A (or host) and B (joints), -1 if none.
    void selectionParents(int& parent, int& child) const;
    std::string toast() const;
    // Properties-panel "act:<name>" buttons (editor_actions.cpp).
    void designAction(const std::string& name);
    bool designActionOn(const std::string& name) const;

    // Controllers: subsystems, skill libraries, master networks (editor_controllers.cpp).
    // The train target is the one network a Run evolves; every other network
    // of the design is frozen. While a skill is the target, the fitness
    // function shown/edited is that skill's own (the design's is kept aside).
    const TrainTarget& trainTarget() const { return _trainTarget; }
    void setTrainTarget(const TrainTarget& t);
    // Network file of a controller slot ("" if unset).
    std::string slotFile(const TrainTarget& slot) const;
    // Pick (load) a file for a slot, or save the run's champion into it (save = true).
    void setSlotFile(const std::string& slotSpec, const std::string& path, bool save);
    // Subsystem owning the current selection (-1: nothing assignable selected).
    int selectionSubsystem() const;
    // The design's own fitness function (not a skill's being edited).
    const FitnessConfig& designFitness() const;

    // Training sessions (editor_sessions.cpp): background runs, each evolving
    // one slot of a design snapshot on its own thread. One can be viewed in the
    // main window (its runner is swapped into _simRunner) or in the preview.
    SessionManager& sessions() { return _sessions; }
    const SessionManager& sessions() const { return _sessions; }
    // Start a background session for a slot (watch = play its saved network).
    TrainingSession* startSession(const TrainTarget& slot, bool watch);
    void viewSession(int id);       // main window shows the session
    void backToDesign();            // main window back to the editable design
    void sendRunToBackground();     // main window's own run becomes a session
    // Train-tab buttons ("skills", "ses:design", "ses:background", "terrainMirror").
    bool sessionAction(const std::string& a);

    // Skills & Sessions window (ui_skill_trainer.cpp). `select`: a slot spec
    // ("main:skill:walk") or "s<id>" to preselect a row; "" keeps the last one.
    void openSkillTrainer(const std::string& select = "");
    int skillsController() const { return _skillsSub; }
    void setSkillsController(int id);
    std::vector<TrainTarget> controllerSlots(int subId) const;   // master + skills, or the single network
    TrainTarget addSkill();                         // to the window's controller; returns the new slot
    void removeSkill(const TrainTarget& slot);
    // Moves the slot's network file to <file>.bak (the path stays set), so the
    // next training starts from random networks.
    void resetSlotNetwork(const TrainTarget& slot);
    bool renameSkill(const TrainTarget& slot, const std::string& name);
    // A slot's course (SlotSetup: a skill's, or its subsystem's for the single /
    // master network). Flipping mirrors this slot's course only.
    void useEditorTerrainForSlot(const TrainTarget& slot);
    void useDesignTerrainForSlot(const TrainTarget& slot);
    void flipSlotTerrain(const TrainTarget& slot);
    bool slotHasOwnTerrain(const TrainTarget& slot) const;
    bool slotTerrainFlipped(const TrainTarget& slot) const;
    bool slotCanRandomize(const TrainTarget& slot) const;   // its course is generated
    bool slotHasOwnFitness(const TrainTarget& slot) const;
    // A slot's own training parameters (off = the Train tab's). Turning them on
    // copies the current ones; every edit below turns them on.
    bool slotHasOwnTraining(const TrainTarget& slot) const;
    void setSlotOwnTraining(const TrainTarget& slot, bool on);
    void setSlotTrainingField(const TrainTarget& slot, const std::string& field, double v);  // trainPop/Gens/Dur/Step/Grav
    void cycleSlotStrategy(const TrainTarget& slot);
    void toggleSlotTerrainRandomize(const TrainTarget& slot);
    int trainUntrained();                           // sessions for every untrained skill; returns how many
    void editSlotFitness(const TrainTarget& slot);  // Fitness editor bound to the slot
    TrainingSession* sessionForSlot(const TrainTarget& slot);   // newest session of this design's slot
    void stopSession(int id);
    void restartSession(int id);
    void closeSession(int id);
    void saveSessionBest(int id);
    // On design save: copy slot files from the previous default folder ("networks/"
    // while untitled, "<old>_networks/" after Save As) into this file's folder.
    void relocateSlotFiles(const std::string& designFile);
    // On design save: write every trained-but-unsaved champion (sessions and the
    // main run) to its slot file, so the design's skills are saved with it.
    void saveSlotNetworks(const std::string& designFile);
    void watchSessionInMain(int id);                // closes the window, views the session
    // Draws session `id` (its leader, or its best's replay) into `r` (UI px).
    void drawSessionView(int id, bool replay, const UIRect& r);
    // Fitness / terrain a slot trains with (a skill's own, else the design's).
    FitnessConfig slotFitness(const TrainTarget& slot) const;
    TerrainDesign slotTerrain(const TrainTarget& slot, std::string* desc = nullptr) const;
    // Everything a run of the slot uses but the terrain: training parameters,
    // gravity, fitness, "new seed each generation" (env).
    EvolutionConfig slotConfig(const TrainTarget& slot) const;
    // One line: strategy, population, generations, timing, gravity, course.
    static std::string slotSetupSummary(const EvolutionConfig& c, const TerrainDesign& t);
    // +1 / -1 when the slot's fitness rewards moving right / left but its
    // terrain's finish lies the other way; 0 when they agree.
    int slotDirectionMismatch(const TrainTarget& slot) const;
    // Metadata of a network file (fitness, generation), cached by mtime; null if missing.
    const NetworkFileInfo* slotFileInfo(const std::string& path) const;
    // Terrain > Mirror: flips the editor's terrain.
    void mirrorTerrain();

    // Test drive (editor_test_drive.cpp): the design runs with every network
    // frozen while hotkeys (RobotDesign::testKeys) pick which skill / network
    // file drives each controller; RobotDesign::testDefaults drives it otherwise.
    // Keys and defaults are edited from the test panel while driving.
    void startTestDrive();
    bool isTestDriving() const { return _simRunner.isRunning() && _simRunner.isTest(); }
    // What a controller's keys can pick, in panel order: row 0 = auto (master
    // decides / own network), then its skills, then its network files.
    // target.key is 0 while the row has no key.
    struct TestRow { std::string label; TestKey target; };
    std::vector<TestRow> testRows(int subsystem) const;
    std::string testKeyLabel(const TestKey& k) const;        // "main: walk"
    std::string testDefaultLabel(int subsystem) const;       // "Master decides", "walk", "None (idle)"
    std::string testDriverLabel(int subsystem, bool* byKey) const;   // who drives it right now
    int testDefaultChooser() const { return _testDefaultOpen; }      // controller whose list is open (-1)
    bool capturingTestKey() const { return _testCapture.active; }
    bool capturingTestKeyFor(const TestKey& target) const;
    void cancelTestKeyCapture();
    bool testKeyActive(const TestKey& k) const;   // driving right now

    // Best-robot preview window
    void togglePreview() { _previewVisible = !_previewVisible; }
    void resetPreviewWindow() { _render.previewW = _render.previewH = -1; _renderDirty = true; }
    void cyclePreviewMode() {
        _previewMode = (_previewMode == PreviewMode::Live) ? PreviewMode::Replay : PreviewMode::Live;
    }
    bool isPreviewVisible() const { return _previewVisible; }
    PreviewMode previewMode() const { return _previewMode; }

    // Render tab settings (persisted to render_settings.json)
    RenderSettings& renderSettings() { return _render; }
    const RenderSettings& renderSettings() const { return _render; }
    void markRenderSettingsChanged() { _renderDirty = true; }
    void showRenderOptions() { _uiManager.showRenderTab(); }
    // Robot no longer updating fitness (or fallen, if the render settings say so).
    bool isRobotDead(const Robot& r) const {
        return r.scoringStopped() || (_render.fallenIsDead && r.fallen());
    }

    // Accessors for UI manager
    Renderer* renderer() { return &_renderer; }
    RobotDesign* getDesign() { return &_design; }
    const RobotDesign* getDesign() const { return &_design; }
    SimParams* getSimParams() { return &_simParams; }
    const SimParams* getSimParams() const { return &_simParams; }
    SimulationRunner* getSimRunner() { return &_simRunner; }
    const SimulationRunner* getSimRunner() const { return &_simRunner; }
    SelType getSelType() const { return _selType; }
    int getSelId() const { return _selId; }
    const std::vector<int>& getMultiSelectedIds() const { return _multiSelectedIds; }
    Tool getTool() const { return _tool; }
    Tool& getToolRef() { return _tool; }
    int getJointFirstBody() const { return _jointFirstBody; }
    // Library preset placed by Tool::PlacePreset ("preset_tail", ...).
    void setPreset(const std::string& id) { _presetId = id; }
    const std::string& presetId() const { return _presetId; }
    Vec2 getLastWorldPos() const { return _lastWorldPos; }
    bool isSimRunning() const { return _simRunner.isRunning(); }
    bool isEditingField() const;
    // A dialog (file, fitness, confirm) or menu covers the panels.
    bool uiModalOpen() const;
    std::string getEditFieldName() const;
    TextEdit* fieldEdit();
    int getEditPartId() const;
    std::string getFilename() const;          // "" while untitled
    std::string displayFilename() const;      // file name, or "untitled"
    UIManager& uiManager() { return _uiManager; }

    friend class UIManager;
    friend class PropertiesPanel;
    friend class MenuBar;
    friend class LibraryPanel;
    friend class StatusBar;

private:
    // Core
    Renderer _renderer;
    RobotDesign _design;
    SimulationRunner _simRunner;   // main window's run (a viewed session's runner is swapped in)
    SessionManager _sessions;      // after _simRunner: joins its threads first
    int _skillsSub = 0;            // Skills & Sessions window controller
    DesignSubsystem* skillsSub();  // that controller (falls back to main)
    Vec2 _sessionCam;              // its live view camera
    bool _sessionCamValid = false;
    int _sessionCamId = -1;
    mutable std::map<std::string, TerrainDesign> _slotTerrainCache;   // slot courses by "file:"/"fileflip:"/"gen:"/"design:" key
    // Applies `edit` to the slot's own training parameters (turning them on first).
    void editSlotTraining(const TrainTarget& slot, const std::function<void(EvolutionConfig&)>& edit);
    mutable std::map<std::string, std::pair<std::filesystem::file_time_type, NetworkFileInfo>> _fileInfoCache;
    UIManager _uiManager;

    // Terrain being edited; copied into the runner when a run starts.
    TerrainDesign _terrain = TerrainDesign::flatDefault();
    std::string _terrainFile;
    std::string _networkFile;   // last network saved/loaded (design link)
    std::string _designFileOnDisk;  // file the design was last loaded from / saved to ("" = untitled)
    int _mainSavedVersion = -1;     // _simRunner champion version already written to its slot
    bool _terrainRandomize = false;
    bool _terrainEdit = false;
    TerrainSel _tsel = TerrainSel::None;
    int _tselA = -1, _tselB = -1;
    bool _tdragging = false;
    Vec2 _tdragOffset;
    DesignHistory _terrainHistory;
    double terrainPickRadius() const { return std::max(0.06, _camHalfH * 0.02); }
    void terrainMouseDown(Vec2 worldPos, int mods);
    void terrainMouseDrag(Vec2 worldPos);
    void terrainDeleteSelected();
    void terrainSelect(TerrainSel t, int a = -1, int b = -1) { _tsel = t; _tselA = a; _tselB = b; }
    void terrainHandEdited(); // a manual edit turns the generator off ("baked")
    void restoreTerrainSnapshot(const std::string& json);
    void drawTerrainEditOverlay();
    std::string _shotPath;
    int _shotFrames = 0;
    bool _shotAutoRun = false;
    bool _shotCapture = false;
    void saveScreenshot(const std::string& path);
    void terrainChanged(); // after any terrain edit: frame it if a run would use it
    // Terrain to draw: the running sim's while it runs, else the edited one.
    const TerrainDesign& activeTerrain() const { return _simRunner.isRunning() ? _simRunner.terrain() : _terrain; }

    // Camera
    double _camX = 0.0, _camY = 1.0;
    double _camHalfH = 7.0;
    double _projLeft=0, _projRight=0, _projBottom=0, _projTop=0;

    // Selection
    SelType _selType = SelType::None;
    int _selId = -1;
    std::vector<int> _multiSelectedIds;
    std::unordered_map<int, Vec2> _dragStartMultiPos;
    std::unordered_map<int, Vec2> _dragStartJointAnchors;
    int _pendingMultiClickId = -1;
    bool _pendingCtrl = false;
    bool _hasDraggedMulti = false;

    // Tool
    Tool _tool = Tool::Select;
    int _jointFirstBody = -1;
    std::string _presetId;
    std::string _clipboard;      // copied fragment (design JSON with a clipboard marker)
    int _pasteCount = 0;         // consecutive pastes without the cursor, for the offset
    std::string _toast;
    double _toastTime = -1e9;
    void selectPartIds(const std::vector<int>& ids);
    // Parent editing for the selected joint/attachment (editor_actions.cpp).
    // Slots: "A" / "B" (joint bodies) or "host" (attachment parent).
    std::string _parentChooser;   // slot whose inline part list is open ("" = none)
    std::string _pickParentSlot;  // slot waiting for a canvas click ("" = off)

    // Dragging / panning
    bool _leftDown = false;
    bool _draggingPart = false;
    bool _dragSelecting = false;
    Vec2 _dragStartWorld;
    Vec2 _dragStartPartPos;
    Vec2 _lastWorldPos;
    Vec2 _selectStartScreen;
    Vec2 _selectEndScreen;
    bool _rightDown = false;
    double _panStartCamX=0, _panStartCamY=0;
    Vec2 _panStartScreen;

    // Hover + part handles (editor_handles.cpp)
    SelType _hoverType = SelType::None;  int _hoverId = -1;    // canvas
    SelType _uiHoverType = SelType::None; int _uiHoverId = -1; // properties row
    int _canvasCursor = 0;
    enum class DragMode { None, Move, Resize, Rotate };
    DragMode _dragMode = DragMode::None;
    enum class HandleKind { Corner, Edge, Radius, Rotate, Vertex };
    struct PartHandle { int id; HandleKind kind; Vec2 sign; Vec2 world; }; // id stable per handle; sign: local axis signs (-1/0/1)
    int _hoverHandle = -1;
    int _dragHandle = -1;
    DesignPart _dragStartPart;
    double _dragStartMouseAngle = 0.0;
    std::unordered_map<int, Vec2> _dragStartThrusterOff, _dragStartSensorOff, _dragStartRayOff, _dragStartScanOff;
    // Selected thruster's rotate handle (handle id kThrusterRotateHandle).
    static constexpr int kThrusterRotateHandle = 10;
    // Selected piston/wheel joint's slide-axis handle.
    static constexpr int kJointAxisHandle = 11;
    // Polygon vertex i has handle id kVertexHandleBase + i.
    static constexpr int kVertexHandleBase = 20;
    double _dragStartAxis = 0.0;
    std::vector<Vec2> _dragStartVerts;
    bool jointAxisHandle(Vec2& anchor, Vec2& handle) const; // world positions
    void drawJointAxisHandle();
    void drawParentLinks(); // selected joint/attachment: outline + link to its parent(/child)
    Vec2 _dragStartThrusterDir;
    bool thrusterRotateHandle(Vec2& base, Vec2& tip, Vec2& handle) const; // world positions
    void drawThrusterHandle();
    double worldPerPixel() const;
    std::vector<PartHandle> partHandles(const DesignPart& p) const;
    int pickHandle(Vec2 worldPos) const;            // handle id on the selected part, or -1
    static const PartHandle* findHandle(const std::vector<PartHandle>& hs, int id);
    bool hitSelected(Vec2 worldPos) const;          // click lands on the current selection
    bool pickAny(Vec2 worldPos, SelType& t, int& id) const; // same order as handleCanvasClick
    void beginMoveDrag(Vec2 worldPos);
    void beginHandleDrag(int handle, Vec2 worldPos);
    void updateHandleDrag(Vec2 worldPos, bool shift);
    void updateHover();
    void drawHoverHighlight();
    void drawPartHandles();
    void drawDragLabel();                           // UI pass

public:
    // Move-drag snapping to other parts' sides (editor_snap.cpp); Alt drags freely.
    struct SnapBox { double minX = 0, maxX = 0, minY = 0, maxY = 0; };   // design coords
private:
    struct SnapGuide { int axis; double at, from, to; };   // axis 0: line x = at, y from..to
    struct SnapGap { int axis = -1; int dSide = 0, tSide = 0; double a = 0, b = 0, across = 0, value = 0; }; // a..b along axis; sides 0 = min, 1 = max
    std::vector<SnapBox> _snapTargets;   // every part not being dragged, at drag start
    SnapBox _snapDragBox;                // dragged part(s) at drag start
    bool _snapHasBox = false;
    bool _snapFree = false;              // Alt held at the last update
    bool _snapStarted = false;           // moved past the click threshold
    std::vector<SnapGuide> _snapGuides;
    SnapGap _snapGap[2];
    double snapStep() const;             // gap step for the current zoom
    bool snapDisabled() const;
    void beginSnap();                    // after the drag-start state is captured
    Vec2 snapMove(Vec2 rawDelta);        // snapped drag delta
    bool snapShowing() const;
    bool snapPointDrag() const;          // dragging a joint anchor / attachment
    void drawSnapGuides();               // design space
    void drawSnapLabels();               // UI pass
    std::string moveDragLabel() const;
    Vec2 designToUi(Vec2 p) const;

    // Window size
    int _winW=1000, _winH=700;

    // Simulation params
    SimParams _simParams;

    // Controllers (editor_controllers.cpp)
    TrainTarget _trainTarget;
    FitnessConfig _designFitness;   // the design's fitness while _skillFitnessActive
    bool _skillFitnessActive = false; // _simParams.fitness is the target skill's
    std::string _skillFitnessLoaded;  // its JSON when activated (store only real edits)
    bool controllerAction(const std::string& a);        // true if handled
    bool controllerActionOn(const std::string& a, bool& on) const;
    void applyEditForSubsystem(const std::string& f, const std::string& value);
    void storeSkillFitness();       // _simParams.fitness -> the target skill (if one)
    void deactivateSkillFitness(bool store); // back to the design's fitness
    void resetTrainTarget();        // after loading / new design
    void refreshTrainTarget();      // after undo/redo or structure edits
    void assignSelectionToSubsystem(int subId);
    void saveChampionToTarget();
    void watchTarget();             // play the target's saved network with the rest frozen
    // Test drive state (editor_test_drive.cpp)
    struct TestCapture { bool active = false; TestKey key; };
    TestCapture _testCapture;        // waiting for the key to bind (key.key = 0)
    TestCapture _testCapturePrev;    // capture cancelled by the current mouse click
    int _testDefaultOpen = -1;       // controller whose default list is open
    std::map<int, int> _testLatched; // controller (subsystem id) -> latched key
    std::vector<int> _testHeld;      // hold keys down, in press order
    std::vector<int> _debugDown;     // --screenshot-test: keys pressed by the test aid (stay down)
    bool testFileUsable(int subsystem, const std::string& path);   // toasts why not
    bool testDriveSlotFile(const std::string& spec, const std::string& path);   // file dialog result
    void finishTestKeyCapture(int key);
    void removeTestKey(int key);
    void dropStaleTestKeys();
    void refreshTestDrive();        // reload the running test's networks
    bool onTestKeyCapture(int key, int action);   // onKey hooks; true = consumed
    bool testDriveKey(int key, int action);
    bool testDriveAction(const std::string& a);   // "act:test*"
    bool testDriveActionOn(const std::string& a, bool& on) const;
    void updateTestDrive();         // per frame: defaults + keys -> manual overrides
    void drawSubsystemItems(int subId, double alpha);   // canvas tint of a subsystem's items
    void drawSkillLabels();         // UI pass: active skills above the leader

    // Undo history and unsaved-changes tracking
    enum class PendingAction { None, Quit, New, Load };
    DesignHistory _history;
    std::string _savedJson;   // design JSON at the last save/load/new
    bool _dirty = false;
    PendingAction _pending = PendingAction::None;
    void checkpoint();        // record a history step if the design changed
    void refreshDirty();
    void resetHistory();      // new baseline after New / Load / startup
    void restoreSnapshot(const std::string& json);
    void runPending();

    // Best-robot preview window
    bool _previewVisible = true;
    PreviewMode _previewMode = PreviewMode::Live;
    ChampionReplay _replay;
    Vec2 _previewCam;
    bool _previewCamValid = false;
    // Clickable chrome rects (UI pixel space, origin bottom-left), refreshed each frame.
    UIRect _previewRect{}, _previewLiveTab{}, _previewReplayTab{}, _previewCloseBtn{};
    std::string _previewInfo;      // title-strip text, built by renderPreview
    void drawSessionBanner();
    bool fitMainRunToWorldBudget(const EvolutionConfig& cfg);
    bool _previewDrawn = false;
    // Moving (title bar) / resizing (edges, corners) the preview window.
    enum PreviewEdge { EdgeL = 1, EdgeR = 2, EdgeB = 4, EdgeT = 8 };
    bool _previewDragging = false;
    int _previewDragEdges = 0;          // 0 = move, else PreviewEdge bits
    Vec2 _previewDragStart;             // mouse (UI px) at press
    UIRect _previewDragRect0{};
    int previewEdgesAt(double mx, double uiY) const;
    bool previewTitleAt(double mx, double uiY) const;
    void updatePreviewDrag(double mx, double uiY);

    // Render settings + overlay state
    RenderSettings _render;
    bool _renderDirty = false;
    std::deque<Vec2> _trail;       // leader chest positions, newest at back
    int _trailGeneration = -1;
    const Robot* _trailRobot = nullptr;

    // GLFW callbacks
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

    // Helpers
    // Mouse -> design coordinates. In the 2.5D look the design is drawn mid-walkway
    // (designXf), so this inverts that; terrain editing uses screenToCanvas (raw world).
    Vec2 screenToWorld(double sx, double sy) const;
    Vec2 screenToCanvas(double sx, double sy) const;
    Renderer::ActorTransform designXf() const;
    void updateProjection();

    void startSimulation();
    void stopSimulation();

    void handleCanvasClick(Vec2 worldPos, int mods);
    void handleMarqueeEnd();
    void updateDrag(Vec2 worldPos);
    void deleteSelectedMulti();
    bool isPartMultiSelected(int id) const;
    void clearMultiSelection();
    void setSelectionFromMarquee(Vec2 startScreen, Vec2 endScreen);
    void applyEditForPart(DesignPart* p, const std::string& f, double d);
    void applyEditForJoint(DesignJoint* j, const std::string& f, double d);
    void applyEditForThruster(DesignThruster* t, const std::string& f, double d);
    void applyEditForSensor(DesignSensor* s, const std::string& f, double d);
    void applyEditForRaySensor(DesignRaySensor* s, const std::string& f, double d);
    void applyEditForScanner(DesignScanner* s, const std::string& f, double d);
    void applyEditForBrain(const std::string& f, double d);
    void applyEditForGlobal(const std::string& f, double d);
    void syncLiveThruster(int designThrusterId);

    // Unified draw helpers — shared between sim mode and editor mode so bodies,
    // joints, thrusters and sensors are drawn from a single code path.
    void drawBody(const Body& b, double r, double g, double bb, double a);
    void drawBodyOutline(const Body& b, double r, double g, double bb, double a, double thickness);
    void drawDesignPart(const DesignPart& p, double r, double g, double bb, double a);
    void drawDesignPartOutline(const DesignPart& p, double r, double g, double bb, double a, double thickness);
    void drawJoint(Vec2 anchorA, Vec2 anchorB, double r, double g, double bb, double a,
                   double thickness = 1.0);
    void drawThruster(Vec2 pos, Vec2 dir, double force, bool selected = false, double alphaMul = 1.0);
    void drawSliderJoint(Vec2 anchorA, Vec2 anchorB, double axisWorldAngle, bool wheel, double a);
    void drawScannerGizmo(const DesignScanner& s, bool selected, double alpha);
    void drawSensor(Vec2 pos, double radius, double r, double g, double bb, double a);
    // Design-time fan gizmo for a ray sensor.
    void drawRaySensorGizmo(const DesignRaySensor& s, bool selected, double alpha);
    // Live rays of a simulated robot (VisionRays layer).
    void drawRobotRays(const Robot& robot, double alphaMul);
    // Joints, thrusters and contact sensors (green while touching) of a simulated robot.
    // alphaMul fades the whole robot (non-leader "ghosts").
    void drawRobotSimDetails(const Robot& robot, double alphaMul = 1.0);
    // Bodies of a simulated robot, coloured per RenderSettings::colorMode.
    void queueRobotShadow(const Robot& robot, double alphaMul);   // 2.5D contact shadows (before drawTerrain)
    std::vector<int> shownRobots() const;   // running view: robots to draw, in draw order (leader last)
    double robotAlpha(int i, const Robot* leader) const;   // running view: opacity of population robot i
    Renderer::ActorTransform _mainActorXf;  // where the main canvas drew robots (2.5D mid-walkway)
    void drawRobotBodies(const Robot& robot, bool highlight, double alphaMul,
                         double fitNorm, int index, bool replayTint = false, bool dead = false);
    // Velocity / centre-of-mass overlays for one robot.
    void drawRobotOverlays(const Robot& robot, double alphaMul);
    void updateTrail();

    // Rendering
    void render();
    void renderWorld();
    const Robot* liveLeader(const SimulationRunner* runner = nullptr) const;
    UIRect previewRect() const;
    void renderPreview();
    void drawRunView(const SimulationRunner& run, const Robot* robot, bool replay, const UIRect& r, Vec2& cam, bool& camValid);
    void renderPreviewChrome();
    bool handlePreviewClick(double mx, double uiY);
};

} // namespace mech

namespace mech {
// File for a controller slot that has none yet: "<design>_networks/<sub>[_master|_<skill>].json".
std::string defaultSlotPath(const RobotDesign& d, const std::string& designFile, const TrainTarget& t);
} // namespace mech
