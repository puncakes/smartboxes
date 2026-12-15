#pragma once
#include "editor/document/design_history.h"
#include "terrain/terrain.h"
#include <algorithm>
#include <string>
#include <vector>

namespace mech {

class Editor;
class Renderer;
struct AttemptResult;
struct Color;
class SimulationRunner;
class UIManager;
struct EditorCamera;

// The terrain the next run uses (also drawn behind the design), and terrain edit mode (Tab): the
// level designer, in which the canvas edits the terrain instead of the robot. A hand edit "bakes"
// a generated terrain (turns its generator off).
// terrain_editor.cpp = the terrain, its generator and the level's settings;
// terrain_edit_tools.cpp = the canvas gestures of edit mode (below "Edit mode").
class TerrainEditor {
public:
    TerrainEditor(Editor& editor, Renderer& renderer, SimulationRunner& runner, UIManager& ui, EditorCamera& camera)
        : _ed(editor), _renderer(renderer), _simRunner(runner), _uiManager(ui), _cam(camera) {}

    // ---- The terrain ----
    const TerrainDesign& terrain() const { return _terrain; }
    TerrainDesign& terrain() { return _terrain; }
    // `filename`: file the terrain was loaded from (recorded as the design's terrain link).
    void set(const TerrainDesign& t, const std::string& filename = "");
    const std::string& filename() const { return _file; }
    void clearFilename() { _file.clear(); }
    void save(const std::string& filename);
    void load(const std::string& filename);
    void changed();  // after any terrain edit: drop caches that depend on it

    // ---- Generator (Terrain tab) ----
    void setType(TerrainGenType type);  // Flat = the legacy flat ground; other types enable the generator
    // A generated training course as a whole (a campaign level's suggestion); the look is kept.
    void setCourse(const GeneratorParams& params, bool randomize);
    void newSeed();
    void adjustDifficulty(double delta);
    void cycleTileset();  // none -> underground -> ... (render-only look)
    void setTileset(const std::string& name);  // "" = flat colours, else one of tilesetNames() (the biome)
    // Generated terrains only: train on a new seed every generation.
    bool randomize() const { return _randomize; }
    void setRandomize(bool on) { _randomize = on; }
    void toggleRandomize() { _randomize = !_randomize; }
    void applyFieldEdit(const std::string& field, double value);  // Terrain tab number fields
    bool applyGeneratorField(const std::string& field, double value);  // seed / difficulty / length

    // ---- Edit mode ----
    enum class Sel { None, Vertex, Obstacle, Spawn, Finish, Zone, Item, Enemy, Prop, Spawner, Event, Npc };
    // One element of the terrain: `a` = surface / obstacle / zone / item / enemy / prop / spawner /
    // event index, `b` = vertex index. Zones, items, enemies, props, spawners and event markers
    // live in design coordinates (they are drawn at the robots' depth: Editor::designXf()),
    // everything else in raw world coordinates.
    struct Ref {
        Sel type = Sel::None;
        int a = -1, b = -1;
        bool operator==(const Ref& o) const { return type == o.type && a == o.a && b == o.b; }
    };
    bool editMode() const { return _editMode; }
    void toggleEditMode();
    // The selection: any number of elements. The single-element accessors describe it only while
    // exactly one is selected: that is when the Terrain tab shows its fields and the canvas its handles.
    const std::vector<Ref>& selection() const { return _sels; }
    int selCount() const { return (int)_sels.size(); }
    Sel selType() const { return _sels.size() == 1 ? _sels[0].type : Sel::None; }
    int selA() const { return _sels.size() == 1 ? _sels[0].a : -1; }
    int selB() const { return _sels.size() == 1 ? _sels[0].b : -1; }
    bool isSelected(const Ref& r) const { return std::find(_sels.begin(), _sels.end(), r) != _sels.end(); }
    void addObstacle();
    void addFinish();

    // ---- Placing: the Level Library (left panel in edit mode) ----
    // Arms a placing tool: the next canvas click puts that element under the mouse (Shift+click
    // keeps the tool for another one). `what`: "surface" (click its points, Enter ends), "obstacle",
    // "finish", "zone_goal" / "zone_hazard" / "zone_checkpoint" / "zone_switch", "item",
    // "enemy_target" / "enemy_turret" / "enemy_drone", "crate" / "platform" / "door"; "" = select.
    void armPlace(const std::string& what);
    const std::string& placing() const { return _place; }

    // ---- Level elements (TerrainDesign::level): zones, items, objectives ----
    // The add* calls put a new element at the middle of the view (menu, Terrain tab); objectives
    // are a list in the Terrain tab. Like any hand edit, changing them turns the generator off.
    void addZone(LevelZone::Kind kind);
    void addItem();
    void addEnemy(LevelEnemy::Kind kind);
    void cycleZoneKind();  // of the selected zone
    void cycleEnemyKind();  // of the selected enemy
    void addProp(LevelProp::Kind kind);  // crate / platform / door
    void cyclePropKind();  // of the selected prop
    void cyclePropZone();  // selected door: its switch zone (next one, then none)
    void togglePropLatch();  // selected door: stays open once opened
    // Spawners (the selected one): what it makes, and whether that stands on the ground.
    void cycleSpawnerKind();  // target -> turret -> drone -> item
    void toggleSpawnerGround();
    // Events (the selected one; a level's scripting, see terrain/level_events.h). True while the
    // terrain is a level: only then does the Level Library offer the Events category.
    bool offersEvents() const { return _terrain.level.attemptOnly; }
    void cycleEventWhen();
    void cycleEventRef();  // the zone / objective / enemy / item / event it waits for
    void cycleActionType(int index);
    void removeAction(int index);
    void moveActionUp(int index);
    void addCueAction();  // a dialog line (presentation only)
    // Actions with a point (dragged on the canvas: Handle::Point). The camera looks at the middle
    // of the view; a move starts 2 m beside the first story actor / enemy.
    void addCameraAction();
    void addMoveAction(bool enemy);
    void cycleActionTarget(int index);  // which actor / enemy a move is about; a dialog's speaker
    // Story actors (the selected one).
    void cycleNpcTint();
    void setNpcName(const std::string& name);
    void setActionText(int index, const std::string& text);
    void addObjective();  // a sensible next one: collect the items, reach a goal zone, survive
    void cycleObjectiveType(int index);
    void cycleObjectiveZone(int index);
    void toggleObjectiveOptional(int index);
    void removeObjective(int index);
    void moveObjectiveUp(int index);
    void toggleSequential();
    void cycleControl();
    void toggleAttemptOnly();
    void setLevelText(const std::string& field, const std::string& value);  // tLevelName, tLevelBrief
    // Generator: goal zone at the end of a generated course (items are the "terrainItems" field).
    void toggleGeneratorGoal();

    // ---- Designing levels ----
    void newLevel();  // a blank flat terrain, in edit mode (undo brings the old terrain back)
    // One of the player's own levels, opened for editing from the level list (also undoable).
    void editLevel(const TerrainDesign& level);
    // A playtest of the terrain as it stands was won: that is its proof (LevelData::proof).
    void noteWin(const AttemptResult& result);

    // ---- Canvas gestures (terrain_edit_tools.cpp); positions are raw world (Editor::screenToCanvas) ----
    void mouseDown(Vec2 worldPos, int mods);
    void mouseMove(Vec2 worldPos);  // every cursor move in edit mode: drags and the placing preview
    void mouseUp(Vec2 worldPos);
    bool isDragging() const { return _gesture != Gesture::None; }
    // Edit-mode keys: Ctrl+C / V / D / A, arrows (nudge), Del, Enter / Esc (placing). True = used.
    bool onKey(int key, int mods);
    void deleteSelected();
    void copySelection();
    void paste();  // at the mouse
    void duplicateSelection();
    void selectAll();  // everything but the spawn and finish markers
    // Grid snapping of drags, placing and nudging (0 = off). Holding Alt flips it for one drag.
    double snapStep() const { return _snap; }
    void cycleSnap();
    void drawOverlay();
    std::string statusText() const;  // status bar in edit mode: what is selected or being placed
    // Screenshots / scripted checks. debugSelectLevel: edit mode with zone ('z') / item ('i') /
    // enemy ('e') / prop ('p') `index` selected. debugScript: ';'-separated gestures, see
    // --screenshot-edit in AGENTS.md. False + `err`: an op that could not be read.
    void debugSelectLevel(char what, int index);
    bool debugScript(const std::string& script, std::string* err = nullptr);

    // ---- Undo (its own history: terrain edits are not design edits) ----
    DesignHistory& history() { return _history; }
    void restoreSnapshot(const std::string& json);

private:
    Editor& _ed;
    Renderer& _renderer;
    SimulationRunner& _simRunner;
    UIManager& _uiManager;
    EditorCamera& _cam;

    TerrainDesign _terrain = TerrainDesign::flatDefault();
    std::string _file;
    bool _randomize = false;
    bool _editMode = false;
    DesignHistory _history;

    // ---- Edit mode state ----
    enum class Gesture { None, Move, Handle, Marquee };
    // Handles of a single selection. Corners resize a box (the opposite corner stays put).
    // Link (events): dragged onto an element, it adds an action on that element to the event.
    enum class Handle { None, NE, NW, SW, SE, Rotate, Travel, Radius, Patrol, Link, Point };
    struct HandlePos {
        Handle handle;
        Vec2 pos;  // the element's own coordinates
        int index = 0;  // Handle::Point: which action of the event
    };
    struct Clipboard {
        std::vector<TerrainSurface> surfaces;  // whole surfaces only
        std::vector<TerrainObstacle> obstacles;
        std::vector<LevelZone> zones;
        std::vector<LevelItem> items;
        std::vector<LevelEnemy> enemies;
        std::vector<LevelProp> props;
        std::vector<LevelSpawner> spawners;
        std::vector<LevelEvent> events;
        std::vector<LevelNpc> npcs;
        Vec2 anchor;  // raw world: the middle of what was copied
        int count() const {
            return (int)(surfaces.size() + obstacles.size() + zones.size() + items.size() + enemies.size() +
                         props.size() + spawners.size() + events.size() + npcs.size());
        }
    };
    std::vector<Ref> _sels;
    Gesture _gesture = Gesture::None;
    Handle _handle = Handle::None;
    int _handleIndex = 0;  // Handle::Point: the action being dragged
    Ref _grab;  // Move: the element under the mouse (the one that snaps to the grid)
    Vec2 _downWorld, _mouseWorld;
    bool _mouseSeen = false;
    bool _marqueeAdd = false;  // Shift: the marquee adds to the selection
    bool _collapseOnUp = false;  // a click (no drag) on one of several selected elements selects just it
    bool _moved = false;  // Move: the mouse left the spot it was pressed on
    TerrainDesign _dragBase;  // the terrain when the drag began: a drag re-applies itself to it
    std::string _place;
    std::vector<Vec2> _draft;  // the surface being drawn
    double _snap = 0.1;
    Clipboard _clip;
    double _lastClickTime = -10.0;
    Ref _lastClickRef;

    double pickRadius() const;
    void selectItem(Sel t, int a = -1, int b = -1) {
        _sels.clear();
        if (t != Sel::None) _sels.push_back(Ref{t, a, b});
    }
    void handEdited();  // a manual edit turns the generator off ("baked")
    LevelObjective* objectiveAt(int index);
    bool applyLevelFieldEdit(const std::string& field, double value);  // tZone*, tItem*, tEnemy*, tLevel*, tObj*:<i>
    void addAtCamera(const std::string& what, double above);  // `above`: centre height over the ground
    static Ref createElement(TerrainDesign& into, const TerrainDesign& ground, const std::string& what, Vec2 pos);

    // terrain_edit_tools.cpp
    Vec2 toOwn(Sel type, Vec2 world) const;  // raw world -> the coordinates elements of that type live in
    Vec2 toWorld(Sel type, Vec2 own) const;
    double ownScale(Sel type) const;  // own units per world unit
    double snapNow() const;  // the grid step in force (0 = none), with the Alt override
    Ref pick(Vec2 worldPos) const;
    Handle handleAt(Vec2 worldPos, int* index = nullptr) const;
    static std::vector<HandlePos> handlesOf(const TerrainDesign& t, const Ref& r, double gap);
    bool insertVertex(Vec2 worldPos);  // Shift+click on a segment; selects the new vertex
    void moveSelection(const TerrainDesign& base, Vec2 worldDelta);  // positions = base + delta
    void dragHandle(Vec2 worldPos);
    // The link handle was dropped at worldPos: an action on the element there joins the selected event.
    void dropLink(Vec2 worldPos);
    LevelEvent* selectedEvent();
    LevelSpawner* selectedSpawner();
    LevelNpc* selectedNpc();
    void placeClick(Vec2 worldPos, bool keepTool);
    void finishSurface();
    void selectInRect(Vec2 a, Vec2 b, bool add);
    void pasteClipboard(const Clipboard& clip, Vec2 worldDelta, Vec2 levelDelta);
    bool copyTo(Clipboard& clip) const;
    void pruneSelection();  // drop references to elements that no longer exist
    void drawOutline(const TerrainDesign& t, const Ref& r, const Color& color, double width);
};

}  // namespace mech
