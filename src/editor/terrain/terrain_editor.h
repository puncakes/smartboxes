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
    enum class Sel { None, Vertex, Obstacle, Spawn, Finish, Zone, Item, Enemy, Prop, Spawner, Event, Npc, Decor };
    // One element of the terrain: `a` = surface / obstacle / zone / item / enemy / prop / spawner /
    // event / scenery object index, `b` = vertex index. A scenery object (Decor) lives in the
    // coordinates of its layer (Editor::sceneXf). Zones, items, enemies, props, spawners and event markers
    // live in design coordinates (they are drawn at the robots' depth: Editor::designXf()),
    // everything else in raw world coordinates.
    struct Ref {
        Sel type = Sel::None;
        int a = -1, b = -1;
        bool operator==(const Ref& o) const { return type == o.type && a == o.a && b == o.b; }
    };
    bool editMode() const { return _editMode; }
    void toggleEditMode();
    // The Level Designer's modes: each shows its own palette (left), its own page (right) and
    // makes only its own elements pickable on the canvas; the rest is drawn dimmed.
    //   Ground   = surfaces, obstacles, the spawn / finish markers, generator and biome
    //   Gameplay = zones, pickups, enemies, objects, spawners, objectives and attempt rules
    //   Scenery  = draw layers and the pictures placed on them (a look only)
    //   Story    = story actors, events and trigger zones
    //   Settings = name, briefing, check, playtest, save (nothing is pickable)
    enum class Mode { Ground, Gameplay, Scenery, Story, Settings };
    static constexpr int kModeCount = 5;
    static const char* modeLabel(Mode m);  // "Ground", ...
    static const char* modeName(Mode m);  // "ground", ... (scripts)
    Mode mode() const { return _mode; }
    void setMode(Mode m);
    Mode modeOf(const Ref& r) const;  // the mode that edits that element
    bool inMode(const Ref& r) const { return _mode != Mode::Settings && modeOf(r) == _mode; }
    static Mode modeOfPlace(const std::string& what);  // the mode whose palette lists that element
    // "z3" / "i0" / "e1" / "p2" / "o0" / "w1" / "t0" / "n2" / "vS.V" / "spawn" / "finish" (the
    // --screenshot-edit REFs): selected alone, its mode opened; `centre` moves the view onto it.
    bool selectTag(const std::string& tag, bool centre);

    // Pick lists of the right panel (Builder::chooserRow): at most one is open, by its id.
    const std::string& chooser() const { return _chooser; }
    void toggleChooser(const std::string& id) { _chooser = _chooser == id ? std::string() : id; }
    void closeChooser() { _chooser.clear(); }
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
    // The same settings by value (the pick lists; the cycle* calls above step through these).
    void setZoneKind(LevelZone::Kind kind);
    void setEnemyKind(LevelEnemy::Kind kind);
    void setPropKind(LevelProp::Kind kind);
    void setPropZone(int zoneId);  // 0 = none
    void setSpawnerKind(int kind);  // an enemy kind, or kLevelEnemyKindCount = collectibles
    void setEventWhen(LevelEvent::When when);
    void setEventRef(int ref);
    std::vector<int> eventRefChoices() const;  // what the selected event may wait for, in order
    void setActionType(int index, LevelAction::Type type);  // Show <-> Hide
    // What an action is about: 'e' enemy, 'i' item, 'n' story actor, 'w' spawner + its id; id 0 with
    // a dialog = no speaker. Refused when the action cannot be about that kind of thing.
    void setActionTarget(int index, char kind, int id);
    // A new action of the selected event: "dialog", "camera", "moveNpc", "moveEnemy", "show",
    // "hide", "spawn" (the last three start on the first element they can name).
    void addAction(const std::string& what);
    void setObjectiveType(int index, LevelObjective::Type type);
    void setObjectiveZone(int index, int zoneId);
    void setControl(LevelControl control);
    void setNpcTint(int tint);
    void setAttemptOnly(bool on);
    void setLevelUse(const std::string& use);  // "course", "level" or "location"
    // A location's shops (Story page): `index` into LevelData::shops, `item` into the shop's stock.
    void addShop();
    void removeShop(int index);
    void setShopText(int index, const std::string& field, const std::string& value);  // "id", "name", "stock"
    void addShopItem(int index, const std::string& term);  // "part:ID", "robot:PACK", "skill:PACK:SKILL"
    void removeShopItem(int index, int item);
    void setShopPrice(int index, int item, int price);  // below 0 = the default price
    void setNpcArt(const std::string& art);  // the selected actor's character sheet ("" = a simple figure)
    void setZoneText(const std::string& field, const std::string& value);  // tZoneName, tZoneTarget of the selected zone
    void setLevelText(const std::string& field, const std::string& value);  // tLevelName, tLevelBrief
    // Generator: goal zone at the end of a generated course (items are the "terrainItems" field).
    void toggleGeneratorGoal();

    // ---- Scenery (scenery_edit.cpp): draw layers and the pictures on them ----
    // The layer new pictures go to (its id; 0 while the scene has no layer). Hidden and locked are
    // the designer's own switches and are not saved: a hidden layer is not drawn on the canvas, a
    // locked one is drawn but cannot be picked.
    int activeLayer() const;
    void setActiveLayer(int id);
    bool layerHidden(int id) const { return std::find(_hiddenLayers.begin(), _hiddenLayers.end(), id) != _hiddenLayers.end(); }
    bool layerLocked(int id) const { return std::find(_lockedLayers.begin(), _lockedLayers.end(), id) != _lockedLayers.end(); }
    void toggleLayerHidden(int id);
    void toggleLayerLocked(int id);
    const std::vector<int>& hiddenLayers() const { return _hiddenLayers; }
    void addLayer();  // after the active one, in its slot; becomes the active one
    void removeLayer(int id);  // with everything on it
    void moveLayer(int id, int dir);  // -1 = drawn earlier (further back), +1 = later
    void setLayerSlot(int id, SceneLayer::Slot slot);
    void setLayerName(int id, const std::string& name);
    // The selected pictures.
    void setDecorLayer(int layerId);
    void toggleDecorFlip();
    void setDecorName(const std::string& name);
    void orderDecor(int dir);  // within its layer: +1 = drawn later (in front), -1 = earlier
    bool applySceneryField(const std::string& field, double value);  // tDec*, tLay*:<layer id>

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

    // ---- Story (story_edit.cpp): conversations, what using an actor starts, event conditions ----
    static constexpr int kMaxTalkReplies = 4;
    int talkOpen() const { return _terrain.level.findTalk(_talkOpen) ? _talkOpen : 0; }  // in the dialog editor; 0 = none
    int talkLine() const { return _talkLine; }  // the selected line's id
    void editTalk(int id);  // opens the dialog editor on it; 0 closes
    int addTalk(int speaker = 0);  // a new conversation of one line; returns its id
    void removeTalk(int id);
    void setTalkName(const std::string& name);
    void selectTalkLine(int nodeId);
    void addTalkLine();  // below the selected line
    void removeTalkLine();
    void moveTalkLine(int dir);
    void setTalkSpeaker(int speaker);  // a story actor's id, kTalkNarrator or kTalkPlayer
    void setTalkText(const std::string& text);
    void setTalkNext(int next);  // a line's id, kTalkNext or kTalkEnd
    bool setTalkCond(const std::string& cond);  // false + a toast: it does not parse
    bool setTalkEffects(const std::string& effects);
    void addTalkReply();
    void removeTalkReply(int k);
    void setReplyText(int k, const std::string& text);
    void setReplyNext(int k, int next);
    bool setReplyCond(int k, const std::string& cond);
    void setNpcTalk(int talkId);  // of the selected actor; 0 = nothing, -1 = a new conversation (opens it)
    bool setEventCond(const std::string& cond);
    void setEventUse(char kind, int id);  // an Interact event: 'n' actor / 'z' zone / 'd' scenery it waits for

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
    Mode _mode = Mode::Ground;
    std::string _chooser;  // the open pick list ("" = none)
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
        std::vector<SceneDecor> decor;
        Vec2 anchor;  // raw world: the middle of what was copied
        int count() const {
            return (int)(surfaces.size() + obstacles.size() + zones.size() + items.size() + enemies.size() +
                         props.size() + spawners.size() + events.size() + npcs.size() + decor.size());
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
    int _layer = 0;  // the active scenery layer (id)
    std::vector<int> _hiddenLayers, _lockedLayers;  // layer ids (not saved)

    double pickRadius() const;
    void selectItem(Sel t, int a = -1, int b = -1) {
        _sels.clear();
        if (t != Sel::None) _sels.push_back(Ref{t, a, b});
    }
    void handEdited();  // a manual edit turns the generator off ("baked")
    void generateKeepingLook(const GeneratorParams& gp);
    LevelObjective* objectiveAt(int index);
    bool applyLevelFieldEdit(const std::string& field, double value);  // tZone*, tItem*, tEnemy*, tLevel*, tObj*:<i>
    void addAtCamera(const std::string& what, double above);  // `above`: centre height over the ground
    static Ref createElement(TerrainDesign& into, const TerrainDesign& ground, const std::string& what, Vec2 pos);

    // terrain_edit_tools.cpp
    Vec2 toOwn(Sel type, Vec2 world) const;  // raw world -> the coordinates elements of that type live in
    Vec2 toWorld(Sel type, Vec2 own) const;
    double ownScale(Sel type) const;  // own units per world unit
    // The same for one element: a scenery object has its layer's coordinates.
    Vec2 toOwn(const Ref& r, Vec2 world) const;
    Vec2 toWorld(const Ref& r, Vec2 own) const;
    double ownScale(const Ref& r) const;
    double snapNow() const;  // the grid step in force (0 = none), with the Alt override
    // `anyMode`: also elements of the other modes (a link dropped on one, a double click).
    Ref pick(Vec2 worldPos, bool anyMode = false) const;
    bool refFromTag(const std::string& tag, Ref& out) const;
    Handle handleAt(Vec2 worldPos, int* index = nullptr) const;
    std::vector<HandlePos> handlesOf(const TerrainDesign& t, const Ref& r, double gap) const;
    bool insertVertex(Vec2 worldPos);  // Shift+click on a segment; selects the new vertex
    void moveSelection(const TerrainDesign& base, Vec2 worldDelta);  // positions = base + delta
    void dragHandle(Vec2 worldPos);
    // The link handle was dropped at worldPos: an action on the element there joins the selected event.
    void dropLink(Vec2 worldPos);
    LevelEvent* selectedEvent();
    LevelTalk* talkBeingEdited();
    TalkNode* talkLineBeingEdited();
    int _talkOpen = 0, _talkLine = 0;
    LevelSpawner* selectedSpawner();
    LevelNpc* selectedNpc();
    void placeClick(Vec2 worldPos, bool keepTool);
    void finishSurface();
    void selectInRect(Vec2 a, Vec2 b, bool add);
    void pasteClipboard(const Clipboard& clip, Vec2 worldDelta, Vec2 levelDelta);
    bool copyTo(Clipboard& clip) const;
    void pruneSelection();  // drop references to elements that no longer exist
    void drawOutline(const TerrainDesign& t, const Ref& r, const Color& color, double width);

    // scenery_edit.cpp
    SceneTransform decorXf(const TerrainDesign& t, int index) const;  // of the object's layer, on the canvas
    void decorCorners(const TerrainDesign& t, int index, Vec2 out[4]) const;  // raw world, from its bottom left
    bool decorPickable(int index) const;  // its layer is shown and not locked
    Ref pickDecor(Vec2 worldPos) const;  // the topmost picture there
    void decorHandles(const TerrainDesign& t, int index, double gap, std::vector<HandlePos>& out) const;
    void dragDecorHandle(Vec2 worldPos);
    void placeDecor(const std::string& art, Vec2 worldPos);
    void drawDecorOutline(const TerrainDesign& t, int index, const Color& color, double width);
    void drawDecorGhost(const std::string& art, Vec2 worldPos, const Color& color);  // the placing preview
    void sceneEdited();  // after a scenery edit: the generator stays on, the file link goes
};

}  // namespace mech
