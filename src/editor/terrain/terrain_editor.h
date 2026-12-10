#pragma once
#include "editor/document/design_history.h"
#include "terrain/terrain.h"
#include <algorithm>
#include <string>

namespace mech {

class Editor;
class Renderer;
class SimulationRunner;
class UIManager;
struct EditorCamera;

// The terrain the next run uses (also drawn behind the design), and terrain edit mode (Tab), in
// which the canvas edits the terrain instead of the robot: surface vertices, obstacles, spawn and
// finish. A hand edit "bakes" a generated terrain (turns its generator off).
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
    void newSeed();
    void adjustDifficulty(double delta);
    void cycleTileset();  // none -> underground -> ... (render-only look)
    // Generated terrains only: train on a new seed every generation.
    bool randomize() const { return _randomize; }
    void setRandomize(bool on) { _randomize = on; }
    void toggleRandomize() { _randomize = !_randomize; }
    void applyFieldEdit(const std::string& field, double value);  // Terrain tab number fields
    bool applyGeneratorField(const std::string& field, double value);  // seed / difficulty / length

    // ---- Edit mode ----
    enum class Sel { None, Vertex, Obstacle, Spawn, Finish };
    bool editMode() const { return _editMode; }
    void toggleEditMode();
    Sel selType() const { return _selType; }
    int selA() const { return _selA; }  // surface or obstacle index
    int selB() const { return _selB; }  // vertex index
    void addObstacle();
    void addFinish();
    void deleteSelected();
    void mouseDown(Vec2 worldPos, int mods);
    void mouseDrag(Vec2 worldPos);
    bool isDragging() const { return _dragging; }
    void endDrag() { _dragging = false; }
    void drawOverlay();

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
    Sel _selType = Sel::None;
    int _selA = -1, _selB = -1;
    bool _dragging = false;
    Vec2 _dragOffset;
    DesignHistory _history;

    double pickRadius() const;
    void selectItem(Sel t, int a = -1, int b = -1) {
        _selType = t;
        _selA = a;
        _selB = b;
    }
    void handEdited();  // a manual edit turns the generator off ("baked")
};

}  // namespace mech
