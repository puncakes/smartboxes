#pragma once
#include "editor/ui/ui_types.h"
#include "render/renderer.h"
#include "sim/champion_replay.h"
#include <functional>
#include <string>

namespace mech {

class Editor;
class SimulationRunner;
class UIManager;
class Robot;
struct RenderSettings;

// World rect a view showed and the transform it drew robots with (2.5D mid-walkway).
struct WorldView {
    double left = 0, right = 1, bottom = 0, top = 1;
    Renderer::ActorTransform actorXf;
    // UI pixels inside the view's rect -> world position at the robots' depth.
    Vec2 toWorld(const UIRect& r, double ux, double uy) const {
        return actorXf.invert(Vec2(left + (ux - r.x) / r.w * (right - left), bottom + (uy - r.y) / r.h * (top - bottom)));
    }
};

// What a world view shows besides a robot (a location walked by the player's character).
struct WorldExtras {
    const LevelProgress* progress = nullptr;  // the level's state when no robot carries it
    std::function<void()> actors;  // drawn at the robots' depth, over the level's elements
    bool courseMarkers = true;  // the start / finish posts and distance ticks (a location has no course)
};

// Which robot the best-robot preview window shows while simulating.
enum class PreviewMode { Live, Replay };

// The best-robot preview: a small window over the canvas, shown while a run is going, that follows
// the generation's leader (Live) or replays the best network so far (Replay). It can be moved by
// its title bar and resized by its edges; its size and place are kept in the render settings.
class PreviewWindow {
public:
    PreviewWindow(Editor& editor, Renderer& renderer, SimulationRunner& runner, UIManager& ui, RenderSettings& settings)
        : _ed(editor), _renderer(renderer), _simRunner(runner), _uiManager(ui), _render(settings) {}

    void toggle() { _visible = !_visible; }
    void cycleMode() { _mode = (_mode == PreviewMode::Live) ? PreviewMode::Replay : PreviewMode::Live; }
    void resetWindow();  // back to the default size and place
    bool isVisible() const { return _visible; }
    PreviewMode mode() const { return _mode; }
    bool showsReplay() const { return _visible && _mode == PreviewMode::Replay; }

    void render();  // world pass: the robot view
    void renderChrome();  // UI pass: frame, title strip, tabs
    // Mouse (UI px, origin bottom-left). handleClick: true = the press was on the window.
    bool handleClick(double mx, double uiY);
    bool isDragging() const { return _dragging; }
    void updateDrag(double mx, double uiY);
    void endDrag() { _dragging = false; }

    // The main run's best network, replayed (stepped by the editor while the run goes on).
    ChampionReplay& replay() { return _replay; }

    // Draws one robot of `run` (its leader, or a replay's robot) into the UI rect `r`, following it
    // with `cam` (kept by the caller between frames). Also used for a session's view.
    // halfH: half the height of the view in metres. viewOut: what was shown (mouse -> world).
    void drawRunView(const SimulationRunner& run, const Robot* robot, bool replay, const UIRect& r, Vec2& cam,
                     bool& camValid, double halfH = 2.5, WorldView* viewOut = nullptr);
    // The same for any terrain over a given world rect; robot may be null (level previews).
    void drawWorldView(const TerrainDesign& terrain, const Robot* robot, int index, bool replay, const UIRect& r,
                       double left, double right, double bottom, double top, WorldView* viewOut = nullptr,
                       const WorldExtras* extras = nullptr);

private:
    Editor& _ed;
    Renderer& _renderer;
    SimulationRunner& _simRunner;
    UIManager& _uiManager;
    RenderSettings& _render;
    ChampionReplay _replay;

    bool _visible = true;
    PreviewMode _mode = PreviewMode::Live;
    Vec2 _viewCam;
    bool _viewCamValid = false;
    // Clickable chrome rects (UI pixel space, origin bottom-left), refreshed each frame.
    UIRect _rect{}, _liveTab{}, _replayTab{}, _closeBtn{};
    std::string _info;  // title-strip text, built by render()
    bool _drawn = false;

    // Moving (title bar) / resizing (edges, corners).
    enum Edge { EdgeL = 1, EdgeR = 2, EdgeB = 4, EdgeT = 8 };
    bool _dragging = false;
    int _dragEdges = 0;  // 0 = move, else Edge bits
    Vec2 _dragStart;  // mouse (UI px) at press
    UIRect _dragRect0{};

    UIRect rect() const;
    int edgesAt(double mx, double uiY) const;
    bool titleAt(double mx, double uiY) const;
};

}  // namespace mech
