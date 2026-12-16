// Floating best-robot preview window (live leader or champion replay): layout, drag/resize, drawing.
#include "editor/training/preview_window.h"
#include "terrain/level_story.h"
#include "editor/editor.h"
#include "editor/ui/ui_text.h"
#include "editor/ui/ui_widgets.h"
#include <GLFW/glfw3.h>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <algorithm>

namespace mech {

static constexpr double kPreviewMinW = 180.0, kPreviewMinH = 110.0, kPreviewGrab = 6.0;

UIRect PreviewWindow::rect() const {
    auto lm = _uiManager.layout();
    const double cx = lm.canvasX(), cy = lm.canvasY(), cw = lm.canvasW(), ch = lm.canvasH();
    if (_render.previewW <= 0) {
        // Default: bottom-right corner of the canvas.
        const double margin = 10.0;
        double w = cw * 0.32;
        double h = w * 0.62;
        double maxH = ch * 0.45;
        if (h > maxH) {
            h = maxH;
            w = h / 0.62;
        }
        return UIRect{cx + cw - w - margin, cy + margin, w, h};
    }
    // User placement, stored relative to the canvas so it follows panel/window resizes.
    double w = std::clamp(_render.previewW * cw, std::min(kPreviewMinW, cw), cw);
    double h = std::clamp(_render.previewH * ch, std::min(kPreviewMinH, ch), ch);
    double x = std::clamp(cx + _render.previewX * cw, cx, cx + cw - w);
    double y = std::clamp(cy + _render.previewY * ch, cy, cy + ch - h);
    return UIRect{x, y, w, h};
}

int PreviewWindow::edgesAt(double mx, double uiY) const {
    if (!_drawn) return 0;
    const UIRect& r = _rect;
    if (mx < r.x - kPreviewGrab || mx > r.x + r.w + kPreviewGrab || uiY < r.y - kPreviewGrab ||
        uiY > r.y + r.h + kPreviewGrab)
        return 0;
    int e = 0;
    if (std::fabs(mx - r.x) <= kPreviewGrab)
        e |= EdgeL;
    else if (std::fabs(mx - (r.x + r.w)) <= kPreviewGrab)
        e |= EdgeR;
    if (std::fabs(uiY - r.y) <= kPreviewGrab)
        e |= EdgeB;
    else if (std::fabs(uiY - (r.y + r.h)) <= kPreviewGrab)
        e |= EdgeT;
    return e;
}

bool PreviewWindow::titleAt(double mx, double uiY) const {
    if (!_drawn) return false;
    const UIRect& r = _rect;
    const double titleH = std::max(18.0, _uiManager.layout().rowH());
    const UIRect title{r.x, r.y + r.h - titleH, r.w, titleH};
    return title.contains(mx, uiY) && !_liveTab.contains(mx, uiY) && !_replayTab.contains(mx, uiY) &&
           !_closeBtn.contains(mx, uiY);
}

void PreviewWindow::updateDrag(double mx, double uiY) {
    auto lm = _uiManager.layout();
    const double cx = lm.canvasX(), cy = lm.canvasY(), cw = std::max(1.0, lm.canvasW()),
                 ch = std::max(1.0, lm.canvasH());
    const double dx = mx - _dragStart.x, dy = uiY - _dragStart.y;
    const UIRect& r0 = _dragRect0;
    double x0 = r0.x, x1 = r0.x + r0.w, y0 = r0.y, y1 = r0.y + r0.h;
    const double minW = std::min(kPreviewMinW, cw), minH = std::min(kPreviewMinH, ch);
    if (_dragEdges == 0) {
        // Move, kept inside the canvas.
        const double nx = std::clamp(x0 + dx, cx, cx + cw - r0.w), ny = std::clamp(y0 + dy, cy, cy + ch - r0.h);
        x1 = nx + r0.w;
        y1 = ny + r0.h;
        x0 = nx;
        y0 = ny;
    } else {
        // Resize the grabbed edges; the opposite edges stay put.
        if (_dragEdges & EdgeL) x0 = std::clamp(x0 + dx, cx, x1 - minW);
        if (_dragEdges & EdgeR) x1 = std::clamp(x1 + dx, x0 + minW, cx + cw);
        if (_dragEdges & EdgeB) y0 = std::clamp(y0 + dy, cy, y1 - minH);
        if (_dragEdges & EdgeT) y1 = std::clamp(y1 + dy, y0 + minH, cy + ch);
    }
    _render.previewX = (x0 - cx) / cw;
    _render.previewY = (y0 - cy) / ch;
    _render.previewW = (x1 - x0) / cw;
    _render.previewH = (y1 - y0) / ch;
    _ed.markRenderSettingsChanged();
}

void PreviewWindow::resetWindow() {
    _render.previewW = _render.previewH = -1;
    _ed.markRenderSettingsChanged();
}

void PreviewWindow::render() {
    _drawn = false;
    // A test drive has one robot, already in the main view.
    if (!_visible || !_simRunner.isRunning() || _simRunner.isTest()) {
        _viewCamValid = false;
        return;
    }
    const bool replay = (_mode == PreviewMode::Replay);
    const Robot* robot = replay ? _replay.robot() : _ed.liveLeader();

    // Title-strip text (drawn by renderChrome).
    {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2);
        if (replay) {
            if (_simRunner.champion() && _replay.active())
                oss << "Best gen " << _simRunner.championGeneration() << " | fit " << _simRunner.championFitness()
                    << " | t " << std::setprecision(1) << _replay.time() << "/" << _simRunner.config().duration << "s";
            else
                oss << "Waiting for gen " << _simRunner.generation() << " to finish...";
        } else {
            oss << "Gen " << _simRunner.generation() << " | fit " << (robot ? robot->fitness() : 0.0);
        }
        _info = oss.str();
    }

    _rect = rect();
    const UIRect& r = _rect;
    const double titleH = std::max(18.0, _uiManager.layout().rowH());
    const double viewH = r.h - titleH;
    if (r.w < 40 || viewH < 30) return;
    _drawn = true;
    drawRunView(_simRunner, robot, replay, UIRect{r.x, r.y, r.w, viewH}, _viewCam, _viewCamValid);
}

// One robot of a run (its leader, or a champion replay) in a small world view
// at `r` (UI px), with a smoothly following camera. Used by the floating
// preview and the Skills & Sessions window. Leaves the world projection set.
void PreviewWindow::drawRunView(const SimulationRunner& run, const Robot* robot, bool replay, const UIRect& r,
                                Vec2& cam, bool& camValid, double halfH, WorldView* viewOut) {
    if (r.w < 20 || r.h < 20) return;
    // Smooth follow camera so leader switches glide instead of snapping.
    if (robot) {
        if (auto* chest = robot->bodyById(robot->chestId())) {
            if (!camValid) {
                cam = chest->position;
                camValid = true;
            } else
                cam = cam + (chest->position - cam) * 0.15;
        }
    }
    const TerrainDesign& terrain = run.isRunning() || run.champion() ? run.terrain() : _ed.activeTerrain();
    // Keep the ground in view: bottom edge at most ~0.9 m below the surface (a third of a tall view).
    double cx = cam.x;
    double cy = std::max(cam.y, terrain.heightAt(cx) + halfH - std::max(0.9, halfH * 0.36));
    // A camera move of the watched attempt (a cue): the view glides to its point and back.
    if (robot && !replay && run.isAttempt()) {
        const LevelProgress& lp = robot->level();
        const StoryState story = storyAt(lp.level(), lp.cues(), lp.time(), _ed.storySkip());
        if (story.camera) {
            cx += (story.camPos.x - cx) * story.camBlend;
            cy += (story.camPos.y - cy) * story.camBlend;
            if (story.camZoom > 0.0) halfH += (story.camZoom - halfH) * story.camBlend;
        }
    }
    const double halfW = halfH * (r.w / r.h);
    // Index only matters for the per-robot colour mode; the replay has none.
    const auto& pop = run.population();
    const int index = (robot && !replay && !pop.empty()) ? (int)(robot - pop.data()) : 0;
    drawWorldView(terrain, robot, index, replay, r, cx - halfW, cx + halfW, cy - halfH, cy + halfH, viewOut);
}

// A terrain (with its level elements) and optionally one robot on it, over the given world rect.
void PreviewWindow::drawWorldView(const TerrainDesign& terrain, const Robot* robot, int index, bool replay,
                                  const UIRect& r, double left, double right, double bottom, double top,
                                  WorldView* viewOut, const WorldExtras* extras) {
    if (r.w < 20 || r.h < 20) return;
    const LevelProgress* progress = robot ? &robot->level() : extras ? extras->progress : nullptr;
    _renderer.pushSubViewport((int)r.x, (int)r.y, (int)r.w, (int)r.h, left, right, bottom, top);
    _renderer.drawBox(Vec2(0.5 * (left + right), 0.5 * (bottom + top)), 0.0, right - left, top - bottom,
                      Color{0.07, 0.08, 0.10, 1.0});
    _renderer.setDepthView(left, right, bottom, top, _render.depthEffects);
    _renderer.drawTerrainBackground(terrain, left, right, bottom, top, _render.alpha(RenderLayer::Ground));
    // Hand-placed scenery, slot by slot between the terrain's passes (render/scenery_renderer.cpp).
    using Slot = SceneLayer::Slot;
    Renderer::SceneDraw scene;
    scene.alpha = _render.alpha(RenderLayer::Ground);
    const std::vector<DecorPose> poses = sceneryPoses(terrain.level, terrain.scenery, progress);
    if (!poses.empty()) scene.poses = &poses;
    _renderer.drawScenery(terrain, Slot::Backdrop, scene);
    if (robot) _ed.painter().queueRobotShadow(*robot, 1.0);  // drawn by drawTerrain at floor depth
    _renderer.drawTerrainBack(terrain, bottom, Color{0.22, 0.25, 0.30, _render.alpha(RenderLayer::Ground)});
    if (viewOut) *viewOut = WorldView{left, right, bottom, top, _renderer.actorTransform()};
    _renderer.drawScenery(terrain, Slot::Behind, scene);
    _renderer.drawScenery(terrain, Slot::Actors, scene);

    if (robot) {
        bool isDead = _ed.painter().isRobotDead(*robot);
        _renderer.beginActors();  // mid-walkway in the 2.5D look
        _ed.painter().drawRobotBodies(*robot, true, 1.0, 1.0, index, replay, isDead);
        if (!(_render.deadHideDetails && isDead)) {
            _ed.painter().drawRobotSimDetails(*robot);
            _ed.painter().drawRobotOverlays(*robot, 1.0);
            _ed.painter().drawRobotRays(*robot, 1.0);
        }
        _renderer.endActors();
    }
    _renderer.drawTerrainFront(terrain, bottom, _render.alpha(RenderLayer::Ground));
    if (!extras || extras->courseMarkers)
        _renderer.drawGroundMarkers(terrain, left, right, _render.alpha(RenderLayer::GroundMarkers));
    _renderer.drawScenery(terrain, Slot::Front, scene);
    _renderer.beginActors();  // level elements share the robot's depth
    _renderer.drawLevelElements(terrain, 1.0, progress);
    if (extras && extras->actors) extras->actors();
    _renderer.endActors();
    if (_render.foregroundProps)
        _renderer.drawTerrainForeground(terrain, left, right, bottom, top, _render.alpha(RenderLayer::Ground));
    _renderer.drawScenery(terrain, Slot::Foreground, scene);
    _renderer.popSubViewport();
}

void PreviewWindow::renderChrome() {
    if (!_drawn) return;
    auto lm = _uiManager.layout();
    {
        // Cursor: resize arrows on the border, move on the title bar.
        double cmx, cmy;
        glfwGetCursorPos(_renderer.window(), &cmx, &cmy);
        const double cuy = _ed.windowHeight() - cmy;
        const int e = _dragging ? _dragEdges : edgesAt(cmx, cuy);
        const bool overUI = _ed.uiModalOpen();
        if (!overUI && (e || _dragging || titleAt(cmx, cuy))) {
            const bool h = e & (EdgeL | EdgeR), v = e & (EdgeB | EdgeT);
            const bool diagA = ((e & EdgeL) && (e & EdgeT)) || ((e & EdgeR) && (e & EdgeB));  // top-left / bottom-right
            _ed.setCanvasCursor(!e         ? GLFW_RESIZE_ALL_CURSOR
                                : (h && v) ? (diagA ? GLFW_RESIZE_NWSE_CURSOR : GLFW_RESIZE_NESW_CURSOR)
                                : h        ? GLFW_RESIZE_EW_CURSOR
                                           : GLFW_RESIZE_NS_CURSOR);
        }
    }
    const UIRect& r = _rect;
    const double titleH = std::max(18.0, lm.rowH());
    const double ts = lm.fontTiny();
    const bool replay = (_mode == PreviewMode::Replay);

    UIRect title{r.x, r.y + r.h - titleH, r.w, titleH};
    drawUIRect(_renderer, title, Color{0.11, 0.12, 0.16});
    drawUIRectOutline(_renderer, r, Color{0.35, 0.38, 0.48});

    // Live | Replay tabs on the left, close button on the right.
    const double pad = 3.0;
    const double tabH = titleH - 2 * pad;
    const double tabW = std::max(measureText("Replay", lm.fontSmall()) + 12.0, 46.0);
    _liveTab = UIRect{title.x + pad, title.y + pad, tabW, tabH};
    _replayTab = UIRect{_liveTab.x + tabW + pad, title.y + pad, tabW, tabH};
    _closeBtn = UIRect{title.x + title.w - tabH - pad, title.y + pad, tabH, tabH};
    ui::drawToggle(_renderer, _liveTab, "Live", !replay, lm.uiScale, _ed.windowHeight());
    ui::drawToggle(_renderer, _replayTab, "Replay", replay, lm.uiScale, _ed.windowHeight());
    ui::drawButton(_renderer, _closeBtn, "x", false, lm.uiScale, _ed.windowHeight());

    const double infoX = _replayTab.x + tabW + 2 * pad;
    // Info line: right of the tabs in the title strip (text built by render).
    double infoMaxW = _closeBtn.x - pad - infoX;
    if (infoMaxW > 10) {
        ui::drawLabel(_renderer, infoX, title.y + (titleH - 7 * ts) * 0.5, ts, ui::fitText(_info, ts, infoMaxW),
                      Color{0.78, 0.80, 0.88});
    }
}

bool PreviewWindow::handleClick(double mx, double uiY) {
    if (!_drawn) return false;
    if (_closeBtn.contains(mx, uiY)) {
        _visible = false;
        return true;
    }
    if (_liveTab.contains(mx, uiY)) {
        _mode = PreviewMode::Live;
        return true;
    }
    if (_replayTab.w > 0 && _replayTab.contains(mx, uiY)) {
        _mode = PreviewMode::Replay;
        return true;
    }
    // Edges/corners resize; the title bar moves the window.
    const int edges = edgesAt(mx, uiY);
    if (edges || titleAt(mx, uiY)) {
        _dragging = true;
        _dragEdges = edges;
        _dragStart = Vec2(mx, uiY);
        _dragRect0 = _rect;
        return true;
    }
    // Swallow clicks inside the window so they don't hit the canvas beneath.
    return _rect.contains(mx, uiY);
}

}  // namespace mech
