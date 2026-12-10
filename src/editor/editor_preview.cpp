// Floating best-robot preview window (live leader or champion replay): layout, drag/resize, drawing.
#include "editor/editor.h"
#include "editor/ui/ui_text.h"
#include "editor/ui/ui_widgets.h"
#include <GLFW/glfw3.h>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <algorithm>

namespace mech {

const Robot* Editor::liveLeader(const SimulationRunner* runner) const {
    const SimulationRunner& r0 = runner ? *runner : _simRunner;
    if (!r0.isRunning()) return nullptr;
    const Robot* best = nullptr;
    double bestFit = -1e300;
    for (auto& r : r0.population())
        if (r.fitness() > bestFit) {
            bestFit = r.fitness();
            best = &r;
        }
    return best;
}

// Smallest preview window (UI px), and the grab band around its border.
static constexpr double kPreviewMinW = 180.0, kPreviewMinH = 110.0, kPreviewGrab = 6.0;

UIRect Editor::previewRect() const {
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

int Editor::previewEdgesAt(double mx, double uiY) const {
    if (!_previewDrawn) return 0;
    const UIRect& r = _previewRect;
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

bool Editor::previewTitleAt(double mx, double uiY) const {
    if (!_previewDrawn) return false;
    const UIRect& r = _previewRect;
    const double titleH = std::max(18.0, _uiManager.layout().rowH());
    const UIRect title{r.x, r.y + r.h - titleH, r.w, titleH};
    return title.contains(mx, uiY) && !_previewLiveTab.contains(mx, uiY) && !_previewReplayTab.contains(mx, uiY) &&
           !_previewCloseBtn.contains(mx, uiY);
}

void Editor::updatePreviewDrag(double mx, double uiY) {
    auto lm = _uiManager.layout();
    const double cx = lm.canvasX(), cy = lm.canvasY(), cw = std::max(1.0, lm.canvasW()),
                 ch = std::max(1.0, lm.canvasH());
    const double dx = mx - _previewDragStart.x, dy = uiY - _previewDragStart.y;
    const UIRect& r0 = _previewDragRect0;
    double x0 = r0.x, x1 = r0.x + r0.w, y0 = r0.y, y1 = r0.y + r0.h;
    const double minW = std::min(kPreviewMinW, cw), minH = std::min(kPreviewMinH, ch);
    if (_previewDragEdges == 0) {
        // Move, kept inside the canvas.
        const double nx = std::clamp(x0 + dx, cx, cx + cw - r0.w), ny = std::clamp(y0 + dy, cy, cy + ch - r0.h);
        x1 = nx + r0.w;
        y1 = ny + r0.h;
        x0 = nx;
        y0 = ny;
    } else {
        // Resize the grabbed edges; the opposite edges stay put.
        if (_previewDragEdges & EdgeL) x0 = std::clamp(x0 + dx, cx, x1 - minW);
        if (_previewDragEdges & EdgeR) x1 = std::clamp(x1 + dx, x0 + minW, cx + cw);
        if (_previewDragEdges & EdgeB) y0 = std::clamp(y0 + dy, cy, y1 - minH);
        if (_previewDragEdges & EdgeT) y1 = std::clamp(y1 + dy, y0 + minH, cy + ch);
    }
    _render.previewX = (x0 - cx) / cw;
    _render.previewY = (y0 - cy) / ch;
    _render.previewW = (x1 - x0) / cw;
    _render.previewH = (y1 - y0) / ch;
    _renderDirty = true;
}

void Editor::renderPreview() {
    _previewDrawn = false;
    // A test drive has one robot, already in the main view.
    if (!_previewVisible || !_simRunner.isRunning() || _simRunner.isTest()) {
        _previewCamValid = false;
        return;
    }
    const bool replay = (_previewMode == PreviewMode::Replay);
    const Robot* robot = replay ? _replay.robot() : liveLeader();

    // Title-strip text (drawn by renderPreviewChrome).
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
        _previewInfo = oss.str();
    }

    _previewRect = previewRect();
    const UIRect& r = _previewRect;
    const double titleH = std::max(18.0, _uiManager.layout().rowH());
    const double viewH = r.h - titleH;
    if (r.w < 40 || viewH < 30) return;
    _previewDrawn = true;
    drawRunView(_simRunner, robot, replay, UIRect{r.x, r.y, r.w, viewH}, _previewCam, _previewCamValid);
}

// One robot of a run (its leader, or a champion replay) in a small world view
// at `r` (UI px), with a smoothly following camera. Used by the floating
// preview and the Skills & Sessions window. Leaves the world projection set.
void Editor::drawRunView(const SimulationRunner& run, const Robot* robot, bool replay, const UIRect& r, Vec2& cam,
                         bool& camValid) {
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
    const double halfH = 2.5;
    const double halfW = halfH * (r.w / r.h);
    const TerrainDesign& terrain = run.isRunning() || run.champion() ? run.terrain() : activeTerrain();
    // Keep the ground in view: bottom edge at most ~0.9 m below the surface.
    const double cx = cam.x;
    const double cy = std::max(cam.y, terrain.heightAt(cx) + halfH - 0.9);
    const double left = cx - halfW, right = cx + halfW;
    const double bottom = cy - halfH, top = cy + halfH;

    _renderer.pushSubViewport((int)r.x, (int)r.y, (int)r.w, (int)r.h, left, right, bottom, top);
    _renderer.drawBox(Vec2(cx, cy), 0.0, halfW * 2.0, halfH * 2.0, Color{0.07, 0.08, 0.10, 1.0});
    _renderer.setDepthView(left, right, bottom, top, _render.depthEffects);
    _renderer.drawTerrainBackground(terrain, left, right, bottom, top, _render.alpha(RenderLayer::Ground));
    if (robot) queueRobotShadow(*robot, 1.0);  // drawn by drawTerrain at floor depth
    _renderer.drawTerrainBack(terrain, bottom, Color{0.22, 0.25, 0.30, _render.alpha(RenderLayer::Ground)});

    if (robot) {
        // Index only matters for the per-robot colour mode; the replay has none.
        const auto& pop = run.population();
        int index = (!replay && !pop.empty()) ? (int)(robot - pop.data()) : 0;
        bool isDead = isRobotDead(*robot);
        _renderer.beginActors();  // mid-walkway in the 2.5D look
        drawRobotBodies(*robot, true, 1.0, 1.0, index, replay, isDead);
        if (!(_render.deadHideDetails && isDead)) {
            drawRobotSimDetails(*robot);
            drawRobotOverlays(*robot, 1.0);
            drawRobotRays(*robot, 1.0);
        }
        _renderer.endActors();
    }
    _renderer.drawTerrainFront(terrain, bottom, _render.alpha(RenderLayer::Ground));
    _renderer.drawGroundMarkers(terrain, left, right, _render.alpha(RenderLayer::GroundMarkers));
    if (_render.foregroundProps)
        _renderer.drawTerrainForeground(terrain, left, right, bottom, top, _render.alpha(RenderLayer::Ground));
    _renderer.popSubViewport();
}

void Editor::renderPreviewChrome() {
    if (!_previewDrawn) return;
    auto lm = _uiManager.layout();
    {
        // Cursor: resize arrows on the border, move on the title bar.
        double cmx, cmy;
        glfwGetCursorPos(_renderer.window(), &cmx, &cmy);
        const double cuy = _winH - cmy;
        const int e = _previewDragging ? _previewDragEdges : previewEdgesAt(cmx, cuy);
        const bool overUI = uiModalOpen();
        if (!overUI && (e || _previewDragging || previewTitleAt(cmx, cuy))) {
            const bool h = e & (EdgeL | EdgeR), v = e & (EdgeB | EdgeT);
            const bool diagA = ((e & EdgeL) && (e & EdgeT)) || ((e & EdgeR) && (e & EdgeB));  // top-left / bottom-right
            _canvasCursor = !e         ? GLFW_RESIZE_ALL_CURSOR
                            : (h && v) ? (diagA ? GLFW_RESIZE_NWSE_CURSOR : GLFW_RESIZE_NESW_CURSOR)
                            : h        ? GLFW_RESIZE_EW_CURSOR
                                       : GLFW_RESIZE_NS_CURSOR;
        }
    }
    const UIRect& r = _previewRect;
    const double titleH = std::max(18.0, lm.rowH());
    const double ts = lm.fontTiny();
    const bool replay = (_previewMode == PreviewMode::Replay);

    UIRect title{r.x, r.y + r.h - titleH, r.w, titleH};
    drawUIRect(_renderer, title, Color{0.11, 0.12, 0.16});
    drawUIRectOutline(_renderer, r, Color{0.35, 0.38, 0.48});

    // Live | Replay tabs on the left, close button on the right.
    const double pad = 3.0;
    const double tabH = titleH - 2 * pad;
    const double tabW = std::max(measureText("Replay", lm.fontSmall()) + 12.0, 46.0);
    _previewLiveTab = UIRect{title.x + pad, title.y + pad, tabW, tabH};
    _previewReplayTab = UIRect{_previewLiveTab.x + tabW + pad, title.y + pad, tabW, tabH};
    _previewCloseBtn = UIRect{title.x + title.w - tabH - pad, title.y + pad, tabH, tabH};
    ui::drawToggle(_renderer, _previewLiveTab, "Live", !replay, lm.uiScale, _winH);
    ui::drawToggle(_renderer, _previewReplayTab, "Replay", replay, lm.uiScale, _winH);
    ui::drawButton(_renderer, _previewCloseBtn, "x", false, lm.uiScale, _winH);

    const double infoX = _previewReplayTab.x + tabW + 2 * pad;
    // Info line: right of the tabs in the title strip (text built by renderPreview).
    double infoMaxW = _previewCloseBtn.x - pad - infoX;
    if (infoMaxW > 10) {
        ui::drawLabel(_renderer, infoX, title.y + (titleH - 7 * ts) * 0.5, ts, ui::fitText(_previewInfo, ts, infoMaxW),
                      Color{0.78, 0.80, 0.88});
    }
}

bool Editor::handlePreviewClick(double mx, double uiY) {
    if (!_previewDrawn) return false;
    if (_previewCloseBtn.contains(mx, uiY)) {
        _previewVisible = false;
        return true;
    }
    if (_previewLiveTab.contains(mx, uiY)) {
        _previewMode = PreviewMode::Live;
        return true;
    }
    if (_previewReplayTab.w > 0 && _previewReplayTab.contains(mx, uiY)) {
        _previewMode = PreviewMode::Replay;
        return true;
    }
    // Edges/corners resize; the title bar moves the window.
    const int edges = previewEdgesAt(mx, uiY);
    if (edges || previewTitleAt(mx, uiY)) {
        _previewDragging = true;
        _previewDragEdges = edges;
        _previewDragStart = Vec2(mx, uiY);
        _previewDragRect0 = _previewRect;
        return true;
    }
    // Swallow clicks inside the window so they don't hit the canvas beneath.
    return _previewRect.contains(mx, uiY);
}

}  // namespace mech
