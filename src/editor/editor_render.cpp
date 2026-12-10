// Editor frame rendering: design parts, live robots, sensors/thrusters, overlays, screenshots.
#include "editor/editor.h"
#include "util/png_writer.h"
#include <GLFW/glfw3.h>
#include <iostream>
#include <cmath>
#include <algorithm>

namespace mech {

void Editor::render() {
    if (_renderDirty) {
        _render.save(RenderSettings::kDefaultFile);
        _renderDirty = false;
    }
    _testDrive.update();  // hotkeys -> manual overrides, before stepping
    if (_simRunner.isRunning()) {
        TrainingSession* viewed = _slots.sessions().focused();
        if (viewed && viewed->speed() == TrainingSession::Speed::Fast && !viewed->paused()) {
            // A fast session keeps training fast while watched: steps for ~12 ms a frame.
            const double t0 = glfwGetTime();
            do {
                _simRunner.stepBatch(8);
            } while (_simRunner.isRunning() && glfwGetTime() - t0 < 0.012);
        } else if (!(viewed && viewed->paused())) {
            _simRunner.step(_simRunner.config().timeStep);
        }
    }
    if (TrainingSession* viewed = _slots.sessions().focused()) viewed->afterForegroundStep(_simRunner);
    updateTrail();
    // Only simulate the champion replay when it's actually on screen.
    if (_preview.showsReplay())
        _preview.replay().update(_simRunner, _simRunner.config().timeStep);
    else if (!_simRunner.isRunning())
        _preview.replay().clear();
    int fbW, fbH;
    glfwGetFramebufferSize(_renderer.window(), &fbW, &fbH);
    glfwGetWindowSize(_renderer.window(), &_winW, &_winH);
    _renderer.setSize(_winW, _winH);
    _uiManager.setWindowSize(_winW, _winH);
    _uiManager.updateUIScale();

    auto lm = _uiManager.layout();
    double canvasX = lm.canvasX(), canvasY = lm.canvasY();
    double canvasW = lm.canvasW();
    double canvasH = lm.canvasH();
    if (canvasW < lm.wPct(50)) canvasW = lm.wPct(50);
    if (canvasH < lm.hPct(50)) canvasH = lm.hPct(50);
    double canvasAspect = canvasW / canvasH;
    double halfW = _cam.halfH * canvasAspect;
    double left = _cam.x - halfW;
    double right = _cam.x + halfW;
    double bottom = _cam.y - _cam.halfH;
    double top = _cam.y + _cam.halfH;

    _manip.updateHover();
    _renderer.beginFrameWithCamera(left, right, bottom, top);
    _renderer.pushSubViewport((int)canvasX, (int)canvasY, (int)canvasW, (int)canvasH, left, right, bottom, top);
    renderWorld();
    _renderer.popSubViewport();
    _preview.render();
    _renderer.pushUI();
    _preview.renderChrome();
    _manip.setUiHover(SelType::None, -1);  // the properties panel re-reports it below
    _uiManager.render();
    _manip.drawDragLabel();
    _slots.drawSkillLabels();

    _slots.drawSessionBanner();
    _renderer.popUI();
    _shot.afterFrame(_renderer.window());
    _renderer.endFrame();
}

// Unified draw helpers ----------------------------------------------------

std::vector<int> Editor::shownRobots() const {
    const auto& pop = _simRunner.population();
    const Robot* best = liveLeader();
    auto dead = [&](int i) { return _painter.isRobotDead(pop[i]); };
    const bool hideDead = _render.deadMode == RenderSettings::DeadMode::Hide;
    // Candidates: hidden dead robots are dropped before the population mode
    // picks, so "Top N" means the top N still alive. The leader always shows.
    std::vector<int> cand;
    for (size_t i = 0; i < pop.size(); ++i)
        if (!hideDead || !dead((int)i) || &pop[i] == best) cand.push_back((int)i);

    // Which robots to draw, per the population mode.
    std::vector<int> shown;
    switch (_render.populationMode) {
        case RenderSettings::PopulationMode::LeaderOnly:
            if (best) shown.push_back((int)(best - pop.data()));
            break;
        case RenderSettings::PopulationMode::TopN: {
            size_t n = std::min(cand.size(), (size_t)_render.topN);
            std::partial_sort(cand.begin(), cand.begin() + n, cand.end(),
                              [&](int a, int b) { return pop[a].fitness() > pop[b].fitness(); });
            shown.assign(cand.begin(), cand.begin() + n);
            break;
        }
        default: shown = cand; break;
    }
    // Dead robots first, then living ghosts, leader last, so the leader draws on top.
    std::stable_partition(shown.begin(), shown.end(), [&](int i) { return dead(i); });
    if (best) {
        int bi = (int)(best - pop.data());
        auto it = std::find(shown.begin(), shown.end(), bi);
        if (it != shown.end()) {
            shown.erase(it);
            shown.push_back(bi);
        }
    }
    return shown;
}

double Editor::robotAlpha(int i, const Robot* leader) const {
    const auto& pop = _simRunner.population();
    if (&pop[i] == leader) return 1.0;
    if (_painter.isRobotDead(pop[i]) && _render.deadMode == RenderSettings::DeadMode::Fade) return _render.deadOpacity;
    return _render.ghostOpacity;
}

void Editor::updateTrail() {
    if (!_simRunner.isRunning() || !_render.leaderTrail) {
        _trail.clear();
        _trailRobot = nullptr;
        return;
    }
    const Robot* lead = liveLeader();
    // Start over each generation and whenever the leader changes, so the trail
    // never jumps between robots.
    if (_simRunner.generation() != _trailGeneration || lead != _trailRobot) {
        _trail.clear();
        _trailGeneration = _simRunner.generation();
        _trailRobot = lead;
    }
    if (!lead) return;
    if (auto* chest = lead->bodyById(lead->chestId())) _trail.push_back(chest->position);
    double dt = std::max(1e-4, _simRunner.config().timeStep);
    size_t maxN = (size_t)std::max(2.0, _render.trailSeconds / dt);
    while (_trail.size() > maxN) _trail.pop_front();
}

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
// ---------------------------------------------------------------------------
// The main canvas (world pass). Draw order of the 2.5D look: contact shadows are queued first (the
// terrain draws them at floor depth) -> terrain back -> robots or the edited design, half way
// across the walkway -> terrain front + ground markers (so the floor's front hides anything pushed
// into it) -> foreground props / editing overlays.
// ---------------------------------------------------------------------------

namespace {

// What the canvas shows this frame.
struct CanvasView {
    double left, right, bottom, top;  // world rect
    const TerrainDesign& terrain;
    double groundAlpha;
};

}  // namespace

void Editor::renderWorld() {
    auto lm = _uiManager.layout();
    const double halfW = _cam.halfH * lm.canvasW() / lm.canvasH();
    const CanvasView view{_cam.x - halfW,      _cam.x + halfW,  _cam.y - _cam.halfH,
                          _cam.y + _cam.halfH, activeTerrain(), _render.alpha(RenderLayer::Ground)};
    const bool running = _simRunner.isRunning();
    const std::vector<int> shown = running ? shownRobots() : std::vector<int>();

    _renderer.setDepthView(view.left, view.right, view.bottom, view.top, _render.depthEffects);
    _renderer.drawTerrainBackground(view.terrain, view.left, view.right, view.bottom, view.top, view.groundAlpha);
    queueContactShadows(shown, view.groundAlpha);
    _renderer.drawTerrainBack(view.terrain, view.bottom, Color{0.22, 0.25, 0.30, view.groundAlpha});
    // The design uses designXf (the mouse maps through its inverse).
    _mainActorXf = running ? _renderer.actorTransform() : designXf();
    const auto drawTerrainFront = [&] {
        _renderer.drawTerrainFront(view.terrain, view.bottom, view.groundAlpha);
        _renderer.drawGroundMarkers(view.terrain, view.left, view.right, _render.alpha(RenderLayer::GroundMarkers));
    };

    if (running) {
        drawPopulation(shown);
        drawTerrainFront();  // front faces stay in front of the robots
        if (_render.foregroundProps)
            _renderer.drawTerrainForeground(view.terrain, view.left, view.right, view.bottom, view.top,
                                            view.groundAlpha);
        return;
    }

    // Everything up to the grid is in design coordinates, drawn mid-walkway.
    const Renderer::ActorTransform dxf = designXf();
    _renderer.beginActors(dxf);
    drawDesign();
    // The floor's front now covers anything moved into it; editing overlays stay on top.
    _renderer.endActors();
    drawTerrainFront();
    _renderer.beginActors(dxf);
    if (_sel.type == SelType::Subsystem) _slots.drawSubsystemItems(_sel.id, 1.0);
    _manip.drawHoverHighlight();
    _manip.drawParentLinks();
    _manip.drawPartHandles();
    _manip.drawSnapGuides();
    if (_dragSelecting) drawMarquee();
    // Terrain editing: the grid matches terrain vertices (raw world), so leave design space first.
    const bool terrainEdit = _terrainEditor.editMode();
    if (terrainEdit) _renderer.endActors();
    const Renderer::ActorTransform gridXf = terrainEdit ? Renderer::ActorTransform{} : dxf;
    drawGrid(gridXf.invert(Vec2(view.left, view.bottom)), gridXf.invert(Vec2(view.right, view.top)));
    if (!terrainEdit) _renderer.endActors();
    if (terrainEdit) _terrainEditor.drawOverlay();
}

void Editor::queueContactShadows(const std::vector<int>& shown, double groundA) {
    if (!_render.contactShadows) return;
    if (_simRunner.isRunning()) {
        const Robot* leader = liveLeader();  // once: it scans the whole population
        for (int i : shown) _painter.queueRobotShadow(_simRunner.population()[i], robotAlpha(i, leader));
        return;
    }
    const double partA = _render.alpha(RenderLayer::Bodies);
    for (auto& p : _doc.design.parts) {
        const double hw = p.shape == DesignPart::Circle ? p.radius : 0.5 * std::max(p.width, p.height) * 0.8;
        _renderer.queueContactShadow(p.pos, hw, partA * groundA);
    }
}

// The running population: bodies of every shown robot first, then details and overlays, the
// leader's rays and its trail.
void Editor::drawPopulation(const std::vector<int>& shown) {
    const auto& pop = _simRunner.population();
    const Robot* best = liveLeader();

    auto dead = [&](int i) { return _painter.isRobotDead(pop[i]); };
    double fMin = 1e300, fMax = -1e300;
    for (auto& r : pop) {
        fMin = std::min(fMin, r.fitness());
        fMax = std::max(fMax, r.fitness());
    }
    auto fitNorm = [&](const Robot& r) { return (fMax - fMin) > 1e-9 ? (r.fitness() - fMin) / (fMax - fMin) : 1.0; };
    auto alphaOf = [&](int i) { return robotAlpha(i, best); };
    auto showDetails = [&](int i) { return !(_render.deadHideDetails && dead(i)); };

    _renderer.beginActors();
    for (int i : shown)
        _painter.drawRobotBodies(pop[i], &pop[i] == best, alphaOf(i), fitNorm(pop[i]), i, false, dead(i));
    for (int i : shown)
        if (showDetails(i)) _painter.drawRobotSimDetails(pop[i], alphaOf(i));
    for (int i : shown)
        if (showDetails(i)) _painter.drawRobotOverlays(pop[i], alphaOf(i));
    if (best && !(_render.deadHideDetails && _painter.isRobotDead(*best))) _painter.drawRobotRays(*best, 1.0);

    if (_trail.size() >= 2) {
        std::vector<Vec2> pts(_trail.begin(), _trail.end());
        _renderer.drawPolyline(pts, Color{1.0, 0.85, 0.25}, 0.0, 0.9, 2.0);
    }
    _renderer.endActors();
}

// The edited design: parts, joints, thrusters and sensors (design coordinates).
void Editor::drawDesign() {
    const RobotDesign& d = _doc.design;
    for (auto& p : d.parts)
        _painter.drawDesignPartItem(p, _sel.is(SelType::Part, p.id) ||
                                           (_sel.is(SelType::MultiPart) && _sel.hasMultiPart(p.id)));
    for (auto& j : d.joints) _painter.drawDesignJoint(j, _sel.is(SelType::Joint, j.id));
    drawJointToolPreview();
    for (auto& t : d.thrusters) _painter.drawDesignThruster(t, _sel.is(SelType::Thruster, t.id));
    for (auto& s : d.sensors) _painter.drawDesignSensor(s, _sel.is(SelType::Sensor, s.id));
    const double rayA = _render.alpha(RenderLayer::VisionRays);
    for (auto& rs : d.raySensors) {
        const bool sel = _sel.is(SelType::RaySensor, rs.id);
        _painter.drawRaySensorGizmo(rs, sel, sel ? 1.0 : rayA);
    }
    for (auto& sc : d.scanners) {
        const bool sel = _sel.is(SelType::Scanner, sc.id);
        _painter.drawScannerGizmo(sc, sel, sel ? 1.0 : rayA);
    }
}

// Joint tools: the first part clicked, linked to the mouse until the second is clicked.
void Editor::drawJointToolPreview() {
    if ((_tools.tool == Tool::AddJoint || _tools.tool == Tool::AddPiston || _tools.tool == Tool::AddWheel) &&
        _tools.jointFirstBody != -1) {
        auto* p = _doc.design.findPart(_tools.jointFirstBody);
        if (p) {
            _renderer.drawCircle(p->pos, p->boundRadius() * 1.05, Color{0.2, 1.0, 0.4, 0.6});
            _renderer.drawLine(p->pos, _lastWorldPos, Color{0.2, 1.0, 0.4, 0.7}, 2.0);
        }
    }
}

void Editor::drawMarquee() {
    Vec2 w1 = screenToWorld(_selectStartScreen.x, _selectStartScreen.y);
    Vec2 w2 = screenToWorld(_selectEndScreen.x, _selectEndScreen.y);
    double minX = std::min(w1.x, w2.x), maxX = std::max(w1.x, w2.x);
    double minY = std::min(w1.y, w2.y), maxY = std::max(w1.y, w2.y);
    _renderer.drawLine(Vec2(minX, minY), Vec2(maxX, minY), Color{0.2, 0.7, 1.0, 0.9}, 2);
    _renderer.drawLine(Vec2(maxX, minY), Vec2(maxX, maxY), Color{0.2, 0.7, 1.0, 0.9}, 2);
    _renderer.drawLine(Vec2(maxX, maxY), Vec2(minX, maxY), Color{0.2, 0.7, 1.0, 0.9}, 2);
    _renderer.drawLine(Vec2(minX, maxY), Vec2(minX, minY), Color{0.2, 0.7, 1.0, 0.9}, 2);
    Vec2 center((minX + maxX) * 0.5, (minY + maxY) * 0.5);
    _renderer.drawBox(center, 0, maxX - minX, maxY - minY, Color{0.2, 0.5, 0.9, 0.08});
}

// Unit grid with the axes highlighted, covering lo..hi (the view rect in the grid's coordinates).
void Editor::drawGrid(Vec2 lo, Vec2 hi) {
    const double gridA = _render.alpha(RenderLayer::Grid);
    if (gridA <= 0.0) return;
    double left2 = lo.x;
    double right2 = hi.x;
    double bottom2 = lo.y;
    double top2 = hi.y;
    double startX = std::floor(left2), endX = std::ceil(right2);
    for (double gx = startX; gx <= endX; gx += 1.0) {
        if (std::fabs(gx) < 0.01) continue;
        _renderer.drawLine(Vec2(gx, bottom2), Vec2(gx, top2), Color{1, 1, 1, 0.04 * gridA}, 1);
    }
    double startY = std::floor(bottom2), endY = std::ceil(top2);
    for (double gy = startY; gy <= endY; gy += 1.0)
        _renderer.drawLine(Vec2(left2, gy), Vec2(right2, gy), Color{1, 1, 1, 0.04 * gridA}, 1);
    _renderer.drawLine(Vec2(0, bottom2), Vec2(0, top2), Color{0.9, 0.3, 0.3, 0.25 * gridA}, 1);
    _renderer.drawLine(Vec2(left2, 0), Vec2(right2, 0), Color{0.3, 0.9, 0.4, 0.25 * gridA}, 1);
}

}  // namespace mech
