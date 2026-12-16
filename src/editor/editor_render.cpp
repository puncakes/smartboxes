// Editor frame rendering: design parts, live robots, sensors/thrusters, overlays, screenshots.
#include "editor/editor.h"
#include "editor/ui/ui_text.h"
#include "editor/ui/ui_widgets.h"
#include "terrain/level_story.h"
#include "render/character_sprite.h"
#include <GLFW/glfw3.h>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <sstream>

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
    applyStoryCamera();  // a camera move of the watched attempt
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

    // A game screen (menu, levels, briefing, attempt) draws the whole frame instead of the workshop.
    _shell.update();
    if (_shell.active()) {
        _renderer.beginFrameWithCamera(0.0, 1.0, 0.0, 1.0);
        _shell.renderWorld();
        _renderer.pushUI();
        _shell.renderUi();
        _renderer.popUI();
        _shot.afterFrame(_renderer.window());
        _renderer.endFrame();
        return;
    }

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

    if (_terrainEditor.editMode())
        setCanvasCursor(0);  // the level designer: the robot is not there to be hovered
    else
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
    drawLevelHud(UIRect{lm.canvasX(), lm.canvasY(), lm.canvasW(), lm.canvasH()},
                 "R: try again    Esc: back to the editor");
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

// UI pass: objectives of the running course for the watched robot (the attempt's robot, or the
// leader of a training run) as a checklist at the canvas' top left, and the result of a
// finished attempt as a banner.
void Editor::drawLevelHud(const UIRect& area, const std::string& hint) {
    if (!_simRunner.isRunning()) return;
    const Robot* robot = liveLeader();
    if (!robot || !robot->level().active()) return;
    const LevelProgress& lp = robot->level();
    const LevelData& lv = lp.level();
    auto lm = _uiManager.layout();
    // Dialog lines of the watched robot's events (cues: they show, they never change the run). The
    // newest one that is still up, in a box at the bottom of the view.
    const StoryState story = storyAt(lv, lp.cues(), lp.time(), _storySkip);
    if (story.line) {
        // A story actor's line carries its name (a small bubble marks who is speaking on the map).
        std::string said = story.lineText;
        if (story.speaker >= 0 && !lv.npcs[story.speaker].name.empty())
            said = lv.npcs[story.speaker].name + ": " + said;
        const double fs = lm.fontSmall() * 1.25, lineH = 7.0 * fs + 6.0, pad = 10.0;
        const double maxW = std::min(area.w * 0.7, 640.0 * lm.uiScale);
        std::vector<std::string> rows(1);  // word wrap
        std::stringstream words(said);
        for (std::string w; words >> w;) {
            const std::string longer = rows.back().empty() ? w : rows.back() + " " + w;
            if (measureText(longer, fs) <= maxW || rows.back().empty())
                rows.back() = longer;
            else
                rows.push_back(w);
        }
        double w = 0.0;
        for (const std::string& r : rows) w = std::max(w, measureText(r, fs));
        const double bw = w + 2.0 * pad, bh = rows.size() * lineH + pad;
        const double bx = area.x + (area.w - bw) * 0.5, by = area.y + area.h * 0.12;
        drawUIRect(_renderer, bx, by, bw, bh, Theme::PanelBg.withAlpha(0.9));
        drawUIRectOutline(_renderer, bx, by, bw, bh, Theme::PanelBorder);
        double y = by + bh - pad * 0.5 - lineH + 3.0;
        for (const std::string& r : rows) {
            drawText(_renderer, bx + pad, y, fs, r, Theme::TitleText);
            y -= lineH;
        }
    }
    if (story.camera && _simRunner.isAttempt()) {  // how to get the view back
        const std::string tip = "Enter: skip";
        const double fs = lm.fontSmall();
        drawText(_renderer, area.x + area.w - measureText(tip, fs) - 10.0, area.y + 10.0, fs, tip, Theme::CaptionText);
    }
    if (!lv.hasObjectives()) return;
    const bool attempt = _simRunner.isAttempt();
    const double fs = lm.fontSmall(), lineH = 7.0 * fs + 6.0, pad = 8.0;

    std::vector<std::pair<std::string, Color>> lines;
    const double limit = attempt                ? _simRunner.attemptTimeLimit()
                         : lv.timeLimit > 0.0 ? lv.timeLimit
                                              : _simRunner.config().duration;
    lines.push_back({std::string(attempt ? "Attempt: " : "Objectives: ") + _simRunner.terrain().name + "   " +
                         formatFixed(lp.time(), 1) + " / " + formatFixed(limit, 1) + " s",
                     Theme::TitleText});
    for (size_t i = 0; i < lv.objectives.size(); ++i) {
        const LevelObjective& o = lv.objectives[i];
        const bool done = lp.objectiveDone(i);
        std::string text = std::string(done ? "[x] " : "[ ] ") + lv.describe(o);
        if (o.type == LevelObjective::Type::CollectItems)
            text += "  " + std::to_string(std::min(lp.itemsCollected(), lv.itemsNeeded(o))) + "/" +
                    std::to_string(lv.itemsNeeded(o));
        if (o.type == LevelObjective::Type::DestroyEnemies)
            text += "  " + std::to_string(std::min(lp.enemiesDestroyed(), lv.enemiesNeeded(o))) + "/" +
                    std::to_string(lv.enemiesNeeded(o));
        if (o.type == LevelObjective::Type::Deliver || o.type == LevelObjective::Type::Protect) {
            const LevelZone* drop = o.type == LevelObjective::Type::Deliver ? lv.findZone(o.zoneId) : nullptr;
            const int have = drop ? lp.cratesIn(*drop) : o.type == LevelObjective::Type::Protect ? lp.cratesAlive() : 0;
            text += "  " + std::to_string(std::min(have, lv.cratesNeeded(o))) + "/" + std::to_string(lv.cratesNeeded(o));
        }
        lines.push_back({text, done ? Theme::ActiveText : o.optional ? Theme::MutedText : Theme::SubheadText});
    }
    if (attempt && lv.control != LevelControl::Autonomous) {
        // "Assisted   waypoint 2   recover 1": what the player may still do.
        std::string help = lv.control == LevelControl::Piloted ? "Piloted" : "Assisted";
        for (const LevelAssist& a : lv.assists)
            help += std::string("   ") + levelAssistLabel(a.type) + " " + std::to_string(_simRunner.assistsLeft(a.type));
        lines.push_back({help, Theme::CaptionText});
    }
    if (attempt && lv.parTime > 0.0)
        lines.push_back({"Par " + formatFixed(lv.parTime, 1) + " s", Theme::CaptionText});
    // Under fire: what is left of the chest (at 0 the level is lost).
    if (robot->damageTaken() > 0.0)
        lines.push_back({"Hull " + std::to_string((int)std::lround(robot->hull() * 100.0)) + "%",
                         robot->hull() < 0.35 ? Color{1.0, 0.45, 0.35} : Theme::LabelText});

    double w = 0.0;
    for (const auto& l : lines) w = std::max(w, measureText(l.first, fs));
    w = std::min(w + 2.0 * pad, area.w - 2.0 * pad);
    const double h = lines.size() * lineH + pad;
    // Below the "Viewing session" strip when there is one.
    const double top = area.y + area.h - pad - (_slots.sessions().focused() ? 7.0 * fs + 8.0 : 0.0);
    const double x = area.x + pad;
    drawUIRect(_renderer, x, top - h, w, h, Theme::PanelBg.withAlpha(0.82));
    drawUIRectOutline(_renderer, x, top - h, w, h, Theme::PanelBorder);
    double y = top - pad * 0.5 - lineH + 3.0;
    for (const auto& l : lines) {
        drawText(_renderer, x + pad, y, fs, ui::fitText(l.first, fs, w - 2.0 * pad), l.second);
        y -= lineH;
    }

    const AttemptResult& res = _simRunner.attemptResult();
    if (!attempt || !res.finished) return;
    const bool won = res.won();
    std::string head = won ? "LEVEL COMPLETE" : "LEVEL FAILED";
    if (!won) {
        switch (res.reason) {
            case LevelProgress::LoseReason::Fell: head += ": the robot fell off the course"; break;
            case LevelProgress::LoseReason::Hazard: head += ": the robot entered a hazard zone"; break;
            case LevelProgress::LoseReason::Timeout: head += ": out of time"; break;
            case LevelProgress::LoseReason::Destroyed: head += ": the robot was destroyed"; break;
            case LevelProgress::LoseReason::CargoLost: head += ": the cargo was lost"; break;
            default: break;
        }
    }
    const std::string sub = "Time " + formatFixed(res.time, 2) + " s    objectives " +
                            std::to_string(res.objectivesDone) + "/" + std::to_string(res.objectivesRequired) +
                            "    items " + std::to_string(res.items) + "/" + std::to_string(res.itemsTotal) +
                            (res.enemiesTotal > 0 ? "    enemies " + std::to_string(res.enemies) + "/" +
                                                        std::to_string(res.enemiesTotal)
                                                  : std::string());
    // Won: why each of the two extra stars was or was not earned.
    std::string stars;
    if (won) {
        stars = "Unaided: ";
        stars += res.unaided()                         ? "yes"
                 : res.help == AttemptHelp::Piloted ? "no (piloted)"
                                                    : "no (" + std::to_string(res.assistsUsed) +
                                                          (res.assistsUsed == 1 ? " assist)" : " assists)");
        stars += std::string("    Mastery: ") + (res.mastery() ? "yes" : "no");
        std::string asked;
        if (res.bonusTotal > 0)
            asked = "bonus " + std::to_string(res.bonusDone) + "/" + std::to_string(res.bonusTotal);
        if (res.parTime > 0.0) asked += std::string(asked.empty() ? "" : ", ") + "par " + formatFixed(res.parTime, 1) + " s";
        if (!asked.empty()) stars += " (" + asked + ")";
    }
    const double fb = lm.fontMedium(), rowS = 7.0 * fs + pad;
    const double starR = 1.6 * 7.0 * fs * 0.5, starRow = won ? 2.0 * starR + pad : 0.0;
    const double bw = std::min(area.w - 4.0 * pad,
                               std::max({measureText(head, fb), measureText(sub, fs), measureText(stars, fs),
                                         measureText(hint, fs)}) +
                                   4.0 * pad);
    const double bh = 7.0 * fb + starRow + (won ? 3.0 : 2.0) * rowS + 3.0 * pad;
    const double bx = area.x + (area.w - bw) * 0.5;
    const double by = area.y + area.h * 0.80 - bh;  // top edge a fifth down the area
    const Color accent = won ? Color{0.35, 0.85, 0.45} : Color{0.92, 0.40, 0.32};
    drawUIRect(_renderer, bx, by, bw, bh, Theme::DialogBg.withAlpha(0.92));
    drawUIRectOutline(_renderer, bx, by, bw, bh, accent, 2.0);
    auto centred = [&](double y, double scale, const std::string& text, const Color& c) {
        const std::string fit = ui::fitText(text, scale, bw - 2.0 * pad);
        drawText(_renderer, bx + (bw - measureText(fit, scale)) * 0.5, y, scale, fit, c);
    };
    y = by + bh - 1.5 * pad - 7.0 * fb;
    centred(y, fb, head, accent);
    if (won) {
        y -= starRow;
        const Color gold{1.0, 0.82, 0.22};
        for (int i = 0; i < 3; ++i)
            ui::drawStar(_renderer, Vec2(bx + bw * 0.5 + (i - 1) * 2.8 * starR, y + starR), starR, i < res.stars, gold);
    }
    y -= rowS;
    centred(y, fs, sub, Theme::LabelText);
    if (won) {
        y -= rowS;
        centred(y, fs, stars, Theme::CaptionText);
    }
    y -= rowS;
    centred(y, fs, hint, Theme::MutedText);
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

// A camera move of the watched attempt (a cue: terrain/level_story.h) on the workshop canvas. The
// canvas has no follow camera, so the user's own camera glides to the point and back to where it
// was; because it is the real camera that moves, the mouse and assist clicks keep mapping right.
void Editor::applyStoryCamera() {
    const Robot* robot = _simRunner.isRunning() && _simRunner.isAttempt() ? liveLeader() : nullptr;
    StoryState story;
    if (robot) {
        const LevelProgress& lp = robot->level();
        if (lp.time() < _storySkip) _storySkip = -1.0;  // a new try: its moves have not been skipped
        story = storyAt(lp.level(), lp.cues(), lp.time(), _storySkip);
    }
    if (!story.camera) {
        if (_storyCamOn) _cam = _storyCamBase;
        _storyCamOn = false;
        return;
    }
    if (!_storyCamOn) {
        _storyCamBase = _cam;
        _storyCamOn = true;
    }
    const double k = story.camBlend;
    _cam.x = _storyCamBase.x + (story.camPos.x - _storyCamBase.x) * k;
    _cam.y = _storyCamBase.y + (story.camPos.y - _storyCamBase.y) * k;
    if (story.camZoom > 0.0) _cam.halfH = _storyCamBase.halfH + (story.camZoom - _storyCamBase.halfH) * k;
}

bool Editor::skipStoryCamera() {
    const Robot* robot = _simRunner.isRunning() && _simRunner.isAttempt() ? liveLeader() : nullptr;
    if (!robot) return false;
    const LevelProgress& lp = robot->level();
    if (!storyAt(lp.level(), lp.cues(), lp.time(), _storySkip).camera) return false;
    _storySkip = lp.time() + 1e-6;  // every move that has begun
    return true;
}

// The user took the camera (pan, zoom) during a move: it is theirs again, where they put it.
void Editor::storyCamTouched() {
    if (!_storyCamOn) return;
    skipStoryCamera();
    _storyCamOn = false;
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
    // Hand-placed scenery, slot by slot between the terrain's passes (render/scenery_renderer.cpp).
    // A run shows it as its story has it; the level designer also shows, faintly, what an event
    // will bring in, leaves out the layers switched off, and lets it step back in the other modes.
    using Slot = SceneLayer::Slot;
    const bool designing = _terrainEditor.editMode() && !running;
    Renderer::SceneDraw scene;
    scene.alpha = view.groundAlpha * (designing && _terrainEditor.mode() != TerrainEditor::Mode::Scenery ? 0.7 : 1.0);
    const Robot* sceneRobot = running ? liveLeader() : nullptr;
    const std::vector<DecorPose> poses =
        sceneryPoses(view.terrain.level, view.terrain.scenery, sceneRobot ? &sceneRobot->level() : nullptr);
    if (!poses.empty()) scene.poses = &poses;
    if (designing) {
        scene.ghostAlpha = 0.35;
        scene.hiddenLayers = &_terrainEditor.hiddenLayers();
    }
    _renderer.drawScenery(view.terrain, Slot::Backdrop, scene);
    queueContactShadows(shown, view.groundAlpha);
    _renderer.drawTerrainBack(view.terrain, view.bottom, Color{0.22, 0.25, 0.30, view.groundAlpha});
    _renderer.drawScenery(view.terrain, Slot::Behind, scene);
    _renderer.drawScenery(view.terrain, Slot::Actors, scene);
    // The design uses designXf (the mouse maps through its inverse).
    _mainActorXf = running ? _renderer.actorTransform() : designXf();
    const auto drawTerrainFront = [&] {
        _renderer.drawTerrainFront(view.terrain, view.bottom, view.groundAlpha);
        _renderer.drawGroundMarkers(view.terrain, view.left, view.right, _render.alpha(RenderLayer::GroundMarkers));
        _renderer.drawScenery(view.terrain, Slot::Front, scene);
        // Level elements share the robots' depth, and show the watched robot's pickups.
        const Robot* watched = running ? liveLeader() : nullptr;
        const bool edit = _terrainEditor.editMode();
        const auto sel = _terrainEditor.selType();
        // The level designer: what the mode at hand does not edit steps back.
        Renderer::LevelFade fade;
        if (edit && !running) {
            using Mode = TerrainEditor::Mode;
            const Mode m = _terrainEditor.mode();
            if (m == Mode::Ground || m == Mode::Scenery)
                fade = Renderer::LevelFade{0.35, 0.25, 0.35, 0.35, 0.35, 0.35};
            else if (m == Mode::Gameplay)
                fade = Renderer::LevelFade{1.0, 0.3, 1.0, 1.0, 1.0, 0.4};
            else if (m == Mode::Story)
                fade = Renderer::LevelFade{0.35, 1.0, 0.7, 0.7, 0.5, 1.0};
        }
        _renderer.beginActors(_mainActorXf);
        _renderer.drawLevelElements(view.terrain, 1.0, watched ? &watched->level() : nullptr,
                                    edit && sel == TerrainEditor::Sel::Zone ? _terrainEditor.selA() : -1,
                                    edit && sel == TerrainEditor::Sel::Item ? _terrainEditor.selA() : -1,
                                    edit && sel == TerrainEditor::Sel::Enemy ? _terrainEditor.selA() : -1,
                                    edit && sel == TerrainEditor::Sel::Prop ? _terrainEditor.selA() : -1,
                                    edit && sel == TerrainEditor::Sel::Npc ? _terrainEditor.selA() : -1, &fade);
        _renderer.endActors();
    };

    if (running) {
        drawPopulation(shown);
        drawTerrainFront();  // front faces stay in front of the robots
        if (_render.foregroundProps)
            _renderer.drawTerrainForeground(view.terrain, view.left, view.right, view.bottom, view.top,
                                            view.groundAlpha);
        _renderer.drawScenery(view.terrain, Slot::Foreground, scene);
        return;
    }

    // Everything up to the grid is in design coordinates, drawn mid-walkway.
    const Renderer::ActorTransform dxf = designXf();
    const bool terrainEdit = _terrainEditor.editMode();
    _renderer.beginActors(dxf);
    if (terrainEdit) {
        // The level designer does not edit the robot: a faint shape of it at the spawn point
        // gives the scale, and nothing of the workshop's gizmos is drawn.
        const Color ghost{0.80, 0.86, 0.95, 0.16}, edge{0.80, 0.86, 0.95, 0.38};
        // A location is walked by the player's character: that stands at the spawn instead.
        const CharacterSheet* player = terrain().level.location ? findCharacter("player") : nullptr;
        if (player) {
            _renderer.endActors();  // (the character stands in the world, not in design coordinates)
            _renderer.beginActors();
            const double sx = terrain().spawnX;
            double ground = terrain().heightAt(sx);
            terrain().groundBelow(sx, ground + 0.5, ground);
            _renderer.drawCharacter(*player, "idle", 0.0, Vec2(sx, ground), 1, 1.0, Color{1.0, 1.0, 1.0, 0.55});
            _renderer.endActors();
            _renderer.beginActors(dxf);
        }
        for (const DesignPart& p : _doc.design.parts) {
            if (player) break;
            if (p.shape == DesignPart::Circle) {
                _renderer.drawCircle(p.pos, p.radius, ghost);
                _renderer.drawCircleOutline(p.pos, p.radius, edge, 1.0);
            } else {
                _renderer.drawBox(p.pos, p.angle, p.width, p.height, ghost);
                _renderer.drawBoxOutline(p.pos, p.angle, p.width, p.height, edge, 1.0);
            }
        }
    } else
        drawDesign();
    // The floor's front now covers anything moved into it; editing overlays stay on top.
    _renderer.endActors();
    drawTerrainFront();
    // (The workshop leaves the foreground out: it would cover the robot being built.)
    if (terrainEdit) _renderer.drawScenery(view.terrain, Slot::Foreground, scene);
    _renderer.beginActors(dxf);
    if (!terrainEdit) {
        if (_sel.type == SelType::Subsystem) _slots.drawSubsystemItems(_sel.id, 1.0);
        _manip.drawHoverHighlight();
        _manip.drawParentLinks();
        _manip.drawPartHandles();
        _manip.drawSnapGuides();
        if (_dragSelecting) drawMarquee();
    }
    // Terrain editing: the grid matches terrain vertices (raw world), so leave design space first.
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
    if (_terrainEditor.editMode()) return;  // the level designer shows no robot, only its outline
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
    // Placing a catalog part: where it can snap on.
    if (_tools.tool == Tool::PlacePreset) _painter.drawSockets(d);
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
