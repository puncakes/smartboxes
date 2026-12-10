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
    updateTestDrive();  // hotkeys -> manual overrides, before stepping
    if (_simRunner.isRunning()) {
        TrainingSession* viewed = _sessions.focused();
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
    if (TrainingSession* viewed = _sessions.focused()) viewed->afterForegroundStep(_simRunner);
    updateTrail();
    // Only simulate the champion replay when it's actually on screen.
    if (_previewVisible && _previewMode == PreviewMode::Replay)
        _replay.update(_simRunner, _simRunner.config().timeStep);
    else if (!_simRunner.isRunning())
        _replay.clear();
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
    double halfW = _camHalfH * canvasAspect;
    double left = _camX - halfW;
    double right = _camX + halfW;
    double bottom = _camY - _camHalfH;
    double top = _camY + _camHalfH;

    updateHover();
    _renderer.beginFrameWithCamera(left, right, bottom, top);
    _renderer.pushSubViewport((int)canvasX, (int)canvasY, (int)canvasW, (int)canvasH, left, right, bottom, top);
    renderWorld();
    _renderer.popSubViewport();
    renderPreview();
    _renderer.pushUI();
    renderPreviewChrome();
    _uiHoverType = SelType::None;
    _uiHoverId = -1;  // the properties panel re-reports it below
    _uiManager.render();
    drawDragLabel();
    drawSkillLabels();

    drawSessionBanner();
    _renderer.popUI();
    if (_shotCapture) {
        saveScreenshot(_shotPath);
        _shotCapture = false;
        _shotPath.clear();
        glfwSetWindowShouldClose(_renderer.window(), GLFW_TRUE);
    }
    _renderer.endFrame();
}

// Unified draw helpers ----------------------------------------------------

// Shape-agnostic view of a Body or DesignPart for drawing.
namespace {
struct ShapeView {
    enum Kind { Box, Circle, Capsule, Polygon } kind;
    Vec2 pos;
    double angle, w, h, r;
    const std::vector<Vec2>* verts;
};
ShapeView viewOf(const Body& b) {
    ShapeView::Kind k = b.shape == Body::Box                                ? ShapeView::Box
                        : b.shape == Body::Capsule                          ? ShapeView::Capsule
                        : (b.shape == Body::Polygon && b.verts.size() >= 3) ? ShapeView::Polygon
                        : b.shape == Body::Polygon                          ? ShapeView::Box
                                                                            : ShapeView::Circle;
    return ShapeView{k, b.position, b.angle, b.width, b.height, b.radius, &b.verts};
}
ShapeView viewOf(const DesignPart& p) {
    ShapeView::Kind k = p.shape == DesignPart::Box                                ? ShapeView::Box
                        : p.shape == DesignPart::Capsule                          ? ShapeView::Capsule
                        : (p.shape == DesignPart::Polygon && p.verts.size() >= 3) ? ShapeView::Polygon
                        : p.shape == DesignPart::Polygon                          ? ShapeView::Box
                                                                                  : ShapeView::Circle;
    return ShapeView{k, p.pos, p.angle, p.width, p.height, p.radius, &p.verts};
}
void fillShape(Renderer& R, const ShapeView& v, const Color& color) {
    switch (v.kind) {
        case ShapeView::Box: R.drawBox(v.pos, v.angle, v.w, v.h, color); break;
        case ShapeView::Circle: R.drawCircle(v.pos, v.r, color); break;
        case ShapeView::Capsule: R.drawCapsule(v.pos, v.angle, v.w, v.h, color); break;
        case ShapeView::Polygon: R.drawPolygon(v.pos, v.angle, *v.verts, color); break;
    }
}
void outlineShape(Renderer& R, const ShapeView& v, const Color& color, double t) {
    switch (v.kind) {
        case ShapeView::Box: R.drawBoxOutline(v.pos, v.angle, v.w, v.h, color, t); break;
        case ShapeView::Circle: R.drawCircleOutline(v.pos, v.r, color, t); break;
        case ShapeView::Capsule: R.drawCapsuleOutline(v.pos, v.angle, v.w, v.h, color, t); break;
        case ShapeView::Polygon: R.drawPolygonOutline(v.pos, v.angle, *v.verts, color, t); break;
    }
}
}  // namespace

void Editor::drawBody(const Body& b, const Color& color) {
    fillShape(_renderer, viewOf(b), color);
}
void Editor::drawBodyOutline(const Body& b, const Color& color, double thickness) {
    outlineShape(_renderer, viewOf(b), color, thickness);
}
void Editor::drawDesignPart(const DesignPart& p, const Color& color) {
    fillShape(_renderer, viewOf(p), color);
}
void Editor::drawDesignPartOutline(const DesignPart& p, const Color& color, double thickness) {
    outlineShape(_renderer, viewOf(p), color, thickness);
}

void Editor::drawJoint(Vec2 anchorA, Vec2 anchorB, const Color& color, double thickness) {
    _renderer.drawLine(anchorA, anchorB, color, thickness);
}

void Editor::drawThruster(Vec2 pos, Vec2 dir, double force, bool selected, double alphaMul) {
    Vec2 wDir = dir.normalized();
    // Actual thrust direction accounts for force sign (negative force = reverse thrust).
    Vec2 thrustDir = (force >= 0.0) ? wDir : -wDir;
    double magForce = std::fabs(force);
    // Draw the thruster flame when there's meaningful force. Renderer draws flame
    // opposite its direction arg, so pass -thrustDir to match the arrow below.
    double flameA = _render.alpha(RenderLayer::ThrusterFlames, 0.6) * alphaMul;
    if (magForce > 0.05 && flameA > 0.0) {
        _renderer.drawThruster(pos, -thrustDir, magForce, _render.flameScale, flameA);
    }
    // Selected thrusters stay visible even when the layer is hidden.
    double a = selected ? 1.0 : _render.alpha(RenderLayer::Thrusters) * alphaMul;
    if (a <= 0.0) return;
    // Draw the thruster base + direction indicator (shared sim + editor style).
    double baseR = selected ? 0.12 : 0.09;
    double baseG = selected ? 1.0 : 0.9;
    double baseB = selected ? 0.4 : 0.35;
    _renderer.drawCircle(pos, baseR, Color{baseG, baseB, 0.15, a});
    // Scale the direction arrow by force magnitude so stronger thrusters draw longer.
    double arrowLen = 0.45 * std::min(magForce / 0.5, 1.0) + 0.15;
    Vec2 tip = pos + thrustDir * arrowLen;
    _renderer.drawLine(pos, tip, Color{selected ? 1.0 : 0.95, selected ? 0.4 : 0.32, 0.1, a}, selected ? 3 : 2);
    Vec2 side(-thrustDir.y, thrustDir.x);
    _renderer.drawLine(tip, tip - thrustDir * 0.14 + side * 0.07, Color{1, 0.5, 0.1, a}, 2);
    _renderer.drawLine(tip, tip - thrustDir * 0.14 - side * 0.07, Color{1, 0.5, 0.1, a}, 2);
}

void Editor::drawRobotSimDetails(const Robot& robot, double alphaMul) {
    double ja = _render.alpha(RenderLayer::Joints) * alphaMul;
    if (ja > 0.0) {
        for (uint32_t ji : robot.jointIndexList()) {
            auto* j = robot.jointByIndex(ji);
            if (!j || !j->a || !j->b) continue;
            Vec2 wa = j->a->getWorldPoint(j->localAnchorA);
            if (j->broken) {
                // Snapped joint: red X where it was attached.
                const double k = 0.09;
                _renderer.drawLine(wa + Vec2(-k, -k), wa + Vec2(k, k), Color{1.0, 0.25, 0.2, ja}, 2.5);
                _renderer.drawLine(wa + Vec2(-k, k), wa + Vec2(k, -k), Color{1.0, 0.25, 0.2, ja}, 2.5);
                continue;
            }
            if (j->type == Joint::Piston || j->type == Joint::Wheel) {
                drawSliderJoint(wa, j->b->getWorldPoint(j->localAnchorB), j->a->angle + j->axisAngle,
                                j->type == Joint::Wheel, ja);
                if (j->type == Joint::Wheel) {
                    // Spoke shows the wheel's rotation.
                    const Vec2 c = j->b->position;
                    const double r = j->b->shape == Body::Circle ? j->b->radius * 0.8 : 0.1;
                    _renderer.drawLine(c, c + Vec2(std::cos(j->b->angle), std::sin(j->b->angle)) * r,
                                       Color{0.15, 0.15, 0.18, ja}, 2.0);
                }
                continue;
            }
            double lr = 0.5, lg = 0.5, lb = 0.55, la = 0.6;
            if (_render.jointMotorColor && j->maxMotorSpeed > 1e-9) {
                signedColor(j->motorSpeed / j->maxMotorSpeed, lr, lg, lb);
                la = 0.9;
            }
            drawJoint(wa, j->b->getWorldPoint(j->localAnchorB), Color{lr, lg, lb, la * ja}, _render.jointThickness);
            if (_render.jointMotorColor)
                _renderer.drawCircle(wa, 0.08, Color{lr, lg, lb, ja});
            else
                _renderer.drawCircle(wa, 0.08, Color{1.0, 0.85, 0.2, ja});
        }
    }
    for (uint32_t ti : robot.thrusterIndexList()) {
        auto* t = robot.thrusterByIndex(ti);
        if (!t || !t->body) continue;
        drawThruster(t->body->getWorldPoint(t->localOffset), t->worldDirection(), t->force, false, alphaMul);
    }
    double sa = _render.alpha(RenderLayer::Sensors) * alphaMul;
    if (sa > 0.0) {
        for (const Body* s : robot.sensorList()) {
            if (s->touching)
                drawSensor(s->position, s->radius, Color{0.25, 0.95, 0.35, sa});
            else
                drawSensor(s->position, s->radius, Color{0.50, 0.52, 0.58, sa});
        }
        // Sticky grips that are holding: bright ring around the gripping part.
        for (const Body* b : robot.grippingBodies())
            _renderer.drawCircleOutline(b->position, 0.18, Color{0.3, 1.0, 0.5, sa}, 3.0);
    }
    if (robot.energyEnabled()) {
        // Energy bar above the chest.
        if (const Body* c = robot.bodyById(robot.chestId())) {
            const double w = 0.6, h = 0.06, f = std::clamp(robot.energyFraction(), 0.0, 1.0);
            const Vec2 p = c->position + Vec2(0, 0.55);
            _renderer.drawBox(p, 0, w, h, Color{0.12, 0.12, 0.15, 0.8 * alphaMul});
            const double fr = f < 0.25 ? 1.0 : 0.3, fg = f < 0.25 ? 0.35 : 0.9;
            if (f > 0)
                _renderer.drawBox(p + Vec2(-(w - w * f) * 0.5, 0), 0, w * f, h, Color{fr, fg, 0.3, 0.95 * alphaMul});
        }
    }
}

// Piston / wheel: sleeve along the slide axis at A's anchor and a rod to B's
// anchor; wheels show the suspension as a zig-zag spring.
void Editor::drawSliderJoint(Vec2 anchorA, Vec2 anchorB, double axisWorldAngle, bool wheel, double a) {
    const Vec2 dir(std::cos(axisWorldAngle), std::sin(axisWorldAngle));
    const Vec2 side(-dir.y, dir.x);
    if (wheel) {
        const Vec2 d = anchorB - anchorA;
        const int n = 8;
        Vec2 prev = anchorA;
        for (int i = 1; i <= n; ++i) {
            const double t = (double)i / n;
            const Vec2 p = anchorA + d * t + (i < n ? side * ((i % 2) ? 0.05 : -0.05) : Vec2(0, 0));
            _renderer.drawLine(prev, p, Color{0.85, 0.85, 0.4, a}, 1.5);
            prev = p;
        }
        _renderer.drawCircle(anchorB, 0.05, Color{0.85, 0.85, 0.4, a});
        return;
    }
    const double ang = std::atan2(dir.y, dir.x);
    const Vec2 mid = (anchorA + anchorB) * 0.5;
    const double len = std::max(0.08, (anchorB - anchorA).length());
    _renderer.drawBox(anchorA + dir * 0.0, ang, 0.22, 0.1, Color{0.45, 0.5, 0.6, 0.85 * a});  // sleeve
    _renderer.drawBox(mid, ang, len, 0.045, Color{0.85, 0.85, 0.9, a});  // rod
    _renderer.drawCircle(anchorB, 0.045, Color{0.95, 0.8, 0.3, a});
}

void Editor::queueRobotShadow(const Robot& robot, double alphaMul) {
    if (!_render.contactShadows) return;
    const double a = _render.alpha(RenderLayer::Bodies) * _render.alpha(RenderLayer::Ground) * alphaMul;
    if (a <= 0.0) return;
    for (uint32_t bid : robot.bodyIdList()) {
        auto* b = robot.bodyById(bid);
        if (!b) continue;
        const double hw = b->shape == Body::Circle ? b->radius : 0.5 * std::max(b->width, b->height) * 0.8;
        _renderer.queueContactShadow(b->position, hw, a);
    }
}

std::vector<int> Editor::shownRobots() const {
    const auto& pop = _simRunner.population();
    const Robot* best = liveLeader();
    auto dead = [&](int i) { return isRobotDead(pop[i]); };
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
    if (isRobotDead(pop[i]) && _render.deadMode == RenderSettings::DeadMode::Fade) return _render.deadOpacity;
    return _render.ghostOpacity;
}

void Editor::drawRobotBodies(const Robot& robot, bool highlight, double alphaMul, double fitNorm, int index,
                             bool replayTint, bool dead) {
    double a = _render.alpha(RenderLayer::Bodies) * alphaMul;
    if (a <= 0.0) return;
    for (uint32_t bid : robot.bodyIdList()) {
        auto* b = robot.bodyById(bid);
        if (!b) continue;
        bool isChest = (bid == robot.chestId());
        double r, g, bb;
        switch (_render.colorMode) {
            case RenderSettings::BodyColorMode::Fitness:
                heatColor(fitNorm, r, g, bb);
                if (!isChest) {
                    r = r * 0.75 + 0.1;
                    g = g * 0.75 + 0.1;
                    bb = bb * 0.75 + 0.1;
                }
                break;
            case RenderSettings::BodyColorMode::PerRobot:
                hsvToRgb(index * 0.618033988749895, isChest ? 0.75 : 0.45, isChest ? 1.0 : 0.80, r, g, bb);
                break;
            default:
                if (isChest) {
                    if (replayTint) {
                        r = 0.35;
                        g = 0.85;
                        bb = 1.0;
                    } else if (highlight) {
                        r = 1.0;
                        g = 0.85;
                        bb = 0.25;
                    } else {
                        r = 0.6;
                        g = 0.5;
                        bb = 0.5;
                    }
                } else {
                    r = 0.5;
                    g = 0.5;
                    bb = 0.55;
                }
                break;
        }
        if (dead && _render.deadTint) {
            // Desaturate and push toward a dull red so dead robots read at a glance.
            double lum = 0.30 * r + 0.59 * g + 0.11 * bb;
            r = lum * 0.55 + 0.30;
            g = lum * 0.45 + 0.08;
            bb = lum * 0.45 + 0.08;
        }
        drawBody(*b, Color{r, g, bb, a});
        if (_render.outlines) {
            double orr = std::min(1.0, r * 0.5 + 0.5), og = std::min(1.0, g * 0.5 + 0.5),
                   ob = std::min(1.0, bb * 0.5 + 0.5);
            drawBodyOutline(*b, Color{orr, og, ob, a}, _render.outlineThickness);
        }
    }
}

void Editor::drawRobotOverlays(const Robot& robot, double alphaMul) {
    if (_render.velocityVectors) {
        if (auto* chest = robot.bodyById(robot.chestId())) {
            Vec2 p = chest->position;
            Vec2 tip = p + chest->velocity * 0.2;
            Vec2 d = tip - p;
            double len = std::sqrt(d.x * d.x + d.y * d.y);
            double a = 0.9 * alphaMul;
            _renderer.drawLine(p, tip, Color{0.3, 0.9, 1.0, a}, 2.0);
            if (len > 0.05) {
                Vec2 u = d * (1.0 / len), side(-u.y, u.x);
                double h = std::min(0.12, len * 0.4);
                _renderer.drawLine(tip, tip - u * h + side * h * 0.5, Color{0.3, 0.9, 1.0, a}, 2.0);
                _renderer.drawLine(tip, tip - u * h - side * h * 0.5, Color{0.3, 0.9, 1.0, a}, 2.0);
            }
        }
    }
    if (_render.comMarkers) {
        double m = 0;
        Vec2 c(0, 0);
        for (uint32_t bid : robot.bodyIdList())
            if (auto* b = robot.bodyById(bid)) {
                c = c + b->position * b->mass;
                m += b->mass;
            }
        if (m > 1e-9) {
            c = c * (1.0 / m);
            double a = alphaMul, k = 0.14;
            _renderer.drawCircleOutline(c, k * 0.7, Color{1.0, 0.4, 0.9, a}, 1.5);
            _renderer.drawLine(c + Vec2(-k, 0), c + Vec2(k, 0), Color{1.0, 0.4, 0.9, a}, 1.5);
            _renderer.drawLine(c + Vec2(0, -k), c + Vec2(0, k), Color{1.0, 0.4, 0.9, a}, 1.5);
        }
    }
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

void Editor::drawRaySensorGizmo(const DesignRaySensor& s, bool selected, double alpha) {
    auto* part = _design.findPart(s.body);
    if (!part || alpha <= 0.0) return;
    Vec2 origin = part->pos + s.localOffset.rotated(part->angle);
    for (int i = 0; i < s.count; ++i) {
        double a = s.rayAngle(i, part->angle);
        Vec2 end = origin + Vec2(std::cos(a), std::sin(a)) * s.range;
        _renderer.drawLine(origin, end, Color{0.3, 0.85, 0.95, (selected ? 0.9 : 0.45) * alpha}, selected ? 1.5 : 1.0);
        _renderer.drawCircle(end, 0.03, Color{0.3, 0.85, 0.95, (selected ? 0.9 : 0.5) * alpha});
    }
    _renderer.drawCircle(origin, 0.07,
                         Color{selected ? 1.0 : 0.3, selected ? 0.45 : 0.85, selected ? 0.2 : 0.95, alpha});
    _renderer.drawCircle(origin, 0.03, Color{0.1, 0.1, 0.12, alpha});
}

void Editor::drawScannerGizmo(const DesignScanner& s, bool selected, double alpha) {
    auto* part = _design.findPart(s.body);
    if (!part || alpha <= 0.0) return;
    const Vec2 origin = part->pos + s.localOffset.rotated(part->angle);
    const double cr = selected ? 1.0 : 0.7, cg = selected ? 0.6 : 0.5, cb = 1.0;
    for (int k = 0; k < s.count; ++k) {
        const double x = origin.x + s.startAhead + k * s.spacing;
        const Vec2 top(x, origin.y + s.range);
        for (double t = 0; t < 2.0 * s.range; t += 0.12)
            _renderer.drawLine(top - Vec2(0, t), top - Vec2(0, std::min(2.0 * s.range, t + 0.06)),
                               Color{cr, cg, cb, (selected ? 0.8 : 0.4) * alpha}, 1.0);
        _renderer.drawLine(Vec2(x - 0.04, origin.y), Vec2(x + 0.04, origin.y), Color{cr, cg, cb, alpha}, 1.5);
    }
    _renderer.drawLine(origin, Vec2(origin.x + s.startAhead, origin.y), Color{cr, cg, cb, 0.6 * alpha}, 1.0);
    _renderer.drawBox(origin, 0, 0.12, 0.12, Color{cr, cg, cb, alpha});
    _renderer.drawBox(origin, 0, 0.05, 0.05, Color{0.1, 0.1, 0.12, alpha});
}

void Editor::drawRobotRays(const Robot& robot, double alphaMul) {
    double ra = _render.alpha(RenderLayer::VisionRays) * alphaMul;
    if (ra <= 0.0) return;
    // Terrain scanner probes: dotted columns ending at the ground they found.
    for (const auto& v : robot.scanVis()) {
        const double dash = 0.06;
        const Vec2 d = v.to - v.from;
        const double len = d.length();
        if (len < 1e-6) continue;
        const Vec2 u = d * (1.0 / len);
        for (double t = 0; t < len; t += dash * 2)
            _renderer.drawLine(v.from + u * t, v.from + u * std::min(len, t + dash), Color{0.7, 0.5, 1.0, 0.45 * ra},
                               1.0);
        if (v.hit) _renderer.drawBox(v.to, 0, 0.12, 0.025, Color{0.8, 0.55, 1.0, ra});
    }
    for (const auto& v : robot.rayVis()) {
        // Colour by proximity: far/no hit = dim cyan, near = orange.
        double p = v.proximity;
        _renderer.drawLine(v.from, v.to,
                           Color{0.3 + 0.7 * p, 0.85 - 0.3 * p, 0.95 - 0.75 * p, (v.hit ? 0.85 : 0.3) * ra}, 1.2);
        if (v.hit) _renderer.drawCircle(v.to, 0.04, Color{1.0, 0.55, 0.2, ra});
    }
}

void Editor::drawSensor(Vec2 pos, double radius, const Color& color) {
    _renderer.drawCircle(pos, radius, color);
    _renderer.drawCircle(pos, 0.05, Color{0.15, 0.15, 0.18, color.a});
}

void Editor::renderWorld() {
    const TerrainDesign& terrain = activeTerrain();
    double groundA = _render.alpha(RenderLayer::Ground);
    auto lm = _uiManager.layout();
    double canvasW = lm.canvasW();
    double canvasH = lm.canvasH();
    double canvasAspect = canvasW / canvasH;
    double halfW = _camHalfH * canvasAspect;
    _renderer.setDepthView(_camX - halfW, _camX + halfW, _camY - _camHalfH, _camY + _camHalfH, _render.depthEffects);
    _renderer.drawTerrainBackground(terrain, _camX - halfW, _camX + halfW, _camY - _camHalfH, _camY + _camHalfH,
                                    groundA);
    // Contact shadows are queued first: the terrain draws them at floor depth.
    std::vector<int> shown;
    if (_simRunner.isRunning()) {
        shown = shownRobots();
        const Robot* leader = liveLeader();  // once: it scans the whole population
        if (_render.contactShadows)
            for (int i : shown) queueRobotShadow(_simRunner.population()[i], robotAlpha(i, leader));
    } else if (_render.contactShadows) {
        const double partA = _render.alpha(RenderLayer::Bodies);
        for (auto& p : _design.parts) {
            const double hw = p.shape == DesignPart::Circle ? p.radius : 0.5 * std::max(p.width, p.height) * 0.8;
            _renderer.queueContactShadow(p.pos, hw, partA * groundA);
        }
    }
    // Terrain in two halves: robots (running ones and the design being edited)
    // are drawn between them, half way across the walkway (2.5D look), so the
    // floor's front hides anything pushed into it. The design uses designXf (the
    // mouse maps through its inverse); its editing overlays go on top of the front.
    _renderer.drawTerrainBack(terrain, _camY - _camHalfH, Color{0.22, 0.25, 0.30, groundA});
    _mainActorXf = _simRunner.isRunning() ? _renderer.actorTransform() : designXf();
    auto drawTerrainFront = [&] {
        _renderer.drawTerrainFront(terrain, _camY - _camHalfH, groundA);
        _renderer.drawGroundMarkers(terrain, _camX - halfW, _camX + halfW, _render.alpha(RenderLayer::GroundMarkers));
    };

    if (_simRunner.isRunning()) {
        const auto& pop = _simRunner.population();
        const Robot* best = liveLeader();

        auto dead = [&](int i) { return isRobotDead(pop[i]); };
        double fMin = 1e300, fMax = -1e300;
        for (auto& r : pop) {
            fMin = std::min(fMin, r.fitness());
            fMax = std::max(fMax, r.fitness());
        }
        auto fitNorm = [&](const Robot& r) {
            return (fMax - fMin) > 1e-9 ? (r.fitness() - fMin) / (fMax - fMin) : 1.0;
        };
        auto alphaOf = [&](int i) { return robotAlpha(i, best); };
        auto showDetails = [&](int i) { return !(_render.deadHideDetails && dead(i)); };

        _renderer.beginActors();
        for (int i : shown) drawRobotBodies(pop[i], &pop[i] == best, alphaOf(i), fitNorm(pop[i]), i, false, dead(i));
        for (int i : shown)
            if (showDetails(i)) drawRobotSimDetails(pop[i], alphaOf(i));
        for (int i : shown)
            if (showDetails(i)) drawRobotOverlays(pop[i], alphaOf(i));
        if (best && !(_render.deadHideDetails && isRobotDead(*best))) drawRobotRays(*best, 1.0);

        if (_trail.size() >= 2) {
            std::vector<Vec2> pts(_trail.begin(), _trail.end());
            _renderer.drawPolyline(pts, Color{1.0, 0.85, 0.25}, 0.0, 0.9, 2.0);
        }
        _renderer.endActors();
        drawTerrainFront();  // front faces stay in front of the robots
        if (_render.foregroundProps)
            _renderer.drawTerrainForeground(terrain, _camX - halfW, _camX + halfW, _camY - _camHalfH, _camY + _camHalfH,
                                            groundA);
    } else {
        auto isSelectedPart = [&](int id) {
            if (_selType == SelType::Part && _selId == id) return true;
            if (_selType == SelType::MultiPart) return isPartMultiSelected(id);
            return false;
        };
        auto isSelectedJoint = [&](int id) { return _selType == SelType::Joint && _selId == id; };
        auto isSelectedThruster = [&](int id) { return _selType == SelType::Thruster && _selId == id; };
        auto isSelectedSensor = [&](int id) { return _selType == SelType::Sensor && _selId == id; };
        // Everything below up to the grid is in design coordinates, drawn mid-walkway.
        const Renderer::ActorTransform dxf = designXf();
        _renderer.beginActors(dxf);
        // Selected items always draw (full alpha) so hiding a layer never hides the selection.
        const double partA = _render.alpha(RenderLayer::Bodies);
        for (auto& p : _design.parts) {
            bool sel = isSelectedPart(p.id);
            double a = sel ? 1.0 : partA;
            if (a <= 0.0) continue;
            double r = 0.62, g = 0.63, bb = 0.68;
            if (sel) {
                r = 1.0;
                g = 0.92;
                bb = 0.35;
            } else if (p.id == 0) {
                r = 0.75;
                g = 0.65;
                bb = 0.85;
            }
            drawDesignPart(p, Color{r, g, bb, a});
            if (_render.outlines) {
                double orr = std::min(1.0, r * 0.5 + 0.5), og = std::min(1.0, g * 0.5 + 0.5),
                       ob = std::min(1.0, bb * 0.5 + 0.5);
                drawDesignPartOutline(p, Color{orr, og, ob, a}, _render.outlineThickness);
            }
            _renderer.drawCircle(p.pos, 0.05, Color{0.15, 0.15, 0.18, a});
        }
        const double jointA = _render.alpha(RenderLayer::Joints);
        for (auto& j : _design.joints) {
            bool sel = isSelectedJoint(j.id);
            double a = sel ? 1.0 : jointA;
            if (a <= 0.0) continue;
            auto* pa = _design.findPart(j.bodyA);
            auto* pb = _design.findPart(j.bodyB);
            if (!pa || !pb) continue;
            double lr = 0.55, lg = 0.58, lb = 0.65;
            if (sel) {
                lr = 1.0;
                lg = 0.85;
                lb = 0.2;
            }
            drawJoint(pa->pos, pb->pos, Color{lr, lg, lb, 0.7 * a},
                      sel ? std::max(3.0, _render.jointThickness) : _render.jointThickness);
            _renderer.drawCircle(j.anchor, sel ? 0.14 : 0.10,
                                 Color{sel ? 1.0 : 0.85, sel ? 0.88 : 0.85, sel ? 0.15 : 0.25, a});
            _renderer.drawLine(j.anchor + Vec2(-0.08, -0.08), j.anchor + Vec2(0.08, 0.08), Color{0.1, 0.1, 0.12, a}, 1);
            _renderer.drawLine(j.anchor + Vec2(-0.08, 0.08), j.anchor + Vec2(0.08, -0.08), Color{0.1, 0.1, 0.12, a}, 1);
            if (j.type != DesignJoint::Type::Hinge) {
                // Slide axis with stroke / travel ticks.
                const double ang = pa->angle + j.axisAngle;
                const Vec2 dir(std::cos(ang), std::sin(ang)), side(-dir.y, dir.x);
                const double lo = std::min(j.lowerTranslation, j.upperTranslation),
                             hi = std::max(j.lowerTranslation, j.upperTranslation);
                const double cr = j.type == DesignJoint::Type::Wheel ? 0.85 : 0.4, cg = 0.85,
                             cb = j.type == DesignJoint::Type::Wheel ? 0.4 : 1.0;
                _renderer.drawLine(j.anchor + dir * lo, j.anchor + dir * hi, Color{cr, cg, cb, a}, sel ? 3.0 : 2.0);
                for (double t : {lo, hi})
                    _renderer.drawLine(j.anchor + dir * t - side * 0.06, j.anchor + dir * t + side * 0.06,
                                       Color{cr, cg, cb, a}, 2.0);
                const Vec2 tip = j.anchor + dir * (hi + 0.12);
                _renderer.drawLine(j.anchor + dir * hi, tip, Color{cr, cg, cb, a}, 1.5);
                _renderer.drawLine(tip, tip - dir * 0.06 + side * 0.04, Color{cr, cg, cb, a}, 1.5);
                _renderer.drawLine(tip, tip - dir * 0.06 - side * 0.04, Color{cr, cg, cb, a}, 1.5);
            }
            if (j.breakForce > 0.0) _renderer.drawCircleOutline(j.anchor, 0.17, Color{1.0, 0.35, 0.25, 0.7 * a}, 1.0);
        }
        if ((_tool == Tool::AddJoint || _tool == Tool::AddPiston || _tool == Tool::AddWheel) && _jointFirstBody != -1) {
            auto* p = _design.findPart(_jointFirstBody);
            if (p) {
                _renderer.drawCircle(p->pos, p->boundRadius() * 1.05, Color{0.2, 1.0, 0.4, 0.6});
                _renderer.drawLine(p->pos, _lastWorldPos, Color{0.2, 1.0, 0.4, 0.7}, 2.0);
            }
        }
        for (auto& t : _design.thrusters) {
            bool sel = isSelectedThruster(t.id);
            auto* part = _design.findPart(t.body);
            if (!part) continue;
            double c = std::cos(part->angle), s = std::sin(part->angle);
            Vec2 wOff(t.localOffset.x * c - t.localOffset.y * s, t.localOffset.x * s + t.localOffset.y * c);
            Vec2 wPos = part->pos + wOff;
            Vec2 wDir(t.localDirection.x * c - t.localDirection.y * s, t.localDirection.x * s + t.localDirection.y * c);
            // Pass the design maxForce so thruster size reflects its configured force.
            drawThruster(wPos, wDir, t.maxForce, sel);
            const double ta = sel ? 1.0 : _render.alpha(RenderLayer::Thrusters);
            if (ta > 0.0 && t.gimbalRange > 0.0) {
                // Gimbal range: arc around the thrust direction.
                const Vec2 thrust = wDir.normalized() * (t.maxForce >= 0 ? 1.0 : -1.0);
                const double base = std::atan2(thrust.y, thrust.x);
                std::vector<Vec2> arc;
                for (int k = 0; k <= 16; ++k) {
                    const double aa = base - t.gimbalRange + 2.0 * t.gimbalRange * k / 16;
                    arc.push_back(wPos + Vec2(std::cos(aa), std::sin(aa)) * 0.35);
                }
                _renderer.drawPolyline(arc, Color{1.0, 0.6, 0.2}, 0.8 * ta, 0.8 * ta, 1.5);
            }
            if (ta > 0.0 && t.mode == DesignThruster::Mode::Impulse) {
                // Jump pad: double bar across the nozzle.
                const Vec2 d = wDir.normalized(), side(-d.y, d.x);
                for (double off : {0.05, 0.1})
                    _renderer.drawLine(wPos - d * off - side * 0.1, wPos - d * off + side * 0.1,
                                       Color{1.0, 0.85, 0.2, ta}, 2.0);
            }
        }
        const double sensorA = _render.alpha(RenderLayer::Sensors);
        for (auto& s : _design.sensors) {
            bool sel = isSelectedSensor(s.id);
            double a = sel ? 1.0 : sensorA;
            if (a <= 0.0) continue;
            auto* part = _design.findPart(s.body);
            if (!part) continue;
            double c = std::cos(part->angle), s2 = std::sin(part->angle);
            Vec2 wOff(s.localOffset.x * c - s.localOffset.y * s2, s.localOffset.x * s2 + s.localOffset.y * c);
            Vec2 wPos = part->pos + wOff;
            drawSensor(wPos, s.radius, Color{sel ? 1.0 : 0.9, sel ? 0.4 : 0.65, 0.2, a});
        }
        const double rayA = _render.alpha(RenderLayer::VisionRays);
        for (auto& rs : _design.raySensors) {
            bool sel = _selType == SelType::RaySensor && _selId == rs.id;
            drawRaySensorGizmo(rs, sel, sel ? 1.0 : rayA);
        }
        for (auto& sc : _design.scanners) {
            bool sel = _selType == SelType::Scanner && _selId == sc.id;
            drawScannerGizmo(sc, sel, sel ? 1.0 : rayA);
        }
        // Robot drawn: the floor's front now covers anything moved into it. Editing
        // overlays (highlights, links, handles, selection box, grid) stay on top.
        _renderer.endActors();
        drawTerrainFront();
        _renderer.beginActors(dxf);
        if (_selType == SelType::Subsystem) drawSubsystemItems(_selId, 1.0);
        drawHoverHighlight();
        drawParentLinks();
        drawPartHandles();
        drawSnapGuides();
        if (_dragSelecting) {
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
        // Terrain editing: the grid matches terrain vertices (raw world), so leave design space first.
        if (_terrainEdit) _renderer.endActors();
        const Renderer::ActorTransform gxf = _terrainEdit ? Renderer::ActorTransform{} : dxf;
        const double gridA = _render.alpha(RenderLayer::Grid);
        if (gridA > 0.0) {
            // View rect in the grid's coordinates, so it covers the canvas edge to edge.
            const Vec2 lo = gxf.invert(Vec2(_camX - halfW, _camY - _camHalfH));
            const Vec2 hi = gxf.invert(Vec2(_camX + halfW, _camY + _camHalfH));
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
        if (!_terrainEdit) _renderer.endActors();
        if (_terrainEdit) drawTerrainEditOverlay();
    }
}

void Editor::saveScreenshot(const std::string& path) {
    int fbW = 0, fbH = 0;
    glfwGetFramebufferSize(_renderer.window(), &fbW, &fbH);
    std::vector<uint8_t> px((size_t)fbW * fbH * 3), flipped(px.size());
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_BACK);
    glReadPixels(0, 0, fbW, fbH, GL_RGB, GL_UNSIGNED_BYTE, px.data());
    for (int y = 0; y < fbH; ++y)
        std::copy(px.begin() + (size_t)y * fbW * 3, px.begin() + (size_t)(y + 1) * fbW * 3,
                  flipped.begin() + (size_t)(fbH - 1 - y) * fbW * 3);
    if (writePngRgb(path, fbW, fbH, flipped))
        std::cout << "Saved screenshot " << path << "\n";
    else
        std::cerr << "Failed to write screenshot " << path << "\n";
}

}  // namespace mech
