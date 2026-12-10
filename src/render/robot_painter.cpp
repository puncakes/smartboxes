// Drawing of robots and design items, shared by every view (main canvas, preview, session views):
// bodies, joints, thrusters and sensors come from a single code path whether they belong to the
// edited design or to a simulated robot.
#include "render/robot_painter.h"
#include <GLFW/glfw3.h>
#include <cmath>
#include <algorithm>

namespace mech {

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

void RobotPainter::drawBody(const Body& b, const Color& color) {
    fillShape(_renderer, viewOf(b), color);
}

void RobotPainter::drawBodyOutline(const Body& b, const Color& color, double thickness) {
    outlineShape(_renderer, viewOf(b), color, thickness);
}

void RobotPainter::drawDesignPart(const DesignPart& p, const Color& color) {
    fillShape(_renderer, viewOf(p), color);
}

void RobotPainter::drawDesignPartOutline(const DesignPart& p, const Color& color, double thickness) {
    outlineShape(_renderer, viewOf(p), color, thickness);
}

void RobotPainter::drawJoint(Vec2 anchorA, Vec2 anchorB, const Color& color, double thickness) {
    _renderer.drawLine(anchorA, anchorB, color, thickness);
}

void RobotPainter::drawThruster(Vec2 pos, Vec2 dir, double force, bool selected, double alphaMul) {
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

void RobotPainter::drawRobotSimDetails(const Robot& robot, double alphaMul) {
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
void RobotPainter::drawSliderJoint(Vec2 anchorA, Vec2 anchorB, double axisWorldAngle, bool wheel, double a) {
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

void RobotPainter::queueRobotShadow(const Robot& robot, double alphaMul) {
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

void RobotPainter::drawRobotBodies(const Robot& robot, bool highlight, double alphaMul, double fitNorm, int index,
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

void RobotPainter::drawRobotOverlays(const Robot& robot, double alphaMul) {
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

void RobotPainter::drawRaySensorGizmo(const DesignRaySensor& s, bool selected, double alpha) {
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

void RobotPainter::drawScannerGizmo(const DesignScanner& s, bool selected, double alpha) {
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

void RobotPainter::drawRobotRays(const Robot& robot, double alphaMul) {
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

void RobotPainter::drawSensor(Vec2 pos, double radius, const Color& color) {
    _renderer.drawCircle(pos, radius, color);
    _renderer.drawCircle(pos, 0.05, Color{0.15, 0.15, 0.18, color.a});
}

// ---------------------------------------------------------------------------
// Items of the edited design. A selected item always draws at full alpha, so hiding a layer never
// hides the selection.
// ---------------------------------------------------------------------------

void RobotPainter::drawDesignPartItem(const DesignPart& p, bool sel) {
    double a = sel ? 1.0 : _render.alpha(RenderLayer::Bodies);
    if (a <= 0.0) return;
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

void RobotPainter::drawDesignJoint(const DesignJoint& j, bool sel) {
    double a = sel ? 1.0 : _render.alpha(RenderLayer::Joints);
    if (a <= 0.0) return;
    auto* pa = _design.findPart(j.bodyA);
    auto* pb = _design.findPart(j.bodyB);
    if (!pa || !pb) return;
    double lr = 0.55, lg = 0.58, lb = 0.65;
    if (sel) {
        lr = 1.0;
        lg = 0.85;
        lb = 0.2;
    }
    drawJoint(pa->pos, pb->pos, Color{lr, lg, lb, 0.7 * a},
              sel ? std::max(3.0, _render.jointThickness) : _render.jointThickness);
    _renderer.drawCircle(j.anchor, sel ? 0.14 : 0.10, Color{sel ? 1.0 : 0.85, sel ? 0.88 : 0.85, sel ? 0.15 : 0.25, a});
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
            _renderer.drawLine(j.anchor + dir * t - side * 0.06, j.anchor + dir * t + side * 0.06, Color{cr, cg, cb, a},
                               2.0);
        const Vec2 tip = j.anchor + dir * (hi + 0.12);
        _renderer.drawLine(j.anchor + dir * hi, tip, Color{cr, cg, cb, a}, 1.5);
        _renderer.drawLine(tip, tip - dir * 0.06 + side * 0.04, Color{cr, cg, cb, a}, 1.5);
        _renderer.drawLine(tip, tip - dir * 0.06 - side * 0.04, Color{cr, cg, cb, a}, 1.5);
    }
    if (j.breakForce > 0.0) _renderer.drawCircleOutline(j.anchor, 0.17, Color{1.0, 0.35, 0.25, 0.7 * a}, 1.0);
}

void RobotPainter::drawDesignThruster(const DesignThruster& t, bool sel) {
    auto* part = _design.findPart(t.body);
    if (!part) return;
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
            _renderer.drawLine(wPos - d * off - side * 0.1, wPos - d * off + side * 0.1, Color{1.0, 0.85, 0.2, ta},
                               2.0);
    }
}

void RobotPainter::drawDesignSensor(const DesignSensor& s, bool sel) {
    double a = sel ? 1.0 : _render.alpha(RenderLayer::Sensors);
    if (a <= 0.0) return;
    auto* part = _design.findPart(s.body);
    if (!part) return;
    double c = std::cos(part->angle), s2 = std::sin(part->angle);
    Vec2 wOff(s.localOffset.x * c - s.localOffset.y * s2, s.localOffset.x * s2 + s.localOffset.y * c);
    Vec2 wPos = part->pos + wOff;
    drawSensor(wPos, s.radius, Color{sel ? 1.0 : 0.9, sel ? 0.4 : 0.65, 0.2, a});
}

}  // namespace mech
