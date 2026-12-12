// Move-drag snapping of parts to other parts' sides. While a part (or a
// multi-selection) is dragged, each axis either aligns one of its edges/centre
// with a nearby part's edge/centre, or rounds the gap to the nearest part beside
// it to a zoom-dependent step. Guides and the gap value are drawn so offsets can
// be read off and reused. Holding Alt drags freely.
#include "editor/canvas/part_manipulator.h"
#include "editor/editor.h"
#include "editor/ui/ui_text.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace mech {

namespace {
constexpr double kAlignPx = 8.0;  // align when an edge/centre is this close on screen
constexpr double kStepPx = 8.0;  // gap step is the smallest nice value >= this on screen
constexpr double kGapMaxPx = 300.0;  // farther neighbours don't take part in gap snapping
constexpr double kTickPx = 5.0;
constexpr double kStartPx = 3.0;  // drag distance before anything moves
constexpr double kSteps[] = {0.01, 0.02, 0.05, 0.1, 0.25, 0.5, 1.0};

PartManipulator::SnapBox partBox(const DesignPart& p) {
    PartManipulator::SnapBox b{p.pos.x, p.pos.x, p.pos.y, p.pos.y};
    auto add = [&](Vec2 local) {
        const Vec2 w = p.pos + local.rotated(p.angle);
        b.minX = std::min(b.minX, w.x);
        b.maxX = std::max(b.maxX, w.x);
        b.minY = std::min(b.minY, w.y);
        b.maxY = std::max(b.maxY, w.y);
    };
    if (p.shape == DesignPart::Circle) {
        b = {p.pos.x - p.radius, p.pos.x + p.radius, p.pos.y - p.radius, p.pos.y + p.radius};
    } else if (p.shape == DesignPart::Polygon && p.verts.size() >= 3) {
        for (const Vec2& v : p.verts) add(v);
    } else {
        // Box / capsule: width is the full length (a capsule's includes its caps).
        const double hw = p.width * 0.5, hh = p.height * 0.5;
        add(Vec2(-hw, -hh));
        add(Vec2(hw, -hh));
        add(Vec2(hw, hh));
        add(Vec2(-hw, hh));
    }
    return b;
}

double lo(const PartManipulator::SnapBox& b, int axis) {
    return axis == 0 ? b.minX : b.minY;
}
double hi(const PartManipulator::SnapBox& b, int axis) {
    return axis == 0 ? b.maxX : b.maxY;
}
double mid(const PartManipulator::SnapBox& b, int axis) {
    return 0.5 * (lo(b, axis) + hi(b, axis));
}

PartManipulator::SnapBox shifted(PartManipulator::SnapBox b, Vec2 d) {
    b.minX += d.x;
    b.maxX += d.x;
    b.minY += d.y;
    b.maxY += d.y;
    return b;
}
}  // namespace

PartManipulator::SnapBox PartManipulator::boxOf(const DesignPart& p) {
    return partBox(p);
}

namespace {

// Fewest decimals (0-3) that show the step exactly.
int stepDecimals(double s) {
    for (int d = 0; d < 3; ++d) {
        const double k = s * std::pow(10.0, d);
        if (std::fabs(k - std::round(k)) < 1e-9) return d;
    }
    return 3;
}

void labelBox(Renderer& r, double cx, double cy, double fs, const std::string& text, const Color& color) {
    const double tw = measureText(text, fs), th = 7.0 * fs, pad = 3.0;
    const double x = cx - tw * 0.5, y = cy - th * 0.5;
    drawUIRect(r, x - pad, y - pad, tw + 2 * pad, th + 2 * pad, 0.08, 0.09, 0.11, 0.9);
    drawText(r, x, y, fs, text, color);
}
}  // namespace

double PartManipulator::snapStep() const {
    const double need = kStepPx * _uiManager.uiScale() * _ed.worldPerPixel();
    for (double s : kSteps)
        if (s >= need) return s;
    return kSteps[sizeof kSteps / sizeof kSteps[0] - 1];
}

bool PartManipulator::snapDisabled() const {
    GLFWwindow* win = _renderer.window();
    return win &&
           (glfwGetKey(win, GLFW_KEY_LEFT_ALT) == GLFW_PRESS || glfwGetKey(win, GLFW_KEY_RIGHT_ALT) == GLFW_PRESS);
}

void PartManipulator::beginSnap() {
    _snapHasBox = false;
    _snapStarted = false;
    _snapGuides.clear();
    _snapGap[0] = _snapGap[1] = SnapGap{};
    _snapTargets.clear();
    std::vector<int> moving;
    if (_sel.type == SelType::Part)
        moving.push_back(_sel.id);
    else if (_sel.type == SelType::MultiPart)
        moving = _sel.multiIds;
    else if (snapPointDrag()) {
        // Joint anchor / thruster / sensor: a zero-size box at its start position;
        // every part (its host included) is a target.
        const Vec2 p = dragStartPartPos;
        _snapDragBox = {p.x, p.x, p.y, p.y};
        _snapHasBox = true;
        for (const DesignPart& part : _design.parts) _snapTargets.push_back(partBox(part));
        return;
    } else
        return;
    for (int id : moving) {
        const DesignPart* p = _design.findPart(id);
        if (!p) continue;
        const SnapBox b = partBox(*p);
        if (!_snapHasBox) {
            _snapDragBox = b;
            _snapHasBox = true;
            continue;
        }
        _snapDragBox.minX = std::min(_snapDragBox.minX, b.minX);
        _snapDragBox.maxX = std::max(_snapDragBox.maxX, b.maxX);
        _snapDragBox.minY = std::min(_snapDragBox.minY, b.minY);
        _snapDragBox.maxY = std::max(_snapDragBox.maxY, b.maxY);
    }
    for (const DesignPart& p : _design.parts)
        if (std::find(moving.begin(), moving.end(), p.id) == moving.end()) _snapTargets.push_back(partBox(p));
}

Vec2 PartManipulator::snapMove(Vec2 raw) {
    _snapGuides.clear();
    _snapGap[0] = _snapGap[1] = SnapGap{};
    _snapFree = snapDisabled();
    if (!_snapHasBox) return raw;
    const double wpp = _ed.worldPerPixel();
    // A plain click must not nudge the part: nothing moves until the drag starts.
    if (!_snapStarted) {
        if (raw.length() < kStartPx * _uiManager.uiScale() * wpp) return Vec2(0, 0);
        _snapStarted = true;
    }
    if (_snapFree || _snapTargets.empty()) return raw;

    const double S = snapStep();
    const double alignT = kAlignPx * _uiManager.uiScale() * wpp;
    const double gapMax = kGapMaxPx * _uiManager.uiScale() * wpp;
    const SnapBox b = shifted(_snapDragBox, raw);
    double corr[2] = {0.0, 0.0};
    int gapTarget[2] = {-1, -1};

    for (int axis = 0; axis < 2; ++axis) {
        // 1. Align an edge/centre with a nearby part's edge/centre.
        const double dl[3] = {lo(b, axis), mid(b, axis), hi(b, axis)};
        double best = alignT;
        bool aligned = false;
        for (const SnapBox& t : _snapTargets) {
            const double tl[3] = {lo(t, axis), mid(t, axis), hi(t, axis)};
            for (double d : dl)
                for (double l : tl)
                    if (std::fabs(l - d) <= std::fabs(best)) {
                        best = l - d;
                        aligned = true;
                    }
        }
        if (aligned) {
            corr[axis] = best;
            continue;
        }

        // 2. Round the distance to the nearest side of a part beside it (overlapping
        //    on the other axis): the gap outside it, or the inset from its edge when
        //    inside it (an actuator on its host part, or a part on a bigger one).
        const int o = 1 - axis;
        const double slack = std::max(2.0 * S, alignT);
        double bestDiff = gapMax;
        int bestT = -1, bestD = 0, bestS = 0;
        for (int i = 0; i < (int)_snapTargets.size(); ++i) {
            const SnapBox& t = _snapTargets[i];
            if (lo(b, o) > hi(t, o) + slack || lo(t, o) > hi(b, o) + slack) continue;
            for (int ds = 0; ds < 2; ++ds)
                for (int ts = 0; ts < 2; ++ts) {
                    const double diff = (ts ? hi(t, axis) : lo(t, axis)) - (ds ? hi(b, axis) : lo(b, axis));
                    if (std::fabs(diff) < std::fabs(bestDiff)) {
                        bestDiff = diff;
                        bestT = i;
                        bestD = ds;
                        bestS = ts;
                    }
                }
        }
        if (bestT < 0) continue;
        corr[axis] = bestDiff - std::round(bestDiff / S) * S;
        gapTarget[axis] = bestT;
        _snapGap[axis].dSide = bestD;
        _snapGap[axis].tSide = bestS;
    }

    const Vec2 delta(raw.x + corr[0], raw.y + corr[1]);
    const SnapBox f = shifted(_snapDragBox, delta);

    // Gap dimensions, placed in the middle of the shared span on the other axis.
    for (int axis = 0; axis < 2; ++axis) {
        if (gapTarget[axis] < 0) continue;
        const SnapBox& t = _snapTargets[gapTarget[axis]];
        const int o = 1 - axis;
        SnapGap& g = _snapGap[axis];
        g.axis = axis;
        g.a = g.dSide ? hi(f, axis) : lo(f, axis);
        g.b = g.tSide ? hi(t, axis) : lo(t, axis);
        g.value = std::fabs(g.b - g.a);
        const double s0 = std::max(lo(f, o), lo(t, o)), s1 = std::min(hi(f, o), hi(t, o));
        g.across = s0 <= s1 ? 0.5 * (s0 + s1) : mid(f, o);
    }

    // Guides for every edge/centre that now lines up with another part's
    // (whether aligned on purpose or by a rounded gap).
    for (int axis = 0; axis < 2; ++axis) {
        const int o = 1 - axis;
        const double dl[3] = {lo(f, axis), mid(f, axis), hi(f, axis)};
        for (const SnapBox& t : _snapTargets) {
            const double tl[3] = {lo(t, axis), mid(t, axis), hi(t, axis)};
            for (double d : dl)
                for (double l : tl) {
                    if (std::fabs(l - d) > 1e-6) continue;
                    const double from = std::min(lo(f, o), lo(t, o)), to = std::max(hi(f, o), hi(t, o));
                    auto it = std::find_if(_snapGuides.begin(), _snapGuides.end(), [&](const SnapGuide& g) {
                        return g.axis == axis && std::fabs(g.at - d) < 1e-6;
                    });
                    if (it == _snapGuides.end())
                        _snapGuides.push_back({axis, d, from, to});
                    else {
                        it->from = std::min(it->from, from);
                        it->to = std::max(it->to, to);
                    }
                }
        }
    }
    return delta;
}

bool PartManipulator::snapPointDrag() const {
    return _sel.type == SelType::Joint || _sel.type == SelType::Thruster || _sel.type == SelType::Sensor ||
           _sel.type == SelType::RaySensor || _sel.type == SelType::Scanner;
}

bool PartManipulator::snapShowing() const {
    return _ed.leftMouseDown() && dragMode == DragMode::Move && _snapHasBox &&
           (_sel.type == SelType::Part || _sel.type == SelType::MultiPart || snapPointDrag());
}

void PartManipulator::drawSnapGuides() {
    if (!snapShowing() || _snapFree) return;
    const double wpp = _ed.worldPerPixel();
    for (const SnapGuide& g : _snapGuides) {
        const Vec2 a = g.axis == 0 ? Vec2(g.at, g.from) : Vec2(g.from, g.at);
        const Vec2 b = g.axis == 0 ? Vec2(g.at, g.to) : Vec2(g.to, g.at);
        _renderer.drawLine(a, b, Color{0.35, 0.85, 1.0, 0.85}, 1.0);
    }
    const double tick = kTickPx * wpp;
    for (const SnapGap& g : _snapGap) {
        if (g.axis < 0) continue;
        auto pt = [&](double along, double across) { return g.axis == 0 ? Vec2(along, across) : Vec2(across, along); };
        _renderer.drawLine(pt(g.a, g.across), pt(g.b, g.across), Color{1.0, 0.6, 0.2, 0.95}, 1.5);
        _renderer.drawLine(pt(g.a, g.across - tick), pt(g.a, g.across + tick), Color{1.0, 0.6, 0.2, 0.95}, 1.5);
        _renderer.drawLine(pt(g.b, g.across - tick), pt(g.b, g.across + tick), Color{1.0, 0.6, 0.2, 0.95}, 1.5);
    }
}

void PartManipulator::drawSnapLabels() {
    if (!snapShowing() || _snapFree) return;
    auto lm = _uiManager.layout();
    const double fs = lm.fontSmall();
    const int dec = stepDecimals(snapStep());
    for (const SnapGap& g : _snapGap) {
        if (g.axis < 0) continue;
        const double along = 0.5 * (g.a + g.b);
        Vec2 ui = _ed.designToUi(g.axis == 0 ? Vec2(along, g.across) : Vec2(g.across, along));
        // Keep the label off the dimension line.
        if (g.axis == 0)
            ui.y += 7.0 * fs;
        else
            ui.x += measureText("0.00", fs) * 0.5 + 10.0;
        char buf[32];
        std::snprintf(buf, sizeof buf, "%.*f", dec, std::fabs(g.value) < 1e-9 ? 0.0 : g.value);
        labelBox(_renderer, ui.x, ui.y, fs, buf, Color{1.0, 0.7, 0.35});
    }
}

std::string PartManipulator::moveDragLabel() const {
    // Show the value the properties panel shows: part centre, joint anchor, or an
    // attachment's offset on its host part.
    Vec2 v;
    const char* prefix = "";
    auto local = [&](int body, Vec2 off) {
        prefix = "local ";
        v = off;
        return _design.findPart(body) != nullptr;
    };
    bool ok = false;
    switch (_sel.type) {
        case SelType::Joint:
            if (auto* j = _design.findJoint(_sel.id)) {
                v = j->anchor;
                ok = true;
            }
            break;
        case SelType::Thruster:
            if (auto* t = _design.findThruster(_sel.id)) ok = local(t->body, t->localOffset);
            break;
        case SelType::Sensor:
            if (auto* s = _design.findSensor(_sel.id)) ok = local(s->body, s->localOffset);
            break;
        case SelType::RaySensor:
            if (auto* s = _design.findRaySensor(_sel.id)) ok = local(s->body, s->localOffset);
            break;
        case SelType::Scanner:
            if (auto* s = _design.findScanner(_sel.id)) ok = local(s->body, s->localOffset);
            break;
        default:
            if (const DesignPart* p = _design.findPart(_sel.type == SelType::Part  ? _sel.id
                                                       : pendingMultiClickId != -1 ? pendingMultiClickId
                                                       : _sel.multiIds.empty()     ? -1
                                                                                   : _sel.multiIds[0])) {
                v = p->pos;
                ok = true;
            }
    }
    if (!ok) return "";
    char buf[112];
    if (_snapFree)
        std::snprintf(buf, sizeof buf, "%sx %.3f  y %.3f   free", prefix, v.x, v.y);
    else {
        const double s = snapStep();
        std::snprintf(buf, sizeof buf, "%sx %.3f  y %.3f   step %.*f  (Alt: free)", prefix, v.x, v.y, stepDecimals(s),
                      s);
    }
    return buf;
}

void PartManipulator::debugMove(SelType t, int id, Vec2 delta) {
    _ed.select(t, id);
    if (_sel.type != t) return;
    beginMoveDrag(Vec2(0, 0));  // only the delta from the press point matters
    if (dragMode != DragMode::Move) return;
    _ed.debugHoldLeftMouse();  // keep the guides visible for the screenshot
    updateDrag(delta);
}

}  // namespace mech
