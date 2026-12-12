// Canvas hover highlighting, selection-priority hit tests, and the resize /
// rotate handles drawn on the selected part or around a multi-selection.
#include "editor/canvas/part_manipulator.h"
#include "editor/editor.h"
#include "editor/ui/ui_text.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace mech {

namespace {
constexpr double kHandlePx = 3.5;  // half size of a handle square
constexpr double kHandlePickPx = 6.0;
constexpr double kHandleOutPx = 5.0;  // handles sit this far outside the outline   // pick radius around a handle
constexpr double kRotateGapPx = 24.0;
constexpr double kMinEdgePx =
    36.0;  // hide edge handles on sides shorter than this on screen  // rotate handle distance beyond the top edge
constexpr double kMinSize = 0.05;
constexpr double kSnap = M_PI / 12.0;  // 15 degrees

// Hover colour (light cyan); selection stays yellow.
constexpr Color kHover{0.45, 0.9, 1.0};

// Round rotate handle with a small curved-arrow glyph.
void drawRotateGlyph(Renderer& r, Vec2 pos, double s, const Color& color) {
    r.drawCircle(pos, s * 1.1, Color{0.07, 0.08, 0.10, 1.0});
    r.drawCircleOutline(pos, s * 1.1, color, 2.0);
    std::vector<Vec2> glyph;
    for (int k = 0; k <= 8; ++k) {
        const double a = 0.6 + 4.2 * k / 8.0;
        glyph.push_back(pos + Vec2(std::cos(a), std::sin(a)) * (s * 0.55));
    }
    r.drawPolyline(glyph, color, 1.0, 1.0, 1.5);
}

Vec2 attachWorld(const DesignPart& part, Vec2 localOffset) {
    return part.pos + localOffset.rotated(part.angle);
}

// Distance from the part centre to its top edge in the part's local frame
// (where the rotate stem starts).
double partTopExtent(const DesignPart& p) {
    switch (p.shape) {
        case DesignPart::Circle: return p.radius;
        case DesignPart::Polygon: {
            double top = 0.0;
            for (auto& v : p.verts) top = std::max(top, v.y);
            return p.verts.size() >= 3 ? top : p.height * 0.5;
        }
        default: return p.height * 0.5;
    }
}

void dashedLine(Renderer& r, Vec2 a, Vec2 b, double dash, const Color& color) {
    const double len = (b - a).length();
    if (len < 1e-9 || dash <= 0) return;
    const Vec2 d = (b - a) * (1.0 / len);
    for (double t = 0; t < len; t += dash * 2.0) r.drawLine(a + d * t, a + d * std::min(len, t + dash), color, 1.5);
}

void dashedBox(Renderer& r, const DesignPart& b, double dash, const Color& color) {
    const double hw = b.width * 0.5, hh = b.height * 0.5;
    Vec2 c[4] = {Vec2(-hw, -hh), Vec2(hw, -hh), Vec2(hw, hh), Vec2(-hw, hh)};
    for (auto& v : c) v = b.pos + v.rotated(b.angle);
    for (int i = 0; i < 4; ++i) dashedLine(r, c[i], c[(i + 1) % 4], dash, color);
}

// A box's corner / edge handle (local axis signs `sign`) dragged from mStart to m, both in the box's
// frame at the start pose: its new size, and its new centre in that frame. The grab offset (handles
// sit outside the outline) is removed so the edge doesn't jump. Shift: symmetric about the centre,
// and a corner keeps the aspect ratio; otherwise the opposite corner / edge stays put.
void resizeBoxLocal(const DesignPart& p0, Vec2 sign, bool corner, Vec2 mStart, Vec2 m, bool shift, double& w,
                    double& hgt, Vec2& centreLocal) {
    const double hw0 = p0.width * 0.5, hh0 = p0.height * 0.5;
    if (sign.x != 0) m.x += sign.x * hw0 - mStart.x;
    if (sign.y != 0) m.y += sign.y * hh0 - mStart.y;
    w = p0.width;
    hgt = p0.height;
    centreLocal = Vec2(0, 0);
    if (shift) {
        if (corner) {
            const double k = std::max(std::fabs(m.x) / hw0, std::fabs(m.y) / hh0);
            w = p0.width * k;
            hgt = p0.height * k;
        } else {
            if (sign.x != 0) w = 2.0 * sign.x * m.x;
            if (sign.y != 0) hgt = 2.0 * sign.y * m.y;
        }
        w = std::max(kMinSize, w);
        hgt = std::max(kMinSize, hgt);
        return;
    }
    if (sign.x != 0) {
        const double fixed = -sign.x * hw0;
        w = std::max(kMinSize, sign.x * (m.x - fixed));
        centreLocal.x = fixed + sign.x * w * 0.5;
    }
    if (sign.y != 0) {
        const double fixed = -sign.y * hh0;
        hgt = std::max(kMinSize, sign.y * (m.y - fixed));
        centreLocal.y = fixed + sign.y * hgt * 0.5;
    }
}
}  // namespace

bool PartManipulator::handleFrame(DesignPart& out) const {
    if (_sel.type == SelType::Part) {
        const DesignPart* p = _design.findPart(_sel.id);
        if (!p) return false;
        out = *p;
        return true;
    }
    if (_sel.type != SelType::MultiPart) return false;
    if (draggingPart && dragMode == DragMode::Rotate && !_dragStartGroup.empty()) {
        out = _dragStartPart;  // the box at the press, turned with the parts
        out.angle = _groupTurn;
        return true;
    }
    SnapBox b;
    bool any = false;
    for (int pid : _sel.multiIds) {
        const DesignPart* p = _design.findPart(pid);
        if (!p) continue;
        const SnapBox pb = boxOf(*p);
        if (!any) b = pb;
        b.minX = std::min(b.minX, pb.minX);
        b.maxX = std::max(b.maxX, pb.maxX);
        b.minY = std::min(b.minY, pb.minY);
        b.maxY = std::max(b.maxY, pb.maxY);
        any = true;
    }
    if (!any) return false;
    out = DesignPart{};
    out.id = -1;
    out.shape = DesignPart::Box;
    out.pos = Vec2((b.minX + b.maxX) * 0.5, (b.minY + b.maxY) * 0.5);
    out.angle = 0.0;
    out.width = std::max(kMinSize, b.maxX - b.minX);
    out.height = std::max(kMinSize, b.maxY - b.minY);
    out.verts.clear();
    return true;
}

// Handle ids: box corners 0-3, edges 4-7, rotate 8; circle radius 9, rotate 8;
// polygon vertices kVertexHandleBase+i (capsules/polygons also get the box handles).
// Edge handles are left out on sides too short on screen to hold them.
std::vector<PartManipulator::PartHandle> PartManipulator::partHandles(const DesignPart& p) const {
    std::vector<PartHandle> out;
    const double wpp = _ed.worldPerPixel();
    const double gap = kRotateGapPx * wpp;
    const double out_ = kHandleOutPx * wpp;
    auto add = [&](int id, HandleKind k, Vec2 sign, Vec2 local) {
        out.push_back({id, k, sign, p.pos + local.rotated(p.angle)});
    };
    if (p.shape != DesignPart::Circle) {
        const double hw = p.width * 0.5, hh = p.height * 0.5;
        const Vec2 corners[4] = {Vec2(-1, -1), Vec2(1, -1), Vec2(1, 1), Vec2(-1, 1)};
        for (int i = 0; i < 4; ++i)
            add(i, HandleKind::Corner, corners[i], Vec2(corners[i].x * (hw + out_), corners[i].y * (hh + out_)));
        const Vec2 edges[4] = {Vec2(1, 0), Vec2(-1, 0), Vec2(0, 1), Vec2(0, -1)};
        for (int i = 0; i < 4; ++i) {
            const double side = edges[i].x != 0 ? p.height : p.width;  // length of the side the handle sits on
            if (side / wpp < kMinEdgePx) continue;
            add(4 + i, HandleKind::Edge, edges[i], Vec2(edges[i].x * (hw + out_), edges[i].y * (hh + out_)));
        }
        add(8, HandleKind::Rotate, Vec2(0, 0), Vec2(0, hh + gap));
        if (p.shape == DesignPart::Polygon)
            for (size_t i = 0; i < p.verts.size(); ++i)
                add(kVertexHandleBase + (int)i, HandleKind::Vertex, Vec2(0, 0), p.verts[i]);
    } else {
        add(9, HandleKind::Radius, Vec2(1, 0), Vec2(p.radius + out_, 0));
        add(8, HandleKind::Rotate, Vec2(0, 0), Vec2(0, p.radius + gap));
    }
    return out;
}

const PartManipulator::PartHandle* PartManipulator::findHandle(const std::vector<PartHandle>& hs, int id) {
    for (auto& h : hs)
        if (h.id == id) return &h;
    return nullptr;
}

// Thruster arrow as drawn by PartManipulator::drawThruster; the rotate handle sits past its tip.
bool PartManipulator::thrusterRotateHandle(Vec2& base, Vec2& tip, Vec2& handle) const {
    if (_sel.type != SelType::Thruster) return false;
    const DesignThruster* t = _design.findThruster(_sel.id);
    const DesignPart* part = t ? _design.findPart(t->body) : nullptr;
    if (!part) return false;
    Vec2 dir = t->localDirection.rotated(part->angle).normalized();
    if (t->maxForce < 0) dir = -dir;
    const double arrowLen = 0.45 * std::min(std::fabs(t->maxForce) / 0.5, 1.0) + 0.15;
    base = attachWorld(*part, t->localOffset);
    tip = base + dir * arrowLen;
    handle = tip + dir * (kRotateGapPx * 0.6 * _ed.worldPerPixel());
    return true;
}

// Piston/wheel axis handle: past the upper end of the stroke along the axis.
bool PartManipulator::jointAxisHandle(Vec2& anchor, Vec2& handle) const {
    if (_sel.type != SelType::Joint) return false;
    const DesignJoint* j = _design.findJoint(_sel.id);
    const DesignPart* a = j ? _design.findPart(j->bodyA) : nullptr;
    if (!a || j->type == DesignJoint::Type::Hinge) return false;
    const double ang = a->angle + j->axisAngle;
    const Vec2 dir(std::cos(ang), std::sin(ang));
    anchor = j->anchor;
    handle = anchor + dir * (std::max(j->lowerTranslation, j->upperTranslation) + 0.12 +
                             kRotateGapPx * 0.6 * _ed.worldPerPixel());
    return true;
}

int PartManipulator::pickHandle(Vec2 wp) const {
    if (_sel.type == SelType::Joint) {
        Vec2 anchor, h;
        if (jointAxisHandle(anchor, h) && (h - wp).length() <= kHandlePickPx * _ed.worldPerPixel())
            return kJointAxisHandle;
        return -1;
    }
    if (_sel.type == SelType::Thruster) {
        Vec2 base, tip, h;
        if (thrusterRotateHandle(base, tip, h) && (h - wp).length() <= kHandlePickPx * _ed.worldPerPixel())
            return kThrusterRotateHandle;
        return -1;
    }
    DesignPart frame;
    if (!handleFrame(frame)) return -1;
    const double r = kHandlePickPx * _ed.worldPerPixel();
    auto hs = partHandles(frame);
    int best = -1;
    double bestD = r;
    for (auto& h : hs) {
        const double d = (h.world - wp).length();
        if (d <= bestD) {
            bestD = d;
            best = h.id;
        }
    }
    return best;
}

bool PartManipulator::hitSelected(Vec2 wp) const {
    switch (_sel.type) {
        case SelType::Part: {
            auto* p = _design.findPart(_sel.id);
            return p && p->contains(wp);
        }
        case SelType::MultiPart:
            for (int pid : _sel.multiIds) {
                auto* p = _design.findPart(pid);
                if (p && p->contains(wp)) return true;
            }
            return false;
        case SelType::Joint: {
            auto* j = _design.findJoint(_sel.id);
            return j && (j->anchor - wp).length() < 0.35;
        }
        case SelType::Thruster: {
            auto* t = _design.findThruster(_sel.id);
            auto* part = t ? _design.findPart(t->body) : nullptr;
            return part && (attachWorld(*part, t->localOffset) - wp).length() < 0.35;
        }
        case SelType::Sensor: {
            auto* s = _design.findSensor(_sel.id);
            auto* part = s ? _design.findPart(s->body) : nullptr;
            return part && (attachWorld(*part, s->localOffset) - wp).length() < 0.35 + s->radius;
        }
        case SelType::RaySensor: {
            auto* s = _design.findRaySensor(_sel.id);
            auto* part = s ? _design.findPart(s->body) : nullptr;
            return part && (attachWorld(*part, s->localOffset) - wp).length() < 0.35;
        }
        case SelType::Scanner: {
            auto* s = _design.findScanner(_sel.id);
            auto* part = s ? _design.findPart(s->body) : nullptr;
            return part && (attachWorld(*part, s->localOffset) - wp).length() < 0.35;
        }
        default: return false;
    }
}

bool PartManipulator::pickAny(Vec2 wp, SelType& t, int& id) const {
    if ((id = _design.pickPart(wp, 0.12)) != -1) {
        t = SelType::Part;
        return true;
    }
    if ((id = _design.pickJoint(wp, 0.3)) != -1) {
        t = SelType::Joint;
        return true;
    }
    if ((id = _design.pickThruster(wp, 0.35)) != -1) {
        t = SelType::Thruster;
        return true;
    }
    if ((id = _design.pickSensor(wp, 0.35)) != -1) {
        t = SelType::Sensor;
        return true;
    }
    if ((id = _design.pickRaySensor(wp, 0.3)) != -1) {
        t = SelType::RaySensor;
        return true;
    }
    if ((id = _design.pickScanner(wp, 0.3)) != -1) {
        t = SelType::Scanner;
        return true;
    }
    t = SelType::None;
    id = -1;
    return false;
}

void PartManipulator::resetMultiDrag() {
    dragStartMultiPos.clear();
    dragStartJointAnchors.clear();
    pendingMultiClickId = -1;
    pendingCtrl = false;
    hasDraggedMulti = false;
}

// A press on a part of the multi-selection starts dragging all of them without changing the
// selection yet: collapsing to that part (or toggling it, with Ctrl / Shift) is decided on release,
// if the mouse did not move. False: the press was not on a selected part.
bool PartManipulator::beginMultiDrag(Vec2 worldPos, bool toggleOnRelease) {
    int hit = _design.pickPart(worldPos, 0.12);
    bool onSelected = false;
    if (hit != -1) {
        for (int pid : _sel.multiIds)
            if (pid == hit) {
                onSelected = true;
                break;
            }
        // Fallback to contains check for tolerance (pickPart may miss edge clicks)
        if (!onSelected) {
            for (int pid : _sel.multiIds) {
                auto* pp = _design.findPart(pid);
                if (pp && pp->contains(worldPos)) {
                    onSelected = true;
                    hit = pid;
                    break;
                }
            }
        }
    } else {
        // hit==-1 but we might still be inside a selected part (contains is stricter)
        for (int pid : _sel.multiIds) {
            auto* pp = _design.findPart(pid);
            if (pp && pp->contains(worldPos)) {
                onSelected = true;
                hit = pid;
                break;
            }
        }
    }
    if (!onSelected) return false;
    pendingMultiClickId = hit;
    pendingCtrl = toggleOnRelease;
    hasDraggedMulti = false;
    draggingPart = true;
    dragMode = DragMode::Move;
    dragStartWorld = worldPos;
    dragStartMultiPos.clear();
    dragStartJointAnchors.clear();
    for (int pid : _sel.multiIds) {
        auto* pp = _design.findPart(pid);
        if (pp) dragStartMultiPos[pid] = pp->pos;
    }
    for (auto& j : _design.joints) {
        if (_sel.hasMultiPart(j.bodyA) || _sel.hasMultiPart(j.bodyB)) {
            dragStartJointAnchors[j.id] = j.anchor;
        }
    }
    beginSnap();
    return true;
}

void PartManipulator::beginMoveDrag(Vec2 wp) {
    draggingPart = true;
    dragMode = DragMode::Move;
    dragStartWorld = wp;
    switch (_sel.type) {
        case SelType::Part:
            if (auto* p = _design.findPart(_sel.id)) dragStartPartPos = p->pos;
            break;
        case SelType::MultiPart:
            dragStartMultiPos.clear();
            dragStartJointAnchors.clear();
            for (int pid : _sel.multiIds)
                if (auto* p = _design.findPart(pid)) dragStartMultiPos[pid] = p->pos;
            for (auto& j : _design.joints)
                if (_sel.hasMultiPart(j.bodyA) || _sel.hasMultiPart(j.bodyB)) dragStartJointAnchors[j.id] = j.anchor;
            break;
        case SelType::Joint:
            if (auto* j = _design.findJoint(_sel.id)) dragStartPartPos = j->anchor;
            break;
        case SelType::Thruster:
            if (auto* t = _design.findThruster(_sel.id))
                if (auto* part = _design.findPart(t->body)) dragStartPartPos = attachWorld(*part, t->localOffset);
            break;
        case SelType::Sensor:
            if (auto* s = _design.findSensor(_sel.id))
                if (auto* part = _design.findPart(s->body)) dragStartPartPos = attachWorld(*part, s->localOffset);
            break;
        case SelType::Scanner:
            if (auto* s = _design.findScanner(_sel.id))
                if (auto* part = _design.findPart(s->body)) dragStartPartPos = attachWorld(*part, s->localOffset);
            break;
        case SelType::RaySensor:
            if (auto* s = _design.findRaySensor(_sel.id))
                if (auto* part = _design.findPart(s->body)) dragStartPartPos = attachWorld(*part, s->localOffset);
            break;
        default:
            draggingPart = false;
            dragMode = DragMode::None;
            break;
    }
    beginSnap();
}

void PartManipulator::beginHandleDrag(int handle, Vec2 wp) {
    if (handle == kJointAxisHandle) {
        Vec2 anchor, h;
        auto* j = _design.findJoint(_sel.id);
        if (!j || !jointAxisHandle(anchor, h)) return;
        draggingPart = true;
        dragHandle = handle;
        dragMode = DragMode::Rotate;
        dragStartWorld = wp;
        dragStartPartPos = anchor;  // pivot
        _dragStartAxis = j->axisAngle;
        _dragStartMouseAngle = std::atan2(wp.y - anchor.y, wp.x - anchor.x);
        return;
    }
    if (handle == kThrusterRotateHandle) {
        Vec2 base, tip, h;
        auto* t = _design.findThruster(_sel.id);
        if (!t || !thrusterRotateHandle(base, tip, h)) return;
        draggingPart = true;
        dragHandle = handle;
        dragMode = DragMode::Rotate;
        dragStartWorld = wp;
        dragStartPartPos = base;  // pivot
        _dragStartThrusterDir = t->localDirection;
        _dragStartMouseAngle = std::atan2(wp.y - base.y, wp.x - base.x);
        return;
    }
    DesignPart frame;
    if (!handleFrame(frame)) return;
    auto hs = partHandles(frame);
    const PartHandle* h = findHandle(hs, handle);
    if (!h) return;
    draggingPart = true;
    dragHandle = handle;
    dragMode = h->kind == HandleKind::Rotate ? DragMode::Rotate : DragMode::Resize;
    dragStartWorld = wp;
    _dragStartPart = frame;
    _dragStartVerts = frame.verts;
    _dragStartMouseAngle = std::atan2(wp.y - frame.pos.y, wp.x - frame.pos.x);
    // The parts that change, their joints and attachments, as they are at the press.
    _dragStartGroup.clear();
    _groupTurn = 0.0;
    if (_sel.type == SelType::MultiPart) {
        for (int pid : _sel.multiIds)
            if (const DesignPart* p = _design.findPart(pid)) _dragStartGroup[pid] = *p;
    }
    auto moving = [&](int body) {
        return _sel.type == SelType::MultiPart ? _dragStartGroup.count(body) > 0 : body == frame.id;
    };
    dragStartJointAnchors.clear();
    for (auto& j : _design.joints)
        if (moving(j.bodyA) || moving(j.bodyB)) dragStartJointAnchors[j.id] = j.anchor;
    _dragStartThrusterOff.clear();
    _dragStartSensorOff.clear();
    _dragStartRayOff.clear();
    _dragStartScanOff.clear();
    for (auto& t : _design.thrusters)
        if (moving(t.body)) _dragStartThrusterOff[t.id] = t.localOffset;
    for (auto& s : _design.sensors)
        if (moving(s.body)) _dragStartSensorOff[s.id] = s.localOffset;
    for (auto& s : _design.raySensors)
        if (moving(s.body)) _dragStartRayOff[s.id] = s.localOffset;
    for (auto& s : _design.scanners)
        if (moving(s.body)) _dragStartScanOff[s.id] = s.localOffset;
}

// Multi-selection: the parts follow the box. A rotation turns each part about the box centre. A
// resize maps every point by the box's scale (sx, sy); a part's own sides scale by how much the
// box scale stretches its axes, so a part at an angle stays its shape (exact for uniform scaling
// and for parts at multiples of 90 degrees). Joint anchors follow the map, attachments their part.
void PartManipulator::updateGroupDrag(Vec2 wp, bool shift) {
    const DesignPart& box0 = _dragStartPart;
    const Vec2 c0 = box0.pos;
    if (dragMode == DragMode::Rotate) {
        double d = std::remainder(std::atan2(wp.y - c0.y, wp.x - c0.x) - _dragStartMouseAngle, 2.0 * M_PI);
        if (shift) d = std::round(d / kSnap) * kSnap;
        _groupTurn = d;
        for (auto& [pid, p0] : _dragStartGroup) {
            DesignPart* p = _design.findPart(pid);
            if (!p) continue;
            p->pos = c0 + (p0.pos - c0).rotated(d);
            p->angle = std::remainder(p0.angle + d, 2.0 * M_PI);
        }
        for (auto& j : _design.joints) {
            auto it = dragStartJointAnchors.find(j.id);
            if (it == dragStartJointAnchors.end()) continue;
            j.anchor = c0 + (it->second - c0).rotated(d);
            refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
        }
        return;
    }
    auto hs = partHandles(box0);
    const PartHandle* h = findHandle(hs, dragHandle);
    if (!h || h->kind == HandleKind::Rotate) return;
    double w, hgt;
    Vec2 centreLocal;
    resizeBoxLocal(box0, h->sign, h->kind == HandleKind::Corner, dragStartWorld - c0, wp - c0, shift, w, hgt,
                   centreLocal);
    const double sx = w / box0.width, sy = hgt / box0.height;
    const Vec2 c1 = c0 + centreLocal;
    auto map = [&](Vec2 q) { return c1 + Vec2((q.x - c0.x) * sx, (q.y - c0.y) * sy); };

    std::unordered_map<int, Vec2> partScale;  // part id -> scale of its local axes
    for (auto& [pid, p0] : _dragStartGroup) {
        DesignPart* p = _design.findPart(pid);
        if (!p) continue;
        p->pos = map(p0.pos);
        p->angle = p0.angle;
        if (p0.shape == DesignPart::Circle) {
            p->radius = std::max(kMinSize, p0.radius * std::sqrt(sx * sy));
            const double k = p->radius / std::max(1e-9, p0.radius);
            partScale[pid] = Vec2(k, k);
            continue;
        }
        const double c = std::cos(p0.angle), s = std::sin(p0.angle);
        p->width = std::max(kMinSize, p0.width * std::hypot(sx * c, sy * s));
        p->height = std::max(kMinSize, p0.height * std::hypot(sx * s, sy * c));
        if (p0.shape == DesignPart::Capsule) p->width = std::max(p->width, p->height);  // length includes the caps
        const Vec2 k(p->width / p0.width, p->height / p0.height);
        partScale[pid] = k;
        if (p0.shape == DesignPart::Polygon) {
            p->verts = p0.verts;
            for (auto& v : p->verts) v = Vec2(v.x * k.x, v.y * k.y);
        }
    }
    auto scaled = [&](int body, Vec2 off) {
        auto it = partScale.find(body);
        return it == partScale.end() ? off : Vec2(off.x * it->second.x, off.y * it->second.y);
    };
    for (auto& t : _design.thrusters) {
        auto it = _dragStartThrusterOff.find(t.id);
        if (it == _dragStartThrusterOff.end()) continue;
        t.localOffset = scaled(t.body, it->second);
        _ed.syncLiveThruster(t.id);
    }
    for (auto& s : _design.sensors) {
        auto it = _dragStartSensorOff.find(s.id);
        if (it != _dragStartSensorOff.end()) s.localOffset = scaled(s.body, it->second);
    }
    for (auto& s : _design.raySensors) {
        auto it = _dragStartRayOff.find(s.id);
        if (it != _dragStartRayOff.end()) s.localOffset = scaled(s.body, it->second);
    }
    for (auto& s : _design.scanners) {
        auto it = _dragStartScanOff.find(s.id);
        if (it != _dragStartScanOff.end()) s.localOffset = scaled(s.body, it->second);
    }
    for (auto& j : _design.joints) {
        auto it = dragStartJointAnchors.find(j.id);
        if (it == dragStartJointAnchors.end()) continue;
        j.anchor = map(it->second);
        refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
    }
}

// Everything is recomputed from the start-of-drag snapshot so nothing drifts.
void PartManipulator::updateHandleDrag(Vec2 wp, bool shift) {
    if (dragHandle == kJointAxisHandle) {
        auto* j = _design.findJoint(_sel.id);
        auto* a = j ? _design.findPart(j->bodyA) : nullptr;
        if (!a) return;
        const Vec2 pivot = dragStartPartPos;
        const double d = std::atan2(wp.y - pivot.y, wp.x - pivot.x) - _dragStartMouseAngle;
        // Shift snaps the axis' world direction to 15 degrees.
        double world = a->angle + _dragStartAxis + d;
        if (shift) world = std::round(world / kSnap) * kSnap;
        j->axisAngle = std::remainder(world - a->angle, 2.0 * M_PI);
        return;
    }
    if (dragHandle == kThrusterRotateHandle) {
        auto* t = _design.findThruster(_sel.id);
        if (!t) return;
        const Vec2 pivot = dragStartPartPos;
        const double d = std::atan2(wp.y - pivot.y, wp.x - pivot.x) - _dragStartMouseAngle;
        // Direction relative to the host part; Shift snaps it to 15 degrees.
        double ang = std::atan2(_dragStartThrusterDir.y, _dragStartThrusterDir.x) + d;
        if (shift) ang = std::round(ang / kSnap) * kSnap;
        t->localDirection = Vec2(std::cos(ang), std::sin(ang));
        _ed.syncLiveThruster(t->id);
        return;
    }
    if (_sel.type == SelType::MultiPart) {
        updateGroupDrag(wp, shift);
        return;
    }
    auto* p = _design.findPart(_sel.id);
    if (!p) return;
    const DesignPart& p0 = _dragStartPart;
    auto hs = partHandles(p0);
    const PartHandle* hp = findHandle(hs, dragHandle);
    if (!hp) return;
    const PartHandle h = *hp;

    if (dragMode == DragMode::Rotate) {
        double ang = p0.angle + (std::atan2(wp.y - p0.pos.y, wp.x - p0.pos.x) - _dragStartMouseAngle);
        ang = std::remainder(ang, 2.0 * M_PI);
        if (shift) ang = std::round(ang / kSnap) * kSnap;
        p->angle = ang;
        p->pos = p0.pos;
        const double d = ang - p0.angle;
        for (auto& j : _design.joints) {
            auto it = dragStartJointAnchors.find(j.id);
            if (it == dragStartJointAnchors.end()) continue;
            j.anchor = p0.pos + (it->second - p0.pos).rotated(d);
            refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
        }
        return;
    }

    if (h.kind == HandleKind::Vertex) {
        // Move one polygon corner (part-local); the hull is rebuilt on release.
        const int vi = dragHandle - kVertexHandleBase;
        if (vi < 0 || vi >= (int)p->verts.size() || vi >= (int)_dragStartVerts.size()) return;
        const Vec2 mStart = toLocalSpace(dragStartWorld - p0.pos, p0.angle);
        const Vec2 m = toLocalSpace(wp - p0.pos, p0.angle);
        Vec2 v = _dragStartVerts[vi] + (m - mStart);
        if (shift) v = Vec2(std::round(v.x / 0.05) * 0.05, std::round(v.y / 0.05) * 0.05);
        p->verts[vi] = v;
        return;
    }

    // Resize: work in the part's local frame at the start pose.
    const Vec2 mStart = toLocalSpace(dragStartWorld - p0.pos, p0.angle);
    const Vec2 m = toLocalSpace(wp - p0.pos, p0.angle);
    Vec2 centreLocal(0, 0);
    double rx = 1.0, ry = 1.0;
    if (p0.shape == DesignPart::Circle) {
        p->radius = std::max(kMinSize, m.length() + (p0.radius - mStart.length()));
        rx = ry = p->radius / std::max(1e-9, p0.radius);
    } else {
        double w, hgt;
        resizeBoxLocal(p0, h.sign, h.kind == HandleKind::Corner, mStart, m, shift, w, hgt, centreLocal);
        if (p0.shape == DesignPart::Capsule) w = std::max(w, hgt);  // length includes the caps
        p->width = w;
        p->height = hgt;
        rx = w / p0.width;
        ry = hgt / p0.height;
        if (p0.shape == DesignPart::Polygon) {
            p->verts = _dragStartVerts;
            for (auto& v : p->verts) v = Vec2(v.x * rx, v.y * ry);
        }
    }
    p->pos = p0.pos + centreLocal.rotated(p0.angle);
    p->angle = p0.angle;

    auto scale = [&](Vec2 v) { return Vec2(v.x * rx, v.y * ry); };
    for (auto& t : _design.thrusters) {
        auto it = _dragStartThrusterOff.find(t.id);
        if (it != _dragStartThrusterOff.end()) {
            t.localOffset = scale(it->second);
            _ed.syncLiveThruster(t.id);
        }
    }
    for (auto& s : _design.sensors) {
        auto it = _dragStartSensorOff.find(s.id);
        if (it != _dragStartSensorOff.end()) s.localOffset = scale(it->second);
    }
    for (auto& s : _design.raySensors) {
        auto it = _dragStartRayOff.find(s.id);
        if (it != _dragStartRayOff.end()) s.localOffset = scale(it->second);
    }
    for (auto& s : _design.scanners) {
        auto it = _dragStartScanOff.find(s.id);
        if (it != _dragStartScanOff.end()) s.localOffset = scale(it->second);
    }
    for (auto& j : _design.joints) {
        auto it = dragStartJointAnchors.find(j.id);
        if (it == dragStartJointAnchors.end()) continue;
        const Vec2 L = toLocalSpace(it->second - p0.pos, p0.angle);
        j.anchor = p0.pos + (centreLocal + scale(L)).rotated(p0.angle);
        refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
    }
}

// Called once per frame: what a click at the cursor would act on, and the cursor shape.
void PartManipulator::updateDrag(Vec2 worldPos) {
    const Vec2 rawDelta = worldPos - dragStartWorld;
    Vec2 delta = rawDelta;
    delta = snapMove(delta);  // no-op unless beginSnap() set up this selection
    if (_sel.type == SelType::MultiPart) {
        for (int pid : _sel.multiIds) {
            auto* pp = _design.findPart(pid);
            if (!pp) continue;
            auto it = dragStartMultiPos.find(pid);
            if (it == dragStartMultiPos.end()) continue;
            pp->pos = it->second + delta;
        }
        for (auto& j : _design.joints) {
            auto it = dragStartJointAnchors.find(j.id);
            if (it != dragStartJointAnchors.end()) {
                j.anchor = it->second + delta;
                refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
            }
        }
        // In case joints were created without being in dragStartJointAnchors (e.g. new joints after drag started)
        // fallback: ensure any joint touching selection that wasn't captured gets moved once
        // We capture all at drag start, so nothing more needed.
        if (pendingMultiClickId != -1) {
            double dx = rawDelta.x, dy = rawDelta.y;
            if (std::sqrt(dx * dx + dy * dy) > 0.02) hasDraggedMulti = true;
        }
        return;
    }
    if (_sel.type == SelType::Part) {
        auto* p = _design.findPart(_sel.id);
        if (!p) return;
        Vec2 newPos = dragStartPartPos + delta;
        Vec2 moveDelta = newPos - p->pos;
        p->pos = newPos;
        for (auto& j : _design.joints)
            if (j.bodyA == p->id || j.bodyB == p->id) {
                j.anchor += moveDelta;
                refreshJointLocals(j, _design.findPart(j.bodyA), _design.findPart(j.bodyB));
            }
    } else if (_sel.type == SelType::Joint) {
        auto* j = _design.findJoint(_sel.id);
        if (!j) return;
        j->anchor = dragStartPartPos + delta;
        refreshJointLocals(*j, _design.findPart(j->bodyA), _design.findPart(j->bodyB));
    } else if (_sel.type == SelType::Thruster) {
        auto* t = _design.findThruster(_sel.id);
        if (!t) return;
        auto* part = _design.findPart(t->body);
        if (!part) return;
        Vec2 newWorldPos = dragStartPartPos + delta;
        t->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
        _ed.syncLiveThruster(t->id);
    } else if (_sel.type == SelType::Sensor) {
        auto* s = _design.findSensor(_sel.id);
        if (!s) return;
        auto* part = _design.findPart(s->body);
        if (!part) return;
        Vec2 newWorldPos = dragStartPartPos + delta;
        s->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
    } else if (_sel.type == SelType::RaySensor) {
        auto* s = _design.findRaySensor(_sel.id);
        if (!s) return;
        auto* part = _design.findPart(s->body);
        if (!part) return;
        Vec2 newWorldPos = dragStartPartPos + delta;
        s->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
    } else if (_sel.type == SelType::Scanner) {
        auto* s = _design.findScanner(_sel.id);
        if (!s) return;
        auto* part = _design.findPart(s->body);
        if (!part) return;
        Vec2 newWorldPos = dragStartPartPos + delta;
        s->localOffset = toLocalSpace(newWorldPos - part->pos, part->angle);
    }
}

void PartManipulator::updateHover() {
    _ed.setCanvasCursor(0);
    if (!(dragMode == DragMode::Resize || dragMode == DragMode::Rotate)) _hoverHandle = -1;
    _hoverType = SelType::None;
    _hoverId = -1;
    if (_ed.isSimRunning() || _ed.terrainEditor().editMode() || _uiManager.isEditingAny() ||
        _uiManager.getOpenMenu() != OpenMenu::None)
        return;

    double mx, my;
    glfwGetCursorPos(_renderer.window(), &mx, &my);
    auto lm = _uiManager.layout();
    const double uiY = lm.winH - my;
    const bool inCanvas = mx >= lm.canvasX() && mx < lm.canvasX() + lm.canvasW() && uiY >= lm.canvasY() &&
                          uiY <= lm.canvasY() + lm.canvasH();

    auto handleCursor = [&](int id) {
        if (id == kThrusterRotateHandle || id == kJointAxisHandle) return GLFW_CROSSHAIR_CURSOR;
        DesignPart frame;
        if (!handleFrame(frame)) return 0;
        auto hs = partHandles(frame);
        const PartHandle* hp = findHandle(hs, id);
        if (!hp) return 0;
        const PartHandle& h = *hp;
        if (h.kind == HandleKind::Rotate) return GLFW_CROSSHAIR_CURSOR;
        if (h.kind == HandleKind::Vertex) return GLFW_HAND_CURSOR;
        const Vec2 d = h.world - frame.pos;  // screen y-up has the same handedness as world
        if (h.kind == HandleKind::Corner) return d.x * d.y < 0 ? GLFW_RESIZE_NWSE_CURSOR : GLFW_RESIZE_NESW_CURSOR;
        return std::fabs(d.x) >= std::fabs(d.y) ? GLFW_RESIZE_EW_CURSOR : GLFW_RESIZE_NS_CURSOR;
    };

    // While dragging, keep the cursor of the active action.
    if (_ed.leftMouseDown() && draggingPart) {
        if (dragMode == DragMode::Resize || dragMode == DragMode::Rotate)
            _ed.setCanvasCursor(handleCursor(dragHandle));
        else if (dragMode == DragMode::Move)
            _ed.setCanvasCursor(GLFW_RESIZE_ALL_CURSOR);
        return;
    }
    if (_ed.leftMouseDown() || _ed.rightMouseDown() || !inCanvas) return;

    const Vec2 wp = _ed.screenToWorld(mx, my);
    if (!_ed.tools().pickParentSlot.empty()) {
        // Choosing a new parent: only parts are targets.
        int pid = _design.pickPart(wp, 0.12);
        if (pid != -1) {
            _hoverType = SelType::Part;
            _hoverId = pid;
            _ed.setCanvasCursor(GLFW_POINTING_HAND_CURSOR);
        } else
            _ed.setCanvasCursor(GLFW_CROSSHAIR_CURSOR);
        return;
    }
    if (_ed.tools().tool == Tool::Select) {
        _hoverHandle = pickHandle(wp);
        if (_hoverHandle >= 0) {
            _ed.setCanvasCursor(handleCursor(_hoverHandle));
            return;
        }
        if (hitSelected(wp)) {
            _ed.setCanvasCursor(GLFW_RESIZE_ALL_CURSOR);
            return;
        }
        if (pickAny(wp, _hoverType, _hoverId)) _ed.setCanvasCursor(GLFW_POINTING_HAND_CURSOR);
    } else if (_ed.tools().tool != Tool::AddBox && _ed.tools().tool != Tool::AddCircle &&
               _ed.tools().tool != Tool::AddCapsule && _ed.tools().tool != Tool::AddPolygon) {
        // Attach tools (joints, actuators, sensors, presets) hover their host part.
        int pid = _design.pickPart(wp, 0.12);
        if (pid != -1) {
            _hoverType = SelType::Part;
            _hoverId = pid;
        }
    }
}

void PartManipulator::drawHoverHighlight() {
    SelType t = _uiHoverType != SelType::None ? _uiHoverType : _hoverType;
    int id = _uiHoverType != SelType::None ? _uiHoverId : _hoverId;
    if (t == SelType::None) return;
    if (t == _sel.type && id == _sel.id) return;
    if (t == SelType::Part && _sel.type == SelType::MultiPart && _sel.hasMultiPart(id)) return;

    const double ring = 7.0 * _ed.worldPerPixel();
    switch (t) {
        case SelType::Part: {
            auto* p = _design.findPart(id);
            if (!p) return;
            _ed.painter().drawDesignPart(*p, kHover.withAlpha(0.15));
            _ed.painter().drawDesignPartOutline(*p, kHover.withAlpha(1.0), 2.5);
            break;
        }
        case SelType::Joint:
            if (auto* j = _design.findJoint(id))
                _renderer.drawCircleOutline(j->anchor, 0.14 + ring, kHover.withAlpha(1.0), 2.5);
            break;
        case SelType::Thruster:
            if (auto* th = _design.findThruster(id))
                if (auto* part = _design.findPart(th->body))
                    _renderer.drawCircleOutline(attachWorld(*part, th->localOffset), 0.12 + ring, kHover.withAlpha(1.0),
                                                2.5);
            break;
        case SelType::Sensor:
            if (auto* s = _design.findSensor(id))
                if (auto* part = _design.findPart(s->body))
                    _renderer.drawCircleOutline(attachWorld(*part, s->localOffset), s->radius + ring,
                                                kHover.withAlpha(1.0), 2.5);
            break;
        case SelType::RaySensor:
            if (auto* s = _design.findRaySensor(id))
                if (auto* part = _design.findPart(s->body))
                    _renderer.drawCircleOutline(attachWorld(*part, s->localOffset), 0.1 + ring, kHover.withAlpha(1.0),
                                                2.5);
            break;
        case SelType::Scanner:
            if (auto* s = _design.findScanner(id))
                if (auto* part = _design.findPart(s->body))
                    _renderer.drawCircleOutline(attachWorld(*part, s->localOffset), 0.1 + ring, kHover.withAlpha(1.0),
                                                2.5);
            break;
        case SelType::Subsystem: _ed.slots().drawSubsystemItems(id, 0.6); break;
        default: break;
    }
}

void PartManipulator::drawThrusterHandle() {
    Vec2 base, tip, h;
    if (_ed.tools().tool != Tool::Select || !thrusterRotateHandle(base, tip, h)) return;
    const double wpp = _ed.worldPerPixel();
    const bool dragging = _ed.leftMouseDown() && dragMode == DragMode::Rotate && dragHandle == kThrusterRotateHandle;
    const bool hot = dragging || _hoverHandle == kThrusterRotateHandle;
    if (dragging) {
        // Arc from the starting direction to the current one around the thruster.
        const double rad = (h - base).length();
        auto* t = _design.findThruster(_sel.id);
        auto* part = t ? _design.findPart(t->body) : nullptr;
        if (part) {
            Vec2 d0 = _dragStartThrusterDir.rotated(part->angle);
            if (t->maxForce < 0) d0 = -d0;
            const double aStart = std::atan2(d0.y, d0.x);
            const double aEnd = std::atan2(h.y - base.y, h.x - base.x);
            const double d = std::remainder(aEnd - aStart, 2.0 * M_PI);
            std::vector<Vec2> arc;
            const int n = std::max(2, (int)(std::fabs(d) / 0.05));
            for (int i = 0; i <= n; ++i) {
                const double a = aStart + d * i / n;
                arc.push_back(base + Vec2(std::cos(a), std::sin(a)) * rad);
            }
            dashedLine(_renderer, base, base + Vec2(std::cos(aStart), std::sin(aStart)) * rad, 5.0 * wpp,
                       Color{1, 1, 1, 0.5});
            _renderer.drawPolyline(arc, Color{1.0, 0.85, 0.2}, 0.9, 0.9, 2.0);
        }
    }
    _renderer.drawLine(tip, h, Color{1, 0.95, 0.3, 0.8}, 1.5);
    const double s = kHandlePx * wpp * (hot ? 1.3 : 1.0);
    drawRotateGlyph(_renderer, h, s, Color{hot ? 1.0 : 0.3, 0.85, hot ? 0.2 : 0.95});
}

void PartManipulator::drawParentLinks() {
    int parent, child;
    _ed.tools().selectionParents(parent, child);
    if (parent < 0) return;
    // Attach point of the selection.
    Vec2 at;
    switch (_sel.type) {
        case SelType::Joint: at = _design.findJoint(_sel.id)->anchor; break;
        case SelType::Thruster: {
            auto* t = _design.findThruster(_sel.id);
            at = attachWorld(*_design.findPart(t->body), t->localOffset);
            break;
        }
        case SelType::Sensor: {
            auto* s = _design.findSensor(_sel.id);
            at = attachWorld(*_design.findPart(s->body), s->localOffset);
            break;
        }
        case SelType::RaySensor: {
            auto* s = _design.findRaySensor(_sel.id);
            at = attachWorld(*_design.findPart(s->body), s->localOffset);
            break;
        }
        case SelType::Scanner: {
            auto* s = _design.findScanner(_sel.id);
            at = attachWorld(*_design.findPart(s->body), s->localOffset);
            break;
        }
        default: return;
    }
    const double dash = 5.0 * _ed.worldPerPixel();
    auto link = [&](int partId, double r, double g, double b) {
        const DesignPart* p = _design.findPart(partId);
        if (!p) return;
        _ed.painter().drawDesignPartOutline(*p, Color{r, g, b, 0.95}, 2.5);
        dashedLine(_renderer, at, p->pos, dash, Color{r, g, b, 0.9});
        _renderer.drawCircle(p->pos, 0.045, Color{r, g, b, 1.0});
    };
    link(parent, 1.0, 0.6, 0.15);  // parent (A / host): orange
    if (child >= 0) link(child, 0.3, 0.85, 1.0);  // child (B): cyan
}

void PartManipulator::drawJointAxisHandle() {
    Vec2 anchor, h;
    if (_ed.tools().tool != Tool::Select || !jointAxisHandle(anchor, h)) return;
    const double wpp = _ed.worldPerPixel();
    const bool dragging = _ed.leftMouseDown() && dragMode == DragMode::Rotate && dragHandle == kJointAxisHandle;
    const bool hot = dragging || _hoverHandle == kJointAxisHandle;
    if (dragging) {
        auto* j = _design.findJoint(_sel.id);
        auto* a = j ? _design.findPart(j->bodyA) : nullptr;
        if (a) {
            const double rad = (h - anchor).length();
            const double aStart = a->angle + _dragStartAxis;
            const double d = std::remainder(a->angle + j->axisAngle - aStart, 2.0 * M_PI);
            std::vector<Vec2> arc;
            const int n = std::max(2, (int)(std::fabs(d) / 0.05));
            for (int i = 0; i <= n; ++i) {
                const double ang = aStart + d * i / n;
                arc.push_back(anchor + Vec2(std::cos(ang), std::sin(ang)) * rad);
            }
            dashedLine(_renderer, anchor, anchor + Vec2(std::cos(aStart), std::sin(aStart)) * rad, 5.0 * wpp,
                       Color{1, 1, 1, 0.5});
            _renderer.drawPolyline(arc, Color{1.0, 0.85, 0.2}, 0.9, 0.9, 2.0);
        }
    }
    const double s = kHandlePx * wpp * (hot ? 1.3 : 1.0);
    drawRotateGlyph(_renderer, h, s, Color{hot ? 1.0 : 0.3, 0.85, hot ? 0.2 : 0.95});
}

void PartManipulator::drawPartHandles() {
    if (_sel.type == SelType::Thruster) {
        drawThrusterHandle();
        return;
    }
    if (_sel.type == SelType::Joint) {
        drawJointAxisHandle();
        return;
    }
    if (_ed.tools().tool != Tool::Select) return;
    DesignPart frame;
    if (!handleFrame(frame)) return;
    const bool group = _sel.type == SelType::MultiPart;
    const DesignPart* p = &frame;
    const double wpp = _ed.worldPerPixel();
    const double hs = kHandlePx * wpp;

    // Drag indicators (under the handles).
    if (_ed.leftMouseDown() && dragMode == DragMode::Resize) {
        const DesignPart& p0 = _dragStartPart;
        const double dash = 5.0 * wpp;
        if (p0.shape == DesignPart::Box) {
            const double hw = p0.width * 0.5, hh = p0.height * 0.5;
            Vec2 c[4] = {Vec2(-hw, -hh), Vec2(hw, -hh), Vec2(hw, hh), Vec2(-hw, hh)};
            for (auto& v : c) v = p0.pos + v.rotated(p0.angle);
            for (int i = 0; i < 4; ++i) dashedLine(_renderer, c[i], c[(i + 1) % 4], dash, Color{1.0, 1.0, 1.0, 0.45});
        } else if (p0.shape != DesignPart::Circle) {
            _ed.painter().drawDesignPartOutline(p0, Color{1.0, 1.0, 1.0, 0.45}, 1.5);
        } else {
            const int n = 48;
            for (int i = 0; i < n; i += 2) {
                const double a0 = 2.0 * M_PI * i / n, a1 = 2.0 * M_PI * (i + 1) / n;
                _renderer.drawLine(p0.pos + Vec2(std::cos(a0), std::sin(a0)) * p0.radius,
                                   p0.pos + Vec2(std::cos(a1), std::sin(a1)) * p0.radius, Color{1, 1, 1, 0.45}, 1.5);
            }
        }
    } else if (_ed.leftMouseDown() && dragMode == DragMode::Rotate) {
        const DesignPart& p0 = _dragStartPart;
        const double rad = partTopExtent(p0) + kRotateGapPx * wpp;
        const double aStart = p0.angle + M_PI * 0.5, aEnd = p->angle + M_PI * 0.5;
        double d = std::remainder(aEnd - aStart, 2.0 * M_PI);
        std::vector<Vec2> arc;
        const int n = std::max(2, (int)(std::fabs(d) / 0.05));
        for (int i = 0; i <= n; ++i) {
            const double a = aStart + d * i / n;
            arc.push_back(p0.pos + Vec2(std::cos(a), std::sin(a)) * rad);
        }
        dashedLine(_renderer, p0.pos, p0.pos + Vec2(std::cos(aStart), std::sin(aStart)) * rad, 5.0 * wpp,
                   Color{1, 1, 1, 0.5});
        _renderer.drawLine(p0.pos, p0.pos + Vec2(std::cos(aEnd), std::sin(aEnd)) * rad, Color{1.0, 0.85, 0.2, 0.9},
                           1.5);
        _renderer.drawPolyline(arc, Color{1.0, 0.85, 0.2}, 0.9, 0.9, 2.0);
    }

    // Selection outline (a multi-selection's parts are outlined by the design painter: its box is dashed).
    if (group)
        dashedBox(_renderer, frame, 4.0 * wpp, Color{1, 0.95, 0.3, 0.85});
    else
        _ed.painter().drawDesignPartOutline(*p, Color{1, 0.95, 0.3, 1}, 2);

    auto handles = partHandles(*p);
    const int active = (_ed.leftMouseDown() && (dragMode == DragMode::Resize || dragMode == DragMode::Rotate))
                           ? dragHandle
                           : _hoverHandle;
    // Rotate stem from the top edge to the rotate handle.
    for (auto& h : handles)
        if (h.kind == HandleKind::Rotate) {
            const double top = partTopExtent(*p);
            _renderer.drawLine(p->pos + Vec2(0, top).rotated(p->angle), h.world, Color{1, 0.95, 0.3, 0.8}, 1.5);
        }
    for (const PartHandle& h : handles) {
        const bool hot = h.id == active;
        const double r = hot ? 1.0 : 0.3, g = hot ? 0.85 : 0.85, b = hot ? 0.2 : 0.95;
        const double s = hot ? hs * 1.3 : hs;
        if (h.kind == HandleKind::Rotate) {
            drawRotateGlyph(_renderer, h.world, s, Color{r, g, b});
        } else if (h.kind == HandleKind::Vertex) {
            _renderer.drawCircle(h.world, s * 1.1, Color{0.07, 0.08, 0.10, 1.0});
            _renderer.drawCircleOutline(
                h.world, s * 1.1, Color{hot ? 1.0 : 0.95, hot ? 0.85 : 0.5, hot ? 0.2 : 0.9, 1.0}, hot ? 2.5 : 1.5);
        } else {
            _renderer.drawBox(h.world, p->angle, s * 2, s * 2, Color{0.07, 0.08, 0.10, 1.0});
            _renderer.drawBoxOutline(h.world, p->angle, s * 2, s * 2, Color{r, g, b, 1.0}, hot ? 2.5 : 1.5);
        }
    }
}

void PartManipulator::debugSelectJoint(int jointId, bool drag, Vec2 delta) {
    if (!_design.findJoint(jointId)) return;
    _ed.select(SelType::Joint, jointId);
    Vec2 anchor, h;
    if (!drag || !jointAxisHandle(anchor, h)) return;
    beginHandleDrag(kJointAxisHandle, h);
    updateHandleDrag(h + delta, false);
    _ed.debugHoldLeftMouse();
}
void PartManipulator::debugSelectThruster(int thrusterId, bool drag, Vec2 delta) {
    if (!_design.findThruster(thrusterId)) return;
    _ed.select(SelType::Thruster, thrusterId);
    Vec2 base, tip, h;
    if (!drag || !thrusterRotateHandle(base, tip, h)) return;
    beginHandleDrag(kThrusterRotateHandle, h);
    updateHandleDrag(h + delta, false);
    _ed.debugHoldLeftMouse();
}

void PartManipulator::debugSelectGroup(const std::vector<int>& partIds, int handle, Vec2 delta) {
    std::vector<int> ids;
    for (int id : partIds)
        if (_design.findPart(id)) ids.push_back(id);
    if (ids.empty()) return;
    _ed.selectPartIds(ids);
    DesignPart frame;
    if (handle < 0 || !handleFrame(frame)) return;
    auto hs = partHandles(frame);
    const PartHandle* h = findHandle(hs, handle);
    if (!h) return;
    const Vec2 start = h->world;
    beginHandleDrag(handle, start);
    updateHandleDrag(start + delta, false);
    _ed.debugHoldLeftMouse();
}

void PartManipulator::debugSelectPart(int partId, int handle, Vec2 delta) {
    if (!_design.findPart(partId)) return;
    _ed.select(SelType::Part, partId);
    if (handle < 0) return;
    auto hs = partHandles(*_design.findPart(partId));
    const PartHandle* h = findHandle(hs, handle);
    if (!h) return;
    const Vec2 start = h->world;
    beginHandleDrag(handle, start);
    updateHandleDrag(start + delta, false);
    _ed.debugHoldLeftMouse();  // keep the drag indicators visible for the screenshot
}

void PartManipulator::drawDragLabel() {
    drawSnapLabels();
    const bool moving = snapShowing();
    if (!_ed.leftMouseDown() || !(moving || dragMode == DragMode::Resize || dragMode == DragMode::Rotate)) return;
    char buf[96];
    auto* p = _design.findPart(_sel.id);
    if (moving) {
        const std::string s = moveDragLabel();
        if (s.empty()) return;
        std::snprintf(buf, sizeof buf, "%s", s.c_str());
    } else if (dragHandle == kJointAxisHandle) {
        auto* j = _design.findJoint(_sel.id);
        if (!j) return;
        std::snprintf(buf, sizeof buf, "axis %.1f deg", j->axisAngle * 180.0 / M_PI);
    } else if (dragHandle >= kVertexHandleBase && p && dragHandle - kVertexHandleBase < (int)p->verts.size()) {
        const Vec2 v = p->verts[dragHandle - kVertexHandleBase];
        std::snprintf(buf, sizeof buf, "(%.2f, %.2f)", v.x, v.y);
    } else if (dragHandle == kThrusterRotateHandle) {
        auto* t = _design.findThruster(_sel.id);
        if (!t) return;
        // Angle relative to the host part (0 = part's +x, 90 = part's up).
        std::snprintf(buf, sizeof buf, "%.1f deg", std::atan2(t->localDirection.y, t->localDirection.x) * 180.0 / M_PI);
    } else if (_sel.type == SelType::MultiPart) {
        DesignPart box;
        if (dragMode == DragMode::Rotate)
            std::snprintf(buf, sizeof buf, "%+.1f deg", _groupTurn * 180.0 / M_PI);
        else if (handleFrame(box))
            std::snprintf(buf, sizeof buf, "W %.2f  x  H %.2f  (%.0f%% x %.0f%%)", box.width, box.height,
                          100.0 * box.width / std::max(1e-9, _dragStartPart.width),
                          100.0 * box.height / std::max(1e-9, _dragStartPart.height));
        else
            return;
    } else if (!p) {
        return;
    } else if (dragMode == DragMode::Rotate) {
        std::snprintf(buf, sizeof buf, "%.1f deg", p->angle * 180.0 / M_PI);
    } else if (p->shape == DesignPart::Capsule) {
        std::snprintf(buf, sizeof buf, "L %.2f  x  D %.2f", p->width, p->height);
    } else if (p->shape != DesignPart::Circle) {
        std::snprintf(buf, sizeof buf, "W %.2f  x  H %.2f", p->width, p->height);
    } else {
        std::snprintf(buf, sizeof buf, "R %.2f", p->radius);
    }
    double mx, my;
    glfwGetCursorPos(_renderer.window(), &mx, &my);
    auto lm = _uiManager.layout();
    const double fs = lm.fontSmall();
    const std::string text = buf;
    const double tw = measureText(text, fs);
    const double x = mx + 16.0, y = lm.winH - my - 26.0;
    const double pad = 4.0, th = 7.0 * fs;
    drawUIRect(_renderer, x - pad, y - pad, tw + 2 * pad, th + 2 * pad, 0.08, 0.09, 0.11, 0.9);
    drawText(_renderer, x, y, fs, text, 1.0, 0.9, 0.35, 1.0);
}

}  // namespace mech
