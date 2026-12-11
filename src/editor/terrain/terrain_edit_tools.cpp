// Terrain edit mode on the canvas (the level designer): picking, the selection of one or many
// elements, their handles, placing from the Level Library, drawing a surface, grid snapping, the
// clipboard, and the overlay that shows all of it.
#include "editor/terrain/terrain_editor.h"
#include "editor/editor.h"
#include "editor/commands/property_fields.h"
#include "editor/commands/actions.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <sstream>

namespace mech {

namespace {
using Sel = TerrainEditor::Sel;
using Ref = TerrainEditor::Ref;

// Zones, items, enemies and props are simulated with the robot and drawn at its depth.
bool designSpace(Sel t) {
    return t == Sel::Zone || t == Sel::Item || t == Sel::Enemy || t == Sel::Prop;
}

bool exists(const TerrainDesign& t, const Ref& r) {
    const LevelData& lv = t.level;
    switch (r.type) {
        case Sel::Vertex:
            return r.a >= 0 && r.a < (int)t.surfaces.size() && r.b >= 0 && r.b < (int)t.surfaces[r.a].points.size();
        case Sel::Obstacle: return r.a >= 0 && r.a < (int)t.obstacles.size();
        case Sel::Spawn: return true;
        case Sel::Finish: return t.hasFinish();
        case Sel::Zone: return r.a >= 0 && r.a < (int)lv.zones.size();
        case Sel::Item: return r.a >= 0 && r.a < (int)lv.items.size();
        case Sel::Enemy: return r.a >= 0 && r.a < (int)lv.enemies.size();
        case Sel::Prop: return r.a >= 0 && r.a < (int)lv.props.size();
        default: return false;
    }
}

// Where an element is, in its own coordinates (the markers: on the ground at their x).
Vec2 posOf(const TerrainDesign& t, const Ref& r) {
    switch (r.type) {
        case Sel::Vertex: return t.surfaces[r.a].points[r.b];
        case Sel::Obstacle: return t.obstacles[r.a].pos;
        case Sel::Spawn: return Vec2(t.spawnX, t.heightAt(t.spawnX));
        case Sel::Finish: return Vec2(t.finishX, t.heightAt(t.finishX));
        case Sel::Zone: return t.level.zones[r.a].pos;
        case Sel::Item: return t.level.items[r.a].pos;
        case Sel::Enemy: return t.level.enemies[r.a].pos;
        case Sel::Prop: return t.level.props[r.a].pos;
        default: return Vec2();
    }
}

void setPos(TerrainDesign& t, const Ref& r, Vec2 p) {
    switch (r.type) {
        case Sel::Vertex: t.surfaces[r.a].points[r.b] = p; break;
        case Sel::Obstacle: t.obstacles[r.a].pos = p; break;
        case Sel::Spawn: t.spawnX = p.x; break;
        case Sel::Finish: t.finishX = p.x; break;
        case Sel::Zone: t.level.zones[r.a].pos = p; break;
        case Sel::Item: t.level.items[r.a].pos = p; break;
        case Sel::Enemy: t.level.enemies[r.a].pos = p; break;
        case Sel::Prop: t.level.props[r.a].pos = p; break;
        default: break;
    }
}

struct Box {
    Vec2 c;
    double w = 0.0, h = 0.0, angle = 0.0;
};

// Obstacles, zones and props are boxes; items and enemies circles.
bool boxOf(const TerrainDesign& t, const Ref& r, Box& b) {
    if (!exists(t, r)) return false;
    if (r.type == Sel::Obstacle) {
        const TerrainObstacle& o = t.obstacles[r.a];
        b = Box{o.pos, o.w, o.h, o.angle};
    } else if (r.type == Sel::Zone) {
        const LevelZone& z = t.level.zones[r.a];
        b = Box{z.pos, z.w, z.h, 0.0};
    } else if (r.type == Sel::Prop) {
        const LevelProp& p = t.level.props[r.a];
        b = Box{p.pos, p.w, p.h, 0.0};
    } else
        return false;
    return true;
}

bool circleOf(const TerrainDesign& t, const Ref& r, Vec2& c, double& radius) {
    if (!exists(t, r)) return false;
    if (r.type == Sel::Item) {
        c = t.level.items[r.a].pos;
        radius = t.level.items[r.a].radius;
    } else if (r.type == Sel::Enemy) {
        c = t.level.enemies[r.a].pos;
        radius = t.level.enemies[r.a].radius;
    } else
        return false;
    return true;
}

// Sizes go through the Terrain tab's fields, so a drag obeys the same limits as typing a number.
void setBoxSize(TerrainDesign& t, const Ref& r, double w, double h) {
    if (r.type == Sel::Obstacle) {
        setField(t.obstacles[r.a], "tObsW", w);
        setField(t.obstacles[r.a], "tObsH", h);
    } else if (r.type == Sel::Zone) {
        setField(t.level.zones[r.a], "tZoneW", w);
        setField(t.level.zones[r.a], "tZoneH", h);
    } else if (r.type == Sel::Prop) {
        setField(t.level.props[r.a], "tPropW", w);
        setField(t.level.props[r.a], "tPropH", h);
    }
}

Vec2 snapped(Vec2 p, double step) {
    if (step <= 0.0) return p;
    return Vec2(std::round(p.x / step) * step, std::round(p.y / step) * step);
}

bool obstacleContains(const TerrainObstacle& o, Vec2 p) {
    const Vec2 l = (p - o.pos).rotated(-o.angle);
    return std::fabs(l.x) <= o.w * 0.5 && std::fabs(l.y) <= o.h * 0.5;
}

// The coordinates a Level Library element is placed in.
Sel placeSpace(const std::string& what) {
    return what == "obstacle" || what == "finish" || what == "surface" ? Sel::Obstacle : Sel::Zone;
}

const Color kSelColor{1.0, 0.85, 0.2, 1.0};
}  // namespace

// ---------------------------------------------------------------------------
// Coordinates, snapping
// ---------------------------------------------------------------------------

Vec2 TerrainEditor::toOwn(Sel type, Vec2 world) const {
    return designSpace(type) ? _ed.designXf().invert(world) : world;
}
Vec2 TerrainEditor::toWorld(Sel type, Vec2 own) const {
    return designSpace(type) ? _ed.designXf().apply(own) : own;
}
double TerrainEditor::ownScale(Sel type) const {
    return designSpace(type) ? 1.0 / _ed.designXf().scale : 1.0;
}

double TerrainEditor::snapNow() const {
    GLFWwindow* w = _renderer.window();
    const bool alt =
        w && (glfwGetKey(w, GLFW_KEY_LEFT_ALT) == GLFW_PRESS || glfwGetKey(w, GLFW_KEY_RIGHT_ALT) == GLFW_PRESS);
    if ((_snap > 0.0) == alt) return 0.0;
    return _snap > 0.0 ? _snap : 0.1;
}

void TerrainEditor::cycleSnap() {
    static const double kSteps[] = {0.0, 0.05, 0.1, 0.25, 0.5, 1.0};
    const int n = (int)(sizeof(kSteps) / sizeof(kSteps[0]));
    int i = 0;
    while (i < n && std::fabs(kSteps[i] - _snap) > 1e-9) ++i;
    _snap = kSteps[(i + 1) % n];
}

void TerrainEditor::pruneSelection() {
    _sels.erase(std::remove_if(_sels.begin(), _sels.end(), [&](const Ref& r) { return !exists(_terrain, r); }),
                _sels.end());
}

// ---------------------------------------------------------------------------
// Picking and handles
// ---------------------------------------------------------------------------

// What a click at `wp` takes: markers, vertices, then enemies / props / items, obstacles, and zones
// last (they are large, and everything inside one stays clickable).
TerrainEditor::Ref TerrainEditor::pick(Vec2 wp) const {
    const double r = pickRadius();
    if ((wp - posOf(_terrain, Ref{Sel::Spawn})).length() < r * 2.0) return Ref{Sel::Spawn};
    if (_terrain.hasFinish()) {
        const double fy = _terrain.heightAt(_terrain.finishX);
        if (std::fabs(wp.x - _terrain.finishX) < r && wp.y > fy - r && wp.y < fy + 2.0) return Ref{Sel::Finish};
    }
    Ref best;
    double bd = r;
    for (int s = 0; s < (int)_terrain.surfaces.size(); ++s)
        for (int v = 0; v < (int)_terrain.surfaces[s].points.size(); ++v) {
            const double d = (_terrain.surfaces[s].points[v] - wp).length();
            if (d < bd) {
                bd = d;
                best = Ref{Sel::Vertex, s, v};
            }
        }
    if (best.type != Sel::None) return best;
    const LevelData& lv = _terrain.level;
    const Vec2 ap = toOwn(Sel::Zone, wp);
    const double ar = r * ownScale(Sel::Zone);
    for (int i = (int)lv.enemies.size() - 1; i >= 0; --i)
        if ((lv.enemies[i].pos - ap).length() <= lv.enemies[i].radius + ar * 0.5) return Ref{Sel::Enemy, i};
    for (int i = (int)lv.props.size() - 1; i >= 0; --i) {
        const LevelProp& p = lv.props[i];
        if (std::fabs(ap.x - p.pos.x) <= p.w * 0.5 + ar * 0.25 && std::fabs(ap.y - p.pos.y) <= p.h * 0.5 + ar * 0.25)
            return Ref{Sel::Prop, i};
    }
    for (int i = (int)lv.items.size() - 1; i >= 0; --i)
        if ((lv.items[i].pos - ap).length() <= lv.items[i].radius + ar * 0.5) return Ref{Sel::Item, i};
    for (int i = (int)_terrain.obstacles.size() - 1; i >= 0; --i)
        if (obstacleContains(_terrain.obstacles[i], wp)) return Ref{Sel::Obstacle, i};
    for (int i = (int)lv.zones.size() - 1; i >= 0; --i)
        if (lv.zones[i].contains(ap)) return Ref{Sel::Zone, i};
    return Ref{};
}

// Handles of one element, in its own coordinates. `gap`: how far the rotate knob stands off.
std::vector<TerrainEditor::HandlePos> TerrainEditor::handlesOf(const TerrainDesign& t, const Ref& r, double gap) {
    std::vector<HandlePos> out;
    Box b;
    if (boxOf(t, r, b)) {
        const double hw = b.w * 0.5, hh = b.h * 0.5;
        if (r.type == Sel::Prop && t.level.props[r.a].moves())
            out.push_back({Handle::Travel, b.c + t.level.props[r.a].travel});
        out.push_back({Handle::NE, b.c + Vec2(hw, hh).rotated(b.angle)});
        out.push_back({Handle::NW, b.c + Vec2(-hw, hh).rotated(b.angle)});
        out.push_back({Handle::SW, b.c + Vec2(-hw, -hh).rotated(b.angle)});
        out.push_back({Handle::SE, b.c + Vec2(hw, -hh).rotated(b.angle)});
        if (r.type == Sel::Obstacle) out.push_back({Handle::Rotate, b.c + Vec2(0.0, hh + gap * 4.0).rotated(b.angle)});
    }
    Vec2 c;
    double radius = 0.0;
    if (circleOf(t, r, c, radius)) {
        out.push_back({Handle::Radius, c + Vec2(0.0, radius)});
        if (r.type == Sel::Enemy && t.level.enemies[r.a].kind == LevelEnemy::Kind::Drone)
            out.push_back({Handle::Patrol, c + Vec2(t.level.enemies[r.a].patrol, 0.0)});
    }
    return out;
}

TerrainEditor::Handle TerrainEditor::handleAt(Vec2 wp) const {
    if (_sels.size() != 1) return Handle::None;
    const Ref& r = _sels[0];
    const double k = ownScale(r.type);
    const Vec2 p = toOwn(r.type, wp);
    Handle best = Handle::None;
    double bd = pickRadius() * k * 1.3;
    for (const HandlePos& h : handlesOf(_terrain, r, pickRadius() * k)) {
        const double d = (h.pos - p).length();
        if (d < bd) {
            bd = d;
            best = h.handle;
        }
    }
    return best;
}

// Shift+click near a segment puts a vertex on it, selected.
bool TerrainEditor::insertVertex(Vec2 wp) {
    const double r = pickRadius();
    for (int s = 0; s < (int)_terrain.surfaces.size(); ++s) {
        auto& pts = _terrain.surfaces[s].points;
        for (int i = 0; i + 1 < (int)pts.size(); ++i) {
            const Vec2 a = pts[i], ab = pts[i + 1] - a;
            const double len2 = ab.lengthSq();
            if (len2 < 1e-12) continue;
            const double t = std::clamp(Vec2::dot(wp - a, ab) / len2, 0.0, 1.0);
            const Vec2 q = a + ab * t;
            if ((q - wp).length() < r * 1.5 && t > 0.02 && t < 0.98) {
                pts.insert(pts.begin() + i + 1, q);
                handEdited();
                selectItem(Sel::Vertex, s, i + 1);
                return true;
            }
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// Mouse
// ---------------------------------------------------------------------------

void TerrainEditor::mouseDown(Vec2 wp, int mods) {
    _mouseWorld = _downWorld = wp;
    _mouseSeen = true;
    _gesture = Gesture::None;
    _moved = false;
    _collapseOnUp = false;
    const bool shift = (mods & GLFW_MOD_SHIFT) != 0;
    if (!_place.empty()) return placeClick(wp, shift);

    // The selection's handles sit on top of everything.
    _handle = handleAt(wp);
    if (_handle != Handle::None) {
        _gesture = Gesture::Handle;
        _dragBase = _terrain;
        return;
    }
    const Ref hit = pick(wp);
    if (shift && (hit.type == Sel::None || hit.type == Sel::Zone) && insertVertex(wp)) {
        _grab = _sels[0];
        _gesture = Gesture::Move;
        _dragBase = _terrain;
        return;
    }
    if (hit.type == Sel::None) {  // empty space: a marquee
        if (!shift) _sels.clear();
        _marqueeAdd = shift;
        _gesture = Gesture::Marquee;
        return;
    }
    if (shift) {  // add to / take from the selection
        const auto it = std::find(_sels.begin(), _sels.end(), hit);
        if (it == _sels.end())
            _sels.push_back(hit);
        else
            _sels.erase(it);
        return;
    }
    const double now = glfwGetTime();
    if (hit.type == Sel::Vertex && _lastClickRef == hit && now - _lastClickTime < 0.4) {
        // Double click on a vertex: its whole surface.
        _sels.clear();
        for (int v = 0; v < (int)_terrain.surfaces[hit.a].points.size(); ++v)
            _sels.push_back(Ref{Sel::Vertex, hit.a, v});
        _lastClickTime = -10.0;
    } else {
        if (!isSelected(hit))
            _sels.assign(1, hit);
        else
            _collapseOnUp = _sels.size() > 1;
        _lastClickTime = now;
    }
    _lastClickRef = hit;
    _grab = hit;
    _gesture = Gesture::Move;
    _dragBase = _terrain;
}

void TerrainEditor::mouseMove(Vec2 wp) {
    _mouseWorld = wp;
    _mouseSeen = true;
    if (_gesture == Gesture::Handle) return dragHandle(wp);
    if (_gesture != Gesture::Move || !exists(_dragBase, _grab)) return;
    // A click that wobbles a pixel is not a drag (it would pull the element onto the grid).
    if (!_moved && (wp - _downWorld).length() < pickRadius() * 0.25) return;
    _moved = true;
    // The grabbed element lands on the grid; the rest of the selection moves by as much.
    const double k = ownScale(_grab.type);
    const Vec2 from = posOf(_dragBase, _grab);
    const Vec2 to = snapped(from + (wp - _downWorld) * k, snapNow());
    moveSelection(_dragBase, (to - from) / k);
}

void TerrainEditor::mouseUp(Vec2 wp) {
    _mouseWorld = wp;
    if (_gesture == Gesture::Marquee) {
        if ((wp - _downWorld).length() > pickRadius() * 0.5) selectInRect(_downWorld, wp, _marqueeAdd);
    } else if (_gesture == Gesture::Move && !_moved && _collapseOnUp)
        _sels.assign(1, _grab);
    _gesture = Gesture::None;
}

// Every selected element to its place in `base` plus `d` (raw world; `base` may be the terrain itself).
void TerrainEditor::moveSelection(const TerrainDesign& base, Vec2 d) {
    // x never decreases along a surface: a moving vertex stops at a neighbour that stays behind.
    double lo = -1e18, hi = 1e18;
    for (const Ref& r : _sels) {
        if (r.type != Sel::Vertex || !exists(base, r)) continue;
        const auto& pts = base.surfaces[r.a].points;
        if (r.b > 0 && !isSelected(Ref{Sel::Vertex, r.a, r.b - 1})) lo = std::max(lo, pts[r.b - 1].x - pts[r.b].x);
        if (r.b + 1 < (int)pts.size() && !isSelected(Ref{Sel::Vertex, r.a, r.b + 1}))
            hi = std::min(hi, pts[r.b + 1].x - pts[r.b].x);
    }
    d.x = lo <= hi ? std::clamp(d.x, lo, hi) : 0.0;
    std::vector<Vec2> to;
    to.reserve(_sels.size());
    for (const Ref& r : _sels) to.push_back(exists(base, r) ? posOf(base, r) + d * ownScale(r.type) : Vec2());
    bool edited = false;
    for (size_t i = 0; i < _sels.size(); ++i) {
        const Ref& r = _sels[i];
        if (!exists(base, r) || !exists(_terrain, r)) continue;
        setPos(_terrain, r, to[i]);
        if (r.type != Sel::Spawn) edited = true;  // moving the spawn keeps a generated terrain generated
    }
    if (edited) handEdited();
}

void TerrainEditor::dragHandle(Vec2 wp) {
    if (_sels.size() != 1) return;
    const Ref r = _sels[0];
    if (!exists(_dragBase, r) || !exists(_terrain, r)) return;
    const double s = snapNow();
    const Vec2 raw = toOwn(r.type, wp);
    const Vec2 p = snapped(raw, s);
    Box b;
    Vec2 c;
    double radius = 0.0;
    switch (_handle) {
        case Handle::NE:
        case Handle::NW:
        case Handle::SW:
        case Handle::SE: {
            if (!boxOf(_dragBase, r, b)) return;
            const double sx = (_handle == Handle::NE || _handle == Handle::SE) ? 1.0 : -1.0;
            const double sy = (_handle == Handle::NE || _handle == Handle::NW) ? 1.0 : -1.0;
            const Vec2 fixed = b.c + Vec2(-sx * b.w * 0.5, -sy * b.h * 0.5).rotated(b.angle);
            const Vec2 m = (p - fixed).rotated(-b.angle);
            setBoxSize(_terrain, r, sx * m.x, sy * m.y);
            Box now;
            boxOf(_terrain, r, now);  // the size the fields allowed
            setPos(_terrain, r, fixed + Vec2(sx * now.w * 0.5, sy * now.h * 0.5).rotated(b.angle));
            break;
        }
        case Handle::Rotate: {
            if (r.type != Sel::Obstacle || !boxOf(_dragBase, r, b)) return;
            const Vec2 d = raw - b.c;
            if (d.length() < 1e-6) return;
            double a = std::atan2(d.y, d.x) - M_PI * 0.5;
            if (s > 0.0) a = std::round(a / (M_PI / 12.0)) * (M_PI / 12.0);  // 15 degree steps
            while (a <= -M_PI) a += 2.0 * M_PI;
            while (a > M_PI) a -= 2.0 * M_PI;
            _terrain.obstacles[r.a].angle = a;
            break;
        }
        case Handle::Travel: {
            if (r.type != Sel::Prop) return;
            const Vec2 d = p - _dragBase.level.props[r.a].pos;
            setField(_terrain.level.props[r.a], "tPropDx", d.x);
            setField(_terrain.level.props[r.a], "tPropDy", d.y);
            break;
        }
        case Handle::Radius: {
            if (!circleOf(_dragBase, r, c, radius)) return;
            double v = (raw - c).length();
            if (s > 0.0) v = std::max(s, std::round(v / s) * s);
            if (r.type == Sel::Item)
                setField(_terrain.level.items[r.a], "tItemR", v);
            else
                setField(_terrain.level.enemies[r.a], "tEnemyR", v);
            break;
        }
        case Handle::Patrol:
            if (r.type != Sel::Enemy) return;
            setField(_terrain.level.enemies[r.a], "tEnemyPatrol", std::fabs(p.x - _dragBase.level.enemies[r.a].pos.x));
            break;
        default: return;
    }
    handEdited();
}

void TerrainEditor::selectInRect(Vec2 a, Vec2 b, bool add) {
    const Vec2 lo(std::min(a.x, b.x), std::min(a.y, b.y)), hi(std::max(a.x, b.x), std::max(a.y, b.y));
    if (!add) _sels.clear();
    const auto take = [&](const Ref& r) {
        const Vec2 w = toWorld(r.type, posOf(_terrain, r));
        if (w.x >= lo.x && w.x <= hi.x && w.y >= lo.y && w.y <= hi.y && !isSelected(r)) _sels.push_back(r);
    };
    const LevelData& lv = _terrain.level;
    for (int s = 0; s < (int)_terrain.surfaces.size(); ++s)
        for (int v = 0; v < (int)_terrain.surfaces[s].points.size(); ++v) take(Ref{Sel::Vertex, s, v});
    for (int i = 0; i < (int)_terrain.obstacles.size(); ++i) take(Ref{Sel::Obstacle, i});
    for (int i = 0; i < (int)lv.zones.size(); ++i) take(Ref{Sel::Zone, i});
    for (int i = 0; i < (int)lv.items.size(); ++i) take(Ref{Sel::Item, i});
    for (int i = 0; i < (int)lv.enemies.size(); ++i) take(Ref{Sel::Enemy, i});
    for (int i = 0; i < (int)lv.props.size(); ++i) take(Ref{Sel::Prop, i});
}

void TerrainEditor::selectAll() {
    selectInRect(Vec2(-1e18, -1e18), Vec2(1e18, 1e18), false);
}

// ---------------------------------------------------------------------------
// Placing (Level Library) and drawing a surface
// ---------------------------------------------------------------------------

void TerrainEditor::armPlace(const std::string& what) {
    if (_simRunner.isRunning()) return;
    if (!_editMode) toggleEditMode();
    if (_place == "surface") finishSurface();  // picking another tool ends the surface being drawn
    _gesture = Gesture::None;
    _place = what;
    if (what == "surface")
        _ed.showToast("Surface: click its points from left to right. Enter ends it, Backspace takes a point back");
}

void TerrainEditor::placeClick(Vec2 wp, bool keepTool) {
    const double s = snapNow();
    if (_place == "surface") {
        Vec2 p = snapped(wp, s);
        if (!_draft.empty()) {
            if ((wp - _draft.back()).length() < pickRadius()) return finishSurface();  // a click on the last point
            p.x = std::max(p.x, _draft.back().x);
        }
        _draft.push_back(p);
        return;
    }
    const Ref r = createElement(_terrain, _terrain, _place, snapped(toOwn(placeSpace(_place), wp), s));
    if (r.type != Sel::None) {
        handEdited();
        _sels.assign(1, r);
    }
    if (!keepTool) _place.clear();
}

void TerrainEditor::finishSurface() {
    if (_draft.size() >= 2) {
        TerrainSurface sf;
        sf.points = _draft;
        _terrain.surfaces.push_back(sf);
        handEdited();
        _sels.clear();  // the whole new surface, ready to be moved
        for (int v = 0; v < (int)sf.points.size(); ++v)
            _sels.push_back(Ref{Sel::Vertex, (int)_terrain.surfaces.size() - 1, v});
    }
    _draft.clear();
    _place.clear();
}

// ---------------------------------------------------------------------------
// Keys, delete, clipboard
// ---------------------------------------------------------------------------

bool TerrainEditor::onKey(int key, int mods) {
    if (!_editMode || _simRunner.isRunning()) return false;
    if (mods & (GLFW_MOD_CONTROL | GLFW_MOD_SUPER)) {
        switch (key) {
            case GLFW_KEY_C: copySelection(); return true;
            case GLFW_KEY_V: paste(); return true;
            case GLFW_KEY_D: duplicateSelection(); return true;
            case GLFW_KEY_A: selectAll(); return true;
            default: return false;
        }
    }
    const double step = (_snap > 0.0 ? _snap : 0.05) * ((mods & GLFW_MOD_SHIFT) ? 10.0 : 1.0);
    switch (key) {
        case GLFW_KEY_ENTER:
        case GLFW_KEY_KP_ENTER:
            if (_place != "surface") return false;
            finishSurface();
            return true;
        case GLFW_KEY_ESCAPE:
            if (!_place.empty()) {
                _draft.clear();
                _place.clear();
            } else if (!_sels.empty())
                _sels.clear();
            else
                return false;
            return true;
        case GLFW_KEY_DELETE:
        case GLFW_KEY_BACKSPACE:
            if (_place == "surface") {
                if (!_draft.empty()) _draft.pop_back();
            } else
                deleteSelected();
            return true;
        case GLFW_KEY_LEFT:
        case GLFW_KEY_RIGHT:
        case GLFW_KEY_UP:
        case GLFW_KEY_DOWN:
            if (_sels.empty()) return false;
            moveSelection(_terrain, Vec2(key == GLFW_KEY_LEFT ? -step : key == GLFW_KEY_RIGHT ? step : 0.0,
                                         key == GLFW_KEY_DOWN ? -step : key == GLFW_KEY_UP ? step : 0.0));
            return true;
        default: return false;
    }
}

void TerrainEditor::deleteSelected() {
    if (_sels.empty()) return;
    // Highest indices first, so the ones still to go stay valid.
    std::vector<Ref> sels = _sels;
    std::sort(sels.begin(), sels.end(), [](const Ref& x, const Ref& y) { return x.a != y.a ? x.a > y.a : x.b > y.b; });
    LevelData& lv = _terrain.level;
    bool edited = false;
    // Vertices, surface by surface: one that would keep fewer than two points goes as a whole
    // (the last surface stays).
    for (int s = (int)_terrain.surfaces.size() - 1; s >= 0; --s) {
        auto& pts = _terrain.surfaces[s].points;
        int n = 0;
        for (const Ref& r : sels) n += r.type == Sel::Vertex && r.a == s && r.b >= 0 && r.b < (int)pts.size();
        if (n == 0) continue;
        if ((int)pts.size() - n >= 2) {
            for (const Ref& r : sels)
                if (r.type == Sel::Vertex && r.a == s && r.b >= 0 && r.b < (int)pts.size()) pts.erase(pts.begin() + r.b);
        } else if (_terrain.surfaces.size() > 1)
            _terrain.surfaces.erase(_terrain.surfaces.begin() + s);
        else
            continue;
        edited = true;
    }
    for (const Ref& r : sels) {
        if (r.type == Sel::Vertex || r.type == Sel::Spawn || !exists(_terrain, r)) continue;
        switch (r.type) {
            case Sel::Obstacle: _terrain.obstacles.erase(_terrain.obstacles.begin() + r.a); break;
            case Sel::Finish: _terrain.finishX = NAN; break;
            case Sel::Zone: {
                // Objectives that named the zone go with it; its doors lose their switch.
                const int id = lv.zones[r.a].id;
                lv.zones.erase(lv.zones.begin() + r.a);
                lv.objectives.erase(std::remove_if(lv.objectives.begin(), lv.objectives.end(),
                                                   [&](const LevelObjective& o) {
                                                       return o.usesZone() && o.zoneId == id;
                                                   }),
                                    lv.objectives.end());
                for (LevelProp& p : lv.props)
                    if (p.zoneId == id) p.zoneId = 0;
                break;
            }
            case Sel::Item: lv.items.erase(lv.items.begin() + r.a); break;
            case Sel::Enemy: lv.enemies.erase(lv.enemies.begin() + r.a); break;
            case Sel::Prop: lv.props.erase(lv.props.begin() + r.a); break;
            default: break;
        }
        edited = true;
    }
    if (edited) handEdited();
    _sels.clear();
}

// The selection as a clipboard: obstacles, zones, items, enemies, props, and the surfaces whose
// vertices are all selected. False: nothing of that is selected.
bool TerrainEditor::copyTo(Clipboard& c) const {
    c = Clipboard();
    Vec2 lo(1e18, 1e18), hi(-1e18, -1e18);
    const auto grow = [&](Vec2 w) {
        lo = Vec2(std::min(lo.x, w.x), std::min(lo.y, w.y));
        hi = Vec2(std::max(hi.x, w.x), std::max(hi.y, w.y));
    };
    for (int s = 0; s < (int)_terrain.surfaces.size(); ++s) {
        const auto& pts = _terrain.surfaces[s].points;
        size_t n = 0;
        for (const Ref& r : _sels) n += r.type == Sel::Vertex && r.a == s;
        if (n == 0 || n != pts.size()) continue;
        c.surfaces.push_back(_terrain.surfaces[s]);
        for (const Vec2& p : pts) grow(p);
    }
    const LevelData& lv = _terrain.level;
    for (const Ref& r : _sels) {
        if (!exists(_terrain, r)) continue;
        switch (r.type) {
            case Sel::Obstacle: c.obstacles.push_back(_terrain.obstacles[r.a]); break;
            case Sel::Zone: c.zones.push_back(lv.zones[r.a]); break;
            case Sel::Item: c.items.push_back(lv.items[r.a]); break;
            case Sel::Enemy: c.enemies.push_back(lv.enemies[r.a]); break;
            case Sel::Prop: c.props.push_back(lv.props[r.a]); break;
            default: continue;
        }
        grow(toWorld(r.type, posOf(_terrain, r)));
    }
    if (c.count() == 0) return false;
    c.anchor = (lo + hi) * 0.5;
    return true;
}

// Adds a clipboard's elements and selects them: surfaces and obstacles moved by `d`, level elements
// by `dd` (each in its own coordinates, so both can stay on the grid). They get new ids; a door
// copied together with its switch zone follows the copy of the zone.
void TerrainEditor::pasteClipboard(const Clipboard& c, Vec2 d, Vec2 dd) {
    if (c.count() == 0) return;
    LevelData& lv = _terrain.level;
    _sels.clear();
    for (TerrainSurface sf : c.surfaces) {
        for (Vec2& p : sf.points) p += d;
        _terrain.surfaces.push_back(sf);
        for (int v = 0; v < (int)sf.points.size(); ++v)
            _sels.push_back(Ref{Sel::Vertex, (int)_terrain.surfaces.size() - 1, v});
    }
    for (TerrainObstacle o : c.obstacles) {
        o.pos += d;
        _terrain.obstacles.push_back(o);
        _sels.push_back(Ref{Sel::Obstacle, (int)_terrain.obstacles.size() - 1});
    }
    std::vector<std::pair<int, int>> zoneIds;  // copied zone id -> its copy's id
    for (LevelZone z : c.zones) {
        const int old = z.id;
        z.id = lv.nextZoneId();
        zoneIds.push_back({old, z.id});
        z.pos += dd;
        lv.zones.push_back(z);
        _sels.push_back(Ref{Sel::Zone, (int)lv.zones.size() - 1});
    }
    for (LevelItem it : c.items) {
        it.id = lv.nextItemId();
        it.pos += dd;
        lv.items.push_back(it);
        _sels.push_back(Ref{Sel::Item, (int)lv.items.size() - 1});
    }
    for (LevelEnemy e : c.enemies) {
        e.id = lv.nextEnemyId();
        e.pos += dd;
        lv.enemies.push_back(e);
        _sels.push_back(Ref{Sel::Enemy, (int)lv.enemies.size() - 1});
    }
    for (LevelProp p : c.props) {
        p.id = lv.nextPropId();
        p.pos += dd;
        for (const auto& z : zoneIds)
            if (z.first == p.zoneId) {
                p.zoneId = z.second;
                break;
            }
        lv.props.push_back(p);
        _sels.push_back(Ref{Sel::Prop, (int)lv.props.size() - 1});
    }
    handEdited();
}

void TerrainEditor::copySelection() {
    Clipboard c;
    if (!copyTo(c))
        return _ed.showToast("Nothing to copy: select obstacles, zones, items, enemies, objects or a whole surface");
    _clip = c;
    _ed.showToast("Copied " + std::to_string(c.count()) + (c.count() == 1 ? " element" : " elements") +
                  " (Ctrl+V pastes at the mouse)");
}

void TerrainEditor::paste() {
    if (_clip.count() == 0) return _ed.showToast("Nothing copied yet (Ctrl+C copies the selection)");
    // At the mouse while it is over the view, else at the middle of the view.
    Vec2 at(_cam.x, _cam.y);
    if (_mouseSeen && std::fabs(_mouseWorld.y - _cam.y) <= _cam.halfH && std::fabs(_mouseWorld.x - _cam.x) <= _cam.halfH * 4.0)
        at = _mouseWorld;
    const Vec2 d = at - _clip.anchor;
    pasteClipboard(_clip, snapped(d, snapNow()), snapped(d * ownScale(Sel::Zone), snapNow()));
}

void TerrainEditor::duplicateSelection() {
    Clipboard c;
    if (!copyTo(c))
        return _ed.showToast("Nothing to duplicate: select obstacles, zones, items, enemies, objects or a whole surface");
    const Vec2 d(std::max(0.5, _snap), 0.0);
    pasteClipboard(c, d, d);
}

// ---------------------------------------------------------------------------
// Overlay
// ---------------------------------------------------------------------------

void TerrainEditor::drawOutline(const TerrainDesign& t, const Ref& r, const Color& color, double width) {
    const double sc = 1.0 / ownScale(r.type);
    Box b;
    Vec2 c;
    double radius = 0.0;
    if (boxOf(t, r, b))
        _renderer.drawBoxOutline(toWorld(r.type, b.c), b.angle, b.w * sc, b.h * sc, color, width);
    else if (circleOf(t, r, c, radius))
        _renderer.drawCircleOutline(toWorld(r.type, c), radius * sc, color, width);
    else if (r.type == Sel::Spawn)
        _renderer.drawCircleOutline(Vec2(t.spawnX, _terrain.heightAt(t.spawnX)), pickRadius() * 2.0, color, width);
    else if (r.type == Sel::Finish && t.hasFinish())
        _renderer.drawBoxOutline(Vec2(t.finishX, _terrain.heightAt(t.finishX) + 1.0), 0.0, 0.2, 2.0, color, width);
}

void TerrainEditor::drawOverlay() {
    const double r = pickRadius() * 0.5;
    const Color dark{0.07, 0.08, 0.10, 1.0};
    for (int s = 0; s < (int)_terrain.surfaces.size(); ++s)
        for (int v = 0; v < (int)_terrain.surfaces[s].points.size(); ++v) {
            const bool sel = isSelected(Ref{Sel::Vertex, s, v});
            const Vec2& p = _terrain.surfaces[s].points[v];
            _renderer.drawBox(p, 0.0, r * 2.4, r * 2.4, dark);
            _renderer.drawBoxOutline(p, 0.0, r * 2.4, r * 2.4, sel ? kSelColor : Color{0.3, 0.85, 0.95, 1.0},
                                     sel ? 2.5 : 1.5);
        }
    for (int i = 0; i < (int)_terrain.obstacles.size(); ++i) {
        const bool sel = isSelected(Ref{Sel::Obstacle, i});
        drawOutline(_terrain, Ref{Sel::Obstacle, i}, sel ? kSelColor : Color{0.7, 0.75, 0.85, 1.0}, sel ? 2.5 : 1.0);
    }
    // One selected level element is highlighted where it is drawn; several get their outlines here.
    for (const Ref& s : _sels)
        if (s.type == Sel::Spawn || s.type == Sel::Finish || (_sels.size() > 1 && designSpace(s.type)))
            drawOutline(_terrain, s, kSelColor, 2.0);

    // Handles of a single selection.
    if (_sels.size() == 1 && _place.empty()) {
        const Ref& s = _sels[0];
        const double k = ownScale(s.type);
        Box b;
        const bool box = boxOf(_terrain, s, b);
        for (const HandlePos& h : handlesOf(_terrain, s, pickRadius() * k)) {
            const Vec2 w = toWorld(s.type, h.pos);
            switch (h.handle) {
                case Handle::Rotate:
                    _renderer.drawLine(toWorld(s.type, b.c + Vec2(0.0, b.h * 0.5).rotated(b.angle)), w, kSelColor, 1.5);
                    _renderer.drawCircle(w, r * 1.3, Color{0.95, 0.95, 0.98, 1.0});
                    _renderer.drawCircleOutline(w, r * 1.3, dark, 1.5);
                    break;
                case Handle::Travel:
                case Handle::Patrol:  // where a mover goes: a diamond
                    _renderer.drawBox(w, M_PI * 0.25, r * 2.2, r * 2.2, Color{1.0, 0.6, 0.15, 1.0});
                    _renderer.drawBoxOutline(w, M_PI * 0.25, r * 2.2, r * 2.2, dark, 1.5);
                    break;
                case Handle::Radius:
                    _renderer.drawCircle(w, r * 1.1, Color{0.95, 0.95, 0.98, 1.0});
                    _renderer.drawCircleOutline(w, r * 1.1, dark, 1.5);
                    break;
                default:
                    _renderer.drawBox(w, box ? b.angle : 0.0, r * 2.0, r * 2.0, Color{0.95, 0.95, 0.98, 1.0});
                    _renderer.drawBoxOutline(w, box ? b.angle : 0.0, r * 2.0, r * 2.0, dark, 1.5);
                    break;
            }
        }
    }

    if (_gesture == Gesture::Marquee) {
        const Vec2 c = (_downWorld + _mouseWorld) * 0.5;
        const double w = std::fabs(_mouseWorld.x - _downWorld.x), h = std::fabs(_mouseWorld.y - _downWorld.y);
        _renderer.drawBox(c, 0.0, w, h, Color{0.4, 0.7, 1.0, 0.10});
        _renderer.drawBoxOutline(c, 0.0, w, h, Color{0.5, 0.8, 1.0, 0.9}, 1.5);
    }

    // Placing: what the next click adds, under the mouse.
    if (_place.empty() || !_mouseSeen) return;
    const Color ghost{0.6, 0.95, 0.7, 0.9};
    const double s = snapNow();
    if (_place == "surface") {
        Vec2 next = snapped(_mouseWorld, s);
        if (!_draft.empty()) next.x = std::max(next.x, _draft.back().x);
        for (size_t i = 0; i + 1 < _draft.size(); ++i) _renderer.drawLine(_draft[i], _draft[i + 1], ghost, 2.5);
        if (!_draft.empty()) _renderer.drawLine(_draft.back(), next, ghost.withAlpha(0.5), 1.5);
        for (const Vec2& p : _draft) _renderer.drawBox(p, 0.0, r * 2.4, r * 2.4, ghost);
        _renderer.drawBoxOutline(next, 0.0, r * 2.4, r * 2.4, ghost, 1.5);
        return;
    }
    TerrainDesign scratch;
    const Ref g = createElement(scratch, _terrain, _place, snapped(toOwn(placeSpace(_place), _mouseWorld), s));
    drawOutline(scratch, g, ghost, 2.0);
}

std::string TerrainEditor::statusText() const {
    if (_place == "surface")
        return "Surface: " + std::to_string(_draft.size()) + (_draft.size() == 1 ? " point" : " points") +
               " (Enter ends)";
    if (!_place.empty()) return "Placing: click the terrain";
    if (_sels.empty()) return "No selection";
    if (_sels.size() > 1) return std::to_string(_sels.size()) + " elements selected";
    static const char* kNames[] = {"", "Vertex", "Obstacle", "Spawn", "Finish line", "Zone", "Item", "Enemy", "Object"};
    return std::string(kNames[(int)_sels[0].type]) + " selected";
}

// ---------------------------------------------------------------------------
// Scripted gestures (--screenshot-edit)
// ---------------------------------------------------------------------------

// ';'-separated ops with ':'-separated fields; positions are raw world coordinates:
//   select:REF / add:REF      REF = zN iN eN pN oN (zone, item, enemy, prop, obstacle index),
//                             vS.V (vertex V of surface S), spawn, finish
//   grab:HANDLE:DX:DY         drag the selection ("move") or a handle of the single selection:
//                             ne nw sw se rot travel radius patrol
//   place:WHAT:X:Y[:shift]    Level Library element WHAT, clicked at X,Y (arm:WHAT = only pick it)
//   click:X:Y[:shift]   drag:X0:Y0:X1:Y1[:shift]   move:X:Y
//   key:NAME                  copy paste dup all del enter esc left right up down undo redo mark
//                             (mark = an undo step here)
//   do:ID                     a Terrain tab button by its action id (do:addObjective, do:objType:0)
//   snap:STEP   save:FILE
bool TerrainEditor::debugScript(const std::string& script, std::string* err) {
    if (!_editMode) toggleEditMode();
    const auto fail = [&](const std::string& op) {
        if (err) *err = op;
        return false;
    };
    std::stringstream ops(script);
    std::string op;
    while (std::getline(ops, op, ';')) {
        if (op.empty()) continue;
        std::vector<std::string> f;
        std::stringstream fields(op);
        for (std::string x; std::getline(fields, x, ':');) f.push_back(x);
        const auto num = [&](size_t i) { return i < f.size() ? std::atof(f[i].c_str()) : 0.0; };
        const auto shiftAt = [&](size_t i) { return i < f.size() && f[i] == "shift" ? GLFW_MOD_SHIFT : 0; };
        const std::string& k = f[0];
        if ((k == "select" || k == "add") && f.size() >= 2) {
            const std::string& s = f[1];
            Ref r;
            if (s == "spawn")
                r = Ref{Sel::Spawn};
            else if (s == "finish")
                r = Ref{Sel::Finish};
            else if (s[0] == 'v') {
                const size_t dot = s.find('.');
                if (dot == std::string::npos) return fail(op);
                r = Ref{Sel::Vertex, std::atoi(s.c_str() + 1), std::atoi(s.c_str() + dot + 1)};
            } else {
                const Sel t = s[0] == 'z'   ? Sel::Zone
                              : s[0] == 'i' ? Sel::Item
                              : s[0] == 'e' ? Sel::Enemy
                              : s[0] == 'p' ? Sel::Prop
                              : s[0] == 'o' ? Sel::Obstacle
                                            : Sel::None;
                r = Ref{t, std::atoi(s.c_str() + 1)};
            }
            if (!exists(_terrain, r)) return fail(op);
            if (k == "select")
                _sels.assign(1, r);
            else if (!isSelected(r))
                _sels.push_back(r);
        } else if (k == "grab" && f.size() >= 4) {
            if (_sels.empty()) return fail(op);
            const Vec2 d(num(2), num(3));
            if (f[1] == "move") {
                const Vec2 w = toWorld(_sels[0].type, posOf(_terrain, _sels[0]));
                _downWorld = w;
                _grab = _sels[0];
                _dragBase = _terrain;
                _gesture = Gesture::Move;
                _moved = false;
                mouseMove(w + d);
                mouseUp(w + d);
                continue;
            }
            static const std::pair<const char*, Handle> kNames[] = {
                {"ne", Handle::NE},         {"nw", Handle::NW},         {"sw", Handle::SW},
                {"se", Handle::SE},         {"rot", Handle::Rotate},    {"travel", Handle::Travel},
                {"radius", Handle::Radius}, {"patrol", Handle::Patrol},
            };
            Handle want = Handle::None;
            for (const auto& n : kNames)
                if (f[1] == n.first) want = n.second;
            bool found = false;
            if (_sels.size() == 1)
                for (const HandlePos& h : handlesOf(_terrain, _sels[0], pickRadius() * ownScale(_sels[0].type)))
                    if (h.handle == want && !found) {
                        const Vec2 w = toWorld(_sels[0].type, h.pos);
                        mouseDown(w, 0);
                        if (_gesture != Gesture::Handle || _handle != want) return fail(op);
                        mouseMove(w + d);
                        mouseUp(w + d);
                        found = true;
                    }
            if (!found) return fail(op);
        } else if (k == "place" && f.size() >= 4) {
            armPlace(f[1]);
            const Vec2 p(num(2), num(3));
            mouseDown(p, shiftAt(4));
            mouseUp(p);
        } else if (k == "click" && f.size() >= 3) {
            const Vec2 p(num(1), num(2));
            mouseDown(p, shiftAt(3));
            mouseUp(p);
        } else if (k == "drag" && f.size() >= 5) {
            const Vec2 a(num(1), num(2)), b(num(3), num(4));
            mouseDown(a, shiftAt(5));
            mouseMove(b);
            mouseUp(b);
        } else if (k == "arm" && f.size() >= 2) {
            armPlace(f[1]);
        } else if (k == "move" && f.size() >= 3) {
            mouseMove(Vec2(num(1), num(2)));
        } else if (k == "key" && f.size() >= 2) {
            static const std::pair<const char*, std::pair<int, int>> kKeys[] = {
                {"copy", {GLFW_KEY_C, GLFW_MOD_CONTROL}}, {"paste", {GLFW_KEY_V, GLFW_MOD_CONTROL}},
                {"dup", {GLFW_KEY_D, GLFW_MOD_CONTROL}},  {"all", {GLFW_KEY_A, GLFW_MOD_CONTROL}},
                {"del", {GLFW_KEY_DELETE, 0}},            {"enter", {GLFW_KEY_ENTER, 0}},
                {"esc", {GLFW_KEY_ESCAPE, 0}},            {"left", {GLFW_KEY_LEFT, 0}},
                {"right", {GLFW_KEY_RIGHT, 0}},           {"up", {GLFW_KEY_UP, 0}},
                {"down", {GLFW_KEY_DOWN, 0}},
            };
            if (f[1] == "undo")
                _ed.undo();
            else if (f[1] == "redo")
                _ed.redo();
            else if (f[1] == "mark") {  // undo records the state it leaves; redo comes back to it
                _ed.undo();
                _ed.redo();
            } else {
                bool known = false;
                for (const auto& n : kKeys)
                    if (f[1] == n.first) {
                        onKey(n.second.first, n.second.second);
                        known = true;
                    }
                if (!known) return fail(op);
            }
        } else if (k == "do" && f.size() >= 2) {  // a properties-panel button, e.g. do:addObjective, do:objType:0
            std::string id = f[1];
            for (size_t i = 2; i < f.size(); ++i) id += ":" + f[i];
            if (!runAction(_ed, id)) return fail(op);
        } else if (k == "snap" && f.size() >= 2) {
            _snap = std::max(0.0, num(1));
        } else if (k == "save" && f.size() >= 2) {
            std::string path = f[1];  // a drive letter's colon split it
            for (size_t i = 2; i < f.size(); ++i) path += ":" + f[i];
            if (!_terrain.saveToFile(path)) return fail(op);
        } else
            return fail(op);
    }
    return true;
}

}  // namespace mech
