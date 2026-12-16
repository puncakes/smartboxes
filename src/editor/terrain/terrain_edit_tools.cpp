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
    return t == Sel::Zone || t == Sel::Item || t == Sel::Enemy || t == Sel::Prop || t == Sel::Spawner ||
           t == Sel::Event || t == Sel::Npc;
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
        case Sel::Spawner: return r.a >= 0 && r.a < (int)lv.spawners.size();
        case Sel::Event: return r.a >= 0 && r.a < (int)lv.events.size();
        case Sel::Npc: return r.a >= 0 && r.a < (int)lv.npcs.size();
        case Sel::Decor: return r.a >= 0 && r.a < (int)t.scenery.decor.size();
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
        case Sel::Spawner: return t.level.spawners[r.a].pos;
        case Sel::Event: return t.level.events[r.a].pos;
        case Sel::Npc: return t.level.npcs[r.a].pos;
        case Sel::Decor: return t.scenery.decor[r.a].pos;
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
        case Sel::Spawner: t.level.spawners[r.a].pos = p; break;
        case Sel::Event: t.level.events[r.a].pos = p; break;
        case Sel::Npc: t.level.npcs[r.a].pos = p; break;
        case Sel::Decor: t.scenery.decor[r.a].pos = p; break;
        default: break;
    }
}

// An event is a round marker of this size (m); its link handle stands this far to its right.
constexpr double kEventRadius = 0.3;
constexpr double kLinkReach = 0.75;
const Color kEventColor{0.72, 0.5, 1.0, 1.0};
const Color kSpawnerColor{0.95, 0.5, 0.75, 1.0};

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
    } else if (r.type == Sel::Spawner) {
        const LevelSpawner& s = t.level.spawners[r.a];
        b = Box{s.pos, s.w, s.h, 0.0};
    } else if (r.type == Sel::Npc) {  // its place is its feet
        const LevelNpc& c = t.level.npcs[r.a];
        b = Box{c.pos + Vec2(0.0, c.height * 0.5), c.height * 0.54, c.height, 0.0};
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
    } else if (r.type == Sel::Event) {
        c = t.level.events[r.a].pos;
        radius = kEventRadius;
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
    } else if (r.type == Sel::Spawner) {
        setField(t.level.spawners[r.a], "tSpnW", w);
        setField(t.level.spawners[r.a], "tSpnH", h);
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
// A scenery object lives in its layer's coordinates.
Vec2 TerrainEditor::toOwn(const Ref& r, Vec2 world) const {
    return r.type == Sel::Decor ? decorXf(_terrain, r.a).invert(world) : toOwn(r.type, world);
}
Vec2 TerrainEditor::toWorld(const Ref& r, Vec2 own) const {
    return r.type == Sel::Decor ? decorXf(_terrain, r.a).apply(own) : toWorld(r.type, own);
}
double TerrainEditor::ownScale(const Ref& r) const {
    return r.type == Sel::Decor ? 1.0 / decorXf(_terrain, r.a).scale : ownScale(r.type);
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
TerrainEditor::Ref TerrainEditor::pick(Vec2 wp, bool anyMode) const {
    const double r = pickRadius();
    // Only what the designer's mode edits can be taken (unless every mode is asked for).
    const auto ok = [&](const Ref& ref) { return anyMode || inMode(ref); };
    if (ok(Ref{Sel::Spawn}) && (wp - posOf(_terrain, Ref{Sel::Spawn})).length() < r * 2.0) return Ref{Sel::Spawn};
    if (_terrain.hasFinish() && ok(Ref{Sel::Finish})) {
        const double fy = _terrain.heightAt(_terrain.finishX);
        if (std::fabs(wp.x - _terrain.finishX) < r && wp.y > fy - r && wp.y < fy + 2.0) return Ref{Sel::Finish};
    }
    Ref best;
    double bd = r;
    if (ok(Ref{Sel::Vertex}))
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
    if (ok(Ref{Sel::Event}))
        for (int i = (int)lv.events.size() - 1; i >= 0; --i)
            if ((lv.events[i].pos - ap).length() <= kEventRadius + ar * 0.5) return Ref{Sel::Event, i};
    if (ok(Ref{Sel::Npc}))
        for (int i = (int)lv.npcs.size() - 1; i >= 0; --i) {
            const LevelNpc& c = lv.npcs[i];
            if (std::fabs(ap.x - c.pos.x) <= c.height * 0.27 + ar * 0.25 && ap.y >= c.pos.y - ar * 0.25 &&
                ap.y <= c.pos.y + c.height + ar * 0.25)
                return Ref{Sel::Npc, i};
        }
    if (ok(Ref{Sel::Enemy}))
        for (int i = (int)lv.enemies.size() - 1; i >= 0; --i)
            if ((lv.enemies[i].pos - ap).length() <= lv.enemies[i].radius + ar * 0.5) return Ref{Sel::Enemy, i};
    if (ok(Ref{Sel::Prop}))
        for (int i = (int)lv.props.size() - 1; i >= 0; --i) {
            const LevelProp& p = lv.props[i];
            if (std::fabs(ap.x - p.pos.x) <= p.w * 0.5 + ar * 0.25 &&
                std::fabs(ap.y - p.pos.y) <= p.h * 0.5 + ar * 0.25)
                return Ref{Sel::Prop, i};
        }
    if (ok(Ref{Sel::Item}))
        for (int i = (int)lv.items.size() - 1; i >= 0; --i)
            if ((lv.items[i].pos - ap).length() <= lv.items[i].radius + ar * 0.5) return Ref{Sel::Item, i};
    if (ok(Ref{Sel::Obstacle}))
        for (int i = (int)_terrain.obstacles.size() - 1; i >= 0; --i)
            if (obstacleContains(_terrain.obstacles[i], wp)) return Ref{Sel::Obstacle, i};
    if (ok(Ref{Sel::Spawner}))
        for (int i = (int)lv.spawners.size() - 1; i >= 0; --i) {
            const LevelSpawner& s = lv.spawners[i];
            if (std::fabs(ap.x - s.pos.x) <= s.w * 0.5 && std::fabs(ap.y - s.pos.y) <= s.h * 0.5)
                return Ref{Sel::Spawner, i};
        }
    for (int i = (int)lv.zones.size() - 1; i >= 0; --i)  // a zone's mode depends on its kind
        if (lv.zones[i].contains(ap) && ok(Ref{Sel::Zone, i})) return Ref{Sel::Zone, i};
    if (ok(Ref{Sel::Decor})) return pickDecor(wp);  // scenery last: it lies behind and around everything
    return Ref{};
}

// Handles of one element, in its own coordinates. `gap`: how far the rotate knob stands off.
std::vector<TerrainEditor::HandlePos> TerrainEditor::handlesOf(const TerrainDesign& t, const Ref& r, double gap) const {
    std::vector<HandlePos> out;
    if (r.type == Sel::Decor) {
        decorHandles(t, r.a, gap, out);
        return out;
    }
    if (r.type == Sel::Event) {  // its only handle: the link, dragged onto what the event acts on
        if (!exists(t, r)) return out;
        const LevelEvent& e = t.level.events[r.a];
        out.push_back({Handle::Link, e.pos + Vec2(kLinkReach, 0.0)});
        // One per action that has a point: where the camera looks, where a move ends.
        for (int k = 0; k < (int)e.actions.size(); ++k)
            if (e.actions[k].hasPoint() && e.actions[k].kind != LevelAction::Target::Decor)  // (its layer's coordinates)
                    out.push_back({Handle::Point, e.actions[k].pos, k});
        return out;
    }
    if (r.type == Sel::Npc) {  // moved as a whole, sized by its Height field
        return out;
    }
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

TerrainEditor::Handle TerrainEditor::handleAt(Vec2 wp, int* index) const {
    if (_sels.size() != 1) return Handle::None;
    const Ref& r = _sels[0];
    const double k = ownScale(r);
    const Vec2 p = toOwn(r, wp);
    Handle best = Handle::None;
    double bd = pickRadius() * k * 1.3;
    for (const HandlePos& h : handlesOf(_terrain, r, pickRadius() * k)) {
        const double d = (h.pos - p).length();
        if (d < bd) {
            bd = d;
            best = h.handle;
            if (index) *index = h.index;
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
    _handle = handleAt(wp, &_handleIndex);
    if (_handle != Handle::None) {
        _gesture = Gesture::Handle;
        _dragBase = _terrain;
        return;
    }
    _chooser.clear();
    const Ref hit = pick(wp);
    if (shift && _mode == Mode::Ground && hit.type == Sel::None && insertVertex(wp)) {
        _grab = _sels[0];
        _gesture = Gesture::Move;
        _dragBase = _terrain;
        return;
    }
    if (hit.type == Sel::None) {  // empty space: a marquee
        // A double click on something another mode edits opens that mode with it selected.
        const Ref other = shift ? Ref{} : pick(wp, true);
        const double now = glfwGetTime();
        if (other.type != Sel::None && _lastClickRef == other && now - _lastClickTime < 0.4) {
            setMode(modeOf(other));
            _sels.assign(1, other);
            _lastClickTime = -10.0;
            return;
        }
        _lastClickRef = other;
        _lastClickTime = other.type != Sel::None ? now : -10.0;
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
    const double k = ownScale(_grab);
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
    else if (_gesture == Gesture::Handle && _handle == Handle::Link)
        dropLink(wp);
    _gesture = Gesture::None;
}

LevelEvent* TerrainEditor::selectedEvent() {
    auto& events = _terrain.level.events;
    return selType() == Sel::Event && selA() >= 0 && selA() < (int)events.size() ? &events[selA()] : nullptr;
}
LevelSpawner* TerrainEditor::selectedSpawner() {
    auto& spawners = _terrain.level.spawners;
    return selType() == Sel::Spawner && selA() >= 0 && selA() < (int)spawners.size() ? &spawners[selA()] : nullptr;
}

LevelNpc* TerrainEditor::selectedNpc() {
    auto& npcs = _terrain.level.npcs;
    return selType() == Sel::Npc && selA() >= 0 && selA() < (int)npcs.size() ? &npcs[selA()] : nullptr;
}

// What the link was dropped on decides the action: an enemy or item appears (and so is not there
// at the start), a spawner brings in its next one.
void TerrainEditor::dropLink(Vec2 wp) {
    LevelEvent* ev = selectedEvent();
    if (!ev) return;
    const LevelData& lv = _terrain.level;
    const Ref hit = pick(wp, true);  // what it acts on mostly belongs to the Gameplay mode
    LevelAction a;
    if (hit.type == Sel::Enemy) {
        a.type = LevelAction::Type::Show;
        a.kind = LevelAction::Target::Enemy;
        a.target = lv.enemies[hit.a].id;
    } else if (hit.type == Sel::Item) {
        a.type = LevelAction::Type::Show;
        a.kind = LevelAction::Target::Item;
        a.target = lv.items[hit.a].id;
    } else if (hit.type == Sel::Spawner) {
        a.type = LevelAction::Type::Spawn;
        a.kind = LevelAction::Target::Spawner;
        a.target = lv.spawners[hit.a].id;
    } else if (hit.type == Sel::Npc) {
        a.type = LevelAction::Type::Show;
        a.kind = LevelAction::Target::Npc;
        a.target = lv.npcs[hit.a].id;
    } else if (hit.type == Sel::Decor) {
        a.type = LevelAction::Type::Show;
        a.kind = LevelAction::Target::Decor;
        a.target = _terrain.scenery.decor[hit.a].id;
    } else {
        if ((wp - _downWorld).length() > pickRadius())
            _ed.showToast("Drop the link on an enemy, a pickup, a spawner, a story actor or a scenery object");
        return;
    }
    // Showing something twice does nothing; a spawner may be fired several times by one event.
    if (a.type == LevelAction::Type::Show)
        for (const LevelAction& x : ev->actions)
            if (x.type == a.type && x.kind == a.kind && x.target == a.target) return;
    ev->actions.push_back(a);
    handEdited();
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
    for (const Ref& r : _sels) to.push_back(exists(base, r) ? posOf(base, r) + d * ownScale(r) : Vec2());
    bool edited = false, scene = false;
    for (size_t i = 0; i < _sels.size(); ++i) {
        const Ref& r = _sels[i];
        if (!exists(base, r) || !exists(_terrain, r)) continue;
        setPos(_terrain, r, to[i]);
        // Moving the spawn or scenery keeps a generated terrain generated.
        if (r.type == Sel::Decor)
            scene = true;
        else if (r.type != Sel::Spawn)
            edited = true;
    }
    if (edited) handEdited();
    if (scene) sceneEdited();
}

void TerrainEditor::dragHandle(Vec2 wp) {
    if (_sels.size() != 1) return;
    const Ref r = _sels[0];
    if (!exists(_dragBase, r) || !exists(_terrain, r)) return;
    if (_handle == Handle::Link) return;  // nothing changes until it is dropped (mouseUp)
    if (r.type == Sel::Decor) return dragDecorHandle(wp);
    if (_handle == Handle::Point) {
        if (r.type != Sel::Event) return;
        auto& actions = _terrain.level.events[r.a].actions;
        if (_handleIndex < 0 || _handleIndex >= (int)actions.size()) return;
        actions[_handleIndex].pos = snapped(toOwn(r, wp), snapNow());
        handEdited();
        return;
    }
    const double s = snapNow();
    const Vec2 raw = toOwn(r, wp);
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
        if (!inMode(r)) return;  // only what the mode edits
        const Vec2 w = toWorld(r, posOf(_terrain, r));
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
    for (int i = 0; i < (int)lv.spawners.size(); ++i) take(Ref{Sel::Spawner, i});
    for (int i = 0; i < (int)lv.events.size(); ++i) take(Ref{Sel::Event, i});
    for (int i = 0; i < (int)lv.npcs.size(); ++i) take(Ref{Sel::Npc, i});
    for (int i = 0; i < (int)_terrain.scenery.decor.size(); ++i)
        if (decorPickable(i)) take(Ref{Sel::Decor, i});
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
    if (!what.empty()) setMode(modeOfPlace(what));  // the mode that lists it (setMode disarms: arm after)
    _gesture = Gesture::None;
    _chooser.clear();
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
    if (_place.rfind("scene_", 0) == 0) {  // a scenery picture, onto the active layer
        placeDecor(_place.substr(6), wp);
        if (!keepTool) _place.clear();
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
    if (key >= GLFW_KEY_1 && key < GLFW_KEY_1 + kModeCount && !(mods & (GLFW_MOD_SHIFT | GLFW_MOD_ALT))) {
        setMode((Mode)(key - GLFW_KEY_1));  // 1..4: the designer's modes
        return true;
    }
    switch (key) {
        case GLFW_KEY_LEFT_BRACKET:  // a scenery picture: behind / in front of its neighbours on the layer
        case GLFW_KEY_RIGHT_BRACKET:
            if (selType() != Sel::Decor) return false;
            orderDecor(key == GLFW_KEY_LEFT_BRACKET ? -1 : 1);
            return true;
        case GLFW_KEY_ENTER:
        case GLFW_KEY_KP_ENTER:
            if (_place != "surface") return false;
            finishSurface();
            return true;
        case GLFW_KEY_ESCAPE:
            if (!_chooser.empty())
                _chooser.clear();
            else if (!_place.empty()) {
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
    bool edited = false, scene = false;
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
                for (int o = (int)lv.objectives.size() - 1; o >= 0; --o)
                    if (lv.objectives[o].usesZone() && lv.objectives[o].zoneId == id) lv.removeObjective(o);
                for (LevelProp& p : lv.props)
                    if (p.zoneId == id) p.zoneId = 0;
                lv.forgetTarget(LevelAction::Target::Zone, id);
                break;
            }
            // Events that named the element lose that action / stop waiting for it.
            case Sel::Item:
                lv.forgetTarget(LevelAction::Target::Item, lv.items[r.a].id);
                lv.items.erase(lv.items.begin() + r.a);
                break;
            case Sel::Enemy:
                lv.forgetTarget(LevelAction::Target::Enemy, lv.enemies[r.a].id);
                lv.enemies.erase(lv.enemies.begin() + r.a);
                break;
            case Sel::Prop:
                lv.forgetTarget(LevelAction::Target::Prop, lv.props[r.a].id);
                lv.props.erase(lv.props.begin() + r.a);
                break;
            case Sel::Spawner:
                lv.forgetTarget(LevelAction::Target::Spawner, lv.spawners[r.a].id);
                lv.spawners.erase(lv.spawners.begin() + r.a);
                break;
            case Sel::Npc:
                lv.forgetTarget(LevelAction::Target::Npc, lv.npcs[r.a].id);
                lv.npcs.erase(lv.npcs.begin() + r.a);
                break;
            case Sel::Decor:  // (a look: the generator stays on)
                lv.forgetTarget(LevelAction::Target::Decor, _terrain.scenery.decor[r.a].id);
                _terrain.scenery.decor.erase(_terrain.scenery.decor.begin() + r.a);
                scene = true;
                continue;
            case Sel::Event: {
                const int id = lv.events[r.a].id;
                lv.events.erase(lv.events.begin() + r.a);
                for (LevelEvent& e : lv.events)  // chains that waited for it wait for nothing now
                    if (e.when == LevelEvent::When::EventDone && e.ref == id) e.ref = -1;
                break;
            }
            default: break;
        }
        edited = true;
    }
    if (edited) handEdited();
    if (scene) sceneEdited();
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
            case Sel::Spawner: c.spawners.push_back(lv.spawners[r.a]); break;
            case Sel::Event: c.events.push_back(lv.events[r.a]); break;
            case Sel::Npc: c.npcs.push_back(lv.npcs[r.a]); break;
            case Sel::Decor: c.decor.push_back(_terrain.scenery.decor[r.a]); break;
            default: continue;
        }
        grow(toWorld(r, posOf(_terrain, r)));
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
    std::vector<std::pair<int, int>> itemIds, enemyIds, spawnerIds, eventIds, npcIds, decorIds;
    const auto copyOf = [](const std::vector<std::pair<int, int>>& ids, int old) {
        for (const auto& p : ids)
            if (p.first == old) return p.second;
        return old;  // not copied along: the copy keeps naming the original
    };
    for (LevelItem it : c.items) {
        const int old = it.id;
        it.id = lv.nextItemId();
        itemIds.push_back({old, it.id});
        it.pos += dd;
        lv.items.push_back(it);
        _sels.push_back(Ref{Sel::Item, (int)lv.items.size() - 1});
    }
    for (LevelSpawner s : c.spawners) {
        const int old = s.id;
        s.id = lv.nextSpawnerId();
        spawnerIds.push_back({old, s.id});
        s.pos += dd;
        lv.spawners.push_back(s);
        _sels.push_back(Ref{Sel::Spawner, (int)lv.spawners.size() - 1});
    }
    for (LevelEnemy e : c.enemies) {
        const int old = e.id;
        e.id = lv.nextEnemyId();
        enemyIds.push_back({old, e.id});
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
    for (LevelNpc c2 : c.npcs) {
        const int old = c2.id;
        c2.id = lv.nextNpcId();
        npcIds.push_back({old, c2.id});
        c2.pos += dd;
        lv.npcs.push_back(c2);
        _sels.push_back(Ref{Sel::Npc, (int)lv.npcs.size() - 1});
    }
    // Scenery: onto the layer it came from (the active one if that is gone), moved by `d` as seen
    // on the canvas.
    for (SceneDecor dc : c.decor) {
        Scenery& sc = _terrain.scenery;
        if (!sc.findLayer(dc.layer)) dc.layer = activeLayer();
        const SceneLayer* layer = sc.findLayer(dc.layer);
        if (!layer) continue;
        const int old = dc.id;
        dc.id = sc.nextDecorId();
        decorIds.push_back({old, dc.id});
        dc.pos += d * (1.0 / _ed.sceneXf(*layer).scale);
        sc.decor.push_back(dc);
        _sels.push_back(Ref{Sel::Decor, (int)sc.decor.size() - 1});
    }
    // Events last: what was copied along with one is what its copy acts on and waits for.
    const size_t firstEvent = lv.events.size();
    for (LevelEvent e : c.events) {
        const int old = e.id;
        e.id = lv.nextEventId();
        eventIds.push_back({old, e.id});
        e.pos += dd;
        for (LevelAction& a : e.actions) {
            if (a.hasPoint()) a.pos += dd;
            if (a.kind == LevelAction::Target::Npc) a.target = copyOf(npcIds, a.target);
            if (a.kind == LevelAction::Target::Decor) a.target = copyOf(decorIds, a.target);
            a.target = a.kind == LevelAction::Target::Enemy     ? copyOf(enemyIds, a.target)
                       : a.kind == LevelAction::Target::Item    ? copyOf(itemIds, a.target)
                       : a.kind == LevelAction::Target::Spawner ? copyOf(spawnerIds, a.target)
                       : a.kind == LevelAction::Target::Zone    ? copyOf(zoneIds, a.target)
                                                                : a.target;
        }
        if (e.ref > 0)
            e.ref = e.when == LevelEvent::When::ZoneEntered      ? copyOf(zoneIds, e.ref)
                    : e.when == LevelEvent::When::EnemyDestroyed ? copyOf(enemyIds, e.ref)
                    : e.when == LevelEvent::When::ItemCollected  ? copyOf(itemIds, e.ref)
                                                                 : e.ref;
        lv.events.push_back(e);
        _sels.push_back(Ref{Sel::Event, (int)lv.events.size() - 1});
    }
    for (size_t i = firstEvent; i < lv.events.size(); ++i)
        if (lv.events[i].when == LevelEvent::When::EventDone) lv.events[i].ref = copyOf(eventIds, lv.events[i].ref);
    if (c.count() > (int)c.decor.size())
        handEdited();
    else
        sceneEdited();  // only scenery: the generator stays on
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
    if (r.type == Sel::Decor) return drawDecorOutline(t, r.a, color, width);
    const double sc = 1.0 / ownScale(r);
    Box b;
    Vec2 c;
    double radius = 0.0;
    if (boxOf(t, r, b))
        _renderer.drawBoxOutline(toWorld(r, b.c), b.angle, b.w * sc, b.h * sc, color, width);
    else if (circleOf(t, r, c, radius))
        _renderer.drawCircleOutline(toWorld(r, c), radius * sc, color, width);
    else if (r.type == Sel::Spawn)
        _renderer.drawCircleOutline(Vec2(t.spawnX, _terrain.heightAt(t.spawnX)), pickRadius() * 2.0, color, width);
    else if (r.type == Sel::Finish && t.hasFinish())
        _renderer.drawBoxOutline(Vec2(t.finishX, _terrain.heightAt(t.finishX) + 1.0), 0.0, 0.2, 2.0, color, width);
}

void TerrainEditor::drawOverlay() {
    const double r = pickRadius() * 0.5;
    const Color dark{0.07, 0.08, 0.10, 1.0};
    // Each mode shows the handles of what it edits; the rest steps back.
    const bool ground = _mode == Mode::Ground, story = _mode == Mode::Story;
    for (int s = 0; ground && s < (int)_terrain.surfaces.size(); ++s)
        for (int v = 0; v < (int)_terrain.surfaces[s].points.size(); ++v) {
            const bool sel = isSelected(Ref{Sel::Vertex, s, v});
            const Vec2& p = _terrain.surfaces[s].points[v];
            _renderer.drawBox(p, 0.0, r * 2.4, r * 2.4, dark);
            _renderer.drawBoxOutline(p, 0.0, r * 2.4, r * 2.4, sel ? kSelColor : Color{0.3, 0.85, 0.95, 1.0},
                                     sel ? 2.5 : 1.5);
        }
    for (int i = 0; ground && i < (int)_terrain.obstacles.size(); ++i) {
        const bool sel = isSelected(Ref{Sel::Obstacle, i});
        drawOutline(_terrain, Ref{Sel::Obstacle, i}, sel ? kSelColor : Color{0.7, 0.75, 0.85, 1.0}, sel ? 2.5 : 1.0);
    }
    const double spawnerA = _mode == Mode::Gameplay ? 1.0 : story ? 0.6 : 0.3;
    const double eventA = story ? 1.0 : 0.3;
    // Spawners and events exist only here: a run shows what they bring in, never themselves.
    const LevelData& lv = _terrain.level;
    const double ds = 1.0 / ownScale(Sel::Zone);  // design metres -> world
    const auto dashed = [&](Vec2 a, Vec2 b, const Color& c) {
        const double len = (b - a).length(), step = pickRadius() * 1.2;
        if (len < 1e-6) return;
        const Vec2 u = (b - a) / len;
        for (double s = 0.0; s < len; s += step * 2.0) _renderer.drawLine(a + u * s, a + u * std::min(len, s + step), c, 1.5);
    };
    // Where an element an action or a trigger names is (world); false = there is none.
    const auto whereIs = [&](LevelAction::Target kind, int id, Vec2& out) {
        if (kind == LevelAction::Target::Enemy) {
            for (const LevelEnemy& e : lv.enemies)
                if (e.id == id) return out = toWorld(Sel::Enemy, e.pos), true;
        } else if (kind == LevelAction::Target::Item) {
            for (const LevelItem& it : lv.items)
                if (it.id == id) return out = toWorld(Sel::Item, it.pos), true;
        } else if (kind == LevelAction::Target::Spawner) {
            if (const LevelSpawner* s = lv.findSpawner(id)) return out = toWorld(Sel::Spawner, s->pos), true;
        } else if (kind == LevelAction::Target::Zone) {
            if (const LevelZone* z = lv.findZone(id)) return out = toWorld(Sel::Zone, z->pos), true;
        } else if (kind == LevelAction::Target::Npc) {
            if (const LevelNpc* c = lv.findNpc(id)) return out = toWorld(Sel::Npc, c->pos + Vec2(0.0, c->height * 0.5)), true;
        }
        return false;
    };
    for (int i = 0; i < (int)lv.spawners.size(); ++i) {
        const LevelSpawner& s = lv.spawners[i];
        const bool sel = isSelected(Ref{Sel::Spawner, i});
        const Vec2 c = toWorld(Sel::Spawner, s.pos);
        _renderer.drawBox(c, 0.0, s.w * ds, s.h * ds, kSpawnerColor.withAlpha(0.10 * spawnerA));
        const Vec2 hw(s.w * 0.5 * ds, 0.0), hh(0.0, s.h * 0.5 * ds);
        const Color edge = sel ? kSelColor : kSpawnerColor.withAlpha(spawnerA);
        dashed(c - hw - hh, c + hw - hh, edge);
        dashed(c + hw - hh, c + hw + hh, edge);
        dashed(c + hw + hh, c - hw + hh, edge);
        dashed(c - hw + hh, c - hw - hh, edge);
        // What it makes, in the middle: an enemy's ring or an item's dot.
        const bool item = s.make == LevelSpawner::Make::Item;
        const double rr = (item ? s.itemRadius : s.proto.radius) * ds;
        _renderer.drawCircleOutline(
            c, rr, item ? Color{1.0, 0.85, 0.25, 0.9 * spawnerA} : Color{0.85, 0.3, 0.35, 0.9 * spawnerA}, 2.0);
        _renderer.drawLine(c - Vec2(rr * 0.5, 0.0), c + Vec2(rr * 0.5, 0.0), edge, 2.0);  // a plus: "more of these"
        _renderer.drawLine(c - Vec2(0.0, rr * 0.5), c + Vec2(0.0, rr * 0.5), edge, 2.0);
    }
    for (int i = 0; i < (int)lv.events.size(); ++i) {
        const LevelEvent& e = lv.events[i];
        const bool sel = isSelected(Ref{Sel::Event, i});
        const Vec2 c = toWorld(Sel::Event, e.pos);
        Vec2 at;
        if (!story) {  // outside the Story mode: just where it is
            _renderer.drawCircleOutline(c, kEventRadius * ds, kEventColor.withAlpha(eventA), 1.5);
            continue;
        }
        // Dashed: what it waits for. Solid: what it does (thicker while it is selected).
        if (e.usesRef() && e.ref > 0) {
            const LevelAction::Target k = e.when == LevelEvent::When::ZoneEntered      ? LevelAction::Target::Zone
                                          : e.when == LevelEvent::When::EnemyDestroyed ? LevelAction::Target::Enemy
                                          : e.when == LevelEvent::When::ItemCollected  ? LevelAction::Target::Item
                                                                                       : LevelAction::Target::None;
            if (k != LevelAction::Target::None && whereIs(k, e.ref, at)) dashed(at, c, kEventColor.withAlpha(0.8));
            if (e.when == LevelEvent::When::EventDone)
                if (const LevelEvent* from = lv.findEvent(e.ref)) dashed(toWorld(Sel::Event, from->pos), c, kEventColor.withAlpha(0.8));
        }
        // Actions with a point: where the camera looks (a frame) or where a move ends (a ghost of
        // what moves, joined to it by an arrow).
        for (const LevelAction& a : e.actions) {
            if (!a.hasPoint()) continue;
            const Vec2 p = toWorld(Sel::Event, a.pos);
            const Color pc = kEventColor.withAlpha(sel ? 1.0 : 0.55);
            if (a.type == LevelAction::Type::Camera) {
                dashed(c, p, pc);
                // The view it gives when it sets a zoom, else a small viewfinder.
                const double hh = (a.zoom > 0.0 ? a.zoom : 0.5) * ds, hw = hh * 1.6;
                _renderer.drawBoxOutline(p, 0.0, hw * 2.0, hh * 2.0, pc, sel ? 2.0 : 1.2);
                _renderer.drawLine(p - Vec2(hh * 0.15, 0.0), p + Vec2(hh * 0.15, 0.0), pc, 1.5);
                _renderer.drawLine(p - Vec2(0.0, hh * 0.15), p + Vec2(0.0, hh * 0.15), pc, 1.5);
            } else if (whereIs(a.kind, a.target, at)) {
                Vec2 end = p;
                if (a.kind == LevelAction::Target::Npc) {
                    if (const LevelNpc* who = lv.findNpc(a.target)) {
                        end = p + Vec2(0.0, who->height * 0.5 * ds);
                        _renderer.drawBoxOutline(end, 0.0, who->height * 0.54 * ds, who->height * ds, pc, 1.2);
                    }
                } else {
                    for (const LevelEnemy& en : lv.enemies)
                        if (en.id == a.target) _renderer.drawCircleOutline(p, en.radius * ds, pc, 1.2);
                }
                dashed(at, end, pc);
            }
        }
        for (const LevelAction& a : e.actions)
            if (whereIs(a.kind, a.target, at)) {
                _renderer.drawLine(c, at, kEventColor.withAlpha(sel ? 1.0 : 0.6), sel ? 2.5 : 1.5);
                const Vec2 d = at - c;  // an arrow head at the target's end
                if (d.length() > 1e-6) {
                    const Vec2 u = d / d.length(), tip = at - u * (pickRadius() * 0.6);
                    const double hl = pickRadius() * 1.1;
                    _renderer.drawLine(tip, tip - u.rotated(0.45) * hl, kEventColor, 2.0);
                    _renderer.drawLine(tip, tip - u.rotated(-0.45) * hl, kEventColor, 2.0);
                }
            }
        const double rr = kEventRadius * ds;
        _renderer.drawCircle(c, rr, dark);
        _renderer.drawCircleOutline(c, rr, sel ? kSelColor : kEventColor, sel ? 2.5 : 2.0);
        // A clock hand for timers, a bolt-like tick for the rest.
        if (e.usesSeconds() || e.when == LevelEvent::When::Start) {
            _renderer.drawLine(c, c + Vec2(0.0, rr * 0.65), kEventColor, 2.0);
            _renderer.drawLine(c, c + Vec2(rr * 0.45, 0.0), kEventColor, 2.0);
        } else {
            _renderer.drawLine(c + Vec2(-rr * 0.4, rr * 0.5), c + Vec2(rr * 0.4, 0.0), kEventColor, 2.0);
            _renderer.drawLine(c + Vec2(rr * 0.4, 0.0), c + Vec2(-rr * 0.4, -rr * 0.5), kEventColor, 2.0);
        }
    }
    // Not there at the start (an event shows it): a violet ring around it.
    const bool rings = story || _mode == Mode::Gameplay;
    for (const LevelEnemy& e : lv.enemies)
        if (rings && lv.shownByEvent(LevelAction::Target::Enemy, e.id))
            _renderer.drawCircleOutline(toWorld(Sel::Enemy, e.pos), (e.radius + 0.12) * ds, kEventColor.withAlpha(0.9), 1.5);
    for (const LevelItem& it : lv.items)
        if (rings && lv.shownByEvent(LevelAction::Target::Item, it.id))
            _renderer.drawCircleOutline(toWorld(Sel::Item, it.pos), (it.radius + 0.12) * ds, kEventColor.withAlpha(0.9), 1.5);
    for (const LevelNpc& c : lv.npcs)
        if (rings && lv.shownByEvent(LevelAction::Target::Npc, c.id))
            _renderer.drawBoxOutline(toWorld(Sel::Npc, c.pos + Vec2(0.0, c.height * 0.5)), 0.0, (c.height * 0.54 + 0.24) * ds,
                                     (c.height + 0.24) * ds, kEventColor.withAlpha(0.9), 1.5);
    // The link being dragged.
    if (_gesture == Gesture::Handle && _handle == Handle::Link && _sels.size() == 1 && exists(_terrain, _sels[0]))
        _renderer.drawLine(toWorld(Sel::Event, posOf(_terrain, _sels[0])), _mouseWorld, kEventColor, 2.5);

    // One selected level element is highlighted where it is drawn; several get their outlines here.
    for (const Ref& s : _sels)
        if (s.type == Sel::Spawn || s.type == Sel::Finish || s.type == Sel::Decor ||
            (_sels.size() > 1 && designSpace(s.type)))
            drawOutline(_terrain, s, kSelColor, 2.0);

    // Handles of a single selection.
    if (_sels.size() == 1 && _place.empty()) {
        const Ref& s = _sels[0];
        const double k = ownScale(s);
        Box b;
        const bool box = boxOf(_terrain, s, b);
        for (const HandlePos& h : handlesOf(_terrain, s, pickRadius() * k)) {
            const Vec2 w = toWorld(s, h.pos);
            switch (h.handle) {
                case Handle::Rotate:
                    if (box) _renderer.drawLine(toWorld(s, b.c + Vec2(0.0, b.h * 0.5).rotated(b.angle)), w, kSelColor, 1.5);
                    _renderer.drawCircle(w, r * 1.3, Color{0.95, 0.95, 0.98, 1.0});
                    _renderer.drawCircleOutline(w, r * 1.3, dark, 1.5);
                    break;
                case Handle::Point:  // an action's point, in the events' colour
                    _renderer.drawBox(w, M_PI * 0.25, r * 2.2, r * 2.2, kEventColor);
                    _renderer.drawBoxOutline(w, M_PI * 0.25, r * 2.2, r * 2.2, dark, 1.5);
                    break;
                case Handle::Travel:
                case Handle::Patrol:  // where a mover goes: a diamond
                    _renderer.drawBox(w, M_PI * 0.25, r * 2.2, r * 2.2, Color{1.0, 0.6, 0.15, 1.0});
                    _renderer.drawBoxOutline(w, M_PI * 0.25, r * 2.2, r * 2.2, dark, 1.5);
                    break;
                case Handle::Link:  // a violet knob on a short stalk
                    _renderer.drawLine(toWorld(s, posOf(_terrain, s)), w, kEventColor, 1.5);
                    _renderer.drawCircle(w, r * 1.3, kEventColor);
                    _renderer.drawCircleOutline(w, r * 1.3, dark, 1.5);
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
    if (_place.rfind("scene_", 0) == 0) return drawDecorGhost(_place.substr(6), _mouseWorld, ghost);
    TerrainDesign scratch;
    const Ref g = createElement(scratch, _terrain, _place, snapped(toOwn(placeSpace(_place), _mouseWorld), s));
    drawOutline(scratch, g, ghost, 2.0);
}

std::string TerrainEditor::statusText() const {
    if (_place == "surface")
        return "Surface: " + std::to_string(_draft.size()) + (_draft.size() == 1 ? " point" : " points") +
               " (Enter ends)";
    if (!_place.empty()) return "Placing: click the terrain";
    if (_sels.empty()) return "No selection";  // (the status bar mutes exactly this text)
    if (_sels.size() > 1) return std::to_string(_sels.size()) + " elements selected";
    static const char* kNames[] = {"", "Vertex", "Obstacle", "Spawn", "Finish line", "Zone", "Item", "Enemy", "Object",
                                   "Spawner", "Event", "Story actor", "Scenery"};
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
//   do:ID                     a right-panel button by its action id (do:addObjective, do:objType:0)
//   mode:NAME                 ground gameplay story settings
//   pick:LIST:VALUE           a pick list's option (pick:zoneKind:1, pick:objType.0:2, pick:addAction:dialog)
//   snap:STEP   save:FILE
// select / add / place open the mode that edits the element.
bool TerrainEditor::refFromTag(const std::string& s, Ref& r) const {  // false: no such element
    if (s.empty()) return false;
    if (s == "spawn")
        r = Ref{Sel::Spawn};
    else if (s == "finish")
        r = Ref{Sel::Finish};
    else if (s[0] == 'v') {
        const size_t dot = s.find('.');
        if (dot == std::string::npos) return false;
        r = Ref{Sel::Vertex, std::atoi(s.c_str() + 1), std::atoi(s.c_str() + dot + 1)};
    } else {
        const Sel t = s[0] == 'z'   ? Sel::Zone
                      : s[0] == 'i' ? Sel::Item
                      : s[0] == 'e' ? Sel::Enemy
                      : s[0] == 'p' ? Sel::Prop
                      : s[0] == 'w' ? Sel::Spawner
                      : s[0] == 't' ? Sel::Event
                      : s[0] == 'n' ? Sel::Npc
                      : s[0] == 'o' ? Sel::Obstacle
                      : s[0] == 'd' ? Sel::Decor
                                    : Sel::None;
        r = Ref{t, std::atoi(s.c_str() + 1)};
    }
    return exists(_terrain, r);
}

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
            Ref r;
            if (!refFromTag(f[1], r)) return fail(op);
            if (k == "select") {
                setMode(modeOf(r));
                _sels.assign(1, r);
            } else if (!isSelected(r))
                _sels.push_back(r);
        } else if (k == "mode" && f.size() >= 2) {
            bool known = false;
            for (int m = 0; m < kModeCount; ++m)
                if (f[1] == modeName((Mode)m)) {
                    setMode((Mode)m);
                    known = true;
                }
            if (!known) return fail(op);
        } else if (k == "pick" && f.size() >= 3) {
            std::string value = f[2];  // (a value may hold colons: pick:shopItem.0:part:jump_jet)
            for (size_t i = 3; i < f.size(); ++i) value += ":" + f[i];
            if (!runAction(_ed, "pickSet:" + f[1] + ":" + value)) return fail(op);
        } else if (k == "grab" && f.size() >= 4) {
            if (_sels.empty()) return fail(op);
            const Vec2 d(num(2), num(3));
            if (f[1] == "move") {
                const Vec2 w = toWorld(_sels[0], posOf(_terrain, _sels[0]));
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
                {"radius", Handle::Radius}, {"patrol", Handle::Patrol}, {"link", Handle::Link},
            };
            Handle want = Handle::None;
            for (const auto& n : kNames)
                if (f[1] == n.first) want = n.second;
            int wantIndex = 0;  // "point.K": the point of the event's action K
            if (f[1].rfind("point.", 0) == 0) {
                want = Handle::Point;
                wantIndex = std::atoi(f[1].c_str() + 6);
            }
            bool found = false;
            if (_sels.size() == 1)
                for (const HandlePos& h : handlesOf(_terrain, _sels[0], pickRadius() * ownScale(_sels[0])))
                    if (h.handle == want && h.index == wantIndex && !found) {
                        const Vec2 w = toWorld(_sels[0], h.pos);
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
        } else if (k == "talk" && f.size() >= 2) {
            // The dialog editor's commands: talk:new, talk:open:ID, talk:close, talk:name:TEXT, talk:line (a
            // new line below the selected one), talk:select:N (N = line number), talk:says:TEXT,
            // talk:speaker:ACTORID|you|none, talk:then:N|end|below, talk:if:COND, talk:does:EFFECTS,
            // talk:reply:TEXT[>N|end] (a new reply, leading to line N), talk:replyif:K:COND.
            std::string rest;  // the text after the command: its colons belong to it
            for (size_t i = 2; i < f.size(); ++i) rest += (i > 2 ? ":" : "") + f[i];
            const auto lineId = [&](const std::string& n) {  // "3" -> that line's id; "end" / "below"
                if (n == "end") return kTalkEnd;
                if (n == "below") return kTalkNext;
                const LevelTalk* t = talkBeingEdited();
                const int i = std::atoi(n.c_str()) - 1;
                return t && i >= 0 && i < (int)t->nodes.size() ? t->nodes[i].id : -2;
            };
            const std::string& c = f[1];
            if (c == "new") {
                editTalk(addTalk());
            } else if (c == "open") {
                editTalk(std::atoi(rest.c_str()));
                if (!talkOpen()) return fail(op);
            } else if (c == "close") {
                editTalk(0);
            } else if (!talkBeingEdited()) {
                return fail(op);
            } else if (c == "name") {
                setTalkName(rest);
            } else if (c == "line") {
                addTalkLine();
            } else if (c == "select") {
                if (lineId(rest) < 1) return fail(op);
                selectTalkLine(lineId(rest));
            } else if (c == "says") {
                setTalkText(rest);
            } else if (c == "speaker") {
                setTalkSpeaker(rest == "you" ? kTalkPlayer : rest == "none" ? kTalkNarrator : std::atoi(rest.c_str()));
            } else if (c == "then") {
                if (lineId(rest) == -2) return fail(op);
                setTalkNext(lineId(rest));
            } else if (c == "if") {
                if (!setTalkCond(rest)) return fail(op);
            } else if (c == "does") {
                if (!setTalkEffects(rest)) return fail(op);
            } else if (c == "reply") {
                const size_t to = rest.rfind('>');
                const TalkNode* n = talkLineBeingEdited();
                if (!n) return fail(op);
                const int k = (int)n->choices.size();
                addTalkReply();
                setReplyText(k, rest.substr(0, to));
                if (to != std::string::npos) {
                    if (lineId(rest.substr(to + 1)) == -2) return fail(op);
                    setReplyNext(k, lineId(rest.substr(to + 1)));
                }
            } else if (c == "replyif" && f.size() >= 4) {
                std::string cond;
                for (size_t i = 3; i < f.size(); ++i) cond += (i > 3 ? ":" : "") + f[i];
                if (!setReplyCond(std::atoi(f[2].c_str()) - 1, cond)) return fail(op);
            } else
                return fail(op);
        } else if (k == "do" && f.size() >= 2) {  // a properties-panel button, e.g. do:addObjective, do:objType:0
            std::string id = f[1];
            for (size_t i = 2; i < f.size(); ++i) id += ":" + f[i];
            if (!runAction(_ed, id)) return fail(op);
        } else if (k == "set" && f.size() >= 2) {  // a field of the right panel typed in: set:tNpcName=Mara
            std::string rest = f[1];  // (field names and values may hold colons: set:tShopId:0=parts)
            for (size_t i = 2; i < f.size(); ++i) rest += ":" + f[i];
            const size_t eq = rest.find('=');
            if (eq == std::string::npos || eq == 0) return fail(op);
            _ed.commitPropertyEdit(rest.substr(0, eq), rest.substr(eq + 1), -1);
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
