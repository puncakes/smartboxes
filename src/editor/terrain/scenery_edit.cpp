// The Level Designer's Scenery mode: draw layers and the pictures placed on them
// (terrain/level_scenery.h). A picture lives in its layer's coordinates, and every layer reaches
// the canvas through its own transform (Editor::sceneXf: parallax, the walkway's depth), so this
// file works with the pictures' corners as they are drawn, in raw world coordinates.
#include "editor/terrain/terrain_editor.h"
#include "editor/editor.h"
#include "render/sprite.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace mech {

namespace {
using Sel = TerrainEditor::Sel;
using Ref = TerrainEditor::Ref;

bool has(const std::vector<int>& ids, int id) {
    return std::find(ids.begin(), ids.end(), id) != ids.end();
}
void toggle(std::vector<int>& ids, int id) {
    const auto it = std::find(ids.begin(), ids.end(), id);
    if (it == ids.end())
        ids.push_back(id);
    else
        ids.erase(it);
}
}  // namespace

void TerrainEditor::sceneEdited() {
    _file.clear();
}

// ---------------------------------------------------------------------------
// Layers
// ---------------------------------------------------------------------------

int TerrainEditor::activeLayer() const {
    const Scenery& sc = _terrain.scenery;
    if (sc.findLayer(_layer)) return _layer;
    // By default pictures go behind the walkway, where buildings and trees stand.
    for (const SceneLayer& l : sc.layers)
        if (l.slot == SceneLayer::Slot::Behind) return l.id;
    return sc.layers.empty() ? 0 : sc.layers.front().id;
}

void TerrainEditor::setActiveLayer(int id) {
    if (_terrain.scenery.findLayer(id)) _layer = id;
}

void TerrainEditor::toggleLayerHidden(int id) {
    toggle(_hiddenLayers, id);
    pruneSelection();
    // What is on a layer that is not shown cannot stay selected.
    _sels.erase(std::remove_if(_sels.begin(), _sels.end(),
                               [&](const Ref& r) { return r.type == Sel::Decor && !decorPickable(r.a); }),
                _sels.end());
}

void TerrainEditor::toggleLayerLocked(int id) {
    toggle(_lockedLayers, id);
    _sels.erase(std::remove_if(_sels.begin(), _sels.end(),
                               [&](const Ref& r) { return r.type == Sel::Decor && !decorPickable(r.a); }),
                _sels.end());
}

void TerrainEditor::addLayer() {
    Scenery& sc = _terrain.scenery;
    if (sc.layers.empty()) {
        sc.addDefaultLayers();
        _layer = activeLayer();
        sceneEdited();
        return;
    }
    const int at = std::max(0, sc.layerIndex(activeLayer()));
    SceneLayer l = sc.layers[at];
    l.id = sc.nextLayerId();
    l.name = "Layer " + std::to_string(l.id);
    sc.layers.insert(sc.layers.begin() + at + 1, l);
    _layer = l.id;
    sceneEdited();
}

void TerrainEditor::removeLayer(int id) {
    Scenery& sc = _terrain.scenery;
    if (!sc.findLayer(id)) return;
    for (const SceneDecor& d : sc.decor)
        if (d.layer == id) _terrain.level.forgetTarget(LevelAction::Target::Decor, d.id);
    sc.removeLayer(id);
    _sels.erase(std::remove_if(_sels.begin(), _sels.end(), [](const Ref& r) { return r.type == Sel::Decor; }),
                _sels.end());  // the indices have moved
    sceneEdited();
}

void TerrainEditor::moveLayer(int id, int dir) {
    Scenery& sc = _terrain.scenery;
    const int i = sc.layerIndex(id), step = dir < 0 ? -1 : 1;
    if (i < 0) return;
    // Its neighbour among the layers drawn in the same place: the others are not in its way.
    int j = i + step;
    while (j >= 0 && j < (int)sc.layers.size() && sc.layers[j].slot != sc.layers[i].slot) j += step;
    if (j < 0 || j >= (int)sc.layers.size()) return;
    std::swap(sc.layers[i], sc.layers[j]);
    sceneEdited();
}

void TerrainEditor::setLayerSlot(int id, SceneLayer::Slot slot) {
    SceneLayer* l = _terrain.scenery.findLayer(id);
    if (!l || l->slot == slot) return;
    // The pictures stay where they are on the canvas: their coordinates follow the new transform.
    const SceneTransform from = _ed.sceneXf(*l);
    l->slot = slot;
    if (slot == SceneLayer::Slot::Backdrop && l->parallax >= 1.0) l->parallax = 0.7;
    if (slot == SceneLayer::Slot::Foreground && l->parallax <= 1.0) l->parallax = 1.3;
    const SceneTransform to = _ed.sceneXf(*l);
    for (SceneDecor& d : _terrain.scenery.decor)
        if (d.layer == id) {
            d.pos = to.invert(from.apply(d.pos));
            d.scale = std::clamp(d.scale * from.size / to.size, 0.05, 20.0);
        }
    sceneEdited();
}

void TerrainEditor::setLayerName(int id, const std::string& name) {
    SceneLayer* l = _terrain.scenery.findLayer(id);
    if (!l || name.empty()) return;
    l->name = name;
    sceneEdited();
}

// ---------------------------------------------------------------------------
// The selected pictures
// ---------------------------------------------------------------------------

void TerrainEditor::setDecorLayer(int layerId) {
    Scenery& sc = _terrain.scenery;
    const SceneLayer* to = sc.findLayer(layerId);
    if (!to) return;
    const SceneTransform toXf = _ed.sceneXf(*to);
    bool any = false;
    for (const Ref& r : _sels) {
        if (r.type != Sel::Decor || r.a < 0 || r.a >= (int)sc.decor.size()) continue;
        SceneDecor& d = sc.decor[r.a];
        if (d.layer == layerId) continue;
        // It stays where it is on the canvas, at the size it has there.
        const SceneTransform from = decorXf(_terrain, r.a);
        d.pos = toXf.invert(from.apply(d.pos));
        d.scale = std::clamp(d.scale * from.size / toXf.size, 0.05, 20.0);
        d.layer = layerId;
        any = true;
    }
    if (!any) return;
    _layer = layerId;
    sceneEdited();
}

void TerrainEditor::toggleDecorFlip() {
    bool any = false;
    for (const Ref& r : _sels)
        if (r.type == Sel::Decor && r.a >= 0 && r.a < (int)_terrain.scenery.decor.size()) {
            _terrain.scenery.decor[r.a].flip = !_terrain.scenery.decor[r.a].flip;
            any = true;
        }
    if (any) sceneEdited();
}

void TerrainEditor::setDecorName(const std::string& name) {
    if (selType() != Sel::Decor || selA() < 0 || selA() >= (int)_terrain.scenery.decor.size()) return;
    _terrain.scenery.decor[selA()].name = name;
    sceneEdited();
}

// Pictures of one layer are drawn in list order: swap with the next / previous one of that layer.
void TerrainEditor::orderDecor(int dir) {
    auto& decor = _terrain.scenery.decor;
    if (selType() != Sel::Decor || selA() < 0 || selA() >= (int)decor.size()) return;
    const int i = selA(), step = dir < 0 ? -1 : 1;
    for (int j = i + step; j >= 0 && j < (int)decor.size(); j += step)
        if (decor[j].layer == decor[i].layer) {
            std::swap(decor[i], decor[j]);
            _sels.assign(1, Ref{Sel::Decor, j});
            sceneEdited();
            return;
        }
}

bool TerrainEditor::applySceneryField(const std::string& f, double v) {
    Scenery& sc = _terrain.scenery;
    if (f.rfind("tDec", 0) == 0) {
        if (selType() != Sel::Decor || selA() < 0 || selA() >= (int)sc.decor.size()) return true;
        SceneDecor& d = sc.decor[selA()];
        if (f == "tDecX")
            d.pos.x = v;
        else if (f == "tDecY")
            d.pos.y = v;
        else if (f == "tDecScale")
            d.scale = std::clamp(v, 0.05, 20.0);
        else if (f == "tDecAngle")
            d.angle = std::clamp(v, -180.0, 180.0) * M_PI / 180.0;
        else
            return true;
        sceneEdited();
        return true;
    }
    if (f.rfind("tLay", 0) == 0) {
        const size_t colon = f.find(':');
        SceneLayer* l = colon == std::string::npos ? nullptr : sc.findLayer(std::atoi(f.c_str() + colon + 1));
        if (!l) return true;
        const std::string name = f.substr(0, colon);
        if (name == "tLayParallax")
            l->parallax = l->slot == SceneLayer::Slot::Foreground ? std::clamp(v, 1.0, 3.0) : std::clamp(v, 0.0, 1.0);
        else if (name == "tLayShade")
            l->shade = std::clamp(v, 0.0, 1.0);
        else if (name == "tLayOpacity")
            l->opacity = std::clamp(v, 0.0, 1.0);
        else
            return true;
        sceneEdited();
        return true;
    }
    return false;
}

// ---------------------------------------------------------------------------
// On the canvas
// ---------------------------------------------------------------------------

SceneTransform TerrainEditor::decorXf(const TerrainDesign& t, int index) const {
    if (index < 0 || index >= (int)t.scenery.decor.size()) return SceneTransform();
    const SceneLayer* l = t.scenery.findLayer(t.scenery.decor[index].layer);
    return l ? _ed.sceneXf(*l) : SceneTransform();
}

void TerrainEditor::decorCorners(const TerrainDesign& t, int index, Vec2 out[4]) const {
    const SceneDecor& d = t.scenery.decor[index];
    sceneDecorCorners(d, d.pos, decorXf(t, index), out);
}

bool TerrainEditor::decorPickable(int index) const {
    const auto& decor = _terrain.scenery.decor;
    if (index < 0 || index >= (int)decor.size()) return false;
    return !has(_hiddenLayers, decor[index].layer) && !has(_lockedLayers, decor[index].layer);
}

// The picture drawn last is on top: slots from the foreground back, layers and pictures in
// reverse list order.
Ref TerrainEditor::pickDecor(Vec2 wp) const {
    const Scenery& sc = _terrain.scenery;
    for (int slot = kSceneSlotCount - 1; slot >= 0; --slot)
        for (int li = (int)sc.layers.size() - 1; li >= 0; --li) {
            const SceneLayer& layer = sc.layers[li];
            if ((int)layer.slot != slot) continue;
            for (int i = (int)sc.decor.size() - 1; i >= 0; --i) {
                if (sc.decor[i].layer != layer.id || !decorPickable(i)) continue;
                Vec2 q[4];
                decorCorners(_terrain, i, q);
                const Vec2 ex = q[1] - q[0], ey = q[3] - q[0], p = wp - q[0];
                const double lx = ex.lengthSq(), ly = ey.lengthSq();
                if (lx < 1e-12 || ly < 1e-12) continue;
                const double u = Vec2::dot(p, ex) / lx, v = Vec2::dot(p, ey) / ly;
                if (u >= 0.0 && u <= 1.0 && v >= 0.0 && v <= 1.0) return Ref{Sel::Decor, i};
            }
        }
    return Ref{};
}

// Corners resize it (its place, the middle of its bottom edge, stays put); the knob above turns it.
void TerrainEditor::decorHandles(const TerrainDesign& t, int index, double gap, std::vector<HandlePos>& out) const {
    if (index < 0 || index >= (int)t.scenery.decor.size()) return;
    const SceneTransform xf = decorXf(t, index);
    Vec2 q[4];
    decorCorners(t, index, q);
    static const Handle kCorner[4] = {Handle::SW, Handle::SE, Handle::NE, Handle::NW};
    for (int k = 0; k < 4; ++k) out.push_back({kCorner[k], xf.invert(q[k])});
    const Vec2 top = (q[2] + q[3]) * 0.5, up = q[3] - q[0];
    const double len = up.length();
    const Vec2 knob = top + (len > 1e-9 ? up * (1.0 / len) : Vec2(0.0, 1.0)) * (gap * xf.scale * 4.0);
    out.push_back({Handle::Rotate, xf.invert(knob)});
}

void TerrainEditor::dragDecorHandle(Vec2 wp) {
    const int i = _sels[0].a;
    if (i < 0 || i >= (int)_dragBase.scenery.decor.size() || i >= (int)_terrain.scenery.decor.size()) return;
    const SceneDecor& was = _dragBase.scenery.decor[i];
    SceneDecor& d = _terrain.scenery.decor[i];
    const SceneTransform xf = decorXf(_dragBase, i);
    const Vec2 base = xf.apply(was.pos);
    const double s = snapNow();
    if (_handle == Handle::Rotate) {
        const Vec2 v = wp - base;
        if (v.length() < 1e-6) return;
        double a = std::atan2(v.y, v.x) - M_PI * 0.5;
        if (s > 0.0) a = std::round(a / (M_PI / 12.0)) * (M_PI / 12.0);  // 15 degree steps
        while (a <= -M_PI) a += 2.0 * M_PI;
        while (a > M_PI) a -= 2.0 * M_PI;
        d.angle = a;
    } else {
        Vec2 q[4];
        sceneDecorCorners(was, was.pos, xf, q);
        const int k = _handle == Handle::SW ? 0 : _handle == Handle::SE ? 1 : _handle == Handle::NE ? 2 : 3;
        const double len = (q[k] - base).length();
        if (len < 1e-6) return;
        double sc = was.scale * (wp - base).length() / len;
        if (s > 0.0) sc = std::round(sc / 0.05) * 0.05;
        d.scale = std::clamp(sc, 0.05, 20.0);
    }
    sceneEdited();
}

// A click with a picture armed: it stands at the mouse, on the active layer.
void TerrainEditor::placeDecor(const std::string& art, Vec2 wp) {
    Scenery& sc = _terrain.scenery;
    if (sc.layers.empty()) sc.addDefaultLayers();
    const SceneLayer* layer = sc.findLayer(activeLayer());
    if (!layer) return;
    if (layerHidden(layer->id) || layerLocked(layer->id)) {
        _ed.showToast("Layer '" + layer->name + "' is " + (layerHidden(layer->id) ? "hidden" : "locked") +
                      ": pick another layer, or switch it back on");
        return;
    }
    _layer = layer->id;
    SceneDecor d;
    d.id = sc.nextDecorId();
    d.layer = layer->id;
    d.art = art;
    d.pos = _ed.sceneXf(*layer).invert(wp);
    const double s = snapNow();
    if (s > 0.0) d.pos = Vec2(std::round(d.pos.x / s) * s, std::round(d.pos.y / s) * s);
    sc.decor.push_back(d);
    _sels.assign(1, Ref{Sel::Decor, (int)sc.decor.size() - 1});
    sceneEdited();
}

void TerrainEditor::drawDecorOutline(const TerrainDesign& t, int index, const Color& color, double width) {
    if (index < 0 || index >= (int)t.scenery.decor.size()) return;
    Vec2 q[4];
    decorCorners(t, index, q);
    for (int k = 0; k < 4; ++k) _renderer.drawLine(q[k], q[(k + 1) % 4], color, width);
}

void TerrainEditor::drawDecorGhost(const std::string& art, Vec2 wp, const Color& color) {
    const SceneLayer* layer = _terrain.scenery.findLayer(activeLayer());
    SceneLayer fallback;  // no layer yet: the first click makes the default ones, and uses "Behind"
    const SceneTransform xf = _ed.sceneXf(layer ? *layer : fallback);
    SceneDecor d;
    d.art = art;
    d.pos = xf.invert(wp);
    const double s = snapNow();
    if (s > 0.0) d.pos = Vec2(std::round(d.pos.x / s) * s, std::round(d.pos.y / s) * s);
    Vec2 q[4];
    sceneDecorCorners(d, d.pos, xf, q);
    for (int k = 0; k < 4; ++k) _renderer.drawLine(q[k], q[(k + 1) % 4], color, 2.0);
}

}  // namespace mech
