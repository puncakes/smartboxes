// Terrain edit mode (vertex/obstacle/spawn/finish editing) and terrain generate/load/save.
#include "editor/terrain/terrain_editor.h"
#include "editor/editor.h"
#include "editor/commands/property_fields.h"
#include "terrain/terrain_generator.h"
#include "render/tileset.h"
#include <iostream>
#include <cmath>
#include <algorithm>

namespace mech {

void TerrainEditor::restoreSnapshot(const std::string& json) {
    TerrainDesign t;
    if (!t.fromJson(json)) return;
    _terrain = std::move(t);
    _history.replaceCurrent(_terrain.toJson());
    // Drop selections that no longer exist.
    if (_selType == Sel::Obstacle && (_selA < 0 || _selA >= (int)_terrain.obstacles.size())) selectItem(Sel::None);
    if (_selType == Sel::Vertex && (_selA < 0 || _selA >= (int)_terrain.surfaces.size() || _selB < 0 ||
                                    _selB >= (int)_terrain.surfaces[_selA].points.size()))
        selectItem(Sel::None);
    if (_selType == Sel::Finish && !_terrain.hasFinish()) selectItem(Sel::None);
}
void TerrainEditor::toggleEditMode() {
    if (_simRunner.isRunning()) return;
    _editMode = !_editMode;
    selectItem(Sel::None);
    _dragging = false;
    if (_editMode) {
        _ed.select(SelType::None, -1);
        _uiManager.showTerrainTab();
    } else
        _uiManager.showRobotTabIfTerrain();
    std::cout << (_editMode ? "Terrain edit mode: drag vertices/obstacles/markers, Shift+click a surface to add a "
                              "vertex, Del removes, Tab returns.\n"
                            : "Robot edit mode.\n");
}
void TerrainEditor::handEdited() {
    if (_terrain.generator.enabled) {
        _terrain.generator.enabled = false;
        _terrain.name += " (edited)";
    }
    _file.clear();
}
void TerrainEditor::addObstacle() {
    if (_simRunner.isRunning()) return;
    if (!_editMode) toggleEditMode();
    TerrainObstacle o;
    o.w = 0.4;
    o.h = 0.3;
    double g = _terrain.heightAt(_cam.x);
    if (g <= _terrain.killY) g = kLegacyGroundTop;
    o.pos = Vec2(_cam.x, g + o.h * 0.5 - 0.01);
    _terrain.obstacles.push_back(o);
    handEdited();
    selectItem(Sel::Obstacle, (int)_terrain.obstacles.size() - 1);
}
void TerrainEditor::addFinish() {
    if (_simRunner.isRunning()) return;
    if (!_editMode) toggleEditMode();
    if (!_terrain.hasFinish()) {
        double mn, mx;
        _terrain.extentX(mn, mx);
        _terrain.finishX = std::max(_terrain.spawnX + 1.0, mx - 2.0);
        handEdited();
    }
    selectItem(Sel::Finish);
}
static bool obstacleContains(const TerrainObstacle& o, Vec2 p) {
    Vec2 l = (p - o.pos).rotated(-o.angle);
    return std::fabs(l.x) <= o.w * 0.5 && std::fabs(l.y) <= o.h * 0.5;
}
void TerrainEditor::mouseDown(Vec2 wp, int mods) {
    const double r = pickRadius();
    _dragging = false;
    // Markers
    {
        const double sy = _terrain.heightAt(_terrain.spawnX);
        if ((wp - Vec2(_terrain.spawnX, sy)).length() < r * 2.0) {
            selectItem(Sel::Spawn);
            _dragging = true;
            _dragOffset = Vec2(wp.x - _terrain.spawnX, 0);
            return;
        }
        if (_terrain.hasFinish()) {
            const double fy = _terrain.heightAt(_terrain.finishX);
            if (std::fabs(wp.x - _terrain.finishX) < r && wp.y > fy - r && wp.y < fy + 2.0) {
                selectItem(Sel::Finish);
                _dragging = true;
                _dragOffset = Vec2(wp.x - _terrain.finishX, 0);
                return;
            }
        }
    }
    // Vertices (closest within radius)
    int bs = -1, bv = -1;
    double bd = r;
    for (int s = 0; s < (int)_terrain.surfaces.size(); ++s)
        for (int v = 0; v < (int)_terrain.surfaces[s].points.size(); ++v) {
            double d = (_terrain.surfaces[s].points[v] - wp).length();
            if (d < bd) {
                bd = d;
                bs = s;
                bv = v;
            }
        }
    if (bs != -1) {
        selectItem(Sel::Vertex, bs, bv);
        _dragging = true;
        _dragOffset = wp - _terrain.surfaces[bs].points[bv];
        return;
    }
    // Obstacles (topmost = last)
    for (int i = (int)_terrain.obstacles.size() - 1; i >= 0; --i) {
        if (obstacleContains(_terrain.obstacles[i], wp)) {
            selectItem(Sel::Obstacle, i);
            _dragging = true;
            _dragOffset = wp - _terrain.obstacles[i].pos;
            return;
        }
    }
    // Shift+click near a segment inserts a vertex.
    if (mods & GLFW_MOD_SHIFT) {
        for (int s = 0; s < (int)_terrain.surfaces.size(); ++s) {
            auto& pts = _terrain.surfaces[s].points;
            for (int i = 0; i + 1 < (int)pts.size(); ++i) {
                Vec2 a = pts[i], b = pts[i + 1], ab = b - a;
                double len2 = ab.lengthSq();
                if (len2 < 1e-12) continue;
                double t = std::clamp(Vec2::dot(wp - a, ab) / len2, 0.0, 1.0);
                Vec2 q = a + ab * t;
                if ((q - wp).length() < r * 1.5 && t > 0.02 && t < 0.98) {
                    pts.insert(pts.begin() + i + 1, q);
                    handEdited();
                    selectItem(Sel::Vertex, s, i + 1);
                    _dragging = true;
                    _dragOffset = wp - q;
                    return;
                }
            }
        }
    }
    selectItem(Sel::None);
}
void TerrainEditor::mouseDrag(Vec2 wp) {
    if (!_dragging) return;
    Vec2 p = wp - _dragOffset;
    switch (_selType) {
        case Sel::Spawn: _terrain.spawnX = p.x; break;
        case Sel::Finish:
            _terrain.finishX = p.x;
            handEdited();
            break;
        case Sel::Obstacle:
            if (_selA >= 0 && _selA < (int)_terrain.obstacles.size()) {
                _terrain.obstacles[_selA].pos = p;
                handEdited();
            }
            break;
        case Sel::Vertex:
            if (_selA >= 0 && _selA < (int)_terrain.surfaces.size()) {
                auto& pts = _terrain.surfaces[_selA].points;
                if (_selB >= 0 && _selB < (int)pts.size()) {
                    // Keep x non-decreasing along the surface (equal x = vertical cliff).
                    double lo = _selB > 0 ? pts[_selB - 1].x : -1e9;
                    double hi = _selB + 1 < (int)pts.size() ? pts[_selB + 1].x : 1e9;
                    pts[_selB] = Vec2(std::clamp(p.x, lo, hi), p.y);
                    handEdited();
                }
            }
            break;
        default: break;
    }
}
void TerrainEditor::deleteSelected() {
    switch (_selType) {
        case Sel::Obstacle:
            if (_selA >= 0 && _selA < (int)_terrain.obstacles.size()) {
                _terrain.obstacles.erase(_terrain.obstacles.begin() + _selA);
                handEdited();
            }
            break;
        case Sel::Vertex:
            if (_selA >= 0 && _selA < (int)_terrain.surfaces.size()) {
                auto& pts = _terrain.surfaces[_selA].points;
                if (pts.size() > 2 && _selB >= 0 && _selB < (int)pts.size())
                    pts.erase(pts.begin() + _selB);
                else if (_terrain.surfaces.size() > 1)
                    _terrain.surfaces.erase(_terrain.surfaces.begin() + _selA);
                handEdited();
            }
            break;
        case Sel::Finish:
            _terrain.finishX = NAN;
            handEdited();
            break;
        default: return;
    }
    selectItem(Sel::None);
}
// Terrain tab number fields: spawn / finish / kill line, and the selected obstacle or vertex.
void TerrainEditor::applyFieldEdit(const std::string& f, double d) {
    if (setField(_terrain, f, d)) {
        if (f == "tFinishX") handEdited();
        return;
    }
    if (_selType == Sel::Obstacle && _selA >= 0 && _selA < (int)_terrain.obstacles.size()) {
        setField(_terrain.obstacles[_selA], f, d);
        handEdited();
    } else if (_selType == Sel::Vertex && _selA >= 0 && _selA < (int)_terrain.surfaces.size()) {
        auto& s = _terrain.surfaces[_selA];
        if (_selB < 0 || _selB >= (int)s.points.size()) return;
        if (f == "tVertX") {
            // A vertex stays between its neighbours.
            double lo = _selB > 0 ? s.points[_selB - 1].x : -1e9;
            double hi = _selB + 1 < (int)s.points.size() ? s.points[_selB + 1].x : 1e9;
            s.points[_selB].x = std::clamp(d, lo, hi);
        } else if (f == "tVertY")
            s.points[_selB].y = d;
        else
            setField(s, f, d);
        handEdited();
    }
}

// Generator fields (seed, difficulty, length) regenerate the terrain. True if `f` is one of them.
bool TerrainEditor::applyGeneratorField(const std::string& f, double d) {
    if (!fieldTable<GeneratorParams>().find(f)) return false;
    if (!_terrain.generator.enabled) return true;
    GeneratorParams gp = _terrain.generator;
    setField(gp, f, d);
    _terrain = generateTerrain(gp);
    changed();
    return true;
}
void TerrainEditor::drawOverlay() {
    const double r = pickRadius() * 0.5;
    for (int s = 0; s < (int)_terrain.surfaces.size(); ++s)
        for (int v = 0; v < (int)_terrain.surfaces[s].points.size(); ++v) {
            bool sel = _selType == Sel::Vertex && _selA == s && _selB == v;
            const Vec2& p = _terrain.surfaces[s].points[v];
            _renderer.drawBox(p, 0.0, r * 2.4, r * 2.4, Color{0.07, 0.08, 0.10, 1.0});
            _renderer.drawBoxOutline(p, 0.0, r * 2.4, r * 2.4,
                                     Color{sel ? 1.0 : 0.3, sel ? 0.85 : 0.85, sel ? 0.2 : 0.95, 1.0}, sel ? 2.5 : 1.5);
        }
    for (int i = 0; i < (int)_terrain.obstacles.size(); ++i) {
        const auto& o = _terrain.obstacles[i];
        bool sel = _selType == Sel::Obstacle && _selA == i;
        _renderer.drawBoxOutline(o.pos, o.angle, o.w, o.h,
                                 Color{sel ? 1.0 : 0.7, sel ? 0.85 : 0.75, sel ? 0.2 : 0.85, 1.0}, sel ? 2.5 : 1.0);
    }
    const double sy = _terrain.heightAt(_terrain.spawnX);
    if (_selType == Sel::Spawn)
        _renderer.drawCircleOutline(Vec2(_terrain.spawnX, sy), r * 4.0, Color{1.0, 0.85, 0.2, 1.0}, 2.0);
    if (_terrain.hasFinish() && _selType == Sel::Finish) {
        const double fy = _terrain.heightAt(_terrain.finishX);
        _renderer.drawBoxOutline(Vec2(_terrain.finishX, fy + 1.0), 0.0, 0.2, 2.0, Color{1.0, 0.85, 0.2, 1.0}, 2.0);
    }
}

void TerrainEditor::set(const TerrainDesign& t, const std::string& filename) {
    _terrain = t;
    _file = filename;
    _history.reset(_terrain.toJson());
    if (!filename.empty()) _uiManager.setDialogPath(FileDialogPurpose::Terrain, filename);
}

double TerrainEditor::pickRadius() const {
    return std::max(0.06, _cam.halfH * 0.02);
}

void TerrainEditor::changed() {
    _ed.slots().terrainChanged();
    std::cout << "Terrain: " << _terrain.name;
    if (_terrain.generator.enabled)
        std::cout << " (seed " << _terrain.generator.seed << ", difficulty " << _terrain.generator.difficulty
                  << ", length " << _terrain.generator.length << " m)";
    if (_simRunner.isRunning()) std::cout << " - applies from the next run";
    std::cout << "\n";
}
void TerrainEditor::setType(TerrainGenType type) {
    const std::string tileset = _terrain.tileset;  // look survives switching generators
    GeneratorParams gp = _terrain.generator;
    if (type == TerrainGenType::Flat) {
        _terrain = TerrainDesign::flatDefault();
        gp.enabled = false;
        _terrain.generator = gp;  // remember params for switching back
    } else {
        gp.type = type;
        gp.enabled = true;
        _terrain = generateTerrain(gp);
    }
    _terrain.tileset = tileset;
    _file.clear();
    changed();
}
void TerrainEditor::newSeed() {
    if (!_terrain.generator.enabled) return;
    GeneratorParams gp = _terrain.generator;
    gp.seed = gp.seed + 1;
    const std::string tileset = _terrain.tileset;
    _terrain = generateTerrain(gp);
    _terrain.tileset = tileset;
    changed();
}
void TerrainEditor::adjustDifficulty(double delta) {
    if (!_terrain.generator.enabled) return;
    GeneratorParams gp = _terrain.generator;
    gp.difficulty = std::clamp(std::round((gp.difficulty + delta) * 100.0) / 100.0, 0.0, 1.0);
    const std::string tileset = _terrain.tileset;
    _terrain = generateTerrain(gp);
    _terrain.tileset = tileset;
    changed();
}
void TerrainEditor::cycleTileset() {
    const auto& names = tilesetNames();
    auto it = std::find(names.begin(), names.end(), _terrain.tileset);
    _terrain.tileset = (it == names.end() || it + 1 == names.end()) ? names.front() : *(it + 1);
    std::cout << "Terrain tileset: " << (_terrain.tileset.empty() ? "none (flat colour)" : _terrain.tileset) << "\n";
}
void TerrainEditor::save(const std::string& filename) {
    std::string err;
    if (_terrain.saveToFile(filename, &err)) {
        _file = filename;
        std::cout << "Saved terrain to " << filename << "\n";
    } else
        std::cerr << "Failed to save terrain: " << err << "\n";
}
void TerrainEditor::load(const std::string& filename) {
    TerrainDesign t;
    std::string err;
    if (!t.loadFromFile(filename, &err)) {
        std::cerr << "Failed to load terrain: " << err << "\n";
        return;
    }
    _terrain = std::move(t);
    _file = filename;
    _uiManager.setDialogPath(FileDialogPurpose::Terrain, filename);
    changed();
}

}  // namespace mech
