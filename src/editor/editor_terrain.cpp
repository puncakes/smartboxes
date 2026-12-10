// Terrain edit mode (vertex/obstacle/spawn/finish editing) and terrain generate/load/save.
#include "editor/editor.h"
#include "terrain/terrain_generator.h"
#include "render/tileset.h"
#include <iostream>
#include <cmath>
#include <algorithm>

namespace mech {

void Editor::restoreTerrainSnapshot(const std::string& json) {
    TerrainDesign t;
    if (!t.fromJson(json)) return;
    _terrain = std::move(t);
    _terrainHistory.replaceCurrent(_terrain.toJson());
    // Drop selections that no longer exist.
    if (_tsel == TerrainSel::Obstacle && (_tselA < 0 || _tselA >= (int)_terrain.obstacles.size()))
        terrainSelect(TerrainSel::None);
    if (_tsel == TerrainSel::Vertex && (_tselA < 0 || _tselA >= (int)_terrain.surfaces.size() || _tselB < 0 ||
                                        _tselB >= (int)_terrain.surfaces[_tselA].points.size()))
        terrainSelect(TerrainSel::None);
    if (_tsel == TerrainSel::Finish && !_terrain.hasFinish()) terrainSelect(TerrainSel::None);
}
void Editor::toggleTerrainEdit() {
    if (_simRunner.isRunning()) return;
    _terrainEdit = !_terrainEdit;
    terrainSelect(TerrainSel::None);
    _tdragging = false;
    if (_terrainEdit) {
        select(SelType::None, -1);
        _uiManager.showTerrainTab();
    } else
        _uiManager.showRobotTabIfTerrain();
    std::cout << (_terrainEdit ? "Terrain edit mode: drag vertices/obstacles/markers, Shift+click a surface to add a "
                                 "vertex, Del removes, Tab returns.\n"
                               : "Robot edit mode.\n");
}
void Editor::terrainHandEdited() {
    if (_terrain.generator.enabled) {
        _terrain.generator.enabled = false;
        _terrain.name += " (edited)";
    }
    _terrainFile.clear();
}
void Editor::addTerrainObstacle() {
    if (_simRunner.isRunning()) return;
    if (!_terrainEdit) toggleTerrainEdit();
    TerrainObstacle o;
    o.w = 0.4;
    o.h = 0.3;
    double g = _terrain.heightAt(_camX);
    if (g <= _terrain.killY) g = kLegacyGroundTop;
    o.pos = Vec2(_camX, g + o.h * 0.5 - 0.01);
    _terrain.obstacles.push_back(o);
    terrainHandEdited();
    terrainSelect(TerrainSel::Obstacle, (int)_terrain.obstacles.size() - 1);
}
void Editor::addTerrainFinish() {
    if (_simRunner.isRunning()) return;
    if (!_terrainEdit) toggleTerrainEdit();
    if (!_terrain.hasFinish()) {
        double mn, mx;
        _terrain.extentX(mn, mx);
        _terrain.finishX = std::max(_terrain.spawnX + 1.0, mx - 2.0);
        terrainHandEdited();
    }
    terrainSelect(TerrainSel::Finish);
}
static bool obstacleContains(const TerrainObstacle& o, Vec2 p) {
    Vec2 l = (p - o.pos).rotated(-o.angle);
    return std::fabs(l.x) <= o.w * 0.5 && std::fabs(l.y) <= o.h * 0.5;
}
void Editor::terrainMouseDown(Vec2 wp, int mods) {
    const double r = terrainPickRadius();
    _tdragging = false;
    // Markers
    {
        const double sy = _terrain.heightAt(_terrain.spawnX);
        if ((wp - Vec2(_terrain.spawnX, sy)).length() < r * 2.0) {
            terrainSelect(TerrainSel::Spawn);
            _tdragging = true;
            _tdragOffset = Vec2(wp.x - _terrain.spawnX, 0);
            return;
        }
        if (_terrain.hasFinish()) {
            const double fy = _terrain.heightAt(_terrain.finishX);
            if (std::fabs(wp.x - _terrain.finishX) < r && wp.y > fy - r && wp.y < fy + 2.0) {
                terrainSelect(TerrainSel::Finish);
                _tdragging = true;
                _tdragOffset = Vec2(wp.x - _terrain.finishX, 0);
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
        terrainSelect(TerrainSel::Vertex, bs, bv);
        _tdragging = true;
        _tdragOffset = wp - _terrain.surfaces[bs].points[bv];
        return;
    }
    // Obstacles (topmost = last)
    for (int i = (int)_terrain.obstacles.size() - 1; i >= 0; --i) {
        if (obstacleContains(_terrain.obstacles[i], wp)) {
            terrainSelect(TerrainSel::Obstacle, i);
            _tdragging = true;
            _tdragOffset = wp - _terrain.obstacles[i].pos;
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
                    terrainHandEdited();
                    terrainSelect(TerrainSel::Vertex, s, i + 1);
                    _tdragging = true;
                    _tdragOffset = wp - q;
                    return;
                }
            }
        }
    }
    terrainSelect(TerrainSel::None);
}
void Editor::terrainMouseDrag(Vec2 wp) {
    if (!_tdragging) return;
    Vec2 p = wp - _tdragOffset;
    switch (_tsel) {
        case TerrainSel::Spawn: _terrain.spawnX = p.x; break;
        case TerrainSel::Finish:
            _terrain.finishX = p.x;
            terrainHandEdited();
            break;
        case TerrainSel::Obstacle:
            if (_tselA >= 0 && _tselA < (int)_terrain.obstacles.size()) {
                _terrain.obstacles[_tselA].pos = p;
                terrainHandEdited();
            }
            break;
        case TerrainSel::Vertex:
            if (_tselA >= 0 && _tselA < (int)_terrain.surfaces.size()) {
                auto& pts = _terrain.surfaces[_tselA].points;
                if (_tselB >= 0 && _tselB < (int)pts.size()) {
                    // Keep x non-decreasing along the surface (equal x = vertical cliff).
                    double lo = _tselB > 0 ? pts[_tselB - 1].x : -1e9;
                    double hi = _tselB + 1 < (int)pts.size() ? pts[_tselB + 1].x : 1e9;
                    pts[_tselB] = Vec2(std::clamp(p.x, lo, hi), p.y);
                    terrainHandEdited();
                }
            }
            break;
        default: break;
    }
}
void Editor::terrainDeleteSelected() {
    switch (_tsel) {
        case TerrainSel::Obstacle:
            if (_tselA >= 0 && _tselA < (int)_terrain.obstacles.size()) {
                _terrain.obstacles.erase(_terrain.obstacles.begin() + _tselA);
                terrainHandEdited();
            }
            break;
        case TerrainSel::Vertex:
            if (_tselA >= 0 && _tselA < (int)_terrain.surfaces.size()) {
                auto& pts = _terrain.surfaces[_tselA].points;
                if (pts.size() > 2 && _tselB >= 0 && _tselB < (int)pts.size())
                    pts.erase(pts.begin() + _tselB);
                else if (_terrain.surfaces.size() > 1)
                    _terrain.surfaces.erase(_terrain.surfaces.begin() + _tselA);
                terrainHandEdited();
            }
            break;
        case TerrainSel::Finish:
            _terrain.finishX = NAN;
            terrainHandEdited();
            break;
        default: return;
    }
    terrainSelect(TerrainSel::None);
}
void Editor::applyEditForTerrain(const std::string& f, double d) {
    if (f == "tSpawnX") {
        _terrain.spawnX = d;
        return;
    }
    if (f == "tFinishX") {
        _terrain.finishX = d;
        terrainHandEdited();
        return;
    }
    if (f == "tKillY") {
        _terrain.killY = d;
        return;
    }
    if (_tsel == TerrainSel::Obstacle && _tselA >= 0 && _tselA < (int)_terrain.obstacles.size()) {
        auto& o = _terrain.obstacles[_tselA];
        if (f == "tObsX")
            o.pos.x = d;
        else if (f == "tObsY")
            o.pos.y = d;
        else if (f == "tObsW")
            o.w = std::clamp(d, 0.02, 50.0);
        else if (f == "tObsH")
            o.h = std::clamp(d, 0.02, 50.0);
        else if (f == "tObsAngle")
            o.angle = d * M_PI / 180.0;
        else if (f == "tObsFriction")
            o.friction = std::clamp(d, 0.0, 2.0);
        terrainHandEdited();
    } else if (_tsel == TerrainSel::Vertex && _tselA >= 0 && _tselA < (int)_terrain.surfaces.size()) {
        auto& s = _terrain.surfaces[_tselA];
        if (_tselB < 0 || _tselB >= (int)s.points.size()) return;
        if (f == "tVertX") {
            double lo = _tselB > 0 ? s.points[_tselB - 1].x : -1e9;
            double hi = _tselB + 1 < (int)s.points.size() ? s.points[_tselB + 1].x : 1e9;
            s.points[_tselB].x = std::clamp(d, lo, hi);
        } else if (f == "tVertY")
            s.points[_tselB].y = d;
        else if (f == "tSurfFriction")
            s.friction = std::clamp(d, 0.0, 2.0);
        terrainHandEdited();
    }
}
void Editor::drawTerrainEditOverlay() {
    const double r = terrainPickRadius() * 0.5;
    for (int s = 0; s < (int)_terrain.surfaces.size(); ++s)
        for (int v = 0; v < (int)_terrain.surfaces[s].points.size(); ++v) {
            bool sel = _tsel == TerrainSel::Vertex && _tselA == s && _tselB == v;
            const Vec2& p = _terrain.surfaces[s].points[v];
            _renderer.drawBox(p, 0.0, r * 2.4, r * 2.4, Color{0.07, 0.08, 0.10, 1.0});
            _renderer.drawBoxOutline(p, 0.0, r * 2.4, r * 2.4,
                                     Color{sel ? 1.0 : 0.3, sel ? 0.85 : 0.85, sel ? 0.2 : 0.95, 1.0}, sel ? 2.5 : 1.5);
        }
    for (int i = 0; i < (int)_terrain.obstacles.size(); ++i) {
        const auto& o = _terrain.obstacles[i];
        bool sel = _tsel == TerrainSel::Obstacle && _tselA == i;
        _renderer.drawBoxOutline(o.pos, o.angle, o.w, o.h,
                                 Color{sel ? 1.0 : 0.7, sel ? 0.85 : 0.75, sel ? 0.2 : 0.85, 1.0}, sel ? 2.5 : 1.0);
    }
    const double sy = _terrain.heightAt(_terrain.spawnX);
    if (_tsel == TerrainSel::Spawn)
        _renderer.drawCircleOutline(Vec2(_terrain.spawnX, sy), r * 4.0, Color{1.0, 0.85, 0.2, 1.0}, 2.0);
    if (_terrain.hasFinish() && _tsel == TerrainSel::Finish) {
        const double fy = _terrain.heightAt(_terrain.finishX);
        _renderer.drawBoxOutline(Vec2(_terrain.finishX, fy + 1.0), 0.0, 0.2, 2.0, Color{1.0, 0.85, 0.2, 1.0}, 2.0);
    }
}

void Editor::terrainChanged() {
    _slotTerrainCache.clear();  // slots flipping the design's terrain derive from it
    std::cout << "Terrain: " << _terrain.name;
    if (_terrain.generator.enabled)
        std::cout << " (seed " << _terrain.generator.seed << ", difficulty " << _terrain.generator.difficulty
                  << ", length " << _terrain.generator.length << " m)";
    if (_simRunner.isRunning()) std::cout << " - applies from the next run";
    std::cout << "\n";
}
void Editor::setTerrainType(TerrainGenType type) {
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
    _terrainFile.clear();
    terrainChanged();
}
void Editor::newTerrainSeed() {
    if (!_terrain.generator.enabled) return;
    GeneratorParams gp = _terrain.generator;
    gp.seed = gp.seed + 1;
    const std::string tileset = _terrain.tileset;
    _terrain = generateTerrain(gp);
    _terrain.tileset = tileset;
    terrainChanged();
}
void Editor::adjustTerrainDifficulty(double delta) {
    if (!_terrain.generator.enabled) return;
    GeneratorParams gp = _terrain.generator;
    gp.difficulty = std::clamp(std::round((gp.difficulty + delta) * 100.0) / 100.0, 0.0, 1.0);
    const std::string tileset = _terrain.tileset;
    _terrain = generateTerrain(gp);
    _terrain.tileset = tileset;
    terrainChanged();
}
void Editor::cycleTerrainTileset() {
    const auto& names = tilesetNames();
    auto it = std::find(names.begin(), names.end(), _terrain.tileset);
    _terrain.tileset = (it == names.end() || it + 1 == names.end()) ? names.front() : *(it + 1);
    std::cout << "Terrain tileset: " << (_terrain.tileset.empty() ? "none (flat colour)" : _terrain.tileset) << "\n";
}
void Editor::saveTerrain(const std::string& filename) {
    std::string err;
    if (_terrain.saveToFile(filename, &err)) {
        _terrainFile = filename;
        std::cout << "Saved terrain to " << filename << "\n";
    } else
        std::cerr << "Failed to save terrain: " << err << "\n";
}
void Editor::loadTerrain(const std::string& filename) {
    TerrainDesign t;
    std::string err;
    if (!t.loadFromFile(filename, &err)) {
        std::cerr << "Failed to load terrain: " << err << "\n";
        return;
    }
    _terrain = std::move(t);
    _terrainFile = filename;
    _uiManager.setDialogPath(FileDialogPurpose::Terrain, filename);
    terrainChanged();
}

}  // namespace mech
