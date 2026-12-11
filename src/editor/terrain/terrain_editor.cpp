// Terrain edit mode (vertex/obstacle/spawn/finish editing) and terrain generate/load/save.
#include "editor/terrain/terrain_editor.h"
#include "editor/editor.h"
#include "editor/commands/property_fields.h"
#include "terrain/terrain_generator.h"
#include "terrain/level_check.h"
#include "sim/simulation_runner.h"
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
    pruneSelection();
}
void TerrainEditor::toggleEditMode() {
    if (_simRunner.isRunning()) return;
    _editMode = !_editMode;
    _sels.clear();
    _gesture = Gesture::None;
    _place.clear();
    _draft.clear();
    if (_editMode) {
        _ed.select(SelType::None, -1);
        _uiManager.showTerrainTab();
    } else
        _uiManager.showRobotTabIfTerrain();
    std::cout << (_editMode ? "Terrain edit mode: pick elements in the Level Library (left), drag them and their "
                              "handles, Shift+click a surface to add a vertex, Del removes, Tab returns.\n"
                            : "Robot edit mode.\n");
}
void TerrainEditor::newLevel() {
    if (_simRunner.isRunning()) return;
    _terrain = TerrainDesign::flatDefault();
    _terrain.name = "New Level";
    _file.clear();
    _sels.clear();
    changed();
    if (!_editMode) toggleEditMode();
    _ed.showToast("New level: place elements from the Level Library, add an objective, playtest with F5");
}

void TerrainEditor::editLevel(const TerrainDesign& level) {
    if (_simRunner.isRunning()) return;
    _terrain = level;
    _file.clear();  // not the design's training course: it must not become its terrain link
    _sels.clear();
    changed();
    if (!_editMode) toggleEditMode();
    _ed.showToast("Editing '" + level.name + "' (Ctrl+Z brings back the terrain you had)");
}

// The better win of the same content stays: unaided before assisted before piloted, then the faster.
void TerrainEditor::noteWin(const AttemptResult& res) {
    if (!res.won() || _terrain.level.requiredCount() == 0) return;
    const auto rank = [](const std::string& help) { return help == "none" ? 0 : help == "assisted" ? 1 : 2; };
    const LevelProof now{levelContentHash(_terrain), std::round(res.time * 1000.0) / 1000.0, attemptHelpName(res.help)};
    const LevelProof& old = _terrain.level.proof;
    if (old.set() && old.hash == now.hash &&
        (rank(old.help) < rank(now.help) || (rank(old.help) == rank(now.help) && old.time <= now.time)))
        return;
    _terrain.level.proof = now;
    std::cout << "Level verified: " << now.hash << " time=" << now.time << " help=" << now.help << "\n";
    _ed.showToast("Verified: you won it, so it can be won. Save the level to keep that");
}

void TerrainEditor::handEdited() {
    if (_terrain.generator.enabled) {
        _terrain.generator.enabled = false;
        _terrain.name += " (edited)";
    }
    _file.clear();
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

// ---------------------------------------------------------------------------
// Level elements: zones, items, objectives
// ---------------------------------------------------------------------------

void TerrainEditor::cycleEnemyKind() {
    auto& enemies = _terrain.level.enemies;
    if (selType() != Sel::Enemy || selA() < 0 || selA() >= (int)enemies.size()) return;
    enemies[selA()].kind = (LevelEnemy::Kind)(((int)enemies[selA()].kind + 1) % kLevelEnemyKindCount);
    handEdited();
}

// Size and travel a prop of that kind starts with.
static void propDefaults(LevelProp& p, LevelProp::Kind kind) {
    p.kind = kind;
    switch (kind) {
        case LevelProp::Kind::Crate:
            p.w = p.h = 0.6;
            break;
        case LevelProp::Kind::Platform:
            p.w = 2.0;
            p.h = 0.25;
            p.travel = Vec2(3.0, 0.0);
            break;
        case LevelProp::Kind::Door:
            p.w = 0.3;
            p.h = 2.5;
            p.travel = Vec2(0.0, 2.6);
            break;
    }
}

// A new element of kind `what` (the Level Library's ids) with its defaults, centred on `pos` (its
// own coordinates). Whatever stands on the ground is lifted out of it, so a click on the ground
// puts it there. `ground`: the terrain whose surface counts (`into` may be a scratch design).
TerrainEditor::Ref TerrainEditor::createElement(TerrainDesign& into, const TerrainDesign& ground,
                                                const std::string& what, Vec2 pos) {
    // The bottom edge, `half` below the centre, may dip `sink` into the ground and no further.
    const auto rest = [&](double half, double sink) {
        const double g = ground.heightAt(pos.x);
        if (g > ground.killY && pos.y - half < g - sink) pos.y = g + half - sink;
    };
    LevelData& lv = into.level;
    if (what == "obstacle") {
        TerrainObstacle o;
        o.w = 0.4;
        o.h = 0.3;
        rest(o.h * 0.5, 0.01);
        o.pos = pos;
        into.obstacles.push_back(o);
        return Ref{Sel::Obstacle, (int)into.obstacles.size() - 1};
    }
    if (what == "finish") {
        into.finishX = pos.x;
        return Ref{Sel::Finish};
    }
    if (what.rfind("zone_", 0) == 0) {
        LevelZone z;
        z.id = lv.nextZoneId();
        z.kind = what == "zone_hazard"       ? LevelZone::Kind::Hazard
                 : what == "zone_checkpoint" ? LevelZone::Kind::Checkpoint
                 : what == "zone_switch"     ? LevelZone::Kind::Switch
                                             : LevelZone::Kind::Goal;
        z.w = 2.0;
        z.h = z.kind == LevelZone::Kind::Hazard ? 1.0 : 2.5;
        rest(z.h * 0.5, 0.0);
        z.pos = pos;
        lv.zones.push_back(z);
        return Ref{Sel::Zone, (int)lv.zones.size() - 1};
    }
    if (what == "item") {
        LevelItem it;
        it.id = lv.nextItemId();
        rest(it.radius, 0.0);
        it.pos = pos;
        lv.items.push_back(it);
        return Ref{Sel::Item, (int)lv.items.size() - 1};
    }
    if (what.rfind("enemy_", 0) == 0) {
        LevelEnemy e;
        e.id = lv.nextEnemyId();
        e.kind = what == "enemy_turret"  ? LevelEnemy::Kind::Turret
                 : what == "enemy_drone" ? LevelEnemy::Kind::Drone
                                         : LevelEnemy::Kind::Target;
        rest(e.radius, 0.0);
        e.pos = pos;
        lv.enemies.push_back(e);
        return Ref{Sel::Enemy, (int)lv.enemies.size() - 1};
    }
    if (what == "crate" || what == "platform" || what == "door") {
        LevelProp p;
        p.id = lv.nextPropId();
        propDefaults(p, what == "platform" ? LevelProp::Kind::Platform
                        : what == "door"   ? LevelProp::Kind::Door
                                           : LevelProp::Kind::Crate);
        if (p.kind != LevelProp::Kind::Platform) rest(p.h * 0.5, 0.0);
        p.pos = pos;
        // A door starts on the first switch zone there is.
        if (p.kind == LevelProp::Kind::Door)
            for (const LevelZone& z : lv.zones)
                if (z.kind == LevelZone::Kind::Switch) {
                    p.zoneId = z.id;
                    break;
                }
        lv.props.push_back(p);
        return Ref{Sel::Prop, (int)lv.props.size() - 1};
    }
    return Ref{};
}

// Menu / Terrain tab "Add ...": the element appears at the middle of the view, its centre `above`
// the ground there (0 = standing on it).
void TerrainEditor::addAtCamera(const std::string& what, double above) {
    if (_simRunner.isRunning()) return;
    if (!_editMode) toggleEditMode();
    double g = _terrain.heightAt(_cam.x);
    if (g <= _terrain.killY) g = kLegacyGroundTop;
    const Ref r = createElement(_terrain, _terrain, what, Vec2(_cam.x, g + above));
    if (r.type == Sel::None) return;
    handEdited();
    _sels.assign(1, r);
}

void TerrainEditor::addObstacle() {
    addAtCamera("obstacle", 0.0);
}

void TerrainEditor::addZone(LevelZone::Kind kind) {
    addAtCamera(kind == LevelZone::Kind::Hazard       ? "zone_hazard"
                : kind == LevelZone::Kind::Checkpoint ? "zone_checkpoint"
                : kind == LevelZone::Kind::Switch     ? "zone_switch"
                                                      : "zone_goal",
                0.0);
}

void TerrainEditor::addItem() {
    addAtCamera("item", 0.5);
}

// Targets and turrets stand near the ground, drones fly above it.
void TerrainEditor::addEnemy(LevelEnemy::Kind kind) {
    if (kind == LevelEnemy::Kind::Drone) return addAtCamera("enemy_drone", 2.5);
    if (kind == LevelEnemy::Kind::Turret) return addAtCamera("enemy_turret", 0.5);
    addAtCamera("enemy_target", 1.0);
}

// Crates and doors stand on the ground, a platform starts a step above it.
void TerrainEditor::addProp(LevelProp::Kind kind) {
    if (kind == LevelProp::Kind::Platform) return addAtCamera("platform", 1.125);
    addAtCamera(kind == LevelProp::Kind::Door ? "door" : "crate", 0.0);
}

void TerrainEditor::cyclePropKind() {
    auto& props = _terrain.level.props;
    if (selType() != Sel::Prop || selA() < 0 || selA() >= (int)props.size()) return;
    LevelProp& p = props[selA()];
    const double foot = p.pos.y - p.h * 0.5;  // keep it standing where it stood
    propDefaults(p, (LevelProp::Kind)(((int)p.kind + 1) % kLevelPropKindCount));
    p.pos.y = foot + p.h * 0.5;
    handEdited();
}

void TerrainEditor::cyclePropZone() {
    auto& props = _terrain.level.props;
    if (selType() != Sel::Prop || selA() < 0 || selA() >= (int)props.size()) return;
    LevelProp& p = props[selA()];
    // The next switch zone in list order; after the last one, none.
    const auto& zones = _terrain.level.zones;
    size_t from = 0;
    for (size_t i = 0; i < zones.size(); ++i)
        if (zones[i].id == p.zoneId) from = i + 1;
    int next = 0;
    for (size_t i = from; i < zones.size() && next == 0; ++i)
        if (zones[i].kind == LevelZone::Kind::Switch) next = zones[i].id;
    if (next == 0 && p.zoneId == 0) return _ed.showToast("Add a switch zone first (Terrain > Add Switch Zone)");
    p.zoneId = next;
    handEdited();
}

void TerrainEditor::togglePropLatch() {
    auto& props = _terrain.level.props;
    if (selType() != Sel::Prop || selA() < 0 || selA() >= (int)props.size()) return;
    props[selA()].latch = !props[selA()].latch;
    handEdited();
}

void TerrainEditor::cycleZoneKind() {
    auto& zones = _terrain.level.zones;
    if (selType() != Sel::Zone || selA() < 0 || selA() >= (int)zones.size()) return;
    zones[selA()].kind = (LevelZone::Kind)(((int)zones[selA()].kind + 1) % kLevelZoneKindCount);
    handEdited();
}

LevelObjective* TerrainEditor::objectiveAt(int index) {
    auto& obs = _terrain.level.objectives;
    return index >= 0 && index < (int)obs.size() ? &obs[index] : nullptr;
}

// First zone a robot can be sent to (not a hazard); with `unused`, one no objective names yet.
static const LevelZone* firstTargetZone(const LevelData& lv, bool unused) {
    for (const LevelZone& z : lv.zones) {
        if (z.kind == LevelZone::Kind::Hazard) continue;
        const bool taken = std::any_of(lv.objectives.begin(), lv.objectives.end(), [&](const LevelObjective& o) {
            return o.usesZone() && o.zoneId == z.id;
        });
        if (!unused || !taken) return &z;
    }
    return nullptr;
}

void TerrainEditor::addObjective() {
    if (_simRunner.isRunning()) return;
    LevelData& lv = _terrain.level;
    LevelObjective o;
    const bool collects = std::any_of(lv.objectives.begin(), lv.objectives.end(), [](const LevelObjective& x) {
        return x.type == LevelObjective::Type::CollectItems;
    });
    const bool destroys = std::any_of(lv.objectives.begin(), lv.objectives.end(), [](const LevelObjective& x) {
        return x.type == LevelObjective::Type::DestroyEnemies;
    });
    const bool delivers = std::any_of(lv.objectives.begin(), lv.objectives.end(), [](const LevelObjective& x) {
        return x.type == LevelObjective::Type::Deliver;
    });
    const LevelZone* drop = firstTargetZone(lv, true);
    if (lv.crateCount() > 0 && !delivers && drop) {
        o.type = LevelObjective::Type::Deliver;
        o.zoneId = drop->id;
    } else if (!lv.items.empty() && !collects) {
        o.type = LevelObjective::Type::CollectItems;
    } else if (!lv.enemies.empty() && !destroys) {
        o.type = LevelObjective::Type::DestroyEnemies;
    } else if (const LevelZone* z = firstTargetZone(lv, true)) {
        o.type = LevelObjective::Type::ReachZone;
        o.zoneId = z->id;
    } else {
        o.type = LevelObjective::Type::Survive;
    }
    lv.objectives.push_back(o);
    handEdited();
}

void TerrainEditor::cycleObjectiveType(int index) {
    LevelObjective* o = objectiveAt(index);
    if (!o) return;
    o->type = (LevelObjective::Type)(((int)o->type + 1) % kLevelObjectiveTypeCount);
    if (o->usesZone() && !_terrain.level.findZone(o->zoneId))
        if (const LevelZone* z = firstTargetZone(_terrain.level, false)) o->zoneId = z->id;
    handEdited();
}

void TerrainEditor::cycleObjectiveZone(int index) {
    LevelObjective* o = objectiveAt(index);
    const auto& zones = _terrain.level.zones;
    if (!o || !o->usesZone()) return;
    // Next zone a robot can be sent to, in list order.
    int at = -1;
    for (size_t i = 0; i < zones.size(); ++i)
        if (zones[i].id == o->zoneId) at = (int)i;
    for (size_t k = 1; k <= zones.size(); ++k) {
        const LevelZone& z = zones[(at + k) % zones.size()];
        if (z.kind == LevelZone::Kind::Hazard) continue;
        o->zoneId = z.id;
        handEdited();
        return;
    }
    _ed.showToast("Add a goal or checkpoint zone first");
}

void TerrainEditor::toggleObjectiveOptional(int index) {
    if (LevelObjective* o = objectiveAt(index)) {
        o->optional = !o->optional;
        handEdited();
    }
}

void TerrainEditor::removeObjective(int index) {
    if (!objectiveAt(index)) return;
    _terrain.level.objectives.erase(_terrain.level.objectives.begin() + index);
    handEdited();
}

void TerrainEditor::moveObjectiveUp(int index) {
    auto& obs = _terrain.level.objectives;
    if (index < 1 || index >= (int)obs.size()) return;
    std::swap(obs[index - 1], obs[index]);
    handEdited();
}

void TerrainEditor::toggleSequential() {
    _terrain.level.sequential = !_terrain.level.sequential;
    handEdited();
}

void TerrainEditor::toggleAttemptOnly() {
    _terrain.level.attemptOnly = !_terrain.level.attemptOnly;
    handEdited();
}

void TerrainEditor::setLevelText(const std::string& field, const std::string& value) {
    if (field == "tLevelName") {
        if (value.empty() || value == _terrain.name) return;
        _terrain.name = value;
    } else {
        if (value == _terrain.level.brief) return;
        _terrain.level.brief = value;
    }
    handEdited();
}

void TerrainEditor::cycleControl() {
    _terrain.level.control = (LevelControl)(((int)_terrain.level.control + 1) % kLevelControlCount);
    handEdited();
}

void TerrainEditor::toggleGeneratorGoal() {
    if (!_terrain.generator.enabled) return;
    GeneratorParams gp = _terrain.generator;
    gp.goalZone = !gp.goalZone;
    const std::string tileset = _terrain.tileset;
    _terrain = generateTerrain(gp);
    _terrain.tileset = tileset;
    selectItem(Sel::None);
    changed();
}

void TerrainEditor::debugSelectLevel(char what, int index) {
    if (!_editMode) toggleEditMode();
    const LevelData& lv = _terrain.level;
    const int n = what == 'z'   ? (int)lv.zones.size()
                  : what == 'i' ? (int)lv.items.size()
                  : what == 'p' ? (int)lv.props.size()
                                : (int)lv.enemies.size();
    if (index >= 0 && index < n)
        selectItem(what == 'z' ? Sel::Zone : what == 'i' ? Sel::Item : what == 'p' ? Sel::Prop : Sel::Enemy, index);
}

// Terrain tab fields of the level: tLevelTime, the selected zone / item (tZone*, tItem*) and the
// objective rows ("tObjCount:<index>", "tObjSeconds:<index>"). True if `f` is one of them.
bool TerrainEditor::applyLevelFieldEdit(const std::string& f, double d) {
    LevelData& lv = _terrain.level;
    if (setField(lv, f, d)) {
        handEdited();
        return true;
    }
    if (f.rfind("tZone", 0) == 0) {
        if (selType() == Sel::Zone && selA() >= 0 && selA() < (int)lv.zones.size() && setField(lv.zones[selA()], f, d))
            handEdited();
        return true;
    }
    if (f.rfind("tItem", 0) == 0) {
        if (selType() == Sel::Item && selA() >= 0 && selA() < (int)lv.items.size() && setField(lv.items[selA()], f, d))
            handEdited();
        return true;
    }
    if (f.rfind("tEnemy", 0) == 0) {
        if (selType() == Sel::Enemy && selA() >= 0 && selA() < (int)lv.enemies.size() && setField(lv.enemies[selA()], f, d))
            handEdited();
        return true;
    }
    if (f.rfind("tProp", 0) == 0) {
        if (selType() == Sel::Prop && selA() >= 0 && selA() < (int)lv.props.size() && setField(lv.props[selA()], f, d))
            handEdited();
        return true;
    }
    if (f.rfind("tObj", 0) == 0) {
        const size_t colon = f.find(':');
        LevelObjective* o = colon == std::string::npos ? nullptr : objectiveAt(std::atoi(f.c_str() + colon + 1));
        if (!o) return true;
        const std::string name = f.substr(0, colon);
        if (name == "tObjCount")
            o->count = (int)std::clamp(std::round(d), 0.0, 999.0);
        else if (name == "tObjSeconds")
            o->seconds = std::clamp(d, 0.0, 3600.0);
        handEdited();
        return true;
    }
    return false;
}

// Terrain tab number fields: spawn / finish / kill line, and the selected obstacle or vertex.
void TerrainEditor::applyFieldEdit(const std::string& f, double d) {
    if (applyLevelFieldEdit(f, d)) return;
    if (setField(_terrain, f, d)) {
        if (f == "tFinishX") handEdited();
        return;
    }
    if (selType() == Sel::Obstacle && selA() >= 0 && selA() < (int)_terrain.obstacles.size()) {
        setField(_terrain.obstacles[selA()], f, d);
        handEdited();
    } else if (selType() == Sel::Vertex && selA() >= 0 && selA() < (int)_terrain.surfaces.size()) {
        auto& s = _terrain.surfaces[selA()];
        if (selB() < 0 || selB() >= (int)s.points.size()) return;
        if (f == "tVertX") {
            // A vertex stays between its neighbours.
            double lo = selB() > 0 ? s.points[selB() - 1].x : -1e9;
            double hi = selB() + 1 < (int)s.points.size() ? s.points[selB() + 1].x : 1e9;
            s.points[selB()].x = std::clamp(d, lo, hi);
        } else if (f == "tVertY")
            s.points[selB()].y = d;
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
    const std::string tileset = _terrain.tileset;
    _terrain = generateTerrain(gp);
    _terrain.tileset = tileset;
    selectItem(Sel::None);  // generated zones / items are new ones
    changed();
    return true;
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
void TerrainEditor::setCourse(const GeneratorParams& params, bool randomize) {
    if (_simRunner.isRunning()) return;
    const std::string tileset = _terrain.tileset;
    _terrain = generateTerrain(params);
    _terrain.tileset = tileset;
    _file.clear();
    _sels.clear();
    if (_editMode) toggleEditMode();
    _randomize = randomize;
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
    setTileset((it == names.end() || it + 1 == names.end()) ? names.front() : *(it + 1));
}
void TerrainEditor::setTileset(const std::string& name) {
    const auto& names = tilesetNames();
    if (std::find(names.begin(), names.end(), name) == names.end() || name == _terrain.tileset) return;
    _terrain.tileset = name;
    std::cout << "Terrain biome: " << (name.empty() ? "none (flat colour)" : tilesetLabel(name)) << "\n";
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
    // Levels are attempted, not trained on (the command line still opens them, for authoring).
    if (t.level.attemptOnly) {
        _ed.showToast("'" + t.name + "' is a level: attempt it from File > Play Levels");
        return;
    }
    _terrain = std::move(t);
    _file = filename;
    _uiManager.setDialogPath(FileDialogPurpose::Terrain, filename);
    changed();
}

}  // namespace mech
