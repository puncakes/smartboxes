#pragma once

#include "mech_math.h"
#include "terrain/level_data.h"
#include "terrain/level_scenery.h"
#include <cstdint>
#include <string>
#include <vector>

namespace mech {

class PhysicsWorld;
class RobotDesign;

// World y of the legacy flat ground's top face. Robot designs are authored
// relative to it (the editor draws ground there), so spawning keeps a design's
// drop height above the terrain the same as above the legacy ground.
constexpr double kLegacyGroundTop = -0.1;

enum class TerrainGenType { Flat, Hills, Stairs, Gaps, Rubble, Slope, Mixed };
constexpr int kTerrainGenTypeCount = 7;
const char* terrainGenTypeName(TerrainGenType t);  // "flat", "hills", ...
bool terrainGenTypeFromString(const std::string& s, TerrainGenType& out);

// Procedural generator settings. When `enabled`, the terrain's surfaces and
// obstacles are produced by generateTerrain() from these values.
struct GeneratorParams {
    bool enabled = false;
    TerrainGenType type = TerrainGenType::Hills;
    uint64_t seed = 1;
    double length = 40.0;  // m of features after the start pad
    double difficulty = 0.3;  // >= 0, unbounded (1 = former max)
    bool mirror = false;  // course runs to the left (finish at -x); spec key dir=left
    // Level elements for training courses that change with the seed (both off = a plain terrain):
    int items = 0;  // collectibles scattered along the features, with a "collect all" objective
    bool goalZone = false;  // goal zone at the end of the features, with a "reach it" objective
    int enemies = 0;  // practice targets (harmless) along the features, with a "destroy all" objective
    int crates = 0;  // crates along the features, with a drop zone at the end and a "deliver all" objective
    int spawners = 0;  // target spawners along the features: pop-up targets at new places every generation
};

// Ground polyline, left to right; solid below the line.
struct TerrainSurface {
    std::vector<Vec2> points;
    double friction = 0.95;
};

// Static box obstacle.
struct TerrainObstacle {
    Vec2 pos;
    double angle = 0.0;
    double w = 0.5, h = 0.5;
    double friction = 0.8;
};

struct TerrainDesign {
    std::string name = "Flat";
    std::vector<TerrainSurface> surfaces;
    std::vector<TerrainObstacle> obstacles;
    double spawnX = 0.0;
    double finishX = NAN;  // optional goal line (NAN = none)
    double killY = -5.0;  // chest below this = dead (fell into a gap / off the end)
    GeneratorParams generator;
    // Render-only texture set (gfx/<name>_tileset.png); "" = flat colour. The default
    // tileset gives the 2.5D view; files without the key get it, flat saves as "none".
    static constexpr const char* kDefaultTileset = "underground";
    std::string tileset = kDefaultTileset;
    // Zones, items and objectives: what makes this terrain a level, or a training course with
    // level elements. Empty on a plain terrain (nothing is tracked, nothing is written).
    LevelData level;
    // Hand-placed pictures on draw layers (terrain/level_scenery.h): a look only, like the tileset.
    Scenery scenery;

    // Legacy 40 m flat ground (top at kLegacyGroundTop): behaviour matches the
    // old hard-coded box.
    static TerrainDesign flatDefault();

    // Highest solid surface at x (surfaces and obstacles); killY if none.
    double heightAt(double x) const;
    // For something that walks (game/avatar.h): the highest surface or obstacle top at x that is
    // not above maxY (what is higher is a wall, a ceiling or a floor overhead). False: nothing there.
    bool groundBelow(double x, double maxY, double& ground) const;
    // Is there something solid at x between y0 and y1 (y0 < y1): ground rising through that span
    // or an obstacle overlapping it?
    bool solidAt(double x, double y0, double y1) const;
    // The x range the surfaces cover (false without surfaces): where something that walks can be.
    bool walkRangeX(double& minX, double& maxX) const;
    // Highest solid point over [x0, x1].
    double maxHeightOver(double x0, double x1) const;
    // Horizontal extent of all geometry.
    void extentX(double& minX, double& maxX) const;
    // Mirror everything (surfaces, obstacles, spawn, finish, level elements) about x = about:
    // turns a rightward course into a leftward one.
    void mirrorX(double about);
    bool hasFinish() const { return finishX == finishX; }

    // Offset to apply to a design so it starts at spawnX resting above the
    // terrain (keeps the authored drop height; never intersects the ground).
    Vec2 spawnOffset(const RobotDesign& design) const { return spawnOffsetAt(design, spawnX); }
    Vec2 spawnOffsetAt(const RobotDesign& design, double x) const;  // the same for any x (checkpoints)

    // Per-attempt variation of a level (LevelData::variation metres; nothing at 0): the same seed
    // gives the same layout. Items move sideways by up to that much and keep their height above
    // the ground; the spawn point moves by up to half of it. Neither lands over a gap, and the
    // ground, obstacles and zones stay where they are.
    void varyLevel(uint64_t seed);

    // Replace a world's static geometry with this terrain.
    void instantiate(PhysicsWorld& world) const;

    // If the generator is enabled, rebuild surfaces/obstacles from it.
    void regenerate();

    std::string toJson() const;
    bool fromJson(const std::string& json, std::string* err = nullptr);
    bool saveToFile(const std::string& path, std::string* err = nullptr) const;
    bool loadFromFile(const std::string& path, std::string* err = nullptr);
};

}  // namespace mech
