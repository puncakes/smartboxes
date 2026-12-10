#pragma once
#include <string>
#include <vector>

namespace mech {

// Terrain texture set loaded from gfx/<name>_tileset.png (layout: see
// tools/gen_underground_tileset.py). Each region becomes its own GL texture with
// GL_REPEAT, so terrain uses world-projected UVs and never assumes a tile grid.
struct Tileset {
    enum Region {
        Rim,
        Wall,
        Crate,
        Deep,
        Plate,
        Panel,
        Background,
        Top,
        Side,
        Pillar,
        Foreground,
        FarWall,
        RegionCount
    };
    unsigned tex[RegionCount] = {};
    unsigned shadowTex = 0;  // procedural soft radial blob (alpha only)
    double sizeX[RegionCount] = {};  // metres covered by one repeat of the region
    double sizeY[RegionCount] = {};
};

// Pixel density of tileset art (32 px tile = 0.5 m).
constexpr double kTilesetPxPerMeter = 64.0;

// Names a terrain's "tileset" may use; "" = flat colour. Order = editor cycle order.
const std::vector<std::string>& tilesetNames();

// Cached lookup; loads and uploads on first use (needs a current GL context).
// nullptr for an empty name or a missing/broken file (reported once).
const Tileset* findTileset(const std::string& name);

}  // namespace mech
