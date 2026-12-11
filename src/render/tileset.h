#pragma once
#include "render/color.h"
#include <string>
#include <vector>

namespace mech {

// One picture of a biome's backdrop. Parallax: a layer moving at `speed` x the camera has
// layer coordinate = world - view centre * (1 - speed); 0 = fixed to the screen, 1 = moves with the
// world, above 1 = nearer than the world.
struct BiomeLayer {
    enum class Kind {
        Tile,  // repeats in x and y over the whole view (a wall)
        Strip,  // repeats in x, its bottom edge at `y`; `fill` is the colour below it (a skyline)
        Props,  // single pictures every `gap` metres, standing at `y` (`column`: repeated from bottom to top)
    };
    enum class When { Always, Depth, Flat };  // only with / without the 2.5D look
    Kind kind = Kind::Tile;
    When when = When::Always;
    bool front = false;  // drawn after the robots (near-camera silhouettes; 2.5D look only)
    int region = -1;  // a standard region (Tileset::Region), or -1: its own picture `rect`
    int rect[4] = {0, 0, 0, 0};  // x, y, w, h in atlas pixels
    double speed = 0.5, speedY = 0.5, scale = 1.0;
    Color tint{1.0, 1.0, 1.0, 1.0};
    double y = 0.0;  // layer-space height of the picture's bottom edge (Strip, Props)
    Color fill{0.0, 0.0, 0.0, 0.0};  // alpha 0 = nothing
    double gap = 4.0, jitter = 0.0, skip = 0.0;  // Props: spacing, random shift, share left out
    int seed = 0;  // Props: which random row
    bool column = false;
    // Set by the loader.
    unsigned tex = 0;
    double w = 0.0, h = 0.0;  // metres of the picture at scale 1
};

// A small picture standing on the terrain's surfaces every `gap` metres (render-only: scrub, rocks).
struct BiomeDecor {
    int rect[4] = {0, 0, 0, 0};
    double scale = 1.0, gap = 3.0, jitter = 0.0, skip = 0.0, sink = 0.0;  // sink: metres pushed into the ground
    int seed = 0;
    bool front = false;  // on the walkway's front edge (before the robots); otherwise on its back edge
    Color tint{1.0, 1.0, 1.0, 1.0};
    unsigned tex = 0;
    double w = 0.0, h = 0.0;
};

// How a tileset's world looks beyond its textures: gfx/<name>_biome.json next to the atlas. Without the
// file a tileset gets the underground corridor (the defaults below + defaultBiome()'s layers).
struct Biome {
    std::string label;  // shown in the editor
    bool sky = false;  // a gradient behind everything: skyTop at the top, skyHorizon from skyHorizonAt down
    Color skyTop, skyHorizon;
    double skyHorizonAt = 0.4;  // fraction of the view's height, from the bottom
    bool sun = false;
    double sunX = 0.5, sunY = 0.8, sunR = 0.06;  // fractions of the view (radius: of its height)
    Color sunColor{1.0, 0.95, 0.8, 1.0};
    std::vector<BiomeLayer> layers;  // back to front
    std::vector<BiomeDecor> decor;
    bool backWall = true;  // corridor wall standing on the walkway's back edge (2.5D look)
    double backWallH = 3.0;
    Color backWallTint{0.62, 0.64, 0.66, 1.0};
    bool ceiling = true;  // beam capping the back wall
    double rimDepth = 0.25;  // walkway edge strip below the surface
    double panelBand = 1.5;  // main fill this far below the surface, backfill under it
    double plateMaxH = 0.3;  // obstacles thinner than this use the beam texture
    Color topTint{1.0, 1.0, 1.0, 1.0}, sideTint{0.75, 0.75, 0.78, 1.0};
};

// Terrain texture set loaded from gfx/<name>_tileset.png. The top-left 256x256 pixels hold the standard
// regions (layout: tools/gen_biome_tilesets.cpp); a biome's layers and decor may name further
// rectangles anywhere in the picture. Each region becomes its own GL texture with GL_REPEAT, so terrain
// uses world-projected UVs and never assumes a tile grid.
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
    Biome biome;
};

// Pixel density of tileset art (32 px tile = 0.5 m).
constexpr double kTilesetPxPerMeter = 64.0;

// Names a terrain's "tileset" may use: "" = flat colour, then every gfx/<name>_tileset.png (the default
// one first). Order = editor order. No GL needed.
const std::vector<std::string>& tilesetNames();
// What the editor calls a tileset: its biome's label, else its name ("None" for "").
std::string tilesetLabel(const std::string& name);
// One line describing the tileset and what is wrong with its files (no GL needed): for --check-biomes.
std::string describeTileset(const std::string& name, std::vector<std::string>& problems);

// Cached lookup; loads and uploads on first use (needs a current GL context).
// nullptr for an empty name or a missing/broken file (reported once).
const Tileset* findTileset(const std::string& name);

}  // namespace mech
