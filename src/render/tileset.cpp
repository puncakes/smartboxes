#include "render/tileset.h"
#include "render/renderer.h"
#include "terrain/terrain.h"
#include "util/mini_json.h"
#include "util/png_decode.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>

namespace mech {

namespace {

struct RegionRect {
    int x, y, w, h;
};
// The standard regions of an atlas; keep in sync with tools/gen_biome_tilesets.cpp.
const RegionRect kRegions[Tileset::RegionCount] = {
    {0, 0, 128, 16},  // Rim
    {128, 0, 32, 16},  // Wall
    {160, 0, 32, 32},  // Crate
    {192, 0, 64, 32},  // Deep
    {0, 16, 128, 16},  // Plate
    {0, 32, 128, 96},  // Panel
    {128, 32, 128, 96},  // Background
    {0, 128, 128, 32},  // Top
    {128, 128, 32, 32},  // Side
    {160, 128, 32, 128},  // Pillar
    {192, 128, 64, 128},  // Foreground
    {0, 160, 128, 64},  // FarWall
};
const char* const kRegionNames[Tileset::RegionCount] = {"rim",  "wall", "crate",  "deep",       "plate",   "panel",
                                                        "background", "top",  "side", "pillar", "foreground", "farwall"};

// gfx next to the binary, or (run from a build folder) in the source tree.
std::string gfxDir() {
    std::error_code ec;
    for (const char* d : {"gfx", "../gfx", "../../gfx"})
        if (std::filesystem::is_directory(d, ec)) return d;
    return "";
}
std::string gfxFile(const std::string& name, const char* suffix) {
    // Names come from terrain files: keep them inside gfx.
    if (name.empty() || name.find_first_of("/\\.:") != std::string::npos) return "";
    const std::string dir = gfxDir();
    if (dir.empty()) return "";
    const std::string path = dir + "/" + name + suffix;
    return std::ifstream(path) ? path : "";
}

// ---- Biome descriptor ----

double numberOf(const std::string& obj, const char* key, double def) {
    return json::toDouble(json::extractValue(obj, key), def);
}
bool flagOf(const std::string& obj, const char* key, bool def) {
    const std::string v = json::extractValue(obj, key);
    return v.empty() ? def : (v == "true" || json::toDouble(v, 0.0) != 0.0);
}
Color colorOf(const std::string& obj, const char* key, const Color& def) {  // [r, g, b] or [r, g, b, a]
    const std::vector<double> v = json::parseNumberArray(obj, key);
    return v.size() < 3 ? def : Color{v[0], v[1], v[2], v.size() > 3 ? v[3] : 1.0};
}
// "region": a standard region's name, or "rect": [x, y, w, h] in atlas pixels.
void pictureOf(const std::string& obj, int& region, int rect[4], const std::string& what,
               std::vector<std::string>& problems) {
    const std::string name = json::extractValue(obj, "region");
    if (!name.empty()) {
        for (int r = 0; r < Tileset::RegionCount; ++r)
            if (name == kRegionNames[r]) region = r;
        if (region < 0) problems.push_back(what + ": unknown region '" + name + "'");
        return;
    }
    const std::vector<double> v = json::parseNumberArray(obj, "rect");
    if (v.size() != 4 || v[2] < 1 || v[3] < 1) {
        problems.push_back(what + ": needs \"region\" or \"rect\": [x, y, w, h]");
        return;
    }
    for (int k = 0; k < 4; ++k) rect[k] = (int)v[k];
}

// The underground corridor: what every tileset looked like before biomes had descriptors.
Biome defaultBiome() {
    Biome b;
    BiomeLayer cavern;  // distant cavern (slow, darkest)
    cavern.when = BiomeLayer::When::Depth;
    cavern.region = Tileset::FarWall;
    cavern.speed = cavern.speedY = 0.2;
    cavern.scale = 2.0;
    cavern.tint = Color{0.85, 0.9, 1.0, 1.0};
    BiomeLayer pillars;  // a row of fogged pillars between it and the corridor wall
    pillars.kind = BiomeLayer::Kind::Props;
    pillars.when = BiomeLayer::When::Depth;
    pillars.region = Tileset::Pillar;
    pillars.column = true;
    pillars.scale = 1.6;
    pillars.gap = 3.5;
    pillars.jitter = 1.2;
    pillars.skip = 0.25;
    pillars.tint = Color{0.36, 0.4, 0.46, 1.0};
    BiomeLayer flat;  // without the 2.5D look: one dimmed backdrop so robots stand out
    flat.when = BiomeLayer::When::Flat;
    flat.region = Tileset::Background;
    flat.tint = Color{0.55, 0.58, 0.62, 1.0};
    BiomeLayer pipes;  // near-camera silhouettes
    pipes.kind = BiomeLayer::Kind::Props;
    pipes.front = true;
    pipes.region = Tileset::Foreground;
    pipes.column = true;
    pipes.speed = pipes.speedY = 1.35;
    pipes.scale = 1.6;
    pipes.gap = 7.0;
    pipes.jitter = 2.5;
    pipes.skip = 0.35;
    pipes.seed = 1;
    pipes.tint = Color{0.3, 0.32, 0.35, 0.9};
    b.layers = {cavern, pillars, flat, pipes};
    return b;
}

// gfx/<name>_biome.json over the defaults. False when there is no such file (out = the defaults).
bool readBiome(const std::string& name, Biome& out, std::vector<std::string>& problems) {
    out = defaultBiome();
    const std::string path = gfxFile(name, "_biome.json");
    if (path.empty()) return false;
    std::ifstream f(path, std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string text = ss.str();
    const auto has = [&](const char* key) { return text.find(std::string("\"") + key + "\"") != std::string::npos; };

    out.label = json::extractValue(text, "label");
    out.sky = has("skyTop");
    out.skyTop = colorOf(text, "skyTop", Color{0.2, 0.4, 0.8, 1.0});
    out.skyHorizon = colorOf(text, "skyHorizon", out.skyTop);
    out.skyHorizonAt = std::clamp(numberOf(text, "skyHorizonAt", out.skyHorizonAt), 0.0, 0.95);
    if (const std::vector<double> sun = json::parseNumberArray(text, "sun"); sun.size() == 3) {
        out.sun = true;
        out.sunX = sun[0], out.sunY = sun[1], out.sunR = std::clamp(sun[2], 0.0, 1.0);
    } else if (has("sun")) {
        problems.push_back("\"sun\" needs [x, y, radius] as fractions of the view");
    }
    out.sunColor = colorOf(text, "sunColor", out.sunColor);
    out.backWall = flagOf(text, "backWall", out.backWall);
    out.backWallH = std::clamp(numberOf(text, "backWallHeight", out.backWallH), 0.1, 50.0);
    out.backWallTint = colorOf(text, "backWallTint", out.backWallTint);
    out.ceiling = flagOf(text, "ceiling", out.ceiling);
    out.rimDepth = std::clamp(numberOf(text, "rimDepth", out.rimDepth), 0.01, 2.0);
    out.panelBand = std::clamp(numberOf(text, "panelBand", out.panelBand), 0.0, 20.0);
    out.plateMaxH = std::clamp(numberOf(text, "plateMaxHeight", out.plateMaxH), 0.0, 5.0);
    out.topTint = colorOf(text, "topTint", out.topTint);
    out.sideTint = colorOf(text, "sideTint", out.sideTint);

    if (has("layers")) {
        out.layers.clear();
        json::forEachArrayObject(text, "layers", [&](const std::string& o) {
            const std::string what = "layer " + std::to_string(out.layers.size() + 1);
            BiomeLayer l;
            const std::string kind = json::extractValue(o, "kind"), when = json::extractValue(o, "when");
            if (kind == "strip")
                l.kind = BiomeLayer::Kind::Strip;
            else if (kind == "props")
                l.kind = BiomeLayer::Kind::Props;
            else if (!kind.empty() && kind != "tile")
                problems.push_back(what + ": unknown kind '" + kind + "' (tile, strip, props)");
            if (when == "depth")
                l.when = BiomeLayer::When::Depth;
            else if (when == "flat")
                l.when = BiomeLayer::When::Flat;
            else if (!when.empty() && when != "always")
                problems.push_back(what + ": unknown when '" + when + "' (always, depth, flat)");
            pictureOf(o, l.region, l.rect, what, problems);
            l.front = flagOf(o, "front", false);
            l.speed = numberOf(o, "speed", l.speed);
            l.speedY = numberOf(o, "speedY", l.speed);
            l.scale = std::clamp(numberOf(o, "scale", 1.0), 0.05, 100.0);
            l.tint = colorOf(o, "tint", l.tint);
            l.y = numberOf(o, "y", 0.0);
            l.fill = colorOf(o, "fill", l.fill);
            l.gap = std::clamp(numberOf(o, "gap", l.gap), 0.25, 1000.0);
            l.jitter = numberOf(o, "jitter", 0.0);
            l.skip = numberOf(o, "skip", 0.0);
            l.seed = (int)numberOf(o, "seed", 0.0);
            l.column = flagOf(o, "column", false);
            out.layers.push_back(l);
        });
    }
    json::forEachArrayObject(text, "decor", [&](const std::string& o) {
        const std::string what = "decor " + std::to_string(out.decor.size() + 1);
        BiomeDecor d;
        int region = -1;
        pictureOf(o, region, d.rect, what, problems);
        if (region >= 0) {
            const RegionRect& rr = kRegions[region];
            d.rect[0] = rr.x, d.rect[1] = rr.y, d.rect[2] = rr.w, d.rect[3] = rr.h;
        }
        d.scale = std::clamp(numberOf(o, "scale", 1.0), 0.05, 100.0);
        d.gap = std::clamp(numberOf(o, "gap", d.gap), 0.25, 1000.0);
        d.jitter = numberOf(o, "jitter", 0.0);
        d.skip = numberOf(o, "skip", 0.0);
        d.sink = numberOf(o, "sink", 0.0);
        d.seed = (int)numberOf(o, "seed", 0.0);
        d.front = json::extractValue(o, "edge") == "front";
        d.tint = colorOf(o, "tint", d.tint);
        out.decor.push_back(d);
    });
    return true;
}

bool rectFits(const int r[4], int w, int h) {
    return r[0] >= 0 && r[1] >= 0 && r[2] > 0 && r[3] > 0 && r[0] + r[2] <= w && r[1] + r[3] <= h;
}

// ---- Textures ----

unsigned makeShadowTexture() {
    constexpr int N = 32;
    std::vector<uint8_t> px((size_t)N * N * 4, 0);
    for (int y = 0; y < N; ++y)
        for (int x = 0; x < N; ++x) {
            const double dx = (x + 0.5) / N * 2.0 - 1.0, dy = (y + 0.5) / N * 2.0 - 1.0;
            const double d = std::sqrt(dx * dx + dy * dy);
            const double a = d >= 1.0 ? 0.0 : (1.0 - d) * (1.0 - d) * (3.0 - 2.0 * (1.0 - d));  // smooth falloff
            px[((size_t)y * N + x) * 4 + 3] = (uint8_t)(a * 255.0);
        }
    unsigned tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, N, N, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    return tex;
}

// One rectangle of the atlas as its own repeating texture.
unsigned uploadRect(const std::vector<uint8_t>& rgba, int atlasW, int x, int y, int w, int h) {
    std::vector<uint8_t> sub((size_t)w * h * 4);
    for (int row = 0; row < h; ++row)
        std::copy_n(&rgba[((size_t)(y + row) * atlasW + x) * 4], (size_t)w * 4, &sub[(size_t)row * w * 4]);
    unsigned tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, sub.data());
    return tex;
}

std::unique_ptr<Tileset> loadTileset(const std::string& name) {
    const std::string path = gfxFile(name, "_tileset.png");
    if (path.empty()) {
        std::cerr << "Tileset '" << name << "': gfx/" << name << "_tileset.png not found, using flat colours\n";
        return nullptr;
    }
    int w = 0, h = 0;
    std::vector<uint8_t> rgba;
    std::string err;
    if (!readPngRgba(path, w, h, rgba, &err)) {
        std::cerr << "Tileset '" << name << "': " << err << ", using flat colours\n";
        return nullptr;
    }
    if (w < 256 || h < 256) {
        std::cerr << "Tileset '" << name << "': image is " << w << "x" << h << ", too small for the layout\n";
        return nullptr;
    }
    auto ts = std::make_unique<Tileset>();
    for (int r = 0; r < Tileset::RegionCount; ++r) {
        const RegionRect& rr = kRegions[r];
        ts->tex[r] = uploadRect(rgba, w, rr.x, rr.y, rr.w, rr.h);
        ts->sizeX[r] = rr.w / kTilesetPxPerMeter;
        ts->sizeY[r] = rr.h / kTilesetPxPerMeter;
    }
    std::vector<std::string> problems;
    readBiome(name, ts->biome, problems);
    // Pictures that do not fit the atlas are left out (and reported).
    auto& layers = ts->biome.layers;
    for (size_t i = 0; i < layers.size();) {
        BiomeLayer& l = layers[i];
        if (l.region >= 0) {
            l.tex = ts->tex[l.region];
            l.w = ts->sizeX[l.region], l.h = ts->sizeY[l.region];
        } else if (rectFits(l.rect, w, h)) {
            l.tex = uploadRect(rgba, w, l.rect[0], l.rect[1], l.rect[2], l.rect[3]);
            l.w = l.rect[2] / kTilesetPxPerMeter, l.h = l.rect[3] / kTilesetPxPerMeter;
        } else {
            problems.push_back("layer " + std::to_string(i + 1) + ": no picture inside the atlas, left out");
            layers.erase(layers.begin() + (long long)i);
            continue;
        }
        ++i;
    }
    auto& decor = ts->biome.decor;
    for (size_t i = 0; i < decor.size();) {
        BiomeDecor& d = decor[i];
        if (!rectFits(d.rect, w, h)) {
            problems.push_back("decor " + std::to_string(i + 1) + ": no picture inside the atlas, left out");
            decor.erase(decor.begin() + (long long)i);
            continue;
        }
        d.tex = uploadRect(rgba, w, d.rect[0], d.rect[1], d.rect[2], d.rect[3]);
        d.w = d.rect[2] / kTilesetPxPerMeter, d.h = d.rect[3] / kTilesetPxPerMeter;
        ++i;
    }
    for (const std::string& p : problems) std::cerr << "Biome '" << name << "': " << p << "\n";
    ts->shadowTex = makeShadowTexture();
    glBindTexture(GL_TEXTURE_2D, 0);
    return ts;
}

}  // namespace

const std::vector<std::string>& tilesetNames() {
    static const std::vector<std::string> names = [] {
        namespace fs = std::filesystem;
        const std::string suffix = "_tileset.png", first = TerrainDesign::kDefaultTileset;
        std::vector<std::string> found;
        std::error_code ec;
        const std::string dir = gfxDir();
        if (!dir.empty())
            for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
                const std::string file = it->path().filename().generic_string();
                if (file.size() > suffix.size() && file.compare(file.size() - suffix.size(), suffix.size(), suffix) == 0)
                    found.push_back(file.substr(0, file.size() - suffix.size()));
            }
        std::sort(found.begin(), found.end(), [&](const std::string& a, const std::string& b) {
            return (a == first) != (b == first) ? a == first : a < b;
        });
        std::vector<std::string> out = {""};
        out.insert(out.end(), found.begin(), found.end());
        return out;
    }();
    return names;
}

std::string tilesetLabel(const std::string& name) {
    if (name.empty()) return "None";
    static std::map<std::string, std::string> cache;
    auto it = cache.find(name);
    if (it == cache.end()) {
        Biome b;
        std::vector<std::string> problems;
        readBiome(name, b, problems);
        std::string label = b.label.empty() ? name : b.label;
        if (b.label.empty()) label[0] = (char)std::toupper((unsigned char)label[0]);
        it = cache.emplace(name, label).first;
    }
    return it->second;
}

std::string describeTileset(const std::string& name, std::vector<std::string>& problems) {
    std::ostringstream o;
    o << name << " | " << tilesetLabel(name);
    int w = 0, h = 0;
    std::vector<uint8_t> rgba;
    std::string err;
    const std::string path = gfxFile(name, "_tileset.png");
    if (path.empty()) {
        problems.push_back("gfx/" + name + "_tileset.png not found");
    } else if (!readPngRgba(path, w, h, rgba, &err)) {
        problems.push_back("atlas: " + err);
    } else if (w < 256 || h < 256) {
        problems.push_back("atlas is " + std::to_string(w) + "x" + std::to_string(h) + ", the standard regions need 256x256");
    }
    Biome b;
    const bool described = readBiome(name, b, problems);
    if (w > 0) {
        for (size_t i = 0; i < b.layers.size(); ++i)
            if (b.layers[i].region < 0 && !rectFits(b.layers[i].rect, w, h))
                problems.push_back("layer " + std::to_string(i + 1) + ": rect outside the " + std::to_string(w) + "x" +
                                   std::to_string(h) + " atlas");
        for (size_t i = 0; i < b.decor.size(); ++i)
            if (!rectFits(b.decor[i].rect, w, h))
                problems.push_back("decor " + std::to_string(i + 1) + ": rect outside the " + std::to_string(w) + "x" +
                                   std::to_string(h) + " atlas");
    }
    o << " | atlas " << w << "x" << h << " | " << (described ? "descriptor" : "no descriptor (corridor defaults)")
      << " | sky " << (b.sky ? "yes" : "no") << " | sun " << (b.sun ? "yes" : "no") << " | back wall "
      << (b.backWall ? "yes" : "no") << " | layers " << b.layers.size() << " | decor " << b.decor.size();
    return o.str();
}

const Tileset* findTileset(const std::string& name) {
    if (name.empty()) return nullptr;
    static std::map<std::string, std::unique_ptr<Tileset>> cache;
    auto it = cache.find(name);
    if (it == cache.end()) it = cache.emplace(name, loadTileset(name)).first;
    return it->second.get();
}

}  // namespace mech
