#include "render/tileset.h"
#include "render/renderer.h"
#include "util/png_decode.h"
#include <algorithm>
#include <fstream>
#include <cmath>
#include <iostream>
#include <map>
#include <memory>

namespace mech {

namespace {

struct RegionRect {
    int x, y, w, h;
};
// Atlas layout; keep in sync with tools/gen_underground_tileset.py.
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

std::unique_ptr<Tileset> loadTileset(const std::string& name) {
    const std::string rel = "gfx/" + name + "_tileset.png";
    std::string path;
    for (const std::string& p : {rel, "../" + rel, "../../" + rel})
        if (std::ifstream(p)) {
            path = p;
            break;
        }
    if (path.empty()) {
        std::cerr << "Tileset '" << name << "': " << rel << " not found, using flat colours\n";
        return nullptr;
    }

    int w = 0, h = 0;
    std::vector<uint8_t> rgba;
    std::string err;
    if (!readPngRgba(path, w, h, rgba, &err)) {
        std::cerr << "Tileset '" << name << "': " << err << ", using flat colours\n";
        return nullptr;
    }
    auto ts = std::make_unique<Tileset>();
    glGenTextures(Tileset::RegionCount, ts->tex);
    std::vector<uint8_t> sub;
    for (int r = 0; r < Tileset::RegionCount; ++r) {
        const RegionRect& rr = kRegions[r];
        if (rr.x + rr.w > w || rr.y + rr.h > h) {
            std::cerr << "Tileset '" << name << "': image is " << w << "x" << h << ", too small for the layout\n";
            glDeleteTextures(Tileset::RegionCount, ts->tex);
            return nullptr;
        }
        sub.resize((size_t)rr.w * rr.h * 4);
        for (int y = 0; y < rr.h; ++y)
            std::copy_n(&rgba[((size_t)(rr.y + y) * w + rr.x) * 4], (size_t)rr.w * 4, &sub[(size_t)y * rr.w * 4]);
        glBindTexture(GL_TEXTURE_2D, ts->tex[r]);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, rr.w, rr.h, 0, GL_RGBA, GL_UNSIGNED_BYTE, sub.data());
        ts->sizeX[r] = rr.w / kTilesetPxPerMeter;
        ts->sizeY[r] = rr.h / kTilesetPxPerMeter;
    }
    ts->shadowTex = makeShadowTexture();
    glBindTexture(GL_TEXTURE_2D, 0);
    return ts;
}

}  // namespace

const std::vector<std::string>& tilesetNames() {
    static const std::vector<std::string> names = {"", "underground"};
    return names;
}

const Tileset* findTileset(const std::string& name) {
    if (name.empty()) return nullptr;
    static std::map<std::string, std::unique_ptr<Tileset>> cache;
    auto it = cache.find(name);
    if (it == cache.end()) it = cache.emplace(name, loadTileset(name)).first;
    return it->second.get();
}

}  // namespace mech
