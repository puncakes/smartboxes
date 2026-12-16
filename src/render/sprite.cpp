#include "render/sprite.h"
#include "render/renderer.h"
#include "util/png_decode.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>

namespace mech {

namespace {

// gfx/parts next to the binary, or (run from a build folder) in the source tree.
std::string gfxDir(const std::string& sub) {
    std::error_code ec;
    for (const char* d : {"gfx/", "../gfx/", "../../gfx/"})
        if (std::filesystem::is_directory(d + sub, ec)) return d + sub;
    return "";
}
std::string spriteDir() {
    return gfxDir("parts");
}

// boxes.txt of the sprite folder: where each part's box is in its picture (pixels: left, top, right, bottom).
const std::map<std::string, std::array<int, 4>>& spriteBoxes() {
    static const std::map<std::string, std::array<int, 4>> boxes = [] {
        std::map<std::string, std::array<int, 4>> out;
        std::ifstream f(spriteDir() + "/boxes.txt");
        for (std::string line; std::getline(f, line);) {
            std::istringstream in(line);
            std::string name;
            std::array<int, 4> b{};
            if (in >> name >> b[0] >> b[1] >> b[2] >> b[3] && name[0] != '#') out[name] = b;
        }
        return out;
    }();
    return boxes;
}

std::unique_ptr<Sprite> loadSprite(const std::string& name) {
    const std::string path = spriteFile(name);
    if (path.empty()) {
        std::cerr << "Part art '" << name << "': gfx/parts/" << name << ".png not found, using the flat shape\n";
        return nullptr;
    }
    int w = 0, h = 0;
    std::vector<uint8_t> rgba;
    std::string err;
    if (!readPngRgba(path, w, h, rgba, &err)) {
        std::cerr << "Part art '" << name << "': " << err << ", using the flat shape\n";
        return nullptr;
    }
    auto s = std::make_unique<Sprite>();
    s->w = w;
    s->h = h;
    const auto& boxes = spriteBoxes();
    if (auto it = boxes.find(name); it != boxes.end()) {
        const std::array<int, 4>& b = it->second;
        if (b[0] >= 0 && b[1] >= 0 && b[2] > b[0] && b[3] > b[1] && b[2] <= w && b[3] <= h) {
            s->boxX0 = b[0] / (double)w, s->boxX1 = b[2] / (double)w;
            s->boxY0 = b[1] / (double)h, s->boxY1 = b[3] / (double)h;
        } else {
            std::cerr << "Part art '" << name << "': its line in boxes.txt does not fit the picture, ignored\n";
        }
    }
    glGenTextures(1, &s->tex);
    glBindTexture(GL_TEXTURE_2D, s->tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);  // robots are often drawn small
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
    glBindTexture(GL_TEXTURE_2D, 0);
    return s;
}

}  // namespace

std::string spriteFile(const std::string& name) {
    // Names come from design files: keep them inside gfx/parts.
    if (name.empty() || name.find_first_of("/\\.:") != std::string::npos) return "";
    const std::string dir = spriteDir();
    if (dir.empty()) return "";
    const std::string path = dir + "/" + name + ".png";
    return std::ifstream(path) ? path : "";
}

std::vector<std::string> spriteNames() {
    namespace fs = std::filesystem;
    std::vector<std::string> out;
    std::error_code ec;
    const std::string dir = spriteDir();
    if (dir.empty()) return out;
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec))
        if (it->is_regular_file(ec) && it->path().extension() == ".png") out.push_back(it->path().stem().generic_string());
    std::sort(out.begin(), out.end());
    return out;
}

const Sprite* findSprite(const std::string& name) {
    if (name.empty()) return nullptr;
    static std::map<std::string, std::unique_ptr<Sprite>> cache;
    auto it = cache.find(name);
    if (it == cache.end()) it = cache.emplace(name, loadSprite(name)).first;
    return it->second.get();
}

// ---------------------------------------------------------------------------
// Scenery pictures (gfx/scenery)
// ---------------------------------------------------------------------------

std::string sceneryFile(const std::string& name) {
    // Names come from terrain files: keep them inside gfx/scenery.
    if (name.empty() || name.find_first_of("/\\.:") != std::string::npos) return "";
    const std::string dir = gfxDir("scenery");
    if (dir.empty()) return "";
    const std::string path = dir + "/" + name + ".png";
    return std::ifstream(path) ? path : "";
}

std::vector<std::string> sceneryNames() {
    namespace fs = std::filesystem;
    std::vector<std::string> out;
    std::error_code ec;
    const std::string dir = gfxDir("scenery");
    if (dir.empty()) return out;
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec))
        if (it->is_regular_file(ec) && it->path().extension() == ".png") out.push_back(it->path().stem().generic_string());
    std::sort(out.begin(), out.end());
    return out;
}

bool scenerySize(const std::string& name, double& w, double& h) {
    // From the PNG header alone (width and height follow the signature and "IHDR"), cached.
    static std::map<std::string, std::array<double, 2>> cache;
    auto it = cache.find(name);
    if (it == cache.end()) {
        std::array<double, 2> size{0.0, 0.0};
        unsigned char b[24] = {};
        std::ifstream f(sceneryFile(name), std::ios::binary);
        if (f && f.read((char*)b, 24) && b[1] == 'P' && b[2] == 'N' && b[3] == 'G') {
            const auto be = [&](int at) { return (b[at] << 24) | (b[at + 1] << 16) | (b[at + 2] << 8) | b[at + 3]; };
            size = {be(16) / kSceneryPxPerMetre, be(20) / kSceneryPxPerMetre};
        }
        it = cache.emplace(name, size).first;
    }
    const bool ok = it->second[0] > 0.0 && it->second[1] > 0.0;
    w = ok ? it->second[0] : 1.0;
    h = ok ? it->second[1] : 1.0;
    return ok;
}

std::string gfxFolder(const std::string& sub) {
    return gfxDir(sub);
}

const Sprite* findScenery(const std::string& name) {
    if (name.empty()) return nullptr;
    static std::map<std::string, std::unique_ptr<Sprite>> cache;
    auto it = cache.find(name);
    if (it != cache.end()) return it->second.get();
    std::unique_ptr<Sprite> s;
    const std::string path = sceneryFile(name);
    int w = 0, h = 0;
    std::vector<uint8_t> rgba;
    std::string err;
    if (path.empty())
        std::cerr << "Scenery '" << name << "': gfx/scenery/" << name << ".png not found, drawn as a box\n";
    else if (!readPngRgba(path, w, h, rgba, &err))
        std::cerr << "Scenery '" << name << "': " << err << ", drawn as a box\n";
    else {
        s = std::make_unique<Sprite>();
        s->w = w;
        s->h = h;
        glGenTextures(1, &s->tex);
        glBindTexture(GL_TEXTURE_2D, s->tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
        glBindTexture(GL_TEXTURE_2D, 0);
    }
    return cache.emplace(name, std::move(s)).first->second.get();
}

void Renderer::drawSprite(const Sprite& sprite, const Vec2& position, double angle, double w, double h,
                          const Color& tint) {
    const double c = std::cos(angle), s = std::sin(angle);
    // w x h is the part's box; the picture around it overhangs. Image row 0 is the top of the picture.
    const double fullW = w / (sprite.boxX1 - sprite.boxX0), fullH = h / (sprite.boxY1 - sprite.boxY0);
    const double left = -w * 0.5 - sprite.boxX0 * fullW, top = h * 0.5 + sprite.boxY0 * fullH;
    const double kCorner[4][4] = {
        {left, top - fullH, 0, 1}, {left + fullW, top - fullH, 1, 1}, {left + fullW, top, 1, 0}, {left, top, 0, 0}};
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, sprite.tex);
    glColor4d(tint.r, tint.g, tint.b, tint.a);
    glBegin(GL_QUADS);
    for (const auto& k : kCorner) {
        const double x = k[0], y = k[1];
        glTexCoord2d(k[2], k[3]);
        glVertex2d(position.x + x * c - y * s, position.y + x * s + y * c);
    }
    glEnd();
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_TEXTURE_2D);
}

}  // namespace mech
