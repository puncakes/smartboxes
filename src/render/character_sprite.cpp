#include "render/character_sprite.h"
#include "render/renderer.h"
#include "render/sprite.h"
#include "util/mini_json.h"
#include "util/png_decode.h"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>

namespace mech {

namespace {
std::string sheetBase(const std::string& name) {
    if (name.empty() || name.find_first_of("/\\.:") != std::string::npos) return "";
    const std::string dir = gfxFolder("characters");
    return dir.empty() ? "" : dir + "/" + name;
}
}  // namespace

const CharacterAnim* CharacterSheet::find(const std::string& name) const {
    for (const CharacterAnim& a : anims)
        if (a.name == name) return &a;
    if (name != "idle") return find("idle");
    return anims.empty() ? nullptr : &anims[0];
}

bool characterExists(const std::string& name) {
    const std::string base = sheetBase(name);
    return !base.empty() && std::ifstream(base + ".png") && std::ifstream(base + ".json");
}

std::vector<std::string> characterNames() {
    namespace fs = std::filesystem;
    std::vector<std::string> out;
    std::error_code ec;
    const std::string dir = gfxFolder("characters");
    if (dir.empty()) return out;
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec))
        if (it->is_regular_file(ec) && it->path().extension() == ".png") out.push_back(it->path().stem().generic_string());
    std::sort(out.begin(), out.end());
    return out;
}

bool readCharacterSheet(const std::string& name, CharacterSheet& out, std::string* err) {
    const auto fail = [&](const std::string& what) {
        if (err) *err = what;
        return false;
    };
    const std::string base = sheetBase(name);
    if (base.empty()) return fail("no gfx/characters/" + name + ".png");
    out = CharacterSheet();
    {  // the picture's size, from its header
        unsigned char b[24] = {};
        std::ifstream f(base + ".png", std::ios::binary);
        if (!f) return fail("no gfx/characters/" + name + ".png");
        if (!f.read((char*)b, 24) || b[1] != 'P' || b[2] != 'N' || b[3] != 'G') return fail("the picture is not a PNG");
        const auto be = [&](int at) { return (b[at] << 24) | (b[at + 1] << 16) | (b[at + 2] << 8) | b[at + 3]; };
        out.w = be(16);
        out.h = be(20);
    }
    std::ifstream f(base + ".json", std::ios::binary);
    if (!f) return fail("no descriptor gfx/characters/" + name + ".json");
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string text = ss.str();
    out.label = json::extractValue(text, "label");
    out.frameW = json::toInt(json::extractValue(text, "frameW"));
    out.frameH = json::toInt(json::extractValue(text, "frameH"));
    out.pxPerMetre = json::toDouble(json::extractValue(text, "pxPerMetre"), 64.0);
    out.feetX = json::toDouble(json::extractValue(text, "feetX"), out.frameW * 0.5);
    out.feetY = json::toDouble(json::extractValue(text, "feetY"), out.frameH);
    if (out.frameW <= 0 || out.frameH <= 0 || out.frameW > out.w || out.frameH > out.h)
        return fail("frameW / frameH do not fit the picture");
    if (out.pxPerMetre <= 0.0) return fail("pxPerMetre must be above 0");
    std::string bad;
    json::forEachArrayObject(text, "anims", [&](const std::string& obj) {
        CharacterAnim a;
        a.name = json::extractValue(obj, "anim");
        a.row = json::toInt(json::extractValue(obj, "row"));
        a.count = json::toInt(json::extractValue(obj, "count"), 1);
        a.fps = json::toDouble(json::extractValue(obj, "fps"), 8.0);
        if (a.name.empty())
            bad = "an animation without a name";
        else if (a.row < 0 || a.count < 1 || (a.row + 1) * out.frameH > out.h || a.count * out.frameW > out.w)
            bad = "animation '" + a.name + "' is outside the picture";
        else
            out.anims.push_back(a);
    });
    if (!bad.empty()) return fail(bad);
    if (out.anims.empty()) return fail("no animations");
    return true;
}

std::string characterLabel(const std::string& name) {
    static std::map<std::string, std::string> cache;
    auto it = cache.find(name);
    if (it == cache.end()) {
        CharacterSheet s;
        it = cache.emplace(name, readCharacterSheet(name, s) && !s.label.empty() ? s.label : name).first;
    }
    return it->second;
}

const CharacterSheet* findCharacter(const std::string& name) {
    if (name.empty()) return nullptr;
    static std::map<std::string, std::unique_ptr<CharacterSheet>> cache;
    auto it = cache.find(name);
    if (it != cache.end()) return it->second.get();
    auto s = std::make_unique<CharacterSheet>();
    std::string err;
    int w = 0, h = 0;
    std::vector<uint8_t> rgba;
    if (!readCharacterSheet(name, *s, &err) || !readPngRgba(sheetBase(name) + ".png", w, h, rgba, &err)) {
        std::cerr << "Character '" << name << "': " << err << ", drawn as a simple figure\n";
        s.reset();
    } else {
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

void Renderer::drawCharacter(const CharacterSheet& sheet, const std::string& anim, double time, const Vec2& feet,
                             int facing, double scale, const Color& tint) {
    const CharacterAnim* a = sheet.find(anim);
    if (!a || !sheet.tex) return;
    const int frame = (int)std::floor(std::max(0.0, time) * a->fps) % a->count;
    // Half a pixel in from the frame's edges, so the neighbouring frames never bleed in.
    const double u0 = (frame * sheet.frameW + 0.5) / sheet.w, u1 = ((frame + 1) * sheet.frameW - 0.5) / sheet.w;
    const double v0 = (a->row * sheet.frameH + 0.5) / sheet.h, v1 = ((a->row + 1) * sheet.frameH - 0.5) / sheet.h;
    const double m = scale / sheet.pxPerMetre;  // metres per pixel
    const double left = -sheet.feetX * m, right = (sheet.frameW - sheet.feetX) * m;
    const double top = sheet.feetY * m, bottom = -(sheet.frameH - sheet.feetY) * m;
    const double x0 = feet.x + (facing < 0 ? -right : left), x1 = feet.x + (facing < 0 ? -left : right);
    const double ua = facing < 0 ? u1 : u0, ub = facing < 0 ? u0 : u1;
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, sheet.tex);
    glColor4d(tint.r, tint.g, tint.b, tint.a);
    glBegin(GL_QUADS);
    glTexCoord2d(ua, v1), glVertex2d(x0, feet.y + bottom);
    glTexCoord2d(ub, v1), glVertex2d(x1, feet.y + bottom);
    glTexCoord2d(ub, v0), glVertex2d(x1, feet.y + top);
    glTexCoord2d(ua, v0), glVertex2d(x0, feet.y + top);
    glEnd();
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_TEXTURE_2D);
}

}  // namespace mech
