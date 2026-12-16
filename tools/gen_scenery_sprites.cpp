// Draws the placeholder scenery pictures of gfx/scenery (see src/terrain/level_scenery.h and
// src/render/sprite.h): towns, wilderness and far backdrops for the Level Designer's Scenery mode.
// Not part of the game:
//   cmake --build --preset windows-debug --target gen_scenery_sprites
//   build/windows-debug/gen_scenery_sprites gfx/scenery [--sheet FILE]
// Every picture stands on its bottom edge. It is painted at 32 pixels per metre (kPx) and written
// twice that size, so the files have the 64 pixels per metre the game expects of scenery
// (kSceneryPxPerMetre) and the look of chunky pixel art. A name is "<category>_<what>": the palette
// groups by the category. Real art replaces a PNG without code changes.
// --sheet writes every picture onto one enlarged picture: look at that instead of the files.
#include "util/png_writer.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

namespace {

constexpr double kPx = 32.0;  // pixels per metre while painting
constexpr int kOut = 2;       // each painted pixel is written this many times each way

struct Rgb {
    double r, g, b;
    Rgb operator*(double f) const { return Rgb{r * f, g * f, b * f}; }
};
Rgb mix(Rgb a, Rgb b, double t) {
    return Rgb{a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t};
}
const Rgb kInk{0.10, 0.09, 0.11};

double hash01(int x, int y, int seed) {
    uint32_t h = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u + (uint32_t)seed * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u;
    h ^= h >> 16;
    return (h & 0xFFFFFF) / 16777216.0;
}

// A picture: x right, y down, pixels.
struct Img {
    int w = 0, h = 0;
    std::vector<double> px;  // rgba, 0..1
    Img(double metresW, double metresH) : w((int)std::lround(metresW * kPx)), h((int)std::lround(metresH * kPx)) {
        px.assign((size_t)w * h * 4, 0.0);
    }
    bool in(int x, int y) const { return x >= 0 && y >= 0 && x < w && y < h; }
    double* at(int x, int y) { return &px[((size_t)y * w + x) * 4]; }
    bool solid(int x, int y) const { return in(x, y) && px[((size_t)y * w + x) * 4 + 3] > 0.5; }
    void put(int x, int y, Rgb c, double a = 1.0) {
        if (!in(x, y) || a <= 0.0) return;
        double* p = at(x, y);
        const double keep = p[3] * (1.0 - a), out = a + keep;
        p[0] = (c.r * a + p[0] * keep) / out;
        p[1] = (c.g * a + p[1] * keep) / out;
        p[2] = (c.b * a + p[2] * keep) / out;
        p[3] = out;
    }
    void mul(int x, int y, double f) {
        if (!solid(x, y)) return;
        double* p = at(x, y);
        for (int k = 0; k < 3; ++k) p[k] = std::clamp(p[k] * f, 0.0, 1.0);
    }
    void clear(int x, int y) {
        if (in(x, y)) at(x, y)[3] = 0.0;
    }

    void rect(double x0, double y0, double x1, double y1, Rgb c, double a = 1.0) {
        for (int y = (int)std::floor(y0); y < (int)std::ceil(y1); ++y)
            for (int x = (int)std::floor(x0); x < (int)std::ceil(x1); ++x) put(x, y, c, a);
    }
    void ellipse(double cx, double cy, double rx, double ry, Rgb c, double a = 1.0) {
        for (int y = (int)std::floor(cy - ry); y <= (int)std::ceil(cy + ry); ++y)
            for (int x = (int)std::floor(cx - rx); x <= (int)std::ceil(cx + rx); ++x) {
                const double dx = (x + 0.5 - cx) / rx, dy = (y + 0.5 - cy) / ry;
                if (dx * dx + dy * dy <= 1.0) put(x, y, c, a);
            }
    }
    void poly(const std::vector<std::pair<double, double>>& p, Rgb c, double a = 1.0) {
        double lo = 1e9, hi = -1e9;
        for (const auto& v : p) lo = std::min(lo, v.second), hi = std::max(hi, v.second);
        for (int y = (int)std::floor(lo); y <= (int)std::ceil(hi); ++y) {
            std::vector<double> xs;
            const double sy = y + 0.5;
            for (size_t i = 0; i < p.size(); ++i) {
                const auto& u = p[i];
                const auto& v = p[(i + 1) % p.size()];
                if ((u.second <= sy) != (v.second <= sy))
                    xs.push_back(u.first + (v.first - u.first) * (sy - u.second) / (v.second - u.second));
            }
            std::sort(xs.begin(), xs.end());
            for (size_t i = 0; i + 1 < xs.size(); i += 2)
                for (int x = (int)std::lround(xs[i]); x < (int)std::lround(xs[i + 1]); ++x) put(x, y, c, a);
        }
    }
    void line(double x0, double y0, double x1, double y1, double t, Rgb c, double a = 1.0) {
        const double dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy, r = t * 0.5;
        for (int y = (int)std::floor(std::min(y0, y1) - r); y <= (int)std::ceil(std::max(y0, y1) + r); ++y)
            for (int x = (int)std::floor(std::min(x0, x1) - r); x <= (int)std::ceil(std::max(x0, x1) + r); ++x) {
                const double px0 = x + 0.5 - x0, py0 = y + 0.5 - y0;
                const double k = len2 > 1e-9 ? std::clamp((px0 * dx + py0 * dy) / len2, 0.0, 1.0) : 0.0;
                const double ex = px0 - dx * k, ey = py0 - dy * k;
                if (ex * ex + ey * ey <= r * r) put(x, y, c, a);
            }
    }
    // Darker lines across a filled area: planks (every `step` rows) or slats.
    void rows(double x0, double y0, double x1, double y1, int step, double f = 0.78) {
        for (int y = (int)y0 + step - 1; y < (int)y1; y += step)
            for (int x = (int)x0; x < (int)x1; ++x) mul(x, y, f);
    }
    void cols(double x0, double y0, double x1, double y1, int step, double f = 0.78) {
        for (int x = (int)x0 + step - 1; x < (int)x1; x += step)
            for (int y = (int)y0; y < (int)y1; ++y) mul(x, y, f);
    }
    // Brick / stone courses.
    void bricks(double x0, double y0, double x1, double y1, int bw, int bh, double f = 0.8) {
        for (int y = (int)y0; y < (int)y1; ++y)
            for (int x = (int)x0; x < (int)x1; ++x) {
                const int row = (y - (int)y0) / bh, off = (row % 2) * (bw / 2);
                if ((y - (int)y0) % bh == bh - 1 || (x - (int)x0 + off) % bw == bw - 1) mul(x, y, f);
            }
    }
    // Pixel grain over everything painted so far.
    void grain(int seed, double amount = 0.10) {
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) mul(x, y, 1.0 + amount * (hash01(x, y, seed) - 0.5) * 2.0);
    }
    // Light from the top left: edges facing it brighten, the others darken.
    void bevel(double lightF = 1.18, double darkF = 0.72) {
        std::vector<char> s((size_t)w * h);
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) s[(size_t)y * w + x] = solid(x, y);
        const auto on = [&](int x, int y) { return in(x, y) && s[(size_t)y * w + x]; };
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                if (!on(x, y)) continue;
                if (!on(x, y - 1) || !on(x - 1, y))
                    mul(x, y, lightF);
                else if (!on(x, y + 1) || !on(x + 1, y))
                    mul(x, y, darkF);
            }
    }
    // The dark line around the silhouette.
    void ink() {
        std::vector<char> s((size_t)w * h);
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) s[(size_t)y * w + x] = solid(x, y);
        const auto on = [&](int x, int y) { return in(x, y) && s[(size_t)y * w + x]; };
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x)
                if (on(x, y) && !(on(x - 1, y) && on(x + 1, y) && on(x, y - 1) && (on(x, y + 1) || y == h - 1)))
                    put(x, y, kInk);
    }
};

struct Done {
    std::string name;
    Img img;
};
std::string gOutDir;
std::vector<Done> gDone;
int gFailed = 0;

std::vector<uint8_t> bytes(const Img& c) {
    const int W = c.w * kOut, H = c.h * kOut;
    std::vector<uint8_t> out((size_t)W * H * 4);
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x)
            for (int ch = 0; ch < 4; ++ch) {
                const double v = c.px[((size_t)(y / kOut) * c.w + x / kOut) * 4 + ch];
                const double o = ch == 3 ? (v > 0.5 ? 1.0 : v > 0.05 ? v : 0.0) : v;
                out[((size_t)y * W + x) * 4 + ch] = (uint8_t)std::lround(std::clamp(o, 0.0, 1.0) * 255.0);
            }
    return out;
}
// `finish`: grain, bevel and outline (silhouette pictures of the far distance go without).
void save(Img& c, const std::string& name, bool finish = true) {
    if (finish) {
        c.grain((int)name.size() * 31 + name[name.size() / 2]);
        c.bevel();
        c.ink();
    }
    if (mech::writePngRgba(gOutDir + "/" + name + ".png", c.w * kOut, c.h * kOut, bytes(c)))
        gDone.push_back({name, c});
    else {
        std::cerr << "could not write " << gOutDir << "/" << name << ".png\n";
        ++gFailed;
    }
}

// ---- Palette: a frontier town of timber, sheet metal and rust, under a dusty sky ----
const Rgb kTimber{0.55, 0.38, 0.24}, kTimberDark{0.36, 0.24, 0.16}, kPlaster{0.80, 0.72, 0.58}, kRust{0.62, 0.33, 0.20};
const Rgb kSheet{0.50, 0.55, 0.58}, kSheetDark{0.33, 0.37, 0.41}, kRoof{0.56, 0.24, 0.20}, kRoofBlue{0.25, 0.36, 0.48};
const Rgb kGlass{0.98, 0.85, 0.45}, kGlassCold{0.55, 0.78, 0.88}, kStone{0.52, 0.51, 0.50}, kStoneDark{0.36, 0.36, 0.38};
const Rgb kLeaf{0.27, 0.48, 0.25}, kLeafDark{0.17, 0.33, 0.20}, kLeafLight{0.42, 0.62, 0.30}, kBark{0.36, 0.26, 0.19};
const Rgb kCloth{0.82, 0.30, 0.24}, kCream{0.92, 0.88, 0.76}, kYellow{0.93, 0.75, 0.22}, kFire{0.98, 0.62, 0.18};

void window(Img& c, double x, double y, double w, double h, Rgb glass = kGlass) {
    c.rect(x - 1, y - 1, x + w + 1, y + h + 1, kTimberDark);
    c.rect(x, y, x + w, y + h, glass);
    c.rect(x + w * 0.5 - 0.5, y, x + w * 0.5 + 0.5, y + h, kTimberDark);
    c.rect(x, y + h * 0.5 - 0.5, x + w, y + h * 0.5 + 0.5, kTimberDark);
    c.rect(x, y, x + w, y + 2, mix(glass, Rgb{1, 1, 1}, 0.5));
}
void door(Img& c, double x, double y, double w, double h, Rgb col = kTimberDark) {
    c.rect(x - 1, y - 1, x + w + 1, y + h, kInk);
    c.rect(x, y, x + w, y + h, col);
    c.cols(x, y, x + w, y + h, 4, 0.85);
    c.rect(x + w - 4, y + h * 0.5, x + w - 2, y + h * 0.5 + 2, kYellow);
}

// ---- Town ----

void houseSmall() {  // 4 x 3.5 m: a timber cottage with a pitched roof
    Img c(4.0, 3.5);
    const double W = c.w, H = c.h, wallTop = 46;
    c.rect(10, wallTop, W - 10, H, kPlaster);
    c.rows(10, wallTop, W - 10, H, 7, 0.90);
    c.rect(10, H - 10, W - 10, H, kStone);
    c.bricks(10, H - 10, W - 10, H, 10, 5);
    for (double x : {10.0, W - 14.0}) c.rect(x, wallTop, x + 4, H, kTimber);
    c.rect(10, wallTop, W - 10, wallTop + 4, kTimber);
    c.rect(W - 36, 8, W - 24, 40, kStone);  // chimney
    c.bricks(W - 36, 8, W - 24, 40, 6, 4);
    c.poly({{2, wallTop + 2}, {W * 0.5, 4}, {W - 2, wallTop + 2}}, kRoof);
    for (int y = 8; y < wallTop; y += 6)
        for (int x = 0; x < (int)W; ++x) c.mul(x, y, 0.78);
    door(c, W * 0.5 - 9, H - 44, 18, 44);
    window(c, 20, wallTop + 16, 20, 20);
    window(c, W - 40, wallTop + 16, 20, 20);
    save(c, "town_house_small");
}

void houseTall() {  // 3.5 x 5.5 m: two floors of sheet metal, a water tank on the flat roof
    Img c(3.5, 5.5);
    const double W = c.w, H = c.h, top = 40;
    c.rect(8, top, W - 8, H, kSheet);
    c.cols(8, top, W - 8, H, 6, 0.86);
    c.rect(8, top + 62, W - 8, top + 66, kSheetDark);
    c.rect(4, top - 4, W - 4, top + 2, kSheetDark);
    c.rect(20, 10, 56, top - 4, kRust);  // tank
    c.rows(20, 10, 56, top - 4, 9, 0.8);
    c.rect(26, top - 6, 30, top - 2, kInk);
    c.rect(46, top - 6, 50, top - 2, kInk);
    c.rect(W - 26, 16, W - 23, top - 4, kSheetDark);  // aerial
    c.rect(W - 32, 18, W - 17, 20, kSheetDark);
    for (double y : {top + 14.0, top + 78.0}) {
        window(c, 18, y, 22, 26);
        window(c, W - 40, y, 22, 26, kGlassCold);
    }
    c.rect(8, H - 8, W - 8, H, kStoneDark);
    c.rect(W - 14, top + 6, W - 11, H - 8, kRust);  // drain pipe
    save(c, "town_house_tall");
}

void shop() {  // 5 x 3.5 m: a shop front with a striped awning and a hanging sign
    Img c(5.0, 3.5);
    const double W = c.w, H = c.h, top = 22;
    c.rect(6, top, W - 6, H, kTimber);
    c.rows(6, top, W - 6, H, 6, 0.84);
    c.rect(2, top - 6, W - 2, top + 4, kTimberDark);
    c.rect(W * 0.5 - 30, 2, W * 0.5 + 30, top - 4, kCream);  // the sign board: a coin and a gear
    c.rect(W * 0.5 - 30, 2, W * 0.5 + 30, 4, kTimberDark);
    c.ellipse(W * 0.5 - 14, 10, 6, 6, kYellow);
    c.ellipse(W * 0.5 - 14, 10, 3, 3, mix(kYellow, kInk, 0.35));
    c.ellipse(W * 0.5 + 12, 10, 6, 6, kSheetDark);
    c.ellipse(W * 0.5 + 12, 10, 2.5, 2.5, kCream);
    c.rect(16, top + 30, 92, H - 22, kInk);  // the shop window
    c.rect(18, top + 32, 90, H - 24, kGlass);
    c.rect(18, top + 32, 90, top + 35, mix(kGlass, Rgb{1, 1, 1}, 0.5));
    for (double x : {30.0, 50.0, 70.0}) c.rect(x, H - 40, x + 10, H - 24, mix(kRust, kInk, 0.2));  // goods
    door(c, W - 52, H - 50, 24, 50);
    for (int k = 0; k < 10; ++k)  // awning
        c.poly({{6.0 + k * 14.8, top + 6}, {6.0 + (k + 1) * 14.8, top + 6}, {2.0 + (k + 1) * 15.6, top + 26}, {2.0 + k * 15.6, top + 26}},
               k % 2 ? kCream : kCloth);
    c.rect(6, H - 6, W - 6, H, kStoneDark);
    save(c, "town_shop");
}

void garage() {  // 5.5 x 3.5 m: the workshop, a corrugated shed with a half-open roller door
    Img c(5.5, 3.5);
    const double W = c.w, H = c.h, top = 18;
    c.rect(4, top, W - 4, H, kSheet);
    c.cols(4, top, W - 4, H, 5, 0.84);
    c.poly({{0, top + 2}, {W * 0.5, 2}, {W, top + 2}, {W, top + 8}, {0, top + 8}}, kRoofBlue);
    c.rect(22, top + 22, 122, H, kInk);  // the bay
    c.rect(24, top + 24, 120, H, Rgb{0.13, 0.13, 0.16});
    c.rect(24, top + 24, 120, top + 52, kSheetDark);  // the door, rolled half way up
    c.rows(24, top + 24, 120, top + 52, 4, 0.75);
    for (int x = 24; x < 120; x += 12)  // hazard edge
        c.poly({{(double)x, top + 52}, {x + 6.0, top + 52}, {x + 12.0, top + 58}, {x + 6.0, top + 58}}, kYellow);
    c.rect(40, H - 26, 70, H, kRust);  // a tool chest and a tyre inside
    c.rows(40, H - 26, 70, H, 8, 0.7);
    c.ellipse(96, H - 12, 12, 12, Rgb{0.2, 0.2, 0.22});
    c.ellipse(96, H - 12, 5, 5, kSheet);
    door(c, W - 40, H - 46, 20, 46, kRust);
    c.ellipse(W - 30, top + 22, 5, 5, kGlass);  // the lamp over the side door
    c.rect(4, H - 5, W - 4, H, kStoneDark);
    save(c, "town_garage");
}

void stall() {  // 2.5 x 2.2 m: a market stall
    Img c(2.5, 2.2);
    const double W = c.w, H = c.h;
    for (double x : {6.0, W - 9.0}) c.rect(x, 16, x + 3, H, kTimberDark);
    for (int k = 0; k < 8; ++k) c.poly({{2.0 + k * 9.5, 4}, {2.0 + (k + 1) * 9.5, 4}, {(k + 1) * 10.0, 20}, {k * 10.0, 20}}, k % 2 ? kCream : kRoofBlue);
    c.rect(4, H - 30, W - 4, H - 24, kTimber);
    c.rect(8, H - 24, W - 8, H, kTimberDark);
    c.cols(8, H - 24, W - 8, H, 7, 0.85);
    for (double x : {12.0, 30.0, 50.0}) c.ellipse(x + 6, H - 34, 6, 5, x == 30.0 ? kYellow : kCloth);
    save(c, "town_stall");
}

void signPost() {  // 0.8 x 1.6 m: a way sign
    Img c(0.8, 1.6);
    const double W = c.w, H = c.h;
    c.rect(W * 0.5 - 1.5, 10, W * 0.5 + 1.5, H, kTimberDark);
    c.poly({{2, 4}, {W - 8, 4}, {W - 1, 11}, {W - 8, 18}, {2, 18}}, kCream);
    c.rect(6, 10, W - 10, 12, kInk);
    save(c, "town_sign");
}

void lamp() {  // 0.5 x 2.6 m: a street lamp
    Img c(0.5, 2.6);
    const double W = c.w, H = c.h;
    c.rect(W * 0.5 - 1.5, 14, W * 0.5 + 1.5, H, kSheetDark);
    c.rect(W * 0.5 - 4, H - 6, W * 0.5 + 4, H, kSheetDark);
    c.poly({{2, 12}, {W - 2, 12}, {W - 4, 3}, {4, 3}}, kSheetDark);
    c.rect(4, 12, W - 4, 17, kGlass);
    save(c, "town_lamp");
}

void fence() {  // 2 x 0.9 m: a picket fence, made to be placed side by side
    Img c(2.0, 0.9);
    const double W = c.w, H = c.h;
    c.rect(0, 9, W, 12, kTimberDark);
    c.rect(0, 19, W, 22, kTimberDark);
    for (int x = 2; x + 5 < (int)W; x += 8) c.poly({{(double)x, H}, {(double)x, 5}, {x + 2.5, 1}, {x + 5.0, 5}, {x + 5.0, H}}, kTimber);
    save(c, "town_fence");
}

void bench() {  // 1.4 x 0.7 m
    Img c(1.4, 0.7);
    const double W = c.w, H = c.h;
    for (double x : {5.0, W - 8.0}) c.rect(x, 4, x + 3, H, kSheetDark);
    c.rect(2, 3, W - 2, 9, kTimber);
    c.rect(1, 12, W - 1, 16, kTimber);
    save(c, "town_bench");
}

void well() {  // 1.4 x 1.6 m: a stone well under a little roof
    Img c(1.4, 1.6);
    const double W = c.w, H = c.h;
    for (double x : {7.0, W - 10.0}) c.rect(x, 12, x + 3, H - 16, kTimberDark);
    c.poly({{1, 14}, {W * 0.5, 2}, {W - 1, 14}}, kRoof);
    c.rect(W * 0.5 - 0.5, 14, W * 0.5 + 0.5, 26, kInk);
    c.rect(W * 0.5 - 4, 26, W * 0.5 + 4, 32, kTimber);  // bucket
    c.rect(4, H - 18, W - 4, H, kStone);
    c.bricks(4, H - 18, W - 4, H, 9, 5);
    c.rect(3, H - 20, W - 3, H - 16, kStoneDark);
    save(c, "town_well");
}

void barrels() {  // 1.2 x 1.0 m: two barrels
    Img c(1.2, 1.0);
    const double H = c.h;
    const auto barrel = [&](double x, double top, Rgb col) {
        c.ellipse(x + 8, top + 3, 8, 3, mix(col, kInk, 0.3));
        c.rect(x, top + 3, x + 16, H - 2, col);
        c.ellipse(x + 8, H - 3, 8, 3, col);
        c.cols(x, top + 3, x + 16, H, 4, 0.86);
        for (double y : {top + 7.0, H - 8.0}) c.rect(x, y, x + 16, y + 2, kSheetDark);
    };
    barrel(1, 8, kTimber);
    barrel(20, 3, kRust);
    save(c, "town_barrels");
}

void crates() {  // 1.4 x 1.2 m: stacked crates
    Img c(1.4, 1.2);
    const double H = c.h;
    const auto crate = [&](double x, double y, double s) {
        c.rect(x, y, x + s, y + s, kTimber);
        c.rect(x, y, x + s, y + 2, kTimberDark);
        c.rect(x, y + s - 2, x + s, y + s, kTimberDark);
        c.rect(x, y, x + 2, y + s, kTimberDark);
        c.rect(x + s - 2, y, x + s, y + s, kTimberDark);
        c.line(x + 2, y + 2, x + s - 2, y + s - 2, 2, kTimberDark);
    };
    crate(1, H - 18, 18);
    crate(21, H - 22, 22);
    crate(10, H - 34, 16);
    save(c, "town_crates");
}

void board() {  // 1.4 x 1.6 m: a notice board (quests are posted on these)
    Img c(1.4, 1.6);
    const double W = c.w, H = c.h;
    for (double x : {6.0, W - 9.0}) c.rect(x, 8, x + 3, H, kTimberDark);
    c.poly({{0, 8}, {W * 0.5, 1}, {W, 8}}, kTimberDark);
    c.rect(2, 8, W - 2, 36, kTimber);
    c.rect(6, 12, 18, 26, kCream);
    c.rect(21, 11, 31, 22, kCream);
    c.rect(33, 14, 40, 30, kYellow);
    c.rect(22, 25, 30, 32, kCream);
    for (double y : {15.0, 18.0, 21.0}) c.rect(8, y, 16, y + 1, kInk);
    save(c, "town_board");
}

void waterTower() {  // 2.4 x 5 m: a tank on stilts
    Img c(2.4, 5.0);
    const double W = c.w, H = c.h;
    for (double x : {12.0, W - 15.0}) c.rect(x, 56, x + 3, H, kSheetDark);
    c.line(13, 70, W - 13, H - 30, 2, kSheetDark);
    c.line(W - 13, 70, 13, H - 30, 2, kSheetDark);
    c.rect(10, H - 30, W - 10, H - 27, kSheetDark);
    c.rect(4, 18, W - 4, 58, kRust);
    c.cols(4, 18, W - 4, 58, 8, 0.84);
    for (double y : {24.0, 48.0}) c.rect(4, y, W - 4, y + 2, kSheetDark);
    c.poly({{2, 18}, {W * 0.5, 4}, {W - 2, 18}}, kSheetDark);
    save(c, "town_water_tower");
}

// ---- Wilderness ----

void pine() {  // 2.4 x 4.5 m
    Img c(2.4, 4.5);
    const double W = c.w, H = c.h, m = W * 0.5;
    c.rect(m - 3, H - 34, m + 3, H, kBark);
    for (int k = 0; k < 4; ++k) {
        const double top = 2 + k * 26, half = 14 + k * 8;
        c.poly({{m, top}, {m + half, top + 44}, {m - half, top + 44}}, k % 2 ? kLeaf : kLeafDark);
        c.poly({{m, top}, {m - half * 0.2, top + 40}, {m - half, top + 44}}, mix(kLeaf, kLeafLight, 0.5));
    }
    save(c, "wild_pine");
}

void oak() {  // 3.5 x 4 m: a broad tree
    Img c(3.5, 4.0);
    const double W = c.w, H = c.h, m = W * 0.5;
    c.poly({{m - 6, H}, {m - 4, H - 50}, {m - 16, H - 70}, {m - 12, H - 74}, {m, H - 60}, {m + 14, H - 76}, {m + 18, H - 72}, {m + 5, H - 50}, {m + 7, H}}, kBark);
    const double blobs[][3] = {{m, 40, 34}, {m - 26, 54, 24}, {m + 28, 52, 24}, {m - 12, 26, 22}, {m + 16, 28, 22}};
    for (const auto& b : blobs) c.ellipse(b[0], b[1], b[2], b[2] * 0.85, kLeafDark);
    for (const auto& b : blobs) c.ellipse(b[0] - 3, b[1] - 4, b[2] * 0.8, b[2] * 0.62, kLeaf);
    for (const auto& b : blobs) c.ellipse(b[0] - 7, b[1] - 9, b[2] * 0.4, b[2] * 0.28, kLeafLight);
    save(c, "wild_oak");
}

void bush() {  // 1.4 x 0.8 m
    Img c(1.4, 0.8);
    const double W = c.w, H = c.h;
    c.ellipse(W * 0.3, H - 9, 12, 10, kLeafDark);
    c.ellipse(W * 0.68, H - 10, 13, 11, kLeafDark);
    c.ellipse(W * 0.5, H - 14, 13, 11, kLeaf);
    c.ellipse(W * 0.42, H - 18, 6, 4, kLeafLight);
    for (double x : {12.0, 28.0, 34.0}) c.rect(x, H - 14 - (x == 28.0 ? 6 : 0), x + 2, H - 12 - (x == 28.0 ? 6 : 0), kCloth);
    save(c, "wild_bush");
}

void rock(const char* name, double mw, double mh) {
    Img c(mw, mh);
    const double W = c.w, H = c.h;
    c.poly({{1, H}, {W * 0.08, H * 0.45}, {W * 0.32, H * 0.08}, {W * 0.62, 1}, {W * 0.88, H * 0.3}, {W - 1, H}}, kStone);
    c.poly({{W * 0.32, H * 0.08}, {W * 0.62, 1}, {W * 0.5, H * 0.5}, {W * 0.2, H * 0.6}}, mix(kStone, Rgb{1, 1, 1}, 0.18));
    c.poly({{W * 0.62, 1}, {W * 0.88, H * 0.3}, {W - 1, H}, {W * 0.6, H}, {W * 0.5, H * 0.5}}, kStoneDark);
    save(c, name);
}

void tent() {  // 2.4 x 1.6 m
    Img c(2.4, 1.6);
    const double W = c.w, H = c.h, m = W * 0.5;
    c.poly({{2, H}, {m, 4}, {W - 2, H}}, kCream);
    c.poly({{m, 4}, {W - 2, H}, {m + 10, H}}, mix(kCream, kInk, 0.25));
    c.poly({{m - 9, H}, {m, 16}, {m + 9, H}}, Rgb{0.16, 0.14, 0.15});
    c.rect(m - 1, 0, m + 1, 6, kTimberDark);
    save(c, "wild_tent");
}

void campfire() {  // 0.9 x 0.8 m
    Img c(0.9, 0.8);
    const double W = c.w, H = c.h, m = W * 0.5;
    c.line(4, H - 3, W - 5, H - 8, 4, kBark);
    c.line(W - 4, H - 3, 5, H - 8, 4, kTimberDark);
    c.poly({{m - 8, H - 7}, {m - 5, H - 17}, {m - 1, H - 13}, {m + 1, H - 24}, {m + 6, H - 14}, {m + 8, H - 7}}, kFire);
    c.poly({{m - 4, H - 7}, {m, H - 17}, {m + 4, H - 7}}, kYellow);
    for (double x : {3.0, W - 7.0, m - 2.0}) c.ellipse(x + 2, H - 2, 3, 2, kStone);
    save(c, "wild_campfire");
}

void grass() {  // 1 x 0.4 m: a tuft
    Img c(1.0, 0.4);
    const double W = c.w, H = c.h;
    for (int k = 0; k < 11; ++k) {
        const double x = 2 + k * (W - 4) / 10.0, lean = (hash01(k, 3, 7) - 0.5) * 8.0, top = 1 + hash01(k, 5, 9) * 6.0;
        c.poly({{x - 1.5, H}, {x + lean, top}, {x + 1.5, H}}, k % 3 ? kLeaf : kLeafLight);
    }
    save(c, "wild_grass", false);  // blades are too thin for an outline
}

void deadTree() {  // 2 x 3 m: a bare tree
    Img c(2.0, 3.0);
    const double W = c.w, H = c.h, m = W * 0.5;
    c.poly({{m - 5, H}, {m - 3, H - 40}, {m + 3, H - 40}, {m + 5, H}}, kBark);
    c.line(m, H - 40, m - 4, H - 70, 5, kBark);
    c.line(m - 2, H - 54, m - 22, H - 74, 3, kBark);
    c.line(m - 14, H - 66, m - 18, H - 86, 2, kBark);
    c.line(m, H - 46, m + 20, H - 66, 3, kBark);
    c.line(m + 12, H - 58, m + 24, H - 80, 2, kBark);
    c.line(m - 4, H - 70, m + 4, H - 92, 2, kBark);
    save(c, "wild_dead_tree");
}

// ---- The far distance: silhouettes with a haze, for backdrop layers (place them scaled up) ----

void ridge() {  // 8 x 2 m: rolling hills
    Img c(8.0, 2.0);
    const Rgb far{0.42, 0.50, 0.50}, near{0.30, 0.40, 0.36};
    for (int x = 0; x < c.w; ++x) {
        const double u = x / (double)c.w * 2.0 * M_PI;
        const double top1 = c.h * (0.34 + 0.16 * std::sin(u * 2.0 + 0.6) + 0.07 * std::sin(u * 5.0));
        const double top2 = c.h * (0.62 + 0.12 * std::sin(u * 3.0 + 2.1) + 0.05 * std::sin(u * 7.0 + 1.0));
        for (int y = (int)top1; y < c.h; ++y) c.put(x, y, mix(far, near, (y - top1) / (c.h - top1) * 0.5));
        for (int y = (int)top2; y < c.h; ++y) c.put(x, y, mix(near, far, 0.15));
    }
    save(c, "far_ridge", false);
}

void mountains() {  // 8 x 3 m: peaks with snow
    Img c(8.0, 3.0);
    const Rgb rock{0.40, 0.44, 0.54}, shade{0.31, 0.35, 0.46}, snow{0.90, 0.93, 0.97};
    const double W = c.w, H = c.h;
    const double peaks[][2] = {{0.12, 0.42}, {0.30, 0.08}, {0.52, 0.30}, {0.70, 0.02}, {0.90, 0.36}};
    for (const auto& p : peaks) {
        const double px = p[0] * W, py = p[1] * H, half = (H - py) * 0.95;
        c.poly({{px - half, H}, {px, py}, {px + half, H}}, rock);
        c.poly({{px, py}, {px + half, H}, {px + half * 0.15, H}}, shade);
        const double cap = (H - py) * 0.22;
        c.poly({{px - cap * 0.9, py + cap}, {px, py}, {px + cap * 0.9, py + cap}, {px + cap * 0.35, py + cap * 0.75}, {px, py + cap * 1.15}, {px - cap * 0.4, py + cap * 0.8}}, snow);
    }
    save(c, "far_mountains", false);
}

void cloud() {  // 3 x 1.2 m
    Img c(3.0, 1.2);
    const Rgb white{0.95, 0.96, 0.98}, under{0.78, 0.82, 0.90};
    const double W = c.w, H = c.h;
    const double blobs[][3] = {{W * 0.25, H * 0.62, 13}, {W * 0.45, H * 0.42, 17}, {W * 0.66, H * 0.52, 15}, {W * 0.82, H * 0.68, 10}};
    for (const auto& b : blobs) c.ellipse(b[0], b[1] + 3, b[2], b[2] * 0.72, under);
    for (const auto& b : blobs) c.ellipse(b[0], b[1], b[2], b[2] * 0.68, white);
    for (int x = 0; x < c.w; ++x)  // a flat base
        for (int y = (int)(H * 0.86); y < c.h; ++y) c.clear(x, y);
    save(c, "far_cloud", false);
}

void skyline() {  // 6 x 2 m: a distant town, lit windows
    Img c(6.0, 2.0);
    const Rgb wall{0.28, 0.31, 0.40}, lit{0.98, 0.84, 0.46};
    const double H = c.h;
    double x = 2;
    for (int k = 0; x < c.w - 6; ++k) {
        const double w = 10 + hash01(k, 1, 4) * 16, h = 14 + hash01(k, 2, 4) * (H - 22);
        c.rect(x, H - h, x + w, H, mix(wall, Rgb{0.2, 0.22, 0.3}, hash01(k, 3, 4) * 0.5));
        if (k % 3 == 0) c.poly({{x - 1, H - h}, {x + w * 0.5, H - h - 6}, {x + w + 1, H - h}}, Rgb{0.24, 0.24, 0.32});
        for (double wy = H - h + 4; wy < H - 5; wy += 7)
            for (double wx = x + 3; wx < x + w - 3; wx += 6)
                if (hash01((int)wx, (int)wy, 11) > 0.55) c.rect(wx, wy, wx + 2, wy + 3, lit);
        x += w + (hash01(k, 5, 4) > 0.7 ? 4 : 0);
    }
    save(c, "far_skyline", false);
}

// Every picture on one sheet, three times enlarged, on a mid grey so outlines and light pixels show.
bool writeSheet(const std::string& path) {
    const int scale = 3, pad = 6, sheetW = 1500;
    int x = pad, y = pad, rowH = 0, total = 0;
    std::vector<std::pair<int, int>> at;
    for (const Done& d : gDone) {
        if (x + d.img.w * scale + pad > sheetW) x = pad, y += rowH + pad, rowH = 0;
        at.push_back({x, y});
        x += d.img.w * scale + pad;
        rowH = std::max(rowH, d.img.h * scale);
        total = y + rowH + pad;
    }
    std::vector<uint8_t> rgb((size_t)sheetW * total * 3, 96);
    for (size_t k = 0; k < gDone.size(); ++k) {
        const Img& c = gDone[k].img;
        for (int py = 0; py < c.h * scale; ++py)
            for (int px = 0; px < c.w * scale; ++px) {
                const double* p = &c.px[((size_t)(py / scale) * c.w + px / scale) * 4];
                uint8_t* o = &rgb[((size_t)(at[k].second + py) * sheetW + at[k].first + px) * 3];
                for (int ch = 0; ch < 3; ++ch) o[ch] = (uint8_t)std::lround((p[ch] * p[3] + (96.0 / 255.0) * (1.0 - p[3])) * 255.0);
            }
    }
    return mech::writePngRgb(path, sheetW, total, rgb);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: gen_scenery_sprites OUT_DIR [--sheet FILE]\n";
        return 2;
    }
    gOutDir = argv[1];
    houseSmall();
    houseTall();
    shop();
    garage();
    stall();
    signPost();
    lamp();
    fence();
    bench();
    well();
    barrels();
    crates();
    board();
    waterTower();
    pine();
    oak();
    bush();
    rock("wild_rock", 1.0, 0.6);
    rock("wild_boulder", 2.4, 1.6);
    tent();
    campfire();
    grass();
    deadTree();
    ridge();
    mountains();
    cloud();
    skyline();
    std::cout << gDone.size() << " pictures written to " << gOutDir << "\n";
    for (int i = 2; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--sheet") {
            if (!writeSheet(argv[i + 1])) {
                std::cerr << "could not write " << argv[i + 1] << "\n";
                return 1;
            }
            std::cout << "sheet: " << argv[i + 1] << "\n";
        }
    return gFailed ? 1 : 0;
}
