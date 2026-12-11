// Draws the biome tilesets: gfx/<name>_tileset.png (the atlas) and gfx/<name>_biome.json (how the
// renderer uses it: sky, sun, backdrop layers, ground decor; see render/tileset.h). Procedural pixel
// art, to be replaced by real art file by file. Not part of the game:
//
//   cmake --build --preset windows-debug --target gen_biome_tilesets
//   build/windows-debug/gen_biome_tilesets gfx [NAME]
//
// The underground tileset is older than this tool (gfx/underground_tileset.png, made by
// tools/gen_underground_tileset.py, kept for reference) and has no descriptor: it gets the renderer's corridor defaults.
//
// Atlas, 64 px per metre. The top-left 256x256 are the standard regions, sliced by
// src/render/tileset.cpp (keep in sync); each tiles seamlessly with itself:
//   rim         (  0,  0) 128x16  walkway edge drawn along terrain surfaces (top row = surface)
//   wall        (128,  0)  32x16  edge trim for vertical faces (same orientation as rim)
//   crate       (160,  0)  32x32  obstacle boxes
//   deep        (192,  0)  64x32  backfill below the panel band
//   plate       (  0, 16) 128x16  thin obstacles (beams, slabs)
//   panel       (  0, 32) 128x96  main fill under the surface
//   background  (128, 32) 128x96  back wall (biomes with one) / backdrop without the 2.5D look
//   top         (  0,128) 128x32  walkway top face seen from above (row 0 = far edge, row 31 = near edge)
//   side        (128,128)  32x32  extruded obstacle / step side faces
//   pillar      (160,128)  32x128 a column, transparent around it, tiles vertically
//   foreground  (192,128)  64x128 near-camera silhouettes, tile vertically
//   farwall     (  0,160) 128x64  distant wall
// Everything outside that square is the biome's own: the pictures its descriptor names by "rect".
#include "util/png_writer.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Rgb {
    double r, g, b;
};
using Ramp = std::vector<Rgb>;  // the tones of one material, dark to light
Rgb pick(const Ramp& ramp, int i) { return ramp[(size_t)std::clamp(i, 0, (int)ramp.size() - 1)]; }
Rgb mix(Rgb a, Rgb b, double t) { return Rgb{a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t}; }
Ramp toward(const Ramp& ramp, Rgb c, double t) {  // a ramp seen through haze
    Ramp out;
    for (const Rgb& k : ramp) out.push_back(mix(k, c, t));
    return out;
}

struct Img {
    int w, h;
    std::vector<uint8_t> px;
    Img(int w_, int h_) : w(w_), h(h_), px((size_t)w_ * h_ * 4, 0) {}
    bool in(int x, int y) const { return x >= 0 && y >= 0 && x < w && y < h; }
    bool solid(int x, int y) const { return in(x, y) && px[((size_t)y * w + x) * 4 + 3] > 0; }
    void set(int x, int y, Rgb c, int alpha = 255) {
        if (!in(x, y)) return;
        uint8_t* p = &px[((size_t)y * w + x) * 4];
        p[0] = (uint8_t)std::lround(std::clamp(c.r, 0.0, 1.0) * 255.0);
        p[1] = (uint8_t)std::lround(std::clamp(c.g, 0.0, 1.0) * 255.0);
        p[2] = (uint8_t)std::lround(std::clamp(c.b, 0.0, 1.0) * 255.0);
        p[3] = (uint8_t)alpha;
    }
    void setWrap(int x, int y, Rgb c, int alpha = 255) { set(((x % w) + w) % w, y, c, alpha); }
    void blit(const Img& src, int x0, int y0) {
        for (int y = 0; y < src.h; ++y)
            for (int x = 0; x < src.w; ++x)
                if (in(x0 + x, y0 + y))
                    std::copy_n(&src.px[((size_t)y * src.w + x) * 4], 4, &px[((size_t)(y0 + y) * w + x0 + x) * 4]);
    }
};

uint32_t hashInt(int x, int y, int seed) {
    uint32_t n = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u + (uint32_t)seed * 2246822519u;
    n = (n ^ (n >> 13)) * 1274126177u;
    return n ^ (n >> 16);
}
double rnd(int x, int y, int seed) { return (hashInt(x, y, seed) & 0xFFFFFF) / 16777216.0; }  // 0..1, the same every run
int wrapInt(int v, int n) { return ((v % n) + n) % n; }
// Smooth noise 0..1 that repeats every perX x perY pixels (cell = the size of its blobs).
double pnoise(double x, double y, int cell, int perX, int perY, int seed) {
    const int nx = std::max(1, perX / cell), ny = std::max(1, perY / cell);
    const double fx = x / cell, fy = y / cell;
    const int ix = (int)std::floor(fx), iy = (int)std::floor(fy);
    const double tx = fx - ix, ty = fy - iy, sx = tx * tx * (3 - 2 * tx), sy = ty * ty * (3 - 2 * ty);
    const auto v = [&](int i, int j) { return rnd(wrapInt(i, nx), wrapInt(j, ny), seed); };
    return (v(ix, iy) * (1 - sx) + v(ix + 1, iy) * sx) * (1 - sy) + (v(ix, iy + 1) * (1 - sx) + v(ix + 1, iy + 1) * sx) * sy;
}
double wave(double x, int period, int k, double phase) { return std::sin(2 * kPi * k * x / period + phase); }
double wrapDist(double x, double c, int period) {  // signed distance from c on a ring
    double d = std::fmod(x - c, period);
    if (d > period * 0.5) d -= period;
    if (d < -period * 0.5) d += period;
    return d;
}
void line(Img& img, double x0, double y0, double x1, double y1, Rgb c, bool thick = false) {
    const int n = (int)std::max(std::fabs(x1 - x0), std::fabs(y1 - y0)) + 1;
    for (int i = 0; i <= n; ++i) {
        const int x = (int)std::lround(x0 + (x1 - x0) * i / n), y = (int)std::lround(y0 + (y1 - y0) * i / n);
        img.set(x, y, c);
        if (thick) img.set(x + 1, y, c);
    }
}

// What a biome is made of. The standard regions are drawn from these, so a new biome is mostly a palette.
struct Theme {
    Ramp ground;  // 5 tones: the loose stuff on top (sand, snow, ash, dirt)
    Ramp rock;  // 6 tones: what is under it (sandstone, ice, basalt, packed scrap)
    Ramp deep;  // 3 tones: far below the surface
    Ramp block;  // 5 tones: built things (obstacles, slabs, columns)
    double wobble = 1.0;  // how wavy the layers of the rock are
    bool glowCracks = false;  // cracks in the rock glow (lava)
    Rgb glow{1.0, 0.6, 0.15};
    int seed = 1;
};

// Layered rock: the tone (0..5) of pixel x,y in a picture that repeats every W pixels across and 96 down.
int strata(int x, int y, int W, int seed, double wobble) {
    static const int thick[] = {7, 5, 10, 4, 8, 12, 6, 9, 5, 11, 8, 11};
    static const int tone[] = {3, 4, 3, 2, 3, 4, 2, 3, 1, 3, 2, 3};
    const double yy = y + wobble * (1.6 * wave(x, W, 1, seed) + 1.1 * wave(x, W, 3, 1.7 * seed)) +
                      (pnoise(x, y, 8, W, 96, seed) - 0.5) * 1.6 * wobble;
    const int yi = wrapInt((int)std::floor(yy), 96);
    int k = 0, top = 0;
    while (yi >= top + thick[k]) top += thick[k++];
    int t = tone[k];
    if (yi == top)
        t += 1;  // the lit lip of a layer
    else if (yi == top + thick[k] - 1)
        t -= 1;  // the shade under it
    const double r = rnd(x, y, seed + 40);
    if (r > 0.94)
        t -= 1;
    else if (r < 0.05)
        t += 1;
    return std::clamp(t, 0, 5);
}

Img drawPanel(const Theme& th) {
    Img img(128, 96);
    for (int y = 0; y < 96; ++y)
        for (int x = 0; x < 128; ++x) {
            int t = strata(x, y, 128, th.seed, th.wobble);
            if (y > 62) t -= 1;  // darker towards the backfill
            if (y > 84) t -= 1;
            img.set(x, y, pick(th.rock, t));
        }
    for (int k = 0; k < 7; ++k) {  // cracks
        double x = rnd(k, 1, th.seed) * 128;
        const int y0 = (int)(rnd(k, 2, th.seed) * 60), len = 10 + (int)(rnd(k, 3, th.seed) * 26);
        for (int y = y0; y < std::min(96, y0 + len); ++y) {
            x += rnd(k, y, th.seed + 9) < 0.3 ? -1 : rnd(k, y, th.seed + 9) > 0.7 ? 1 : 0;
            img.setWrap((int)x, y, th.glowCracks ? th.glow : pick(th.rock, 0));
            if (th.glowCracks) img.setWrap((int)x + 1, y, mix(th.glow, pick(th.rock, 1), 0.6));
        }
    }
    for (int k = 0; k < 9; ++k) {  // stones set in the rock
        const int x = (int)(rnd(k, 5, th.seed) * 128), y = 6 + (int)(rnd(k, 6, th.seed) * 70);
        for (int dx = 0; dx < 3; ++dx) {
            img.setWrap(x + dx, y, pick(th.rock, 5));
            img.setWrap(x + dx, y + 1, pick(th.rock, dx == 2 ? 2 : 4));
            img.setWrap(x + dx, y + 2, pick(th.rock, 1));
        }
    }
    return img;
}

Img drawDeep(const Theme& th) {
    Img img(64, 32);
    for (int y = 0; y < 32; ++y)
        for (int x = 0; x < 64; ++x) {
            const int yy = wrapInt(y + (int)std::lround(1.4 * wave(x, 64, 1, 0.7) + wave(x, 64, 2, 2.0)), 32);
            int t = 1;
            if (yy == 0 || yy == 9 || yy == 19 || yy == 26) t = 0;
            if (pnoise(x, y, 8, 64, 32, th.seed + 3) > 0.66) t += 1;
            if (rnd(x, y, th.seed + 5) > 0.95) t -= 1;
            img.set(x, y, pick(th.deep, t));
        }
    return img;
}

// The walkway's edge: the loose ground on top, a ledge of rock under it, then a shadow that fades out
// (the panel shows through below).
Img drawRim(const Theme& th) {
    Img img(128, 16);
    for (int x = 0; x < 128; ++x) {
        const int gb = 4 + (int)std::lround(1.5 * wave(x, 128, 2, 1.0) + 1.2 * wave(x, 128, 5, 2.0)) + (rnd(x / 3, 0, th.seed) > 0.7);
        const int lb = gb + 3 + (int)std::lround(1.5 * wave(x, 128, 3, 4.0)) + (rnd(x / 2, 1, th.seed) > 0.6);
        for (int y = 0; y < 16; ++y) {
            const double r = rnd(x, y, th.seed + 11);
            if (y == 0)
                img.set(x, y, pick(th.ground, 4));
            else if (y < gb - 1)
                img.set(x, y, pick(th.ground, r > 0.8 ? 4 : r < 0.25 ? 2 : 3));
            else if (y == gb - 1)
                img.set(x, y, pick(th.ground, 1));
            else if (y == gb)
                img.set(x, y, pick(th.rock, 5));
            else if (y < lb - 1)
                img.set(x, y, pick(th.rock, r > 0.75 ? 3 : 4));
            else if (y == lb - 1)
                img.set(x, y, pick(th.rock, 2));
            else if (y == lb)
                img.set(x, y, Rgb{0, 0, 0}, 120);
            else if (y == lb + 1)
                img.set(x, y, Rgb{0, 0, 0}, 55);
        }
    }
    return img;
}

Img drawWall(const Theme& th) {
    Img img(32, 16);
    for (int x = 0; x < 32; ++x) {
        const int tb = 5 + (int)std::lround(1.5 * wave(x, 32, 1, 1.0)) + (rnd(x / 2, 3, th.seed) > 0.6);
        for (int y = 0; y < 16; ++y) {
            const double r = rnd(x, y, th.seed + 13);
            if (y == 0)
                img.set(x, y, pick(th.rock, 5));
            else if (y < tb - 1)
                img.set(x, y, pick(th.rock, r > 0.7 ? 3 : 4));
            else if (y == tb - 1)
                img.set(x, y, pick(th.rock, 2));
            else if (y == tb)
                img.set(x, y, Rgb{0, 0, 0}, 110);
            else if (y == tb + 1)
                img.set(x, y, Rgb{0, 0, 0}, 50);
        }
    }
    return img;
}

// A dressed block with a bevel: dark joint, lit top and left, shaded bottom and right.
void blockRect(Img& img, int x0, int y0, int x1, int y1, const Ramp& ramp, int seed) {
    for (int y = y0; y < y1; ++y)
        for (int x = x0; x < x1; ++x) {
            int t = 3;
            if (x == x0 || y == y0 || x == x1 - 1 || y == y1 - 1)
                t = 0;
            else if (y == y0 + 1 || x == x0 + 1)
                t = 4;
            else if (y == y1 - 2 || x == x1 - 2)
                t = 1;
            else if (rnd(x, y, seed) > 0.88)
                t = 2;
            img.set(x, y, pick(ramp, t));
        }
}

Img drawCrate(const Theme& th) {
    Img img(32, 32);
    blockRect(img, 0, 0, 32, 32, th.block, th.seed + 20);
    for (int k = 7; k < 25; ++k) {  // a carved frame
        for (const auto& p : {std::pair<int, int>{k, 7}, {k, 24}, {7, k}, {24, k}}) img.set(p.first, p.second, pick(th.block, 1));
        for (const auto& p : {std::pair<int, int>{k, 8}, {8, k}})
            if (k > 7 && k < 24) img.set(p.first, p.second, pick(th.block, 4));
    }
    for (int y = 11; y < 21; ++y)  // and a sign in it
        for (int x = 11; x < 21; ++x) {
            const double d = std::fabs(x - 15.5) + std::fabs(y - 15.5);
            if (d < 5 && d > 2.5) img.set(x, y, pick(th.block, 1));
        }
    for (const auto& p : {std::pair<int, int>{1, 1}, {2, 1}, {1, 2}, {30, 30}, {29, 30}, {30, 29}, {30, 1}})  // chipped corners
        img.set(p.first, p.second, pick(th.block, 2));
    return img;
}

Img drawPlate(const Theme& th) {
    Img img(128, 16);
    for (int y = 0; y < 16; ++y)
        for (int x = 0; x < 128; ++x) {
            const double r = rnd(x, y, th.seed + 22);
            int t = y == 0 ? 4 : y == 1 ? (r > 0.5 ? 4 : 3) : y < 13 ? (r > 0.9 ? 2 : 3) : y == 13 ? 2 : y == 14 ? 1 : 0;
            if (x % 32 == 0) t = 0;  // joints
            if (x % 32 == 1 && y > 0 && y < 14) t = 4;
            img.set(x, y, pick(th.block, t));
            if (y < 2 && r > 0.62) img.set(x, y, pick(th.ground, 3));  // the ground's dust lies on it
        }
    for (int k = 0; k < 4; ++k) {  // cracks
        int x = 6 + (int)(rnd(k, 7, th.seed) * 116);
        for (int y = 2; y < 9 + (int)(rnd(k, 8, th.seed) * 5); ++y) {
            x += rnd(k, y, th.seed + 23) < 0.35 ? -1 : rnd(k, y, th.seed + 23) > 0.7 ? 1 : 0;
            img.setWrap(x, y, pick(th.block, 1));
        }
    }
    return img;
}

Img drawBackground(const Theme& th, int w, int h, int darker) {
    Img img(w, h);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            int t = strata(x, y * 96 / h, w, th.seed + 4, th.wobble * 1.4) - darker;
            if (pnoise(x, 0, 4, w, 4, th.seed + 6) > 0.68) t -= 1;  // gullies running down it
            img.set(x, y, pick(th.rock, std::max(0, t)));
        }
    return img;
}

Img drawTop(const Theme& th) {
    Img img(128, 32);
    for (int y = 0; y < 32; ++y)
        for (int x = 0; x < 128; ++x) {
            const double v = std::sin(2 * kPi * y / 7.0 + 1.3 * wave(x, 128, 2, y * 0.21));  // wind ripples
            int t = v > 0.72 ? 2 : v < -0.82 ? 4 : 3;
            if (y < 3) t = std::min(t, 2);
            if (y > 28) t = std::max(t, 3);
            if (y == 31) t = 4;
            img.set(x, y, pick(th.ground, t));
        }
    for (int k = 0; k < 7; ++k) {  // pebbles
        const int x = (int)(rnd(k, 9, th.seed) * 126), y = 4 + (int)(rnd(k, 10, th.seed) * 22);
        img.set(x, y, pick(th.rock, 3));
        img.set(x + 1, y, pick(th.rock, 4));
        img.set(x, y + 1, pick(th.ground, 1));
        img.set(x + 1, y + 1, pick(th.ground, 1));
    }
    return img;
}

Img drawSide(const Theme& th) {
    Img img(32, 32);
    for (int y = 0; y < 32; ++y)
        for (int x = 0; x < 32; ++x) img.set(x, y, pick(th.rock, std::max(0, strata(x, y * 3, 32, th.seed + 7, 0.6) - 1)));
    return img;
}

// A fluted column: its tone (0..4) at u along it (0 = foot) and v across (-hw..hw), -1 outside.
// The top end is broken off.
int columnTone(double u, double v, double hw, double len, int seed, double drumLen = 22.0) {
    if (u < 0 || std::fabs(v) > hw) return -1;
    if (u > len - 5.0 * rnd((int)std::floor((v + hw) / 2), 0, seed)) return -1;
    if (std::fabs(v) > hw - 1) return 0;
    const double drum = std::fmod(u, drumLen);
    if (drum < 1) return 0;  // joints between the drums
    if (drum < 2) return 4;
    const double f = (v + hw) / (2 * hw);
    int t = f < 0.15 ? 3 : f < 0.42 ? 4 : f < 0.62 ? 3 : f < 0.85 ? 2 : 1;
    if (wrapInt((int)std::floor(v + hw), 4) == 0) t -= 1;  // flutes
    return std::max(0, t);
}
// The column standing at (bx, by), leaning `lean` radians to the right.
void drawColumn(Img& img, double bx, double by, double hw, double len, double lean, const Ramp& ramp, int seed) {
    const double c = std::cos(lean), s = std::sin(lean);
    for (int y = 0; y < img.h; ++y)
        for (int x = 0; x < img.w; ++x) {
            const double dx = x + 0.5 - bx, dy = by - (y + 0.5);
            const int t = columnTone(dx * s + dy * c, dx * c - dy * s, hw, len, seed);
            if (t >= 0) img.set(x, y, pick(ramp, t));
        }
}

Img drawPillar(const Theme& th) {
    Img img(32, 128);
    for (int y = 0; y < 128; ++y)
        for (int x = 0; x < 32; ++x) {
            const int t = columnTone(127.5 - y, x + 0.5 - 16, 9, 1e9, th.seed, 32.0);  // 4 drums = one repeat
            if (t >= 0) img.set(x, y, pick(th.block, t));
        }
    return img;
}

// A skyline: rolling ground with mesas, spires and cones standing on it.
struct Feature {
    enum Kind { Mesa, Spire, Cone };
    Kind kind;
    double c, w, h;  // centre, width, height (pixels)
    double slope = 10;  // Mesa: how far its cliffs spread at the foot
    double holeY = 0, holeRx = 0, holeRy = 0;  // an arch through it (centre height, radii)
};
// rock: shade, mid, lit, rim. ground: body, crest. `layers` > 0 draws rock layers that far apart.
Img drawRidge(int W, int H, const std::vector<Feature>& features, double base, double amp, const Ramp& rock,
              const Ramp& ground, int layers, int seed) {
    Img img(W, H);
    for (int x = 0; x < W; ++x) {
        const double baseH = base + amp * (0.6 * wave(x, W, 1, seed) + 0.4 * wave(x, W, 3, 2.0 * seed));
        double top = 0;
        int owner = -1;
        for (size_t k = 0; k < features.size(); ++k) {
            const Feature& f = features[k];
            const double d = std::fabs(wrapDist(x, f.c, W)), half = f.w * 0.5;
            double t = 0;
            if (f.kind == Feature::Mesa) {
                const double ledge = std::floor(pnoise(x, 0, 6, W, 6, seed + (int)k) * 3.0);
                if (d <= half)
                    t = f.h - ledge;
                else if (d <= half + f.slope)
                    t = f.h * (1.0 - std::ceil((d - half) / f.slope * 4.0) / 4.0 * 0.85) - ledge;  // terraces
            } else if (f.kind == Feature::Spire) {
                if (d < half) t = f.h * (1.0 - std::pow(d / half, 1.6)) + 3.0 * pnoise(x, 0, 3, W, 3, seed + 7 + (int)k) - 2.0;
            } else {
                if (d < half) t = f.h * (1.0 - d / half) + 3.0 * pnoise(x, 0, 4, W, 4, seed + 9 + (int)k) - 2.0;
            }
            if (t > top) top = t, owner = (int)k;
        }
        const int height = (int)std::lround(std::max(top, baseH)), groundH = (int)std::lround(baseH);
        for (int yb = 0; yb < std::min(H, height); ++yb) {  // yb = height above the picture's bottom
            const int y = H - 1 - yb;
            if (yb < groundH) {
                img.set(x, y, pick(ground, yb == groundH - 1 && height == groundH ? 1 : 0));
                continue;
            }
            const Feature& f = features[(size_t)owner];
            const double dx = wrapDist(x, f.c, W);
            if (f.holeRx > 0) {
                const double ex = dx / f.holeRx, ey = (yb - f.holeY) / f.holeRy;
                if (ex * ex + ey * ey < 1.0) continue;
            }
            const double side = dx / (f.w * 0.5);
            int t = side < -0.15 ? 2 : side < 0.4 ? 1 : 0;
            if (yb == height - 1)
                t = 3;
            else if (layers > 0 && wrapInt(yb + (int)std::lround(1.5 * wave(x, W, 4, owner)), layers) == 0)
                t -= 1;
            else if (rnd(x / 2, owner, seed + 30) > 0.8)
                t -= 1;  // gullies
            img.set(x, y, pick(rock, std::max(0, t)));
        }
    }
    return img;
}

// Dunes (or drifts): lit on the side facing the sun (left), shaded on the other. ground: 5 tones;
// below the crests everything is ground[3], the colour to fill with under the picture.
Img drawDunes(int W, int H, const Ramp& ground, int seed) {
    Img img(W, H);
    const auto height = [&](int x) {
        return H * 0.5 + H * 0.24 * wave(x, W, 1, 0.4 + seed) + H * 0.13 * wave(x, W, 2, 2.0 + seed) + H * 0.06 * wave(x, W, 5, 1.0);
    };
    for (int x = 0; x < W; ++x) {
        const int h = (int)std::lround(height(x));
        const bool lit = height(x + 1) > height(x - 1);
        for (int yb = 0; yb < std::min(H, h); ++yb) {
            const int d = h - 1 - yb;
            const int t = d == 0 ? 4 : lit ? (d < 3 ? 4 : 3) : (d < 9 ? 2 : 3);
            img.set(x, H - 1 - yb, pick(ground, t));
        }
    }
    return img;
}

// Heaped clouds with flat bottoms. tones: shade, body, lit.
Img drawClouds(int W, int H, const Ramp& tones, int seed, int alpha = 255) {
    struct Puff {
        double x, y, r, base, tall;
    };
    Img img(W, H);
    std::vector<Puff> puffs;
    for (int c = 0; c < 5; ++c) {
        const double cx = (c + 0.2 + 0.6 * rnd(c, 0, seed)) * W / 5.0, base = H - 5 - rnd(c, 1, seed) * 16;
        const int n = 4 + (int)(rnd(c, 2, seed) * 3);
        double tall = 0;
        const size_t first = puffs.size();
        for (int j = 0; j < n; ++j) {
            const double off = j - (n - 1) * 0.5;
            const double r = (7 + rnd(c, 10 + j, seed) * 8) * (1.0 - std::fabs(off) / (n * 0.5 + 1.0) * 0.6);
            puffs.push_back({cx + off * 9 + rnd(c, 20 + j, seed) * 4, base - r * 0.55, r, base, 0});
            tall = std::max(tall, r * 1.55);
        }
        for (size_t k = first; k < puffs.size(); ++k) puffs[k].tall = tall;
    }
    const auto inside = [&](int x, int y, const Puff** hit) {
        for (const Puff& p : puffs) {
            const double dx = wrapDist(x + 0.5, p.x, W), dy = y + 0.5 - p.y;
            if (y < p.base && dx * dx + dy * dy <= p.r * p.r) {
                if (hit) *hit = &p;
                return true;
            }
        }
        return false;
    };
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
            const Puff* p = nullptr;
            if (!inside(x, y, &p)) continue;
            const double up = (p->base - y) / p->tall;
            int t = up > 0.45 ? 2 : up > 0.14 ? 1 : 0;
            if (!inside(x - 1, y - 1, nullptr)) t = 2;  // the sun on its upper left edge
            img.set(x, y, pick(tones, t), alpha);
        }
    return img;
}

// A dry bush: twigs fanning out of one root.
void drawBush(Img& img, double bx, double by, double size, int twigs, const Ramp& tones, int seed, bool thick) {
    for (int k = 0; k < twigs; ++k) {
        const double a = kPi * (0.12 + 0.76 * (k + rnd(k, 0, seed) * 0.6) / twigs), len = size * (0.6 + 0.4 * rnd(k, 1, seed));
        const double mx = bx + std::cos(a) * len * 0.55, my = by - std::sin(a) * len * 0.55;
        const double a2 = a + (rnd(k, 2, seed) - 0.5) * 0.9;
        line(img, bx, by, mx, my, pick(tones, 0), thick);
        line(img, mx, my, mx + std::cos(a2) * len * 0.45, my - std::sin(a2) * len * 0.45, pick(tones, 1), thick);
        const double a3 = a - (rnd(k, 3, seed) - 0.3) * 0.8;
        line(img, mx, my, mx + std::cos(a3) * len * 0.3, my - std::sin(a3) * len * 0.3, pick(tones, 1), false);
    }
}
// A boulder sitting on the picture's bottom edge. ramp: 6 rock tones.
void drawRock(Img& img, double cx, double rx, double ry, const Ramp& ramp, int seed) {
    for (int y = 0; y < img.h; ++y)
        for (int x = 0; x < img.w; ++x) {
            const double ex = (x + 0.5 - cx) / rx, ey = (img.h - (y + 0.5)) / ry;
            const double d = ex * ex + ey * ey + (pnoise(x, y, 4, 64, 64, seed) - 0.5) * 0.3;
            if (d > 1.0) continue;
            int t = d > 0.82 ? 0 : (ex * 0.7 - ey * 0.9) < -0.55 ? 5 : (ex * 0.7 - ey * 0.9) < -0.1 ? 4 : (ex * 0.7 - ey * 0.9) < 0.35 ? 3 : 2;
            if (y == img.h - 1) t = 1;
            img.set(x, y, pick(ramp, t));
        }
}
// Round-ended strokes (a cactus, pipes): dark edge, lit on the left. tones: edge, body, lit.
struct Stroke {
    double x0, y0, x1, y1, r;
};
void drawStrokes(Img& img, const std::vector<Stroke>& strokes, const Ramp& tones) {
    for (int y = 0; y < img.h; ++y)
        for (int x = 0; x < img.w; ++x) {
            double best = 1e9, side = 0;
            for (const Stroke& s : strokes) {
                const double vx = s.x1 - s.x0, vy = s.y1 - s.y0, len2 = vx * vx + vy * vy;
                const double t = len2 > 0 ? std::clamp(((x + 0.5 - s.x0) * vx + (y + 0.5 - s.y0) * vy) / len2, 0.0, 1.0) : 0.0;
                const double dx = x + 0.5 - (s.x0 + vx * t), dy = y + 0.5 - (s.y0 + vy * t);
                const double d = std::hypot(dx, dy) - s.r;
                if (d < best) best = d, side = (dx - dy * 0.5) / s.r;
            }
            if (best > 0) continue;
            img.set(x, y, pick(tones, best > -1.0 ? 0 : side < -0.25 ? 2 : 1));
        }
}

// ---- Descriptor ----

struct Rect {
    int x, y, w, h;
};
std::string arr(std::initializer_list<double> v) {
    std::ostringstream o;
    o << "[";
    for (auto it = v.begin(); it != v.end(); ++it) o << (it == v.begin() ? "" : ", ") << *it;
    o << "]";
    return o.str();
}
std::string col(Rgb c) { return arr({std::round(c.r * 1000) / 1000, std::round(c.g * 1000) / 1000, std::round(c.b * 1000) / 1000}); }
std::string rectOf(const Rect& r) { return "\"rect\": " + arr({(double)r.x, (double)r.y, (double)r.w, (double)r.h}); }

struct Biome {
    std::string name;
    Img atlas{512, 512};
    std::vector<std::string> head, layers, decor;  // lines of the descriptor
    explicit Biome(std::string n) : name(std::move(n)) {}
    Rect place(const Img& img, int x, int y) {
        atlas.blit(img, x, y);
        return Rect{x, y, img.w, img.h};
    }
    void standard(const Theme& th) {
        place(drawRim(th), 0, 0);
        place(drawWall(th), 128, 0);
        place(drawCrate(th), 160, 0);
        place(drawDeep(th), 192, 0);
        place(drawPlate(th), 0, 16);
        place(drawPanel(th), 0, 32);
        place(drawBackground(th, 128, 96, 1), 128, 32);
        place(drawTop(th), 0, 128);
        place(drawSide(th), 128, 128);
        place(drawPillar(th), 160, 128);
        place(drawBackground(th, 128, 64, 3), 0, 160);
    }
    // A skyline strip and the colour under it.
    void strip(const Rect& r, double speed, double scale, double y, const std::string& more = "") {
        layers.push_back("{\"kind\": \"strip\", " + rectOf(r) + ", \"speed\": " + std::to_string(speed) + ", \"scale\": " +
                         std::to_string(scale) + ", \"y\": " + std::to_string(y) + more + "}");
    }
    void props(const Rect& r, double speed, double scale, double y, double gap, double jitter, double skip, int seed,
               const std::string& more = "") {
        layers.push_back("{\"kind\": \"props\", " + rectOf(r) + ", \"speed\": " + std::to_string(speed) + ", \"scale\": " +
                         std::to_string(scale) + ", \"y\": " + std::to_string(y) + ", \"gap\": " + std::to_string(gap) +
                         ", \"jitter\": " + std::to_string(jitter) + ", \"skip\": " + std::to_string(skip) +
                         ", \"seed\": " + std::to_string(seed) + more + "}");
    }
    void stand(const Rect& r, bool front, double scale, double gap, double jitter, double skip, int seed, double sink = 0.03) {
        decor.push_back("{" + rectOf(r) + ", \"edge\": \"" + (front ? "front" : "back") + "\", \"scale\": " +
                        std::to_string(scale) + ", \"gap\": " + std::to_string(gap) + ", \"jitter\": " + std::to_string(jitter) +
                        ", \"skip\": " + std::to_string(skip) + ", \"seed\": " + std::to_string(seed) + ", \"sink\": " +
                        std::to_string(sink) + "}");
    }
    bool write(const std::string& dir) const {
        const std::string png = dir + "/" + name + "_tileset.png", json = dir + "/" + name + "_biome.json";
        if (!mech::writePngRgba(png, atlas.w, atlas.h, atlas.px)) {
            std::cerr << "could not write " << png << "\n";
            return false;
        }
        std::ofstream f(json, std::ios::binary);
        f << "{\n";
        for (const std::string& l : head) f << "  " << l << ",\n";
        f << "  \"layers\": [\n";
        for (size_t i = 0; i < layers.size(); ++i) f << "    " << layers[i] << (i + 1 < layers.size() ? ",\n" : "\n");
        f << "  ],\n  \"decor\": [\n";
        for (size_t i = 0; i < decor.size(); ++i) f << "    " << decor[i] << (i + 1 < decor.size() ? ",\n" : "\n");
        f << "  ]\n}\n";
        if (!f) {
            std::cerr << "could not write " << json << "\n";
            return false;
        }
        std::cout << name << ": " << png << " + " << json << " (" << layers.size() << " layers, " << decor.size() << " decor)\n";
        return true;
    }
};

// ---- Desert (concepts/landscapes/desert): blue sky over hazy mesas and arches, red buttes, dunes,
// ruined columns, sandstone in layers, scrub and cactus ----

Biome desert() {
    Biome b("desert");
    Theme th;
    th.ground = {{0.62, 0.42, 0.25}, {0.76, 0.55, 0.32}, {0.86, 0.67, 0.41}, {0.93, 0.78, 0.51}, {0.98, 0.88, 0.64}};
    th.rock = {{0.28, 0.14, 0.13}, {0.42, 0.22, 0.16}, {0.56, 0.31, 0.20}, {0.70, 0.42, 0.26}, {0.81, 0.54, 0.33}, {0.90, 0.68, 0.44}};
    th.deep = {{0.16, 0.09, 0.10}, {0.23, 0.13, 0.12}, {0.31, 0.17, 0.14}};
    th.block = {{0.34, 0.22, 0.17}, {0.52, 0.37, 0.25}, {0.68, 0.52, 0.35}, {0.81, 0.67, 0.46}, {0.92, 0.81, 0.60}};
    th.seed = 3;
    b.standard(th);

    const Rgb skyTop{0.15, 0.43, 0.78}, skyLow{0.99, 0.87, 0.67}, haze{0.93, 0.80, 0.66};
    const Rect clouds = b.place(drawClouds(256, 64, {{0.80, 0.82, 0.90}, {0.93, 0.93, 0.95}, {1.0, 0.99, 0.95}}, 4), 256, 0);
    // Far: mesas, an arch and spires, pale with distance.
    const Ramp farRock = {{0.60, 0.55, 0.68}, {0.68, 0.61, 0.70}, {0.77, 0.69, 0.72}, {0.85, 0.77, 0.76}};
    const Rect far = b.place(drawRidge(256, 96,
                                       {{Feature::Mesa, 40, 46, 52, 12},
                                        {Feature::Mesa, 118, 44, 66, 9, 24, 13, 26},
                                        {Feature::Spire, 162, 14, 58},
                                        {Feature::Mesa, 212, 30, 40, 14},
                                        {Feature::Spire, 88, 10, 36}},
                                       10, 3, farRock, {haze, mix(haze, Rgb{1, 1, 1}, 0.3)}, 0, 2),
                             256, 64);
    // Middle: red buttes in layers, on sand.
    const Ramp midRock = toward({{0.45, 0.23, 0.20}, {0.62, 0.33, 0.24}, {0.78, 0.46, 0.30}, {0.90, 0.62, 0.40}}, haze, 0.18);
    const Rgb midSand = mix(th.ground[2], haze, 0.35);
    const Rect mid = b.place(drawRidge(256, 112,
                                       {{Feature::Mesa, 58, 62, 78, 16},
                                        {Feature::Spire, 112, 16, 70},
                                        {Feature::Mesa, 178, 40, 96, 12},
                                        {Feature::Mesa, 232, 24, 50, 10}},
                                       14, 4, midRock, {midSand, mix(midSand, Rgb{1, 1, 1}, 0.25)}, 9, 5),
                             256, 160);
    const Rect dunes = b.place(drawDunes(256, 56, th.ground, 1), 256, 272);

    // Ruins between the dunes and the walkway.
    Img ruinA(48, 128);
    blockRect(ruinA, 8, 120, 40, 128, th.block, 1);
    drawColumn(ruinA, 24, 120, 9, 98, 0.0, th.block, 2);
    blockRect(ruinA, 11, 15, 37, 23, th.block, 3);
    blockRect(ruinA, 6, 7, 32, 15, th.block, 4);  // what is left of the capital
    const Rect rA = b.place(ruinA, 0, 256);
    Img ruinB(80, 112);
    drawColumn(ruinB, 24, 108, 8, 96, 0.30, th.block, 5);
    blockRect(ruinB, 6, 100, 30, 112, th.block, 6);
    blockRect(ruinB, 44, 104, 62, 112, th.block, 7);  // a fallen drum
    const Rect rB = b.place(ruinB, 48, 256);
    Img arch(128, 112);
    drawColumn(arch, 24, 112, 9, 86, 0.0, th.block, 8);
    drawColumn(arch, 104, 112, 9, 54, 0.0, th.block, 9);
    blockRect(arch, 8, 12, 90, 27, th.block, 10);  // the lintel, its far end gone
    blockRect(arch, 14, 5, 66, 12, th.block, 11);
    blockRect(arch, 58, 99, 78, 112, th.block, 12);
    const Rect rArch = b.place(arch, 128, 256);

    // Near the camera: scrub and a rock, dark against the scene.
    const Ramp twig = {{0.38, 0.25, 0.16}, {0.55, 0.40, 0.24}};
    Img scrub(128, 72);
    drawRock(scrub, 96, 26, 22, th.rock, 3);
    drawBush(scrub, 36, 71, 62, 9, twig, 1, true);
    drawBush(scrub, 82, 71, 34, 6, twig, 2, true);
    const Rect rScrub = b.place(scrub, 256, 328);

    // On the ground.
    const Ramp green = {{0.16, 0.26, 0.18}, {0.29, 0.44, 0.27}, {0.44, 0.60, 0.34}};
    Img cactus(24, 40);
    drawStrokes(cactus, {{12, 6, 12, 40, 3.2}, {4.5, 22, 12, 22, 2.2}, {4.5, 12, 4.5, 22, 2.2}, {12, 28, 19.5, 28, 2.2}, {19.5, 17, 19.5, 28, 2.2}}, green);
    const Rect rCactus = b.place(cactus, 0, 384);
    Img bush(28, 20);
    drawBush(bush, 14, 19, 17, 7, {{0.42, 0.30, 0.18}, {0.66, 0.52, 0.30}}, 3, false);
    const Rect rBush = b.place(bush, 24, 384);
    Img rock(26, 14);
    drawRock(rock, 13, 12.5, 13, th.rock, 5);
    const Rect rRock = b.place(rock, 52, 384);
    Img bones(40, 14);
    const Ramp bone = {{0.72, 0.66, 0.54}, {0.95, 0.92, 0.82}};
    line(bones, 2, 12, 37, 11, pick(bone, 0), true);  // the spine, half under the sand
    for (int k = 0; k < 6; ++k) {  // ribs
        const double x = 6 + k * 5.5, top = 2 + std::fabs(k - 2.5) * 1.2;
        line(bones, x, 11, x - 1.5, top + 3, pick(bone, 1));
        line(bones, x - 1.5, top + 3, x + 1.5, top, pick(bone, 1));
        line(bones, x + 1.5, top, x + 4, top + 2, pick(bone, 0));
    }
    const Rect rBones = b.place(bones, 78, 384);
    Img stump(22, 30);
    blockRect(stump, 0, 24, 22, 30, th.block, 13);
    drawColumn(stump, 11, 24, 8, 24, 0.0, th.block, 14);
    const Rect rStump = b.place(stump, 118, 384);
    Img tuft(14, 10);
    for (int k = 0; k < 6; ++k) line(tuft, 7, 9, 1.5 + k * 2.2 + rnd(k, 0, 9), 1 + std::fabs(k - 2.5) * 1.6, pick(twig, k % 2));
    const Rect rTuft = b.place(tuft, 140, 384);

    b.head = {"\"label\": \"Desert\"",
              "\"skyTop\": " + col(skyTop),
              "\"skyHorizon\": " + col(skyLow),
              "\"skyHorizonAt\": 0.38",
              "\"sun\": [0.24, 0.8, 0.055]",
              "\"sunColor\": [1.0, 0.96, 0.78]",
              "\"backWall\": 0",
              "\"sideTint\": [0.86, 0.84, 0.84]"};
    b.strip(clouds, 0.02, 2.2, 0.5, ", \"tint\": [1, 1, 1, 0.92]");
    b.strip(far, 0.06, 2.5, -1.25, ", \"fill\": " + col(haze));
    b.strip(mid, 0.16, 1.9, -1.4, ", \"fill\": " + col(midSand));
    b.strip(dunes, 0.3, 1.5, -1.25, ", \"fill\": " + col(th.ground[3]));
    const std::string dusty = ", \"tint\": [0.96, 0.9, 0.84]";
    b.props(rA, 0.45, 1.3, -1.0, 9.0, 3.0, 0.45, 2, dusty);
    b.props(rArch, 0.45, 1.3, -1.0, 17.0, 6.0, 0.4, 3, dusty);
    b.props(rB, 0.55, 1.4, -0.9, 11.0, 4.0, 0.5, 4);
    b.props(rScrub, 1.35, 1.7, -3.1, 8.0, 3.0, 0.4, 1, ", \"front\": 1, \"tint\": [0.3, 0.2, 0.18, 0.95]");
    b.stand(rCactus, false, 1.3, 9.0, 4.0, 0.5, 2);
    b.stand(rStump, false, 1.2, 13.0, 5.0, 0.55, 3);
    b.stand(rRock, false, 1.0, 6.0, 3.0, 0.5, 4, 0.02);
    b.stand(rBones, false, 1.0, 23.0, 8.0, 0.45, 5, 0.04);
    b.stand(rBush, false, 1.0, 7.5, 3.0, 0.5, 6);
    b.stand(rTuft, true, 1.0, 2.3, 1.5, 0.45, 7, 0.02);
    b.stand(rRock, true, 0.6, 11.0, 5.0, 0.6, 8, 0.02);
    return b;
}

// Snow, ash or embers lying on whatever is drawn: the top `depth` pixels of every column in the cap's tones.
void capWith(Img& img, const Ramp& cap, int depth) {
    for (int x = 0; x < img.w; ++x) {
        int y = 0;
        while (y < img.h && !img.solid(x, y)) ++y;
        for (int k = 0; k < depth && img.solid(x, y + k); ++k)
            img.set(x, y + k, pick(cap, (int)cap.size() - 1 - (k == 0 ? 0 : k == depth - 1 ? 2 : 1)));
    }
}
// Spikes standing on the picture's bottom edge (ice shards, basalt needles). tones: shade, mid, lit, rim.
Img drawSpikes(int W, int H, const std::vector<Feature>& spikes, const Ramp& tones, int seed) {
    return drawRidge(W, H, spikes, 0, 0, tones, {tones[0], tones[0]}, 0, seed);
}

// ---- Arctic: a pale low sun, far peaks, ice cliffs, snow drifts, shards of ice ----

Biome arctic() {
    Biome b("arctic");
    Theme th;
    th.ground = {{0.60, 0.69, 0.82}, {0.74, 0.82, 0.92}, {0.85, 0.91, 0.97}, {0.94, 0.97, 1.0}, {1.0, 1.0, 1.0}};
    th.rock = {{0.13, 0.19, 0.31}, {0.21, 0.31, 0.47}, {0.31, 0.45, 0.62}, {0.44, 0.59, 0.75}, {0.59, 0.74, 0.87}, {0.78, 0.89, 0.96}};
    th.deep = {{0.07, 0.10, 0.19}, {0.11, 0.15, 0.26}, {0.15, 0.21, 0.34}};
    th.block = {{0.17, 0.21, 0.29}, {0.29, 0.35, 0.45}, {0.43, 0.51, 0.61}, {0.60, 0.68, 0.76}, {0.80, 0.86, 0.92}};
    th.wobble = 0.7;
    th.seed = 6;
    b.standard(th);

    const Rgb skyTop{0.27, 0.45, 0.70}, skyLow{0.88, 0.93, 0.97}, haze{0.84, 0.90, 0.96}, white{1.0, 1.0, 1.0};
    const Rect clouds = b.place(drawClouds(256, 64, {{0.70, 0.76, 0.86}, {0.86, 0.90, 0.95}, {0.97, 0.98, 1.0}}, 9), 256, 0);
    const Rect far = b.place(drawRidge(256, 96,
                                       {{Feature::Cone, 50, 96, 74}, {Feature::Cone, 120, 70, 52}, {Feature::Cone, 186, 110, 86}, {Feature::Cone, 240, 50, 40}},
                                       9, 3, {{0.58, 0.67, 0.82}, {0.68, 0.76, 0.88}, {0.78, 0.85, 0.94}, white}, {haze, white}, 0, 4),
                             256, 64);
    const Rgb midSnow = mix(th.ground[2], haze, 0.4);
    const Rect mid = b.place(drawRidge(256, 112,
                                       {{Feature::Mesa, 44, 50, 70, 18}, {Feature::Spire, 104, 18, 88}, {Feature::Mesa, 166, 64, 54, 14}, {Feature::Spire, 226, 14, 60}},
                                       14, 4, {th.rock[2], th.rock[3], th.rock[4], white}, {midSnow, white}, 7, 8),
                             256, 160);
    const Rect drifts = b.place(drawDunes(256, 56, th.ground, 3), 256, 272);

    const Ramp ice = {th.rock[2], th.rock[3], th.rock[5], white};
    const Rect rShards = b.place(drawSpikes(64, 112, {{Feature::Spire, 30, 26, 106}, {Feature::Spire, 12, 12, 52}, {Feature::Spire, 50, 12, 66}}, ice, 3), 0, 256);
    Img boulder(96, 56);
    drawRock(boulder, 48, 46, 54, th.rock, 4);
    capWith(boulder, th.ground, 5);
    const Rect rBoulder = b.place(boulder, 64, 256);
    const Ramp twig = {{0.20, 0.17, 0.18}, {0.34, 0.29, 0.28}};
    Img near(128, 72);
    drawRock(near, 92, 30, 26, th.rock, 6);
    capWith(near, th.ground, 4);
    drawBush(near, 32, 71, 56, 8, twig, 4, true);
    const Rect rNear = b.place(near, 256, 328);

    Img rock(26, 14);
    drawRock(rock, 13, 12.5, 13, th.rock, 7);
    capWith(rock, th.ground, 3);
    const Rect rRock = b.place(rock, 0, 384);
    const Rect rShard = b.place(drawSpikes(24, 30, {{Feature::Spire, 9, 10, 28}, {Feature::Spire, 17, 8, 17}}, ice, 5), 26, 384);
    Img bush(28, 20);
    drawBush(bush, 14, 19, 17, 6, twig, 5, false);
    const Rect rBush = b.place(bush, 50, 384);
    Img mound(30, 9);
    drawRock(mound, 15, 14.5, 8.5, th.ground, 8);
    const Rect rMound = b.place(mound, 78, 384);

    b.head = {"\"label\": \"Arctic\"", "\"skyTop\": " + col(skyTop), "\"skyHorizon\": " + col(skyLow), "\"skyHorizonAt\": 0.4",
              "\"sun\": [0.72, 0.6, 0.04]", "\"sunColor\": [1.0, 0.98, 0.92]", "\"backWall\": 0", "\"sideTint\": [0.86, 0.88, 0.92]"};
    b.strip(clouds, 0.02, 2.4, 0.3, ", \"tint\": [1, 1, 1, 0.9]");
    b.strip(far, 0.06, 2.6, -1.25, ", \"fill\": " + col(haze));
    b.strip(mid, 0.16, 1.9, -1.4, ", \"fill\": " + col(midSnow));
    b.strip(drifts, 0.3, 1.5, -1.25, ", \"fill\": " + col(th.ground[3]));
    b.props(rShards, 0.45, 1.4, -1.0, 8.0, 3.0, 0.45, 2, ", \"tint\": [0.94, 0.96, 1]");
    b.props(rBoulder, 0.55, 1.5, -0.95, 13.0, 5.0, 0.45, 3);
    b.props(rNear, 1.35, 1.7, -3.1, 8.0, 3.0, 0.4, 1, ", \"front\": 1, \"tint\": [0.2, 0.26, 0.36, 0.95]");
    b.stand(rShard, false, 1.2, 7.0, 3.0, 0.5, 2);
    b.stand(rRock, false, 1.1, 6.0, 3.0, 0.5, 3, 0.02);
    b.stand(rBush, false, 1.0, 9.5, 4.0, 0.5, 4);
    b.stand(rMound, true, 1.0, 3.1, 2.0, 0.45, 5, 0.03);
    return b;
}

// ---- Volcano: a dark sky over a red horizon, cones with glowing rims, a lake of lava behind
// black needles, basalt with glowing cracks, magma far below ----

Biome lava() {
    Biome b("lava");
    Theme th;
    th.ground = {{0.09, 0.08, 0.09}, {0.16, 0.14, 0.15}, {0.24, 0.21, 0.22}, {0.33, 0.29, 0.29}, {0.46, 0.40, 0.38}};
    th.rock = {{0.07, 0.05, 0.06}, {0.13, 0.09, 0.10}, {0.20, 0.14, 0.14}, {0.29, 0.20, 0.18}, {0.39, 0.27, 0.23}, {0.53, 0.37, 0.29}};
    th.deep = {{0.20, 0.05, 0.04}, {0.38, 0.10, 0.04}, {0.62, 0.22, 0.06}};
    th.block = {{0.09, 0.09, 0.12}, {0.17, 0.17, 0.22}, {0.27, 0.27, 0.33}, {0.39, 0.39, 0.46}, {0.57, 0.55, 0.61}};
    th.wobble = 1.3;
    th.glowCracks = true;
    th.glow = {1.0, 0.56, 0.10};
    th.seed = 8;
    b.standard(th);

    const Rgb skyTop{0.09, 0.05, 0.09}, skyLow{0.86, 0.31, 0.10}, dusk{0.26, 0.11, 0.13}, molten{0.95, 0.42, 0.08}, hot{1.0, 0.78, 0.28};
    const Rect smoke = b.place(drawClouds(256, 64, {{0.16, 0.10, 0.12}, {0.27, 0.16, 0.17}, {0.48, 0.26, 0.20}}, 6), 256, 0);
    const Rect far = b.place(drawRidge(256, 96,
                                       {{Feature::Cone, 70, 150, 82}, {Feature::Cone, 180, 90, 50}, {Feature::Cone, 236, 60, 34}},
                                       8, 2, {{0.20, 0.09, 0.12}, {0.27, 0.11, 0.13}, {0.36, 0.14, 0.14}, {0.98, 0.50, 0.14}}, {dusk, dusk}, 0, 5),
                             256, 64);
    const Rect mid = b.place(drawRidge(256, 112,
                                       {{Feature::Spire, 30, 22, 84}, {Feature::Spire, 78, 30, 58}, {Feature::Spire, 140, 18, 100}, {Feature::Spire, 176, 34, 66}, {Feature::Spire, 232, 20, 74}},
                                       12, 3, {th.rock[0], th.rock[1], th.rock[2], {0.80, 0.34, 0.10}}, {molten, hot}, 0, 7),
                             256, 160);
    const Rect drifts = b.place(drawDunes(256, 56, th.ground, 5), 256, 272);

    const Ramp basalt = {th.rock[1], th.rock[2], th.rock[3], th.rock[5]};
    const Rect rNeedles = b.place(drawSpikes(64, 112, {{Feature::Spire, 26, 22, 108}, {Feature::Spire, 48, 16, 70}, {Feature::Spire, 10, 12, 44}}, basalt, 6), 0, 256);
    const Ramp charred = {{0.07, 0.05, 0.06}, {0.17, 0.11, 0.10}};
    Img tree(72, 112);
    line(tree, 34, 111, 36, 60, pick(charred, 0), true);
    line(tree, 36, 111, 38, 60, pick(charred, 1), true);
    drawBush(tree, 37, 62, 58, 7, charred, 7, true);
    const Rect rTree = b.place(tree, 64, 256);
    Img near(128, 72);
    drawRock(near, 90, 32, 28, th.rock, 9);
    drawBush(near, 30, 71, 52, 7, charred, 8, true);
    const Rect rNear = b.place(near, 256, 328);

    Img rock(26, 14);
    drawRock(rock, 13, 12.5, 13, th.rock, 10);
    const Rect rRock = b.place(rock, 0, 384);
    Img ember(22, 12);  // a rock still glowing on top
    drawRock(ember, 11, 10.5, 11, th.rock, 11);
    capWith(ember, {th.rock[2], {0.70, 0.22, 0.06}, molten, hot}, 3);
    const Rect rEmber = b.place(ember, 26, 384);
    Img bush(28, 20);
    drawBush(bush, 14, 19, 17, 6, charred, 9, false);
    const Rect rBush = b.place(bush, 48, 384);
    const Rect rNeedle = b.place(drawSpikes(20, 30, {{Feature::Spire, 9, 10, 28}, {Feature::Spire, 15, 6, 14}}, basalt, 8), 76, 384);

    b.head = {"\"label\": \"Volcano\"", "\"skyTop\": " + col(skyTop), "\"skyHorizon\": " + col(skyLow), "\"skyHorizonAt\": 0.42",
              "\"sun\": [0.7, 0.66, 0.045]", "\"sunColor\": [1.0, 0.45, 0.2]", "\"backWall\": 0", "\"sideTint\": [0.8, 0.74, 0.74]"};
    b.strip(smoke, 0.02, 2.6, 0.4, ", \"tint\": [1, 1, 1, 0.9]");
    b.strip(far, 0.06, 2.6, -1.25, ", \"fill\": " + col(dusk));
    b.strip(mid, 0.16, 1.9, -1.4, ", \"fill\": " + col(molten));
    b.strip(drifts, 0.3, 1.5, -1.3, ", \"fill\": " + col(th.ground[3]));
    b.props(rNeedles, 0.45, 1.4, -1.0, 8.0, 3.0, 0.4, 2);
    b.props(rTree, 0.55, 1.4, -0.95, 12.0, 5.0, 0.45, 3);
    b.props(rNear, 1.35, 1.7, -3.1, 8.0, 3.0, 0.4, 1, ", \"front\": 1, \"tint\": [0.25, 0.18, 0.18, 0.96]");
    b.stand(rNeedle, false, 1.2, 8.0, 3.0, 0.5, 2);
    b.stand(rRock, false, 1.1, 6.0, 3.0, 0.5, 3, 0.02);
    b.stand(rEmber, false, 1.0, 10.0, 4.0, 0.5, 4, 0.02);
    b.stand(rBush, false, 1.0, 9.0, 4.0, 0.5, 5);
    b.stand(rEmber, true, 0.7, 7.0, 3.0, 0.55, 6, 0.02);
    return b;
}

// ---- Scrapyard: smog, far heaps and chimneys, stacks of rusting containers, mounds of dirt,
// pylons, barrels and tyres ----

Biome scrapyard() {
    Biome b("scrapyard");
    Theme th;
    th.ground = {{0.29, 0.24, 0.19}, {0.41, 0.34, 0.26}, {0.52, 0.44, 0.33}, {0.63, 0.54, 0.41}, {0.75, 0.66, 0.51}};
    th.rock = {{0.15, 0.10, 0.09}, {0.27, 0.16, 0.12}, {0.41, 0.23, 0.14}, {0.54, 0.32, 0.17}, {0.66, 0.43, 0.23}, {0.78, 0.57, 0.35}};
    th.deep = {{0.09, 0.08, 0.09}, {0.14, 0.12, 0.13}, {0.20, 0.17, 0.17}};
    th.block = {{0.12, 0.16, 0.17}, {0.21, 0.30, 0.30}, {0.31, 0.44, 0.42}, {0.44, 0.58, 0.54}, {0.65, 0.75, 0.69}};
    th.wobble = 0.5;
    th.seed = 11;
    b.standard(th);

    const Rgb skyTop{0.40, 0.45, 0.48}, skyLow{0.88, 0.79, 0.60}, haze{0.78, 0.71, 0.58};
    const Rect smog = b.place(drawClouds(256, 64, {{0.50, 0.50, 0.50}, {0.66, 0.64, 0.60}, {0.82, 0.78, 0.70}}, 12), 256, 0);
    const Rect far = b.place(drawRidge(256, 96,
                                       {{Feature::Cone, 46, 110, 50}, {Feature::Spire, 96, 7, 78}, {Feature::Spire, 108, 6, 64}, {Feature::Cone, 170, 120, 62}, {Feature::Spire, 226, 7, 70}},
                                       9, 2, {{0.52, 0.48, 0.44}, {0.60, 0.55, 0.49}, {0.68, 0.62, 0.53}, {0.74, 0.68, 0.58}}, {haze, haze}, 0, 9),
                             256, 64);
    const Rgb midDirt = mix(th.ground[2], haze, 0.35);
    const Rect mid = b.place(drawRidge(256, 112,
                                       {{Feature::Mesa, 40, 44, 58, 6}, {Feature::Mesa, 92, 30, 84, 4}, {Feature::Mesa, 150, 56, 44, 8}, {Feature::Mesa, 214, 36, 70, 5}},
                                       14, 5, toward({th.rock[2], th.rock[3], th.rock[4], th.rock[5]}, haze, 0.2), {midDirt, mix(midDirt, Rgb{1, 1, 1}, 0.2)}, 6, 10),
                             256, 160);
    const Rect mounds = b.place(drawDunes(256, 56, th.ground, 7), 256, 272);

    const Ramp steel = {{0.14, 0.14, 0.16}, {0.26, 0.25, 0.26}, {0.38, 0.36, 0.36}};
    Img pylon(48, 128);  // a lattice mast
    for (int y = 6; y < 128; ++y) {
        const double half = 4 + (y - 6) * 0.14;
        pylon.set((int)(24 - half), y, pick(steel, 2));
        pylon.set((int)(24 - half) + 1, y, pick(steel, 1));
        pylon.set((int)(24 + half), y, pick(steel, 0));
        pylon.set((int)(24 + half) - 1, y, pick(steel, 1));
    }
    for (int y = 6; y < 122; y += 16) {
        const double h0 = 4 + (y - 6) * 0.14, h1 = 4 + (y + 10) * 0.14;
        line(pylon, 24 - h0, y, 24 + h1, y + 16, pick(steel, 1));
        line(pylon, 24 + h0, y, 24 - h1, y + 16, pick(steel, 0));
        line(pylon, 24 - h0, y, 24 + h0, y, pick(steel, 2));
    }
    line(pylon, 4, 14, 44, 14, pick(steel, 1), true);  // cross arm
    line(pylon, 4, 15, 44, 15, pick(steel, 0), true);
    const Rect rPylon = b.place(pylon, 0, 256);
    Img stack(112, 80);  // containers, one on two
    blockRect(stack, 2, 48, 56, 80, th.block, 15);
    blockRect(stack, 56, 48, 110, 80, th.rock, 16);
    blockRect(stack, 26, 16, 82, 48, th.block, 17);
    for (int x = 8; x < 108; x += 6)  // corrugation
        for (int y = 20; y < 76; ++y)
            if (stack.solid(x, y) && y != 47 && y != 48 && !(y < 48 && (x < 28 || x > 79))) stack.set(x, y, pick(x > 56 && y > 48 ? th.rock : th.block, 2));
    const Rect rStack = b.place(stack, 48, 256);
    Img near(128, 72);  // pipes and weeds close to the camera
    drawStrokes(near, {{70, 71, 70, 20, 6}, {70, 20, 120, 20, 6}, {96, 71, 96, 44, 4}}, steel);
    drawBush(near, 26, 71, 44, 7, {{0.26, 0.24, 0.14}, {0.40, 0.38, 0.20}}, 10, true);
    const Rect rNear = b.place(near, 256, 328);

    Img tyre(22, 22);
    for (int y = 0; y < 22; ++y)
        for (int x = 0; x < 22; ++x) {
            const double d = std::hypot(x + 0.5 - 11, y + 0.5 - 11);
            if (d < 10.5 && d > 4.5) tyre.set(x, y, pick(steel, d > 9.5 || d < 5.5 ? 0 : (x + y < 20 ? 2 : 1)));
        }
    const Rect rTyre = b.place(tyre, 0, 384);
    Img barrel(14, 20);
    blockRect(barrel, 0, 0, 14, 20, th.rock, 18);
    for (int x = 1; x < 13; ++x) {
        barrel.set(x, 6, pick(th.rock, 1));
        barrel.set(x, 13, pick(th.rock, 1));
    }
    const Rect rBarrel = b.place(barrel, 22, 384);
    Img heap(30, 14);
    drawRock(heap, 15, 14.5, 13, th.rock, 12);
    const Rect rHeap = b.place(heap, 36, 384);
    Img weeds(14, 10);
    for (int k = 0; k < 6; ++k) line(weeds, 7, 9, 1.5 + k * 2.2 + rnd(k, 0, 4), 1 + std::fabs(k - 2.5) * 1.6, k % 2 ? Rgb{0.40, 0.42, 0.22} : Rgb{0.28, 0.30, 0.16});
    const Rect rWeeds = b.place(weeds, 66, 384);
    Img stub(12, 18);  // a pipe end sticking out of the ground
    drawStrokes(stub, {{6, 18, 6, 5, 4.5}}, steel);
    const Rect rStub = b.place(stub, 80, 384);

    b.head = {"\"label\": \"Scrapyard\"", "\"skyTop\": " + col(skyTop), "\"skyHorizon\": " + col(skyLow), "\"skyHorizonAt\": 0.4",
              "\"sun\": [0.6, 0.74, 0.05]", "\"sunColor\": [1.0, 0.93, 0.74]", "\"backWall\": 0", "\"sideTint\": [0.84, 0.82, 0.8]"};
    b.strip(smog, 0.02, 2.6, 0.2, ", \"tint\": [1, 1, 1, 0.8]");
    b.strip(far, 0.06, 2.5, -1.25, ", \"fill\": " + col(haze));
    b.strip(mid, 0.16, 1.9, -1.4, ", \"fill\": " + col(midDirt));
    b.strip(mounds, 0.3, 1.5, -1.25, ", \"fill\": " + col(th.ground[3]));
    b.props(rPylon, 0.4, 1.6, -1.05, 12.0, 4.0, 0.35, 2, ", \"tint\": [0.9, 0.88, 0.84]");
    b.props(rStack, 0.55, 1.3, -0.9, 10.0, 4.0, 0.45, 3, ", \"tint\": [0.94, 0.9, 0.84]");
    b.props(rNear, 1.35, 1.7, -3.1, 9.0, 3.0, 0.4, 1, ", \"front\": 1, \"tint\": [0.3, 0.28, 0.26, 0.95]");
    b.stand(rTyre, false, 1.0, 7.0, 3.0, 0.5, 2, 0.04);
    b.stand(rBarrel, false, 1.2, 9.0, 4.0, 0.5, 3, 0.02);
    b.stand(rHeap, false, 1.1, 6.0, 3.0, 0.5, 4, 0.02);
    b.stand(rStub, false, 1.0, 12.0, 5.0, 0.5, 5, 0.04);
    b.stand(rWeeds, true, 1.0, 2.6, 1.6, 0.45, 6, 0.02);
    return b;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: gen_biome_tilesets OUT_DIR [NAME]   (the folder must exist, e.g. gfx)\n";
        return 2;
    }
    const std::string dir = argv[1], only = argc > 2 ? argv[2] : "";
    Biome (*const all[])() = {desert, arctic, lava, scrapyard};
    bool ok = true;
    int written = 0;
    for (auto make : all) {
        const Biome b = make();
        if (!only.empty() && b.name != only) continue;
        ok = b.write(dir) && ok;
        ++written;
    }
    if (written == 0) {
        std::cerr << "no biome named '" << only << "'\n";
        return 1;
    }
    return ok ? 0 : 1;
}
