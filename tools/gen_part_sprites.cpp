// Draws the sprites of the part catalog into gfx/parts/<name>.png (procedural pixel art, to be replaced
// by real art file by file) and gfx/parts/boxes.txt. Not part of the game:
//
//   cmake --build --preset windows-debug --target gen_part_sprites
//   build/windows-debug/gen_part_sprites gfx/parts [--sheet FILE]
//
// The look follows concepts/robots/: cream armour plates over a gunmetal frame, olive and tan secondary
// plates, red markings, hazard stripes, glowing orange lamps, dark outlines, flat tones in hard bands.
//
// A picture holds the part's box plus a margin for whatever overhangs it (armour, joint housings, muzzles):
// boxes.txt says where the box is, and the game stretches that rectangle over the part (see
// render/sprite.h). Recipes use pixels relative to the box: (0,0) = its top-left corner, W x H = its size,
// right = the part's +x, up = its +y. A limb hanging down (angle -pi/2) therefore has its upper end at the
// left of the picture and its front at the top. Box sizes are those of the catalog parts (parts/*.json).
// A part is drawn over the part it hangs from, so a sprite carries the joint at its own root end.
#include "util/png_writer.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

namespace {

constexpr double kPx = 128.0;  // pixels per metre (twice the tilesets: parts are small)
constexpr double kPi = 3.14159265358979323846;

struct Rgb {
    double r, g, b;
    Rgb operator*(double f) const { return Rgb{r * f, g * f, b * f}; }
};
Rgb mix(Rgb a, Rgb b, double t) { return Rgb{a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t}; }
double lum(Rgb c) { return 0.30 * c.r + 0.59 * c.g + 0.11 * c.b; }

const Rgb kCream{0.90, 0.87, 0.76}, kTan{0.71, 0.63, 0.43}, kOlive{0.45, 0.53, 0.33}, kGun{0.38, 0.42, 0.47},
    kIron{0.23, 0.25, 0.30}, kSteel{0.66, 0.70, 0.75}, kRubber{0.16, 0.17, 0.19}, kBrass{0.80, 0.55, 0.25},
    kRed{0.82, 0.21, 0.16}, kHaz{0.96, 0.76, 0.17}, kGlow{1.0, 0.58, 0.12}, kVisor{1.0, 0.30, 0.15},
    kLens{0.20, 0.72, 0.93}, kGreen{0.36, 0.88, 0.42}, kInk{0.08, 0.08, 0.12}, kWhite{1.0, 1.0, 1.0};

// The tones of one material: 2 = highlight ... 0 = itself ... -2 = deep shade, -3 = its outline.
// Lights lean warm, shades lean blue, as in the concepts.
Rgb tone(Rgb base, int level) {
    static const Rgb warm{1.0, 0.97, 0.86}, cool{0.10, 0.12, 0.26};
    switch (level) {
        case 2: return mix(base, warm, 0.50);
        case 1: return mix(base, warm, 0.24);
        case 0: return base;
        case -1: return mix(base * 0.76, cool, 0.10);
        case -2: return mix(base * 0.57, cool, 0.16);
        default: return mix(base * 0.27, cool, 0.30);
    }
}

// A region of the picture: true for the points inside it (pixels relative to the part's box, y down).
using Shape = std::function<bool(double, double)>;

Shape rect(double x0, double y0, double x1, double y1) {
    return [=](double x, double y) { return x >= x0 && x < x1 && y >= y0 && y < y1; };
}
Shape disc(double cx, double cy, double r) {
    return [=](double x, double y) { return (x - cx) * (x - cx) + (y - cy) * (y - cy) <= r * r; };
}
// Everything within r of the segment (a capsule).
Shape seg(double x0, double y0, double x1, double y1, double r) {
    return [=](double x, double y) {
        const double vx = x1 - x0, vy = y1 - y0, len2 = vx * vx + vy * vy;
        const double t = len2 > 0 ? std::clamp(((x - x0) * vx + (y - y0) * vy) / len2, 0.0, 1.0) : 0.0;
        const double dx = x - (x0 + vx * t), dy = y - (y0 + vy * t);
        return dx * dx + dy * dy <= r * r;
    };
}
Shape poly(std::vector<std::pair<double, double>> p) {
    return [p = std::move(p)](double x, double y) {
        bool in = false;
        for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
            if ((p[i].second > y) != (p[j].second > y) &&
                x < (p[j].first - p[i].first) * (y - p[i].second) / (p[j].second - p[i].second) + p[i].first)
                in = !in;
        return in;
    };
}
// A box with cut corners (top-left, top-right, bottom-right, bottom-left): the armour plates of the concepts.
Shape cham(double x0, double y0, double x1, double y1, double tl, double tr, double br, double bl) {
    return poly({{x0 + tl, y0}, {x1 - tr, y0}, {x1, y0 + tr}, {x1, y1 - br}, {x1 - br, y1}, {x0 + bl, y1}, {x0, y1 - bl}, {x0, y0 + tl}});
}
Shape both(Shape a, Shape b) {
    return [a = std::move(a), b = std::move(b)](double x, double y) { return a(x, y) && b(x, y); };
}

struct Canvas {
    int w = 0, h = 0;  // the picture
    int ox = 0, oy = 0;  // where the part's box starts in it
    double W = 0, H = 0;  // the part's box
    std::vector<uint8_t> px;
    Canvas(double metresW, double metresH, int padL = 0, int padT = 0, int padR = 0, int padB = 0) : ox(padL), oy(padT) {
        W = std::max(4.0, std::round(metresW * kPx));
        H = std::max(4.0, std::round(metresH * kPx));
        w = (int)W + padL + padR;
        h = (int)H + padT + padB;
        px.assign((size_t)w * h * 4, 0);
    }
    bool in(int x, int y) const { return x >= 0 && y >= 0 && x < w && y < h; }
    bool solid(int x, int y) const { return in(x, y) && px[((size_t)y * w + x) * 4 + 3] > 0; }
    Rgb get(int x, int y) const {
        const uint8_t* p = &px[((size_t)y * w + x) * 4];
        return Rgb{p[0] / 255.0, p[1] / 255.0, p[2] / 255.0};
    }
    void set(int x, int y, Rgb c, int alpha = 255) {
        if (!in(x, y)) return;
        uint8_t* p = &px[((size_t)y * w + x) * 4];
        p[0] = (uint8_t)std::lround(std::clamp(c.r, 0.0, 1.0) * 255.0);
        p[1] = (uint8_t)std::lround(std::clamp(c.g, 0.0, 1.0) * 255.0);
        p[2] = (uint8_t)std::lround(std::clamp(c.b, 0.0, 1.0) * 255.0);
        p[3] = (uint8_t)alpha;
    }
    void mul(int x, int y, double f) {
        if (solid(x, y)) set(x, y, get(x, y) * f);
    }
};

// f(x, y) for every pixel of the picture inside the shape.
template <class F>
void each(Canvas& c, const Shape& shape, F f) {
    for (int y = 0; y < c.h; ++y)
        for (int x = 0; x < c.w; ++x)
            if (shape(x - c.ox + 0.5, y - c.oy + 0.5)) f(x, y);
}

double noise(int x, int y) {  // -1..1, the same every run
    uint32_t n = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u;
    n = (n ^ (n >> 13)) * 1274126177u;
    return ((n ^ (n >> 16)) & 0xFFFF) / 32767.5 - 1.0;
}

enum class Shade {
    Flat,  // a plate: lit rim along the top and left, shaded along the bottom and right
    CylH,  // a tube lying along x (bands from top to bottom)
    CylV,  // a tube standing up (bands from left to right)
    Ball,  // a dome, lit from the top-left
};

int tubeBand(double t) { return t < 0.12 ? 1 : t < 0.26 ? 2 : t < 0.46 ? 1 : t < 0.64 ? 0 : t < 0.86 ? -1 : -2; }

// One piece: the shape in the tones of `base`, with its own dark edge. Later pieces cover earlier ones and
// (`cast`) drop a short shadow on what is under them, which is what makes the layers read.
void plate(Canvas& c, const Shape& shape, Rgb base, Shade shade = Shade::Flat, bool cast = true) {
    const int w = c.w, h = c.h;
    std::vector<uint8_t> m((size_t)w * h, 0);
    std::vector<int> colMin(w, h), colMax(w, -1), rowMin(h, w), rowMax(h, -1);
    int x0 = w, x1 = -1, y0 = h, y1 = -1;
    each(c, shape, [&](int x, int y) {
        m[(size_t)y * w + x] = 1;
        colMin[x] = std::min(colMin[x], y), colMax[x] = std::max(colMax[x], y);
        rowMin[y] = std::min(rowMin[y], x), rowMax[y] = std::max(rowMax[y], x);
        x0 = std::min(x0, x), x1 = std::max(x1, x), y0 = std::min(y0, y), y1 = std::max(y1, y);
    });
    if (x1 < 0) return;
    const auto at = [&](int x, int y) { return x >= 0 && y >= 0 && x < w && y < h && m[(size_t)y * w + x]; };
    if (cast)
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x)
                if (!at(x, y) && (at(x - 1, y - 1) || at(x - 2, y - 2))) c.mul(x, y, 0.70);
    const double rx = (x1 - x0 + 1) * 0.5, ry = (y1 - y0 + 1) * 0.5;
    const double lx = x0 + rx * 0.62, ly = y0 + ry * 0.62;  // where the light falls on a dome
    for (int y = y0; y <= y1; ++y)
        for (int x = x0; x <= x1; ++x) {
            if (!at(x, y)) continue;
            int level = 0;
            if (!(at(x - 1, y) && at(x + 1, y) && at(x, y - 1) && at(x, y + 1))) {
                level = -3;
            } else if (shade == Shade::CylH) {
                level = tubeBand((y - colMin[x] + 0.5) / (colMax[x] - colMin[x] + 1.0));
            } else if (shade == Shade::CylV) {
                level = tubeBand((x - rowMin[y] + 0.5) / (rowMax[y] - rowMin[y] + 1.0));
            } else if (shade == Shade::Ball) {
                const double d = std::hypot((x + 0.5 - lx) / rx, (y + 0.5 - ly) / ry);
                level = d < 0.28 ? 2 : d < 0.62 ? 1 : d < 1.02 ? 0 : d < 1.30 ? -1 : -2;
            } else {
                const bool rim = !at(x, y - 2) || !at(x - 2, y), lit = !at(x, y - 3) || !at(x - 3, y);
                const bool dim = !at(x, y + 2) || !at(x + 2, y) || !at(x, y + 3) || !at(x + 3, y);
                level = (rim || lit) && dim ? 0 : rim ? 2 : lit ? 1 : dim ? -1 : 0;
            }
            c.set(x, y, tone(base, level));
        }
}

void fill(Canvas& c, const Shape& shape, Rgb col) {
    each(c, shape, [&](int x, int y) { c.set(x, y, col); });
}
// Paint over what is already drawn inside the shape (a marking, a trim colour): outlines and the
// plate's light and shade stay.
void decal(Canvas& c, const Shape& shape, Rgb col) {
    each(c, shape, [&](int x, int y) {
        if (!c.solid(x, y)) return;
        const double l = lum(c.get(x, y));
        if (l >= 0.24) c.set(x, y, col * std::clamp(0.50 + 0.62 * l, 0.62, 1.14));
    });
}
// Yellow and black warning stripes, painted like a decal.
void hazard(Canvas& c, const Shape& shape, int period) {
    each(c, shape, [&](int x, int y) {
        if (!c.solid(x, y)) return;
        const double l = lum(c.get(x, y));
        if (l >= 0.24) c.set(x, y, ((x + y) / period) % 2 ? kHaz * std::clamp(0.50 + 0.62 * l, 0.62, 1.10) : kInk * 1.6);
    });
}
void dot(Canvas& c, double x, double y, double f) { c.mul((int)std::floor(x) + c.ox, (int)std::floor(y) + c.oy, f); }
// The pixels of a line, darkened (f < 1) or lit (f > 1).
void seam(Canvas& c, double x0, double y0, double x1, double y1, double f = 0.60) {
    const int n = (int)std::max(std::fabs(x1 - x0), std::fabs(y1 - y0)) + 1;
    for (int i = 0; i <= n; ++i) dot(c, x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, f);
}
// A panel line: a dark cut with the light catching its lower / right lip.
void groove(Canvas& c, double x0, double y0, double x1, double y1) {
    const bool across = std::fabs(x1 - x0) >= std::fabs(y1 - y0);
    seam(c, x0 + (across ? 0 : 1), y0 + (across ? 1 : 0), x1 + (across ? 0 : 1), y1 + (across ? 1 : 0), 1.14);
    seam(c, x0, y0, x1, y1, 0.58);
}
void bolt(Canvas& c, double x, double y) {
    dot(c, x, y, 1.40);
    dot(c, x + 1, y, 0.80);
    dot(c, x, y + 1, 0.80);
    dot(c, x + 1, y + 1, 0.48);
}
// Slats: a dark slit with a lit lip under it, one every `step` pixels.
void vents(Canvas& c, double x0, double y0, double x1, double y1, int step = 4) {
    for (double y = y0; y + 1 < y1; y += step) {
        seam(c, x0, y, x1, y, 0.34);
        seam(c, x0, y + 1, x1, y + 1, 1.16);
    }
}
// Light spilling from a lamp onto what surrounds it.
void bloom(Canvas& c, double cx, double cy, double r, Rgb col) {
    each(c, disc(cx, cy, r), [&](int x, int y) {
        if (!c.solid(x, y)) return;
        const double d = std::hypot(x - c.ox + 0.5 - cx, y - c.oy + 0.5 - cy);
        c.set(x, y, mix(c.get(x, y), col, d < r * 0.6 ? 0.30 : 0.14));
    });
}
// A glowing strip or window (no frame): hot along the top, deeper at the bottom.
void glass(Canvas& c, double x0, double y0, double x1, double y1, Rgb col) {
    fill(c, rect(x0, y0, x1, y1), col);
    fill(c, rect(x0, y0, x1 - 2, y0 + std::max(1.0, (y1 - y0) * 0.4)), mix(col, Rgb{1.0, 1.0, 0.82}, 0.60));
    fill(c, rect(x0, y1 - 1, x1, y1), mix(col, kRed * 0.6, 0.45));
}
void glowRect(Canvas& c, double x0, double y0, double x1, double y1, Rgb col) {
    bloom(c, (x0 + x1) * 0.5, (y0 + y1) * 0.5, std::max(x1 - x0, y1 - y0) * 0.5 + 6, col);
    plate(c, rect(x0 - 2, y0 - 2, x1 + 2, y1 + 2), kIron, Shade::Flat, false);
    glass(c, x0, y0, x1, y1, col);
}
void lamp(Canvas& c, double cx, double cy, double r, Rgb col) {
    bloom(c, cx, cy, r * 2.6 + 2, col);
    plate(c, disc(cx, cy, r + 1.7), kIron, Shade::Flat, false);
    fill(c, disc(cx, cy, r), col);
    fill(c, disc(cx - r * 0.25, cy - r * 0.25, r * 0.5), mix(col, Rgb{1.0, 1.0, 0.85}, 0.70));
}
// A joint: a ring, a domed cap and its pin.
void hub(Canvas& c, double x, double y, double r, Rgb ring = kGun, Rgb cap = kSteel) {
    plate(c, disc(x, y, r), ring);
    plate(c, disc(x, y, r * 0.62), cap, Shade::Ball, false);
    plate(c, disc(x, y, std::max(1.7, r * 0.24)), kIron, Shade::Flat, false);
}

// Chipped paint and a little rust on the light plates (the concepts are all used machines).
void wear(Canvas& c, int seed) {
    for (int y = 0; y < c.h; ++y)
        for (int x = 0; x < c.w; ++x) {
            if (!c.solid(x, y)) continue;
            const Rgb p = c.get(x, y);
            if (lum(p) < 0.45 || p.r > p.b * 1.9) continue;  // dark metal and lamps stay clean
            const double n = noise(x + seed * 131, y - seed * 57);
            if (n > 0.984) {
                c.mul(x, y, 0.78);
                c.mul(x + 1, y, 0.90);
            } else if (n < -0.992) {
                c.set(x, y, mix(p, Rgb{0.62, 0.30, 0.14}, 0.55));
            }
        }
}
// The dark line around the whole sprite, n pixels thick.
void ink(Canvas& c, int n) {
    std::vector<uint8_t> in((size_t)c.w * c.h);
    for (int y = 0; y < c.h; ++y)
        for (int x = 0; x < c.w; ++x) in[(size_t)y * c.w + x] = c.solid(x, y);
    const auto at = [&](int x, int y) { return c.in(x, y) && in[(size_t)y * c.w + x]; };
    for (int pass = 0; pass < n; ++pass) {
        std::vector<std::pair<int, int>> edge;
        for (int y = 0; y < c.h; ++y)
            for (int x = 0; x < c.w; ++x)
                if (at(x, y) && !(at(x - 1, y) && at(x + 1, y) && at(x, y - 1) && at(x, y + 1))) edge.push_back({x, y});
        for (const auto& e : edge) {
            c.set(e.first, e.second, kInk);
            in[(size_t)e.second * c.w + e.first] = 0;
        }
    }
}

struct Done {
    std::string name;
    Canvas c;
};
std::string gOutDir;
std::vector<Done> gDone;
int gWritten = 0;

void save(const Canvas& c, const std::string& name) {
    const std::string path = gOutDir + "/" + name + ".png";
    if (mech::writePngRgba(path, c.w, c.h, c.px)) {
        gDone.push_back({name, c});
        ++gWritten;
    } else {
        std::cerr << "could not write " << path << "\n";
    }
}
void finish(Canvas& c, const std::string& name, int outline = 2) {
    wear(c, (int)name.size() * 7 + name[0]);
    ink(c, outline);
    save(c, name);
}

// ---- Cores (facing right) ----

void torsoLight() {  // 0.9 x 0.5: the cream chest with twin lamps of the pixel mech
    Canvas c(0.9, 0.5, 6, 9, 6, 11);
    const double W = c.W, H = c.H;
    plate(c, cham(W * 0.24, H - 12, W * 0.78, H + 9, 0, 0, 7, 7), kGun);  // pelvis
    groove(c, W * 0.30, H + 3, W * 0.72, H + 3);
    plate(c, rect(W * 0.42, -7, W * 0.60, 4), kGun);  // neck collar
    plate(c, cham(1, 6, W - 3, H - 3, 6, 6, 9, 9), kIron);  // frame
    plate(c, cham(-4, -4, W * 0.30, H * 0.66, 6, 3, 3, 6), kOlive);  // back pack
    vents(c, 3, 5, W * 0.30 - 7, H * 0.36);
    decal(c, rect(1, H * 0.46, W * 0.30 - 5, H * 0.46 + 4), kHaz);
    plate(c, poly({{W * 0.22, -2}, {W * 0.72, -2}, {W + 4, H * 0.30}, {W + 4, H * 0.62}, {W * 0.86, H - 7}, {W * 0.30, H - 7}, {W * 0.22, H * 0.72}}),
          kCream);  // hull, sloped at the front
    groove(c, W * 0.50, 1, W * 0.50, H - 10);
    groove(c, W * 0.25, H * 0.56, W * 0.96, H * 0.56);
    decal(c, rect(W * 0.27, H * 0.66, W * 0.47, H * 0.66 + 4), kRed);
    glowRect(c, W * 0.72, H * 0.22, W * 0.87, H * 0.42, kGlow);  // chest lamps
    glowRect(c, W * 0.57, H * 0.22, W * 0.65, H * 0.36, kGlow);
    hub(c, W * 0.36, H * 0.28, 8.5);  // arm mount
    plate(c, cham(W * 0.56, H * 0.64, W * 0.80, H - 10, 2, 2, 2, 2), kGun);  // belly grille
    vents(c, W * 0.58, H * 0.68, W * 0.78, H - 12, 3);
    lamp(c, W * 0.90, H * 0.52, 2.0, kGreen);
    for (double x : {W * 0.26, W * 0.46, W * 0.54}) bolt(c, x, 3);
    bolt(c, W * 0.26, H * 0.48);
    bolt(c, W * 0.84, H * 0.72);
    finish(c, "torso_light");
}

void torsoHeavy() {  // 1.2 x 0.7: the tan slab hulls of the Vulture and the loader, stacks, hazard band, camera eye
    Canvas c(1.2, 0.7, 7, 14, 8, 11);
    const double W = c.W, H = c.H;
    plate(c, cham(W * 0.14, H * 0.62, W * 0.88, H + 9, 0, 0, 10, 10), kIron);  // lower hull
    groove(c, W * 0.20, H * 0.93, W * 0.82, H * 0.93);
    for (double x : {8.0, 34.0}) {  // exhaust stacks
        plate(c, cham(x, -13, x + 20, 14, 3, 3, 0, 0), kGun);
        vents(c, x + 3, -9, x + 17, 4, 3);
    }
    plate(c, rect(W * 0.46, -8, W * 0.62, 6), kGun);  // neck collar
    plate(c, poly({{-5, 8}, {W * 0.60, 1}, {W * 0.84, 1}, {W + 6, H * 0.30}, {W + 6, H * 0.58}, {W * 0.90, H * 0.82}, {3, H * 0.82}, {-5, H * 0.64}}),
          kTan);  // hull
    vents(c, 2, H * 0.22, W * 0.16, H * 0.52);
    plate(c, cham(W * 0.21, H * 0.12, W * 0.59, H * 0.54, 5, 5, 5, 5), kTan);  // side hatch
    decal(c, rect(W * 0.25, H * 0.24, W * 0.55, H * 0.24 + 4), kCream);  // unit stripes
    decal(c, rect(W * 0.25, H * 0.33, W * 0.55, H * 0.33 + 4), kCream);
    decal(c, poly({{W * 0.47, H * 0.44}, {W * 0.53, H * 0.44}, {W * 0.50, H * 0.50}}), kRed);
    for (double x : {W * 0.21 + 5, W * 0.59 - 7})
        for (double y : {H * 0.12 + 4, H * 0.54 - 6}) bolt(c, x, y);
    plate(c, poly({{W * 0.66, H * 0.08}, {W * 0.85, H * 0.08}, {W + 2, H * 0.32}, {W + 2, H * 0.56}, {W * 0.89, H * 0.74}, {W * 0.66, H * 0.74}}),
          kOlive);  // front armour
    plate(c, disc(W * 0.84, H * 0.33, 10.5), kIron);  // camera eye
    plate(c, disc(W * 0.84, H * 0.33, 7.5), kSteel, Shade::Ball, false);
    lamp(c, W * 0.845, H * 0.33, 3.2, kVisor);
    glowRect(c, W * 0.71, H * 0.58, W * 0.86, H * 0.63, kGlow);  // view slit
    for (double y : {H * 0.14, H * 0.40, H * 0.66}) bolt(c, W * 0.68, y);
    plate(c, rect(2, H * 0.64, W * 0.62, H * 0.64 + 12), kHaz);  // hazard band
    hazard(c, rect(4, H * 0.64 + 2, W * 0.62 - 2, H * 0.64 + 10), 6);
    groove(c, W * 0.62, 4, W * 0.62, H * 0.80);
    finish(c, "torso_heavy");
}

// ---- Heads ----

void headVisor() {  // 0.44 x 0.34: the flat helmet with a glowing visor under its brow
    Canvas c(0.44, 0.34, 4, 8, 6, 5);
    const double W = c.W, H = c.H;
    plate(c, rect(W * 0.30, H * 0.74, W * 0.62, H + 3), kIron, Shade::CylV);  // neck
    plate(c, cham(W * 0.18, H * 0.52, W * 0.94, H * 0.94, 0, 0, 9, 4), kGun);  // jaw
    vents(c, W * 0.56, H * 0.72, W * 0.80, H * 0.90, 3);
    plate(c, rect(5, -7, 8, H * 0.24), kIron, Shade::Flat, false);  // aerial
    plate(c, cham(W * 0.30, -6, W * 0.58, 4, 2, 2, 0, 0), kGun);  // top sensor
    fill(c, rect(W * 0.36, -4, W * 0.52, -2), kGreen);
    plate(c, poly({{1, H * 0.20}, {W * 0.20, -1}, {W * 0.76, -1}, {W + 4, H * 0.24}, {W + 4, H * 0.38}, {W * 0.56, H * 0.38}, {W * 0.50, H * 0.66}, {1, H * 0.66}}),
          kCream);  // helmet
    plate(c, poly({{W * 0.57, H * 0.38}, {W + 2, H * 0.38}, {W * 0.98, H * 0.62}, {W * 0.53, H * 0.62}}), kIron, Shade::Flat, false);  // visor recess
    bloom(c, W * 0.80, H * 0.50, 12, kVisor);
    glass(c, W * 0.62, H * 0.44, W * 0.97, H * 0.56, kVisor);
    decal(c, rect(W * 0.34, H * 0.08, W * 0.66, H * 0.08 + 3), kRed);
    groove(c, W * 0.42, H * 0.22, W * 0.42, H * 0.62);
    hub(c, W * 0.24, H * 0.42, 6.5);  // ear
    bolt(c, W * 0.50, H * 0.24);
    finish(c, "head_visor");
}

void domeSensor() {  // r 0.2: the round head with an iris lens
    Canvas c(0.4, 0.4, 4, 4, 4, 7);
    const double W = c.W, R = W * 0.5, cx = R + 6, cy = R - 3;
    plate(c, cham(R - 15, W - 7, R + 15, W + 6, 2, 2, 3, 3), kGun);  // collar
    plate(c, disc(R, R, R), kCream, Shade::Ball);
    decal(c, both(rect(0, R + 9, W, R + 14), disc(R, R, R - 1)), kOlive);
    groove(c, 2, R + 8, W - 2, R + 8);
    plate(c, disc(cx, cy, 13.5), kIron);  // lens housing
    plate(c, disc(cx, cy, 10.5), kLens, Shade::Ball, false);
    for (int k = 0; k < 6; ++k) {  // iris blades
        const double a = k * kPi / 3 + 0.3;
        seam(c, cx + 10 * std::cos(a), cy + 10 * std::sin(a), cx + 4.5 * std::cos(a + 1.0), cy + 4.5 * std::sin(a + 1.0), 0.62);
    }
    fill(c, disc(cx, cy, 3.6), kInk);
    fill(c, rect(cx - 6, cy - 7, cx - 3, cy - 5), kWhite);  // glint
    lamp(c, R - 13, R - 9, 2.0, kRed);
    for (double a : {2.6, 3.3, 4.0}) bolt(c, R + (R - 6) * std::cos(a), R + (R - 6) * std::sin(a));
    finish(c, "dome_sensor");
}

void antenna() {  // 0.5 x 0.06 (stands upright: its tip is at the right of the picture)
    Canvas c(0.5, 0.06, 1, 4, 4, 4);
    const double W = c.W, H = c.H, m = H * 0.5;
    plate(c, seg(8, m, W - 4, m, 1.4), kSteel);  // whip
    for (int k = 0; k < 4; ++k) plate(c, rect(9 + k * 4, m - 3.5, 11 + k * 4, m + 3.5), kBrass, Shade::Flat, false);  // spring
    plate(c, cham(0, m - 6, 8, m + 6, 0, 2, 2, 0), kGun);  // socket
    plate(c, rect(W * 0.56, m - 2.5, W * 0.56 + 5, m + 2.5), kIron, Shade::Flat, false);  // ferrule
    plate(c, disc(W - 1, m, 3.6), kRed, Shade::Ball);  // tip light
    finish(c, "antenna", 1);
}

// ---- Arms and weapons (root at the left) ----

void armUpper() {  // 0.45 x 0.14: a big shoulder block over a thin arm
    Canvas c(0.45, 0.14, 7, 10, 4, 8);
    const double W = c.W, H = c.H, m = H * 0.5;
    plate(c, seg(m, m, W - m, m, m - 1.5), kGun, Shade::CylH);  // arm tube
    plate(c, seg(m + 14, H + 1.5, W - m - 2, H + 1.5, 1.7), kBrass, Shade::Flat, false);  // hydraulic line
    plate(c, cham(m + 14, -3, W - m - 4, H - 1, 3, 3, 2, 2), kCream);  // sleeve
    decal(c, rect(W - m - 11, -3, W - m - 7, H - 1), kRed);
    hub(c, W - m, m, m + 1.5);  // elbow
    plate(c, poly({{-6, -4}, {3, -9}, {22, -9}, {28, -2}, {28, H + 1}, {22, H + 7}, {-1, H + 7}, {-6, H + 1}}), kCream);  // pauldron
    decal(c, poly({{-6, -4}, {3, -9}, {22, -9}, {25, -5}, {-6, -5}}), kOlive);
    groove(c, -4, H + 1, 26, H + 1);
    hub(c, m + 2, m, 6.5);
    bolt(c, 22, -1);
    bolt(c, 22, H - 3);
    finish(c, "arm_upper");
}

void cannon() {  // 0.5 x 0.2: a long barrel with a slotted muzzle brake
    Canvas c(0.5, 0.2, 3, 6, 7, 5);
    const double W = c.W, H = c.H, m = H * 0.5;
    plate(c, rect(W * 0.36, m - 4.5, W + 1, m + 4.5), kSteel, Shade::CylH);  // barrel
    plate(c, rect(W * 0.36, m - 6.5, W * 0.64, m + 6.5), kGun, Shade::CylH);  // recoil jacket
    for (double x = W * 0.42; x < W * 0.62; x += 5) seam(c, x, m - 5, x, m + 5, 0.62);
    plate(c, cham(W - 6, m - 8, W + 6, m + 8, 2, 2, 2, 2), kIron);  // muzzle brake
    for (double x : {W - 2.0, W + 2.0}) seam(c, x, m - 5, x, m + 5, 1.9);
    plate(c, rect(W * 0.08, -5, W * 0.34, 0), kIron);  // sight rail
    plate(c, cham(-2, -2, W * 0.42, H + 3, 4, 7, 6, 4), kCream);  // breech
    plate(c, cham(2, H * 0.52, W * 0.36, H + 1, 0, 0, 4, 3), kOlive, Shade::Flat, false);  // magazine
    decal(c, rect(W * 0.30, 0, W * 0.30 + 4, H * 0.50), kRed);
    hub(c, W * 0.15, m - 3, 5.5);
    bolt(c, W * 0.34, H - 5);
    bolt(c, 4, H - 5);
    finish(c, "cannon");
}

void gatling() {  // 0.46 x 0.22: a barrel cluster with its drum underneath
    Canvas c(0.46, 0.22, 3, 4, 6, 8);
    const double W = c.W, H = c.H, m = H * 0.5;
    for (double dy : {-7.5, -2.5, 2.5, 7.5}) plate(c, rect(W * 0.40, m + dy - 2.2, W + 4, m + dy + 2.2), kSteel, Shade::CylH, false);  // barrels
    for (double x : {W * 0.62, W * 0.90}) plate(c, rect(x, m - 11, x + 5, m + 11), kGun, Shade::CylH);  // clamps
    plate(c, disc(W * 0.24, H - 1, 9), kGun, Shade::Ball);  // ammo drum
    plate(c, disc(W * 0.24, H - 1, 3), kIron, Shade::Flat, false);
    plate(c, cham(-2, -2, W * 0.48, H - 3, 5, 3, 3, 5), kOlive);  // motor housing
    vents(c, 4, 3, W * 0.26, H * 0.40, 3);
    plate(c, rect(W * 0.36, 1, W * 0.48, H - 6), kIron, Shade::CylV, false);  // bearing
    hazard(c, rect(3, H * 0.52, W * 0.34, H * 0.52 + 6), 4);
    bolt(c, W * 0.30, 3);
    finish(c, "gatling");
}

void missilePod() {  // 0.4 x 0.3: the six-tube box of the shoulder launchers
    Canvas c(0.4, 0.3, 3, 5, 5, 4);
    const double W = c.W, H = c.H;
    plate(c, rect(W * 0.28, H - 3, W * 0.58, H + 3), kIron);  // mount
    plate(c, cham(-1, 1, W * 0.74, H, 5, 0, 0, 5), kOlive);  // body
    vents(c, 4, 8, W * 0.30, H * 0.44, 3);
    plate(c, rect(2, H * 0.60, W * 0.54, H * 0.60 + 8), kHaz);
    hazard(c, rect(3, H * 0.60 + 1, W * 0.54 - 1, H * 0.60 + 7), 4);
    plate(c, cham(W * 0.54, 2, W + 4, H + 1, 0, 4, 4, 0), kIron);  // launcher face
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 2; ++col) {
            const double x = W * 0.70 + col * W * 0.21, y = H * (0.25 + 0.27 * row);
            plate(c, disc(x, y, 4.8), kGun, Shade::Flat, false);
            fill(c, disc(x, y, 3.1), kInk);
            fill(c, disc(x + 0.5, y + 0.3, 2.0), kRed);  // warhead
            fill(c, disc(x, y - 0.5, 0.8), kGlow);
        }
    plate(c, cham(-2, -4, W + 3, 5, 3, 3, 0, 0), kCream);  // lid
    decal(c, rect(W * 0.10, -2, W * 0.34, 1), kRed);
    bolt(c, 3, H - 5);
    bolt(c, W * 0.46, 9);
    finish(c, "missile_pod");
}

void claw() {  // 0.26 x 0.24: the loader's pincer
    Canvas c(0.26, 0.24, 3, 5, 8, 5);
    const double W = c.W, H = c.H, m = H * 0.5;
    plate(c, poly({{W * 0.34, m - 6}, {W * 0.62, -4}, {W + 5, 0}, {W + 7, 9}, {W + 2, 8}, {W * 0.76, 5}, {W * 0.52, m - 1}}), kGun);
    plate(c, poly({{W * 0.34, m + 6}, {W * 0.62, H + 4}, {W + 5, H}, {W + 7, H - 9}, {W + 2, H - 8}, {W * 0.76, H - 5}, {W * 0.52, m + 1}}), kGun);
    decal(c, rect(W + 1, -5, W + 8, H + 5), kSteel);  // tips
    plate(c, rect(W * 0.40, m - 2, W * 0.66, m + 2), kBrass, Shade::CylH, false);  // ram
    plate(c, cham(-2, m - 10, W * 0.46, m + 10, 3, 5, 5, 3), kCream);  // wrist
    decal(c, rect(1, m - 9, 4, m + 9), kRed);
    hub(c, W * 0.28, m, 6);
    finish(c, "claw");
}

void blade() {  // 0.7 x 0.1: the long blades of the sketches, with a hot cutting edge
    Canvas c(0.7, 0.1, 2, 5, 5, 5);
    const double W = c.W, H = c.H, m = H * 0.5;
    plate(c, poly({{W * 0.16, 0}, {W * 0.80, 0}, {W + 4, m + 2}, {W * 0.86, H}, {W * 0.16, H}}), kSteel);
    decal(c, poly({{W * 0.18, H - 4}, {W * 0.87, H - 4}, {W + 4, m - 1}, {W + 4, m + 4}, {W * 0.86, H}, {W * 0.18, H}}), kGlow);
    groove(c, W * 0.20, m - 3, W * 0.82, m - 3);
    plate(c, rect(-1, m - 4.5, W * 0.11, m + 4.5), kGun, Shade::CylH);  // hilt
    plate(c, cham(W * 0.09, -4, W * 0.18, H + 4, 2, 2, 2, 2), kCream);  // guard
    decal(c, rect(W * 0.12, -3, W * 0.15, H + 3), kRed);
    finish(c, "blade", 1);
}

// ---- Legs (hanging down: upper end at the left, front at the top of the picture) ----

void legThigh() {  // 0.45 x 0.16: armour bulging over the front, a piston along the back
    Canvas c(0.45, 0.16, 5, 9, 3, 6);
    const double W = c.W, H = c.H, m = H * 0.5;
    plate(c, seg(m, m, W - m, m, m - 2), kGun, Shade::CylH);  // strut
    plate(c, rect(W * 0.30, H - 1, W * 0.84, H + 2.5), kSteel, Shade::CylH, false);  // piston
    plate(c, rect(W * 0.22, H - 3, W * 0.36, H + 4), kIron);
    plate(c, poly({{m + 5, -2}, {W * 0.40, -8}, {W * 0.78, -8}, {W - 1, -3}, {W - 1, H - 3}, {m + 7, H - 3}}), kCream);  // armour
    decal(c, poly({{W * 0.68, -8}, {W * 0.78, -8}, {W - 1, -3}, {W - 1, H - 3}, {W * 0.68, H - 3}}), kOlive);
    decal(c, rect(W * 0.42, -7, W * 0.42 + 4, H - 4), kRed);
    groove(c, W * 0.66, -6, W * 0.66, H - 5);
    bolt(c, W * 0.54, -4);
    bolt(c, W * 0.54, H - 8);
    hub(c, m, m, m + 3);  // hip
    finish(c, "leg_thigh");
}

void legShin() {  // 0.45 x 0.13 (and the reverse leg's 0.5 x 0.12): a guard that flares towards the ankle
    Canvas c(0.45, 0.13, 6, 10, 3, 6);
    const double W = c.W, H = c.H, m = H * 0.5;
    plate(c, seg(m, m, W - m, m, m - 2), kIron, Shade::CylH);  // strut
    plate(c, rect(W * 0.26, H - 1, W * 0.86, H + 2.5), kBrass, Shade::CylH, false);  // calf piston
    plate(c, poly({{m + 9, -1}, {W * 0.50, -4}, {W * 0.84, -9}, {W, -6}, {W, H - 2}, {W * 0.60, H - 2}, {m + 11, H - 4}}), kCream);  // guard
    decal(c, poly({{W * 0.74, -8}, {W * 0.84, -9}, {W, -6}, {W, H - 2}, {W * 0.74, H - 2}}), kOlive);
    vents(c, W * 0.50, 1, W * 0.68, H - 5, 3);
    groove(c, W * 0.72, -6, W * 0.72, H - 3);
    hub(c, m, m, m + 3.5);  // knee
    plate(c, cham(m - 8, -9, m + 8, -1, 3, 3, 0, 0), kCream);  // knee cap
    decal(c, rect(m - 2, -8, m + 2, -2), kRed);
    finish(c, "leg_shin");
}

void foot() {  // 0.36 x 0.12 (toes right): the chunky boot with a red sole line
    Canvas c(0.36, 0.12, 4, 12, 6, 3);
    const double W = c.W, H = c.H;
    plate(c, cham(-3, H - 6, W + 5, H + 2, 2, 3, 1, 1), kRubber);  // sole
    for (double x = 2; x < W + 2; x += 6) seam(c, x, H - 1, x, H + 1, 2.6);  // tread
    plate(c, rect(-2, H - 9, W + 4, H - 5), kRed);  // sole line
    plate(c, cham(W * 0.16, -11, W * 0.58, 3, 3, 3, 0, 0), kGun);  // ankle housing
    plate(c, poly({{-1, H - 8}, {-1, 0}, {W * 0.56, -3}, {W * 0.80, 2}, {W + 4, H - 10}, {W + 4, H - 8}}), kCream);  // upper
    hazard(c, poly({{W * 0.78, 1}, {W * 0.84, 1}, {W + 4, H - 10}, {W + 4, H - 8}, {W * 0.78, H - 8}}), 4);  // toe cap
    groove(c, W * 0.30, -1, W * 0.30, H - 9);
    hub(c, W * 0.37, -4, 5.5);
    bolt(c, 3, 2);
    finish(c, "foot");
}

void footClaw() {  // 0.4 x 0.13 (toes right): the Vulture's bird foot
    Canvas c(0.4, 0.13, 4, 11, 8, 4);
    const double W = c.W, H = c.H;
    plate(c, poly({{8, H * 0.30}, {-3, H + 3}, {2, H + 3}, {15, H * 0.62}}), kGun);  // heel spur
    for (double x : {W * 0.52, W * 0.70, W * 0.86})  // three talons
        plate(c, poly({{x - 6, H * 0.20}, {x + 6, H * 0.16}, {x + 13, H - 3}, {x + 12, H + 3}, {x + 2, H * 0.74}}), kGun);
    decal(c, rect(-4, H - 1, W + 8, H + 4), kSteel);  // tips
    plate(c, cham(W * 0.16, -10, W * 0.54, 2, 3, 3, 0, 0), kGun);  // ankle housing
    plate(c, cham(1, -3, W * 0.76, H * 0.60, 4, 7, 3, 3), kTan);  // foot plate
    decal(c, rect(W * 0.56, -2, W * 0.56 + 4, H * 0.60 - 1), kRed);
    hub(c, W * 0.35, -3, 5.5);
    bolt(c, 5, 1);
    finish(c, "foot_claw");
}

void pistonLeg() {  // 0.12 x 0.6 (upright: hip at the top): a sprung strut
    Canvas c(0.12, 0.6, 6, 3, 6, 3);
    const double W = c.W, H = c.H, m = W * 0.5;
    plate(c, rect(m - 2.5, H * 0.40, m + 2.5, H - 2), kSteel, Shade::CylV);  // rod
    for (double y = H * 0.57; y < H - 9; y += 5) plate(c, rect(m - 6.5, y, m + 6.5, y + 2.6), kBrass, Shade::CylV, false);  // spring
    plate(c, cham(m - 7, H - 8, m + 7, H + 1, 2, 2, 2, 2), kIron);  // foot clevis
    plate(c, cham(-1, 2, W + 1, H * 0.53, 3, 3, 2, 2), kGun, Shade::CylV);  // sleeve
    plate(c, rect(-3, H * 0.50, W + 3, H * 0.50 + 5), kIron);  // seal
    plate(c, cham(-4, 9, W + 4, H * 0.38, 3, 3, 3, 3), kCream);  // shell
    decal(c, rect(-4, H * 0.30, W + 4, H * 0.30 + 3), kRed);
    groove(c, -2, H * 0.20, W + 2, H * 0.20);
    hub(c, m, 5, 6.5);  // hip
    finish(c, "piston_leg");
}

// ---- Mobility ----

void bogie() {  // 0.8 x 0.12: a beam with a mudguard over each axle
    Canvas c(0.8, 0.12, 3, 6, 3, 3);
    const double W = c.W, H = c.H, m = H * 0.5;
    plate(c, cham(0, 1, W, H, 4, 4, 6, 6), kGun);  // beam
    for (double x = 26; x < W - 22; x += 10) bolt(c, x, H - 5);
    plate(c, cham(W * 0.36, -5, W * 0.64, H - 3, 3, 3, 0, 0), kTan);  // mount
    plate(c, rect(W * 0.39, 1, W * 0.61, 8), kHaz);
    hazard(c, rect(W * 0.39 + 1, 2, W * 0.61 - 1, 7), 4);
    for (double x : {W * 0.125, W * 0.875}) {
        plate(c, cham(x - 15, -4, x + 15, 5, 4, 4, 0, 0), kCream);  // mudguard
        decal(c, rect(x - 13, 1, x + 13, 3), kRed);
        hub(c, x, m + 2, 5.5);
    }
    finish(c, "bogie");
}

void wheel() {  // r 0.2 (and the single wheel's 0.22): the lugged tyre of the two-wheeler
    Canvas c(0.4, 0.4, 4, 4, 4, 4);
    const double W = c.W, R = W * 0.5;
    for (int k = 0; k < 14; ++k) {  // lugs
        const double a = k * kPi / 7;
        plate(c, disc(R + (R + 0.5) * std::cos(a), R + (R + 0.5) * std::sin(a), 3.2), kRubber, Shade::Flat, false);
    }
    plate(c, disc(R, R, R), kRubber);
    for (int k = 0; k < 14; ++k) {  // tread cuts on the side wall
        const double a = (k + 0.5) * kPi / 7;
        seam(c, R + (R - 6) * std::cos(a), R + (R - 6) * std::sin(a), R + (R - 2) * std::cos(a), R + (R - 2) * std::sin(a), 1.9);
    }
    plate(c, disc(R, R, R * 0.64), kCream);  // rim
    plate(c, disc(R, R, R * 0.50), kIron, Shade::Flat, false);  // dish
    for (int k = 0; k < 3; ++k) {  // spokes: they show the wheel turning
        const double a = k * 2 * kPi / 3 + 0.4;
        plate(c, seg(R, R, R + R * 0.52 * std::cos(a), R + R * 0.52 * std::sin(a), 3.0), kCream, Shade::Flat, false);
    }
    decal(c, disc(R + R * 0.57 * std::cos(2.5), R + R * 0.57 * std::sin(2.5), 3.0), kRed);  // valve mark
    plate(c, disc(R, R, R * 0.26), kBrass, Shade::Ball, false);  // hub cap
    bolt(c, R - 1, R - 1);
    finish(c, "wheel");
}

void jumpJet() {  // 0.22 x 0.3 (nozzle down)
    Canvas c(0.22, 0.3, 5, 4, 6, 6);
    const double W = c.W, H = c.H;
    plate(c, poly({{W * 0.24, H * 0.58}, {W * 0.76, H * 0.58}, {W + 4, H + 4}, {-4, H + 4}}), kIron, Shade::CylV);  // bell
    for (double y : {H * 0.74, H * 0.86}) seam(c, -2, y, W + 2, y, 1.5);
    decal(c, rect(-4, H, W + 4, H + 4), kBrass);  // scorched rim
    plate(c, seg(W + 2, H * 0.34, W + 2, H * 0.58, 1.8), kBrass, Shade::Flat, false);  // fuel line
    plate(c, cham(0, 2, W, H * 0.66, 5, 5, 3, 3), kGun, Shade::CylV);  // tank
    plate(c, cham(-3, -2, W + 3, H * 0.36, 5, 5, 2, 2), kCream);  // cowl
    vents(c, 4, 3, W - 4, H * 0.18, 3);
    decal(c, rect(-3, H * 0.25, W + 3, H * 0.25 + 3), kRed);
    plate(c, rect(-1, H * 0.50, W + 1, H * 0.50 + 5), kIron);  // clamp
    bolt(c, 2, H * 0.50 + 1);
    bolt(c, W - 4, H * 0.50 + 1);
    finish(c, "jump_jet");
}

void rotor() {  // 0.7 x 0.14 (lifts upwards): the drone's rotor seen edge-on, with the blur of its disc
    Canvas c(0.7, 0.14, 5, 4, 5, 3);
    const double W = c.W, H = c.H, m = W * 0.5;
    plate(c, cham(m - 15, H - 10, m + 15, H + 1, 3, 3, 4, 4), kGun);  // motor
    decal(c, rect(m - 11, H - 7, m + 11, H - 5), kRed);
    plate(c, rect(m - 3, 4, m + 3, H - 8), kSteel, Shade::CylV);  // mast
    plate(c, poly({{m, 0}, {W + 3, 2}, {W + 4, 5}, {m, 7}}), kIron);  // blades
    plate(c, poly({{m, 0}, {-3, 2}, {-4, 5}, {m, 7}}), kIron);
    decal(c, rect(W - 9, -1, W + 5, 8), kHaz);  // tips
    decal(c, rect(-5, -1, 9, 8), kHaz);
    plate(c, cham(m - 7, -3, m + 7, 8, 3, 3, 2, 2), kCream);  // hub
    bolt(c, m - 1, 1);
    wear(c, 5);
    ink(c, 1);
    for (int y = 0; y < c.h; ++y)  // the spinning disc: a faint haze around the blades
        for (int x = 0; x < c.w; ++x) {
            const double dx = (x - c.ox + 0.5 - m) / (m + 5), dy = (y - c.oy + 0.5 - 3.5) / 6.5;
            if (!c.solid(x, y) && dx * dx + dy * dy <= 1.0) c.set(x, y, kSteel, (x + y) % 2 ? 70 : 40);
        }
    save(c, "rotor");
}

// ---- Tail (root at the left) ----

void tailBoom() {  // 0.7 x 0.12: a tapering spine under overlapping back plates
    Canvas c(0.7, 0.12, 5, 6, 3, 4);
    const double W = c.W, H = c.H, m = H * 0.5;
    plate(c, poly({{2, 0}, {W - 1, m - 3}, {W - 1, m + 3}, {2, H}}), kIron, Shade::CylH);  // spine
    for (int k = 4; k >= 0; --k) {  // back plates, each over the next one towards the tip
        const double x0 = 12 + k * 15.0, top = m - (m + 3.5) * (1.0 - k * 0.15);
        plate(c, poly({{x0, top}, {x0 + 12, top + 1.2}, {x0 + 18, m - 1}, {x0 + 18, m + 1}, {x0, m + 2}}), k % 2 ? kOlive : kCream);
    }
    hub(c, m, m, m + 2.5);  // root joint
    finish(c, "tail_boom");
}

void tailTip() {  // r 0.14: a counterweight with a warning band and a tail light
    Canvas c(0.28, 0.28, 3, 3, 3, 3);
    const double W = c.W, R = W * 0.5;
    plate(c, disc(R, R, R), kGun, Shade::Ball);
    hazard(c, both(rect(R - 5, 0, R + 5, W), disc(R, R, R - 2)), 4);
    lamp(c, R, R, 3.4, kGlow);
    for (double a : {0.5, 2.6, 3.7, 5.8}) bolt(c, R + (R - 5) * std::cos(a) - 1, R + (R - 5) * std::sin(a) - 1);
    finish(c, "tail_tip");
}

// Where each part's box is in its picture: "name x0 y0 x1 y1" in pixels, one sprite per line.
bool writeBoxes() {
    std::ofstream f(gOutDir + "/boxes.txt", std::ios::binary);
    f << "# The part's box inside each picture of this folder, in pixels: name left top right bottom.\n"
         "# The game stretches that rectangle over the part; what is outside it overhangs the part.\n"
         "# A picture without a line here is stretched over the part as a whole.\n";
    for (const Done& d : gDone)
        f << d.name << " " << d.c.ox << " " << d.c.oy << " " << d.c.ox + (int)d.c.W << " " << d.c.oy + (int)d.c.H << "\n";
    return (bool)f;
}

// Every sprite on one picture, enlarged, with its part's box marked: for looking them over.
bool writeSheet(const std::string& path) {
    const int scale = 3, gap = 14, maxW = 1500;
    std::vector<std::pair<int, int>> at;
    int x = gap, y = gap, rowH = 0, sheetW = 0;
    for (const Done& d : gDone) {
        const int w = d.c.w * scale, h = d.c.h * scale;
        if (x + w + gap > maxW) x = gap, y += rowH + gap, rowH = 0;
        at.push_back({x, y});
        x += w + gap;
        rowH = std::max(rowH, h);
        sheetW = std::max(sheetW, x);
    }
    const int sheetH = y + rowH + gap;
    std::vector<uint8_t> px((size_t)sheetW * sheetH * 4);
    for (size_t i = 0; i < px.size(); i += 4) px[i] = 92, px[i + 1] = 100, px[i + 2] = 110, px[i + 3] = 255;
    for (size_t k = 0; k < gDone.size(); ++k) {
        const Canvas& c = gDone[k].c;
        for (int sy = 0; sy < c.h * scale; ++sy)
            for (int sx = 0; sx < c.w * scale; ++sx) {
                const int ix = sx / scale, iy = sy / scale;
                uint8_t* out = &px[((size_t)(at[k].second + sy) * sheetW + at[k].first + sx) * 4];
                const bool inBox = ix >= c.ox && ix < c.ox + (int)c.W && iy >= c.oy && iy < c.oy + (int)c.H;
                if (inBox) out[0] = 104, out[1] = 113, out[2] = 124;
                const uint8_t* in = &c.px[((size_t)iy * c.w + ix) * 4];
                for (int ch = 0; ch < 3; ++ch) out[ch] = (uint8_t)((in[ch] * in[3] + out[ch] * (255 - in[3])) / 255);
            }
    }
    return mech::writePngRgba(path, sheetW, sheetH, px);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: gen_part_sprites OUT_DIR [--sheet FILE]   (the folder must exist, e.g. gfx/parts)\n";
        return 2;
    }
    gOutDir = argv[1];
    void (*const all[])() = {torsoLight, torsoHeavy, headVisor, domeSensor, antenna, armUpper,  cannon,   gatling,
                             missilePod, claw,       blade,     legThigh,   legShin, foot,      footClaw, pistonLeg,
                             bogie,      wheel,      jumpJet,   rotor,      tailBoom, tailTip};
    for (auto draw : all) draw();
    const int total = (int)(sizeof(all) / sizeof(all[0]));
    bool ok = gWritten == total;
    if (!writeBoxes()) {
        std::cerr << "could not write " << gOutDir << "/boxes.txt\n";
        ok = false;
    }
    std::cout << gWritten << " of " << total << " sprites written to " << gOutDir << "\n";
    if (argc >= 4 && std::string(argv[2]) == "--sheet") {
        if (writeSheet(argv[3])) {
            std::cout << "sheet written to " << argv[3] << "\n";
        } else {
            std::cerr << "could not write " << argv[3] << "\n";
            ok = false;
        }
    }
    return ok ? 0 : 1;
}
