// Draws the placeholder character sheets of gfx/characters (see src/render/character_sprite.h): the
// player's character and the people of the world, each as one picture of animation frames plus a
// descriptor that says where the frames are. Not part of the game:
//   cmake --build --preset windows-debug --target gen_character_sprites
//   build/windows-debug/gen_character_sprites gfx/characters [--sheet FILE]
// One rig (hip, two legs with knees, a torso, two arms with elbows, a head) is posed per frame and
// dressed per look, so every character has the same animations: idle, walk, run, jump, fall, talk.
// Frames face right (the game mirrors them), are painted at 32 pixels per metre and written twice
// that size (64 pixels per metre, like scenery). Real art replaces a PNG + JSON pair without code
// changes. --sheet writes a few frames of every character onto one picture: look at that instead.
#include "util/png_writer.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

constexpr double kPx = 32.0;  // pixels per metre while painting
constexpr int kOut = 2;       // each painted pixel is written this many times each way
constexpr int kFrameW = 48, kFrameH = 64;  // one frame, painted pixels (1.5 x 2 m)
constexpr int kFeetGap = 3;   // painted pixels between the soles and the frame's bottom edge
constexpr int kCols = 8;      // frames per row of the sheet

struct Rgb {
    double r, g, b;
    Rgb operator*(double f) const { return Rgb{std::min(1.0, r * f), std::min(1.0, g * f), std::min(1.0, b * f)}; }
};
const Rgb kInk{0.10, 0.09, 0.11};

// A picture: x right, y down, pixels.
struct Img {
    int w = 0, h = 0;
    std::vector<double> px;  // rgba, 0..1
    Img(int pw, int ph) : w(pw), h(ph) { px.assign((size_t)w * h * 4, 0.0); }
    bool in(int x, int y) const { return x >= 0 && y >= 0 && x < w && y < h; }
    double* at(int x, int y) { return &px[((size_t)y * w + x) * 4]; }
    const double* at(int x, int y) const { return &px[((size_t)y * w + x) * 4]; }
    bool solid(int x, int y) const { return in(x, y) && at(x, y)[3] > 0.5; }
    void put(int x, int y, Rgb c) {
        if (!in(x, y)) return;
        double* p = at(x, y);
        p[0] = c.r, p[1] = c.g, p[2] = c.b, p[3] = 1.0;
    }
    void mul(int x, int y, double f) {
        if (!solid(x, y)) return;
        double* p = at(x, y);
        for (int k = 0; k < 3; ++k) p[k] = std::clamp(p[k] * f, 0.0, 1.0);
    }
    void ellipse(double cx, double cy, double rx, double ry, Rgb c) {
        for (int y = (int)std::floor(cy - ry); y <= (int)std::ceil(cy + ry); ++y)
            for (int x = (int)std::floor(cx - rx); x <= (int)std::ceil(cx + rx); ++x) {
                const double dx = (x + 0.5 - cx) / rx, dy = (y + 0.5 - cy) / ry;
                if (dx * dx + dy * dy <= 1.0) put(x, y, c);
            }
    }
    void rect(double x0, double y0, double x1, double y1, Rgb c) {
        for (int y = (int)std::lround(y0); y < (int)std::lround(y1); ++y)
            for (int x = (int)std::lround(x0); x < (int)std::lround(x1); ++x) put(x, y, c);
    }
    void line(double x0, double y0, double x1, double y1, double t, Rgb c) {
        const double dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy, r = t * 0.5;
        for (int y = (int)std::floor(std::min(y0, y1) - r); y <= (int)std::ceil(std::max(y0, y1) + r); ++y)
            for (int x = (int)std::floor(std::min(x0, x1) - r); x <= (int)std::ceil(std::max(x0, x1) + r); ++x) {
                const double qx = x + 0.5 - x0, qy = y + 0.5 - y0;
                const double k = len2 > 1e-9 ? std::clamp((qx * dx + qy * dy) / len2, 0.0, 1.0) : 0.0;
                const double ex = qx - dx * k, ey = qy - dy * k;
                if (ex * ex + ey * ey <= r * r) put(x, y, c);
            }
    }
    // Light from the top left, then the dark line around the silhouette.
    void finish(double shade) {
        std::vector<char> s((size_t)w * h);
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) s[(size_t)y * w + x] = solid(x, y);
        const auto on = [&](int x, int y) { return in(x, y) && s[(size_t)y * w + x]; };
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                if (!on(x, y)) continue;
                mul(x, y, shade);
                if (!(on(x - 1, y) && on(x + 1, y) && on(x, y - 1) && on(x, y + 1)))
                    put(x, y, kInk);
                else if (!on(x, y - 2) || !on(x - 2, y))
                    mul(x, y, 1.14);
                else if (!on(x, y + 2) || !on(x + 2, y))
                    mul(x, y, 0.80);
            }
    }
    void over(const Img& top, int ox = 0, int oy = 0) {
        for (int y = 0; y < top.h; ++y)
            for (int x = 0; x < top.w; ++x)
                if (top.solid(x, y)) {
                    const double* p = top.at(x, y);
                    put(ox + x, oy + y, Rgb{p[0], p[1], p[2]});
                }
    }
};

// ---- The looks ----
enum Hat { NoHat, Cap, Helmet, Brim };
struct Look {
    const char* name;
    const char* label;
    double scale;  // 1 = an adult of 1.6 m
    Rgb skin, hair, top, legs, shoes, trim;
    Hat hat = NoHat;
    bool beard = false, apron = false, coat = false, goggles = false, glasses = false, scarf = false, bun = false;
    bool bot = false;  // a helper robot: a box head with a visor, metal limbs
    double stoop = 0.0;  // rad: how far it leans forward at rest
};

struct Pose {
    double leg[2] = {0.0, 0.0}, knee[2] = {0.0, 0.0};  // near, far: thigh from straight down (+ = forward), knee bend
    double arm[2] = {0.0, 0.0}, elbow[2] = {0.0, 0.0};  // shoulder from straight down (+ = forward), elbow bend
    double lean = 0.0;  // rad forward
    double rise = 0.0;  // m: the shoulders lifted (breathing)
    double air = -1.0;  // >= 0: off the ground, the hip this high (x scale); else the lowest foot stands on it
    bool mouth = false;
};

struct P {
    double x, y;  // m, feet at 0,0, y up
};
P polar(P from, double len, double angle) {  // angle from straight down, + = forward
    return P{from.x + len * std::sin(angle), from.y - len * std::cos(angle)};
}

// One frame of one character.
Img drawFrame(const Look& L, const Pose& p) {
    const double s = L.scale;
    const double thigh = 0.40 * s, shin = 0.39 * s, torso = 0.47 * s, upper = 0.27 * s, lower = 0.25 * s;
    const double headR = 0.155 * std::sqrt(s), legT = 0.15 * s, armT = 0.115 * s, bodyT = 0.33 * s;
    const double shoe = 0.065 * s;
    const double lean = p.lean + L.stoop;

    P hip{0.0, 0.0}, kneeAt[2], foot[2];
    for (int k = 0; k < 2; ++k) {
        kneeAt[k] = polar(hip, thigh, p.leg[k]);
        foot[k] = polar(kneeAt[k], shin, p.leg[k] - p.knee[k]);
    }
    const double lift = p.air >= 0.0 ? p.air * s : shoe - std::min(foot[0].y, foot[1].y);
    const auto up = [&](P& q) { q.y += lift; };
    up(hip);
    for (int k = 0; k < 2; ++k) up(kneeAt[k]), up(foot[k]);
    const P shoulder{hip.x + torso * std::sin(lean), hip.y + torso * std::cos(lean) + p.rise};
    const P head{shoulder.x + (headR + 0.035 * s) * std::sin(lean) + 0.015, shoulder.y + (headR + 0.035 * s) * std::cos(lean)};
    P elbowAt[2], hand[2];
    const P armRoot{shoulder.x, shoulder.y - 0.05 * s};
    for (int k = 0; k < 2; ++k) {
        elbowAt[k] = polar(armRoot, upper, p.arm[k]);
        hand[k] = polar(elbowAt[k], lower, p.arm[k] + p.elbow[k]);
    }

    const double ox = kFrameW * 0.5, oy = kFrameH - kFeetGap;
    const auto X = [&](const P& q) { return ox + q.x * kPx; };
    const auto Y = [&](const P& q) { return oy - q.y * kPx; };
    const auto limb = [&](Img& c, P a, P b, double t, Rgb col) { c.line(X(a), Y(a), X(b), Y(b), t * kPx, col); };
    const Rgb metal = L.top, joint = L.trim;

    const auto drawLeg = [&](Img& c, int k) {
        limb(c, hip, kneeAt[k], legT, L.legs);
        limb(c, kneeAt[k], foot[k], legT * 0.9, L.legs);
        if (L.bot) c.ellipse(X(kneeAt[k]), Y(kneeAt[k]), legT * 0.45 * kPx, legT * 0.45 * kPx, joint);
        limb(c, foot[k], P{foot[k].x + 0.09 * s, foot[k].y - 0.01}, shoe * 1.7, L.shoes);
    };
    const auto drawArm = [&](Img& c, int k) {
        limb(c, armRoot, elbowAt[k], armT, L.coat ? L.trim : L.top);
        limb(c, elbowAt[k], hand[k], armT * 0.9, L.coat ? L.trim : L.bot ? metal : L.top);
        if (L.bot) c.ellipse(X(elbowAt[k]), Y(elbowAt[k]), armT * 0.5 * kPx, armT * 0.5 * kPx, joint);
        c.ellipse(X(hand[k]), Y(hand[k]), 0.055 * s * kPx, 0.055 * s * kPx, L.bot ? joint : L.skin);
    };

    Img frame(kFrameW, kFrameH);
    {  // the far side, in the shade
        Img c(kFrameW, kFrameH);
        drawArm(c, 1);
        c.finish(0.70);
        frame.over(c);
        Img d(kFrameW, kFrameH);
        drawLeg(d, 1);
        d.finish(0.70);
        frame.over(d);
    }
    {  // near leg, body, head
        Img c(kFrameW, kFrameH);
        drawLeg(c, 0);
        if (L.coat) {  // a long coat hangs over the hips
            const P hem{hip.x - 0.02, hip.y - 0.24 * s};
            limb(c, shoulder, hem, bodyT * 1.02, L.trim);
            limb(c, P{shoulder.x + 0.06 * s, shoulder.y - 0.08 * s}, P{hip.x + 0.07 * s, hip.y}, bodyT * 0.3, L.top);
        } else {
            limb(c, P{hip.x, hip.y + 0.04 * s}, shoulder, bodyT, L.top);
            limb(c, P{hip.x, hip.y - 0.02 * s}, P{hip.x, hip.y + 0.05 * s}, bodyT * 0.95, L.legs);  // the hips
        }
        if (L.apron) limb(c, P{hip.x + 0.07 * s, hip.y - 0.16 * s}, P{shoulder.x + 0.07 * s, shoulder.y - 0.14 * s}, bodyT * 0.6, L.trim);
        if (L.bot) {  // a chest light and a belt of rivets
            c.rect(X(shoulder) + 1, Y(shoulder) + 4, X(shoulder) + 4, Y(shoulder) + 7, Rgb{0.35, 0.90, 0.95});
            c.rect(X(hip) - bodyT * 0.5 * kPx + 1, Y(hip) - 3, X(hip) + bodyT * 0.5 * kPx - 1, Y(hip) - 1, joint);
        }
        const double hx = X(head), hy = Y(head), r = headR * kPx;
        if (L.bot) {
            c.rect(hx - r, hy - r * 0.9, hx + r, hy + r * 0.8, metal);
            c.rect(hx - r * 0.1, hy - r * 0.35, hx + r, hy + r * 0.15, Rgb{0.12, 0.14, 0.18});  // the visor
            c.rect(hx + r * 0.35, hy - r * 0.25, hx + r * 0.75, hy + r * 0.05, p.mouth ? Rgb{1.0, 0.95, 0.5} : Rgb{0.35, 0.90, 0.95});
            c.line(hx - r * 0.3, hy - r * 0.9, hx - r * 0.3, hy - r * 1.6, 1.2, joint);  // the antenna
            c.ellipse(hx - r * 0.3, hy - r * 1.7, 1.5, 1.5, Rgb{0.95, 0.35, 0.30});
        } else {
            if (L.scarf) limb(c, P{shoulder.x - 0.02, shoulder.y + 0.01}, P{shoulder.x + 0.06 * s, shoulder.y + 0.03 * s}, 0.13 * s, L.trim);
            c.ellipse(hx - r * 0.08, hy - r * 0.10, r * 1.04, r * 1.06, L.hair);  // hair all round ...
            c.ellipse(hx + r * 0.16, hy + r * 0.14, r * 0.86, r * 0.84, L.skin);  // ... the face in front of it
            if (L.bun) c.ellipse(hx - r * 1.05, hy - r * 0.55, r * 0.42, r * 0.42, L.hair);
            if (L.beard) {
                c.ellipse(hx + r * 0.30, hy + r * 0.72, r * 0.62, r * 0.55, L.hair);
                c.ellipse(hx + r * 0.42, hy + r * 0.20, r * 0.50, r * 0.34, L.skin);
            }
            c.put((int)(hx + r * 0.52), (int)(hy - r * 0.02), kInk);  // the eye
            if (L.glasses) {
                c.rect(hx + r * 0.25, hy - r * 0.22, hx + r * 0.85, hy + r * 0.20, Rgb{0.75, 0.90, 0.98});
                c.put((int)(hx + r * 0.52), (int)(hy - r * 0.02), kInk);
                c.line(hx - r * 0.6, hy - r * 0.05, hx + r * 0.25, hy - r * 0.05, 1.0, kInk);
            }
            if (p.mouth) c.put((int)(hx + r * 0.50), (int)(hy + r * 0.50), Rgb{0.45, 0.18, 0.16});
            if (L.goggles) {  // pushed up on the forehead
                c.line(hx - r * 0.9, hy - r * 0.48, hx + r * 0.9, hy - r * 0.48, 1.6, kInk);
                c.rect(hx + r * 0.25, hy - r * 0.75, hx + r * 0.80, hy - r * 0.30, Rgb{0.55, 0.85, 0.95});
            }
            if (L.hat == Cap) {
                c.ellipse(hx - r * 0.05, hy - r * 0.55, r * 1.02, r * 0.62, L.trim);
                c.rect(hx - r * 1.0, hy - r * 0.50, hx + r * 1.02, hy - r * 0.34, L.trim);
                c.line(hx + r * 0.7, hy - r * 0.38, hx + r * 1.55, hy - r * 0.34, 1.6, L.trim * 0.8);  // the peak
            } else if (L.hat == Helmet) {
                c.ellipse(hx, hy - r * 0.38, r * 1.14, r * 0.86, L.trim);
                c.rect(hx - r * 1.14, hy - r * 0.34, hx + r * 1.30, hy - r * 0.14, L.trim * 0.82);
                c.rect(hx - r * 1.14, hy - r * 0.14, hx + r * 1.3, hy + r * 1.2, Rgb{0, 0, 0});  // (cut below, see next)
            } else if (L.hat == Brim) {
                c.ellipse(hx - r * 0.05, hy - r * 0.72, r * 0.78, r * 0.56, L.trim);
                c.line(hx - r * 1.5, hy - r * 0.42, hx + r * 1.55, hy - r * 0.42, 1.8, L.trim * 0.85);
            }
            if (L.hat == Helmet) {  // the helmet's cut-out was painted black as a marker: put the face back
                for (int y = 0; y < c.h; ++y)
                    for (int x = 0; x < c.w; ++x) {
                        double* q = c.at(x, y);
                        if (q[3] > 0.5 && q[0] == 0.0 && q[1] == 0.0 && q[2] == 0.0) q[3] = 0.0;
                    }
                Img f(kFrameW, kFrameH);
                f.ellipse(hx + r * 0.16, hy + r * 0.30, r * 0.86, r * 0.70, L.skin);
                f.put((int)(hx + r * 0.52), (int)(hy + r * 0.10), kInk);
                if (p.mouth) f.put((int)(hx + r * 0.50), (int)(hy + r * 0.58), Rgb{0.45, 0.18, 0.16});
                Img body = c;
                c = Img(kFrameW, kFrameH);
                c.over(f);
                c.over(body);
            }
        }
        c.finish(1.0);
        frame.over(c);
    }
    {  // the near arm, over the body
        Img c(kFrameW, kFrameH);
        drawArm(c, 0);
        c.finish(1.0);
        frame.over(c);
    }
    return frame;
}

// ---- The animations ----
struct Anim {
    const char* name;
    int frames;
    double fps;
    Pose (*pose)(int i, int n);
};
Pose idlePose(int i, int) {
    Pose p;
    const double b = i == 1 || i == 2 ? 1.0 : 0.0;
    p.leg[0] = 0.07, p.leg[1] = -0.07;
    p.knee[0] = p.knee[1] = 0.04;
    p.arm[0] = 0.05 + 0.04 * b, p.arm[1] = -0.06 - 0.04 * b;
    p.elbow[0] = p.elbow[1] = 0.18;
    p.rise = 0.032 * b;
    return p;
}
Pose stride(int i, int n, double amp, double bias, double kneeRest, double kneeLift, double armAmp, double elbow, double lean) {
    Pose p;
    for (int k = 0; k < 2; ++k) {
        const double ph = 2.0 * M_PI * i / n + (k ? M_PI : 0.0);
        p.leg[k] = bias + amp * std::sin(ph);
        p.knee[k] = kneeRest + kneeLift * std::max(0.0, std::cos(ph));  // bent while it swings forward
        p.arm[k] = -armAmp * std::sin(ph);
        p.elbow[k] = elbow;
    }
    p.lean = lean;
    return p;
}
Pose walkPose(int i, int n) { return stride(i, n, 0.46, 0.0, 0.10, 0.75, 0.42, 0.28, 0.04); }
Pose runPose(int i, int n) { return stride(i, n, 0.80, 0.12, 0.25, 1.25, 0.95, 1.35, 0.22); }
Pose jumpPose(int i, int) {
    Pose p;
    p.leg[0] = 0.75 - 0.1 * i, p.leg[1] = 0.10;
    p.knee[0] = 1.30, p.knee[1] = 0.85 + 0.15 * i;
    p.arm[0] = 2.55, p.arm[1] = 2.15;
    p.elbow[0] = p.elbow[1] = 0.25;
    p.lean = 0.08;
    p.air = 0.84;
    return p;
}
Pose fallPose(int i, int) {
    Pose p;
    p.leg[0] = 0.38 + 0.06 * i, p.leg[1] = -0.30 - 0.06 * i;
    p.knee[0] = 0.35, p.knee[1] = 0.55;
    p.arm[0] = 2.0 + 0.15 * i, p.arm[1] = -2.2 - 0.15 * i;
    p.elbow[0] = 0.35, p.elbow[1] = -0.35;
    p.air = 0.86;
    return p;
}
Pose talkPose(int i, int n) {
    Pose p = idlePose(i, n);
    p.arm[0] = 0.55 + 0.22 * std::sin(2.0 * M_PI * i / n);
    p.elbow[0] = 1.45 + 0.30 * std::cos(2.0 * M_PI * i / n);
    p.mouth = i % 2 == 1;
    return p;
}
const Anim kAnims[] = {{"idle", 4, 3.0, idlePose}, {"walk", 8, 11.0, walkPose}, {"run", 8, 15.0, runPose},
                       {"jump", 2, 6.0, jumpPose}, {"fall", 2, 6.0, fallPose},  {"talk", 4, 6.0, talkPose}};
constexpr int kAnimCount = (int)(sizeof kAnims / sizeof kAnims[0]);

const Look kLooks[] = {
    // name, label, scale, skin, hair, top, legs, shoes, trim, hat, beard, apron, coat, goggles, glasses, scarf, bun, bot, stoop
    {"player", "The player", 1.0, {0.90, 0.72, 0.58}, {0.36, 0.22, 0.14}, {0.24, 0.46, 0.72}, {0.34, 0.30, 0.28},
     {0.22, 0.18, 0.16}, {0.86, 0.28, 0.22}, NoHat, false, false, false, false, false, true},
    {"mechanic", "Mechanic", 1.0, {0.80, 0.60, 0.46}, {0.16, 0.13, 0.12}, {0.90, 0.52, 0.16}, {0.90, 0.52, 0.16},
     {0.20, 0.18, 0.18}, {0.30, 0.32, 0.36}, NoHat, false, false, false, true, false, false, true},
    {"shopkeeper", "Shopkeeper", 1.02, {0.92, 0.76, 0.62}, {0.42, 0.30, 0.20}, {0.30, 0.56, 0.38}, {0.36, 0.28, 0.22},
     {0.20, 0.16, 0.14}, {0.93, 0.89, 0.78}, Brim, true, true},
    {"elder", "Elder", 0.95, {0.86, 0.70, 0.60}, {0.90, 0.90, 0.88}, {0.52, 0.44, 0.34}, {0.36, 0.34, 0.34},
     {0.22, 0.20, 0.18}, {0.46, 0.38, 0.52}, NoHat, true, false, true, false, false, false, false, false, 0.16},
    {"guard", "Guard", 1.05, {0.74, 0.54, 0.40}, {0.14, 0.12, 0.10}, {0.22, 0.28, 0.44}, {0.18, 0.22, 0.34},
     {0.12, 0.12, 0.14}, {0.58, 0.62, 0.66}, Helmet},
    {"kid", "Kid", 0.70, {0.94, 0.78, 0.64}, {0.78, 0.52, 0.20}, {0.95, 0.80, 0.26}, {0.30, 0.42, 0.62},
     {0.86, 0.30, 0.26}, {0.86, 0.30, 0.26}, Cap},
    {"scientist", "Scientist", 1.0, {0.88, 0.72, 0.60}, {0.56, 0.56, 0.58}, {0.34, 0.56, 0.62}, {0.28, 0.28, 0.32},
     {0.16, 0.16, 0.18}, {0.94, 0.95, 0.96}, NoHat, false, false, true, false, true},
    {"bot", "Helper bot", 0.82, {0.70, 0.72, 0.76}, {0.70, 0.72, 0.76}, {0.66, 0.70, 0.74}, {0.42, 0.46, 0.52},
     {0.26, 0.28, 0.32}, {0.94, 0.66, 0.20}, NoHat, false, false, false, false, false, false, false, true},
};

std::vector<uint8_t> bytes(const Img& c, int out) {
    const int W = c.w * out, H = c.h * out;
    std::vector<uint8_t> o((size_t)W * H * 4);
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x) {
            const double* p = c.at(x / out, y / out);
            for (int ch = 0; ch < 4; ++ch)
                o[((size_t)y * W + x) * 4 + ch] = (uint8_t)std::lround(std::clamp(ch == 3 ? (p[3] > 0.5 ? 1.0 : 0.0) : p[ch], 0.0, 1.0) * 255.0);
        }
    return o;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "usage: gen_character_sprites OUT_DIR [--sheet FILE]\n";
        return 2;
    }
    const std::string dir = argv[1];
    int failed = 0, n = 0;
    const int sample[][2] = {{0, 0}, {1, 0}, {1, 2}, {1, 4}, {2, 1}, {3, 0}, {4, 0}, {5, 1}};  // anim, frame
    const int samples = (int)(sizeof sample / sizeof sample[0]);
    const int looks = (int)(sizeof kLooks / sizeof kLooks[0]);
    Img overview(kFrameW * samples, kFrameH * looks);
    for (int li = 0; li < looks; ++li) {
        const Look& L = kLooks[li];
        Img sheet(kFrameW * kCols, kFrameH * kAnimCount);
        for (int a = 0; a < kAnimCount; ++a)
            for (int i = 0; i < kAnims[a].frames; ++i) {
                const Img f = drawFrame(L, kAnims[a].pose(i, kAnims[a].frames));
                sheet.over(f, i * kFrameW, a * kFrameH);
                for (int k = 0; k < samples; ++k)
                    if (sample[k][0] == a && sample[k][1] == i) overview.over(f, k * kFrameW, li * kFrameH);
            }
        const std::string base = dir + "/" + L.name;
        std::ofstream js(base + ".json", std::ios::binary);
        js << "{\n  \"label\": \"" << L.label << "\",\n  \"frameW\": " << kFrameW * kOut << ",\n  \"frameH\": " << kFrameH * kOut
           << ",\n  \"pxPerMetre\": " << (int)(kPx * kOut) << ",\n  \"feetX\": " << kFrameW * kOut / 2
           << ",\n  \"feetY\": " << (kFrameH - kFeetGap) * kOut << ",\n  \"anims\": [\n";
        for (int a = 0; a < kAnimCount; ++a)
            js << "    {\"anim\": \"" << kAnims[a].name << "\", \"row\": " << a << ", \"count\": " << kAnims[a].frames
               << ", \"fps\": " << kAnims[a].fps << "}" << (a + 1 < kAnimCount ? "," : "") << "\n";
        js << "  ]\n}\n";
        if (!js || !mech::writePngRgba(base + ".png", sheet.w * kOut, sheet.h * kOut, bytes(sheet, kOut))) {
            std::cerr << "could not write " << base << ".png / .json\n";
            ++failed;
        } else
            ++n;
    }
    std::cout << n << " character sheets written to " << dir << "\n";
    for (int i = 2; i + 1 < argc; ++i)
        if (std::string(argv[i]) == "--sheet") {
            const int scale = 3, W = overview.w * scale, H = overview.h * scale;
            std::vector<uint8_t> rgb((size_t)W * H * 3);
            for (int y = 0; y < H; ++y)
                for (int x = 0; x < W; ++x) {
                    const double* p = overview.at(x / scale, y / scale);
                    for (int ch = 0; ch < 3; ++ch)
                        rgb[((size_t)y * W + x) * 3 + ch] = (uint8_t)std::lround((p[3] > 0.5 ? p[ch] : 0.42) * 255.0);
                }
            if (!mech::writePngRgb(argv[i + 1], W, H, rgb)) {
                std::cerr << "could not write " << argv[i + 1] << "\n";
                return 1;
            }
            std::cout << "sheet: " << argv[i + 1] << "\n";
        }
    return failed ? 1 : 0;
}
