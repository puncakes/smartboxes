// Renderer, terrain half: ground markers, flat and textured (2.5D tileset) terrain, depth view,
// contact shadows and the actor transform. Window, frames and primitives are in renderer.cpp.
#include "render/renderer.h"
#include "terrain/terrain.h"
#include "terrain/level_progress.h"
#include "terrain/level_story.h"
#include "render/sprite.h"
#include "render/character_sprite.h"
#include "render/tileset.h"
#include <cmath>
#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>

namespace mech {

void Renderer::drawMarkerTick(double x, double groundY, int xi, double alpha) {
    const bool isMajor = (xi % 5 == 0);
    const bool isOrigin = (xi == 0);
    double tickH = isMajor ? 0.30 : 0.14;
    double tickW = isMajor ? 0.07 : 0.05;
    // Origin gets a taller, high-contrast marker.
    if (isOrigin) {
        tickH = 0.45;
        tickW = 0.10;
    }

    // Tick as a thin box sitting on top of the ground.
    Vec2 centre(x, groundY + tickH * 0.5);
    if (isOrigin) {
        drawBox(centre, 0.0, tickW, tickH, Color{1.0, 0.85, 0.2, alpha});
    } else if (isMajor) {
        drawBox(centre, 0.0, tickW, tickH, Color{0.92, 0.92, 0.96, alpha});
    } else {
        drawBox(centre, 0.0, tickW, tickH, Color{0.55, 0.60, 0.65, alpha});
    }
}

void Renderer::drawGroundMarkers(double groundTopY, double fromX, double toX, double alpha) {
    if (alpha <= 0.0) return;
    // Ensure fromX <= toX and snap to integer metre grid.
    if (fromX > toX) std::swap(fromX, toX);
    // Pad by one so ticks just outside the frustum still peek in.
    const int start = (int)std::floor(fromX) - 1;
    const int end = (int)std::ceil(toX) + 1;
    for (int xi = start; xi <= end; ++xi) drawMarkerTick((double)xi, groundTopY, xi, alpha);
}

void Renderer::drawGroundMarkers(const TerrainDesign& terrain, double fromX, double toX, double alpha) {
    if (alpha <= 0.0) return;
    if (fromX > toX) std::swap(fromX, toX);
    const int start = (int)std::floor(fromX) - 1;
    const int end = (int)std::ceil(toX) + 1;
    for (int xi = start; xi <= end; ++xi) {
        const double y = terrain.heightAt((double)xi);
        if (y <= terrain.killY) continue;  // gap
        drawMarkerTick((double)xi, y, xi, alpha);
    }
}

void Renderer::drawLevelElements(const TerrainDesign& terrain, double alphaAll, const LevelProgress* progress,
                                 int selZone, int selItem, int selEnemy, int selProp, int selNpc,
                                 const LevelFade* fadeIn) {
    // The watched robot's own copy when there is one: an attempt may have moved the items (variation).
    const bool tracked = progress && progress->active();
    const LevelData& level = tracked ? progress->level() : terrain.level;
    if (alphaAll <= 0.0 || level.empty()) return;
    const Color kSelected{1.0, 0.85, 0.2, 1.0};
    const LevelFade fade = fadeIn ? *fadeIn : LevelFade{};
    const double alpha = alphaAll;  // each kind's loop shadows it with its own (faded) one

    for (size_t i = 0; i < level.zones.size(); ++i) {
        const LevelZone& z = level.zones[i];
        const bool wiring = z.kind == LevelZone::Kind::Trigger || z.kind == LevelZone::Kind::Exit ||
                            z.kind == LevelZone::Kind::Interact;  // the Story mode's zones
        const double alpha = alphaAll * (wiring ? fade.triggers : fade.zones);
        // Wiring, not something a run shows: triggers, and a location's doors and spots.
        if (tracked && wiring) continue;
        Color c = z.kind == LevelZone::Kind::Goal      ? Color{0.30, 0.90, 0.45}
                  : z.kind == LevelZone::Kind::Hazard  ? Color{0.95, 0.30, 0.25}
                  : z.kind == LevelZone::Kind::Switch  ? Color{0.98, 0.68, 0.18}
                  : z.kind == LevelZone::Kind::Trigger ? Color{0.72, 0.48, 0.95}
                  : z.kind == LevelZone::Kind::Exit    ? Color{0.35, 0.85, 0.95}
                  : z.kind == LevelZone::Kind::Interact ? Color{0.95, 0.85, 0.40}
                                                       : Color{0.35, 0.65, 0.95};
        // Zones whose objectives are all done step back.
        bool used = false, open = false;
        if (tracked)
            for (size_t k = 0; k < level.objectives.size(); ++k)
                if (level.objectives[k].usesZone() && level.objectives[k].zoneId == z.id) {
                    used = true;
                    open = open || !progress->objectiveDone(k);
                }
        const double dim = used && !open ? 0.35 : 1.0;
        const bool sel = (int)i == selZone;
        // A switch lights up while one of its doors is open.
        bool pressed = false;
        if (tracked && z.kind == LevelZone::Kind::Switch)
            for (size_t k = 0; k < level.props.size(); ++k)
                pressed = pressed || (level.props[k].zoneId == z.id && progress->doorOpen(k));
        drawBox(z.pos, 0.0, z.w, z.h, Color{c.r, c.g, c.b, (pressed ? 0.32 : 0.13) * alpha * dim});
        drawBoxOutline(z.pos, 0.0, z.w, z.h, sel ? kSelected : Color{c.r, c.g, c.b, 0.85 * alpha * dim},
                       sel ? 2.5 : 1.5);
        // Corner ticks keep the kind readable when the fill is faint: hazards get a cross.
        if (z.kind == LevelZone::Kind::Hazard) {
            const Vec2 h(z.w * 0.5, z.h * 0.5);
            const Color x{c.r, c.g, c.b, 0.35 * alpha};
            drawLine(z.pos - h, z.pos + h, x, 1.0);
            drawLine(Vec2(z.pos.x - h.x, z.pos.y + h.y), Vec2(z.pos.x + h.x, z.pos.y - h.y), x, 1.0);
        }
    }
    for (size_t i = 0; i < level.items.size(); ++i) {
        const LevelItem& it = level.items[i];
        const double alpha = alphaAll * fade.items;
        const bool taken = tracked && progress->itemCollected(i);
        if (tracked && !taken && !progress->itemHere(i)) continue;  // an event has yet to show it
        const bool sel = (int)i == selItem;
        const double side = it.radius * 1.4142;  // a diamond inscribed in the pickup circle
        if (!taken) {
            drawBox(it.pos, M_PI * 0.25, side, side, Color{1.0, 0.82, 0.22, 0.95 * alpha});
            drawBox(it.pos, M_PI * 0.25, side * 0.45, side * 0.45, Color{1.0, 0.97, 0.75, 0.95 * alpha});
        }
        drawBoxOutline(it.pos, M_PI * 0.25, side, side,
                       sel ? kSelected : Color{0.55, 0.40, 0.08, (taken ? 0.35 : 0.9) * alpha}, sel ? 2.5 : 1.2);
    }
    // Props: the watched robot's own copies where they are now; the level's layout while editing.
    for (size_t i = 0; i < level.props.size(); ++i) {
        const LevelProp& p = level.props[i];
        const double alpha = alphaAll * fade.props;
        const Vec2 at = tracked ? progress->propPos(i) : p.pos;
        const double ang = tracked ? progress->propAngle(i) : 0.0;
        const bool sel = (int)i == selProp;
        const Color edge = sel ? kSelected : Color{0.05, 0.05, 0.06, 0.9 * alpha};
        if (tracked && !progress->propAlive(i)) {  // a lost crate: what is left is an outline
            drawBoxOutline(at, ang, p.w, p.h, Color{0.5, 0.5, 0.5, 0.35 * alpha}, 1.0);
            continue;
        }
        if (p.kind == LevelProp::Kind::Crate) {
            const Color wood{0.62, 0.44, 0.24, 0.97 * alpha}, plank{0.42, 0.28, 0.14, 0.97 * alpha};
            drawBox(at, ang, p.w, p.h, wood);
            const Vec2 h = Vec2(p.w * 0.5, p.h * 0.5).rotated(ang), g = Vec2(-p.w * 0.5, p.h * 0.5).rotated(ang);
            drawLine(at - h, at + h, plank, 2.0);
            drawLine(at - g, at + g, plank, 2.0);
            drawBoxOutline(at, ang, p.w * 0.86, p.h * 0.86, plank, 1.5);
            drawBoxOutline(at, ang, p.w, p.h, edge, sel ? 2.5 : 1.2);
            const double hp = tracked && p.hp > 0.0 ? progress->propHp(i) / p.hp : 1.0;
            if (hp < 0.999) {
                const double w = std::max(0.6, p.w * 1.1), y = at.y + 0.5 * std::max(p.w, p.h) + 0.22;
                drawBox(Vec2(at.x, y), 0.0, w, 0.09, Color{0.05, 0.05, 0.06, 0.8 * alpha});
                drawBox(Vec2(at.x - w * 0.5 * (1.0 - hp), y), 0.0, w * hp, 0.09, Color{0.95, 0.75, 0.2, 0.95 * alpha});
            }
            continue;
        }
        const bool door = p.kind == LevelProp::Kind::Door;
        const Color body = door ? Color{0.55, 0.30, 0.16, 0.97 * alpha} : Color{0.42, 0.46, 0.52, 0.97 * alpha};
        const Color trim = door ? Color{0.98, 0.68, 0.18, 0.95 * alpha} : Color{0.74, 0.78, 0.84, 0.95 * alpha};
        if (!tracked) {  // while editing: where it goes
            const Color ghost{trim.r, trim.g, trim.b, (sel ? 0.8 : 0.4) * alpha};
            drawLine(p.pos, p.pos + p.travel, ghost, 1.0);
            drawBoxOutline(p.pos + p.travel, 0.0, p.w, p.h, ghost, 1.0);
            if (const LevelZone* sw = door ? level.findZone(p.zoneId) : nullptr) drawLine(p.pos, sw->pos, ghost, 1.0);
        }
        drawBox(at, ang, p.w, p.h, body);
        // A lighter band along the long side: the deck of a platform, the stripe of a door.
        if (p.w >= p.h)
            drawBox(Vec2(at.x, at.y + p.h * 0.5 - std::min(0.06, p.h * 0.25)), 0.0, p.w, std::min(0.12, p.h * 0.5), trim);
        else
            drawBox(at, 0.0, std::min(0.1, p.w * 0.4), p.h * 0.9, trim);
        drawBoxOutline(at, ang, p.w, p.h, edge, sel ? 2.5 : 1.2);
    }
    // Enemies: where the watched robot's own copies are now (drones move), with what is left of them.
    for (size_t i = 0; i < level.enemies.size(); ++i) {
        const LevelEnemy& e = level.enemies[i];
        const double alpha = alphaAll * fade.enemies;
        if (tracked && !progress->enemyHere(i)) continue;  // an event has yet to show it
        const Vec2 p = tracked ? progress->enemyPos(i) : e.pos;
        const bool alive = !tracked || progress->enemyAlive(i);
        const bool sel = (int)i == selEnemy;
        const double r = e.radius;
        const Color red{0.92, 0.26, 0.22, 0.95 * alpha}, dark{0.16, 0.17, 0.20, 0.95 * alpha};
        if (!alive) {  // wreck: what is left is an outline
            drawCircleOutline(p, r, Color{0.5, 0.5, 0.5, 0.35 * alpha}, 1.0);
            drawLine(p - Vec2(r, r) * 0.6, p + Vec2(r, r) * 0.6, Color{0.5, 0.5, 0.5, 0.35 * alpha}, 1.0);
            continue;
        }
        if (e.shoots()) drawCircleOutline(p, e.range, Color{red.r, red.g, red.b, (sel ? 0.45 : 0.14) * alpha}, 1.0);
        if (e.kind == LevelEnemy::Kind::Drone && !tracked)  // its patrol, while editing
            drawLine(Vec2(e.pos.x - e.patrol, e.pos.y), Vec2(e.pos.x + e.patrol, e.pos.y),
                     Color{red.r, red.g, red.b, 0.5 * alpha}, 1.0);
        switch (e.kind) {
            case LevelEnemy::Kind::Target:  // bullseye
                drawCircle(p, r, red);
                drawCircle(p, r * 0.66, Color{0.95, 0.95, 0.92, 0.95 * alpha});
                drawCircle(p, r * 0.33, red);
                break;
            case LevelEnemy::Kind::Turret:  // armoured dome on a foot
                drawBox(Vec2(p.x, p.y - r * 0.75), 0.0, r * 2.2, r * 0.5, dark);
                drawCircle(p, r, dark);
                drawCircle(p, r * 0.45, red);
                break;
            case LevelEnemy::Kind::Drone:  // body under a rotor bar
                drawBox(Vec2(p.x, p.y + r * 0.9), 0.0, r * 2.6, r * 0.18, dark);
                drawBox(p, M_PI * 0.25, r * 1.3, r * 1.3, dark);
                drawCircle(p, r * 0.35, red);
                break;
        }
        drawCircleOutline(p, r, sel ? kSelected : Color{0.05, 0.05, 0.06, 0.9 * alpha}, sel ? 2.5 : 1.2);
        // Health bar once it has been hit.
        const double hp = tracked ? progress->enemyHp(i) / std::max(1e-9, e.hp) : 1.0;
        if (hp < 0.999) {
            const double w = std::max(0.6, r * 2.2), y = p.y + r + 0.22;
            drawBox(Vec2(p.x, y), 0.0, w, 0.09, Color{0.05, 0.05, 0.06, 0.8 * alpha});
            drawBox(Vec2(p.x - w * 0.5 * (1.0 - hp), y), 0.0, w * hp, 0.09, Color{0.95, 0.75, 0.2, 0.95 * alpha});
        }
    }
    // An air strike (assist) that just hit: a ring that spreads and fades.
    if (tracked && progress->hasStrike() && progress->strikeAge() < 0.6) {
        const double t = progress->strikeAge() / 0.6;
        const Vec2 p = progress->strikePos();
        drawCircle(p, kAirStrikeRadius * (0.4 + 0.6 * t), Color{1.0, 0.72, 0.25, 0.45 * (1.0 - t) * alpha});
        drawCircleOutline(p, kAirStrikeRadius, Color{1.0, 0.85, 0.4, (1.0 - t) * alpha}, 2.0);
    }
    // The player's waypoint (assist): a pennant on a pole over the reach circle.
    if (tracked && progress->hasWaypoint()) {
        const Vec2 p = progress->waypoint();
        const Color c{0.35, 0.90, 1.0, 0.95 * alpha};
        drawCircle(p, kWaypointRadius, Color{c.r, c.g, c.b, 0.16 * alpha});
        drawCircleOutline(p, kWaypointRadius, c, 1.5);
        drawLine(p, Vec2(p.x, p.y + 1.1), c, 2.0);
        drawPolygon(Vec2(p.x, p.y + 0.9), 0.0, {Vec2(0.0, 0.2), Vec2(0.0, -0.2), Vec2(0.45, 0.0)}, c);
    }
    // Story actors: shown only. Where each one is comes from the watched robot's cues (level_story.h);
    // without a run they stand where they were placed.
    if (!level.npcs.empty()) {
        static const Color kTints[kNpcTintCount] = {{0.35, 0.75, 0.95}, {0.95, 0.70, 0.30}, {0.55, 0.85, 0.50},
                                                    {0.90, 0.45, 0.55}, {0.75, 0.60, 0.95}, {0.85, 0.85, 0.88}};
        const StoryState story =
            tracked ? storyAt(level, progress->cues(), progress->time()) : storyAtRest(level);
        for (size_t i = 0; i < level.npcs.size(); ++i) {
            const LevelNpc& c = level.npcs[i];
            const double alpha = alphaAll * fade.npcs;
            const StoryState::Actor& a = story.actors[i];
            if (!a.visible) continue;
            const bool sel = (int)i == selNpc;
            const Color t = kTints[std::clamp(c.tint, 0, kNpcTintCount - 1)];
            const double h = c.height, w = h * 0.26, head = h * 0.14;
            // A walking actor bobs a little: there is no skeleton to animate.
            const double bob = a.walking && tracked ? 0.03 * h * std::fabs(std::sin(progress->time() * 9.0)) : 0.0;
            const Vec2 feet(a.pos.x, a.pos.y + bob);
            // Its art: a character sheet (animated), else a part sprite, else the simple figure.
            const CharacterSheet* sheet = characterExists(c.art) ? findCharacter(c.art) : nullptr;
            const Sprite* art = sheet || c.art.empty() ? nullptr : findSprite(c.art);
            const bool speaking = (story.line && story.speaker == (int)i && !(storyView.answered && story.lineOfTalk)) ||
                                  storyView.speaker == (int)i;
            if (sheet) {
                int facing = a.facing;
                if (storyView.watch && !a.walking && std::fabs(storyView.watchX - a.pos.x) < 4.0 &&
                    std::fabs(storyView.watchX - a.pos.x) > 0.15)
                    facing = storyView.watchX > a.pos.x ? 1 : -1;
                drawCharacter(*sheet, speaking ? "talk" : a.walking ? "walk" : "idle", storyView.clock + i * 0.37,
                              a.pos, facing, h / kNpcStandardHeight, Color{1.0, 1.0, 1.0, alpha});
            } else if (art) {
                drawSprite(*art, Vec2(feet.x, feet.y + h * 0.5), 0.0, w, h, Color{1.0, 1.0, 1.0, alpha});
            } else {
                const Color body{t.r, t.g, t.b, 0.95 * alpha}, dark{t.r * 0.45, t.g * 0.45, t.b * 0.45, alpha};
                const double torso = h - head * 2.0;  // capsule: legs and body in one
                drawCapsule(Vec2(feet.x, feet.y + torso * 0.5), M_PI * 0.5, torso - w, w, body);
                drawCapsuleOutline(Vec2(feet.x, feet.y + torso * 0.5), M_PI * 0.5, torso - w, w, dark, 1.5);
                const Vec2 hc(feet.x, feet.y + torso + head * 0.9);
                drawCircle(hc, head, body);
                drawCircleOutline(hc, head, dark, 1.5);
                drawCircle(Vec2(hc.x + a.facing * head * 0.45, hc.y + head * 0.1), head * 0.2, dark);  // which way it looks
            }
            if (sel) drawBoxOutline(Vec2(feet.x, feet.y + h * 0.5), 0.0, w * 1.5, h, kSelected, 2.5);
            // Speaking: three dots in a small bubble over the head (the words are in the dialog box).
            if (speaking) {
                const Vec2 b(feet.x + a.facing * w * 0.9, feet.y + h + head * 1.2);
                const double bw = head * 3.0, bh = head * 1.5;
                drawBox(b, 0.0, bw, bh, Color{0.96, 0.97, 1.0, 0.95 * alpha});
                drawBoxOutline(b, 0.0, bw, bh, Color{0.1, 0.11, 0.14, alpha}, 1.5);
                drawLine(Vec2(b.x - a.facing * bw * 0.25, b.y - bh * 0.5), Vec2(feet.x, feet.y + h + head * 0.1),
                         Color{0.96, 0.97, 1.0, 0.95 * alpha}, 2.0);
                for (int k = -1; k <= 1; ++k) drawCircle(Vec2(b.x + k * bw * 0.25, b.y), head * 0.16, Color{0.1, 0.11, 0.14, alpha});
            }
        }
    }
}

namespace {
// Textured terrain look (world metres).
// (Band depths, the back wall and the backdrop come from the tileset's biome: render/tileset.h.)
// 2.5D: the physics line is the walkway's FRONT edge; its back edge is pulled toward
// the eye (vanishing point) by kDepthK, so floors below eye level show their top face.
constexpr double kDepthK = 0.12;
constexpr double kAoWidth = 0.35;  // fraction of the top face darkened near the back wall

void texVertex(double x, double y, double s, double t) {
    glTexCoord2d(s, t);
    glVertex2d(x, y);
}

// World-projected quad strip under one segment (image top = up).
void projectedQuad(const Tileset& ts, Tileset::Region r, Vec2 p, Vec2 q, double pBot, double qBot) {
    const double sx = ts.sizeX[r], sy = ts.sizeY[r];
    auto v = [&](double x, double y) { texVertex(x, y, x / sx, -y / sy); };
    v(p.x, p.y);
    v(q.x, q.y);
    v(q.x, qBot);
    v(p.x, p.y);
    v(q.x, qBot);
    v(p.x, pBot);
}

// Quad p0,p1 (front) -> b1,b0 (back) with u along the edge and v front(1)..back(0).
void faceQuad(Vec2 p0, Vec2 p1, Vec2 b0, Vec2 b1, double u0, double u1, double vFront = 1.0, double vBack = 0.0) {
    texVertex(p0.x, p0.y, u0, vFront);
    texVertex(p1.x, p1.y, u1, vFront);
    texVertex(b1.x, b1.y, u1, vBack);
    texVertex(p0.x, p0.y, u0, vFront);
    texVertex(b1.x, b1.y, u1, vBack);
    texVertex(b0.x, b0.y, u0, vBack);
}

// One half of a depth face. Robots stand at half depth (the projection is linear
// in depth, so the face's mid line is the plain lerp), so the near half
// (front -> mid) is drawn after them and the far half (mid -> back) before.
void halfFaceQuad(Vec2 p0, Vec2 p1, Vec2 b0, Vec2 b1, double u0, double u1, bool nearHalf) {
    const Vec2 m0 = p0 + (b0 - p0) * 0.5, m1 = p1 + (b1 - p1) * 0.5;
    if (nearHalf)
        faceQuad(p0, p1, m0, m1, u0, u1, 1.0, 0.5);
    else
        faceQuad(m0, m1, b0, b1, u0, u1, 0.5, 0.0);
}

// Stable per-index hash in [0,1) for placing props.
double hash01(long long i) {
    uint64_t x = (uint64_t)i * 0x9E3779B97F4A7C15ull;
    x ^= x >> 31;
    x *= 0xBF58476D1CE4E5B9ull;
    x ^= x >> 27;
    return (double)(x >> 11) / 9007199254740992.0;
}
}  // namespace

namespace {
// Vanishing point of a view: a little above centre, so floors show their top.
Vec2 depthEye(double left, double right, double bottom, double top) {
    return Vec2((left + right) * 0.5, bottom + (top - bottom) * 0.62);
}
}  // namespace

void Renderer::setDepthView(double left, double right, double bottom, double top, bool enabled) {
    _depthOn = enabled;
    const Vec2 eye = depthEye(left, right, bottom, top);
    _eyeX = eye.x;
    _eyeY = eye.y;
}

Vec2 Renderer::depthBack(const Vec2& p, bool clampUp) const {
    Vec2 b = p + (Vec2(_eyeX, _eyeY) - p) * kDepthK;
    if (clampUp && b.y < p.y) b.y = p.y;  // floors above the eye: top face hidden
    return b;
}

namespace {

// An obstacle's corners in world space (CCW), shared by the depth and front passes.
struct ObstacleBox {
    const TerrainObstacle* o;
    Vec2 corner[4];
};

std::vector<ObstacleBox> obstacleBoxes(const TerrainDesign& t) {
    std::vector<ObstacleBox> boxes;
    boxes.reserve(t.obstacles.size());
    for (const auto& o : t.obstacles) {
        ObstacleBox bx{&o, {}};
        const double c = std::cos(o.angle), sn = std::sin(o.angle);
        for (int k = 0; k < 4; ++k) {
            const double lx = (k == 1 || k == 2 ? 0.5 : -0.5) * o.w;
            const double ly = (k >= 2 ? 0.5 : -0.5) * o.h;
            bx.corner[k] = Vec2(o.pos.x + lx * c - ly * sn, o.pos.y + lx * sn + ly * c);
        }
        boxes.push_back(bx);
    }
    return boxes;
}

// The terrain's surfaces with their back edges (each point pushed into the screen by the 2.5D
// depth). Depth faces span a front segment and its back segment.
struct DepthSurfaces {
    const TerrainDesign& t;
    std::vector<std::vector<Vec2>> backs;  // parallel to t.surfaces[..].points

    // Calls fn(frontPoints, backPoints, i) for every segment i..i+1 that is a vertical step
    // (vertical = true) or runs left to right (vertical = false).
    template <typename Fn>
    void forSegments(bool vertical, const Fn& fn) const {
        for (size_t si = 0; si < t.surfaces.size(); ++si) {
            const auto& pts = t.surfaces[si].points;
            for (size_t i = 0; i + 1 < pts.size(); ++i) {
                const double dx = pts[i + 1].x - pts[i].x;
                if (vertical ? std::fabs(dx) >= 1e-9 : dx < 1e-9) continue;
                fn(pts, backs[si], i);
            }
        }
    }
};

// Corridor wall standing on the back edge, capped by a ceiling beam.
void drawBackWall(const Tileset& ts, const DepthSurfaces& ds, double alpha) {
    // Back wall standing on the back edge. UVs come from the fixed front
    // points (not the eye-dependent back edge), so its pattern moves with it.
    const Biome& bio = ts.biome;
    const double wallH = bio.backWallH;
    glColor4d(bio.backWallTint.r, bio.backWallTint.g, bio.backWallTint.b, bio.backWallTint.a * alpha);
    glBindTexture(GL_TEXTURE_2D, ts.tex[Tileset::Background]);
    const double bx = ts.sizeX[Tileset::Background], by = ts.sizeY[Tileset::Background];
    glBegin(GL_TRIANGLES);
    ds.forSegments(false, [&](const std::vector<Vec2>& pts, const std::vector<Vec2>& back, size_t i) {
        auto v = [&](size_t k, double up) {
            texVertex(back[k].x, back[k].y + up, pts[k].x / bx, -(pts[k].y + up) / by);
        };
        v(i, 0);
        v(i + 1, 0);
        v(i + 1, wallH);
        v(i, 0);
        v(i + 1, wallH);
        v(i, wallH);
    });
    glEnd();
    if (!bio.ceiling) return;
    // Ceiling beam capping the wall.
    glColor4d(0.8, 0.8, 0.82, alpha);
    glBindTexture(GL_TEXTURE_2D, ts.tex[Tileset::Plate]);
    glBegin(GL_TRIANGLES);
    ds.forSegments(false, [&](const std::vector<Vec2>& pts, const std::vector<Vec2>& back, size_t i) {
        const Vec2 p(back[i].x, back[i].y + wallH), q(back[i + 1].x, back[i + 1].y + wallH);
        const Vec2 pb(p.x, p.y - bio.rimDepth), qb(q.x, q.y - bio.rimDepth);
        const double sx = ts.sizeX[Tileset::Plate];
        faceQuad(pb, qb, p, q, pts[i].x / sx, pts[i + 1].x / sx);
    });
    glEnd();
}

// Depth faces between the front line and the back edge: step sides, then walkway tops.
void drawStepAndWalkwayFaces(const Tileset& ts, const DepthSurfaces& ds, double alpha, bool nearHalf) {
    // Side faces of vertical steps (hidden ones end up under the front fill).
    const Color &side = ts.biome.sideTint, &topTint = ts.biome.topTint;
    glColor4d(side.r, side.g, side.b, side.a * alpha);
    glBindTexture(GL_TEXTURE_2D, ts.tex[Tileset::Side]);
    glBegin(GL_TRIANGLES);
    ds.forSegments(true, [&](const std::vector<Vec2>& pts, const std::vector<Vec2>& back, size_t i) {
        const double sy = ts.sizeX[Tileset::Side];
        halfFaceQuad(pts[i], pts[i + 1], back[i], back[i + 1], pts[i].y / sy, pts[i + 1].y / sy, nearHalf);
    });
    glEnd();

    // Walkway top faces: u along x so the pattern sticks to the floor.
    glColor4d(topTint.r, topTint.g, topTint.b, topTint.a * alpha);
    glBindTexture(GL_TEXTURE_2D, ts.tex[Tileset::Top]);
    glBegin(GL_TRIANGLES);
    ds.forSegments(false, [&](const std::vector<Vec2>& pts, const std::vector<Vec2>& back, size_t i) {
        const double sx = ts.sizeX[Tileset::Top];
        halfFaceQuad(pts[i], pts[i + 1], back[i], back[i + 1], pts[i].x / sx, pts[i + 1].x / sx, nearHalf);
    });
    glEnd();
}

// Ambient occlusion where the floor meets the back wall (both sides of the crease).
void drawFloorOcclusion(const DepthSurfaces& ds, double alpha) {
    glDisable(GL_TEXTURE_2D);
    glBegin(GL_TRIANGLES);
    ds.forSegments(false, [&](const std::vector<Vec2>& pts, const std::vector<Vec2>& back, size_t i) {
        const Vec2 &p = back[i], &q = back[i + 1];
        const Vec2 pf = p + (pts[i] - p) * kAoWidth, qf = q + (pts[i + 1] - q) * kAoWidth;
        const Vec2 pu(p.x, p.y + 0.45), qu(q.x, q.y + 0.45);
        for (const auto& quad : {std::array<Vec2, 2>{pf, qf}, std::array<Vec2, 2>{pu, qu}}) {
            glColor4d(0, 0, 0, 0.5 * alpha);
            glVertex2d(p.x, p.y);
            glVertex2d(q.x, q.y);
            glColor4d(0, 0, 0, 0.0);
            glVertex2d(quad[1].x, quad[1].y);
            glColor4d(0, 0, 0, 0.5 * alpha);
            glVertex2d(p.x, p.y);
            glColor4d(0, 0, 0, 0.0);
            glVertex2d(quad[1].x, quad[1].y);
            glVertex2d(quad[0].x, quad[0].y);
        }
    });
    glEnd();
    glEnable(GL_TEXTURE_2D);
}

// Front plane of one surface: panel band following the surface, dark backfill below. UVs are
// world-projected, so any surface shape (also a deformed one) just works.
void drawSurfaceFill(const Tileset& ts, const TerrainSurface& s, double floorY) {
    const double panelBand = ts.biome.panelBand;
    glBindTexture(GL_TEXTURE_2D, ts.tex[Tileset::Panel]);
    glBegin(GL_TRIANGLES);
    for (size_t i = 0; i + 1 < s.points.size(); ++i) {
        const Vec2 &p = s.points[i], &q = s.points[i + 1];
        if (q.x - p.x < 1e-9) continue;
        projectedQuad(ts, Tileset::Panel, p, q, std::max(floorY, p.y - panelBand), std::max(floorY, q.y - panelBand));
    }
    glEnd();
    glBindTexture(GL_TEXTURE_2D, ts.tex[Tileset::Deep]);
    glBegin(GL_TRIANGLES);
    for (size_t i = 0; i + 1 < s.points.size(); ++i) {
        const Vec2 &p = s.points[i], &q = s.points[i + 1];
        if (q.x - p.x < 1e-9) continue;
        const Vec2 pb(p.x, p.y - panelBand), qb(q.x, q.y - panelBand);
        if (pb.y <= floorY && qb.y <= floorY) continue;
        projectedQuad(ts, Tileset::Deep, pb, qb, floorY, floorY);
    }
    glEnd();
}

// Edge strips along the polyline, extending inward (solid side) from it.
// u runs along the arc length so the pattern is continuous; vertical
// faces use the wall trim, drawn first so walkway rims overlap them.
void drawSurfaceEdgeStrips(const Tileset& ts, const TerrainSurface& s) {
    const double rimDepth = ts.biome.rimDepth;
    for (int pass = 0; pass < 2; ++pass) {
        const Tileset::Region reg = pass == 0 ? Tileset::Wall : Tileset::Rim;
        glBindTexture(GL_TEXTURE_2D, ts.tex[reg]);
        glBegin(GL_TRIANGLES);
        double arc = s.points.empty() ? 0.0 : s.points[0].x;
        for (size_t i = 0; i + 1 < s.points.size(); ++i) {
            const Vec2 &p = s.points[i], &q = s.points[i + 1];
            const Vec2 d = q - p;
            const double len = d.length();
            if (len < 1e-9) continue;
            const bool vertical = std::fabs(d.x) < 1e-9;
            if (vertical == (pass == 0)) {
                const Vec2 in(d.y / len * rimDepth, -d.x / len * rimDepth);  // right of travel = solid
                const double u0 = arc / ts.sizeX[reg], u1 = (arc + len) / ts.sizeX[reg];
                texVertex(p.x, p.y, u0, 0.0);
                texVertex(q.x, q.y, u1, 0.0);
                texVertex(q.x + in.x, q.y + in.y, u1, 1.0);
                texVertex(p.x, p.y, u0, 0.0);
                texVertex(q.x + in.x, q.y + in.y, u1, 1.0);
                texVertex(p.x + in.x, p.y + in.y, u0, 1.0);
            }
            arc += len;
        }
        glEnd();
    }
}

// Obstacle front faces: crate texture tiled over the box (beam texture for thin ones).
void drawObstacleFronts(const Tileset& ts, const std::vector<ObstacleBox>& boxes) {
    for (const auto& box : boxes) {
        const TerrainObstacle& o = *box.o;
        const bool thin = std::min(o.w, o.h) < ts.biome.plateMaxH;
        const Tileset::Region reg = thin ? Tileset::Plate : Tileset::Crate;
        const bool alongY = thin && o.h > o.w;  // thin + tall: run the beam along local y
        glBindTexture(GL_TEXTURE_2D, ts.tex[reg]);
        glBegin(GL_QUADS);
        for (int k = 0; k < 4; ++k) {
            const double lx = (k == 1 || k == 2 ? 0.5 : -0.5) * o.w;
            const double ly = (k >= 2 ? 0.5 : -0.5) * o.h;
            double u, v;
            if (!thin) {
                u = lx / ts.sizeX[reg];
                v = -ly / ts.sizeY[reg];
            } else if (!alongY) {
                u = lx / ts.sizeX[reg];
                v = k >= 2 ? 0.0 : 1.0;
            } else {
                u = ly / ts.sizeX[reg];
                v = (k == 1 || k == 2) ? 0.0 : 1.0;
            }
            texVertex(box.corner[k].x, box.corner[k].y, u, v);
        }
        glEnd();
    }
}

}  // namespace

// Obstacle extrusions: the faces turned toward the eye, farthest box first so a nearer box's
// faces cover a farther one's.
void Renderer::drawObstacleExtrusions(const TerrainDesign& t, const Tileset& ts, double alpha, bool nearHalf) {
    const std::vector<ObstacleBox> boxes = obstacleBoxes(t);
    std::vector<const ObstacleBox*> order;
    for (const auto& box : boxes) order.push_back(&box);
    std::stable_sort(order.begin(), order.end(), [&](const ObstacleBox* a, const ObstacleBox* b) {
        return std::fabs(a->o->pos.x - _eyeX) > std::fabs(b->o->pos.x - _eyeX);
    });
    glBindTexture(GL_TEXTURE_2D, ts.tex[Tileset::Side]);
    glBegin(GL_TRIANGLES);
    for (const ObstacleBox* box : order) {
        for (int k = 0; k < 4; ++k) {  // corners are CCW: outward normal = (dy, -dx)
            const Vec2 &p = box->corner[k], &q = box->corner[(k + 1) % 4];
            const Vec2 d = q - p;
            const double len = d.length();
            if (len < 1e-9) continue;
            const Vec2 nrm(d.y / len, -d.x / len);
            const Vec2 mid = (p + q) * 0.5;
            if ((_eyeX - mid.x) * nrm.x + (_eyeY - mid.y) * nrm.y <= 0.0) continue;
            const double shade = 0.68 + 0.32 * nrm.y;  // lit from above
            glColor4d(shade, shade, shade * 1.02, alpha);
            halfFaceQuad(p, q, depthBack(p, false), depthBack(q, false), 0.0, len / ts.sizeX[Tileset::Side], nearHalf);
        }
    }
    glEnd();
}

// The 2.5D depth faces, in painter's order, back to front, each layer over ALL surfaces before
// the next (a per-surface stack would let one surface's wall cover another's walkway): corridor
// wall + beam (depth D) -> step sides / walkway tops (0..D) -> occlusion + floor shadows ->
// obstacle extrusions. Robots stand at half depth between the back and front passes, so the back
// pass draws the far half of every depth face and the front pass (nearHalf) the near half.
void Renderer::drawTerrainDepth(const TerrainDesign& t, const Tileset& ts, double alpha, bool nearHalf) {
    if (!nearHalf) resolveShadows(t);  // once per frame; both passes reuse it
    DepthSurfaces ds{t, {}};
    for (const auto& s : t.surfaces) {
        std::vector<Vec2> back(s.points.size());
        for (size_t i = 0; i < back.size(); ++i) back[i] = depthBack(s.points[i], true);
        ds.backs.push_back(std::move(back));
    }

    if (!nearHalf && ts.biome.backWall) drawBackWall(ts, ds, alpha);
    drawStepAndWalkwayFaces(ts, ds, alpha, nearHalf);
    // The occlusion only reaches kAoWidth < 0.5 into the face, so far half only. No wall, no crease.
    if (!nearHalf && ts.biome.backWall) drawFloorOcclusion(ds, alpha);
    drawQueuedShadows(ts, false, nearHalf);  // on the walkway floor, under the extrusions standing on it
    drawObstacleExtrusions(t, ts, alpha, nearHalf);
    drawQueuedShadows(ts, true, nearHalf);  // of things standing on top of obstacles
}

bool Renderer::drawTerrainTextured(const TerrainDesign& t, double viewBottom, double alpha, bool front) {
    const Tileset* ts = findTileset(t.tileset);
    if (!ts) return false;
    const double floorY = viewBottom - 1.0;

    glEnable(GL_TEXTURE_2D);
    if (_depthOn) drawTerrainDepth(t, *ts, alpha, front);
    if (!front) drawTerrainDecor(t, *ts, alpha, false);  // on the back edge, behind the robots
    if (front) {
        // Front plane (z = 0): always nearest, so drawn last.
        glColor4d(1.0, 1.0, 1.0, alpha);
        for (const auto& s : t.surfaces) {
            drawSurfaceFill(*ts, s, floorY);
            drawSurfaceEdgeStrips(*ts, s);
        }
        drawObstacleFronts(*ts, obstacleBoxes(t));
        drawTerrainDecor(t, *ts, alpha, true);
    }
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_TEXTURE_2D);
    return true;
}

namespace {

// The sky behind everything: skyTop at the top of the view down to skyHorizon, in flat bands (pixel art
// has no smooth gradients), and the sun as a disc inside two faint halos.
void drawSky(const Biome& b, double left, double right, double bottom, double top, double alpha) {
    constexpr int kBands = 14;
    const double horizon = bottom + (top - bottom) * b.skyHorizonAt;
    glBegin(GL_QUADS);
    glColor4d(b.skyHorizon.r, b.skyHorizon.g, b.skyHorizon.b, b.skyHorizon.a * alpha);
    glVertex2d(left, bottom);
    glVertex2d(right, bottom);
    glVertex2d(right, horizon);
    glVertex2d(left, horizon);
    for (int k = 0; k < kBands; ++k) {
        const double f = (k + 0.5) / kBands, y0 = horizon + (top - horizon) * k / kBands,
                     y1 = horizon + (top - horizon) * (k + 1) / kBands;
        glColor4d(b.skyHorizon.r + (b.skyTop.r - b.skyHorizon.r) * f, b.skyHorizon.g + (b.skyTop.g - b.skyHorizon.g) * f,
                  b.skyHorizon.b + (b.skyTop.b - b.skyHorizon.b) * f, alpha);
        glVertex2d(left, y0);
        glVertex2d(right, y0);
        glVertex2d(right, y1);
        glVertex2d(left, y1);
    }
    glEnd();
    if (!b.sun) return;
    const double cx = left + (right - left) * b.sunX, cy = bottom + (top - bottom) * b.sunY, r = (top - bottom) * b.sunR;
    for (const auto& ring : {std::array<double, 2>{2.3, 0.10}, std::array<double, 2>{1.55, 0.20}, std::array<double, 2>{1.0, 1.0}}) {
        glColor4d(b.sunColor.r, b.sunColor.g, b.sunColor.b, b.sunColor.a * ring[1] * alpha);
        glBegin(GL_TRIANGLE_FAN);
        glVertex2d(cx, cy);
        for (int k = 0; k <= 40; ++k) glVertex2d(cx + r * ring[0] * std::cos(k * M_PI / 20.0), cy + r * ring[0] * std::sin(k * M_PI / 20.0));
        glEnd();
    }
}

// One backdrop picture over the view (see BiomeLayer). Textures must be enabled.
void drawBiomeLayer(const BiomeLayer& l, double left, double right, double bottom, double top, double alpha) {
    const double cx = (left + right) * 0.5, cy = (bottom + top) * 0.5;
    const double ox = cx * (1.0 - l.speed), oy = cy * (1.0 - l.speedY);  // where the layer's origin is in the world
    const double w = l.w * l.scale, h = l.h * l.scale;
    if (w <= 0.0 || h <= 0.0) return;
    const double y0 = oy + l.y, y1 = y0 + h;
    if (l.kind == BiomeLayer::Kind::Strip && l.fill.a > 0.0 && y0 > bottom) {
        glDisable(GL_TEXTURE_2D);
        glColor4d(l.fill.r, l.fill.g, l.fill.b, l.fill.a * alpha);
        glBegin(GL_QUADS);
        glVertex2d(left, bottom);
        glVertex2d(right, bottom);
        glVertex2d(right, y0);
        glVertex2d(left, y0);
        glEnd();
        glEnable(GL_TEXTURE_2D);
    }
    glColor4d(l.tint.r, l.tint.g, l.tint.b, l.tint.a * alpha);
    glBindTexture(GL_TEXTURE_2D, l.tex);
    glBegin(GL_QUADS);
    switch (l.kind) {
        case BiomeLayer::Kind::Tile:
            for (const Vec2& p : {Vec2(left, bottom), Vec2(right, bottom), Vec2(right, top), Vec2(left, top)})
                texVertex(p.x, p.y, (p.x - ox) / w, -(p.y - oy) / h);
            break;
        case BiomeLayer::Kind::Strip:
            if (y1 > bottom && y0 < top) {
                texVertex(left, y0, (left - ox) / w, 1.0);
                texVertex(right, y0, (right - ox) / w, 1.0);
                texVertex(right, y1, (right - ox) / w, 0.0);
                texVertex(left, y1, (left - ox) / w, 0.0);
            }
            break;
        case BiomeLayer::Kind::Props: {
            // Seeds 0 and 1 are the rows the corridor's pillars and pipes always used.
            const long long skipMul = 1 + 12LL * l.seed, skipAdd = 5LL * l.seed, jitMul = 7 + 24LL * l.seed,
                            jitAdd = 3 - 2LL * l.seed;
            for (long long i = (long long)std::floor((left - ox - w - std::fabs(l.jitter)) / l.gap) - 1;
                 i <= (long long)std::ceil((right - ox) / l.gap); ++i) {
                if (hash01(i * skipMul + skipAdd) < l.skip) continue;
                const double x0 = ox + i * l.gap + hash01(i * jitMul + jitAdd) * l.jitter;
                if (x0 > right || x0 + w < left) continue;
                if (l.column) {
                    texVertex(x0, bottom, 0.0, -(bottom - oy) / h);
                    texVertex(x0 + w, bottom, 1.0, -(bottom - oy) / h);
                    texVertex(x0 + w, top, 1.0, -(top - oy) / h);
                    texVertex(x0, top, 0.0, -(top - oy) / h);
                } else {
                    texVertex(x0, y0, 0.0, 1.0);
                    texVertex(x0 + w, y0, 1.0, 1.0);
                    texVertex(x0 + w, y1, 1.0, 0.0);
                    texVertex(x0, y1, 0.0, 0.0);
                }
            }
            break;
        }
    }
    glEnd();
}

bool layerShown(const BiomeLayer& l, bool depthOn) {
    return l.when == BiomeLayer::When::Always || (l.when == BiomeLayer::When::Depth) == depthOn;
}

}  // namespace

void Renderer::drawTerrainBackground(const TerrainDesign& t, double left, double right, double bottom, double top,
                                     double alpha) {
    if (alpha <= 0.0) return;
    const Tileset* ts = findTileset(t.tileset);
    if (!ts) return;
    if (ts->biome.sky) drawSky(ts->biome, left, right, bottom, top, alpha);
    glEnable(GL_TEXTURE_2D);
    for (const BiomeLayer& l : ts->biome.layers)
        if (!l.front && layerShown(l, _depthOn)) drawBiomeLayer(l, left, right, bottom, top, alpha);
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_TEXTURE_2D);
}

void Renderer::drawTerrainForeground(const TerrainDesign& t, double left, double right, double bottom, double top,
                                     double alpha) {
    if (alpha <= 0.0 || !_depthOn) return;
    const Tileset* ts = findTileset(t.tileset);
    if (!ts) return;
    // Near-camera props move faster than the world (speed > 1) and are dark silhouettes.
    glEnable(GL_TEXTURE_2D);
    for (const BiomeLayer& l : ts->biome.layers)
        if (l.front && layerShown(l, true)) drawBiomeLayer(l, left, right, bottom, top, alpha);
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_TEXTURE_2D);
}

// The biome's decor standing on the terrain: on the walkway's back edge (drawn before the robots, a
// little smaller for the distance) or on its front edge. Render-only, the same places every frame.
void Renderer::drawTerrainDecor(const TerrainDesign& t, const Tileset& ts, double alpha, bool front) {
    for (size_t k = 0; k < ts.biome.decor.size(); ++k) {
        const BiomeDecor& d = ts.biome.decor[k];
        if (d.front != front) continue;
        const double s = d.scale * (front || !_depthOn ? 1.0 : 1.0 - kDepthK), w = d.w * s, h = d.h * s;
        const long long skipMul = 1 + 12LL * d.seed, skipAdd = 5LL * d.seed, jitMul = 7 + 24LL * d.seed, jitAdd = 3 - 2LL * d.seed;
        glColor4d(d.tint.r, d.tint.g, d.tint.b, d.tint.a * alpha);
        glBindTexture(GL_TEXTURE_2D, d.tex);
        glBegin(GL_QUADS);
        for (const auto& surface : t.surfaces) {
            const auto& pts = surface.points;
            for (size_t i = 0; i + 1 < pts.size(); ++i) {
                const Vec2 &p = pts[i], &q = pts[i + 1];
                if (q.x - p.x < 1e-9) continue;
                for (long long n = (long long)std::floor((p.x - std::fabs(d.jitter)) / d.gap) - 1;
                     n <= (long long)std::ceil(q.x / d.gap); ++n) {
                    const double x = n * d.gap + hash01(n * jitMul + jitAdd) * d.jitter;
                    if (x < p.x || x >= q.x || hash01(n * skipMul + skipAdd) < d.skip) continue;
                    Vec2 g(x, p.y + (q.y - p.y) * (x - p.x) / (q.x - p.x));
                    if (!front && _depthOn) g = depthBack(g, true);
                    const double y0 = g.y - d.sink * s;
                    texVertex(g.x - w * 0.5, y0, 0.0, 1.0);
                    texVertex(g.x + w * 0.5, y0, 1.0, 1.0);
                    texVertex(g.x + w * 0.5, y0 + h, 1.0, 0.0);
                    texVertex(g.x - w * 0.5, y0 + h, 0.0, 0.0);
                }
            }
        }
        glEnd();
    }
}

void Renderer::queueContactShadow(const Vec2& pos, double halfWidth, double alpha) {
    if (alpha > 0.0 && _depthOn) _shadowQueue.push_back({pos, halfWidth, alpha});
}

namespace {
// Ground heights for many x lookups per frame (contact shadows: one per robot
// body). Same results as TerrainDesign::heightAt, but surfaces whose points are
// sorted by x (editor-made and generated ones) are searched by bisection
// instead of scanning every segment, and the surface-only height comes along.
class GroundIndex {
public:
    explicit GroundIndex(const TerrainDesign& t) : _t(t) {
        for (const auto& s : t.surfaces)
            _sorted.push_back(std::is_sorted(s.points.begin(), s.points.end(),
                                             [](const Vec2& a, const Vec2& b) { return a.x < b.x; }));
    }
    // surf: highest surface polyline at x; all: also counting obstacles (-inf if nothing).
    void at(double x, double& surf, double& all) const {
        double best = -std::numeric_limits<double>::infinity();
        auto segment = [&](const Vec2& a, const Vec2& b) {  // as in TerrainDesign::heightAt
            const double lo = std::min(a.x, b.x), hi = std::max(a.x, b.x);
            if (x < lo - 1e-9 || x > hi + 1e-9) return;
            best = std::max(best, hi - lo < 1e-9 ? std::max(a.y, b.y) : a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x));
        };
        for (size_t si = 0; si < _t.surfaces.size(); ++si) {
            const auto& pts = _t.surfaces[si].points;
            if (pts.size() < 2) continue;
            if (!_sorted[si]) {
                for (size_t i = 0; i + 1 < pts.size(); ++i) segment(pts[i], pts[i + 1]);
                continue;
            }
            // Segments i..i+1 that can contain x: pts[i].x <= x + eps and pts[i+1].x >= x - eps.
            const auto lo =
                std::lower_bound(pts.begin(), pts.end(), x - 1e-9, [](const Vec2& p, double v) { return p.x < v; }) -
                pts.begin();
            const auto hi =
                std::upper_bound(pts.begin(), pts.end(), x + 1e-9, [](double v, const Vec2& p) { return v < p.x; }) -
                pts.begin();
            const long first = std::max<long>(0, (long)lo - 1);
            const long last = std::min<long>((long)hi - 1, (long)pts.size() - 2);
            for (long i = first; i <= last; ++i) segment(pts[i], pts[i + 1]);
        }
        surf = best;
        for (const auto& o : _t.obstacles) {  // as in TerrainDesign::heightAt (rotated-box extents)
            const double c = std::fabs(std::cos(o.angle)), s = std::fabs(std::sin(o.angle));
            const double hx = c * o.w * 0.5 + s * o.h * 0.5, hy = s * o.w * 0.5 + c * o.h * 0.5;
            if (std::fabs(x - o.pos.x) <= hx) best = std::max(best, o.pos.y + hy);
        }
        all = best;
    }

private:
    const TerrainDesign& _t;
    std::vector<bool> _sorted;
};
}  // namespace

void Renderer::resolveShadows(const TerrainDesign& t) {
    _shadows.clear();
    if (_shadowQueue.empty()) return;
    const GroundIndex ground(t);
    constexpr double kMaxH = 2.0;
    _shadows.reserve(_shadowQueue.size());
    for (const auto& sh : _shadowQueue) {
        double surf, all;
        ground.at(sh.pos.x, surf, all);
        if (!std::isfinite(all) || all <= t.killY) continue;
        const double h = sh.pos.y - all;
        if (h < -0.05 || h > kMaxH) continue;
        const Vec2 front(sh.pos.x, all), back = depthBack(front, true);
        const double faceH = back.y - front.y;
        if (faceH < 0.02) continue;  // top face not visible from here
        ResolvedShadow r;
        r.c = (front + back) * 0.5;
        r.rx = sh.halfWidth * (1.0 + 0.3 * std::max(0.0, h));
        r.ry = faceH * 0.45;
        r.alpha = 0.6 * sh.alpha * (1.0 - std::max(0.0, h) / kMaxH);
        r.onObstacle = all > surf + 1e-6;  // standing on an obstacle
        _shadows.push_back(r);
    }
}

void Renderer::drawQueuedShadows(const Tileset& ts, bool onObstacles, bool nearHalf) {
    if (_shadows.empty()) return;
    glBindTexture(GL_TEXTURE_2D, ts.shadowTex);
    glBegin(GL_QUADS);
    for (const auto& sh : _shadows) {
        if (sh.onObstacle != onObstacles) continue;
        glColor4d(0.0, 0.0, 0.0, sh.alpha);
        // c lies on the mid-walkway line: the half below it is in front of the robot.
        const double y0 = nearHalf ? sh.c.y - sh.ry : sh.c.y, y1 = nearHalf ? sh.c.y : sh.c.y + sh.ry;
        const double v0 = nearHalf ? 0.0 : 0.5, v1 = nearHalf ? 0.5 : 1.0;
        texVertex(sh.c.x - sh.rx, y0, 0, v0);
        texVertex(sh.c.x + sh.rx, y0, 1, v0);
        texVertex(sh.c.x + sh.rx, y1, 1, v1);
        texVertex(sh.c.x - sh.rx, y1, 0, v1);
    }
    glEnd();
}

void Renderer::drawTerrain(const TerrainDesign& t, double viewBottom, const Color& color) {
    drawTerrainBack(t, viewBottom, color);
    drawTerrainFront(t, viewBottom, color.a);
}

void Renderer::drawTerrainBack(const TerrainDesign& t, double viewBottom, const Color& color) {
    _actorsMidDepth = false;
    if (color.a > 0.0) {
        if (drawTerrainTextured(t, viewBottom, color.a, false))
            _actorsMidDepth = _depthOn;
        else
            drawTerrainFlat(t, viewBottom, color);
    }
    // The near halves of the shadows are drawn by drawTerrainFront; drop them now
    // if it won't (no depth look) so they never leak into the next view.
    if (!_actorsMidDepth) {
        _shadowQueue.clear();
        _shadows.clear();
    }
}

void Renderer::drawTerrainFront(const TerrainDesign& t, double viewBottom, double alpha) {
    if (alpha > 0.0) {
        drawTerrainTextured(t, viewBottom, alpha, true);  // no-op (false) without a tileset
        drawTerrainMarkers(t, alpha);
    }
    _shadowQueue.clear();
    _shadows.clear();
}

namespace {
// Half way along the walkway: the same projection as depthBack() with k/2,
// i.e. p' = p + (eye - p) * k/2 = p * s + eye * k/2.
Renderer::ActorTransform midWalkway(const Vec2& eye) {
    Renderer::ActorTransform xf;
    const double h = kDepthK * 0.5;
    xf.scale = 1.0 - h;
    xf.offset = Vec2(eye.x * h, eye.y * h);
    return xf;
}
}  // namespace

Renderer::ActorTransform Renderer::actorTransform() const {
    return _actorsMidDepth ? midWalkway(Vec2(_eyeX, _eyeY)) : ActorTransform{};
}

Renderer::ActorTransform Renderer::actorTransformFor(double left, double right, double bottom, double top) {
    return midWalkway(depthEye(left, right, bottom, top));
}

Renderer::SceneTransform Renderer::sceneTransformFor(const SceneLayer& layer, double left, double right,
                                                     double bottom, double top, bool depth) {
    const Vec2 eye = depthEye(left, right, bottom, top);
    SceneTransform xf;
    double k = 0.0;  // how far towards the eye, as depthBack(): 0 = the walkway's front edge
    switch (layer.slot) {
        case SceneLayer::Slot::Backdrop:
        case SceneLayer::Slot::Foreground:
            k = 1.0 - layer.parallax;  // a parallax layer moves, but its pictures keep their size
            break;
        case SceneLayer::Slot::Behind: xf.size = depth ? 1.0 - kDepthK : 1.0, k = 1.0 - xf.size; break;
        case SceneLayer::Slot::Actors: xf.size = depth ? 1.0 - kDepthK * 0.5 : 1.0, k = 1.0 - xf.size; break;
        default: break;
    }
    xf.scale = std::max(1e-3, 1.0 - k);
    xf.offset = Vec2(eye.x * (1.0 - xf.scale), eye.y * (1.0 - xf.scale));
    return xf;
}

Renderer::SceneTransform Renderer::sceneTransform(const SceneLayer& layer) const {
    // The eye is the one setDepthView was given: any rect with that eye gives the same transform.
    return sceneTransformFor(layer, _eyeX, _eyeX, _eyeY, _eyeY, _actorsMidDepth);
}

void Renderer::beginActors() {
    beginActors(actorTransform());
}

void Renderer::beginActors(const ActorTransform& xf) {
    glPushMatrix();
    glTranslated(xf.offset.x, xf.offset.y, 0.0);
    glScaled(xf.scale, xf.scale, 1.0);
}

void Renderer::endActors() {
    glPopMatrix();
}

void Renderer::drawTerrainFlat(const TerrainDesign& t, double viewBottom, const Color& color) {
    // Edges and obstacle outlines are a lighter shade of the fill colour.
    const Color edge{std::min(1.0, color.r + 0.25), std::min(1.0, color.g + 0.25), std::min(1.0, color.b + 0.25),
                     color.a};
    for (const auto& s : t.surfaces) {
        const double floorY = viewBottom - 1.0;
        // Fill under each left-to-right segment (vertical cliffs have no area).
        glColor4d(color.r, color.g, color.b, color.a);
        glBegin(GL_TRIANGLES);
        for (size_t i = 0; i + 1 < s.points.size(); ++i) {
            const Vec2& p = s.points[i];
            const Vec2& q = s.points[i + 1];
            if (q.x - p.x < 1e-9) continue;
            glVertex2d(p.x, p.y);
            glVertex2d(q.x, q.y);
            glVertex2d(q.x, floorY);
            glVertex2d(p.x, p.y);
            glVertex2d(q.x, floorY);
            glVertex2d(p.x, floorY);
        }
        glEnd();
        // Surface edge
        glLineWidth(2.0f);
        glColor4d(edge.r, edge.g, edge.b, edge.a);
        glBegin(GL_LINE_STRIP);
        for (const auto& p : s.points) glVertex2d(p.x, p.y);
        glEnd();
        glLineWidth(1.0f);
    }
    for (const auto& o : t.obstacles) {
        drawBox(o.pos, o.angle, o.w, o.h, Color{color.r * 1.15, color.g * 1.1, color.b, color.a});
        drawBoxOutline(o.pos, o.angle, o.w, o.h, edge, 1.5);
    }
}

void Renderer::drawTerrainMarkers(const TerrainDesign& t, double alpha) {
    // Spawn marker: small upward triangle under the spawn point.
    {
        const double y = t.heightAt(t.spawnX);
        glColor4d(0.35, 0.85, 0.45, 0.8 * alpha);
        glBegin(GL_TRIANGLES);
        glVertex2d(t.spawnX - 0.12, y - 0.18);
        glVertex2d(t.spawnX + 0.12, y - 0.18);
        glVertex2d(t.spawnX, y - 0.02);
        glEnd();
    }
    // Finish line: chequered post.
    if (t.hasFinish()) {
        const double y = t.heightAt(t.finishX);
        for (int i = 0; i < 8; ++i) {
            const double c = (i % 2) ? 0.1 : 0.95;
            drawBox(Vec2(t.finishX, y + 0.125 + i * 0.25), 0.0, 0.08, 0.25, Color{c, c, c, alpha});
        }
    }
}

}  // namespace mech
