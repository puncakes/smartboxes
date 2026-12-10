#include "render/renderer.h"
#include "terrain/terrain.h"
#include "render/tileset.h"
#include <iostream>
#include <cmath>
#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>

namespace mech {

Renderer::~Renderer() {
    shutdown();
}

bool Renderer::init(int width, int height, const char* title) {
    _width = width;
    _height = height;

    if (!glfwInit()) {
        std::cerr << "Failed to init GLFW\n";
        return false;
    }

    // Request an OpenGL context; immediate mode (glBegin/glEnd) needs a
    // compatibility profile. On macOS the compatibility profile is limited to
    // OpenGL 2.1 (3.2+ is core-only), so requesting a 3.3 compat context fails
    // there and glfwCreateWindow returns nullptr. Skip version hints on macOS
    // so GLFW creates a default compatibility context; keep them elsewhere.
#if !defined(__APPLE__)
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_COMPAT_PROFILE);
#endif

    _window = glfwCreateWindow(width, height, title, nullptr, nullptr);
    if (!_window) {
        // fallback: no version hints
        _window = glfwCreateWindow(width, height, title, nullptr, nullptr);
    }
    if (!_window) {
        std::cerr << "Failed to create GLFW window\n";
        glfwTerminate();
        return false;
    }

    glfwMakeContextCurrent(_window);
    glfwSwapInterval(1);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    return true;
}

void Renderer::shutdown() {
    if (_window) glfwDestroyWindow(_window);
    _window = nullptr;
}

void Renderer::beginFrame() {
    beginFrameCentered(0.0, 1.0, 7.0);
}

void Renderer::beginFrameCentered(double centerX, double centerY, double halfH) {
    int fbW = _width, fbH = _height;
    glfwGetFramebufferSize(_window, &fbW, &fbH);
    glViewport(0, 0, fbW, fbH);
    glClearColor(0.07, 0.09, 0.12, 1.0);
    glClear(GL_COLOR_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    // Use the actual framebuffer aspect so the image is not squeezed or
    // lopsided on HiDPI/Retina displays.
    double aspect = (fbH > 0) ? (double)fbW / (double)fbH : 1.0;
    double halfW = halfH * aspect;  // match framebuffer aspect to avoid distortion
    glOrtho(centerX - halfW, centerX + halfW, centerY - halfH, centerY + halfH, -1.0, 1.0);
    _projLeft = centerX - halfW;
    _projRight = centerX + halfW;
    _projBottom = centerY - halfH;
    _projTop = centerY + halfH;
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

void Renderer::endFrame() {
    glfwSwapBuffers(_window);
    glfwPollEvents();
}

void Renderer::pushSubViewport(int x, int y, int w, int h, double left, double right, double bottom, double top) {
    int fbW = _width, fbH = _height;
    glfwGetFramebufferSize(_window, &fbW, &fbH);

    // Convert window coordinates to framebuffer coordinates (HiDPI/Retina safe).
    // _width/_height are the window size; glfwGetFramebufferSize gives the actual
    // pixel size which can be larger (e.g. 2x on Retina displays).
    double sx = (_width > 0) ? (double)fbW / (double)_width : 1.0;
    double sy = (_height > 0) ? (double)fbH / (double)_height : 1.0;

    int px = (int)(x * sx);
    int py = (int)(y * sy);
    int pw = (int)(w * sx);
    int ph = (int)(h * sy);

    // Clamp rect to framebuffer (OpenGL viewport origin is bottom-left)
    px = std::max(0, std::min(px, fbW));
    py = std::max(0, std::min(py, fbH));
    pw = std::max(1, std::min(pw, fbW - px));
    ph = std::max(1, std::min(ph, fbH - py));

    glViewport(px, py, pw, ph);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(left, right, bottom, top, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    // scissor so drawing doesn't bleed outside the rect
    glEnable(GL_SCISSOR_TEST);
    glScissor(px, py, pw, ph);
}

void Renderer::popSubViewport() {
    glDisable(GL_SCISSOR_TEST);
    int fbW = _width, fbH = _height;
    glfwGetFramebufferSize(_window, &fbW, &fbH);
    glViewport(0, 0, fbW, fbH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(_projLeft, _projRight, _projBottom, _projTop, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

void Renderer::drawBox(const Vec2& position, double angle, double w, double h, double r, double g, double b, double a) {
    double c = std::cos(angle), s = std::sin(angle);
    Vec2 corners[4] = {Vec2(-w * 0.5, -h * 0.5), Vec2(w * 0.5, -h * 0.5), Vec2(w * 0.5, h * 0.5),
                       Vec2(-w * 0.5, h * 0.5)};
    Vec2 transformed[4];
    for (int i = 0; i < 4; i++) {
        transformed[i].x = position.x + corners[i].x * c - corners[i].y * s;
        transformed[i].y = position.y + corners[i].x * s + corners[i].y * c;
    }

    glColor4d(r, g, b, a);
    glBegin(GL_TRIANGLES);
    glVertex2d(transformed[0].x, transformed[0].y);
    glVertex2d(transformed[1].x, transformed[1].y);
    glVertex2d(transformed[2].x, transformed[2].y);

    glVertex2d(transformed[0].x, transformed[0].y);
    glVertex2d(transformed[2].x, transformed[2].y);
    glVertex2d(transformed[3].x, transformed[3].y);
    glEnd();
}

void Renderer::drawCircle(const Vec2& position, double radius, double r, double g, double b, double a) {
    const int segs = 24;
    glColor4d(r, g, b, a);
    glBegin(GL_TRIANGLE_FAN);
    glVertex2d(position.x, position.y);
    for (int i = 0; i <= segs; i++) {
        double ang = 2.0 * 3.14159265 * i / segs;
        glVertex2d(position.x + std::cos(ang) * radius, position.y + std::sin(ang) * radius);
    }
    glEnd();
}

void Renderer::drawLine(const Vec2& p1, const Vec2& p2, double r, double g, double b, double a, double thickness) {
    glLineWidth((float)thickness);
    glColor4d(r, g, b, a);
    glBegin(GL_LINES);
    glVertex2d(p1.x, p1.y);
    glVertex2d(p2.x, p2.y);
    glEnd();
}

void Renderer::drawThruster(const Vec2& position, const Vec2& direction, double force, double scale, double alpha) {
    if (force <= 0.0 || scale <= 0.0 || alpha <= 0.0) return;
    Vec2 dir = direction.normalized();
    double len = std::min(force * 0.01, 1.0) * scale;
    Vec2 tip = position - dir * len * 0.5;
    double w = 0.12 * len;
    Vec2 side(-dir.y, dir.x);
    Vec2 p1 = position;
    Vec2 p2 = tip + side * w;
    Vec2 p3 = tip - side * w;

    glColor4d(1.0, 0.5, 0.0, alpha);
    glBegin(GL_TRIANGLES);
    glVertex2d(p1.x, p1.y);
    glVertex2d(p2.x, p2.y);
    glVertex2d(p3.x, p3.y);
    glEnd();
}

void Renderer::drawBoxOutline(const Vec2& position, double angle, double w, double h, double r, double g, double b,
                              double a, double thickness) {
    double c = std::cos(angle), s = std::sin(angle);
    const double hx = w * 0.5, hy = h * 0.5;
    const double cx[4] = {-hx, hx, hx, -hx};
    const double cy[4] = {-hy, -hy, hy, hy};
    glLineWidth((float)thickness);
    glColor4d(r, g, b, a);
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < 4; i++) glVertex2d(position.x + cx[i] * c - cy[i] * s, position.y + cx[i] * s + cy[i] * c);
    glEnd();
}

static std::vector<Vec2> placePoints(const Vec2& pos, double angle, const std::vector<Vec2>& local) {
    std::vector<Vec2> out;
    out.reserve(local.size());
    const double c = std::cos(angle), s = std::sin(angle);
    for (auto& v : local) out.push_back(Vec2(pos.x + v.x * c - v.y * s, pos.y + v.x * s + v.y * c));
    return out;
}

// Capsule outline in local space: two half-circles joined by straight sides.
static std::vector<Vec2> capsuleLocal(double length, double diameter) {
    const double r = diameter * 0.5, h = std::max(0.0, length * 0.5 - r);
    const int segs = 10;
    std::vector<Vec2> pts;
    pts.reserve(2 * (segs + 1));
    for (int i = 0; i <= segs; ++i) {  // right cap, bottom -> top
        const double a = -M_PI / 2 + M_PI * i / segs;
        pts.push_back(Vec2(h + std::cos(a) * r, std::sin(a) * r));
    }
    for (int i = 0; i <= segs; ++i) {  // left cap, top -> bottom
        const double a = M_PI / 2 + M_PI * i / segs;
        pts.push_back(Vec2(-h + std::cos(a) * r, std::sin(a) * r));
    }
    return pts;
}

void Renderer::drawPolygon(const Vec2& position, double angle, const std::vector<Vec2>& localVerts, double r, double g,
                           double b, double a) {
    if (localVerts.size() < 3) return;
    const auto pts = placePoints(position, angle, localVerts);
    glColor4d(r, g, b, a);
    glBegin(GL_TRIANGLE_FAN);
    for (auto& p : pts) glVertex2d(p.x, p.y);
    glEnd();
}

void Renderer::drawPolygonOutline(const Vec2& position, double angle, const std::vector<Vec2>& localVerts, double r,
                                  double g, double b, double a, double thickness) {
    if (localVerts.size() < 2) return;
    const auto pts = placePoints(position, angle, localVerts);
    glLineWidth((float)thickness);
    glColor4d(r, g, b, a);
    glBegin(GL_LINE_LOOP);
    for (auto& p : pts) glVertex2d(p.x, p.y);
    glEnd();
}

void Renderer::drawCapsule(const Vec2& position, double angle, double length, double diameter, double r, double g,
                           double b, double a) {
    drawPolygon(position, angle, capsuleLocal(length, diameter), r, g, b, a);
}

void Renderer::drawCapsuleOutline(const Vec2& position, double angle, double length, double diameter, double r,
                                  double g, double b, double a, double thickness) {
    drawPolygonOutline(position, angle, capsuleLocal(length, diameter), r, g, b, a, thickness);
}

void Renderer::drawCircleOutline(const Vec2& position, double radius, double r, double g, double b, double a,
                                 double thickness) {
    const int segs = 24;
    glLineWidth((float)thickness);
    glColor4d(r, g, b, a);
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < segs; i++) {
        double ang = 2.0 * 3.14159265 * i / segs;
        glVertex2d(position.x + std::cos(ang) * radius, position.y + std::sin(ang) * radius);
    }
    glEnd();
}

void Renderer::drawPolyline(const std::vector<Vec2>& pts, double r, double g, double b, double aStart, double aEnd,
                            double thickness) {
    if (pts.size() < 2) return;
    glLineWidth((float)thickness);
    glBegin(GL_LINE_STRIP);
    const double n = (double)(pts.size() - 1);
    for (size_t i = 0; i < pts.size(); ++i) {
        glColor4d(r, g, b, aStart + (aEnd - aStart) * (i / n));
        glVertex2d(pts[i].x, pts[i].y);
    }
    glEnd();
}

void Renderer::pushUI() {
    int fbW = _width, fbH = _height;
    glfwGetFramebufferSize(_window, &fbW, &fbH);
    glViewport(0, 0, fbW, fbH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, _width, 0, _height, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}
void Renderer::popUI() {
    int fbW = _width, fbH = _height;
    glfwGetFramebufferSize(_window, &fbW, &fbH);
    glViewport(0, 0, fbW, fbH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(_projLeft, _projRight, _projBottom, _projTop, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}
void Renderer::setProjection(double left, double right, double bottom, double top) {
    _projLeft = left;
    _projRight = right;
    _projBottom = bottom;
    _projTop = top;
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(left, right, bottom, top, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}
void Renderer::beginFrameWithCamera(double left, double right, double bottom, double top) {
    int fbW = _width, fbH = _height;
    glfwGetFramebufferSize(_window, &fbW, &fbH);
    glViewport(0, 0, fbW, fbH);
    glClearColor(0.07, 0.09, 0.12, 1.0);
    glClear(GL_COLOR_BUFFER_BIT);
    _projLeft = left;
    _projRight = right;
    _projBottom = bottom;
    _projTop = top;
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(left, right, bottom, top, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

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
        drawBox(centre, 0.0, tickW, tickH, 1.0, 0.85, 0.2, alpha);
    } else if (isMajor) {
        drawBox(centre, 0.0, tickW, tickH, 0.92, 0.92, 0.96, alpha);
    } else {
        drawBox(centre, 0.0, tickW, tickH, 0.55, 0.60, 0.65, alpha);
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

namespace {
// Textured terrain look (world metres).
constexpr double kRimDepth = 0.25;  // walkway edge strip below the surface
constexpr double kPanelBand = 1.5;  // steel panels this far below the surface, backfill under it
constexpr double kPlateMaxH = 0.3;  // obstacles thinner than this use the beam texture
// 2.5D: the physics line is the walkway's FRONT edge; its back edge is pulled toward
// the eye (vanishing point) by kDepthK, so floors below eye level show their top face.
constexpr double kDepthK = 0.12;
constexpr double kBackWallH = 3.0;  // corridor wall standing on the walkway's back edge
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

bool Renderer::drawTerrainTextured(const TerrainDesign& t, double viewBottom, double alpha, bool front) {
    const Tileset* ts = findTileset(t.tileset);
    if (!ts) return false;
    const double floorY = viewBottom - 1.0;

    // Obstacle geometry (corners CCW), shared by the depth and front passes.
    struct Box {
        const TerrainObstacle* o;
        Vec2 corner[4];
    };
    std::vector<Box> boxes;
    boxes.reserve(t.obstacles.size());
    for (const auto& o : t.obstacles) {
        Box bx{&o, {}};
        const double c = std::cos(o.angle), sn = std::sin(o.angle);
        for (int k = 0; k < 4; ++k) {
            const double lx = (k == 1 || k == 2 ? 0.5 : -0.5) * o.w;
            const double ly = (k >= 2 ? 0.5 : -0.5) * o.h;
            bx.corner[k] = Vec2(o.pos.x + lx * c - ly * sn, o.pos.y + lx * sn + ly * c);
        }
        boxes.push_back(bx);
    }

    glEnable(GL_TEXTURE_2D);
    if (_depthOn) {
        // Painter's order, back to front, each layer over ALL surfaces before the
        // next (a per-surface stack would let one surface's wall cover another's
        // walkway): corridor wall + beam (depth D) -> step sides / walkway tops
        // (0..D) -> occlusion + floor shadows -> obstacle extrusions -> then the
        // front plane (fills, rims, obstacle fronts) below. Robots stand at half
        // depth between the two passes, so the back pass draws the far half of
        // every depth face and the front pass the near half.
        const bool nearHalf = front;
        if (!nearHalf) resolveShadows(t);  // once per frame; both passes reuse it
        std::vector<std::vector<Vec2>> backs;
        for (const auto& s : t.surfaces) {
            std::vector<Vec2> back(s.points.size());
            for (size_t i = 0; i < back.size(); ++i) back[i] = depthBack(s.points[i], true);
            backs.push_back(std::move(back));
        }
        auto forSegments = [&](bool vertical, const auto& fn) {
            for (size_t si = 0; si < t.surfaces.size(); ++si) {
                const auto& pts = t.surfaces[si].points;
                for (size_t i = 0; i + 1 < pts.size(); ++i) {
                    const double dx = pts[i + 1].x - pts[i].x;
                    if (vertical ? std::fabs(dx) >= 1e-9 : dx < 1e-9) continue;
                    fn(pts, backs[si], i);
                }
            }
        };

        if (!nearHalf) {
            // Back wall standing on the back edge. UVs come from the fixed front
            // points (not the eye-dependent back edge), so its pattern moves with it.
            glColor4d(0.62, 0.64, 0.66, alpha);
            glBindTexture(GL_TEXTURE_2D, ts->tex[Tileset::Background]);
            const double bx = ts->sizeX[Tileset::Background], by = ts->sizeY[Tileset::Background];
            glBegin(GL_TRIANGLES);
            forSegments(false, [&](const std::vector<Vec2>& pts, const std::vector<Vec2>& back, size_t i) {
                auto v = [&](size_t k, double up) {
                    texVertex(back[k].x, back[k].y + up, pts[k].x / bx, -(pts[k].y + up) / by);
                };
                v(i, 0);
                v(i + 1, 0);
                v(i + 1, kBackWallH);
                v(i, 0);
                v(i + 1, kBackWallH);
                v(i, kBackWallH);
            });
            glEnd();
            // Ceiling beam capping the wall.
            glColor4d(0.8, 0.8, 0.82, alpha);
            glBindTexture(GL_TEXTURE_2D, ts->tex[Tileset::Plate]);
            glBegin(GL_TRIANGLES);
            forSegments(false, [&](const std::vector<Vec2>& pts, const std::vector<Vec2>& back, size_t i) {
                const Vec2 p(back[i].x, back[i].y + kBackWallH), q(back[i + 1].x, back[i + 1].y + kBackWallH);
                const Vec2 pb(p.x, p.y - kRimDepth), qb(q.x, q.y - kRimDepth);
                const double sx = ts->sizeX[Tileset::Plate];
                faceQuad(pb, qb, p, q, pts[i].x / sx, pts[i + 1].x / sx);
            });
            glEnd();
        }  // far half only

        // Side faces of vertical steps (hidden ones end up under the front fill).
        glColor4d(0.75, 0.75, 0.78, alpha);
        glBindTexture(GL_TEXTURE_2D, ts->tex[Tileset::Side]);
        glBegin(GL_TRIANGLES);
        forSegments(true, [&](const std::vector<Vec2>& pts, const std::vector<Vec2>& back, size_t i) {
            const double sy = ts->sizeX[Tileset::Side];
            halfFaceQuad(pts[i], pts[i + 1], back[i], back[i + 1], pts[i].y / sy, pts[i + 1].y / sy, nearHalf);
        });
        glEnd();

        // Walkway top faces: u along x so the pattern sticks to the floor.
        glColor4d(1.0, 1.0, 1.0, alpha);
        glBindTexture(GL_TEXTURE_2D, ts->tex[Tileset::Top]);
        glBegin(GL_TRIANGLES);
        forSegments(false, [&](const std::vector<Vec2>& pts, const std::vector<Vec2>& back, size_t i) {
            const double sx = ts->sizeX[Tileset::Top];
            halfFaceQuad(pts[i], pts[i + 1], back[i], back[i + 1], pts[i].x / sx, pts[i + 1].x / sx, nearHalf);
        });
        glEnd();

        // Ambient occlusion where the floor meets the back wall (both sides of the
        // crease); it only reaches kAoWidth < 0.5 into the face, so far half only.
        if (!nearHalf) {
            glDisable(GL_TEXTURE_2D);
            glBegin(GL_TRIANGLES);
            forSegments(false, [&](const std::vector<Vec2>& pts, const std::vector<Vec2>& back, size_t i) {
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

        // Shadows on the walkway floor (under obstacles' extrusions, which stand on it).
        drawQueuedShadows(*ts, false, nearHalf);

        // Obstacle extrusions: the faces turned toward the eye, farthest box first
        // so a nearer box's faces cover a farther one's.
        std::vector<const Box*> order;
        for (const auto& bxx : boxes) order.push_back(&bxx);
        std::stable_sort(order.begin(), order.end(), [&](const Box* a, const Box* b) {
            return std::fabs(a->o->pos.x - _eyeX) > std::fabs(b->o->pos.x - _eyeX);
        });
        glBindTexture(GL_TEXTURE_2D, ts->tex[Tileset::Side]);
        glBegin(GL_TRIANGLES);
        for (const Box* box : order) {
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
                halfFaceQuad(p, q, depthBack(p, false), depthBack(q, false), 0.0, len / ts->sizeX[Tileset::Side],
                             nearHalf);
            }
        }
        glEnd();

        // Shadows of things standing on top of obstacles.
        drawQueuedShadows(*ts, true, nearHalf);
    }
    if (front) {
        glColor4d(1.0, 1.0, 1.0, alpha);

        // ---- Front plane (z = 0): always nearest, so drawn last. ----
        for (const auto& s : t.surfaces) {
            // Fill: panel band following the surface, dark backfill below. UVs are
            // world-projected, so any surface shape (also a deformed one) just works.
            glBindTexture(GL_TEXTURE_2D, ts->tex[Tileset::Panel]);
            glBegin(GL_TRIANGLES);
            for (size_t i = 0; i + 1 < s.points.size(); ++i) {
                const Vec2 &p = s.points[i], &q = s.points[i + 1];
                if (q.x - p.x < 1e-9) continue;
                projectedQuad(*ts, Tileset::Panel, p, q, std::max(floorY, p.y - kPanelBand),
                              std::max(floorY, q.y - kPanelBand));
            }
            glEnd();
            glBindTexture(GL_TEXTURE_2D, ts->tex[Tileset::Deep]);
            glBegin(GL_TRIANGLES);
            for (size_t i = 0; i + 1 < s.points.size(); ++i) {
                const Vec2 &p = s.points[i], &q = s.points[i + 1];
                if (q.x - p.x < 1e-9) continue;
                const Vec2 pb(p.x, p.y - kPanelBand), qb(q.x, q.y - kPanelBand);
                if (pb.y <= floorY && qb.y <= floorY) continue;
                projectedQuad(*ts, Tileset::Deep, pb, qb, floorY, floorY);
            }
            glEnd();

            // Edge strips along the polyline, extending inward (solid side) from it.
            // u runs along the arc length so the pattern is continuous; vertical
            // faces use the wall trim, drawn first so walkway rims overlap them.
            for (int pass = 0; pass < 2; ++pass) {
                const Tileset::Region reg = pass == 0 ? Tileset::Wall : Tileset::Rim;
                glBindTexture(GL_TEXTURE_2D, ts->tex[reg]);
                glBegin(GL_TRIANGLES);
                double arc = s.points.empty() ? 0.0 : s.points[0].x;
                for (size_t i = 0; i + 1 < s.points.size(); ++i) {
                    const Vec2 &p = s.points[i], &q = s.points[i + 1];
                    const Vec2 d = q - p;
                    const double len = d.length();
                    if (len < 1e-9) continue;
                    const bool vertical = std::fabs(d.x) < 1e-9;
                    if (vertical == (pass == 0)) {
                        const Vec2 in(d.y / len * kRimDepth, -d.x / len * kRimDepth);  // right of travel = solid
                        const double u0 = arc / ts->sizeX[reg], u1 = (arc + len) / ts->sizeX[reg];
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
        for (const auto& box : boxes) {
            const TerrainObstacle& o = *box.o;
            const bool thin = std::min(o.w, o.h) < kPlateMaxH;
            const Tileset::Region reg = thin ? Tileset::Plate : Tileset::Crate;
            const bool alongY = thin && o.h > o.w;  // thin + tall: run the beam along local y
            glBindTexture(GL_TEXTURE_2D, ts->tex[reg]);
            glBegin(GL_QUADS);
            for (int k = 0; k < 4; ++k) {
                const double lx = (k == 1 || k == 2 ? 0.5 : -0.5) * o.w;
                const double ly = (k >= 2 ? 0.5 : -0.5) * o.h;
                double u, v;
                if (!thin) {
                    u = lx / ts->sizeX[reg];
                    v = -ly / ts->sizeY[reg];
                } else if (!alongY) {
                    u = lx / ts->sizeX[reg];
                    v = k >= 2 ? 0.0 : 1.0;
                } else {
                    u = ly / ts->sizeX[reg];
                    v = (k == 1 || k == 2) ? 0.0 : 1.0;
                }
                texVertex(box.corner[k].x, box.corner[k].y, u, v);
            }
            glEnd();
        }
    }
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_TEXTURE_2D);
    return true;
}

void Renderer::drawTerrainBackground(const TerrainDesign& t, double left, double right, double bottom, double top,
                                     double alpha) {
    if (alpha <= 0.0) return;
    const Tileset* ts = findTileset(t.tileset);
    if (!ts) return;
    const double cx = (left + right) * 0.5, cy = (bottom + top) * 0.5;
    glEnable(GL_TEXTURE_2D);
    // A layer moving at `speed` x the camera: layer coordinate = world - centre * (1 - speed).
    auto layerQuad = [&](Tileset::Region r, double speed, double scale) {
        const double sx = ts->sizeX[r] * scale, sy = ts->sizeY[r] * scale;
        const double ox = cx * (1.0 - speed), oy = cy * (1.0 - speed);
        glBindTexture(GL_TEXTURE_2D, ts->tex[r]);
        glBegin(GL_QUADS);
        for (const Vec2& w : {Vec2(left, bottom), Vec2(right, bottom), Vec2(right, top), Vec2(left, top)})
            texVertex(w.x, w.y, (w.x - ox) / sx, -(w.y - oy) / sy);
        glEnd();
    };
    if (!_depthOn) {
        glColor4d(0.55, 0.58, 0.62, alpha);  // single dimmed backdrop so robots stand out
        layerQuad(Tileset::Background, 0.5, 1.0);
    } else {
        // Distant cavern (slow, darkest) then a row of fogged pillars in between;
        // the corridor wall itself stands on the walkway (drawTerrainTextured).
        glColor4d(0.85, 0.9, 1.0, alpha);
        layerQuad(Tileset::FarWall, 0.2, 2.0);
        constexpr double kPillarSpeed = 0.5, kPillarGap = 3.5, kPillarScale = 1.6;
        const double ox = cx * (1.0 - kPillarSpeed), oy = cy * (1.0 - kPillarSpeed);
        const double pw = ts->sizeX[Tileset::Pillar] * kPillarScale, ph = ts->sizeY[Tileset::Pillar] * kPillarScale;
        glColor4d(0.36, 0.4, 0.46, alpha);  // fog: darker + bluer than the near wall
        glBindTexture(GL_TEXTURE_2D, ts->tex[Tileset::Pillar]);
        glBegin(GL_QUADS);
        for (long long i = (long long)std::floor((left - ox) / kPillarGap) - 1;
             i <= (long long)std::ceil((right - ox) / kPillarGap); ++i) {
            if (hash01(i) < 0.25) continue;
            const double x0 = ox + i * kPillarGap + hash01(i * 7 + 3) * 1.2;
            texVertex(x0, bottom, 0.0, -(bottom - oy) / ph);
            texVertex(x0 + pw, bottom, 1.0, -(bottom - oy) / ph);
            texVertex(x0 + pw, top, 1.0, -(top - oy) / ph);
            texVertex(x0, top, 0.0, -(top - oy) / ph);
        }
        glEnd();
    }
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_TEXTURE_2D);
}

void Renderer::drawTerrainForeground(const TerrainDesign& t, double left, double right, double bottom, double top,
                                     double alpha) {
    if (alpha <= 0.0 || !_depthOn) return;
    const Tileset* ts = findTileset(t.tileset);
    if (!ts) return;
    // Near-camera props move faster than the world (speed > 1) and are dark silhouettes.
    constexpr double kSpeed = 1.35, kGap = 7.0, kScale = 1.6;
    const double cx = (left + right) * 0.5, cy = (bottom + top) * 0.5;
    const double ox = cx * (1.0 - kSpeed), oy = cy * (1.0 - kSpeed);
    const double w = ts->sizeX[Tileset::Foreground] * kScale, h = ts->sizeY[Tileset::Foreground] * kScale;
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, ts->tex[Tileset::Foreground]);
    glColor4d(0.3, 0.32, 0.35, 0.9 * alpha);
    glBegin(GL_QUADS);
    for (long long i = (long long)std::floor((left - ox) / kGap) - 1; i <= (long long)std::ceil((right - ox) / kGap);
         ++i) {
        if (hash01(i * 13 + 5) < 0.35) continue;
        const double x0 = ox + i * kGap + hash01(i * 31 + 1) * 2.5;
        texVertex(x0, bottom, 0.0, -(bottom - oy) / h);
        texVertex(x0 + w, bottom, 1.0, -(bottom - oy) / h);
        texVertex(x0 + w, top, 1.0, -(top - oy) / h);
        texVertex(x0, top, 0.0, -(top - oy) / h);
    }
    glEnd();
    glBindTexture(GL_TEXTURE_2D, 0);
    glDisable(GL_TEXTURE_2D);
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

void Renderer::drawTerrain(const TerrainDesign& t, double viewBottom, double r, double g, double b, double alpha) {
    drawTerrainBack(t, viewBottom, r, g, b, alpha);
    drawTerrainFront(t, viewBottom, alpha);
}

void Renderer::drawTerrainBack(const TerrainDesign& t, double viewBottom, double r, double g, double b, double alpha) {
    _actorsMidDepth = false;
    if (alpha > 0.0) {
        if (drawTerrainTextured(t, viewBottom, alpha, false))
            _actorsMidDepth = _depthOn;
        else
            drawTerrainFlat(t, viewBottom, r, g, b, alpha);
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

void Renderer::drawTerrainFlat(const TerrainDesign& t, double viewBottom, double r, double g, double b, double alpha) {
    for (const auto& s : t.surfaces) {
        const double floorY = viewBottom - 1.0;
        // Fill under each left-to-right segment (vertical cliffs have no area).
        glColor4d(r, g, b, alpha);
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
        glColor4d(std::min(1.0, r + 0.25), std::min(1.0, g + 0.25), std::min(1.0, b + 0.25), alpha);
        glBegin(GL_LINE_STRIP);
        for (const auto& p : s.points) glVertex2d(p.x, p.y);
        glEnd();
        glLineWidth(1.0f);
    }
    for (const auto& o : t.obstacles) {
        drawBox(o.pos, o.angle, o.w, o.h, r * 1.15, g * 1.1, b * 1.0, alpha);
        drawBoxOutline(o.pos, o.angle, o.w, o.h, std::min(1.0, r + 0.25), std::min(1.0, g + 0.25),
                       std::min(1.0, b + 0.25), alpha, 1.5);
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
            drawBox(Vec2(t.finishX, y + 0.125 + i * 0.25), 0.0, 0.08, 0.25, c, c, c, alpha);
        }
    }
}

}  // namespace mech
