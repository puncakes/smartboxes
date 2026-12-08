#include "render/renderer.h"
#include "terrain/terrain.h"
#include <iostream>
#include <cmath>
#include <algorithm>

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

void Renderer::beginFrame() { beginFrameCentered(0.0, 1.0, 7.0); }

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
    double halfW = halfH * aspect;   // match framebuffer aspect to avoid distortion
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

void Renderer::pushSubViewport(int x, int y, int w, int h,
                               double left, double right, double bottom, double top) {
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

void Renderer::drawBox(const Vec2& position, double angle, double w, double h,
                       double r, double g, double b, double a) {
    double c = std::cos(angle), s = std::sin(angle);
    Vec2 corners[4] = {
        Vec2(-w * 0.5, -h * 0.5),
        Vec2(w * 0.5, -h * 0.5),
        Vec2(w * 0.5, h * 0.5),
        Vec2(-w * 0.5, h * 0.5)
    };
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

void Renderer::drawCircle(const Vec2& position, double radius,
                          double r, double g, double b, double a) {
    const int segs = 24;
    glColor4d(r, g, b, a);
    glBegin(GL_TRIANGLE_FAN);
    glVertex2d(position.x, position.y);
    for (int i = 0; i <= segs; i++) {
        double ang = 2.0 * 3.14159265 * i / segs;
        glVertex2d(position.x + std::cos(ang) * radius,
                   position.y + std::sin(ang) * radius);
    }
    glEnd();
}

void Renderer::drawLine(const Vec2& p1, const Vec2& p2,
                        double r, double g, double b, double a, double thickness) {
    glLineWidth((float)thickness);
    glColor4d(r, g, b, a);
    glBegin(GL_LINES);
    glVertex2d(p1.x, p1.y);
    glVertex2d(p2.x, p2.y);
    glEnd();
}

void Renderer::drawThruster(const Vec2& position, const Vec2& direction, double force,
                            double scale, double alpha) {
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

void Renderer::drawBoxOutline(const Vec2& position, double angle, double w, double h,
                              double r, double g, double b, double a, double thickness) {
    double c = std::cos(angle), s = std::sin(angle);
    const double hx = w * 0.5, hy = h * 0.5;
    const double cx[4] = {-hx, hx, hx, -hx};
    const double cy[4] = {-hy, -hy, hy, hy};
    glLineWidth((float)thickness);
    glColor4d(r, g, b, a);
    glBegin(GL_LINE_LOOP);
    for (int i = 0; i < 4; i++)
        glVertex2d(position.x + cx[i] * c - cy[i] * s, position.y + cx[i] * s + cy[i] * c);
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
    for (int i = 0; i <= segs; ++i) { // right cap, bottom -> top
        const double a = -M_PI / 2 + M_PI * i / segs;
        pts.push_back(Vec2(h + std::cos(a) * r, std::sin(a) * r));
    }
    for (int i = 0; i <= segs; ++i) { // left cap, top -> bottom
        const double a = M_PI / 2 + M_PI * i / segs;
        pts.push_back(Vec2(-h + std::cos(a) * r, std::sin(a) * r));
    }
    return pts;
}

void Renderer::drawPolygon(const Vec2& position, double angle, const std::vector<Vec2>& localVerts,
                           double r, double g, double b, double a) {
    if (localVerts.size() < 3) return;
    const auto pts = placePoints(position, angle, localVerts);
    glColor4d(r, g, b, a);
    glBegin(GL_TRIANGLE_FAN);
    for (auto& p : pts) glVertex2d(p.x, p.y);
    glEnd();
}

void Renderer::drawPolygonOutline(const Vec2& position, double angle, const std::vector<Vec2>& localVerts,
                                  double r, double g, double b, double a, double thickness) {
    if (localVerts.size() < 2) return;
    const auto pts = placePoints(position, angle, localVerts);
    glLineWidth((float)thickness);
    glColor4d(r, g, b, a);
    glBegin(GL_LINE_LOOP);
    for (auto& p : pts) glVertex2d(p.x, p.y);
    glEnd();
}

void Renderer::drawCapsule(const Vec2& position, double angle, double length, double diameter,
                           double r, double g, double b, double a) {
    drawPolygon(position, angle, capsuleLocal(length, diameter), r, g, b, a);
}

void Renderer::drawCapsuleOutline(const Vec2& position, double angle, double length, double diameter,
                                  double r, double g, double b, double a, double thickness) {
    drawPolygonOutline(position, angle, capsuleLocal(length, diameter), r, g, b, a, thickness);
}

void Renderer::drawCircleOutline(const Vec2& position, double radius,
                                 double r, double g, double b, double a, double thickness) {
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

void Renderer::drawPolyline(const std::vector<Vec2>& pts, double r, double g, double b,
                            double aStart, double aEnd, double thickness) {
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
    glViewport(0,0,fbW,fbH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0, _width, 0, _height, -1, 1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}
void Renderer::popUI() {
    int fbW = _width, fbH = _height;
    glfwGetFramebufferSize(_window, &fbW, &fbH);
    glViewport(0,0,fbW,fbH);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(_projLeft, _projRight, _projBottom, _projTop, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}
void Renderer::setProjection(double left, double right, double bottom, double top) {
    _projLeft = left; _projRight = right; _projBottom = bottom; _projTop = top;
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(left,right,bottom,top,-1,1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}
void Renderer::beginFrameWithCamera(double left, double right, double bottom, double top) {
    int fbW = _width, fbH = _height;
    glfwGetFramebufferSize(_window, &fbW, &fbH);
    glViewport(0,0,fbW,fbH);
    glClearColor(0.07,0.09,0.12,1.0);
    glClear(GL_COLOR_BUFFER_BIT);
    _projLeft = left; _projRight = right; _projBottom = bottom; _projTop = top;
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(left,right,bottom,top,-1,1);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

void Renderer::drawMarkerTick(double x, double groundY, int xi, double alpha) {
    const bool isMajor = (xi % 5 == 0);
    const bool isOrigin = (xi == 0);
    double tickH = isMajor ? 0.30 : 0.14;
    double tickW = isMajor ? 0.07 : 0.05;
    // Origin gets a taller, high-contrast marker.
    if (isOrigin) { tickH = 0.45; tickW = 0.10; }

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
        if (y <= terrain.killY) continue; // gap
        drawMarkerTick((double)xi, y, xi, alpha);
    }
}

void Renderer::drawTerrain(const TerrainDesign& t, double viewBottom,
                           double r, double g, double b, double alpha) {
    if (alpha <= 0.0) return;
    for (const auto& s : t.surfaces) {
        const double floorY = viewBottom - 1.0;
        // Fill under each left-to-right segment (vertical cliffs have no area).
        glColor4d(r, g, b, alpha);
        glBegin(GL_TRIANGLES);
        for (size_t i = 0; i + 1 < s.points.size(); ++i) {
            const Vec2& p = s.points[i];
            const Vec2& q = s.points[i + 1];
            if (q.x - p.x < 1e-9) continue;
            glVertex2d(p.x, p.y); glVertex2d(q.x, q.y); glVertex2d(q.x, floorY);
            glVertex2d(p.x, p.y); glVertex2d(q.x, floorY); glVertex2d(p.x, floorY);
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

} // namespace mech
