#include "render/renderer.h"
#include <iostream>
#include <cmath>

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
    int fbW = _width, fbH = _height;
    glfwGetFramebufferSize(_window, &fbW, &fbH);
    glViewport(0, 0, fbW, fbH);
    glClearColor(0.07, 0.09, 0.12, 1.0);
    glClear(GL_COLOR_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    // Orthographic projection centered on ground/robots. Use the actual framebuffer
    // aspect so the image is not squeezed or lopsided on HiDPI/Retina displays.
    double aspect = (fbH > 0) ? (double)fbW / (double)fbH : 1.0;
    // Show roughly 20 units wide and 14 units tall, centered at (0, 1.0) where
    // ground is at y=-0.6 and robots spawn at y≈1.
    double centerX = 0.0;
    double centerY = 1.0;
    double halfH = 7.0;              // half-height in world units
    double halfW = halfH * aspect;   // match framebuffer aspect to avoid distortion
    glOrtho(centerX - halfW, centerX + halfW, centerY - halfH, centerY + halfH, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

void Renderer::endFrame() {
    glfwSwapBuffers(_window);
    glfwPollEvents();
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

void Renderer::drawThruster(const Vec2& position, const Vec2& direction, double force) {
    if (force <= 0.0) return;
    Vec2 dir = direction.normalized();
    double len = std::min(force * 0.01, 1.0);
    Vec2 tip = position - dir * len * 0.5;
    double w = 0.12 * len;
    Vec2 side(-dir.y, dir.x);
    Vec2 p1 = position;
    Vec2 p2 = tip + side * w;
    Vec2 p3 = tip - side * w;

    glColor4d(1.0, 0.5, 0.0, 0.6);
    glBegin(GL_TRIANGLES);
    glVertex2d(p1.x, p1.y);
    glVertex2d(p2.x, p2.y);
    glVertex2d(p3.x, p3.y);
    glEnd();
}

} // namespace mech
