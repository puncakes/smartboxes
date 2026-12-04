#pragma once

#include "mech_math.h"
#include <GLFW/glfw3.h>
#if defined(__APPLE__)
#include <OpenGL/gl.h>
#else
#include <GL/gl.h>
#endif

namespace mech {

class Renderer {
public:
    Renderer() = default;
    ~Renderer();

    bool init(int width, int height, const char* title);
    void shutdown();

    void beginFrame();
    void endFrame();

    // Draw a filled box centered at position, size (w,h), angle in radians
    void drawBox(const Vec2& position, double angle, double w, double h,
                 double r, double g, double b, double a = 1.0);

    // Draw a circle
    void drawCircle(const Vec2& position, double radius,
                    double r, double g, double b, double a = 1.0);

    // Draw a line segment
    void drawLine(const Vec2& p1, const Vec2& p2,
                  double r, double g, double b, double a = 1.0, double thickness = 1.0);

    // Draw a small thruster flame
    void drawThruster(const Vec2& position, const Vec2& direction, double force);

    GLFWwindow* window() const { return _window; }

    int width() const { return _width; }
    int height() const { return _height; }

private:
    GLFWwindow* _window = nullptr;
    int _width = 0, _height = 0;
};

} // namespace mech
