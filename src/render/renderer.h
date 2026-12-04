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

    // Draw measurement ticks on top of the ground so motion is readable.
    // groundTopY is the world Y of the top face of the ground, fromX/toX is
    // the world X range to cover.
    void drawGroundMarkers(double groundTopY, double fromX, double toX);

    GLFWwindow* window() const { return _window; }

    int width() const { return _width; }
    int height() const { return _height; }
    void setSize(int w, int h) { _width = w; _height = h; }

    // Push a sub-viewport (e.g. for a zoomed follow-camera corner). Clips drawing
    // to the given pixel rect and sets up an orthographic projection for it.
    void pushSubViewport(int x, int y, int w, int h,
                         double left, double right, double bottom, double top);
    // Restore the full-framebuffer viewport and the main projection.
    void popSubViewport();

    // UI overlay helpers (pixel coordinates, origin bottom-left)
    void pushUI();
    void popUI();

    // Custom world projection (for editor camera)
    void beginFrameWithCamera(double left, double right, double bottom, double top);
    void setProjection(double left, double right, double bottom, double top);

private:
    GLFWwindow* _window = nullptr;
    int _width = 0, _height = 0;

    // Current main-window orthographic projection (stored so sub-viewports can
    // restore it).
    double _projLeft = 0.0, _projRight = 0.0;
    double _projBottom = 0.0, _projTop = 0.0;
};

} // namespace mech
