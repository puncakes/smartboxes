#pragma once

#include "mech_math.h"
#include <vector>
#include <GLFW/glfw3.h>
#if defined(__APPLE__)
#include <OpenGL/gl.h>
#else
#include <GL/gl.h>
#endif

namespace mech {

struct TerrainDesign;

class Renderer {
public:
    Renderer() = default;
    ~Renderer();

    bool init(int width, int height, const char* title);
    void shutdown();

    void beginFrame();
    // Like beginFrame() but centred on (centerX, centerY) with the given half-height.
    void beginFrameCentered(double centerX, double centerY, double halfH);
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

    // Outline versions of drawBox / drawCircle (line loop, thickness in pixels)
    void drawBoxOutline(const Vec2& position, double angle, double w, double h,
                        double r, double g, double b, double a = 1.0, double thickness = 1.0);
    void drawCircleOutline(const Vec2& position, double radius,
                           double r, double g, double b, double a = 1.0, double thickness = 1.0);

    // Convex polygon from part-local vertices, placed at position/angle.
    void drawPolygon(const Vec2& position, double angle, const std::vector<Vec2>& localVerts,
                     double r, double g, double b, double a = 1.0);
    void drawPolygonOutline(const Vec2& position, double angle, const std::vector<Vec2>& localVerts,
                            double r, double g, double b, double a = 1.0, double thickness = 1.0);
    // Capsule along the local x axis: `length` includes the caps, `diameter` is its thickness.
    void drawCapsule(const Vec2& position, double angle, double length, double diameter,
                     double r, double g, double b, double a = 1.0);
    void drawCapsuleOutline(const Vec2& position, double angle, double length, double diameter,
                            double r, double g, double b, double a = 1.0, double thickness = 1.0);

    // Connected line strip whose alpha fades linearly from aStart to aEnd
    void drawPolyline(const std::vector<Vec2>& pts, double r, double g, double b,
                      double aStart, double aEnd, double thickness = 1.0);

    // Draw a small thruster flame (scale multiplies its length/width)
    void drawThruster(const Vec2& position, const Vec2& direction, double force,
                      double scale = 1.0, double alpha = 0.6);

    // Draw measurement ticks on top of the ground so motion is readable.
    // groundTopY is the world Y of the top face of the ground, fromX/toX is
    // the world X range to cover.
    void drawGroundMarkers(double groundTopY, double fromX, double toX, double alpha = 1.0);
    // Same, following the terrain surface (no ticks over gaps).
    void drawGroundMarkers(const TerrainDesign& terrain, double fromX, double toX, double alpha = 1.0);

    // Filled terrain (surfaces down to viewBottom, obstacles) plus spawn/finish
    // markers. Colour is the fill; the surface edge is drawn lighter.
    void drawTerrain(const TerrainDesign& terrain, double viewBottom,
                     double r, double g, double b, double alpha = 1.0);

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
    void drawMarkerTick(double x, double groundY, int xi, double alpha);

    GLFWwindow* _window = nullptr;
    int _width = 0, _height = 0;

    // Current main-window orthographic projection (stored so sub-viewports can
    // restore it).
    double _projLeft = 0.0, _projRight = 0.0;
    double _projBottom = 0.0, _projTop = 0.0;
};

} // namespace mech
