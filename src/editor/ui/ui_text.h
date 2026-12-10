#pragma once
#include "render/renderer.h"
#include "editor/ui/ui_types.h"
#include <string>

namespace mech {

// Immediate-mode bitmap font renderer (5x7, 1px gap). Draws in UI pixel space.
// The renderer must be in UI mode (ortho 0..width, 0..height) before calling.

void drawText(Renderer& r, double x, double y, double scale, const std::string& text, double cr, double cg, double cb,
              double ca = 1.0);

// Measure width in pixels at given scale (without drawing)
double measureText(const std::string& text, double scale);

// Fixed-point number text, e.g. formatFixed(1.5, 2) == "1.50".
std::string formatFixed(double v, int prec = 2);

// Text with leading/trailing whitespace removed.
std::string trimmed(const std::string& s);

// Helpers to draw UI primitives (in pixel space)
void drawUIRect(Renderer& r, double x, double y, double w, double h, double cr, double cg, double cb, double ca = 1.0);
void drawUIRectOutline(Renderer& r, double x, double y, double w, double h, double cr, double cg, double cb, double ca,
                       double thickness = 1.0);
void drawUILine(Renderer& r, double x1, double y1, double x2, double y2, double cr, double cg, double cb,
                double ca = 1.0, double thickness = 1.0);

// Same helpers taking a Color (and optionally a UIRect).
inline void drawText(Renderer& r, double x, double y, double scale, const std::string& text, const Color& c) {
    drawText(r, x, y, scale, text, c.r, c.g, c.b, c.a);
}
inline void drawUIRect(Renderer& r, double x, double y, double w, double h, const Color& c) {
    drawUIRect(r, x, y, w, h, c.r, c.g, c.b, c.a);
}
inline void drawUIRect(Renderer& r, const UIRect& rc, const Color& c) {
    drawUIRect(r, rc.x, rc.y, rc.w, rc.h, c);
}
inline void drawUIRectOutline(Renderer& r, double x, double y, double w, double h, const Color& c,
                              double thickness = 1.0) {
    drawUIRectOutline(r, x, y, w, h, c.r, c.g, c.b, c.a, thickness);
}
inline void drawUIRectOutline(Renderer& r, const UIRect& rc, const Color& c, double thickness = 1.0) {
    drawUIRectOutline(r, rc.x, rc.y, rc.w, rc.h, c, thickness);
}
inline void drawUILine(Renderer& r, double x1, double y1, double x2, double y2, const Color& c,
                       double thickness = 1.0) {
    drawUILine(r, x1, y1, x2, y2, c.r, c.g, c.b, c.a, thickness);
}

}  // namespace mech
