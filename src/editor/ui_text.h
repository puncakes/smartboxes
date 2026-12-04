#pragma once
#include "render/renderer.h"
#include <string>

namespace mech {

// Immediate-mode bitmap font renderer (5x7, 1px gap). Draws in UI pixel space.
// The renderer must be in UI mode (ortho 0..width, 0..height) before calling.

void drawText(Renderer& r, double x, double y, double scale, const std::string& text,
              double cr, double cg, double cb, double ca=1.0);

// Measure width in pixels at given scale (without drawing)
double measureText(const std::string& text, double scale);

// Helpers to draw UI primitives (in pixel space)
void drawUIRect(Renderer& r, double x, double y, double w, double h,
                double cr,double cg,double cb,double ca=1.0);
void drawUIRectOutline(Renderer& r, double x, double y, double w, double h,
                       double cr,double cg,double cb,double ca, double thickness=1.0);
void drawUILine(Renderer& r, double x1,double y1,double x2,double y2,
                double cr,double cg,double cb,double ca=1.0, double thickness=1.0);

} // namespace mech
