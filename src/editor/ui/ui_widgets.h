#pragma once
#include "editor/ui/ui_types.h"
#include "render/renderer.h"
#include <string>
#include <functional>
#include <GLFW/glfw3.h>

namespace mech {
namespace ui {

// Low-level immediate helpers; they do not own state, just draw using Renderer
// and return hover/pressed for the caller to act on.

inline bool pointInRect(double px, double py, const UIRect& r) {
    return r.contains(px, py);
}

// Draw a button – handles hover/pressed visual states internally by querying GLFW
bool drawButton(Renderer& renderer, const UIRect& r, const std::string& label,
                bool highlighted, double uiScale, int winH);

// Draw a toggle – same as button but with toggle visual
bool drawToggle(Renderer& renderer, const UIRect& r, const std::string& label,
                bool on, double uiScale, int winH);

// Draw a label
void drawLabel(Renderer& renderer, double x, double y, double scale,
               const std::string& text, double cr=0.9, double cg=0.9, double cb=0.9);

// Draw a text field value area; editBuffer is shown when active
bool drawTextField(Renderer& renderer, const UIRect& r,
                   const std::string& value, bool isActive,
                   const std::string& editBuffer,
                   double winW, double winH, double uiScale);

// Shorten text with a trailing "..." (fitText) or leading "..." (fitTextLeft,
// e.g. for paths) so it fits within maxW pixels at the given scale.
std::string fitText(const std::string& s, double scale, double maxW);
std::string fitTextLeft(const std::string& s, double scale, double maxW);

// Generic rect/outline/line wrappers that keep UI code concise
void fillRect(Renderer& r, const UIRect& rc, double cr,double cg,double cb,double ca=1.0);
void outlineRect(Renderer& r, const UIRect& rc, double cr,double cg,double cb,double ca=1.0, double thickness=1.0);

} // namespace ui
} // namespace mech
