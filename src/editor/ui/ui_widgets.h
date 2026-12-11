#pragma once
#include "editor/ui/ui_types.h"
#include "editor/ui/text_edit.h"
#include "render/renderer.h"
#include <string>
#include <vector>
#include <functional>
#include <GLFW/glfw3.h>

namespace mech {
namespace ui {

// Mouse position in UI space (x right, y up from the window bottom).
struct MousePos {
    double x, y;
};
inline MousePos mousePos(const Renderer& renderer, double winH) {
    double mx, my;
    glfwGetCursorPos(renderer.window(), &mx, &my);
    return {mx, winH - my};
}

// Low-level immediate helpers; they do not own state, just draw using Renderer
// and return hover/pressed for the caller to act on.

// Draw a button – handles hover/pressed visual states internally by querying GLFW
bool drawButton(Renderer& renderer, const UIRect& r, const std::string& label, bool highlighted, double uiScale,
                int winH);

// Draw a toggle – same as button but with toggle visual
bool drawToggle(Renderer& renderer, const UIRect& r, const std::string& label, bool on, double uiScale, int winH);

// Checkbox: a small box (ticked when checked) followed by the label. Returns hover.
bool drawCheckbox(Renderer& renderer, const UIRect& r, const std::string& label, bool checked, double uiScale,
                  int winH);

// Horizontal slider: track with filled portion and knob; valueText (if any) is
// drawn right of the track inside r. `active` = currently being dragged.
// Returns hover. sliderTrack() gives the draggable part of r.
bool drawSlider(Renderer& renderer, const UIRect& r, double value, double minV, double maxV,
                const std::string& valueText, bool active, double uiScale, int winH);
UIRect sliderTrack(const UIRect& r, double uiScale);
// Value under mouse x for a slider occupying r (clamped to [minV,maxV]).
double sliderValueAt(const UIRect& r, double mx, double minV, double maxV, double uiScale);

// Draw a label
void drawLabel(Renderer& renderer, double x, double y, double scale, const std::string& text,
               const Color& color = Color{0.9, 0.9, 0.9});

// Draw a text field. When `edit` is non-null and active, its text, caret and
// selection are shown (and mouse drag-selection is tracked); otherwise `value`
// is shown, or `placeholder` when value is empty. Returns hover.
bool drawTextField(Renderer& renderer, const UIRect& r, const std::string& value, TextEdit* edit, double winH,
                   double uiScale, const std::string& placeholder = "");

// Per-frame mouse cursor: drawTextField requests an I-beam while hovered;
// endFrameCursor applies it (or the default arrow) once per frame.
void beginFrameCursor();
// Request a GLFW standard cursor shape (e.g. GLFW_HAND_CURSOR) for this frame.
void requestCursor(int shape);
void endFrameCursor(GLFWwindow* window);

// Shorten text with a trailing "..." (fitText) or leading "..." (fitTextLeft,
// e.g. for paths) so it fits within maxW pixels at the given scale.
std::string fitText(const std::string& s, double scale, double maxW);
// Hover delay for tooltips: call update() each frame with the key under the
// mouse ("" = nothing); ready() is true once it has stayed there long enough.
struct TooltipTimer {
    std::string key;
    double start = 0.0;
    void update(const std::string& k, double now) {
        if (k != key) {
            key = k;
            start = now;
        }
    }
    bool ready(double now, double delay = 0.4) const { return !key.empty() && now - start > delay; }
};
// Word-wrapped help box placed next to the cursor (mx, uiY), kept inside the window.
void drawTooltip(Renderer& renderer, double mx, double uiY, double winW, double winH, const std::string& text,
                 double fontScale, double uiScale);
std::string fitTextLeft(const std::string& s, double scale, double maxW);
// Five-pointed star centred at c (UI px): filled when earned, an outline otherwise.
void drawStar(Renderer& renderer, Vec2 c, double radius, bool earned, const Color& color);
// Text broken into lines no wider than maxW at `scale` (at spaces; "\n" forces a break).
std::vector<std::string> wrapText(const std::string& text, double scale, double maxW);

}  // namespace ui
}  // namespace mech
