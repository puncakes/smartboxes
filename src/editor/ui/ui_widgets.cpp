#include <map>
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <vector>

namespace mech {
namespace ui {

bool drawButton(Renderer& renderer, const UIRect& r, const std::string& label,
                bool highlighted, double uiScale, int winH) {
    double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
    double uiY = winH - my;
    bool hover = pointInRect(mx, uiY, r);
    bool down = hover && (glfwGetMouseButton(renderer.window(), GLFW_MOUSE_BUTTON_LEFT)==GLFW_PRESS);

    double bgR=Theme::BtnBgR, bgG=Theme::BtnBgG, bgB=Theme::BtnBgB, bgA=1.0;
    if (highlighted) { bgR=Theme::BtnActiveR; bgG=Theme::BtnActiveG; bgB=Theme::BtnActiveB; }
    else if (down) { bgR=0.14; bgG=0.14; bgB=0.20; }
    else if (hover) { bgR=Theme::BtnHoverR; bgG=Theme::BtnHoverG; bgB=Theme::BtnHoverB; }

    drawUIRect(renderer, r.x, r.y, r.w, r.h, bgR,bgG,bgB,bgA);
    drawUIRectOutline(renderer, r.x, r.y, r.w, r.h, Theme::BtnBorderR,Theme::BtnBorderG,Theme::BtnBorderB,1.0,1.0);

    double ts = Style::FontBody * uiScale;
    double tw = measureText(label, ts);
    double tx = r.x + (r.w - tw)*0.5;
    double ty = r.y + (r.h - 7*ts)*0.5;
    drawText(renderer, tx, ty, ts, label, 0.92,0.92,0.95,1.0);
    return hover;
}

bool drawToggle(Renderer& renderer, const UIRect& r, const std::string& label,
                bool on, double uiScale, int winH) {
    return drawButton(renderer, r, label, on, uiScale, winH);
}

bool drawCheckbox(Renderer& renderer, const UIRect& r, const std::string& label,
                  bool checked, double uiScale, int winH) {
    double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
    bool hover = pointInRect(mx, winH - my, r);
    double box = std::min(r.h - 2.0, 12.0 * uiScale);
    double bx = r.x + 2.0, by = r.y + (r.h - box) * 0.5;
    if (hover) drawUIRect(renderer, r.x, r.y, r.w, r.h, 0.17,0.18,0.23,1.0);
    if (checked) drawUIRect(renderer, bx, by, box, box, Theme::BtnActiveR,Theme::BtnActiveG,Theme::BtnActiveB,1.0);
    else drawUIRect(renderer, bx, by, box, box, Theme::FieldBgR,Theme::FieldBgG,Theme::FieldBgB,1.0);
    drawUIRectOutline(renderer, bx, by, box, box, Theme::BtnBorderR,Theme::BtnBorderG,Theme::BtnBorderB,1.0,1.0);
    if (checked) {
        // tick mark
        drawUILine(renderer, bx + box*0.22, by + box*0.52, bx + box*0.42, by + box*0.28, 0.95,0.97,0.95,1.0, 2.0);
        drawUILine(renderer, bx + box*0.42, by + box*0.28, bx + box*0.80, by + box*0.76, 0.95,0.97,0.95,1.0, 2.0);
    }
    double ts = Style::FontSmall * uiScale;
    drawText(renderer, bx + box + 6.0, r.y + (r.h - 7*ts)*0.5, ts,
             fitText(label, ts, r.w - box - 10.0), checked ? 0.90 : 0.68, checked ? 0.92 : 0.69, checked ? 0.95 : 0.74, 1.0);
    return hover;
}

namespace {
double sliderTextW(const UIRect& r, double uiScale) {
    return std::min(r.w * 0.35, 38.0 * uiScale);
}
} // namespace

UIRect sliderTrack(const UIRect& r, double uiScale) {
    double tw = sliderTextW(r, uiScale);
    double knob = std::max(4.0, r.h * 0.35);
    return UIRect{ r.x + knob, r.y, std::max(1.0, r.w - tw - 2*knob), r.h };
}

double sliderValueAt(const UIRect& r, double mx, double minV, double maxV, double uiScale) {
    UIRect t = sliderTrack(r, uiScale);
    double f = std::clamp((mx - t.x) / t.w, 0.0, 1.0);
    return minV + (maxV - minV) * f;
}

bool drawSlider(Renderer& renderer, const UIRect& r, double value, double minV, double maxV,
                const std::string& valueText, bool active, double uiScale, int winH) {
    double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
    bool hover = pointInRect(mx, winH - my, r);
    UIRect t = sliderTrack(r, uiScale);
    double f = (maxV > minV) ? std::clamp((value - minV) / (maxV - minV), 0.0, 1.0) : 0.0;
    double cy = t.y + t.h * 0.5;
    double trackH = std::max(3.0, r.h * 0.22);
    drawUIRect(renderer, t.x, cy - trackH*0.5, t.w, trackH, Theme::FieldBgR,Theme::FieldBgG,Theme::FieldBgB,1.0);
    drawUIRectOutline(renderer, t.x, cy - trackH*0.5, t.w, trackH, Theme::FieldBorderR,Theme::FieldBorderG,Theme::FieldBorderB,1.0,1.0);
    drawUIRect(renderer, t.x, cy - trackH*0.5, t.w * f, trackH, 0.30,0.52,0.80,1.0);
    double knob = std::max(4.0, r.h * 0.35);
    double kx = t.x + t.w * f;
    double kr = (active || hover) ? 0.95 : 0.80;
    drawUIRect(renderer, kx - knob, cy - knob, knob*2, knob*2, kr, kr, kr + 0.03, 1.0);
    drawUIRectOutline(renderer, kx - knob, cy - knob, knob*2, knob*2, 0.25,0.27,0.33,1.0,1.0);
    if (!valueText.empty()) {
        double ts = Style::FontTiny * uiScale;
        double tw = measureText(valueText, ts);
        drawText(renderer, r.x + r.w - tw, r.y + (r.h - 7*ts)*0.5, ts, valueText, 0.78,0.80,0.86,1.0);
    }
    return hover;
}

void drawLabel(Renderer& renderer, double x, double y, double scale,
               const std::string& text, double cr, double cg, double cb) {
    drawText(renderer, x,y,scale,text,cr,cg,cb,1.0);
}

namespace {
int g_want = 0;                          // GLFW standard cursor shape, 0 = arrow
std::map<int, GLFWcursor*> g_cursors;    // created lazily, kept for the app lifetime
GLFWcursor* g_current = nullptr;
} // namespace

void beginFrameCursor() { g_want = 0; }
void requestCursor(int shape) { g_want = shape; }

void endFrameCursor(GLFWwindow* window) {
    if (!window) return;
    GLFWcursor* want = nullptr;
    if (g_want) {
        auto it = g_cursors.find(g_want);
        if (it == g_cursors.end()) it = g_cursors.emplace(g_want, glfwCreateStandardCursor(g_want)).first;
        want = it->second;   // may be null if the platform lacks the shape -> arrow
    }
    if (want != g_current) { glfwSetCursor(window, want); g_current = want; }
}

bool drawTextField(Renderer& renderer, const UIRect& r,
                   const std::string& value, TextEdit* edit,
                   double winH, double uiScale,
                   const std::string& placeholder) {
    double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
    double uiY = winH - my;
    bool hover = pointInRect(mx, uiY, r);
    bool isActive = edit && edit->active;
    if (hover || (isActive && edit->dragging)) g_want = GLFW_IBEAM_CURSOR;

    double bgR=Theme::FieldBgR,bgG=Theme::FieldBgG,bgB=Theme::FieldBgB;
    double borderR=Theme::FieldBorderR,borderG=Theme::FieldBorderG,borderB=Theme::FieldBorderB;
    if (isActive){ bgR=Theme::FieldActiveR; bgG=Theme::FieldActiveG; bgB=Theme::FieldActiveB; borderR=Theme::FieldActiveBorderR; borderG=Theme::FieldActiveBorderG; borderB=Theme::FieldActiveBorderB; }
    else if (hover){ bgR=0.14; bgG=0.15; bgB=0.18; }
    if (isActive && edit->invalid){ borderR=0.90; borderG=0.35; borderB=0.32; }
    drawUIRect(renderer, r.x,r.y,r.w,r.h, bgR,bgG,bgB,1.0);
    drawUIRectOutline(renderer, r.x,r.y,r.w,r.h, borderR,borderG,borderB,1.0,1.0);

    double scale = Style::FontSmall * uiScale;
    double cw = TextEdit::charW(scale);
    double tx = TextEdit::textX(r);
    double ty = r.y + (r.h - 7*scale)*0.5;
    int maxChars = std::max(1, (int)((r.w - 10) / cw));

    if (!isActive) {
        std::string disp = value;
        bool ph = disp.empty() && !placeholder.empty();
        if (ph) disp = placeholder;
        if ((int)disp.size() > maxChars) disp.erase(0, disp.size() - maxChars);
        double c = ph ? 0.45 : 0.9;
        drawText(renderer, tx, ty, scale, disp, c, c + 0.02, c + 0.05, 1.0);
        return hover;
    }

    TextEdit& e = *edit;
    // Drag selection is tracked here (immediate mode) while the button is held.
    if (e.dragging) {
        if (glfwGetMouseButton(renderer.window(), GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
            // Auto-scroll when dragging past the edges.
            if (mx < tx && e.viewStart > 0) e.viewStart--;
            else if (mx > r.x + r.w && e.viewStart + maxChars < (int)e.text.size()) e.viewStart++;
            e.cursor = e.indexAtX(r, mx, scale);
        } else {
            e.dragging = false;
        }
    }
    // Keep the caret visible.
    int n = (int)e.text.size();
    if (e.cursor < e.viewStart) e.viewStart = e.cursor;
    if (e.cursor > e.viewStart + maxChars) e.viewStart = e.cursor - maxChars;
    e.viewStart = std::clamp(e.viewStart, 0, std::max(0, n - maxChars));
    if (e.cursor < e.viewStart) e.viewStart = e.cursor;

    int visEnd = std::min(n, e.viewStart + maxChars);
    if (e.hasSelection()) {
        int s0 = std::max(e.selStart(), e.viewStart), s1 = std::min(e.selEnd(), visEnd);
        if (s1 > s0)
            drawUIRect(renderer, tx + (s0 - e.viewStart) * cw - 1, r.y + 2, (s1 - s0) * cw, r.h - 4, 0.24,0.38,0.62,1.0);
    }
    drawText(renderer, tx, ty, scale, e.text.substr(e.viewStart, visEnd - e.viewStart), 0.9,0.92,0.95,1.0);

    double now = glfwGetTime();
    bool caretOn = (now - e.lastInputTime) < 0.5 || ((int)((now - e.lastInputTime) * 2) % 2 == 0);
    if (caretOn) {
        double cx = tx + (e.cursor - e.viewStart) * cw - 1;
        drawUIRect(renderer, cx, r.y + 3, std::max(1.0, uiScale), r.h - 6, 0.85,0.90,1.0,1.0);
    }
    return hover;
}

std::string fitText(const std::string& s, double scale, double maxW) {
    if (measureText(s, scale) <= maxW) return s;
    std::string t = s;
    while (t.size() > 1 && measureText(t + "...", scale) > maxW) t.pop_back();
    return t + "...";
}

std::string fitTextLeft(const std::string& s, double scale, double maxW) {
    if (measureText(s, scale) <= maxW) return s;
    std::string t = s;
    while (t.size() > 1 && measureText("..." + t, scale) > maxW) t.erase(0, 1);
    return "..." + t;
}

void fillRect(Renderer& r, const UIRect& rc, double cr,double cg,double cb,double ca) {
    drawUIRect(r, rc.x, rc.y, rc.w, rc.h, cr,cg,cb,ca);
}
void outlineRect(Renderer& r, const UIRect& rc, double cr,double cg,double cb,double ca, double thickness) {
    drawUIRectOutline(r, rc.x, rc.y, rc.w, rc.h, cr,cg,cb,ca,thickness);
}

void drawTooltip(Renderer& renderer, double mx, double uiY, double winW, double winH,
                 const std::string& text, double fs, double uiScale) {
    if (text.empty()) return;
    const double maxW = 260.0 * uiScale, pad = 6.0 * uiScale, lineH = 10.0 * fs;
    // Greedy word wrap.
    std::vector<std::string> lines;
    std::string line, word;
    auto flushWord = [&]() {
        if (word.empty()) return;
        const std::string cand = line.empty() ? word : line + " " + word;
        if (!line.empty() && measureText(cand, fs) > maxW) { lines.push_back(line); line = word; }
        else line = cand;
        word.clear();
    };
    for (char c : text) { if (c == ' ') flushWord(); else word += c; }
    flushWord();
    if (!line.empty()) lines.push_back(line);
    double w = 0;
    for (auto& l : lines) w = std::max(w, measureText(l, fs));
    const double boxW = w + 2 * pad, boxH = lines.size() * lineH + 2 * pad - 3.0 * fs;
    // Left of the cursor (the properties panel is on the right edge), below it.
    double x = mx - boxW - 14.0 * uiScale;
    if (x < 4) x = std::min(mx + 14.0 * uiScale, winW - boxW - 4);
    double top = uiY - 12.0 * uiScale;
    if (top - boxH < 4) top = boxH + 4;
    if (top > winH - 4) top = winH - 4;
    const double y0 = top - boxH;
    drawUIRect(renderer, x, y0, boxW, boxH, 0.07, 0.08, 0.10, 0.96);
    drawUIRectOutline(renderer, x, y0, boxW, boxH, 0.45, 0.75, 0.95, 0.9, 1);
    for (size_t i = 0; i < lines.size(); ++i)
        drawText(renderer, x + pad, top - pad - (i + 1) * lineH + 3.0 * fs, fs, lines[i], 0.9, 0.92, 0.96, 1);
}

} // namespace ui
} // namespace mech
