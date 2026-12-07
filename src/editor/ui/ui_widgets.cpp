#include "editor/ui/ui_widgets.h"
#include "editor/ui_text.h"
#include <GLFW/glfw3.h>
#include <algorithm>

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

void drawLabel(Renderer& renderer, double x, double y, double scale,
               const std::string& text, double cr, double cg, double cb) {
    drawText(renderer, x,y,scale,text,cr,cg,cb,1.0);
}

namespace {
bool g_wantIBeam = false;
GLFWcursor* g_ibeam = nullptr;
GLFWcursor* g_current = nullptr;
} // namespace

void beginFrameCursor() { g_wantIBeam = false; }

void endFrameCursor(GLFWwindow* window) {
    if (!window) return;
    if (g_wantIBeam && !g_ibeam) g_ibeam = glfwCreateStandardCursor(GLFW_IBEAM_CURSOR);
    GLFWcursor* want = g_wantIBeam ? g_ibeam : nullptr;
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
    if (hover || (isActive && edit->dragging)) g_wantIBeam = true;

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

} // namespace ui
} // namespace mech
