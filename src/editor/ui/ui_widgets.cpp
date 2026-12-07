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

bool drawTextField(Renderer& renderer, const UIRect& r,
                   const std::string& value, bool isActive,
                   const std::string& editBuffer,
                   double winW, double winH, double uiScale) {
    (void)winW; (void)uiScale;
    double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
    double uiY = winH - my;
    bool hover = pointInRect(mx, uiY, r);
    double bgR=Theme::FieldBgR,bgG=Theme::FieldBgG,bgB=Theme::FieldBgB;
    double borderR=Theme::FieldBorderR,borderG=Theme::FieldBorderG,borderB=Theme::FieldBorderB;
    if (isActive){ bgR=Theme::FieldActiveR; bgG=Theme::FieldActiveG; bgB=Theme::FieldActiveB; borderR=Theme::FieldActiveBorderR; borderG=Theme::FieldActiveBorderG; borderB=Theme::FieldActiveBorderB; }
    else if (hover){ bgR=0.14; bgG=0.15; bgB=0.18; }
    drawUIRect(renderer, r.x,r.y,r.w,r.h, bgR,bgG,bgB,1.0);
    drawUIRectOutline(renderer, r.x,r.y,r.w,r.h, borderR,borderG,borderB,1.0,1.0);
    std::string disp = isActive ? editBuffer : value;
    if (isActive && ((int)(glfwGetTime()*2)%2==0)) disp += "|";
    double scale = Style::FontSmall * uiScale;
    double maxW = r.w - 8;
    double tw = measureText(disp, scale);
    if (tw > maxW){
        while (disp.size()>1 && measureText(disp,scale)>maxW) disp.erase(0,1);
    }
    drawText(renderer, r.x+6, r.y + (r.h - 7*scale)*0.5, scale, disp, 0.9,0.92,0.95,1.0);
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
