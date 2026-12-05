#include "editor/ui/ui_menu_bar.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h" // for dispatch actions
#include <GLFW/glfw3.h>

namespace mech {

UIRect MenuBar::fileRect(const LayoutMetrics& l) const {
    double x=l.wPct(8);
    return UIRect{x, l.topBarY0(), l.wPct(40), l.topBarH()-l.hPct(4)};
}
UIRect MenuBar::editRect(const LayoutMetrics& l) const {
    double x=l.wPct(8)+l.wPct(46);
    return UIRect{x, l.topBarY0(), l.wPct(40), l.topBarH()-l.hPct(4)};
}
UIRect MenuBar::simRect(const LayoutMetrics& l) const {
    double x=l.wPct(8)+l.wPct(46)+l.wPct(46);
    return UIRect{x, l.topBarY0(), l.wPct(65), l.topBarH()-l.hPct(4)};
}
UIRect MenuBar::viewRect(const LayoutMetrics& l) const {
    double x=l.wPct(8)+l.wPct(46)+l.wPct(46)+l.wPct(71);
    return UIRect{x, l.topBarY0(), l.wPct(40), l.topBarH()-l.hPct(4)};
}

UIRect MenuBar::dropdownRect(OpenMenu menu, const LayoutMetrics& l, int nItems) const {
    double dropX=0;
    if (menu==OpenMenu::File) dropX=l.wPct(8);
    else if (menu==OpenMenu::Edit) dropX=l.wPct(54);
    else if (menu==OpenMenu::Simulate) dropX=l.wPct(100);
    else if (menu==OpenMenu::View) dropX=l.wPct(171);
    double dropW = l.wPct(160);
    double dropH = nItems * l.hPct(19);
    double dropY = l.winH - l.topBarH() - dropH;
    return UIRect{dropX, dropY, dropW, dropH};
}

std::vector<std::string> MenuBar::itemsForMenu(OpenMenu menu, bool simRunning) const {
    if (menu==OpenMenu::File) return {"New","Save...","Load...","Save (quick)","Load (quick)"};
    if (menu==OpenMenu::Edit) return {"Select [V]","Add Box [B]","Add Circle [C]","Add Joint [J]","Add Thruster [T]","Add Sensor [X]","Delete"};
    if (menu==OpenMenu::Simulate) return {simRunning?"Stop [Space]":"Run [Space]","Reset [R]","Gravity Earth","Gravity Low"};
    if (menu==OpenMenu::View) return {"Home [H]","Zoom In","Zoom Out","Top View"};
    return {};
}

void MenuBar::dispatch(Editor& editor, OpenMenu menu, int idx) {
    if (menu==OpenMenu::File){
        if (idx==0){ editor.newDesign(); }
        else if (idx==1){ editor.showSaveDialog(); }
        else if (idx==2){ editor.showLoadDialog(); }
        else if (idx==3){ editor.saveDesignQuick(); }
        else if (idx==4){ editor.loadDesignQuick(); }
    } else if (menu==OpenMenu::Edit){
        if (idx==0){ editor.setTool(Tool::Select); }
        else if (idx==1){ editor.setTool(Tool::AddBox); }
        else if (idx==2){ editor.setTool(Tool::AddCircle); }
        else if (idx==3){ editor.setTool(Tool::AddJoint); }
        else if (idx==4){ editor.setTool(Tool::AddThruster); }
        else if (idx==5){ editor.setTool(Tool::AddSensor); }
        else if (idx==6){ editor.deleteSelected(); }
    } else if (menu==OpenMenu::Simulate){
        if (idx==0){ editor.toggleSimulation(); }
        else if (idx==1){ editor.resetSimulation(); }
        else if (idx==2){ editor.setGravity(Vec2(0,-9.81)); }
        else if (idx==3){ editor.setGravity(Vec2(0,-3.0)); }
    } else if (menu==OpenMenu::View){
        if (idx==0){ editor.resetCamera(); }
        else if (idx==1){ editor.zoomIn(); }
        else if (idx==2){ editor.zoomOut(); }
        else if (idx==3){ /* top view placeholder */ }
    }
}

void MenuBar::render(Renderer& renderer, const LayoutMetrics& layout, OpenMenu openMenu) {
    double x=layout.wPct(8);
    double y = layout.winH - layout.topBarH() + (layout.topBarH() - 7*layout.fontSmall())*0.5;
    auto drawItem=[&](const std::string& label, OpenMenu menu, double w){
        bool active = (openMenu==menu);
        double cx = x;
        UIRect r{cx, layout.winH - layout.topBarH() + layout.gapXS()*0.5, w, layout.topBarH()-layout.gapXS()};
        double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
        double uiY=layout.winH - my;
        bool hov = r.contains(mx, uiY);
        double bgR=0.13,bgG=0.14,bgB=0.175;
        if (active) { bgR=0.22; bgG=0.23; bgB=0.30; }
        else if (hov){ bgR=0.175; bgG=0.185; bgB=0.23; }
        drawUIRect(renderer, r.x,r.y,r.w,r.h, bgR,bgG,bgB,1);
        if (active||hov) drawUIRectOutline(renderer, r.x,r.y,r.w,r.h, 0.28,0.29,0.34,1,1);
        double fs = layout.fontSmall();
        double tw=measureText(label,fs);
        drawText(renderer, r.x + (r.w-tw)*0.5, y, fs, label, 0.86,0.87,0.91,1);
        x+=w+layout.gapS();
    };
    drawItem("File", OpenMenu::File, layout.wPct(38));
    drawItem("Edit", OpenMenu::Edit, layout.wPct(38));
    drawItem("Simulate", OpenMenu::Simulate, layout.wPct(62));
    drawItem("View", OpenMenu::View, layout.wPct(38));

    std::string title;
    if (layout.winW) {} // avoid unused
    // title will be drawn by StatusBar / Editor overlay? Keep here to show mode
    // Query editor for sim state requires editor pointer; we keep simplified static title
    // Instead, Editor will overlay title via separate call or we keep this placeholder and update via manager
    // For now we don't know sim state here without editor; so Dropdown render will handle simRunning, top bar title is drawn by manager using editor getter
}

void MenuBar::renderDropdown(Renderer& renderer, const LayoutMetrics& layout, OpenMenu openMenu, bool simRunning) {
    if (openMenu==OpenMenu::None) return;
    auto items = itemsForMenu(openMenu, simRunning);
    double rowH = layout.hPct(19);
    double dropW = layout.wPct(165);
    double dropH = items.size()*rowH;
    double dropX=0;
    if (openMenu==OpenMenu::File) dropX = layout.wPct(8);
    else if (openMenu==OpenMenu::Edit) dropX = layout.wPct(54);
    else if (openMenu==OpenMenu::Simulate) dropX = layout.wPct(100);
    else if (openMenu==OpenMenu::View) dropX = layout.wPct(171);
    double dropY = layout.winH - layout.topBarH() - dropH;
    drawUIRect(renderer, dropX, dropY, dropW, dropH, 0.175,0.185,0.23,1.0);
    drawUIRectOutline(renderer, dropX, dropY, dropW, dropH, 0.27,0.28,0.33,1,1);
    for (size_t i=0;i<items.size();++i){
        double iy = dropY + dropH - (i+1)*rowH;
        double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
        double uiY=layout.winH - my;
        UIRect row{dropX, iy, dropW, rowH};
        bool hov = row.contains(mx, uiY);
        if (hov) drawUIRect(renderer, dropX+layout.gapXS()*0.5, iy+layout.gapXS()*0.5, dropW-layout.gapXS(), rowH-layout.gapXS(), 0.22,0.24,0.31,1);
        double fs = layout.fontSmall();
        drawText(renderer, dropX+layout.wPct(8), iy + (rowH - 7*fs)*0.5, fs, items[i], hov?1.0:0.88, hov?0.93:0.86, 0.90,1);
    }
}

bool MenuBar::handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout, OpenMenu& openMenu) {
    (void)mods;
    bool isPress = (action==GLFW_PRESS);
    double uiY = layout.winH - my;

    // Menu bar clicks
    if (isPress && button==GLFW_MOUSE_BUTTON_LEFT && my < layout.topBarH()){
        if (fileRect(layout).contains(mx,uiY)){ openMenu = (openMenu==OpenMenu::File? OpenMenu::None : OpenMenu::File); return true; }
        if (editRect(layout).contains(mx,uiY)){ openMenu = (openMenu==OpenMenu::Edit? OpenMenu::None : OpenMenu::Edit); return true; }
        if (simRect(layout).contains(mx,uiY)){ openMenu = (openMenu==OpenMenu::Simulate? OpenMenu::None : OpenMenu::Simulate); return true; }
        if (viewRect(layout).contains(mx,uiY)){ openMenu = (openMenu==OpenMenu::View? OpenMenu::None : OpenMenu::View); return true; }
        openMenu = OpenMenu::None;
        // allow fallthrough? If clicked menu bar empty space, consume
        return true;
    }

    // Dropdown handling
    if (openMenu!=OpenMenu::None && isPress && button==GLFW_MOUSE_BUTTON_LEFT){
        auto items = itemsForMenu(openMenu, editor.isSimRunning());
        int nItems=(int)items.size();
        UIRect drop = dropdownRect(openMenu, layout, nItems);
        if (drop.contains(mx,uiY)){
            int idx = (int)((drop.y + drop.h - uiY) / layout.hPct(19));
            if (idx<0) idx=0; if (idx>=nItems) idx=nItems-1;
            dispatch(editor, openMenu, idx);
            openMenu=OpenMenu::None;
            return true;
        } else {
            // click outside closes but may propagate to other UI
            if (my < layout.topBarH() + 5) { // near top bar, just close
                openMenu=OpenMenu::None;
                return true;
            }
            openMenu=OpenMenu::None;
            // continue to other handlers (don't return yet) – let caller test other UI
        }
    }
    return false;
}

} // namespace mech
