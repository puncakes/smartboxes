#include "editor/ui/ui_menu_bar.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h" // for dispatch actions
#include <GLFW/glfw3.h>

namespace mech {

UIRect MenuBar::fileRect(const LayoutMetrics& l) const { return _menu.tabRect(l, OpenMenu::File); }
UIRect MenuBar::editRect(const LayoutMetrics& l) const { return _menu.tabRect(l, OpenMenu::Edit); }
UIRect MenuBar::simRect(const LayoutMetrics& l) const { return _menu.tabRect(l, OpenMenu::Simulate); }
UIRect MenuBar::viewRect(const LayoutMetrics& l) const { return _menu.tabRect(l, OpenMenu::View); }
UIRect MenuBar::dropdownRect(OpenMenu menu, const LayoutMetrics& l, int nItems) const { return _menu.dropdownRect(menu, l, nItems); }
std::vector<std::string> MenuBar::itemsForMenu(OpenMenu menu, bool simRunning) const { return _menu.itemsForMenu(menu, simRunning); }
void MenuBar::dispatch(Editor& editor, OpenMenu menu, int idx) { _menu.dispatch(editor, menu, idx); }

// Framework-only render: pulls all geometry from EditorMenu
void MenuBar::render(Renderer& renderer, const LayoutMetrics& layout, OpenMenu openMenu) {
    auto bar = _menu.buildBar(layout);
    for (auto& tab : bar.tabs) {
        bool active = (openMenu == tab.menu);
        double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
        double uiY = layout.winH - my;
        bool hov = tab.rect.contains(mx, uiY);
        double bgR=0.13,bgG=0.14,bgB=0.175;
        if (active) { bgR=0.22; bgG=0.23; bgB=0.30; }
        else if (hov){ bgR=0.175; bgG=0.185; bgB=0.23; }
        drawUIRect(renderer, tab.rect.x, tab.rect.y, tab.rect.w, tab.rect.h, bgR,bgG,bgB,1);
        if (active||hov) drawUIRectOutline(renderer, tab.rect.x, tab.rect.y, tab.rect.w, tab.rect.h, 0.28,0.29,0.34,1,1);
        double fs = layout.fontSmall();
        double tw = measureText(tab.label, fs);
        drawText(renderer, tab.rect.x + (tab.rect.w-tw)*0.5, bar.textY, fs, tab.label, 0.86,0.87,0.91,1);
    }
}

void MenuBar::renderDropdown(Renderer& renderer, const LayoutMetrics& layout, OpenMenu openMenu, bool simRunning) {
    if (openMenu == OpenMenu::None) return;
    auto dd = _menu.buildDropdown(layout, openMenu, simRunning);
    drawUIRect(renderer, dd.bounds.x, dd.bounds.y, dd.bounds.w, dd.bounds.h, 0.175,0.185,0.23,1.0);
    drawUIRectOutline(renderer, dd.bounds.x, dd.bounds.y, dd.bounds.w, dd.bounds.h, 0.27,0.28,0.33,1,1);
    for (size_t i=0;i<dd.items.size();++i){
        UIRect row = dd.rows[i];
        if (EditorMenu::isSeparator(dd.items[i])) {
            double ly = row.y + row.h*0.5;
            drawUILine(renderer, row.x+layout.wPct(6), ly, row.x+row.w-layout.wPct(6), ly, 0.30,0.31,0.37,1,1);
            continue;
        }
        double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
        double uiY = layout.winH - my;
        bool hov = row.contains(mx, uiY);
        if (hov) drawUIRect(renderer, row.x+layout.gapXS()*0.5, row.y+layout.gapXS()*0.5, row.w-layout.gapXS(), row.h-layout.gapXS(), 0.22,0.24,0.31,1);
        double fs = layout.fontSmall();
        drawText(renderer, row.x+layout.wPct(8), row.y + (row.h - 7*fs)*0.5, fs, dd.items[i], hov?1.0:0.88, hov?0.93:0.86, 0.90,1);
    }
}

bool MenuBar::handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout, OpenMenu& openMenu) {
    (void)mods;
    bool isPress = (action==GLFW_PRESS);
    double uiY = layout.winH - my;
    if (isPress && button==GLFW_MOUSE_BUTTON_LEFT && my < layout.topBarH()){
        OpenMenu hit = _menu.hitTestBar(layout, mx, uiY);
        if (hit != OpenMenu::None) {
            openMenu = (openMenu == hit ? OpenMenu::None : hit);
            return true;
        }
        openMenu = OpenMenu::None;
        return true;
    }
    if (openMenu!=OpenMenu::None && isPress && button==GLFW_MOUSE_BUTTON_LEFT){
        int idx = _menu.hitTestDropdown(layout, openMenu, editor.isSimRunning(), mx, uiY);
        if (idx >= 0) {
            _menu.dispatch(editor, openMenu, idx);
            openMenu = OpenMenu::None;
            return true;
        } else if (idx == EditorMenu::kSeparatorHit) {
            return true; // keep the menu open; separators aren't clickable
        } else {
            if (my < layout.topBarH() + 5) {
                openMenu = OpenMenu::None;
                return true;
            }
            openMenu = OpenMenu::None;
        }
    }
    return false;
}

} // namespace mech
