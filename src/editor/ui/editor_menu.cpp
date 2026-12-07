#include "editor/ui/editor_menu.h"
#include "editor/editor.h"
#include <GLFW/glfw3.h>

namespace mech {

EditorMenu::EditorMenu() {
    _menus = {
        {OpenMenu::File,     "File",     38},
        {OpenMenu::Edit,     "Edit",     38},
        {OpenMenu::Simulate, "Simulate", 62},
        {OpenMenu::View,     "View",     38},
    };
}

const EditorMenu::MenuDef* EditorMenu::findDef(OpenMenu m) const {
    for (auto& d : _menus) if (d.id == m) return &d;
    return nullptr;
}

double EditorMenu::dropdownWidth(const LayoutMetrics& lm) const {
    return lm.wPct(160);
}

double EditorMenu::rowHeight(const LayoutMetrics& lm) const {
    return lm.hPct(19);
}

std::vector<std::string> EditorMenu::itemsForMenu(OpenMenu menu, bool simRunning) const {
    if (menu == OpenMenu::File) return {"New","Save...","Load...","Save (quick)","Load (quick)"};
    if (menu == OpenMenu::Edit) return {"Select [V]","Add Box [B]","Add Circle [C]","Add Joint [J]","Add Thruster [T]","Add Sensor [X]","Delete"};
    if (menu == OpenMenu::Simulate) return {simRunning ? "Stop [Space]" : "Run [Space]","Reset [R]","Gravity Earth","Gravity Low","Fitness Function..."};
    if (menu == OpenMenu::View) return {"Home [H]","Zoom In","Zoom Out","Top View","Toggle Preview [P]","Preview Live/Replay [L]"};
    return {};
}

void EditorMenu::dispatch(Editor& editor, OpenMenu menu, int idx) const {
    if (menu == OpenMenu::File){
        if (idx==0){ editor.newDesign(); }
        else if (idx==1){ editor.showSaveDialog(); }
        else if (idx==2){ editor.showLoadDialog(); }
        else if (idx==3){ editor.saveDesignQuick(); }
        else if (idx==4){ editor.loadDesignQuick(); }
    } else if (menu == OpenMenu::Edit){
        if (idx==0){ editor.setTool(Tool::Select); }
        else if (idx==1){ editor.setTool(Tool::AddBox); }
        else if (idx==2){ editor.setTool(Tool::AddCircle); }
        else if (idx==3){ editor.setTool(Tool::AddJoint); }
        else if (idx==4){ editor.setTool(Tool::AddThruster); }
        else if (idx==5){ editor.setTool(Tool::AddSensor); }
        else if (idx==6){ editor.deleteSelected(); }
    } else if (menu == OpenMenu::Simulate){
        if (idx==0){ editor.toggleSimulation(); }
        else if (idx==1){ editor.resetSimulation(); }
        else if (idx==2){ editor.setGravity(Vec2(0,-9.81)); }
        else if (idx==3){ editor.setGravity(Vec2(0,-3.0)); }
        else if (idx==4){ editor.showFitnessEditor(); }
    } else if (menu == OpenMenu::View){
        if (idx==0){ editor.resetCamera(); }
        else if (idx==1){ editor.zoomIn(); }
        else if (idx==2){ editor.zoomOut(); }
        else if (idx==3){ /* top view placeholder */ }
        else if (idx==4){ editor.togglePreview(); }
        else if (idx==5){ editor.cyclePreviewMode(); }
    }
}

EditorMenu::BarLayout EditorMenu::buildBar(const LayoutMetrics& lm) const {
    BarLayout out;
    out.textY = lm.winH - lm.topBarH() + (lm.topBarH() - 7*lm.fontSmall())*0.5;
    double x = lm.wPct(8);
    for (auto& def : _menus) {
        double w = lm.wPct(def.widthPct);
        UIRect r{x, lm.winH - lm.topBarH() + lm.gapXS()*0.5, w, lm.topBarH() - lm.gapXS()};
        out.tabs.push_back({def.id, def.label, r});
        x += w + lm.gapS();
    }
    return out;
}

EditorMenu::DropdownLayout EditorMenu::buildDropdown(const LayoutMetrics& lm, OpenMenu menu, bool simRunning) const {
    DropdownLayout out;
    if (menu == OpenMenu::None) return out;
    out.items = itemsForMenu(menu, simRunning);
    out.rowH = rowHeight(lm);
    out.dropW = dropdownWidth(lm);
    double dropH = out.items.size() * out.rowH;
    // dropdown X aligns under its tab
    UIRect tab = tabRect(lm, menu);
    double dropX = tab.x;
    double dropY = lm.winH - lm.topBarH() - dropH;
    out.bounds = UIRect{dropX, dropY, out.dropW, dropH};
    for (size_t i = 0; i < out.items.size(); ++i) {
        double iy = dropY + dropH - (i+1)*out.rowH;
        out.rows.push_back(UIRect{dropX, iy, out.dropW, out.rowH});
    }
    return out;
}

OpenMenu EditorMenu::hitTestBar(const LayoutMetrics& lm, double mx, double uiY) const {
    auto bar = buildBar(lm);
    for (auto& t : bar.tabs) if (t.rect.contains(mx, uiY)) return t.menu;
    return OpenMenu::None;
}

int EditorMenu::hitTestDropdown(const LayoutMetrics& lm, OpenMenu menu, bool simRunning, double mx, double uiY) const {
    auto dd = buildDropdown(lm, menu, simRunning);
    if (dd.items.empty()) return -1;
    if (!dd.bounds.contains(mx, uiY)) return -1;
    int idx = (int)((dd.bounds.y + dd.bounds.h - uiY) / dd.rowH);
    if (idx < 0) idx = 0;
    if (idx >= (int)dd.items.size()) idx = (int)dd.items.size() - 1;
    return idx;
}

UIRect EditorMenu::tabRect(const LayoutMetrics& lm, OpenMenu menu) const {
    auto bar = buildBar(lm);
    for (auto& t : bar.tabs) if (t.menu == menu) return t.rect;
    return UIRect{};
}

UIRect EditorMenu::dropdownRect(OpenMenu menu, const LayoutMetrics& lm, int nItems) const {
    double rowH = rowHeight(lm);
    double dropW = dropdownWidth(lm);
    double dropH = nItems * rowH;
    double dropX = 0;
    // Use tab position for X to stay consistent with buildDropdown
    UIRect tab = tabRect(lm, menu);
    dropX = tab.x;
    // Fallback for unknown menu (should not happen) keep old mapping
    if (dropX == 0 && menu != OpenMenu::File) {
        if (menu==OpenMenu::File) dropX=lm.wPct(8);
        else if (menu==OpenMenu::Edit) dropX=lm.wPct(54);
        else if (menu==OpenMenu::Simulate) dropX=lm.wPct(100);
        else if (menu==OpenMenu::View) dropX=lm.wPct(171);
    }
    double dropY = lm.winH - lm.topBarH() - dropH;
    return UIRect{dropX, dropY, dropW, dropH};
}

} // namespace mech
