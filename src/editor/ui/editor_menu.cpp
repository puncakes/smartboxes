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
        {OpenMenu::Terrain,  "Terrain",  52},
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

double EditorMenu::separatorHeight(const LayoutMetrics& lm) const {
    return lm.hPct(8);
}

double EditorMenu::itemsHeight(const LayoutMetrics& lm, const std::vector<std::string>& items) const {
    double h = 0;
    for (auto& it : items) h += isSeparator(it) ? separatorHeight(lm) : rowHeight(lm);
    return h;
}

std::vector<std::string> EditorMenu::itemsForMenu(OpenMenu menu, bool simRunning) const {
    if (menu == OpenMenu::File) return {"New","Save As...","Save","Load...",kSeparator,"Quit"};
    if (menu == OpenMenu::Edit) return {"Undo [Ctrl+Z]","Redo [Ctrl+Y]",kSeparator,"Select [V]","Add Box [B]","Add Circle [C]","Add Joint [J]","Add Thruster [T]","Add Sensor [X]","Add Ray Sensor [Y]",
                                           "Add Capsule","Add Polygon","Add Piston","Add Wheel","Add Jump Pad","Add Terrain Scanner",kSeparator,"Delete"};
    if (menu == OpenMenu::Simulate) return {simRunning ? "Stop [Space]" : "Run [Space]","Reset [R]","Gravity Earth","Gravity Low","Fitness Function...",
                                               kSeparator,"Save Best Network...","Load Network...","Watch Loaded Network","Clear Loaded Network"};
    if (menu == OpenMenu::Terrain) return {"Flat","Hills","Stairs","Gaps","Rubble","Slope","Mixed",kSeparator,
                                              "New Seed","Harder (+0.1)","Easier (-0.1)",kSeparator,"Load Terrain...","Save Terrain As...",
                                              kSeparator,"Edit Terrain [Tab]","Add Obstacle","Add Finish Line"};
    if (menu == OpenMenu::View) return {"Home [H]","Zoom In","Zoom Out","Top View","Toggle Preview [P]","Preview Live/Replay [L]","Render Options..."};
    return {};
}

void EditorMenu::dispatch(Editor& editor, OpenMenu menu, int idx) const {
    if (menu == OpenMenu::File){
        if (idx==0){ editor.requestNew(); }
        else if (idx==1){ editor.showSaveDialog(); }
        else if (idx==2){ editor.saveDesignToCurrentFile(); }
        else if (idx==3){ editor.requestLoad(); }
        // idx 4: separator
        else if (idx==5){ editor.requestQuit(); }
    } else if (menu == OpenMenu::Edit){
        if (idx==0){ editor.undo(); }
        else if (idx==1){ editor.redo(); }
        // idx 2: separator
        else if (idx==3){ editor.setTool(Tool::Select); }
        else if (idx==4){ editor.setTool(Tool::AddBox); }
        else if (idx==5){ editor.setTool(Tool::AddCircle); }
        else if (idx==6){ editor.setTool(Tool::AddJoint); }
        else if (idx==7){ editor.setTool(Tool::AddThruster); }
        else if (idx==8){ editor.setTool(Tool::AddSensor); }
        else if (idx==9){ editor.setTool(Tool::AddRaySensor); }
        else if (idx==10){ editor.setTool(Tool::AddCapsule); }
        else if (idx==11){ editor.setTool(Tool::AddPolygon); }
        else if (idx==12){ editor.setTool(Tool::AddPiston); }
        else if (idx==13){ editor.setTool(Tool::AddWheel); }
        else if (idx==14){ editor.setTool(Tool::AddJumpPad); }
        else if (idx==15){ editor.setTool(Tool::AddScanner); }
        // idx 16: separator
        else if (idx==17){ editor.deleteSelected(); }
    } else if (menu == OpenMenu::Simulate){
        if (idx==0){ editor.toggleSimulation(); }
        else if (idx==1){ editor.resetSimulation(); }
        else if (idx==2){ editor.setGravity(Vec2(0,-9.81)); }
        else if (idx==3){ editor.setGravity(Vec2(0,-3.0)); }
        else if (idx==4){ editor.showFitnessEditor(); }
        // idx 5: separator
        else if (idx==6){ editor.showNetworkSaveDialog(); }
        else if (idx==7){ editor.showNetworkLoadDialog(); }
        else if (idx==8){ editor.watchNetwork(); }
        else if (idx==9){ editor.clearNetwork(); }
    } else if (menu == OpenMenu::Terrain){
        if (idx>=0 && idx<=6){ editor.setTerrainType((TerrainGenType)idx); }
        // idx 7: separator
        else if (idx==8){ editor.newTerrainSeed(); }
        else if (idx==9){ editor.adjustTerrainDifficulty(0.1); }
        else if (idx==10){ editor.adjustTerrainDifficulty(-0.1); }
        // idx 11: separator
        else if (idx==12){ editor.showTerrainLoadDialog(); }
        else if (idx==13){ editor.showTerrainSaveDialog(); }
        // idx 14: separator
        else if (idx==15){ editor.toggleTerrainEdit(); }
        else if (idx==16){ editor.addTerrainObstacle(); }
        else if (idx==17){ editor.addTerrainFinish(); }
    } else if (menu == OpenMenu::View){
        if (idx==0){ editor.resetCamera(); }
        else if (idx==1){ editor.zoomIn(); }
        else if (idx==2){ editor.zoomOut(); }
        else if (idx==3){ /* top view placeholder */ }
        else if (idx==4){ editor.togglePreview(); }
        else if (idx==5){ editor.cyclePreviewMode(); }
        else if (idx==6){ editor.showRenderOptions(); }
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
    double dropH = itemsHeight(lm, out.items);
    // dropdown X aligns under its tab
    UIRect tab = tabRect(lm, menu);
    double dropX = tab.x;
    double dropY = lm.winH - lm.topBarH() - dropH;
    out.bounds = UIRect{dropX, dropY, out.dropW, dropH};
    double top = dropY + dropH;
    for (auto& item : out.items) {
        double h = isSeparator(item) ? separatorHeight(lm) : out.rowH;
        top -= h;
        out.rows.push_back(UIRect{dropX, top, out.dropW, h});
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
    for (size_t i = 0; i < dd.rows.size(); ++i)
        if (dd.rows[i].contains(mx, uiY)) return isSeparator(dd.items[i]) ? kSeparatorHit : (int)i;
    return -1;
}

UIRect EditorMenu::tabRect(const LayoutMetrics& lm, OpenMenu menu) const {
    auto bar = buildBar(lm);
    for (auto& t : bar.tabs) if (t.menu == menu) return t.rect;
    return UIRect{};
}

UIRect EditorMenu::dropdownRect(OpenMenu menu, const LayoutMetrics& lm, int nItems) const {
    double dropW = dropdownWidth(lm);
    auto items = itemsForMenu(menu, false);
    double dropH = ((int)items.size() == nItems) ? itemsHeight(lm, items) : nItems * rowHeight(lm);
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
