#include "editor/ui/ui_toolbar.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h"
#include <GLFW/glfw3.h>

namespace mech {

Toolbar::Layout Toolbar::buildLayout(const LayoutMetrics& layout, bool isSimRunning) {
    Layout out;
    double x = layout.wPct(8);
    double y0 = layout.winH - layout.topBarH() - layout.toolBarH() + layout.hPct(3);
    double h = layout.toolBarH() - layout.hPct(8);
    auto addBtn = [&](const std::string& label, double wPct, int id){
        double w = layout.wPct(wPct);
        UIRect r{x, y0, w, h};
        out.buttons.push_back(ButtonSpec{label, wPct, r, id});
        x += w + layout.wPct(6);
    };
    addBtn("Select", 54, 0);
    addBtn("Box", 42, 1);
    addBtn("Circle", 52, 2);
    addBtn("Joint", 46, 3);
    addBtn("Thruster", 66, 4);
    addBtn("Sensor", 54, 5);
    addBtn("Delete", 54, 6);
    x += layout.wPct(4);
    out.dividers.push_back(UIRect{x, layout.winH - layout.topBarH() - layout.toolBarH() + layout.hPct(4), 1, layout.toolBarH()-layout.hPct(8)});
    x += layout.wPct(8);
    addBtn("Save", 42, 7);
    addBtn("Load", 42, 8);
    x += layout.wPct(4);
    out.dividers.push_back(UIRect{x, layout.winH - layout.topBarH() - layout.toolBarH() + layout.hPct(4), 1, layout.toolBarH()-layout.hPct(8)});
    x += layout.wPct(8);
    addBtn(isSimRunning?"Stop":"Run", 56, 9);
    if (isSimRunning) {
        double w = layout.wPct(50);
        UIRect rr{x, y0, w, h};
        out.resetRect = rr;
        out.hasReset = true;
        x += w + layout.wPct(6);
    }
    return out;
}

void Toolbar::render(Renderer& renderer, const LayoutMetrics& layout, Tool currentTool, bool isSimRunning, int jointFirstBody) {
    auto lyt = buildLayout(layout, isSimRunning);
    double y = layout.winH - layout.topBarH() - layout.toolBarH() + layout.hPct(7);
    for (auto& b : lyt.buttons) {
        bool active = false;
        if (b.id==0) active = (currentTool==Tool::Select && !isSimRunning);
        else if (b.id==1) active = (currentTool==Tool::AddBox);
        else if (b.id==2) active = (currentTool==Tool::AddCircle);
        else if (b.id==3) active = (currentTool==Tool::AddJoint);
        else if (b.id==4) active = (currentTool==Tool::AddThruster);
        else if (b.id==5) active = (currentTool==Tool::AddSensor);
        else if (b.id==9) active = isSimRunning;
        ui::drawButton(renderer, b.rect, b.label, active, layout.uiScale, layout.winH);
    }
    for (auto& d : lyt.dividers) {
        drawUILine(renderer, d.x, d.y, d.x, d.y + d.h, 0.28,0.29,0.33,1,1);
    }
    if (lyt.hasReset) ui::drawButton(renderer, lyt.resetRect, "Reset", false, layout.uiScale, layout.winH);
    double xEnd = lyt.buttons.empty() ? layout.wPct(8) : lyt.buttons.back().rect.x + lyt.buttons.back().rect.w + layout.wPct(10);
    if (lyt.hasReset) xEnd = lyt.resetRect.x + lyt.resetRect.w + layout.wPct(10);
    std::string hint;
    if (isSimRunning) hint="Simulation running... Press SPACE to stop";
    else if (currentTool==Tool::Select) hint="Select: click to pick | drag to move | handles resize/rotate (Shift: snap)";
    else if (currentTool==Tool::AddBox) hint="Add Box: click canvas to place";
    else if (currentTool==Tool::AddCircle) hint="Add Circle: click canvas to place";
    else if (currentTool==Tool::AddJoint) hint= jointFirstBody==-1 ? "Add Joint: click first body" : "Add Joint: click second body";
    else if (currentTool==Tool::AddThruster) hint="Add Thruster: click a body where thruster attaches";
    else if (currentTool==Tool::AddSensor) hint="Add Sensor: click a body where sensor attaches";
    drawText(renderer, xEnd, y+layout.hPct(1), layout.scaledText(1.45), hint, 0.62,0.64,0.70,1);
}

bool Toolbar::handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout, Tool& currentTool) {
    (void)mods; (void)currentTool;
    if (my < layout.topBarH() || my >= layout.topBarH()+layout.toolBarH()) return false;
    if (button!=GLFW_MOUSE_BUTTON_LEFT || action!=GLFW_PRESS) return false;
    double uiY = layout.winH - my;
    auto lyt = buildLayout(layout, editor.isSimRunning());
    for (auto& b : lyt.buttons) {
        if (b.rect.contains(mx, uiY)) {
            if (b.id==0) editor.setTool(Tool::Select);
            else if (b.id==1) editor.setTool(Tool::AddBox);
            else if (b.id==2) editor.setTool(Tool::AddCircle);
            else if (b.id==3) editor.setTool(Tool::AddJoint);
            else if (b.id==4) editor.setTool(Tool::AddThruster);
            else if (b.id==5) editor.setTool(Tool::AddSensor);
            else if (b.id==6) editor.deleteSelected();
            else if (b.id==7) editor.showSaveDialog();
            else if (b.id==8) editor.requestLoad();
            else if (b.id==9) editor.toggleSimulation();
            return true;
        }
    }
    if (lyt.hasReset && lyt.resetRect.contains(mx, uiY)) { editor.resetSimulation(); return true; }
    return true;
}

} // namespace mech
