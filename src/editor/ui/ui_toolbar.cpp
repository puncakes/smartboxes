#include "editor/ui/ui_toolbar.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h"
#include <GLFW/glfw3.h>

namespace mech {

void Toolbar::render(Renderer& renderer, const LayoutMetrics& layout, Tool currentTool, bool isSimRunning, int jointFirstBody) {
    double x=layout.wPct(8);
    double y = layout.winH - layout.topBarH() - layout.toolBarH() + layout.hPct(7);
    auto tbBtn=[&](const std::string& label, double w, bool active){
        UIRect r{x, layout.winH - layout.topBarH() - layout.toolBarH() +layout.hPct(3), w, layout.toolBarH()-layout.hPct(8)};
        ui::drawButton(renderer,r,label,active, layout.uiScale, layout.winH);
        x+=w+layout.wPct(6);
    };
    tbBtn("Select", layout.wPct(54), currentTool==Tool::Select && !isSimRunning);
    tbBtn("Box", layout.wPct(42), currentTool==Tool::AddBox);
    tbBtn("Circle", layout.wPct(52), currentTool==Tool::AddCircle);
    tbBtn("Joint", layout.wPct(46), currentTool==Tool::AddJoint);
    tbBtn("Thruster", layout.wPct(66), currentTool==Tool::AddThruster);
    tbBtn("Sensor", layout.wPct(54), currentTool==Tool::AddSensor);
    tbBtn("Delete", layout.wPct(54), false);
    x+=layout.wPct(4);
    drawUILine(renderer, x, layout.winH - layout.topBarH() - layout.toolBarH() +layout.hPct(4), x, layout.winH - layout.topBarH() -layout.hPct(4), 0.28,0.29,0.33,1,1);
    x+=layout.wPct(8);
    tbBtn("Save", layout.wPct(42), false);
    tbBtn("Load", layout.wPct(42), false);
    x+=layout.wPct(4);
    drawUILine(renderer, x, layout.winH - layout.topBarH() - layout.toolBarH() +layout.hPct(4), x, layout.winH - layout.topBarH() -layout.hPct(4), 0.28,0.29,0.33,1,1);
    x+=layout.wPct(8);
    tbBtn(isSimRunning?"Stop":"Run", layout.wPct(56), isSimRunning);
    if (isSimRunning){
        UIRect rr{x, layout.winH - layout.topBarH() - layout.toolBarH() +layout.hPct(3), layout.wPct(50), layout.toolBarH()-layout.hPct(8)};
        ui::drawButton(renderer, rr, "Reset", false, layout.uiScale, layout.winH);
        x+=layout.wPct(50)+layout.wPct(6);
    }
    std::string hint;
    if (isSimRunning) hint="Simulation running... Press SPACE to stop";
    else if (currentTool==Tool::Select) hint="Select: click part/joint/thruster | drag to move";
    else if (currentTool==Tool::AddBox) hint="Add Box: click canvas to place";
    else if (currentTool==Tool::AddCircle) hint="Add Circle: click canvas to place";
    else if (currentTool==Tool::AddJoint) hint= jointFirstBody==-1 ? "Add Joint: click first body" : "Add Joint: click second body";
    else if (currentTool==Tool::AddThruster) hint="Add Thruster: click a body where thruster attaches";
    else if (currentTool==Tool::AddSensor) hint="Add Sensor: click a body where sensor attaches";
    drawText(renderer, x+layout.wPct(10), y+layout.hPct(1), layout.scaledText(1.45), hint, 0.62,0.64,0.70,1);
}

bool Toolbar::handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout, Tool& currentTool) {
    (void)mods; (void)currentTool;
    if (my < layout.topBarH() || my >= layout.topBarH()+layout.toolBarH()) return false;
    if (button!=GLFW_MOUSE_BUTTON_LEFT || action!=GLFW_PRESS) return false;
    double uiY = layout.winH - my;
    // Need precise x tracking to match render
    double rx=layout.wPct(8);
    UIRect selectR{rx, layout.toolBarY0()+layout.hPct(2), layout.wPct(55), layout.toolBarH()-layout.hPct(6)}; rx+=layout.wPct(60);
    UIRect boxR{rx, layout.toolBarY0()+layout.hPct(2), layout.wPct(55), layout.toolBarH()-layout.hPct(6)}; rx+=layout.wPct(60);
    UIRect circleR{rx, layout.toolBarY0()+layout.hPct(2), layout.wPct(55), layout.toolBarH()-layout.hPct(6)}; rx+=layout.wPct(60);
    UIRect jointR{rx, layout.toolBarY0()+layout.hPct(2), layout.wPct(55), layout.toolBarH()-layout.hPct(6)}; rx+=layout.wPct(60);
    UIRect thrusterR{rx, layout.toolBarY0()+layout.hPct(2), layout.wPct(68), layout.toolBarH()-layout.hPct(6)}; rx+=layout.wPct(73);
    UIRect sensorR{rx, layout.toolBarY0()+layout.hPct(2), layout.wPct(68), layout.toolBarH()-layout.hPct(6)}; rx+=layout.wPct(73);
    UIRect delR{rx, layout.toolBarY0()+layout.hPct(2), layout.wPct(55), layout.toolBarH()-layout.hPct(6)}; rx+=layout.wPct(60);
    rx+=layout.wPct(4); rx+=layout.wPct(8);
    UIRect saveR{rx, layout.toolBarY0()+layout.hPct(2), layout.wPct(45), layout.toolBarH()-layout.hPct(6)}; rx+=layout.wPct(50);
    UIRect loadR{rx, layout.toolBarY0()+layout.hPct(2), layout.wPct(45), layout.toolBarH()-layout.hPct(6)}; rx+=layout.wPct(50);
    rx+=layout.wPct(4); rx+=layout.wPct(8);
    UIRect runR{rx, layout.toolBarY0()+layout.hPct(2), layout.wPct(70), layout.toolBarH()-layout.hPct(6)};

    if (selectR.contains(mx, uiY)) { editor.setTool(Tool::Select); return true; }
    if (boxR.contains(mx, uiY)) { editor.setTool(Tool::AddBox); return true; }
    if (circleR.contains(mx, uiY)) { editor.setTool(Tool::AddCircle); return true; }
    if (jointR.contains(mx, uiY)) { editor.setTool(Tool::AddJoint); return true; }
    if (thrusterR.contains(mx, uiY)) { editor.setTool(Tool::AddThruster); return true; }
    if (sensorR.contains(mx, uiY)) { editor.setTool(Tool::AddSensor); return true; }
    if (delR.contains(mx, uiY)) { editor.deleteSelected(); return true; }
    if (saveR.contains(mx, uiY)) { editor.showSaveDialog(); return true; }
    if (loadR.contains(mx, uiY)) { editor.showLoadDialog(); return true; }
    if (runR.contains(mx, uiY)) { editor.toggleSimulation(); return true; }

    // click in toolbar empty space still consumes (don't pass to canvas)
    return true;
}

} // namespace mech
