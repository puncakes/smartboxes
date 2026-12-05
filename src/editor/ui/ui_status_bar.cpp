#include "editor/ui/ui_status_bar.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h"
#include <sstream>
#include <iomanip>

namespace mech {

void StatusBar::render(Renderer& renderer, const LayoutMetrics& layout, Editor& editor) {
    double px=layout.wPct(10);
    double y=layout.hPct(6);
    std::string mode;
    if (editor.isSimRunning()) mode = "SIMULATING";
    else {
        Tool t = editor.getTool();
        if (t==Tool::Select) mode="SELECT";
        else if (t==Tool::AddBox) mode="ADD BOX";
        else if (t==Tool::AddCircle) mode="ADD CIRCLE";
        else if (t==Tool::AddJoint) {
            int jfb=editor.getJointFirstBody();
            mode="ADD JOINT [step "+std::to_string(jfb==-1?1:2)+"/2]";
        } else mode="ADD THRUSTER";
    }
    ui::drawLabel(renderer, px, y, layout.scaledText(1.4), "Mode: " + mode, 0.75,0.76,0.82);
    px += layout.wPct(160);
    Vec2 wp = editor.getLastWorldPos();
    std::ostringstream oss;
    oss<<std::fixed<<std::setprecision(2)<<"World: ("<<wp.x<<","<<wp.y<<")";
    ui::drawLabel(renderer, px, y, layout.scaledText(1.35), oss.str(), 0.55,0.56,0.62);
    px += layout.wPct(150);
    SelType st = editor.getSelType();
    int sid = editor.getSelId();
    if (st!=SelType::None && st!=SelType::MultiPart){
        std::string selStr;
        if (st==SelType::Part) selStr="Selected Part #"+std::to_string(sid);
        else if (st==SelType::Joint) selStr="Selected Joint #"+std::to_string(sid);
        else selStr="Selected Thruster #"+std::to_string(sid);
        ui::drawLabel(renderer, px, y, layout.scaledText(1.35), selStr, 0.95,0.92,0.55);
    } else if (st==SelType::MultiPart){
        ui::drawLabel(renderer, px, y, layout.scaledText(1.35), "Multi-select "+std::to_string(editor.getMultiSelectedIds().size())+" parts", 0.95,0.92,0.55);
    } else {
        ui::drawLabel(renderer, px, y, layout.scaledText(1.35), "No selection", 0.55,0.56,0.62);
    }
    std::string fpsStr = std::to_string((int)(1.0/0.016))+" FPS";
    double tw=measureText(fpsStr,layout.scaledText(1.3));
    ui::drawLabel(renderer, layout.winW - layout.rightPanelW() - tw - 12, y, layout.scaledText(1.3), fpsStr, 0.45,0.46,0.52);
}

} // namespace mech
