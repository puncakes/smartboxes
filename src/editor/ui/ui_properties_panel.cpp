#include "editor/ui/ui_properties_panel.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h"
#include "editor/robot_design.h"
#include <sstream>
#include <iomanip>
#include <GLFW/glfw3.h>

namespace mech {

void PropertiesPanel::render(Renderer& renderer, const LayoutMetrics& layout, Editor& editor) {
    double px = layout.rightPanelX0();
    // Title and line already in layout statics, but we need to draw panel-specific simRunning vs normal
    if (editor.isSimRunning()) {
        // Replicate original simRunning rendering (still uses direct draws)
        double pyTop = layout.toolBarY0();
        double curY = pyTop - layout.gapXL();
        drawText(renderer, px+layout.wPct(10), curY, layout.fontTitle(), "Properties", 0.95,0.96,0.98,1);
        curY -= layout.gapXS();
        drawUILine(renderer, px+layout.wPct(10), curY, px+layout.rightPanelW()-layout.wPct(10), curY, 0.24,0.25,0.30,1,1);
        curY -= layout.gapL();
        auto* runner = editor.getSimRunner();
        if (runner && runner->isPopulationMode()){
            std::string stratName = runner->strategy() ? runner->strategy()->name() : "NEAT";
            drawText(renderer, px+layout.wPct(10), curY, layout.fontMedium(), stratName + " Gen "+std::to_string(runner->generation()), 0.65,0.85,0.55,1);
            curY -= layout.gapL();
            double bestFit = 0;
            if (runner->strategy()) bestFit = runner->strategy()->bestFitness();
            else if (runner->ga().bestGenome()) bestFit = runner->ga().bestGenome()->fitness;
            drawText(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Best: "+std::to_string(bestFit).substr(0,6), 0.85,0.85,0.9,1);
            curY -= layout.gapL();
            auto* sp = editor.getSimParams();
            int pop = sp? sp->population : 0;
            drawText(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Pop: "+std::to_string(pop)+" Time:"+std::to_string(runner->genTime()).substr(0,4), 0.7,0.7,0.75,1);
        } else {
            drawText(renderer, px+layout.wPct(10), curY, layout.fontMedium(), "Simulation running", 0.65,0.85,0.55,1);
            curY -= layout.gapL();
            double fit = 0; if (runner && runner->singleRobot()) fit = runner->singleRobot()->fitness();
            drawText(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Fitness: " + std::to_string(fit).substr(0,6), 0.85,0.85,0.9,1);
            curY -= layout.gapL();
            double tt = runner? runner->totalTime():0;
            drawText(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Time: " + std::to_string(tt).substr(0,5) + " s", 0.7,0.7,0.75,1);
        }
        curY -= layout.gapXL();
        drawText(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Controls: W/Space thrust", 0.6,0.62,0.68,1);
        curY -= layout.gapM();
        drawText(renderer, px+layout.wPct(10), curY, layout.fontBody(), "R=reset  Space=stop", 0.6,0.62,0.68,1);
        curY -= layout.gapL();
        auto* design = editor.getDesign();
        std::ostringstream oss;
        oss<<"Parts: "<<(design?design->parts.size():0)<<"  Joints: "<<(design?design->joints.size():0)<<"  Thrusters: "<<(design?design->thrusters.size():0);
        drawText(renderer, px+layout.wPct(10), curY, layout.fontSmall(), oss.str(), 0.55,0.56,0.62,1);
        return;
    }

    // Build single source layout for all interactive geometry
    auto lyt = PropertiesLayout::build(layout, editor);

    // Draw headers (background + text)
    for (auto& h : lyt.headers) {
        drawUIRect(renderer, h.bgRect.x, h.bgRect.y, h.bgRect.w, h.bgRect.h, 0.19,0.20,0.27,1);
        ui::drawLabel(renderer, h.textX, h.textY, layout.fontMedium(), h.text, 0.9,0.92,0.98);
    }
    // Draw static texts (labels, section titles, values)
    for (auto& s : lyt.statics) {
        double sc = s.fontScale != 0 ? s.fontScale : layout.fontBody();
        // Map fontScale already set
        ui::drawLabel(renderer, s.x, s.y, sc, s.text, s.r, s.g, s.b);
    }
    // Draw lines
    for (auto& ln : lyt.lines) {
        drawUILine(renderer, ln.x0, ln.y0, ln.x1, ln.y1, ln.r, ln.g, ln.b, ln.a, 1);
    }

    // Draw fields
    for (auto& f : lyt.fields) {
        bool active = editor.isEditingField() && editor.getEditFieldName()==f.name && editor.getEditPartId()==f.partId;
        ui::drawTextField(renderer, f.rect, f.value, active ? editor.fieldEdit() : nullptr, layout.winH, layout.uiScale);
        // Special hint for multiMass
        if (f.name=="multiMass") {
            drawText(renderer, px+layout.wPct(100)+layout.wPct(4), f.labelY+layout.hPct(2), layout.fontTiny(), "(set all)", 0.5,0.51,0.55,1);
        }
    }

    // Draw list rows
    for (auto& r : lyt.rows) {
        double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
        double uiY = layout.winH - my;
        bool sel = false;
        if (r.type==SelType::Part && editor.getSelType()==SelType::Part && editor.getSelId()==r.id) sel=true;
        else if (r.type==SelType::Joint && editor.getSelType()==SelType::Joint && editor.getSelId()==r.id) sel=true;
        else if (r.type==SelType::Thruster && editor.getSelType()==SelType::Thruster && editor.getSelId()==r.id) sel=true;
        else if (r.type==SelType::Sensor && editor.getSelType()==SelType::Sensor && editor.getSelId()==r.id) sel=true;
        bool hov = r.rect.contains(mx, uiY) || sel;
        if (hov) drawUIRect(renderer, r.rect.x, r.rect.y, r.rect.w, r.rect.h, sel?0.28:0.20, sel?0.35:0.21, sel?0.45:0.28,1);
        std::string label = r.displayLabel;
        // For parts, also draw icon
        if (r.type==SelType::Part) {
            auto* p = editor.getDesign()? editor.getDesign()->findPart(r.id) : nullptr;
            if (p) drawUIRect(renderer, r.rect.x+layout.wPct(2), r.rect.y+layout.hPct(3), layout.wPct(8), layout.hPct(8), p->shape==DesignPart::Box?0.4:0.8, 0.6,0.7,1);
            drawText(renderer, r.rect.x+layout.wPct(14), r.rect.y+layout.hPct(4), layout.fontBody(), label, hov?0.95:0.78,0.78,0.80,1);
        } else {
            drawText(renderer, r.rect.x+layout.wPct(4), r.rect.y+layout.hPct(4), layout.fontSmall(), label, hov?0.95:0.78,0.78,0.80,1);
            if (r.type==SelType::Sensor) {
                drawUIRect(renderer, r.rect.x+layout.wPct(2), r.rect.y+layout.hPct(3), layout.wPct(8), layout.hPct(8), 0.9,0.7,0.3,1);
                drawText(renderer, r.rect.x+layout.wPct(14), r.rect.y+layout.hPct(4), layout.fontBody(), label, hov?0.95:0.78,0.78,0.80,1);
            }
        }
    }

    // Draw buttons
    for (auto& b : lyt.buttons) {
        bool highlighted = false;
        if (b.id=="modeToggle") {
            auto* sp = editor.getSimParams();
            highlighted = sp? sp->useEvolution : false;
        } else if (b.id=="jointMotorToggle") {
            auto* j = editor.getDesign()? editor.getDesign()->findJoint(editor.getSelId()) : nullptr;
            highlighted = j ? j->motorEnabled : false;
        } else if (b.id=="strategyToggle") {
            auto* sp = editor.getSimParams();
            highlighted = sp && sp->strategy == EvoStrategyType::OpenAI_ES;
        } else if (b.id=="elitismToggle") {
            auto* sp = editor.getSimParams();
            highlighted = sp ? sp->elitism : false;
        } else if (b.id=="esMirroredToggle") {
            auto* sp = editor.getSimParams();
            highlighted = sp ? sp->esMirrored : false;
        } else if (b.id=="esAdamToggle") {
            auto* sp = editor.getSimParams();
            highlighted = sp ? sp->esUseAdam : false;
        } else if (b.id=="esRankNormToggle") {
            auto* sp = editor.getSimParams();
            highlighted = sp ? sp->esRankNorm : false;
        }
        ui::drawButton(renderer, b.rect, b.label, highlighted, layout.uiScale, layout.winH);
    }

    // Bottom tip
    drawUILine(renderer, px+layout.wPct(8), layout.hPct(52), px+layout.rightPanelW()-layout.wPct(8), layout.hPct(52), 0.20,0.21,0.27,1,1);
    ui::drawLabel(renderer, px+layout.wPct(10), layout.hPct(38), layout.fontTiny(), "Tip: drag parts in canvas", 0.45,0.46,0.52);
    ui::drawLabel(renderer, px+layout.wPct(10), layout.hPct(26), layout.fontTiny(), "Scroll to zoom, right-drag to pan", 0.45,0.46,0.52);
}

bool PropertiesPanel::handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout){
    if (button!=GLFW_MOUSE_BUTTON_LEFT || action!=GLFW_PRESS) return false;
    if (editor.isSimRunning()) return false;
    double uiY = layout.winH - my;
    double px = layout.rightPanelX0();
    if (mx < px) return false;

    auto lyt = PropertiesLayout::build(layout, editor);

    for (auto& f : lyt.fields) {
        if (f.rect.contains(mx, uiY)) {
            bool alreadyActive = editor.isEditingField() && editor.getEditFieldName()==f.name && editor.getEditPartId()==f.partId;
            if (!alreadyActive) editor.beginEditField(f.name, f.value, f.partId, false);
            editor.fieldEdit()->mouseDown(f.rect, mx, layout.fontSmall(), alreadyActive && (mods & GLFW_MOD_SHIFT));
            return true;
        }
    }
    for (auto& r : lyt.rows) {
        if (r.rect.contains(mx, uiY)) {
            editor.select(r.type, r.id);
            return true;
        }
    }
    for (auto& b : lyt.buttons) {
        if (b.rect.contains(mx, uiY)) {
            if (b.id=="modeToggle") {
                editor.getSimParams()->useEvolution = !editor.getSimParams()->useEvolution;
                return true;
            } else if (b.id=="strategyToggle") {
                auto* sp = editor.getSimParams();
                if (sp) sp->strategy = (sp->strategy == EvoStrategyType::NEAT ? EvoStrategyType::OpenAI_ES : EvoStrategyType::NEAT);
                return true;
            } else if (b.id=="elitismToggle") {
                auto* sp = editor.getSimParams();
                if (sp) sp->elitism = !sp->elitism;
                return true;
            } else if (b.id=="esMirroredToggle") {
                auto* sp = editor.getSimParams();
                if (sp) sp->esMirrored = !sp->esMirrored;
                return true;
            } else if (b.id=="esAdamToggle") {
                auto* sp = editor.getSimParams();
                if (sp) sp->esUseAdam = !sp->esUseAdam;
                return true;
            } else if (b.id=="esRankNormToggle") {
                auto* sp = editor.getSimParams();
                if (sp) sp->esRankNorm = !sp->esRankNorm;
                return true;
            } else if (b.id=="toggleShape") {
                editor.togglePartShape(editor.getSelId());
                return true;
            } else if (b.id=="jointMotorToggle") {
                auto* j = editor.getDesign()? editor.getDesign()->findJoint(editor.getSelId()) : nullptr;
                if (j) j->motorEnabled = !j->motorEnabled;
                return true;
            } else if (b.id.rfind("delete",0)==0) {
                editor.deleteSelected();
                return true;
            }
        }
    }
    // Click in right panel but not on interactive element still consumes
    return true;
}

} // namespace mech
