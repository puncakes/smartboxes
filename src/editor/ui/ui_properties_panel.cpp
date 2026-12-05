#include "editor/ui/ui_properties_panel.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h"
#include "editor/robot_design.h"
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <GLFW/glfw3.h>

namespace mech {

// Utility to format doubles
static std::string fmt(double v, int prec=2){
    std::ostringstream oss; oss<<std::fixed<<std::setprecision(prec)<<v;
    return oss.str();
}

void PropertiesPanel::render(Renderer& renderer, const LayoutMetrics& layout, Editor& editor) {
    double px = layout.rightPanelX0();
    double pyTop = layout.toolBarY0();
    double curY = pyTop - layout.gapXL();

    drawText(renderer, px+layout.wPct(10), curY, layout.fontTitle(), "Properties", 0.95,0.96,0.98,1);
    curY -= layout.gapXS();
    drawUILine(renderer, px+layout.wPct(10), curY, px+layout.rightPanelW()-layout.wPct(10), curY, 0.24,0.25,0.30,1,1);
    curY -= layout.gapL();

    if (editor.isSimRunning()){
        auto* runner = editor.getSimRunner();
        if (runner && runner->isPopulationMode()){
            drawText(renderer, px+layout.wPct(10), curY, layout.fontMedium(), std::string("Evolution Gen ")+std::to_string(runner->generation()), 0.65,0.85,0.55,1);
            curY -= layout.gapL();
            double bestFit = runner->ga().bestGenome()? runner->ga().bestGenome()->fitness : 0;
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

    SelType st = editor.getSelType();
    if (st==SelType::None){
        renderNoneSelection(renderer, layout, editor, px, curY);
    } else if (st==SelType::MultiPart){
        renderMultiPart(renderer, layout, editor, px, curY);
    } else if (st==SelType::Part){
        renderPart(renderer, layout, editor, px, curY);
    } else if (st==SelType::Joint){
        renderJoint(renderer, layout, editor, px, curY);
    } else if (st==SelType::Thruster){
        renderThruster(renderer, layout, editor, px, curY);
    } else if (st==SelType::Sensor){
        renderSensor(renderer, layout, editor, px, curY);
    }

    drawUILine(renderer, px+layout.wPct(8), layout.hPct(52), px+layout.rightPanelW()-layout.wPct(8), layout.hPct(52), 0.20,0.21,0.27,1,1);
    ui::drawLabel(renderer, px+layout.wPct(10), layout.hPct(38), layout.fontTiny(), "Tip: drag parts in canvas", 0.45,0.46,0.52);
    ui::drawLabel(renderer, px+layout.wPct(10), layout.hPct(26), layout.fontTiny(), "Scroll to zoom, right-drag to pan", 0.45,0.46,0.52);
}

void PropertiesPanel::renderNoneSelection(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY){
    auto* design = editor.getDesign();
    auto* simParams = editor.getSimParams();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontMedium(), "Robot: " + (design?design->name:""), 0.85,0.86,0.9);
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontSmall(), "Gravity Y:", 0.7,0.71,0.76);
    {
        std::string v = design? fmt(design->gravity.y,2) : "0";
        UIRect field{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active = editor.isEditingField() && editor.getEditFieldName()=="gravityY";
        ui::drawTextField(renderer, field, v, active, editor.getEditBuffer(), layout.winW, layout.winH, layout.uiScale);
    }
    curY -= layout.gapXL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontSmall(), "File: " + editor.getFilename(), 0.6,0.62,0.68);
    curY -= layout.gapL();

    drawUIRect(renderer, px+layout.wPct(8), curY-layout.hPct(4), layout.rightPanelW()-layout.wPct(16), layout.hPct(16), 0.19,0.20,0.27,1);
    ui::drawLabel(renderer, px+layout.wPct(14), curY, layout.fontMedium(), "Body Parts ("+std::to_string(design?design->parts.size():0)+")", 0.9,0.92,0.98);
    curY -= layout.gapL();
    if (design && curY > layout.statusH()+layout.hPct(40)){
        for (auto& p: design->parts){
            UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
            double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
            double uiY=layout.winH - my;
            bool sel = editor.getSelType()==SelType::Part && editor.getSelId()==p.id;
            bool hov=row.contains(mx, uiY) || sel;
            if (hov) drawUIRect(renderer, row.x,row.y,row.w,row.h, sel?0.28:0.20, sel?0.35:0.21, sel?0.45:0.28,1);
            std::string label = std::to_string(p.id) + ": " + p.name + " [" + (p.shape==DesignPart::Box?"BOX":"CIRC") + "]";
            drawUIRect(renderer, row.x+layout.wPct(2), row.y+layout.hPct(3), layout.wPct(8),layout.hPct(8), p.shape==DesignPart::Box?0.4:0.8, 0.6,0.7,1);
            drawText(renderer, row.x+layout.wPct(14), row.y+layout.hPct(4), layout.fontBody(), label, hov?0.95:0.78,0.78,0.80,1);
            curY -= layout.gapL();
            if (curY < layout.statusH()+layout.hPct(30)) break;
        }
    }
    curY -= layout.gapS();
    if (curY > layout.statusH()+layout.hPct(40) && design){
        drawUIRect(renderer, px+layout.wPct(8), curY-layout.hPct(4), layout.rightPanelW()-layout.wPct(16), layout.hPct(16), 0.19,0.20,0.27,1);
        ui::drawLabel(renderer, px+layout.wPct(14), curY, layout.fontMedium(), "Hinges ("+std::to_string(design->joints.size())+")", 0.9,0.92,0.98);
        curY -= layout.gapL();
        if (design && curY > layout.statusH()+layout.hPct(40)){
            for (auto& j: design->joints){
                UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
                double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
                double uiY=layout.winH - my;
                bool sel = editor.getSelType()==SelType::Joint && editor.getSelId()==j.id;
                bool hov=row.contains(mx,uiY) || sel;
                if (hov) drawUIRect(renderer, row.x,row.y,row.w,row.h, sel?0.28:0.20, sel?0.35:0.21, sel?0.45:0.28,1);
                std::ostringstream oss;
                oss<<"#"<<j.id<<"  "<<j.bodyA<<" <-> "<<j.bodyB<<"  @("<<std::fixed<<std::setprecision(1)<<j.anchor.x<<","<<j.anchor.y<<")";
                drawText(renderer, row.x+layout.wPct(4), row.y+layout.hPct(4), layout.fontSmall(), oss.str(), hov?0.95:0.78,0.78,0.80,1);
                curY -= layout.gapL();
                if (curY < layout.statusH()+layout.hPct(30)) break;
            }
        }
        curY -= layout.gapS();
    }
    if (curY > layout.statusH()+layout.hPct(40) && design){
        drawUIRect(renderer, px+layout.wPct(8), curY-layout.hPct(4), layout.rightPanelW()-layout.wPct(16), layout.hPct(16), 0.19,0.20,0.27,1);
        ui::drawLabel(renderer, px+layout.wPct(14), curY, layout.fontMedium(), "Thrusters ("+std::to_string(design->thrusters.size())+")", 0.9,0.92,0.98);
        curY -= layout.gapL();
        if (design && curY > layout.statusH()+layout.hPct(40)){
            for (auto& t: design->thrusters){
                UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
                double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
                double uiY=layout.winH - my;
                bool sel = editor.getSelType()==SelType::Thruster && editor.getSelId()==t.id;
                bool hov=row.contains(mx,uiY) || sel;
                if (hov) drawUIRect(renderer, row.x,row.y,row.w,row.h, sel?0.28:0.20, sel?0.35:0.21, sel?0.45:0.28,1);
                std::ostringstream oss;
                oss<<"#"<<t.id<<" on "<<t.body<<"  off("<<std::fixed<<std::setprecision(1)<<t.localOffset.x<<","<<t.localOffset.y<<")";
                drawText(renderer, row.x+layout.wPct(4), row.y+layout.hPct(4), layout.fontSmall(), oss.str(), hov?0.95:0.78,0.78,0.80,1);
                curY -= layout.gapL();
                if (curY < layout.statusH()+layout.hPct(30)) break;
            }
        }
        curY -= layout.gapS();
    }
    if (curY > layout.statusH()+layout.hPct(40) && design){
        drawUIRect(renderer, px+layout.wPct(8), curY-layout.hPct(4), layout.rightPanelW()-layout.wPct(16), layout.hPct(16), 0.19,0.20,0.27,1);
        ui::drawLabel(renderer, px+layout.wPct(14), curY, layout.fontMedium(), "Sensors ("+std::to_string(design->sensors.size())+")", 0.9,0.92,0.98);
        curY -= layout.gapL();
        if (design && curY > layout.statusH()+layout.hPct(40)){
            for (auto& s: design->sensors){
                std::ostringstream oss;
                oss<<"#"<<s.id<<" on "<<s.body<<"  off("<<std::fixed<<std::setprecision(1)<<s.localOffset.x<<","<<s.localOffset.y<<")  r="<<fmt(s.radius,2);
                UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
                double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
                double uiY=layout.winH - my;
                bool sel = editor.getSelType()==SelType::Sensor && editor.getSelId()==s.id;
                bool hov=row.contains(mx, uiY) || sel;
                if (hov) drawUIRect(renderer, row.x,row.y,row.w,row.h, sel?0.28:0.20, sel?0.35:0.21, sel?0.45:0.28,1);
                drawUIRect(renderer, row.x+layout.wPct(2), row.y+layout.hPct(3), layout.wPct(8),layout.hPct(8), 0.9,0.7,0.3,1);
                drawText(renderer, row.x+layout.wPct(14), row.y+layout.hPct(4), layout.fontBody(), oss.str(), hov?0.95:0.78,0.78,0.80,1);
                curY -= layout.gapL();
                if (curY < layout.statusH()+layout.hPct(30)) break;
            }
        }
        curY -= layout.gapS();
    }
    curY -= layout.gapXS();
    drawUIRect(renderer, px+layout.wPct(8), curY-layout.hPct(4), layout.rightPanelW()-layout.wPct(16), layout.hPct(16), 0.19,0.20,0.27,1);
    ui::drawLabel(renderer, px+layout.wPct(14), curY, layout.fontMedium(), "Simulation Params", 0.9,0.92,0.98);
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Population:", 0.7,0.71,0.76);
    {
        std::string v = simParams? std::to_string(simParams->population) : "0";
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="simPop";
        ui::drawTextField(renderer,f,v,active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Duration:", 0.7,0.71,0.76);
    {
        std::string v = simParams? fmt(simParams->duration,1) : "0";
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="simDuration";
        ui::drawTextField(renderer,f,v,active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Time Step:", 0.7,0.71,0.76);
    {
        std::string v = simParams? fmt(simParams->timeStep,3) : "0";
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="simTimeStep";
        ui::drawTextField(renderer,f,v,active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Generations:", 0.7,0.71,0.76);
    {
        std::string v = simParams? std::to_string(simParams->generations) : "0";
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="simGenerations";
        ui::drawTextField(renderer,f,v,active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Mutation:", 0.7,0.71,0.76);
    {
        std::string v = simParams? fmt(simParams->mutationChance,2) : "0";
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="simMutation";
        ui::drawTextField(renderer,f,v,active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapM();
    {
        UIRect tog{px+layout.wPct(12), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(24), layout.hPct(16)};
        bool isEvo = simParams? simParams->useEvolution : false;
        ui::drawButton(renderer, tog, isEvo?"Mode: Evolution":"Mode: Single Test", isEvo, layout.uiScale, layout.winH);
    }
    curY -= layout.gapL();
    if (curY > layout.statusH()+layout.hPct(40)){
        drawText(renderer, px+layout.wPct(10), layout.hPct(34), layout.fontTiny(), "Click an item to edit", 0.55,0.56,0.62,1);
    }
}

void PropertiesPanel::renderMultiPart(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY){
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontTiny(), "Robot > Multi-Select", 0.55,0.56,0.62);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontMedium(), std::to_string(editor.getMultiSelectedIds().size())+" parts selected", 0.95,0.96,0.85);
    curY -= layout.gapL();
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(8), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(8), 0.25,0.26,0.32,1,1);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontSmall(), "Bulk edit:", 0.85,0.86,0.92);
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Mass:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="multiMass";
        ui::drawTextField(renderer,f,"",active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
        drawText(renderer, px+layout.wPct(100)+layout.wPct(4), curY+layout.hPct(2), layout.fontTiny(), "(set all)", 0.5,0.51,0.55,1);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Friction:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="multiFriction";
        ui::drawTextField(renderer,f,"",active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    {
        UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
        ui::drawButton(renderer, delR, "Delete Selected ("+std::to_string(editor.getMultiSelectedIds().size())+")", false, layout.uiScale, layout.winH);
    }
    curY -= layout.gapS();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontTiny(), "Drag to move together", 0.55,0.56,0.62);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontTiny(), "Shift+click to toggle", 0.55,0.56,0.62);
}

void PropertiesPanel::renderPart(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY){
    auto* design = editor.getDesign();
    int selId = editor.getSelId();
    auto* p = design? design->findPart(selId) : nullptr;
    if (!p) return;
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontTiny(), "Robot > Part", 0.55,0.56,0.62);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontMedium(), std::to_string(p->id) + ": " + p->name, 0.95,0.96,0.85);
    curY -= layout.gapL();
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(8), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(8), 0.25,0.26,0.32,1,1);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontSmall(), "Shape:", 0.7,0.71,0.76);
    drawText(renderer, px+layout.wPct(100), curY, layout.fontBody(), p->shape==DesignPart::Box?"Box":"Circle", 0.9,0.92,0.95,1);
    {
        UIRect togg{px+layout.wPct(160), curY-layout.hPct(2), layout.wPct(50),layout.hPct(14)};
        ui::drawButton(renderer, togg, "Toggle", false, layout.uiScale, layout.winH);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Transform", 0.85,0.86,0.92);
    curY -= layout.gapS();
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(6), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(6), 0.20,0.21,0.27,1,1);
    curY -= layout.gapS();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Pos X:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partPosX" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->pos.x,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Pos Y:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partPosY" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->pos.y,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Angle:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partAngle" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->angle,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapXL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Physics", 0.85,0.86,0.92);
    curY -= layout.gapS();
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(6), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(6), 0.20,0.21,0.27,1,1);
    curY -= layout.gapS();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Mass:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partMass" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->mass,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Friction:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partFriction" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->friction,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Restitution:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partRestitution" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->restitution,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapXL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Size", 0.85,0.86,0.92);
    curY -= layout.gapS();
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(6), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(6), 0.20,0.21,0.27,1,1);
    curY -= layout.gapS();
    if (p->shape==DesignPart::Box){
        ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Width:", 0.7,0.71,0.76);
        {
            UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
            bool active=editor.isEditingField() && editor.getEditFieldName()=="partWidth" && editor.getEditPartId()==p->id;
            ui::drawTextField(renderer,f,fmt(p->width,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
        }
        curY -= layout.gapL();
        ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Height:", 0.7,0.71,0.76);
        {
            UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
            bool active=editor.isEditingField() && editor.getEditFieldName()=="partHeight" && editor.getEditPartId()==p->id;
            ui::drawTextField(renderer,f,fmt(p->height,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
        }
        curY -= layout.gapL();
    } else {
        ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Radius:", 0.7,0.71,0.76);
        {
            UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
            bool active=editor.isEditingField() && editor.getEditFieldName()=="partRadius" && editor.getEditPartId()==p->id;
            ui::drawTextField(renderer,f,fmt(p->radius,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
        }
        curY -= layout.gapL();
    }
    curY -= layout.gapS();
    {
        UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
        ui::drawButton(renderer, delR, "Delete Part", false, layout.uiScale, layout.winH);
    }
}

void PropertiesPanel::renderJoint(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY){
    auto* j = editor.getDesign()? editor.getDesign()->findJoint(editor.getSelId()) : nullptr;
    if (!j) return;
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontTiny(), "Robot > Joint", 0.55,0.56,0.62);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontMedium(), "Joint #" + std::to_string(j->id), 0.95,0.96,0.85);
    curY -= layout.gapL();
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(8), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(8), 0.25,0.26,0.32,1,1);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontSmall(), "Connections", 0.85,0.86,0.92);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Body A:", 0.7,0.71,0.76);
    drawText(renderer, px+layout.wPct(100), curY, layout.fontBody(), std::to_string(j->bodyA), 0.9,0.92,0.95,1);
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Body B:", 0.7,0.71,0.76);
    drawText(renderer, px+layout.wPct(100), curY, layout.fontBody(), std::to_string(j->bodyB), 0.9,0.92,0.95,1);
    curY -= layout.gapXL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Anchor", 0.85,0.86,0.92);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "X:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="jointAx" && editor.getEditPartId()==j->id;
        ui::drawTextField(renderer,f,fmt(j->anchor.x,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Y:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="jointAy" && editor.getEditPartId()==j->id;
        ui::drawTextField(renderer,f,fmt(j->anchor.y,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapXL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Motor", 0.85,0.86,0.92);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Max Force:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="jointMaxForce" && editor.getEditPartId()==j->id;
        ui::drawTextField(renderer,f,fmt(j->maxForce,1),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Max Speed:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="jointMaxSpeed" && editor.getEditPartId()==j->id;
        ui::drawTextField(renderer,f,fmt(j->maxMotorSpeed,1),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Enabled:", 0.7,0.71,0.76);
    {
        UIRect t{px+layout.wPct(100), curY-layout.hPct(2), layout.wPct(50),layout.hPct(14)};
        ui::drawButton(renderer, t, j->motorEnabled?"Yes":"No", j->motorEnabled, layout.uiScale, layout.winH);
    }
    curY -= layout.gapXL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontTiny(), "Drag anchor in canvas to move", 0.55,0.56,0.62);
    curY -= layout.gapL();
    {
        UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
        ui::drawButton(renderer, delR, "Delete Joint", false, layout.uiScale, layout.winH);
    }
}

void PropertiesPanel::renderThruster(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY){
    auto* t = editor.getDesign()? editor.getDesign()->findThruster(editor.getSelId()) : nullptr;
    if (!t) return;
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontTiny(), "Robot > Thruster", 0.55,0.56,0.62);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontMedium(), "Thruster #" + std::to_string(t->id), 0.95,0.96,0.85);
    curY -= layout.gapL();
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(8), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(8), 0.25,0.26,0.32,1,1);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Body:", 0.7,0.71,0.76);
    drawText(renderer, px+layout.wPct(100), curY, layout.fontBody(), std::to_string(t->body), 0.9,0.92,0.95,1);
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Offset (local)", 0.85,0.86,0.92);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Off X:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="thrusterOffX" && editor.getEditPartId()==t->id;
        ui::drawTextField(renderer,f,fmt(t->localOffset.x,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Off Y:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="thrusterOffY" && editor.getEditPartId()==t->id;
        ui::drawTextField(renderer,f,fmt(t->localOffset.y,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapXL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Direction (local)", 0.85,0.86,0.92);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Dir X:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="thrusterDirX" && editor.getEditPartId()==t->id;
        ui::drawTextField(renderer,f,fmt(t->localDirection.x,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Dir Y:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="thrusterDirY" && editor.getEditPartId()==t->id;
        ui::drawTextField(renderer,f,fmt(t->localDirection.y,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapXL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Max Force:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="thrusterMaxForce" && editor.getEditPartId()==t->id;
        ui::drawTextField(renderer,f,fmt(t->maxForce,1),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapXL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontTiny(), "Drag thruster point to move", 0.55,0.56,0.62);
    curY -= layout.gapL();
    {
        UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
        ui::drawButton(renderer, delR, "Delete Thruster", false, layout.uiScale, layout.winH);
    }
}

void PropertiesPanel::renderSensor(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY){
    auto* design = editor.getDesign();
    int selId = editor.getSelId();
    auto* s = design? design->findSensor(selId) : nullptr;
    if (!s) return;
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontTiny(), "Robot > Sensor", 0.55,0.56,0.62);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontMedium(), "Sensor #" + std::to_string(s->id), 0.95,0.96,0.85);
    curY -= layout.gapL();
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(8), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(8), 0.25,0.26,0.32,1,1);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontSmall(), "Body:", 0.7,0.71,0.76);
    drawText(renderer, px+layout.wPct(100), curY, layout.fontBody(), std::to_string(s->body), 0.9,0.92,0.95,1);
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontBody(), "Offset (local)", 0.85,0.86,0.92);
    curY -= layout.gapM();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Off X:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="sensorOffX" && editor.getEditPartId()==s->id;
        ui::drawTextField(renderer,f,fmt(s->localOffset.x,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Off Y:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="sensorOffY" && editor.getEditPartId()==s->id;
        ui::drawTextField(renderer,f,fmt(s->localOffset.y,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapXL();
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.fontSmall(), "Radius:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="sensorRadius" && editor.getEditPartId()==s->id;
        ui::drawTextField(renderer,f,fmt(s->radius,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.gapXL();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.fontTiny(), "Drag sensor point to move", 0.55,0.56,0.62);
    curY -= layout.gapL();
    {
        UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
        ui::drawButton(renderer, delR, "Delete Sensor", false, layout.uiScale, layout.winH);
    }
}

bool PropertiesPanel::handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout){ (void)mods;
    if (button!=GLFW_MOUSE_BUTTON_LEFT || action!=GLFW_PRESS) return false;
    if (editor.isSimRunning()) return false; // no editable fields during simulation
    double uiY = layout.winH - my;
    double px = layout.rightPanelX0();
    if (mx < px) return false;
    double pyTop = layout.toolBarY0();
    double curY = pyTop - layout.hPct(26);
    curY -= layout.gapXS();
    curY -= layout.gapL();

    auto fieldRect = [&](double labelY)->UIRect{
        return UIRect{px+layout.wPct(100), labelY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.fieldH()};
    };
    auto checkFieldAt = [&](double labelY, const std::string& fieldName, const std::string& curVal, int partId)->bool{
        UIRect fr = fieldRect(labelY);
        if (fr.contains(mx, uiY)){
            editor.beginEditField(fieldName, curVal, partId);
            return true;
        }
        return false;
    };

    SelType st = editor.getSelType();
    if (st==SelType::None){
        curY -= layout.gapL();
        {
            std::string gv = editor.getDesign()? fmt(editor.getDesign()->gravity.y,2) : "0";
            if (checkFieldAt(curY, "gravityY", gv, -1)) return true;
        }
        curY -= layout.gapXL();
        curY -= layout.gapL();
        curY -= layout.gapL();
        auto* design = editor.getDesign();
        if (!design) return true;
        for (size_t i=0;i<design->parts.size();++i){
            auto& p=design->parts[i];
            UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
            if (row.contains(mx, uiY)){ editor.select(SelType::Part, p.id); return true; }
            curY -= layout.gapL();
            if (curY < layout.statusH()+layout.hPct(30)) break;
        }
        curY -= layout.gapS();
        if (curY > layout.statusH()+layout.hPct(40)){
            curY -= layout.gapL();
            for (size_t i=0;i<design->joints.size();++i){
                auto& j=design->joints[i];
                UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
                if (row.contains(mx, uiY)){ editor.select(SelType::Joint, j.id); return true; }
                curY -= layout.gapL();
                if (curY < layout.statusH()+layout.hPct(30)) break;
            }
            curY -= layout.gapS();
        }
        if (curY > layout.statusH()+layout.hPct(40)){
            curY -= layout.gapL();
            for (size_t i=0;i<design->thrusters.size();++i){
                auto& t=design->thrusters[i];
                UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
                if (row.contains(mx, uiY)){ editor.select(SelType::Thruster, t.id); return true; }
                curY -= layout.gapL();
                if (curY < layout.statusH()+layout.hPct(30)) break;
            }
        }
        if (curY > layout.statusH()+layout.hPct(40)){
            curY -= layout.gapL();
            for (size_t i=0;i<design->sensors.size();++i){
                auto& s=design->sensors[i];
                UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
                if (row.contains(mx, uiY)){ editor.select(SelType::Sensor, s.id); return true; }
                curY -= layout.gapL();
                if (curY < layout.statusH()+layout.hPct(30)) break;
            }
        }
        curY -= layout.gapXS();
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "simPop", std::to_string(editor.getSimParams()->population), -1)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "simDuration", fmt(editor.getSimParams()->duration,1), -1)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "simTimeStep", fmt(editor.getSimParams()->timeStep,3), -1)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "simGenerations", std::to_string(editor.getSimParams()->generations), -1)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "simMutation", fmt(editor.getSimParams()->mutationChance,2), -1)) return true;
        }
        curY -= layout.gapM();
        {
            UIRect tog{px+layout.wPct(12), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(24), layout.hPct(16)};
            if (tog.contains(mx, uiY)) { editor.getSimParams()->useEvolution = !editor.getSimParams()->useEvolution; return true; }
        }
    } else if (st==SelType::Part){
        auto* p=editor.getDesign()? editor.getDesign()->findPart(editor.getSelId()) : nullptr;
        if (!p) return true;
        curY -= layout.gapM();
        curY -= layout.gapL();
        {
            UIRect tog{px+layout.wPct(160), curY-layout.hPct(2), layout.wPct(50), layout.hPct(14)};
            if (tog.contains(mx, uiY)){
                editor.togglePartShape(p->id);
                return true;
            }
        }
        curY -= layout.gapL();
        curY -= layout.gapS();
        curY -= layout.gapS();
        {
            if (checkFieldAt(curY, "partPosX", fmt(p->pos.x,2), p->id)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "partPosY", fmt(p->pos.y,2), p->id)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "partAngle", fmt(p->angle,2), p->id)) return true;
        }
        curY -= layout.gapXL();
        curY -= layout.gapS();
        curY -= layout.gapS();
        {
            if (checkFieldAt(curY, "partMass", fmt(p->mass,2), p->id)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "partFriction", fmt(p->friction,2), p->id)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "partRestitution", fmt(p->restitution,2), p->id)) return true;
        }
        curY -= layout.gapXL();
        curY -= layout.gapS();
        curY -= layout.gapS();
        if (p->shape==DesignPart::Box){
            {
                if (checkFieldAt(curY, "partWidth", fmt(p->width,2), p->id)) return true;
            }
            curY -= layout.gapL();
            {
                if (checkFieldAt(curY, "partHeight", fmt(p->height,2), p->id)) return true;
            }
            curY -= layout.gapL();
        } else {
            {
                if (checkFieldAt(curY, "partRadius", fmt(p->radius,2), p->id)) return true;
            }
            curY -= layout.gapL();
        }
        curY -= layout.gapS();
        {
            UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
            if (delR.contains(mx, uiY)){ editor.deleteSelected(); return true; }
        }
    } else if (st==SelType::MultiPart){
        curY -= layout.gapM();
        curY -= layout.gapL();
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "multiMass", "", -1)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "multiFriction", "", -1)) return true;
        }
        curY -= layout.gapL();
        {
            UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
            if (delR.contains(mx, uiY)) { editor.deleteSelected(); return true; }
        }
    } else if (st==SelType::Joint){
        auto* j=editor.getDesign()? editor.getDesign()->findJoint(editor.getSelId()) : nullptr;
        if (!j) return true;
        curY -= layout.gapM();
        curY -= layout.gapL();
        curY -= layout.gapM();
        curY -= layout.gapL();
        curY -= layout.gapXL();
        curY -= layout.gapM();
        {
            if (checkFieldAt(curY, "jointAx", fmt(j->anchor.x,2), j->id)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "jointAy", fmt(j->anchor.y,2), j->id)) return true;
        }
        curY -= layout.gapXL();
        curY -= layout.gapM();
        {
            if (checkFieldAt(curY, "jointMaxForce", fmt(j->maxForce,1), j->id)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "jointMaxSpeed", fmt(j->maxMotorSpeed,1), j->id)) return true;
        }
        curY -= layout.gapL();
        {
            UIRect t{px+layout.wPct(100), curY-layout.hPct(2), layout.wPct(50), layout.hPct(14)};
            if (t.contains(mx, uiY)){ j->motorEnabled = !j->motorEnabled; return true; }
        }
        curY -= layout.gapXL();
        {
            UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
            if (delR.contains(mx, uiY)){ editor.deleteSelected(); return true; }
        }
    } else if (st==SelType::Thruster){
        auto* t=editor.getDesign()? editor.getDesign()->findThruster(editor.getSelId()) : nullptr;
        if (!t) return true;
        curY -= layout.gapM();
        curY -= layout.gapL();
        curY -= layout.gapL();
        curY -= layout.gapM();
        {
            if (checkFieldAt(curY, "thrusterOffX", fmt(t->localOffset.x,2), t->id)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "thrusterOffY", fmt(t->localOffset.y,2), t->id)) return true;
        }
        curY -= layout.gapXL();
        curY -= layout.gapM();
        {
            if (checkFieldAt(curY, "thrusterDirX", fmt(t->localDirection.x,2), t->id)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "thrusterDirY", fmt(t->localDirection.y,2), t->id)) return true;
        }
        curY -= layout.gapXL();
        {
            if (checkFieldAt(curY, "thrusterMaxForce", fmt(t->maxForce,1), t->id)) return true;
        }
        curY -= layout.gapXL();
        curY -= layout.gapL();
        {
            UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
            if (delR.contains(mx, uiY)){ editor.deleteSelected(); return true; }
        }
    } else if (st==SelType::Sensor){
        auto* s=editor.getDesign()? editor.getDesign()->findSensor(editor.getSelId()) : nullptr;
        if (!s) return true;
        curY -= layout.gapM();
        curY -= layout.gapL();
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "sensorOffX", fmt(s->localOffset.x,2), s->id)) return true;
        }
        curY -= layout.gapL();
        {
            if (checkFieldAt(curY, "sensorOffY", fmt(s->localOffset.y,2), s->id)) return true;
        }
        curY -= layout.gapXL();
        {
            if (checkFieldAt(curY, "sensorRadius", fmt(s->radius,2), s->id)) return true;
        }
        curY -= layout.gapXL();
        curY -= layout.gapL();
        {
            UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
            if (delR.contains(mx, uiY)){ editor.deleteSelected(); return true; }
        }
    }
    return true; // consume all clicks in right panel
}

} // namespace mech
