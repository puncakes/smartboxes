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
    double curY = pyTop - layout.hPct(26);

    drawText(renderer, px+layout.wPct(10), curY, layout.scaledText(1.7), "Properties", 0.95,0.96,0.98,1);
    curY -= layout.hPct(6);
    drawUILine(renderer, px+layout.wPct(10), curY, px+layout.rightPanelW()-layout.wPct(10), curY, 0.25,0.26,0.32,1,1);
    curY -= layout.hPct(18);

    if (editor.isSimRunning()){
        auto* runner = editor.getSimRunner();
        if (runner && runner->isPopulationMode()){
            drawText(renderer, px+layout.wPct(10), curY, layout.scaledText(1.5), std::string("Evolution Gen ")+std::to_string(runner->generation()), 0.65,0.85,0.55,1);
            curY -= layout.hPct(18);
            double bestFit = runner->ga().bestGenome()? runner->ga().bestGenome()->fitness : 0;
            drawText(renderer, px+layout.wPct(10), curY, layout.scaledText(1.4), "Best: "+std::to_string(bestFit).substr(0,6), 0.85,0.85,0.9,1);
            curY -= layout.hPct(16);
            auto* sp = editor.getSimParams();
            int pop = sp? sp->population : 0;
            drawText(renderer, px+layout.wPct(10), curY, layout.scaledText(1.4), "Pop: "+std::to_string(pop)+" Time:"+std::to_string(runner->genTime()).substr(0,4), 0.7,0.7,0.75,1);
        } else {
            drawText(renderer, px+layout.wPct(10), curY, layout.scaledText(1.5), "Simulation running", 0.65,0.85,0.55,1);
            curY -= layout.hPct(18);
            double fit = 0; if (runner && runner->singleRobot()) fit = runner->singleRobot()->fitness();
            drawText(renderer, px+layout.wPct(10), curY, layout.scaledText(1.4), "Fitness: " + std::to_string(fit).substr(0,6), 0.85,0.85,0.9,1);
            curY -= layout.hPct(16);
            double tt = runner? runner->totalTime():0;
            drawText(renderer, px+layout.wPct(10), curY, layout.scaledText(1.4), "Time: " + std::to_string(tt).substr(0,5) + " s", 0.7,0.7,0.75,1);
        }
        curY -= layout.hPct(24);
        drawText(renderer, px+layout.wPct(10), curY, layout.scaledText(1.35), "Controls: W/Space thrust", 0.6,0.62,0.68,1);
        curY -= layout.hPct(14);
        drawText(renderer, px+layout.wPct(10), curY, layout.scaledText(1.35), "R=reset  Space=stop", 0.6,0.62,0.68,1);
        curY -= layout.hPct(20);
        auto* design = editor.getDesign();
        std::ostringstream oss;
        oss<<"Parts: "<<(design?design->parts.size():0)<<"  Joints: "<<(design?design->joints.size():0)<<"  Thrusters: "<<(design?design->thrusters.size():0);
        drawText(renderer, px+layout.wPct(10), curY, layout.scaledText(1.3), oss.str(), 0.55,0.56,0.62,1);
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
    }

    drawUILine(renderer, px+layout.wPct(8), layout.hPct(52), px+layout.rightPanelW()-layout.wPct(8), layout.hPct(52), 0.20,0.21,0.27,1,1);
    ui::drawLabel(renderer, px+layout.wPct(10), layout.hPct(38), layout.scaledText(1.25), "Tip: drag parts in canvas", 0.45,0.46,0.52);
    ui::drawLabel(renderer, px+layout.wPct(10), layout.hPct(26), layout.scaledText(1.25), "Scroll to zoom, right-drag to pan", 0.45,0.46,0.52);
}

void PropertiesPanel::renderNoneSelection(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY){
    auto* design = editor.getDesign();
    auto* simParams = editor.getSimParams();
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.5), "Robot: " + (design?design->name:""), 0.85,0.86,0.9);
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.3), "Gravity Y:", 0.7,0.71,0.76);
    {
        std::string v = design? fmt(design->gravity.y,2) : "0";
        UIRect field{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active = editor.isEditingField() && editor.getEditFieldName()=="gravityY";
        ui::drawTextField(renderer, field, v, active, editor.getEditBuffer(), layout.winW, layout.winH, layout.uiScale);
    }
    curY -= layout.hPct(22);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.3), "File: " + editor.getFilename(), 0.6,0.62,0.68);
    curY -= layout.hPct(20);

    drawUIRect(renderer, px+layout.wPct(8), curY-layout.hPct(4), layout.rightPanelW()-layout.wPct(16), layout.hPct(16), 0.19,0.20,0.27,1);
    ui::drawLabel(renderer, px+layout.wPct(14), curY, layout.scaledText(1.45), "Body Parts ("+std::to_string(design?design->parts.size():0)+")", 0.9,0.92,0.98);
    curY -= layout.hPct(20);
    if (design){
        for (auto& p: design->parts){
            UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
            double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
            double uiY=layout.winH - my;
            bool hov=row.contains(mx, uiY);
            if (hov) drawUIRect(renderer, row.x,row.y,row.w,row.h, 0.20,0.21,0.28,1);
            std::string label = std::to_string(p.id) + ": " + p.name + " [" + (p.shape==DesignPart::Box?"BOX":"CIRC") + "]";
            drawUIRect(renderer, row.x+layout.wPct(2), row.y+layout.hPct(3), layout.wPct(8),layout.hPct(8), p.shape==DesignPart::Box?0.4:0.8, 0.6,0.7,1);
            drawText(renderer, row.x+layout.wPct(14), row.y+layout.hPct(4), layout.scaledText(1.35), label, hov?0.95:0.78,0.78,0.80,1);
            curY -= layout.hPct(18);
            if (curY < layout.statusH()+layout.hPct(30)) break;
        }
    }
    curY -= layout.hPct(8);
    if (curY > layout.statusH()+layout.hPct(40) && design){
        drawUIRect(renderer, px+layout.wPct(8), curY-layout.hPct(4), layout.rightPanelW()-layout.wPct(16), layout.hPct(16), 0.19,0.20,0.27,1);
        ui::drawLabel(renderer, px+layout.wPct(14), curY, layout.scaledText(1.45), "Hinges ("+std::to_string(design->joints.size())+")", 0.9,0.92,0.98);
        curY -= layout.hPct(20);
        for (auto& j: design->joints){
            UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
            double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
            double uiY=layout.winH - my;
            bool hov=row.contains(mx,uiY);
            if (hov) drawUIRect(renderer, row.x,row.y,row.w,row.h, 0.20,0.21,0.28,1);
            std::ostringstream oss;
            oss<<"#"<<j.id<<"  "<<j.bodyA<<" <-> "<<j.bodyB<<"  @("<<std::fixed<<std::setprecision(1)<<j.anchor.x<<","<<j.anchor.y<<")";
            drawText(renderer, row.x+layout.wPct(4), row.y+layout.hPct(4), layout.scaledText(1.3), oss.str(), hov?0.95:0.78,0.78,0.80,1);
            curY -= layout.hPct(18);
            if (curY < layout.statusH()+layout.hPct(30)) break;
        }
        curY -= layout.hPct(8);
    }
    if (curY > layout.statusH()+layout.hPct(40) && design){
        drawUIRect(renderer, px+layout.wPct(8), curY-layout.hPct(4), layout.rightPanelW()-layout.wPct(16), layout.hPct(16), 0.19,0.20,0.27,1);
        ui::drawLabel(renderer, px+layout.wPct(14), curY, layout.scaledText(1.45), "Thrusters ("+std::to_string(design->thrusters.size())+")", 0.9,0.92,0.98);
        curY -= layout.hPct(20);
        for (auto& t: design->thrusters){
            UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
            double mx,my; glfwGetCursorPos(renderer.window(), &mx,&my);
            double uiY=layout.winH - my;
            bool hov=row.contains(mx,uiY);
            if (hov) drawUIRect(renderer, row.x,row.y,row.w,row.h, 0.20,0.21,0.28,1);
            std::ostringstream oss;
            oss<<"#"<<t.id<<" on "<<t.body<<"  off("<<std::fixed<<std::setprecision(1)<<t.localOffset.x<<","<<t.localOffset.y<<")";
            drawText(renderer, row.x+layout.wPct(4), row.y+layout.hPct(4), layout.scaledText(1.3), oss.str(), hov?0.95:0.78,0.78,0.80,1);
            curY -= layout.hPct(18);
            if (curY < layout.statusH()+layout.hPct(30)) break;
        }
    }
    curY -= layout.hPct(4);
    drawUIRect(renderer, px+layout.wPct(8), curY-layout.hPct(4), layout.rightPanelW()-layout.wPct(16), layout.hPct(16), 0.19,0.20,0.27,1);
    ui::drawLabel(renderer, px+layout.wPct(14), curY, layout.scaledText(1.45), "Simulation Params", 0.9,0.92,0.98);
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Population:", 0.7,0.71,0.76);
    {
        std::string v = simParams? std::to_string(simParams->population) : "0";
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="simPop";
        ui::drawTextField(renderer,f,v,active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(16);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Duration:", 0.7,0.71,0.76);
    {
        std::string v = simParams? fmt(simParams->duration,1) : "0";
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="simDuration";
        ui::drawTextField(renderer,f,v,active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(16);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Time Step:", 0.7,0.71,0.76);
    {
        std::string v = simParams? fmt(simParams->timeStep,3) : "0";
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="simTimeStep";
        ui::drawTextField(renderer,f,v,active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(16);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Generations:", 0.7,0.71,0.76);
    {
        std::string v = simParams? std::to_string(simParams->generations) : "0";
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="simGenerations";
        ui::drawTextField(renderer,f,v,active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(16);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Mutation:", 0.7,0.71,0.76);
    {
        std::string v = simParams? fmt(simParams->mutationChance,2) : "0";
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="simMutation";
        ui::drawTextField(renderer,f,v,active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(14);
    {
        UIRect tog{px+layout.wPct(12), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(24), layout.hPct(16)};
        bool isEvo = simParams? simParams->useEvolution : false;
        ui::drawButton(renderer, tog, isEvo?"Mode: Evolution":"Mode: Single Test", isEvo, layout.uiScale, layout.winH);
    }
    curY -= layout.hPct(18);
    if (curY > layout.statusH()+layout.hPct(40)){
        drawText(renderer, px+layout.wPct(10), layout.hPct(34), layout.scaledText(1.25), "Click an item to edit", 0.55,0.56,0.62,1);
    }
}

void PropertiesPanel::renderMultiPart(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY){
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.25), "Robot > Multi-Select", 0.55,0.56,0.62);
    curY -= layout.hPct(14);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.6), std::to_string(editor.getMultiSelectedIds().size())+" parts selected", 0.95,0.96,0.85);
    curY -= layout.hPct(18);
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(8), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(8), 0.25,0.26,0.32,1,1);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.3), "Bulk edit:", 0.85,0.86,0.92);
    curY -= layout.hPct(16);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Mass:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="multiMass";
        ui::drawTextField(renderer,f,"",active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
        drawText(renderer, px+layout.wPct(100)+layout.wPct(4), curY+layout.hPct(2), layout.scaledText(1.2), "(set all)", 0.5,0.51,0.55,1);
    }
    curY -= layout.hPct(16);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Friction:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="multiFriction";
        ui::drawTextField(renderer,f,"",active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(16);
    {
        UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
        ui::drawButton(renderer, delR, "Delete Selected ("+std::to_string(editor.getMultiSelectedIds().size())+")", false, layout.uiScale, layout.winH);
    }
    curY -= layout.hPct(8);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.25), "Drag to move together", 0.55,0.56,0.62);
    curY -= layout.hPct(12);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.25), "Shift+click to toggle", 0.55,0.56,0.62);
}

void PropertiesPanel::renderPart(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY){
    auto* design = editor.getDesign();
    int selId = editor.getSelId();
    auto* p = design? design->findPart(selId) : nullptr;
    if (!p) return;
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.25), "Robot > Part", 0.55,0.56,0.62);
    curY -= layout.hPct(14);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.6), std::to_string(p->id) + ": " + p->name, 0.95,0.96,0.85);
    curY -= layout.hPct(18);
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(8), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(8), 0.25,0.26,0.32,1,1);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.3), "Shape:", 0.7,0.71,0.76);
    drawText(renderer, px+layout.wPct(100), curY, layout.scaledText(1.4), p->shape==DesignPart::Box?"Box":"Circle", 0.9,0.92,0.95,1);
    {
        UIRect togg{px+layout.wPct(160), curY-layout.hPct(2), layout.wPct(50),layout.hPct(14)};
        ui::drawButton(renderer, togg, "Toggle", false, layout.uiScale, layout.winH);
    }
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.35), "Transform", 0.85,0.86,0.92);
    curY -= layout.hPct(10);
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(6), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(6), 0.20,0.21,0.27,1,1);
    curY -= layout.hPct(10);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Pos X:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partPosX" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->pos.x,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Pos Y:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partPosY" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->pos.y,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Angle:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partAngle" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->angle,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(22);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.35), "Physics", 0.85,0.86,0.92);
    curY -= layout.hPct(10);
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(6), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(6), 0.20,0.21,0.27,1,1);
    curY -= layout.hPct(10);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Mass:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partMass" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->mass,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Friction:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partFriction" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->friction,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Restitution:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="partRestitution" && editor.getEditPartId()==p->id;
        ui::drawTextField(renderer,f,fmt(p->restitution,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(22);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.35), "Size", 0.85,0.86,0.92);
    curY -= layout.hPct(10);
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(6), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(6), 0.20,0.21,0.27,1,1);
    curY -= layout.hPct(10);
    if (p->shape==DesignPart::Box){
        ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Width:", 0.7,0.71,0.76);
        {
            UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
            bool active=editor.isEditingField() && editor.getEditFieldName()=="partWidth" && editor.getEditPartId()==p->id;
            ui::drawTextField(renderer,f,fmt(p->width,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
        }
        curY -= layout.hPct(18);
        ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Height:", 0.7,0.71,0.76);
        {
            UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
            bool active=editor.isEditingField() && editor.getEditFieldName()=="partHeight" && editor.getEditPartId()==p->id;
            ui::drawTextField(renderer,f,fmt(p->height,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
        }
        curY -= layout.hPct(18);
    } else {
        ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Radius:", 0.7,0.71,0.76);
        {
            UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
            bool active=editor.isEditingField() && editor.getEditFieldName()=="partRadius" && editor.getEditPartId()==p->id;
            ui::drawTextField(renderer,f,fmt(p->radius,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
        }
        curY -= layout.hPct(18);
    }
    curY -= layout.hPct(10);
    {
        UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
        ui::drawButton(renderer, delR, "Delete Part", false, layout.uiScale, layout.winH);
    }
}

void PropertiesPanel::renderJoint(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY){
    auto* j = editor.getDesign()? editor.getDesign()->findJoint(editor.getSelId()) : nullptr;
    if (!j) return;
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.25), "Robot > Joint", 0.55,0.56,0.62);
    curY -= layout.hPct(14);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.6), "Joint #" + std::to_string(j->id), 0.95,0.96,0.85);
    curY -= layout.hPct(18);
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(8), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(8), 0.25,0.26,0.32,1,1);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.3), "Connections", 0.85,0.86,0.92);
    curY -= layout.hPct(14);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Body A:", 0.7,0.71,0.76);
    drawText(renderer, px+layout.wPct(100), curY, layout.scaledText(1.4), std::to_string(j->bodyA), 0.9,0.92,0.95,1);
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Body B:", 0.7,0.71,0.76);
    drawText(renderer, px+layout.wPct(100), curY, layout.scaledText(1.4), std::to_string(j->bodyB), 0.9,0.92,0.95,1);
    curY -= layout.hPct(22);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.35), "Anchor", 0.85,0.86,0.92);
    curY -= layout.hPct(14);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "X:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="jointAx" && editor.getEditPartId()==j->id;
        ui::drawTextField(renderer,f,fmt(j->anchor.x,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Y:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="jointAy" && editor.getEditPartId()==j->id;
        ui::drawTextField(renderer,f,fmt(j->anchor.y,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(22);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.35), "Motor", 0.85,0.86,0.92);
    curY -= layout.hPct(14);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Max Force:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="jointMaxForce" && editor.getEditPartId()==j->id;
        ui::drawTextField(renderer,f,fmt(j->maxForce,1),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Max Speed:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="jointMaxSpeed" && editor.getEditPartId()==j->id;
        ui::drawTextField(renderer,f,fmt(j->maxMotorSpeed,1),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Enabled:", 0.7,0.71,0.76);
    {
        UIRect t{px+layout.wPct(100), curY-layout.hPct(2), layout.wPct(50),layout.hPct(14)};
        ui::drawButton(renderer, t, j->motorEnabled?"Yes":"No", j->motorEnabled, layout.uiScale, layout.winH);
    }
    curY -= layout.hPct(24);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.25), "Drag anchor in canvas to move", 0.55,0.56,0.62);
    curY -= layout.hPct(18);
    {
        UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
        ui::drawButton(renderer, delR, "Delete Joint", false, layout.uiScale, layout.winH);
    }
}

void PropertiesPanel::renderThruster(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY){
    auto* t = editor.getDesign()? editor.getDesign()->findThruster(editor.getSelId()) : nullptr;
    if (!t) return;
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.25), "Robot > Thruster", 0.55,0.56,0.62);
    curY -= layout.hPct(14);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.6), "Thruster #" + std::to_string(t->id), 0.95,0.96,0.85);
    curY -= layout.hPct(18);
    drawUILine(renderer, px+layout.wPct(10), curY+layout.hPct(8), px+layout.rightPanelW()-layout.wPct(10), curY+layout.hPct(8), 0.25,0.26,0.32,1,1);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Body:", 0.7,0.71,0.76);
    drawText(renderer, px+layout.wPct(100), curY, layout.scaledText(1.4), std::to_string(t->body), 0.9,0.92,0.95,1);
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.35), "Offset (local)", 0.85,0.86,0.92);
    curY -= layout.hPct(14);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Off X:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="thrusterOffX" && editor.getEditPartId()==t->id;
        ui::drawTextField(renderer,f,fmt(t->localOffset.x,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Off Y:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="thrusterOffY" && editor.getEditPartId()==t->id;
        ui::drawTextField(renderer,f,fmt(t->localOffset.y,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(22);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.35), "Direction (local)", 0.85,0.86,0.92);
    curY -= layout.hPct(14);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Dir X:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="thrusterDirX" && editor.getEditPartId()==t->id;
        ui::drawTextField(renderer,f,fmt(t->localDirection.x,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(18);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Dir Y:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="thrusterDirY" && editor.getEditPartId()==t->id;
        ui::drawTextField(renderer,f,fmt(t->localDirection.y,2),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(22);
    ui::drawLabel(renderer, px+layout.wPct(12), curY, layout.scaledText(1.3), "Max Force:", 0.7,0.71,0.76);
    {
        UIRect f{px+layout.wPct(100), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
        bool active=editor.isEditingField() && editor.getEditFieldName()=="thrusterMaxForce" && editor.getEditPartId()==t->id;
        ui::drawTextField(renderer,f,fmt(t->maxForce,1),active,editor.getEditBuffer(),layout.winW,layout.winH,layout.uiScale);
    }
    curY -= layout.hPct(22);
    ui::drawLabel(renderer, px+layout.wPct(10), curY, layout.scaledText(1.25), "Drag thruster point to move", 0.55,0.56,0.62);
    curY -= layout.hPct(18);
    {
        UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
        ui::drawButton(renderer, delR, "Delete Thruster", false, layout.uiScale, layout.winH);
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
    curY -= layout.hPct(6);
    curY -= layout.hPct(18);

    auto fieldRect = [&](double labelY)->UIRect{
        return UIRect{px+layout.wPct(100), labelY-layout.hPct(2), layout.rightPanelW()-layout.wPct(120), layout.hPct(16)};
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
        curY -= layout.hPct(18);
        {
            std::string gv = editor.getDesign()? fmt(editor.getDesign()->gravity.y,2) : "0";
            if (checkFieldAt(curY, "gravityY", gv, -1)) return true;
        }
        curY -= layout.hPct(22);
        curY -= layout.hPct(20);
        curY -= layout.hPct(20);
        auto* design = editor.getDesign();
        if (!design) return true;
        for (size_t i=0;i<design->parts.size();++i){
            auto& p=design->parts[i];
            UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
            if (row.contains(mx, uiY)){ editor.select(SelType::Part, p.id); return true; }
            curY -= layout.hPct(18);
            if (curY < layout.statusH()+layout.hPct(30)) break;
        }
        curY -= layout.hPct(8);
        if (curY > layout.statusH()+layout.hPct(40)){
            curY -= layout.hPct(20);
            for (size_t i=0;i<design->joints.size();++i){
                auto& j=design->joints[i];
                UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
                if (row.contains(mx, uiY)){ editor.select(SelType::Joint, j.id); return true; }
                curY -= layout.hPct(18);
                if (curY < layout.statusH()+layout.hPct(30)) break;
            }
            curY -= layout.hPct(8);
        }
        if (curY > layout.statusH()+layout.hPct(40)){
            curY -= layout.hPct(20);
            for (size_t i=0;i<design->thrusters.size();++i){
                auto& t=design->thrusters[i];
                UIRect row{px+layout.wPct(10), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(20), layout.hPct(16)};
                if (row.contains(mx, uiY)){ editor.select(SelType::Thruster, t.id); return true; }
                curY -= layout.hPct(18);
                if (curY < layout.statusH()+layout.hPct(30)) break;
            }
        }
        curY -= layout.hPct(4);
        curY -= layout.hPct(18);
        {
            if (checkFieldAt(curY, "simPop", std::to_string(editor.getSimParams()->population), -1)) return true;
        }
        curY -= layout.hPct(16);
        {
            if (checkFieldAt(curY, "simDuration", fmt(editor.getSimParams()->duration,1), -1)) return true;
        }
        curY -= layout.hPct(16);
        {
            if (checkFieldAt(curY, "simTimeStep", fmt(editor.getSimParams()->timeStep,3), -1)) return true;
        }
        curY -= layout.hPct(16);
        {
            if (checkFieldAt(curY, "simGenerations", std::to_string(editor.getSimParams()->generations), -1)) return true;
        }
        curY -= layout.hPct(16);
        {
            if (checkFieldAt(curY, "simMutation", fmt(editor.getSimParams()->mutationChance,2), -1)) return true;
        }
        curY -= layout.hPct(14);
        {
            UIRect tog{px+layout.wPct(12), curY-layout.hPct(2), layout.rightPanelW()-layout.wPct(24), layout.hPct(16)};
            if (tog.contains(mx, uiY)) { editor.getSimParams()->useEvolution = !editor.getSimParams()->useEvolution; return true; }
        }
    } else if (st==SelType::Part){
        auto* p=editor.getDesign()? editor.getDesign()->findPart(editor.getSelId()) : nullptr;
        if (!p) return true;
        curY -= layout.hPct(14);
        curY -= layout.hPct(18);
        {
            UIRect tog{px+layout.wPct(160), curY-layout.hPct(2), layout.wPct(50), layout.hPct(14)};
            if (tog.contains(mx, uiY)){
                editor.togglePartShape(p->id);
                return true;
            }
        }
        curY -= layout.hPct(18);
        curY -= layout.hPct(10);
        curY -= layout.hPct(10);
        {
            if (checkFieldAt(curY, "partPosX", fmt(p->pos.x,2), p->id)) return true;
        }
        curY -= layout.hPct(18);
        {
            if (checkFieldAt(curY, "partPosY", fmt(p->pos.y,2), p->id)) return true;
        }
        curY -= layout.hPct(18);
        {
            if (checkFieldAt(curY, "partAngle", fmt(p->angle,2), p->id)) return true;
        }
        curY -= layout.hPct(22);
        curY -= layout.hPct(10);
        curY -= layout.hPct(10);
        {
            if (checkFieldAt(curY, "partMass", fmt(p->mass,2), p->id)) return true;
        }
        curY -= layout.hPct(18);
        {
            if (checkFieldAt(curY, "partFriction", fmt(p->friction,2), p->id)) return true;
        }
        curY -= layout.hPct(18);
        {
            if (checkFieldAt(curY, "partRestitution", fmt(p->restitution,2), p->id)) return true;
        }
        curY -= layout.hPct(22);
        curY -= layout.hPct(10);
        curY -= layout.hPct(10);
        if (p->shape==DesignPart::Box){
            {
                if (checkFieldAt(curY, "partWidth", fmt(p->width,2), p->id)) return true;
            }
            curY -= layout.hPct(18);
            {
                if (checkFieldAt(curY, "partHeight", fmt(p->height,2), p->id)) return true;
            }
            curY -= layout.hPct(18);
        } else {
            {
                if (checkFieldAt(curY, "partRadius", fmt(p->radius,2), p->id)) return true;
            }
            curY -= layout.hPct(18);
        }
        curY -= layout.hPct(10);
        {
            UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
            if (delR.contains(mx, uiY)){ editor.deleteSelected(); return true; }
        }
    } else if (st==SelType::MultiPart){
        curY -= layout.hPct(14);
        curY -= layout.hPct(18);
        curY -= layout.hPct(16);
        {
            if (checkFieldAt(curY, "multiMass", "", -1)) return true;
        }
        curY -= layout.hPct(16);
        {
            if (checkFieldAt(curY, "multiFriction", "", -1)) return true;
        }
        curY -= layout.hPct(16);
        {
            UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
            if (delR.contains(mx, uiY)) { editor.deleteSelected(); return true; }
        }
    } else if (st==SelType::Joint){
        auto* j=editor.getDesign()? editor.getDesign()->findJoint(editor.getSelId()) : nullptr;
        if (!j) return true;
        curY -= layout.hPct(14);
        curY -= layout.hPct(18);
        curY -= layout.hPct(14);
        curY -= layout.hPct(18);
        curY -= layout.hPct(22);
        curY -= layout.hPct(14);
        {
            if (checkFieldAt(curY, "jointAx", fmt(j->anchor.x,2), j->id)) return true;
        }
        curY -= layout.hPct(18);
        {
            if (checkFieldAt(curY, "jointAy", fmt(j->anchor.y,2), j->id)) return true;
        }
        curY -= layout.hPct(22);
        curY -= layout.hPct(14);
        {
            if (checkFieldAt(curY, "jointMaxForce", fmt(j->maxForce,1), j->id)) return true;
        }
        curY -= layout.hPct(18);
        {
            if (checkFieldAt(curY, "jointMaxSpeed", fmt(j->maxMotorSpeed,1), j->id)) return true;
        }
        curY -= layout.hPct(18);
        {
            UIRect t{px+layout.wPct(100), curY-layout.hPct(2), layout.wPct(50), layout.hPct(14)};
            if (t.contains(mx, uiY)){ j->motorEnabled = !j->motorEnabled; return true; }
        }
        curY -= layout.hPct(24);
        {
            UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
            if (delR.contains(mx, uiY)){ editor.deleteSelected(); return true; }
        }
    } else if (st==SelType::Thruster){
        auto* t=editor.getDesign()? editor.getDesign()->findThruster(editor.getSelId()) : nullptr;
        if (!t) return true;
        curY -= layout.hPct(14);
        curY -= layout.hPct(18);
        curY -= layout.hPct(18);
        curY -= layout.hPct(14);
        {
            if (checkFieldAt(curY, "thrusterOffX", fmt(t->localOffset.x,2), t->id)) return true;
        }
        curY -= layout.hPct(18);
        {
            if (checkFieldAt(curY, "thrusterOffY", fmt(t->localOffset.y,2), t->id)) return true;
        }
        curY -= layout.hPct(22);
        curY -= layout.hPct(14);
        {
            if (checkFieldAt(curY, "thrusterDirX", fmt(t->localDirection.x,2), t->id)) return true;
        }
        curY -= layout.hPct(18);
        {
            if (checkFieldAt(curY, "thrusterDirY", fmt(t->localDirection.y,2), t->id)) return true;
        }
        curY -= layout.hPct(22);
        {
            if (checkFieldAt(curY, "thrusterMaxForce", fmt(t->maxForce,1), t->id)) return true;
        }
        curY -= layout.hPct(22);
        curY -= layout.hPct(18);
        {
            UIRect delR{px+layout.wPct(12), curY-layout.hPct(6), layout.rightPanelW()-layout.wPct(24), layout.hPct(18)};
            if (delR.contains(mx, uiY)){ editor.deleteSelected(); return true; }
        }
    }
    return true; // consume all clicks in right panel
}

} // namespace mech
