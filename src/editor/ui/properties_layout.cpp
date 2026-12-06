#include "editor/ui/properties_layout.h"
#include "editor/editor.h"
#include "editor/robot_design.h"
#include <sstream>
#include <iomanip>

namespace mech {

std::string PropertiesLayout::fmt(double v, int prec){
    std::ostringstream oss; oss<<std::fixed<<std::setprecision(prec)<<v;
    return oss.str();
}

PropertiesLayout::Layout PropertiesLayout::build(const LayoutMetrics& lm, Editor& editor) {
    Layout out;
    out.px = lm.rightPanelX0();
    out.pyTop = lm.toolBarY0();
    double curY = out.pyTop - lm.gapXL();
    // Title "Properties" - static
    out.statics.push_back(StaticText{"Properties", out.px+lm.wPct(10), curY, lm.fontTitle(), 0.95,0.96,0.98});
    curY -= lm.gapXS();
    out.lines.push_back(Line{out.px+lm.wPct(10), curY, out.px+lm.rightPanelW()-lm.wPct(10), curY, 0.24,0.25,0.30,1});
    curY -= lm.gapL();

    if (editor.isSimRunning()) {
        out.isSimRunning = true;
        out.curY = curY;
        return out;
    }

    auto* design = editor.getDesign();
    auto* simParams = editor.getSimParams();
    SelType st = editor.getSelType();

    auto fieldRectAt = [&](double labelY)->UIRect{
        return UIRect{out.px+lm.wPct(100), labelY-lm.hPct(2), lm.rightPanelW()-lm.wPct(120), lm.fieldH()};
    };
    auto addField = [&](const std::string& name, const std::string& label, double labelY, const std::string& value, int pid, double labelXOff){
        UIRect r = fieldRectAt(labelY);
        out.fields.push_back(Field{name, label, r, value, pid, out.px+labelXOff, labelY});
        // also add static label for field
        out.statics.push_back(StaticText{label, out.px+labelXOff, labelY, lm.fontSmall(), 0.7,0.71,0.76});
    };

    if (st == SelType::None) {
        out.statics.push_back(StaticText{"Robot: " + (design?design->name:""), out.px+lm.wPct(10), curY, lm.fontMedium(), 0.85,0.86,0.9});
        curY -= lm.gapL();
        addField("gravityY", "Gravity Y:", curY, design?fmt(design->gravity.y,2):"0", -1, lm.wPct(10));
        curY -= lm.gapXL();
        out.statics.push_back(StaticText{"File: " + editor.getFilename(), out.px+lm.wPct(10), curY, lm.fontSmall(), 0.6,0.62,0.68});
        curY -= lm.gapL();
        // Body Parts header
        out.headers.push_back(Header{UIRect{out.px+lm.wPct(8), curY-lm.hPct(4), lm.rightPanelW()-lm.wPct(16), lm.hPct(16)}, "Body Parts ("+std::to_string(design?design->parts.size():0)+")", out.px+lm.wPct(14), curY});
        curY -= lm.gapL();
        if (design && curY > lm.statusH()+lm.hPct(40)){
            for (auto& p : design->parts){
                UIRect row{out.px+lm.wPct(10), curY-lm.hPct(2), lm.rightPanelW()-lm.wPct(20), lm.hPct(16)};
                out.rows.push_back(ListRow{row, p.id, SelType::Part, std::to_string(p.id)+": "+p.name+" ["+(p.shape==DesignPart::Box?"BOX":"CIRC")+"]"});
                curY -= lm.gapL();
                if (curY < lm.statusH()+lm.hPct(30)) break;
            }
        }
        curY -= lm.gapS();
        if (curY > lm.statusH()+lm.hPct(40) && design){
            out.headers.push_back(Header{UIRect{out.px+lm.wPct(8), curY-lm.hPct(4), lm.rightPanelW()-lm.wPct(16), lm.hPct(16)}, "Hinges ("+std::to_string(design->joints.size())+")", out.px+lm.wPct(14), curY});
            curY -= lm.gapL();
            if (curY > lm.statusH()+lm.hPct(40)){
                for (auto& j : design->joints){
                    UIRect row{out.px+lm.wPct(10), curY-lm.hPct(2), lm.rightPanelW()-lm.wPct(20), lm.hPct(16)};
                    std::ostringstream oss; oss<<"#"<<j.id<<"  "<<j.bodyA<<" <-> "<<j.bodyB<<"  @("<<std::fixed<<std::setprecision(1)<<j.anchor.x<<","<<j.anchor.y<<")";
                    out.rows.push_back(ListRow{row, j.id, SelType::Joint, oss.str()});
                    curY -= lm.gapL();
                    if (curY < lm.statusH()+lm.hPct(30)) break;
                }
            }
            curY -= lm.gapS();
        }
        if (curY > lm.statusH()+lm.hPct(40) && design){
            out.headers.push_back(Header{UIRect{out.px+lm.wPct(8), curY-lm.hPct(4), lm.rightPanelW()-lm.wPct(16), lm.hPct(16)}, "Thrusters ("+std::to_string(design->thrusters.size())+")", out.px+lm.wPct(14), curY});
            curY -= lm.gapL();
            if (curY > lm.statusH()+lm.hPct(40)){
                for (auto& t : design->thrusters){
                    UIRect row{out.px+lm.wPct(10), curY-lm.hPct(2), lm.rightPanelW()-lm.wPct(20), lm.hPct(16)};
                    std::ostringstream oss; oss<<"#"<<t.id<<" on "<<t.body<<"  off("<<std::fixed<<std::setprecision(1)<<t.localOffset.x<<","<<t.localOffset.y<<")";
                    out.rows.push_back(ListRow{row, t.id, SelType::Thruster, oss.str()});
                    curY -= lm.gapL();
                    if (curY < lm.statusH()+lm.hPct(30)) break;
                }
            }
            curY -= lm.gapS();
        }
        if (curY > lm.statusH()+lm.hPct(40) && design){
            out.headers.push_back(Header{UIRect{out.px+lm.wPct(8), curY-lm.hPct(4), lm.rightPanelW()-lm.wPct(16), lm.hPct(16)}, "Sensors ("+std::to_string(design->sensors.size())+")", out.px+lm.wPct(14), curY});
            curY -= lm.gapL();
            if (curY > lm.statusH()+lm.hPct(40)){
                for (auto& s : design->sensors){
                    std::ostringstream oss; oss<<"#"<<s.id<<" on "<<s.body<<"  off("<<std::fixed<<std::setprecision(1)<<s.localOffset.x<<","<<s.localOffset.y<<")  r="<<fmt(s.radius,2);
                    UIRect row{out.px+lm.wPct(10), curY-lm.hPct(2), lm.rightPanelW()-lm.wPct(20), lm.hPct(16)};
                    out.rows.push_back(ListRow{row, s.id, SelType::Sensor, oss.str()});
                    curY -= lm.gapL();
                    if (curY < lm.statusH()+lm.hPct(30)) break;
                }
            }
            curY -= lm.gapS();
        }
        curY -= lm.gapXS();
        out.headers.push_back(Header{UIRect{out.px+lm.wPct(8), curY-lm.hPct(4), lm.rightPanelW()-lm.wPct(16), lm.hPct(16)}, "Simulation Params", out.px+lm.wPct(14), curY});
        curY -= lm.gapL();
        // Strategy selector
        {
            std::string stratLabel = simParams ? std::string("Strategy: ") + strategyName(simParams->strategy) : "Strategy: NEAT";
            UIRect stratRect{out.px+lm.wPct(12), curY-lm.hPct(2), lm.rightPanelW()-lm.wPct(24), lm.hPct(16)};
            out.buttons.push_back(Button{"strategyToggle", stratLabel, stratRect});
        }
        curY -= lm.gapL() + lm.gapS();
        addField("simPop", "Population:", curY, std::to_string(simParams?simParams->population:0), -1, lm.wPct(12));
        curY -= lm.gapL();
        addField("simDuration", "Duration:", curY, simParams?fmt(simParams->duration,1):"0", -1, lm.wPct(12));
        curY -= lm.gapL();
        addField("simTimeStep", "Time Step:", curY, simParams?fmt(simParams->timeStep,3):"0", -1, lm.wPct(12));
        curY -= lm.gapL();
        addField("simGenerations", "Generations:", curY, std::to_string(simParams?simParams->generations:0), -1, lm.wPct(12));
        curY -= lm.gapL();

        bool isNEAT = !simParams || simParams->strategy == EvoStrategyType::NEAT;
        if (isNEAT) {
            out.statics.push_back(StaticText{"NEAT Settings", out.px+lm.wPct(10), curY, lm.fontSmall(), 0.8,0.82,0.9});
            curY -= lm.gapM();
            addField("simMutation", "Mutation:", curY, simParams?fmt(simParams->mutationChance,2):"0", -1, lm.wPct(12));
            curY -= lm.gapL();
            addField("simBreedPct", "Breed %:", curY, simParams?fmt(simParams->percentBreeding,2):"0", -1, lm.wPct(12));
            curY -= lm.gapL();
            addField("simBreedPool", "Pool %:", curY, simParams?fmt(simParams->breedingPoolPct,2):"0", -1, lm.wPct(12));
            curY -= lm.gapL();
            {
                UIRect tog{out.px+lm.wPct(12), curY-lm.hPct(2), lm.rightPanelW()/2 - lm.wPct(14), lm.hPct(14)};
                out.buttons.push_back(Button{"elitismToggle", simParams&&simParams->elitism?"Elitism: On":"Elitism: Off", tog});
                UIRect info{out.px+lm.rightPanelW()/2 + lm.wPct(2), curY-lm.hPct(2), lm.rightPanelW()/2 - lm.wPct(14), lm.hPct(14)};
                // info static about speciation
                out.statics.push_back(StaticText{"k-means speciation", info.x+lm.wPct(2), curY, lm.fontTiny(), 0.5,0.51,0.55});
            }
            curY -= lm.gapL();
        } else {
            out.statics.push_back(StaticText{"OpenAI-ES Settings", out.px+lm.wPct(10), curY, lm.fontSmall(), 0.8,0.82,0.9});
            curY -= lm.gapM();
            addField("esLearningRate", "Learn Rate:", curY, simParams?fmt(simParams->esLearningRate,3):"0", -1, lm.wPct(12));
            curY -= lm.gapL();
            addField("esSigma", "Sigma:", curY, simParams?fmt(simParams->esSigma,3):"0", -1, lm.wPct(12));
            curY -= lm.gapL();
            addField("esWeightDecay", "Weight Decay:", curY, simParams?fmt(simParams->esWeightDecay,3):"0", -1, lm.wPct(12));
            curY -= lm.gapL();
            addField("esHiddenSize", "Hidden Size:", curY, simParams?std::to_string(simParams->esHiddenSize):"32", -1, lm.wPct(12));
            curY -= lm.gapL();
            // Toggles row 1: Mirrored / Adam
            {
                UIRect t1{out.px+lm.wPct(12), curY-lm.hPct(2), (lm.rightPanelW()-lm.wPct(28))/2, lm.hPct(14)};
                out.buttons.push_back(Button{"esMirroredToggle", simParams&&simParams->esMirrored?"Mirrored: On":"Mirrored: Off", t1});
                UIRect t2{out.px+lm.wPct(12)+(lm.rightPanelW()-lm.wPct(24))/2 + lm.wPct(4), curY-lm.hPct(2), (lm.rightPanelW()-lm.wPct(28))/2, lm.hPct(14)};
                out.buttons.push_back(Button{"esAdamToggle", simParams&&simParams->esUseAdam?"Adam: On":"SGD", t2});
            }
            curY -= lm.gapL();
            {
                UIRect t3{out.px+lm.wPct(12), curY-lm.hPct(2), lm.rightPanelW()-lm.wPct(24), lm.hPct(14)};
                out.buttons.push_back(Button{"esRankNormToggle", simParams&&simParams->esRankNorm?"RankNorm: On":"RankNorm: Off", t3});
            }
            curY -= lm.gapL();
            // small hint
            out.statics.push_back(StaticText{"MLP: in -> hidden(tanh) -> out(tanh)", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.5,0.51,0.55});
            curY -= lm.gapM();
        }

        curY -= lm.gapS();
        {
            UIRect tog{out.px+lm.wPct(12), curY-lm.hPct(2), lm.rightPanelW()-lm.wPct(24), lm.hPct(16)};
            out.buttons.push_back(Button{"modeToggle", simParams&&simParams->useEvolution?"Mode: Evolution":"Mode: Single Test", tog});
        }
        out.curY = curY;
        return out;
    } else if (st == SelType::Part) {
        auto* p = design ? design->findPart(editor.getSelId()) : nullptr;
        if (!p) { out.curY = curY; return out; }
        out.statics.push_back(StaticText{"Robot > Part", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapM();
        out.statics.push_back(StaticText{std::to_string(p->id)+": "+p->name, out.px+lm.wPct(10), curY, lm.fontMedium(), 0.95,0.96,0.85});
        curY -= lm.gapL();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(8), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(8), 0.25,0.26,0.32,1});
        out.statics.push_back(StaticText{"Shape:", out.px+lm.wPct(10), curY, lm.fontSmall(), 0.7,0.71,0.76});
        // Shape value at px+100
        out.statics.push_back(StaticText{p->shape==DesignPart::Box?"Box":"Circle", out.px+lm.wPct(100), curY, lm.fontBody(), 0.9,0.92,0.95});
        {
            UIRect tog{out.px+lm.wPct(160), curY-lm.hPct(2), lm.wPct(50), lm.hPct(14)};
            out.buttons.push_back(Button{"toggleShape", "Toggle", tog});
        }
        curY -= lm.gapL();
        out.statics.push_back(StaticText{"Transform", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapS();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(6), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(6), 0.20,0.21,0.27,1});
        curY -= lm.gapS();
        addField("partPosX", "Pos X:", curY, fmt(p->pos.x,2), p->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("partPosY", "Pos Y:", curY, fmt(p->pos.y,2), p->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("partAngle", "Angle:", curY, fmt(p->angle,2), p->id, lm.wPct(12));
        curY -= lm.gapXL();
        out.statics.push_back(StaticText{"Physics", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapS();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(6), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(6), 0.20,0.21,0.27,1});
        curY -= lm.gapS();
        addField("partMass", "Mass:", curY, fmt(p->mass,2), p->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("partFriction", "Friction:", curY, fmt(p->friction,2), p->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("partRestitution", "Restitution:", curY, fmt(p->restitution,2), p->id, lm.wPct(12));
        curY -= lm.gapXL();
        out.statics.push_back(StaticText{"Size", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapS();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(6), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(6), 0.20,0.21,0.27,1});
        curY -= lm.gapS();
        if (p->shape == DesignPart::Box){
            addField("partWidth", "Width:", curY, fmt(p->width,2), p->id, lm.wPct(12));
            curY -= lm.gapL();
            addField("partHeight", "Height:", curY, fmt(p->height,2), p->id, lm.wPct(12));
            curY -= lm.gapL();
        } else {
            addField("partRadius", "Radius:", curY, fmt(p->radius,2), p->id, lm.wPct(12));
            curY -= lm.gapL();
        }
        curY -= lm.gapS();
        {
            UIRect delR{out.px+lm.wPct(12), curY-lm.hPct(6), lm.rightPanelW()-lm.wPct(24), lm.hPct(18)};
            out.buttons.push_back(Button{"deletePart", "Delete Part", delR});
        }
        out.curY = curY;
        return out;
    } else if (st == SelType::MultiPart) {
        out.statics.push_back(StaticText{"Robot > Multi-Select", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapM();
        out.statics.push_back(StaticText{std::to_string(editor.getMultiSelectedIds().size())+" parts selected", out.px+lm.wPct(10), curY, lm.fontMedium(), 0.95,0.96,0.85});
        curY -= lm.gapL();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(8), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(8), 0.25,0.26,0.32,1});
        out.statics.push_back(StaticText{"Bulk edit:", out.px+lm.wPct(10), curY, lm.fontSmall(), 0.85,0.86,0.92});
        curY -= lm.gapL();
        addField("multiMass", "Mass:", curY, "", -1, lm.wPct(12));
        // hint "(set all)" will be drawn in panel directly
        curY -= lm.gapL();
        addField("multiFriction", "Friction:", curY, "", -1, lm.wPct(12));
        curY -= lm.gapL();
        {
            UIRect delR{out.px+lm.wPct(12), curY-lm.hPct(6), lm.rightPanelW()-lm.wPct(24), lm.hPct(18)};
            out.buttons.push_back(Button{"deleteMulti", "Delete Selected ("+std::to_string(editor.getMultiSelectedIds().size())+")", delR});
        }
        curY -= lm.gapS();
        out.statics.push_back(StaticText{"Drag to move together", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapM();
        out.statics.push_back(StaticText{"Shift+click to toggle", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        out.curY = curY;
        return out;
    } else if (st == SelType::Joint) {
        auto* j = design ? design->findJoint(editor.getSelId()) : nullptr;
        if (!j) { out.curY = curY; return out; }
        out.statics.push_back(StaticText{"Robot > Joint", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapM();
        out.statics.push_back(StaticText{"Joint #" + std::to_string(j->id), out.px+lm.wPct(10), curY, lm.fontMedium(), 0.95,0.96,0.85});
        curY -= lm.gapL();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(8), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(8), 0.25,0.26,0.32,1});
        out.statics.push_back(StaticText{"Connections", out.px+lm.wPct(10), curY, lm.fontSmall(), 0.85,0.86,0.92});
        curY -= lm.gapM();
        out.statics.push_back(StaticText{"Body A:", out.px+lm.wPct(12), curY, lm.fontSmall(), 0.7,0.71,0.76});
        out.statics.push_back(StaticText{std::to_string(j->bodyA), out.px+lm.wPct(100), curY, lm.fontBody(), 0.9,0.92,0.95});
        curY -= lm.gapL();
        out.statics.push_back(StaticText{"Body B:", out.px+lm.wPct(12), curY, lm.fontSmall(), 0.7,0.71,0.76});
        out.statics.push_back(StaticText{std::to_string(j->bodyB), out.px+lm.wPct(100), curY, lm.fontBody(), 0.9,0.92,0.95});
        curY -= lm.gapXL();
        out.statics.push_back(StaticText{"Anchor", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapM();
        addField("jointAx", "X:", curY, fmt(j->anchor.x,2), j->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("jointAy", "Y:", curY, fmt(j->anchor.y,2), j->id, lm.wPct(12));
        curY -= lm.gapXL();
        out.statics.push_back(StaticText{"Motor", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapM();
        addField("jointMaxForce", "Max Force:", curY, fmt(j->maxForce,1), j->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("jointMaxSpeed", "Max Speed:", curY, fmt(j->maxMotorSpeed,1), j->id, lm.wPct(12));
        curY -= lm.gapL();
        out.statics.push_back(StaticText{"Enabled:", out.px+lm.wPct(12), curY, lm.fontSmall(), 0.7,0.71,0.76});
        {
            UIRect t{out.px+lm.wPct(100), curY-lm.hPct(2), lm.wPct(50), lm.hPct(14)};
            out.buttons.push_back(Button{"jointMotorToggle", j->motorEnabled?"Yes":"No", t});
        }
        curY -= lm.gapXL();
        out.statics.push_back(StaticText{"Drag anchor in canvas to move", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapL();
        {
            UIRect delR{out.px+lm.wPct(12), curY-lm.hPct(6), lm.rightPanelW()-lm.wPct(24), lm.hPct(18)};
            out.buttons.push_back(Button{"deleteJoint", "Delete Joint", delR});
        }
        out.curY = curY;
        return out;
    } else if (st == SelType::Thruster) {
        auto* t = design ? design->findThruster(editor.getSelId()) : nullptr;
        if (!t) { out.curY = curY; return out; }
        out.statics.push_back(StaticText{"Robot > Thruster", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapM();
        out.statics.push_back(StaticText{"Thruster #" + std::to_string(t->id), out.px+lm.wPct(10), curY, lm.fontMedium(), 0.95,0.96,0.85});
        curY -= lm.gapL();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(8), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(8), 0.25,0.26,0.32,1});
        out.statics.push_back(StaticText{"Body:", out.px+lm.wPct(12), curY, lm.fontSmall(), 0.7,0.71,0.76});
        out.statics.push_back(StaticText{std::to_string(t->body), out.px+lm.wPct(100), curY, lm.fontBody(), 0.9,0.92,0.95});
        curY -= lm.gapL();
        out.statics.push_back(StaticText{"Offset (local)", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapM();
        addField("thrusterOffX", "Off X:", curY, fmt(t->localOffset.x,2), t->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("thrusterOffY", "Off Y:", curY, fmt(t->localOffset.y,2), t->id, lm.wPct(12));
        curY -= lm.gapXL();
        out.statics.push_back(StaticText{"Direction (local)", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapM();
        addField("thrusterDirX", "Dir X:", curY, fmt(t->localDirection.x,2), t->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("thrusterDirY", "Dir Y:", curY, fmt(t->localDirection.y,2), t->id, lm.wPct(12));
        curY -= lm.gapXL();
        addField("thrusterMaxForce", "Max Force:", curY, fmt(t->maxForce,1), t->id, lm.wPct(12));
        curY -= lm.gapXL();
        out.statics.push_back(StaticText{"Drag thruster point to move", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapL();
        {
            UIRect delR{out.px+lm.wPct(12), curY-lm.hPct(6), lm.rightPanelW()-lm.wPct(24), lm.hPct(18)};
            out.buttons.push_back(Button{"deleteThruster", "Delete Thruster", delR});
        }
        out.curY = curY;
        return out;
    } else if (st == SelType::Sensor) {
        auto* s = design ? design->findSensor(editor.getSelId()) : nullptr;
        if (!s) { out.curY = curY; return out; }
        out.statics.push_back(StaticText{"Robot > Sensor", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapM();
        out.statics.push_back(StaticText{"Sensor #" + std::to_string(s->id), out.px+lm.wPct(10), curY, lm.fontMedium(), 0.95,0.96,0.85});
        curY -= lm.gapL();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(8), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(8), 0.25,0.26,0.32,1});
        out.statics.push_back(StaticText{"Body:", out.px+lm.wPct(10), curY, lm.fontSmall(), 0.7,0.71,0.76});
        out.statics.push_back(StaticText{std::to_string(s->body), out.px+lm.wPct(100), curY, lm.fontBody(), 0.9,0.92,0.95});
        curY -= lm.gapL();
        out.statics.push_back(StaticText{"Offset (local)", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapM();
        addField("sensorOffX", "Off X:", curY, fmt(s->localOffset.x,2), s->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("sensorOffY", "Off Y:", curY, fmt(s->localOffset.y,2), s->id, lm.wPct(12));
        curY -= lm.gapXL();
        addField("sensorRadius", "Radius:", curY, fmt(s->radius,2), s->id, lm.wPct(12));
        curY -= lm.gapXL();
        out.statics.push_back(StaticText{"Drag sensor point to move", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapL();
        {
            UIRect delR{out.px+lm.wPct(12), curY-lm.hPct(6), lm.rightPanelW()-lm.wPct(24), lm.hPct(18)};
            out.buttons.push_back(Button{"deleteSensor", "Delete Sensor", delR});
        }
        out.curY = curY;
        return out;
    }
    out.curY = curY;
    return out;
}

} // namespace mech
