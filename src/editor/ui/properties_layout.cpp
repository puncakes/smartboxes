#include "editor/ui/properties_layout.h"
#include "editor/editor.h"
#include "editor/robot_design.h"
#include <sstream>
#include <functional>
#include <iomanip>
#include <cmath>
#include <algorithm>
#include "editor/ui_text.h"

namespace mech {

std::string PropertiesLayout::fmt(double v, int prec){
    std::ostringstream oss; oss<<std::fixed<<std::setprecision(prec)<<v;
    return oss.str();
}

// Display name of a part ("part<id>" if unnamed / missing).
static std::string partName(const RobotDesign* d, int id){
    const DesignPart* p = d ? d->findPart(id) : nullptr;
    if (!p) return "?" + std::to_string(id);
    return p->name.empty() ? "part" + std::to_string(id) : p->name;
}

PropertiesLayout::Layout PropertiesLayout::build(const LayoutMetrics& lm, Editor& editor, RightTab tab,
                                                 double scroll, const std::map<std::string,bool>& collapsed) {
    Layout out = buildUnclipped(lm, editor, tab, scroll, collapsed);
    out.contentH = std::max(0.0, out.startY - out.curY + lm.gapL());
    // Keep only what lies inside the clip rect (like RenderPanelLayout).
    const UIRect& c = out.clip;
    const double cTop = c.y + c.h;
    auto inRect = [&](const UIRect& r){ return r.y >= c.y && r.y + r.h <= cTop; };
    auto inY = [&](double y, double h){ return y >= c.y && y + h <= cTop; };
    auto erase = [](auto& v, auto pred){ v.erase(std::remove_if(v.begin(), v.end(), pred), v.end()); };
    erase(out.fields,  [&](const Field& f){ return !inRect(f.rect); });
    erase(out.buttons, [&](const Button& b){ return !inRect(b.rect); });
    erase(out.rows,    [&](const ListRow& r){ return !inRect(r.rect); });
    erase(out.headers, [&](const Header& h){ return !inRect(h.bgRect); });
    erase(out.statics, [&](const StaticText& t){ return !inY(t.y, 7.0 * (t.fontScale != 0 ? t.fontScale : lm.fontBody())); });
    erase(out.lines,   [&](const Line& l){ return !inY(std::min(l.y0, l.y1), std::fabs(l.y1 - l.y0)); });
    return out;
}

PropertiesLayout::Layout PropertiesLayout::buildUnclipped(const LayoutMetrics& lm, Editor& editor, RightTab tab,
                                                          double scroll, const std::map<std::string,bool>& collapsed) {
    Layout out;
    out.px = lm.rightPanelX0();
    out.pyTop = lm.rightContentTop();
    const double clipBottom = lm.statusH() + lm.hPct(4);
    out.clip = UIRect{out.px, clipBottom, lm.rightPanelW(), out.pyTop - lm.gapXS() - clipBottom};
    double curY = out.pyTop - lm.gapL() + scroll;
    out.startY = curY;
    out.isSimRunning = editor.isSimRunning();

    auto* design = editor.getDesign();
    auto* simParams = editor.getSimParams();
    SelType st = editor.getSelType();

    auto fieldRectAt = [&](double labelY)->UIRect{
        return UIRect{out.px+lm.wPct(100), labelY-lm.hPct(2), lm.rightPanelW()-lm.wPct(120), lm.fieldH()};
    };
    auto addField = [&](const std::string& name, const std::string& label, double labelY, const std::string& value, int pid, double labelXOff){
        UIRect r = fieldRectAt(labelY);
        out.fields.push_back(Field{name, label, r, value, pid, out.px+labelXOff, labelY});
        out.statics.push_back(StaticText{label, out.px+labelXOff, labelY, lm.fontSmall(), 0.7,0.71,0.76});
    };
    auto note = [&](const std::string& text){
        out.statics.push_back(StaticText{text, out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapM();
    };
    auto fullButton = [&](const std::string& id, const std::string& label){
        UIRect r{out.px+lm.wPct(12), curY-lm.hPct(2), lm.rightPanelW()-lm.wPct(24), lm.hPct(14)};
        out.buttons.push_back(Button{id, label, r});
        curY -= lm.gapL();
    };
    // Toggle/cycle button handled by Editor::designAction ("act:<name>").
    auto actButton = [&](const std::string& name, const std::string& label){ fullButton("act:" + name, label); };
    // Network cost of the selected item.
    auto ioNote = [&](int in, int outs){
        note("Network: +" + std::to_string(in) + " input" + (in==1?"":"s") + ", +" +
             std::to_string(outs) + " output" + (outs==1?"":"s"));
    };
    // Parent selector: "Label  [Name (#id)  v]" plus, when open, an inline list
    // of parts (and "Pick on canvas"). `other` (joint's other body) is greyed out.
    auto parentRow = [&](const std::string& slot, const std::string& label, int partId, int other){
        out.statics.push_back(StaticText{label, out.px+lm.wPct(12), curY, lm.fontSmall(), 0.7,0.71,0.76});
        const bool open = editor.parentChooserSlot() == slot;
        UIRect r{out.px+lm.wPct(100), curY-lm.hPct(2), lm.rightPanelW()-lm.wPct(112), lm.hPct(14)};
        out.buttons.push_back(Button{"act:parentOpen:" + slot,
                                     partName(design, partId) + " (#" + std::to_string(partId) + ")" + (open ? "  ^" : "  v"), r});
        curY -= lm.gapL();
        if (!open) return;
        const double x0 = out.px+lm.wPct(100), w = lm.rightPanelW()-lm.wPct(112);
        out.buttons.push_back(Button{"act:pickParent:" + slot, "Pick on canvas...", UIRect{x0, curY-lm.hPct(2), w, lm.hPct(14)}});
        curY -= lm.gapL();
        for (auto& p : design->parts) {
            const std::string name = partName(design, p.id) + " (#" + std::to_string(p.id) + ")";
            if (p.id == other) {
                out.statics.push_back(StaticText{name + "  (other end)", x0 + lm.wPct(4), curY, lm.fontSmall(), 0.45,0.46,0.5});
            } else {
                out.buttons.push_back(Button{"act:parent:" + slot + ":" + std::to_string(p.id), name, UIRect{x0, curY-lm.hPct(2), w, lm.hPct(14)}});
            }
            curY -= lm.gapL();
        }
        curY -= lm.gapXS();
    };
    // Collapsible section header; returns true when open. Sections with more
    // than `autoCollapse` items start collapsed until toggled.
    auto section = [&](const std::string& id, const std::string& title, int count = -1, int autoCollapse = 1000)->bool{
        bool open = count < 0 || count <= autoCollapse;
        auto it = collapsed.find(id);
        if (it != collapsed.end()) open = !it->second;
        std::string text = std::string(open ? "- " : "+ ") + title + (count >= 0 ? " (" + std::to_string(count) + ")" : "");
        Header h{UIRect{out.px+lm.wPct(8), curY-lm.hPct(4), lm.rightPanelW()-lm.wPct(16), lm.hPct(16)}, text, out.px+lm.wPct(14), curY};
        h.id = id; h.open = open;
        out.headers.push_back(h);
        curY -= lm.gapL();
        return open;
    };
    auto finish = [&](){ out.curY = curY; return out; };

    // ===================================================================
    // Train tab: evolution settings, or live stats while running
    // ===================================================================
    if (tab == RightTab::Train) {
        const SimulationRunner* runner = editor.getSimRunner();
        if (out.isSimRunning && runner) {
            auto line = [&](const std::string& t, double fs, double r, double g, double b){
                out.statics.push_back(StaticText{t, out.px+lm.wPct(10), curY, fs, r,g,b}); curY -= lm.gapL();
            };
            std::string stratName = runner->isPlayback() ? "Playback" : runner->strategy() ? runner->strategy()->name() : "NEAT";
            line(stratName + " Gen " + std::to_string(runner->generation()), lm.fontMedium(), 0.65,0.85,0.55);
            std::ostringstream b; b<<std::fixed<<std::setprecision(3);
            if (runner->champion()) b<<(runner->usesValidation() ? "Champion (valid.): " : "Champion: ")<<runner->championFitness()<<"  gen "<<runner->championGeneration();
            else b<<"Champion: -";
            line(b.str(), lm.fontBody(), 0.85,0.85,0.9);
            std::string tname = runner->terrain().name;
            if (runner->usesValidation()) tname += "  diff " + fmt(runner->currentDifficulty(),2);
            line("Terrain: " + tname, lm.fontSmall(), 0.6,0.75,0.85);
            line("Pop: " + std::to_string(runner->population().size()) + "  Time: " + fmt(runner->genTime(),2), lm.fontBody(), 0.7,0.7,0.75);
            int dead = 0;
            for (auto& r : runner->population()) if (editor.isRobotDead(r)) ++dead;
            line("Dead: " + std::to_string(dead) + " / " + std::to_string(runner->population().size()), lm.fontBody(), 0.75,0.55,0.52);
            curY -= lm.gapS();
            note("Space = stop   R = reset");
            note("Save it: Simulate > Save Best Network");
            return finish();
        }
        if (section("sim", "Simulation")) {
            fullButton("strategyToggle", simParams ? std::string("Strategy: ") + strategyName(simParams->strategy) : "Strategy: NEAT");
            curY -= lm.gapS();
            addField("simPop", "Population:", curY, std::to_string(simParams?simParams->population:0), -1, lm.wPct(12)); curY -= lm.gapL();
            addField("simDuration", "Duration:", curY, simParams?fmt(simParams->duration,1):"0", -1, lm.wPct(12)); curY -= lm.gapL();
            addField("simTimeStep", "Time Step:", curY, simParams?fmt(simParams->timeStep,3):"0", -1, lm.wPct(12)); curY -= lm.gapL();
            addField("simGenerations", "Generations:", curY, std::to_string(simParams?simParams->generations:0), -1, lm.wPct(12)); curY -= lm.gapL();
        }
        curY -= lm.gapXS();
        bool isNEAT = !simParams || simParams->strategy == EvoStrategyType::NEAT;
        if (isNEAT) {
            if (section("neat", "NEAT Settings")) {
                fullButton("elitismToggle", simParams&&simParams->elitism?"Elitism: On":"Elitism: Off");
                note("k-means speciation");
                // Breeding fine-tuning: collapsed until opened (the defaults work well).
                if (section("neatAdvanced", "Advanced breeding", 3, 0)) {
                    addField("simMutation", "Mutation:", curY, simParams?fmt(simParams->mutationChance,2):"1", -1, lm.wPct(12)); curY -= lm.gapL();
                    addField("simBreedPct", "Crossover:", curY, simParams?fmt(simParams->percentBreeding,2):"0.7", -1, lm.wPct(12)); curY -= lm.gapL();
                    addField("simBreedPool", "Parent pool:", curY, simParams?fmt(simParams->breedingPoolPct,2):"0.5", -1, lm.wPct(12)); curY -= lm.gapL();
                    note("Fractions 0-1. Defaults: 1, 0.7, 0.5");
                }
            }
        } else if (section("es", "OpenAI-ES Settings")) {
            addField("esLearningRate", "Learn Rate:", curY, simParams?fmt(simParams->esLearningRate,3):"0", -1, lm.wPct(12)); curY -= lm.gapL();
            addField("esSigma", "Sigma:", curY, simParams?fmt(simParams->esSigma,3):"0", -1, lm.wPct(12)); curY -= lm.gapL();
            addField("esWeightDecay", "Weight Decay:", curY, simParams?fmt(simParams->esWeightDecay,3):"0", -1, lm.wPct(12)); curY -= lm.gapL();
            addField("esHiddenSize", "Hidden Size:", curY, simParams?std::to_string(simParams->esHiddenSize):"32", -1, lm.wPct(12)); curY -= lm.gapL();
            {
                double w = (lm.rightPanelW()-lm.wPct(28))/2;
                out.buttons.push_back(Button{"esMirroredToggle", simParams&&simParams->esMirrored?"Mirrored: On":"Mirrored: Off", UIRect{out.px+lm.wPct(12), curY-lm.hPct(2), w, lm.hPct(14)}});
                out.buttons.push_back(Button{"esAdamToggle", simParams&&simParams->esUseAdam?"Adam: On":"SGD", UIRect{out.px+lm.wPct(16)+w, curY-lm.hPct(2), w, lm.hPct(14)}});
                curY -= lm.gapL();
            }
            fullButton("esRankNormToggle", simParams&&simParams->esRankNorm?"RankNorm: On":"RankNorm: Off");
            note("MLP: in -> hidden(tanh) -> out(tanh)");
        }
        curY -= lm.gapXS();
        if (section("fitness", "Fitness")) {
            if (simParams) {
                std::string f = simParams->fitness.formula();
                if (simParams->fitness.stopScoringOnFall) f += "  [stop on fall]";
                // Wrap the formula over a few lines at term boundaries.
                const double maxW = lm.rightPanelW() - lm.wPct(24);
                std::string line;
                std::istringstream ss(f);
                std::string word;
                int lines = 0;
                while (ss >> word && lines < 6) {
                    std::string cand = line.empty() ? word : line + " " + word;
                    if (!line.empty() && measureText(cand, lm.fontTiny()) > maxW) { note(line); line = word; ++lines; }
                    else line = cand;
                }
                if (!line.empty() && lines < 6) note(line);
            }
            curY -= lm.gapXS();
            fullButton("openFitness", "Edit Fitness Function...");
        }
        if (const SimulationRunner* r = editor.getSimRunner(); r && r->hasSeedNetwork()) {
            curY -= lm.gapXS();
            if (section("seed", "Loaded Network")) {
                note(r->seedInfo().path.empty() ? "(unsaved)" : r->seedInfo().path);
                note("Run seeds evolution from it");
                fullButton("clearSeed", "Clear Loaded Network");
            }
        }
        return finish();
    }

    // ===================================================================
    // Terrain tab
    // ===================================================================
    if (tab == RightTab::Terrain) {
        const TerrainDesign& t = editor.terrain();
        out.statics.push_back(StaticText{t.name, out.px+lm.wPct(10), curY, lm.fontMedium(), 0.95,0.96,0.85});
        curY -= lm.gapL();
        if (out.isSimRunning) {
            note("Simulation running: terrain edits apply");
            note("to the next run.");
            return finish();
        }
        if (section("gen", "Generator")) {
            std::string typeLabel = std::string("Type: ") + (t.generator.enabled ? terrainGenTypeName(t.generator.type) : (t.name == "Flat" ? "flat" : "custom"));
            double w = (lm.rightPanelW()-lm.wPct(28))/2;
            out.buttons.push_back(Button{"terrainTypeCycle", typeLabel, UIRect{out.px+lm.wPct(12), curY-lm.hPct(2), w, lm.hPct(14)}});
            if (t.generator.enabled)
                out.buttons.push_back(Button{"terrainNewSeed", "New Seed", UIRect{out.px+lm.wPct(16)+w, curY-lm.hPct(2), w, lm.hPct(14)}});
            curY -= lm.gapL();
            if (t.generator.enabled) {
                addField("terrainSeed", "Seed:", curY, std::to_string(t.generator.seed), -1, lm.wPct(12)); curY -= lm.gapL();
                addField("terrainDifficulty", "Difficulty:", curY, fmt(t.generator.difficulty,2), -1, lm.wPct(12)); curY -= lm.gapL();
                addField("terrainLength", "Length (m):", curY, fmt(t.generator.length,0), -1, lm.wPct(12)); curY -= lm.gapL();
                fullButton("terrainRandomToggle", editor.terrainRandomize() ? "Training: new seed each gen" : "Training: this terrain only");
            } else {
                note("Click Type to pick a generator.");
            }
        }
        curY -= lm.gapXS();
        if (section("course", "Course")) {
            addField("tSpawnX", "Spawn X:", curY, fmt(t.spawnX,2), -1, lm.wPct(12)); curY -= lm.gapL();
            if (t.hasFinish()) { addField("tFinishX", "Finish X:", curY, fmt(t.finishX,2), -1, lm.wPct(12)); curY -= lm.gapL(); }
            addField("tKillY", "Kill Y:", curY, fmt(t.killY,2), -1, lm.wPct(12)); curY -= lm.gapL();
            if (!t.hasFinish()) fullButton("addFinish", "Add Finish Line");
        }
        curY -= lm.gapXS();
        if (section("geom", "Geometry")) {
            fullButton("terrainEditToggle", editor.terrainEditMode() ? "Editing geometry (Tab to stop)" : "Edit geometry [Tab]");
            if (editor.terrainEditMode()) {
                const auto ts = editor.terrainSelType();
                const int a = editor.terrainSelA(), b = editor.terrainSelB();
                if (ts == Editor::TerrainSel::Obstacle && a >= 0 && a < (int)t.obstacles.size()) {
                    const auto& o = t.obstacles[a];
                    out.statics.push_back(StaticText{"Obstacle #" + std::to_string(a), out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
                    curY -= lm.gapL();
                    addField("tObsX", "X:", curY, fmt(o.pos.x,2), -1, lm.wPct(12)); curY -= lm.gapL();
                    addField("tObsY", "Y:", curY, fmt(o.pos.y,2), -1, lm.wPct(12)); curY -= lm.gapL();
                    addField("tObsW", "Width:", curY, fmt(o.w,2), -1, lm.wPct(12)); curY -= lm.gapL();
                    addField("tObsH", "Height:", curY, fmt(o.h,2), -1, lm.wPct(12)); curY -= lm.gapL();
                    addField("tObsAngle", "Angle (deg):", curY, fmt(o.angle*180.0/M_PI,1), -1, lm.wPct(12)); curY -= lm.gapL();
                    addField("tObsFriction", "Friction:", curY, fmt(o.friction,2), -1, lm.wPct(12)); curY -= lm.gapL();
                } else if (ts == Editor::TerrainSel::Vertex && a >= 0 && a < (int)t.surfaces.size() && b >= 0 && b < (int)t.surfaces[a].points.size()) {
                    const auto& p = t.surfaces[a].points[b];
                    out.statics.push_back(StaticText{"Surface " + std::to_string(a) + ", vertex " + std::to_string(b), out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
                    curY -= lm.gapL();
                    addField("tVertX", "X:", curY, fmt(p.x,2), -1, lm.wPct(12)); curY -= lm.gapL();
                    addField("tVertY", "Y:", curY, fmt(p.y,2), -1, lm.wPct(12)); curY -= lm.gapL();
                    addField("tSurfFriction", "Friction:", curY, fmt(t.surfaces[a].friction,2), -1, lm.wPct(12)); curY -= lm.gapL();
                }
                fullButton("addObstacle", "Add Obstacle");
                note("Drag vertices, obstacles, markers");
                note("Shift+click surface: add vertex");
                note("Del: remove selection");
                note("Edits switch the generator off");
            } else {
                note(std::to_string(t.surfaces.size()) + " surfaces, " + std::to_string(t.obstacles.size()) + " obstacles");
            }
        }
        return finish();
    }

    // ===================================================================
    // Robot tab
    // ===================================================================
    if (out.isSimRunning) {
        out.statics.push_back(StaticText{"Robot: " + (design?design->name:""), out.px+lm.wPct(10), curY, lm.fontMedium(), 0.85,0.86,0.9});
        curY -= lm.gapL();
        note("Simulation running: the design is");
        note("locked. Stats are on the Train tab.");
        if (design) note(std::to_string(design->parts.size()) + " parts, " + std::to_string(design->joints.size()) + " hinges, " +
                         std::to_string(design->thrusters.size()) + " thrusters, " +
                         std::to_string(design->sensors.size() + design->raySensors.size()) + " sensors");
        return finish();
    }

    if (st == SelType::None) {
        out.statics.push_back(StaticText{"Robot: " + (design?design->name:""), out.px+lm.wPct(10), curY, lm.fontMedium(), 0.85,0.86,0.9});
        curY -= lm.gapL();
        addField("gravityY", "Gravity Y:", curY, design?fmt(design->gravity.y,2):"0", -1, lm.wPct(10));
        curY -= lm.gapL();
        fullButton("selfCollisionToggle", design && design->selfCollision ? "Self-collision: On" : "Self-collision: Off");
        out.statics.push_back(StaticText{"File: " + editor.displayFilename() + (editor.isDirty() ? " *" : ""), out.px+lm.wPct(10), curY, lm.fontSmall(), 0.6,0.62,0.68});
        curY -= lm.gapL();
        if (design) {
            const double rowW = lm.rightPanelW()-lm.wPct(20);
            // Structure tree: each part with its attachments, then the joints it
            // parents (it is body A) followed by the child part (body B), nested.
            const int nItems = (int)(design->parts.size() + design->joints.size() + design->thrusters.size() +
                                     design->sensors.size() + design->raySensors.size() + design->scanners.size());
            if (section("structure", "Structure", (int)design->parts.size(), 30)) {
                auto addTreeRow = [&](int depth, int id, SelType type, const std::string& label){
                    const double ind = lm.wPct(12) * depth;
                    out.rows.push_back(ListRow{UIRect{out.px+lm.wPct(10)+ind, curY-lm.hPct(2), rowW-ind, lm.hPct(16)}, id, type, label});
                    curY -= lm.gapL();
                };
                std::vector<int> visited;
                auto seen = [&](int id){ return std::find(visited.begin(), visited.end(), id) != visited.end(); };
                std::function<void(int,int)> visit = [&](int pid, int depth){
                    visited.push_back(pid);
                    addTreeRow(depth, pid, SelType::Part, partName(design, pid) + (pid == design->parts.front().id ? "  (chest)" : ""));
                    for (auto& t : design->thrusters) if (t.body == pid)
                        addTreeRow(depth+1, t.id, SelType::Thruster, t.mode == DesignThruster::Mode::Impulse ? "Jump pad" : "Thruster");
                    for (auto& s : design->sensors) if (s.body == pid)
                        addTreeRow(depth+1, s.id, SelType::Sensor, s.senseAccel && !s.senseForce && !s.senseSlope && !s.senseHeight &&
                                                                   s.grip == DesignSensor::Grip::None ? "Sensor (IMU)" : "Contact sensor");
                    for (auto& s : design->raySensors) if (s.body == pid)
                        addTreeRow(depth+1, s.id, SelType::RaySensor, "Rays x" + std::to_string(s.count));
                    for (auto& s : design->scanners) if (s.body == pid)
                        addTreeRow(depth+1, s.id, SelType::Scanner, "Scanner x" + std::to_string(s.count));
                    for (auto& j : design->joints) {
                        if (j.bodyA != pid) continue;
                        addTreeRow(depth+1, j.id, SelType::Joint, std::string(jointTypeName(j.type)) + " -> " + partName(design, j.bodyB));
                        if (!seen(j.bodyB) && design->findPart(j.bodyB)) visit(j.bodyB, depth+2);
                    }
                };
                for (auto& p : design->parts) if (!seen(p.id)) visit(p.id, 0);
                if (nItems == (int)design->parts.size()) note("Add hinges/sensors from the library.");
            }
            curY -= lm.gapXS();
            const BrainConfig& b = design->brain;
            if (section("brain", "Brain extras", -1)) {
                addField("brainClockCount", "Clocks:", curY, std::to_string(b.clockCount), -1, lm.wPct(12)); curY -= lm.gapL();
                if (b.clockCount > 0) {
                    addField("brainClockHz", "Clock Hz:", curY, fmt(b.clockHz,2), -1, lm.wPct(12)); curY -= lm.gapL();
                    actButton("clockEvolve", b.clockEvolve ? "Clock rate: evolved" : "Clock rate: fixed");
                }
                addField("brainMemory", "Memory:", curY, std::to_string(b.memoryCells), -1, lm.wPct(12)); curY -= lm.gapL();
                actButton("goalCompass", b.goalCompass ? "Goal compass: On" : "Goal compass: Off");
                actButton("energy", b.energyEnabled ? "Energy budget: On" : "Energy budget: Off");
                if (b.energyEnabled) {
                    addField("brainEnergyCap", "Cap (J):", curY, fmt(b.energyCapacity,0), -1, lm.wPct(12)); curY -= lm.gapL();
                    addField("brainEnergyRegen", "Regen J/s:", curY, fmt(b.energyRegen,1), -1, lm.wPct(12)); curY -= lm.gapL();
                    addField("brainThrustEnergy", "J/(N*s):", curY, fmt(b.thrusterEnergy,2), -1, lm.wPct(12)); curY -= lm.gapL();
                    note("Empty battery stops motors/thrust.");
                }
                ioNote(2*b.clockCount + b.memoryCells + (b.goalCompass?3:0) + (b.energyEnabled?1:0),
                       b.memoryCells + (b.clockCount > 0 && b.clockEvolve ? 1 : 0));
            }
            curY -= lm.gapXS();
            note("Inputs " + std::to_string(std::max(4, design->inputCountNeeded())) + "  /  outputs " +
                 std::to_string(std::max(1, design->outputCountNeeded())));
        }
        return finish();
    } else if (st == SelType::Part) {
        auto* p = design ? design->findPart(editor.getSelId()) : nullptr;
        if (!p) { out.curY = curY; return out; }
        out.statics.push_back(StaticText{"Robot > Part", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapM();
        out.statics.push_back(StaticText{std::to_string(p->id)+": "+p->name, out.px+lm.wPct(10), curY, lm.fontMedium(), 0.95,0.96,0.85});
        curY -= lm.gapL();
        addField("partName", "Name:", curY, p->name, p->id, lm.wPct(10));
        curY -= lm.gapL();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(8), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(8), 0.25,0.26,0.32,1});
        out.statics.push_back(StaticText{"Shape:", out.px+lm.wPct(10), curY, lm.fontSmall(), 0.7,0.71,0.76});
        // Shape value at px+100
        static const char* kShapeName[] = {"Box", "Circle", "Capsule", "Polygon"};
        out.statics.push_back(StaticText{kShapeName[p->shape], out.px+lm.wPct(100), curY, lm.fontBody(), 0.9,0.92,0.95});
        {
            UIRect tog{out.px+lm.wPct(160), curY-lm.hPct(2), lm.wPct(50), lm.hPct(14)};
            out.buttons.push_back(Button{"act:shapeCycle", "Next", tog});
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
        actButton("materialCycle", std::string("Material: ") + partMaterialName(p->material));
        addField("partMass", "Mass:", curY, fmt(p->mass,2), p->id, lm.wPct(12));
        {
            UIRect am{out.px+lm.wPct(160), curY-lm.hPct(2), lm.wPct(50), lm.hPct(14)};
            out.buttons.push_back(Button{"act:autoMass", "Auto", am});
        }
        curY -= lm.gapL();
        addField("partFriction", "Friction:", curY, fmt(p->friction,2), p->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("partRestitution", "Restitution:", curY, fmt(p->restitution,2), p->id, lm.wPct(12));
        curY -= lm.gapXL();
        out.statics.push_back(StaticText{"Size", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapS();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(6), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(6), 0.20,0.21,0.27,1});
        curY -= lm.gapS();
        if (p->shape != DesignPart::Circle){
            const bool cap = p->shape == DesignPart::Capsule;
            if (p->shape == DesignPart::Polygon){
                addField("partSides", "Sides:", curY, std::to_string(p->verts.size()), p->id, lm.wPct(12));
                curY -= lm.gapL();
            }
            addField("partWidth", cap ? "Length:" : "Width:", curY, fmt(p->width,2), p->id, lm.wPct(12));
            curY -= lm.gapL();
            addField("partHeight", cap ? "Diameter:" : "Height:", curY, fmt(p->height,2), p->id, lm.wPct(12));
            curY -= lm.gapL();
            if (p->shape == DesignPart::Polygon) note("Drag corners; Sides resets.");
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
        out.statics.push_back(StaticText{"Connects", out.px+lm.wPct(10), curY, lm.fontSmall(), 0.85,0.86,0.92});
        curY -= lm.gapM();
        parentRow("A", "Parent A:", j->bodyA, j->bodyB);
        parentRow("B", "Child B:", j->bodyB, j->bodyA);
        actButton("swapAB", "Swap parent / child");
        curY -= lm.gapS();
        out.statics.push_back(StaticText{"Anchor", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapM();
        addField("jointAx", "X:", curY, fmt(j->anchor.x,2), j->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("jointAy", "Y:", curY, fmt(j->anchor.y,2), j->id, lm.wPct(12));
        curY -= lm.gapXL();
        using JT = DesignJoint::Type;
        using JC = DesignJoint::Control;
        const bool piston = j->type == JT::Piston, wheel = j->type == JT::Wheel;
        actButton("jointType", std::string("Type: ") + jointTypeName(j->type));
        actButton("jointControl", std::string("Control: ") + jointControlName(j->control));
        {
            const char* help = j->control == JC::Speed ? "Network sets the motor speed."
                             : j->control == JC::Servo ? "Network sets a target position."
                             : j->control == JC::Spring ? (wheel ? "Sprung suspension; network drives." : "Spring; network shifts its rest pose.")
                             : "Spring only, no network output.";
            note(help);
        }
        auto toggleRow = [&](const std::string& id, const std::string& label, bool on){
            out.statics.push_back(StaticText{label, out.px+lm.wPct(12), curY, lm.fontSmall(), 0.7,0.71,0.76});
            UIRect t{out.px+lm.wPct(100), curY-lm.hPct(2), lm.wPct(50), lm.hPct(14)};
            out.buttons.push_back(Button{id, on?"On":"Off", t});
            curY -= lm.gapL();
        };
        curY -= lm.gapS();
        out.statics.push_back(StaticText{"Motor", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapM();
        if (j->control != JC::Passive) {
            addField("jointMaxForce", piston ? "Max Force:" : "Max Torque:", curY, fmt(j->maxForce,1), j->id, lm.wPct(12));
            curY -= lm.gapL();
            addField("jointMaxSpeed", piston ? "Max Speed:" : "Max Speed:", curY, fmt(j->maxMotorSpeed,1), j->id, lm.wPct(12));
            curY -= lm.gapL();
        }
        if (j->control == JC::Speed || (j->control == JC::Spring && wheel))
            toggleRow("jointMotorToggle", "Enabled:", j->motorEnabled);
        if (j->control == JC::Servo) {
            addField("jointServoGain", "Servo gain:", curY, fmt(j->servoGain,1), j->id, lm.wPct(12));
            curY -= lm.gapL();
        }
        if (j->control == JC::Spring || j->control == JC::Passive || wheel) {
            addField("jointSpringHz", wheel ? "Susp. Hz:" : "Spring Hz:", curY, fmt(j->springHz,2), j->id, lm.wPct(12));
            curY -= lm.gapL();
            addField("jointSpringDamping", "Damping:", curY, fmt(j->springDamping,2), j->id, lm.wPct(12));
            curY -= lm.gapL();
        }
        curY -= lm.gapS();
        if (piston || wheel) {
            out.statics.push_back(StaticText{piston ? "Slide axis" : "Suspension", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
            curY -= lm.gapM();
            addField("jointAxisDeg", "Axis (deg):", curY, fmt(j->axisAngle*180.0/M_PI,1), j->id, lm.wPct(12));
            curY -= lm.gapL();
            if (piston) toggleRow("jointLimitToggle", "Limits:", j->limitEnabled);
            if (wheel || j->limitEnabled) {
                addField("jointLowerT", "Lower (m):", curY, fmt(j->lowerTranslation,2), j->id, lm.wPct(12));
                curY -= lm.gapL();
                addField("jointUpperT", "Upper (m):", curY, fmt(j->upperTranslation,2), j->id, lm.wPct(12));
                curY -= lm.gapL();
            }
            note("Drag the round handle to aim.");
            curY -= lm.gapS();
        } else {
            toggleRow("jointLimitToggle", "Limits:", j->limitEnabled);
            if (j->limitEnabled){
                addField("jointLowerDeg", "Lower (deg):", curY, fmt(j->lowerAngle*180.0/M_PI,1), j->id, lm.wPct(12));
                curY -= lm.gapL();
                addField("jointUpperDeg", "Upper (deg):", curY, fmt(j->upperAngle*180.0/M_PI,1), j->id, lm.wPct(12));
                curY -= lm.gapL();
            }
        }
        curY -= lm.gapS();
        addField("jointBreakForce", "Break (N):", curY, fmt(j->breakForce,0), j->id, lm.wPct(12));
        curY -= lm.gapL();
        note("0 = unbreakable.");
        actButton("senseLoad", j->senseLoad ? "Sense load: On" : "Sense load: Off");
        ioNote(2 + (j->senseLoad ? 1 : 0), j->hasOutput() ? 1 : 0);
        curY -= lm.gapS();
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
        parentRow("host", "Parent:", t->body, -1);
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
        curY -= lm.gapL();
        const bool impulse = t->mode == DesignThruster::Mode::Impulse;
        actButton("thrusterMode", impulse ? "Mode: Jump (impulse)" : "Mode: Continuous");
        if (impulse) {
            addField("thrusterImpulse", "Impulse:", curY, fmt(t->impulse,2), t->id, lm.wPct(12));
            curY -= lm.gapL();
            addField("thrusterCooldown", "Cooldown:", curY, fmt(t->cooldown,2), t->id, lm.wPct(12));
            curY -= lm.gapL();
            note("Fires when output > 0 and ready.");
            curY -= lm.gapS();
        }
        addField("thrusterGimbalDeg", "Gimbal deg:", curY, fmt(t->gimbalRange*180.0/M_PI,1), t->id, lm.wPct(12));
        curY -= lm.gapL();
        note("> 0 adds a steering output.");
        ioNote(1, 1 + (t->gimbalRange > 0 ? 1 : 0));
        curY -= lm.gapS();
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
        parentRow("host", "Parent:", s->body, -1);
        out.statics.push_back(StaticText{"Offset (local)", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapM();
        addField("sensorOffX", "Off X:", curY, fmt(s->localOffset.x,2), s->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("sensorOffY", "Off Y:", curY, fmt(s->localOffset.y,2), s->id, lm.wPct(12));
        curY -= lm.gapXL();
        addField("sensorRadius", "Radius:", curY, fmt(s->radius,2), s->id, lm.wPct(12));
        curY -= lm.gapL();
        curY -= lm.gapS();
        out.statics.push_back(StaticText{"Senses (host part)", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapL();
        actButton("senseForce", s->senseForce ? "Contact force: On" : "Contact force: Off");
        actButton("senseSlope", s->senseSlope ? "Ground slope: On" : "Ground slope: Off");
        actButton("senseHeight", s->senseHeight ? "Height above ground: On" : "Height above ground: Off");
        actButton("senseAccel", s->senseAccel ? "Accelerometer (2): On" : "Accelerometer (2): Off");
        curY -= lm.gapS();
        out.statics.push_back(StaticText{"Grip actuator", out.px+lm.wPct(10), curY, lm.fontBody(), 0.85,0.86,0.92});
        curY -= lm.gapL();
        actButton("gripCycle", s->grip == DesignSensor::Grip::None ? "Grip: None"
                              : s->grip == DesignSensor::Grip::Friction ? "Grip: Variable friction" : "Grip: Sticky");
        if (s->grip == DesignSensor::Grip::Friction) {
            addField("sensorGripMinF", "Min fric.:", curY, fmt(s->gripMinFriction,2), s->id, lm.wPct(12)); curY -= lm.gapL();
            addField("sensorGripMaxF", "Max fric.:", curY, fmt(s->gripMaxFriction,2), s->id, lm.wPct(12)); curY -= lm.gapL();
        } else if (s->grip == DesignSensor::Grip::Sticky) {
            addField("sensorGripMaxForce", "Hold (N):", curY, fmt(s->gripMaxForce,0), s->id, lm.wPct(12)); curY -= lm.gapL();
            note("Output > 0 on ground welds it.");
        }
        ioNote(1 + s->extraInputs(), s->grip != DesignSensor::Grip::None ? 1 : 0);
        curY -= lm.gapS();
        out.statics.push_back(StaticText{"Drag sensor point to move", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapL();
        {
            UIRect delR{out.px+lm.wPct(12), curY-lm.hPct(6), lm.rightPanelW()-lm.wPct(24), lm.hPct(18)};
            out.buttons.push_back(Button{"deleteSensor", "Delete Sensor", delR});
        }
        out.curY = curY;
        return out;
    } else if (st == SelType::RaySensor) {
        auto* s = design ? design->findRaySensor(editor.getSelId()) : nullptr;
        if (!s) { out.curY = curY; return out; }
        out.statics.push_back(StaticText{"Robot > Ray Sensor", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapM();
        out.statics.push_back(StaticText{"Ray Sensor #" + std::to_string(s->id), out.px+lm.wPct(10), curY, lm.fontMedium(), 0.95,0.96,0.85});
        curY -= lm.gapL();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(8), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(8), 0.25,0.26,0.32,1});
        parentRow("host", "Parent:", s->body, -1);
        addField("rayOffX", "Off X:", curY, fmt(s->localOffset.x,2), s->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("rayOffY", "Off Y:", curY, fmt(s->localOffset.y,2), s->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("rayAngleDeg", "Angle (deg):", curY, fmt(s->angle*180.0/M_PI,1), s->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("rayFovDeg", "Spread (deg):", curY, fmt(s->fov*180.0/M_PI,1), s->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("rayCount", "Rays:", curY, std::to_string(s->count), s->id, lm.wPct(12));
        curY -= lm.gapL();
        addField("rayRange", "Range (m):", curY, fmt(s->range,2), s->id, lm.wPct(12));
        curY -= lm.gapL();
        {
            UIRect tog{out.px+lm.wPct(12), curY-lm.hPct(2), lm.rightPanelW()-lm.wPct(24), lm.hPct(14)};
            out.buttons.push_back(Button{"rayWorldToggle", s->worldAligned ? "Mount: Gimballed (level)" : "Mount: Body (rotates)", tog});
        }
        curY -= lm.gapL();
        actButton("rayHitType", s->senseHitType ? "Hit types: On (+2/ray)" : "Hit types: Off");
        ioNote(s->count * (s->senseHitType ? 3 : 1), 0);
        out.statics.push_back(StaticText{"0 deg = forward, -90 = down. Each ray is", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapM();
        out.statics.push_back(StaticText{"one network input (1 = touching).", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapL();
        {
            UIRect delR{out.px+lm.wPct(12), curY-lm.hPct(6), lm.rightPanelW()-lm.wPct(24), lm.hPct(18)};
            out.buttons.push_back(Button{"deleteRaySensor", "Delete Ray Sensor", delR});
        }
        out.curY = curY;
        return out;
    } else if (st == SelType::Scanner) {
        auto* s = design ? design->findScanner(editor.getSelId()) : nullptr;
        if (!s) { out.curY = curY; return out; }
        out.statics.push_back(StaticText{"Robot > Terrain Scanner", out.px+lm.wPct(10), curY, lm.fontTiny(), 0.55,0.56,0.62});
        curY -= lm.gapM();
        out.statics.push_back(StaticText{"Scanner #" + std::to_string(s->id), out.px+lm.wPct(10), curY, lm.fontMedium(), 0.95,0.96,0.85});
        curY -= lm.gapL();
        parentRow("host", "Parent:", s->body, -1);
        addField("scanOffX", "Off X:", curY, fmt(s->localOffset.x,2), s->id, lm.wPct(12)); curY -= lm.gapL();
        addField("scanOffY", "Off Y:", curY, fmt(s->localOffset.y,2), s->id, lm.wPct(12)); curY -= lm.gapL();
        addField("scanCount", "Probes:", curY, std::to_string(s->count), s->id, lm.wPct(12)); curY -= lm.gapL();
        addField("scanSpacing", "Spacing:", curY, fmt(s->spacing,2), s->id, lm.wPct(12)); curY -= lm.gapL();
        addField("scanAhead", "Ahead (m):", curY, fmt(s->startAhead,2), s->id, lm.wPct(12)); curY -= lm.gapL();
        addField("scanRange", "Range (m):", curY, fmt(s->range,2), s->id, lm.wPct(12)); curY -= lm.gapL();
        note("Ground height per probe,");
        note("relative to the host.");
        ioNote(s->count, 0);
        curY -= lm.gapS();
        {
            UIRect delR{out.px+lm.wPct(12), curY-lm.hPct(6), lm.rightPanelW()-lm.wPct(24), lm.hPct(18)};
            out.buttons.push_back(Button{"deleteScanner", "Delete Scanner", delR});
        }
        out.curY = curY;
        return out;
    }
    out.curY = curY;
    return out;
}

} // namespace mech
