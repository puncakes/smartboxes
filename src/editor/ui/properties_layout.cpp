#include "editor/ui/properties_layout.h"
#include "editor/editor.h"
#include "robot/robot_design.h"
#include "editor/ui/ui_text.h"
#include <sstream>
#include <functional>
#include <iomanip>
#include <cmath>
#include <algorithm>

namespace mech {

namespace {

using Layout = PropertiesLayout::Layout;
using Field = PropertiesLayout::Field;
using Button = PropertiesLayout::Button;
using ListRow = PropertiesLayout::ListRow;
using Header = PropertiesLayout::Header;
using StaticText = PropertiesLayout::StaticText;
using Line = PropertiesLayout::Line;

// Display name of a part ("part<id>" if unnamed / missing).
std::string partName(const RobotDesign* d, int id){
    const DesignPart* p = d ? d->findPart(id) : nullptr;
    if (!p) return "?" + std::to_string(id);
    return p->name.empty() ? "part" + std::to_string(id) : p->name;
}

// Lays out one right-panel tab top to bottom: each helper appends widgets at
// curY and (where noted) moves curY down.
struct Builder {
    const LayoutMetrics& lm;
    Editor& editor;
    const std::map<std::string,bool>& collapsed;
    RobotDesign* design;
    SimParams* simParams;
    Layout out;
    double curY = 0;

    Builder(const LayoutMetrics& lm_, Editor& editor_, double scroll, const std::map<std::string,bool>& collapsed_)
        : lm(lm_), editor(editor_), collapsed(collapsed_), design(editor_.getDesign()), simParams(editor_.getSimParams()) {
        out.px = lm.rightPanelX0();
        out.pyTop = lm.rightContentTop();
        const double clipBottom = lm.statusH() + lm.hPct(4);
        out.clip = UIRect{out.px, clipBottom, lm.rightPanelW(), out.pyTop - lm.gapXS() - clipBottom};
        curY = out.pyTop - lm.gapL() + scroll;
        out.startY = curY;
        out.isSimRunning = editor.isSimRunning();
    }

    // --- Building blocks -------------------------------------------------

    // Text at the left margin; does not advance.
    void label(const std::string& text, double font, const Color& color){
        out.statics.push_back(StaticText{text, out.px+lm.wPct(10), curY, font, color});
    }
    void crumb(const std::string& text){ label(text, lm.fontTiny(), Theme::MutedText); curY -= lm.gapM(); }      // "Robot > Part"
    void title(const std::string& text){ label(text, lm.fontMedium(), Theme::SelectionTitle); curY -= lm.gapL(); }
    void subhead(const std::string& text){ label(text, lm.fontBody(), Theme::SubheadText); }
    // Divider under the title (does not advance).
    void divider(){
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(8), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(8), Theme::Divider});
    }
    // Sub-heading with a thin rule below it (part properties).
    void subheadRule(const std::string& text){
        subhead(text);
        curY -= lm.gapS();
        out.lines.push_back(Line{out.px+lm.wPct(10), curY+lm.hPct(6), out.px+lm.rightPanelW()-lm.wPct(10), curY+lm.hPct(6), Color{0.20, 0.21, 0.27}});
        curY -= lm.gapS();
    }
    void note(const std::string& text){
        out.statics.push_back(StaticText{text, out.px+lm.wPct(10), curY, lm.fontTiny(), Theme::MutedText});
        curY -= lm.gapM();
    }
    // Network cost of the selected item.
    void ioNote(int in, int outs){
        note("Network: +" + std::to_string(in) + " input" + (in==1?"":"s") + ", +" +
             std::to_string(outs) + " output" + (outs==1?"":"s"));
    }

    // Labelled text field; the label sits at px+labelXOff on line labelY. Does not advance.
    void addField(const std::string& name, const std::string& label, double labelY, const std::string& value, int pid, double labelXOff){
        UIRect r{out.px+lm.wPct(100), labelY-lm.hPct(2), lm.rightPanelW()-lm.wPct(120), lm.fieldH()};
        out.fields.push_back(Field{name, label, r, value, pid, out.px+labelXOff, labelY});
        out.statics.push_back(StaticText{label, out.px+labelXOff, labelY, lm.fontSmall(), Theme::LabelText});
    }
    // Indented field on the current line (does not advance) / plus one row down.
    void field(const std::string& name, const std::string& label, const std::string& value, int pid = -1){
        addField(name, label, curY, value, pid, lm.wPct(12));
    }
    void fieldRow(const std::string& name, const std::string& label, const std::string& value, int pid = -1){
        field(name, label, value, pid);
        curY -= lm.gapL();
    }

    void fullButton(const std::string& id, const std::string& label){
        UIRect r{out.px+lm.wPct(12), curY-lm.hPct(2), lm.rightPanelW()-lm.wPct(24), lm.hPct(14)};
        out.buttons.push_back(Button{id, label, r});
        curY -= lm.gapL();
    }
    // Toggle/cycle button handled by Editor::designAction ("act:<name>").
    void actButton(const std::string& name, const std::string& label){ fullButton("act:" + name, label); }
    // "Label  [On|Off]" row.
    void toggleRow(const std::string& id, const std::string& label, bool on){
        out.statics.push_back(StaticText{label, out.px+lm.wPct(12), curY, lm.fontSmall(), Theme::LabelText});
        UIRect t{out.px+lm.wPct(100), curY-lm.hPct(2), lm.wPct(50), lm.hPct(14)};
        out.buttons.push_back(Button{id, on?"On":"Off", t});
        curY -= lm.gapL();
    }
    // Two buttons side by side (second optional); advances one row.
    void buttonPair(const std::string& id1, const std::string& label1, const std::string& id2, const std::string& label2){
        double w = (lm.rightPanelW()-lm.wPct(28))/2;
        out.buttons.push_back(Button{id1, label1, UIRect{out.px+lm.wPct(12), curY-lm.hPct(2), w, lm.hPct(14)}});
        if (!id2.empty())
            out.buttons.push_back(Button{id2, label2, UIRect{out.px+lm.wPct(16)+w, curY-lm.hPct(2), w, lm.hPct(14)}});
        curY -= lm.gapL();
    }
    // Small button right of a field on the current line.
    void sideButton(const std::string& id, const std::string& label){
        out.buttons.push_back(Button{id, label, UIRect{out.px+lm.wPct(160), curY-lm.hPct(2), lm.wPct(50), lm.hPct(14)}});
    }
    // Tall delete button at the bottom of a selection's properties (does not advance).
    void deleteButton(const std::string& id, const std::string& label){
        UIRect delR{out.px+lm.wPct(12), curY-lm.hPct(6), lm.rightPanelW()-lm.wPct(24), lm.hPct(18)};
        out.buttons.push_back(Button{id, label, delR});
    }

    // Parent selector: "Label  [Name (#id)  v]" plus, when open, an inline list
    // of parts (and "Pick on canvas"). `other` (joint's other body) is greyed out.
    void parentRow(const std::string& slot, const std::string& label, int partId, int other){
        out.statics.push_back(StaticText{label, out.px+lm.wPct(12), curY, lm.fontSmall(), Theme::LabelText});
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
                out.statics.push_back(StaticText{name + "  (other end)", x0 + lm.wPct(4), curY, lm.fontSmall(), Color{0.45, 0.46, 0.5}});
            } else {
                out.buttons.push_back(Button{"act:parent:" + slot + ":" + std::to_string(p.id), name, UIRect{x0, curY-lm.hPct(2), w, lm.hPct(14)}});
            }
            curY -= lm.gapL();
        }
        curY -= lm.gapXS();
    }

    // Collapsible section header; returns true when open. Sections with more
    // than `autoCollapse` items start collapsed until toggled.
    bool section(const std::string& id, const std::string& title, int count = -1, int autoCollapse = 1000){
        bool open = count < 0 || count <= autoCollapse;
        auto it = collapsed.find(id);
        if (it != collapsed.end()) open = !it->second;
        std::string text = std::string(open ? "- " : "+ ") + title + (count >= 0 ? " (" + std::to_string(count) + ")" : "");
        Header h{UIRect{out.px+lm.wPct(8), curY-lm.hPct(4), lm.rightPanelW()-lm.wPct(16), lm.hPct(16)}, text, out.px+lm.wPct(14), curY, id, open};
        out.headers.push_back(h);
        curY -= lm.gapL();
        return open;
    }

    // --- Tabs ------------------------------------------------------------

    void trainTab();
    void trainStats(const SimulationRunner& runner);
    void terrainTab();
    void robotTab();
    void robotOverview();
    void structureTree();
    void brainSection();
    void partProps();
    void multiPartProps();
    void jointProps();
    void thrusterProps();
    void sensorProps();
    void raySensorProps();
    void scannerProps();
};

// ===========================================================================
// Train tab: evolution settings, or live stats while running
// ===========================================================================

void Builder::trainTab() {
    const SimulationRunner* runner = editor.getSimRunner();
    if (out.isSimRunning && runner) { trainStats(*runner); return; }
    if (section("sim", "Simulation")) {
        fullButton("strategyToggle", simParams ? std::string("Strategy: ") + strategyName(simParams->strategy) : "Strategy: NEAT");
        curY -= lm.gapS();
        fieldRow("simPop", "Population:", std::to_string(simParams?simParams->population:0));
        fieldRow("simDuration", "Duration:", simParams?formatFixed(simParams->duration,1):"0");
        fieldRow("simTimeStep", "Time Step:", simParams?formatFixed(simParams->timeStep,3):"0");
        fieldRow("simGenerations", "Generations:", std::to_string(simParams?simParams->generations:0));
    }
    curY -= lm.gapXS();
    bool isNEAT = !simParams || simParams->strategy == EvoStrategyType::NEAT;
    if (isNEAT) {
        if (section("neat", "NEAT Settings")) {
            fullButton("elitismToggle", simParams&&simParams->elitism?"Elitism: On":"Elitism: Off");
            note("k-means speciation");
            // Breeding fine-tuning: collapsed until opened (the defaults work well).
            if (section("neatAdvanced", "Advanced breeding", 3, 0)) {
                fieldRow("simMutation", "Mutation:", simParams?formatFixed(simParams->mutationChance,2):"1");
                fieldRow("simBreedPct", "Crossover:", simParams?formatFixed(simParams->percentBreeding,2):"0.7");
                fieldRow("simBreedPool", "Parent pool:", simParams?formatFixed(simParams->breedingPoolPct,2):"0.5");
                note("Fractions 0-1. Defaults: 1, 0.7, 0.5");
            }
        }
    } else if (section("es", "OpenAI-ES Settings")) {
        fieldRow("esLearningRate", "Learn Rate:", simParams?formatFixed(simParams->esLearningRate,3):"0");
        fieldRow("esSigma", "Sigma:", simParams?formatFixed(simParams->esSigma,3):"0");
        fieldRow("esWeightDecay", "Weight Decay:", simParams?formatFixed(simParams->esWeightDecay,3):"0");
        fieldRow("esHiddenSize", "Hidden Size:", simParams?std::to_string(simParams->esHiddenSize):"32");
        buttonPair("esMirroredToggle", simParams&&simParams->esMirrored?"Mirrored: On":"Mirrored: Off",
                   "esAdamToggle", simParams&&simParams->esUseAdam?"Adam: On":"SGD");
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
}

void Builder::trainStats(const SimulationRunner& runner) {
    auto line = [&](const std::string& t, double fs, const Color& c){ label(t, fs, c); curY -= lm.gapL(); };
    std::string stratName = runner.isPlayback() ? "Playback" : runner.strategy() ? runner.strategy()->name() : "NEAT";
    line(stratName + " Gen " + std::to_string(runner.generation()), lm.fontMedium(), Color{0.65, 0.85, 0.55});
    std::ostringstream b; b<<std::fixed<<std::setprecision(3);
    if (runner.champion()) b<<(runner.usesValidation() ? "Champion (valid.): " : "Champion: ")<<runner.championFitness()<<"  gen "<<runner.championGeneration();
    else b<<"Champion: -";
    line(b.str(), lm.fontBody(), Color{0.85, 0.85, 0.9});
    std::string tname = runner.terrain().name;
    if (runner.usesValidation()) tname += "  diff " + formatFixed(runner.currentDifficulty(),2);
    line("Terrain: " + tname, lm.fontSmall(), Color{0.6, 0.75, 0.85});
    line("Pop: " + std::to_string(runner.population().size()) + "  Time: " + formatFixed(runner.genTime(),2), lm.fontBody(), Color{0.7, 0.7, 0.75});
    int dead = 0;
    for (auto& r : runner.population()) if (editor.isRobotDead(r)) ++dead;
    line("Dead: " + std::to_string(dead) + " / " + std::to_string(runner.population().size()), lm.fontBody(), Color{0.75, 0.55, 0.52});
    curY -= lm.gapS();
    note("Space = stop   R = reset");
    note("Save it: Simulate > Save Best Network");
}

// ===========================================================================
// Terrain tab
// ===========================================================================

void Builder::terrainTab() {
    const TerrainDesign& t = editor.terrain();
    title(t.name);
    if (out.isSimRunning) {
        note("Simulation running: terrain edits apply");
        note("to the next run.");
        return;
    }
    if (section("gen", "Generator")) {
        std::string typeLabel = std::string("Type: ") + (t.generator.enabled ? terrainGenTypeName(t.generator.type) : (t.name == "Flat" ? "flat" : "custom"));
        buttonPair("terrainTypeCycle", typeLabel, t.generator.enabled ? "terrainNewSeed" : "", "New Seed");
        if (t.generator.enabled) {
            fieldRow("terrainSeed", "Seed:", std::to_string(t.generator.seed));
            fieldRow("terrainDifficulty", "Difficulty:", formatFixed(t.generator.difficulty,2));
            fieldRow("terrainLength", "Length (m):", formatFixed(t.generator.length,0));
            fullButton("terrainRandomToggle", editor.terrainRandomize() ? "Training: new seed each gen" : "Training: this terrain only");
        } else {
            note("Click Type to pick a generator.");
        }
    }
    curY -= lm.gapXS();
    if (section("course", "Course")) {
        fieldRow("tSpawnX", "Spawn X:", formatFixed(t.spawnX,2));
        if (t.hasFinish()) fieldRow("tFinishX", "Finish X:", formatFixed(t.finishX,2));
        fieldRow("tKillY", "Kill Y:", formatFixed(t.killY,2));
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
                subhead("Obstacle #" + std::to_string(a));
                curY -= lm.gapL();
                fieldRow("tObsX", "X:", formatFixed(o.pos.x,2));
                fieldRow("tObsY", "Y:", formatFixed(o.pos.y,2));
                fieldRow("tObsW", "Width:", formatFixed(o.w,2));
                fieldRow("tObsH", "Height:", formatFixed(o.h,2));
                fieldRow("tObsAngle", "Angle (deg):", formatFixed(o.angle*180.0/M_PI,1));
                fieldRow("tObsFriction", "Friction:", formatFixed(o.friction,2));
            } else if (ts == Editor::TerrainSel::Vertex && a >= 0 && a < (int)t.surfaces.size() && b >= 0 && b < (int)t.surfaces[a].points.size()) {
                const auto& p = t.surfaces[a].points[b];
                subhead("Surface " + std::to_string(a) + ", vertex " + std::to_string(b));
                curY -= lm.gapL();
                fieldRow("tVertX", "X:", formatFixed(p.x,2));
                fieldRow("tVertY", "Y:", formatFixed(p.y,2));
                fieldRow("tSurfFriction", "Friction:", formatFixed(t.surfaces[a].friction,2));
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
}

// ===========================================================================
// Robot tab: robot settings + structure, or the selected item's properties
// ===========================================================================

void Builder::robotTab() {
    if (out.isSimRunning) {
        label("Robot: " + (design?design->name:""), lm.fontMedium(), Color{0.85, 0.86, 0.9});
        curY -= lm.gapL();
        note("Simulation running: the design is");
        note("locked. Stats are on the Train tab.");
        if (design) note(std::to_string(design->parts.size()) + " parts, " + std::to_string(design->joints.size()) + " hinges, " +
                         std::to_string(design->thrusters.size()) + " thrusters, " +
                         std::to_string(design->sensors.size() + design->raySensors.size()) + " sensors");
        return;
    }
    switch (editor.getSelType()) {
    case SelType::None:      robotOverview(); break;
    case SelType::Part:      partProps(); break;
    case SelType::MultiPart: multiPartProps(); break;
    case SelType::Joint:     jointProps(); break;
    case SelType::Thruster:  thrusterProps(); break;
    case SelType::Sensor:    sensorProps(); break;
    case SelType::RaySensor: raySensorProps(); break;
    case SelType::Scanner:   scannerProps(); break;
    }
}

// Nothing selected: robot-wide settings, structure tree, brain extras.
void Builder::robotOverview() {
    label("Robot: " + (design?design->name:""), lm.fontMedium(), Color{0.85, 0.86, 0.9});
    curY -= lm.gapL();
    addField("gravityY", "Gravity Y:", curY, design?formatFixed(design->gravity.y,2):"0", -1, lm.wPct(10));
    curY -= lm.gapL();
    fullButton("selfCollisionToggle", design && design->selfCollision ? "Self-collision: On" : "Self-collision: Off");
    label("File: " + editor.displayFilename() + (editor.isDirty() ? " *" : ""), lm.fontSmall(), Theme::CaptionText);
    curY -= lm.gapL();
    if (!design) return;
    structureTree();
    curY -= lm.gapXS();
    brainSection();
    curY -= lm.gapXS();
    note("Inputs " + std::to_string(std::max(4, design->inputCountNeeded())) + "  /  outputs " +
         std::to_string(std::max(1, design->outputCountNeeded())));
}

// Each part with its attachments, then the joints it parents (it is body A)
// followed by the child part (body B), nested.
void Builder::structureTree() {
    const double rowW = lm.rightPanelW()-lm.wPct(20);
    const int nItems = (int)(design->parts.size() + design->joints.size() + design->thrusters.size() +
                             design->sensors.size() + design->raySensors.size() + design->scanners.size());
    if (!section("structure", "Structure", (int)design->parts.size(), 30)) return;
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

void Builder::brainSection() {
    const BrainConfig& b = design->brain;
    if (!section("brain", "Brain extras", -1)) return;
    fieldRow("brainClockCount", "Clocks:", std::to_string(b.clockCount));
    if (b.clockCount > 0) {
        fieldRow("brainClockHz", "Clock Hz:", formatFixed(b.clockHz,2));
        actButton("clockEvolve", b.clockEvolve ? "Clock rate: evolved" : "Clock rate: fixed");
    }
    fieldRow("brainMemory", "Memory:", std::to_string(b.memoryCells));
    actButton("goalCompass", b.goalCompass ? "Goal compass: On" : "Goal compass: Off");
    actButton("energy", b.energyEnabled ? "Energy budget: On" : "Energy budget: Off");
    if (b.energyEnabled) {
        fieldRow("brainEnergyCap", "Cap (J):", formatFixed(b.energyCapacity,0));
        fieldRow("brainEnergyRegen", "Regen J/s:", formatFixed(b.energyRegen,1));
        fieldRow("brainThrustEnergy", "J/(N*s):", formatFixed(b.thrusterEnergy,2));
        note("Empty battery stops motors/thrust.");
    }
    ioNote(2*b.clockCount + b.memoryCells + (b.goalCompass?3:0) + (b.energyEnabled?1:0),
           b.memoryCells + (b.clockCount > 0 && b.clockEvolve ? 1 : 0));
}

void Builder::partProps() {
    auto* p = design ? design->findPart(editor.getSelId()) : nullptr;
    if (!p) return;
    crumb("Robot > Part");
    title(std::to_string(p->id)+": "+p->name);
    addField("partName", "Name:", curY, p->name, p->id, lm.wPct(10));
    curY -= lm.gapL();
    divider();
    label("Shape:", lm.fontSmall(), Theme::LabelText);
    static const char* kShapeName[] = {"Box", "Circle", "Capsule", "Polygon"};
    out.statics.push_back(StaticText{kShapeName[p->shape], out.px+lm.wPct(100), curY, lm.fontBody(), Color{0.9, 0.92, 0.95}});
    sideButton("act:shapeCycle", "Next");
    curY -= lm.gapL();

    subheadRule("Transform");
    fieldRow("partPosX", "Pos X:", formatFixed(p->pos.x,2), p->id);
    fieldRow("partPosY", "Pos Y:", formatFixed(p->pos.y,2), p->id);
    field("partAngle", "Angle:", formatFixed(p->angle,2), p->id);
    curY -= lm.gapXL();

    subheadRule("Physics");
    actButton("materialCycle", std::string("Material: ") + partMaterialName(p->material));
    field("partMass", "Mass:", formatFixed(p->mass,2), p->id);
    sideButton("act:autoMass", "Auto");
    curY -= lm.gapL();
    fieldRow("partFriction", "Friction:", formatFixed(p->friction,2), p->id);
    field("partRestitution", "Restitution:", formatFixed(p->restitution,2), p->id);
    curY -= lm.gapXL();

    subheadRule("Size");
    if (p->shape != DesignPart::Circle){
        const bool cap = p->shape == DesignPart::Capsule;
        if (p->shape == DesignPart::Polygon) fieldRow("partSides", "Sides:", std::to_string(p->verts.size()), p->id);
        fieldRow("partWidth", cap ? "Length:" : "Width:", formatFixed(p->width,2), p->id);
        fieldRow("partHeight", cap ? "Diameter:" : "Height:", formatFixed(p->height,2), p->id);
        if (p->shape == DesignPart::Polygon) note("Drag corners; Sides resets.");
    } else {
        fieldRow("partRadius", "Radius:", formatFixed(p->radius,2), p->id);
    }
    curY -= lm.gapS();
    deleteButton("deletePart", "Delete Part");
}

void Builder::multiPartProps() {
    const std::string n = std::to_string(editor.getMultiSelectedIds().size());
    crumb("Robot > Multi-Select");
    title(n+" parts selected");
    divider();
    label("Bulk edit:", lm.fontSmall(), Theme::SubheadText);
    curY -= lm.gapL();
    fieldRow("multiMass", "Mass:", "");
    fieldRow("multiFriction", "Friction:", "");
    deleteButton("deleteMulti", "Delete Selected ("+n+")");
    curY -= lm.gapS();
    label("Drag to move together", lm.fontTiny(), Theme::MutedText);
    curY -= lm.gapM();
    label("Shift+click to toggle", lm.fontTiny(), Theme::MutedText);
}

void Builder::jointProps() {
    auto* j = design ? design->findJoint(editor.getSelId()) : nullptr;
    if (!j) return;
    crumb("Robot > Joint");
    title("Joint #" + std::to_string(j->id));
    divider();
    label("Connects", lm.fontSmall(), Theme::SubheadText);
    curY -= lm.gapM();
    parentRow("A", "Parent A:", j->bodyA, j->bodyB);
    parentRow("B", "Child B:", j->bodyB, j->bodyA);
    actButton("swapAB", "Swap parent / child");
    curY -= lm.gapS();
    subhead("Anchor");
    curY -= lm.gapM();
    fieldRow("jointAx", "X:", formatFixed(j->anchor.x,2), j->id);
    field("jointAy", "Y:", formatFixed(j->anchor.y,2), j->id);
    curY -= lm.gapXL();

    using JT = DesignJoint::Type;
    using JC = DesignJoint::Control;
    const bool piston = j->type == JT::Piston, wheel = j->type == JT::Wheel;
    actButton("jointType", std::string("Type: ") + jointTypeName(j->type));
    actButton("jointControl", std::string("Control: ") + jointControlName(j->control));
    note(j->control == JC::Speed ? "Network sets the motor speed."
       : j->control == JC::Servo ? "Network sets a target position."
       : j->control == JC::Spring ? (wheel ? "Sprung suspension; network drives." : "Spring; network shifts its rest pose.")
       : "Spring only, no network output.");
    curY -= lm.gapS();

    subhead("Motor");
    curY -= lm.gapM();
    if (j->control != JC::Passive) {
        fieldRow("jointMaxForce", piston ? "Max Force:" : "Max Torque:", formatFixed(j->maxForce,1), j->id);
        fieldRow("jointMaxSpeed", "Max Speed:", formatFixed(j->maxMotorSpeed,1), j->id);
    }
    if (j->control == JC::Speed || (j->control == JC::Spring && wheel))
        toggleRow("jointMotorToggle", "Enabled:", j->motorEnabled);
    if (j->control == JC::Servo)
        fieldRow("jointServoGain", "Servo gain:", formatFixed(j->servoGain,1), j->id);
    if (j->control == JC::Spring || j->control == JC::Passive || wheel) {
        fieldRow("jointSpringHz", wheel ? "Susp. Hz:" : "Spring Hz:", formatFixed(j->springHz,2), j->id);
        fieldRow("jointSpringDamping", "Damping:", formatFixed(j->springDamping,2), j->id);
    }
    curY -= lm.gapS();

    if (piston || wheel) {
        subhead(piston ? "Slide axis" : "Suspension");
        curY -= lm.gapM();
        fieldRow("jointAxisDeg", "Axis (deg):", formatFixed(j->axisAngle*180.0/M_PI,1), j->id);
        if (piston) toggleRow("jointLimitToggle", "Limits:", j->limitEnabled);
        if (wheel || j->limitEnabled) {
            fieldRow("jointLowerT", "Lower (m):", formatFixed(j->lowerTranslation,2), j->id);
            fieldRow("jointUpperT", "Upper (m):", formatFixed(j->upperTranslation,2), j->id);
        }
        note("Drag the round handle to aim.");
        curY -= lm.gapS();
    } else {
        toggleRow("jointLimitToggle", "Limits:", j->limitEnabled);
        if (j->limitEnabled){
            fieldRow("jointLowerDeg", "Lower (deg):", formatFixed(j->lowerAngle*180.0/M_PI,1), j->id);
            fieldRow("jointUpperDeg", "Upper (deg):", formatFixed(j->upperAngle*180.0/M_PI,1), j->id);
        }
    }
    curY -= lm.gapS();
    fieldRow("jointBreakForce", "Break (N):", formatFixed(j->breakForce,0), j->id);
    note("0 = unbreakable.");
    actButton("senseLoad", j->senseLoad ? "Sense load: On" : "Sense load: Off");
    ioNote(2 + (j->senseLoad ? 1 : 0), j->hasOutput() ? 1 : 0);
    curY -= lm.gapS();
    label("Drag anchor in canvas to move", lm.fontTiny(), Theme::MutedText);
    curY -= lm.gapL();
    deleteButton("deleteJoint", "Delete Joint");
}

void Builder::thrusterProps() {
    auto* t = design ? design->findThruster(editor.getSelId()) : nullptr;
    if (!t) return;
    crumb("Robot > Thruster");
    title("Thruster #" + std::to_string(t->id));
    divider();
    parentRow("host", "Parent:", t->body, -1);
    subhead("Offset (local)");
    curY -= lm.gapM();
    fieldRow("thrusterOffX", "Off X:", formatFixed(t->localOffset.x,2), t->id);
    field("thrusterOffY", "Off Y:", formatFixed(t->localOffset.y,2), t->id);
    curY -= lm.gapXL();
    subhead("Direction (local)");
    curY -= lm.gapM();
    fieldRow("thrusterDirX", "Dir X:", formatFixed(t->localDirection.x,2), t->id);
    field("thrusterDirY", "Dir Y:", formatFixed(t->localDirection.y,2), t->id);
    curY -= lm.gapXL();
    fieldRow("thrusterMaxForce", "Max Force:", formatFixed(t->maxForce,1), t->id);
    const bool impulse = t->mode == DesignThruster::Mode::Impulse;
    actButton("thrusterMode", impulse ? "Mode: Jump (impulse)" : "Mode: Continuous");
    if (impulse) {
        fieldRow("thrusterImpulse", "Impulse:", formatFixed(t->impulse,2), t->id);
        fieldRow("thrusterCooldown", "Cooldown:", formatFixed(t->cooldown,2), t->id);
        note("Fires when output > 0 and ready.");
        curY -= lm.gapS();
    }
    fieldRow("thrusterGimbalDeg", "Gimbal deg:", formatFixed(t->gimbalRange*180.0/M_PI,1), t->id);
    note("> 0 adds a steering output.");
    ioNote(1, 1 + (t->gimbalRange > 0 ? 1 : 0));
    curY -= lm.gapS();
    label("Drag thruster point to move", lm.fontTiny(), Theme::MutedText);
    curY -= lm.gapL();
    deleteButton("deleteThruster", "Delete Thruster");
}

void Builder::sensorProps() {
    auto* s = design ? design->findSensor(editor.getSelId()) : nullptr;
    if (!s) return;
    crumb("Robot > Sensor");
    title("Sensor #" + std::to_string(s->id));
    divider();
    parentRow("host", "Parent:", s->body, -1);
    subhead("Offset (local)");
    curY -= lm.gapM();
    fieldRow("sensorOffX", "Off X:", formatFixed(s->localOffset.x,2), s->id);
    field("sensorOffY", "Off Y:", formatFixed(s->localOffset.y,2), s->id);
    curY -= lm.gapXL();
    fieldRow("sensorRadius", "Radius:", formatFixed(s->radius,2), s->id);
    curY -= lm.gapS();
    subhead("Senses (host part)");
    curY -= lm.gapL();
    actButton("senseForce", s->senseForce ? "Contact force: On" : "Contact force: Off");
    actButton("senseSlope", s->senseSlope ? "Ground slope: On" : "Ground slope: Off");
    actButton("senseHeight", s->senseHeight ? "Height above ground: On" : "Height above ground: Off");
    actButton("senseAccel", s->senseAccel ? "Accelerometer (2): On" : "Accelerometer (2): Off");
    curY -= lm.gapS();
    subhead("Grip actuator");
    curY -= lm.gapL();
    actButton("gripCycle", s->grip == DesignSensor::Grip::None ? "Grip: None"
                          : s->grip == DesignSensor::Grip::Friction ? "Grip: Variable friction" : "Grip: Sticky");
    if (s->grip == DesignSensor::Grip::Friction) {
        fieldRow("sensorGripMinF", "Min fric.:", formatFixed(s->gripMinFriction,2), s->id);
        fieldRow("sensorGripMaxF", "Max fric.:", formatFixed(s->gripMaxFriction,2), s->id);
    } else if (s->grip == DesignSensor::Grip::Sticky) {
        fieldRow("sensorGripMaxForce", "Hold (N):", formatFixed(s->gripMaxForce,0), s->id);
        note("Output > 0 on ground welds it.");
    }
    ioNote(1 + s->extraInputs(), s->grip != DesignSensor::Grip::None ? 1 : 0);
    curY -= lm.gapS();
    label("Drag sensor point to move", lm.fontTiny(), Theme::MutedText);
    curY -= lm.gapL();
    deleteButton("deleteSensor", "Delete Sensor");
}

void Builder::raySensorProps() {
    auto* s = design ? design->findRaySensor(editor.getSelId()) : nullptr;
    if (!s) return;
    crumb("Robot > Ray Sensor");
    title("Ray Sensor #" + std::to_string(s->id));
    divider();
    parentRow("host", "Parent:", s->body, -1);
    fieldRow("rayOffX", "Off X:", formatFixed(s->localOffset.x,2), s->id);
    fieldRow("rayOffY", "Off Y:", formatFixed(s->localOffset.y,2), s->id);
    fieldRow("rayAngleDeg", "Angle (deg):", formatFixed(s->angle*180.0/M_PI,1), s->id);
    fieldRow("rayFovDeg", "Spread (deg):", formatFixed(s->fov*180.0/M_PI,1), s->id);
    fieldRow("rayCount", "Rays:", std::to_string(s->count), s->id);
    fieldRow("rayRange", "Range (m):", formatFixed(s->range,2), s->id);
    fullButton("rayWorldToggle", s->worldAligned ? "Mount: Gimballed (level)" : "Mount: Body (rotates)");
    actButton("rayHitType", s->senseHitType ? "Hit types: On (+2/ray)" : "Hit types: Off");
    ioNote(s->count * (s->senseHitType ? 3 : 1), 0);
    label("0 deg = forward, -90 = down. Each ray is", lm.fontTiny(), Theme::MutedText);
    curY -= lm.gapM();
    label("one network input (1 = touching).", lm.fontTiny(), Theme::MutedText);
    curY -= lm.gapL();
    deleteButton("deleteRaySensor", "Delete Ray Sensor");
}

void Builder::scannerProps() {
    auto* s = design ? design->findScanner(editor.getSelId()) : nullptr;
    if (!s) return;
    crumb("Robot > Terrain Scanner");
    title("Scanner #" + std::to_string(s->id));
    parentRow("host", "Parent:", s->body, -1);
    fieldRow("scanOffX", "Off X:", formatFixed(s->localOffset.x,2), s->id);
    fieldRow("scanOffY", "Off Y:", formatFixed(s->localOffset.y,2), s->id);
    fieldRow("scanCount", "Probes:", std::to_string(s->count), s->id);
    fieldRow("scanSpacing", "Spacing:", formatFixed(s->spacing,2), s->id);
    fieldRow("scanAhead", "Ahead (m):", formatFixed(s->startAhead,2), s->id);
    fieldRow("scanRange", "Range (m):", formatFixed(s->range,2), s->id);
    note("Ground height per probe,");
    note("relative to the host.");
    ioNote(s->count, 0);
    curY -= lm.gapS();
    deleteButton("deleteScanner", "Delete Scanner");
}

} // namespace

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
    Builder b(lm, editor, scroll, collapsed);
    switch (tab) {
    case RightTab::Train:   b.trainTab(); break;
    case RightTab::Terrain: b.terrainTab(); break;
    default:                b.robotTab(); break;
    }
    b.out.curY = b.curY;
    return std::move(b.out);
}

} // namespace mech
