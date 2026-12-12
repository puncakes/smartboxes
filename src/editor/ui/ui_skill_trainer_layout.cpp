// Skills & Sessions window, layout: where every row, button and text of the window goes this
// frame (SkillTrainer::build and the details column of the selected network or session).
// Drawing and input are in ui_skill_trainer.cpp.
#include "editor/ui/ui_skill_trainer.h"
#include "editor/ui/ui_fitness_editor.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "editor/editor.h"
#include "robot/robot_brain.h"
#include "render/renderer.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include "editor/ui/ui_skill_trainer_style.h"

namespace mech {

using namespace skilltrainer;
using ui::fitText;

namespace {

std::string fileName(const std::string& p) {
    return std::filesystem::path(p).filename().string();
}

std::string num(double v, int prec = 2) {
    return formatFixed(v, prec);
}

bool sessionActive(const SessionSnapshot& s) {
    using St = SessionSnapshot::State;
    return s.state == St::Starting || s.state == St::Running || s.state == St::Paused;
}

Color stateColor(SessionSnapshot::State s) {
    using St = SessionSnapshot::State;
    switch (s) {
        case St::Running: return kGood;
        case St::Starting:
        case St::Paused: return kBusy;
        case St::Error: return kBad;
        default: return Theme::MutedText;
    }
}

// Role in words, for headings and captions.
std::string slotHeading(const RobotDesign& d, const TrainTarget& t) {
    const DesignSubsystem* s = d.findSubsystem(t.subsystem);
    switch (t.role) {
        case TrainTarget::Role::Master: return "Master network";
        case TrainTarget::Role::Skill:
            return "Skill: " + ((s && t.skill < (int)s->skills.size()) ? s->skills[t.skill].name : std::string("?"));
        default: return "Network";
    }
}
std::string slotRowName(const RobotDesign& d, const TrainTarget& t) {
    const DesignSubsystem* s = d.findSubsystem(t.subsystem);
    switch (t.role) {
        case TrainTarget::Role::Master: return "Master";
        case TrainTarget::Role::Skill:
            return (s && t.skill < (int)s->skills.size()) ? s->skills[t.skill].name : std::string("?");
        default: return "Network";
    }
}
}  // namespace

SkillTrainer::Geometry SkillTrainer::build(const LayoutMetrics& lm, Editor& editor) {
    Geometry g;
    const RobotDesign& design = editor.design();

    // Resolve a selection asked for by show(): slot label or "s<id>".
    if (!_pendingSelect.empty()) {
        TrainTarget t;
        if (_pendingSelect[0] == 's' && _pendingSelect.size() > 1 && std::isdigit((unsigned char)_pendingSelect[1]))
            _sel = "s:" + _pendingSelect.substr(1);
        else if (parseTrainTarget(design, _pendingSelect, t)) {
            editor.slots().setSkillsController(t.subsystem);
            _sel = "n:" + slotSpec(t);
        }
        _pendingSelect.clear();
    }

    const double dw = std::min(lm.wPct(940), lm.winW - lm.wPct(20));
    const double dh = std::min(lm.hPct(640), lm.winH - lm.hPct(16));
    g.dialog = UIRect{(lm.winW - dw) * 0.5, (lm.winH - dh) * 0.5, dw, dh};
    const UIRect& d = g.dialog;
    const double pad = lm.wPct(14);
    const double top = d.y + d.h;
    const double btnH = lm.hPct(22), rowH = lm.hPct(24);
    const double fs = lm.fontSmall(), ft = lm.fontTiny();
    const double titleY = top - lm.hPct(30);

    auto text = [&](double x, double y, double s, const std::string& t, Color c) {
        g.texts.push_back({x, y, s, t, c});
    };
    auto widget = [&](const std::string& id, Kind k, UIRect r, const std::string& label, bool on = false,
                      bool enabled = true, const std::string& arg = "") -> Widget& {
        Widget w;
        w.id = id;
        w.kind = k;
        w.rect = r;
        w.label = label;
        w.on = on;
        w.enabled = enabled;
        w.arg = arg;
        g.widgets.push_back(w);
        return g.widgets.back();
    };
    auto btnW = [&](const std::string& label) { return measureText(label, fs) + lm.wPct(20); };

    // Title bar: name, controller picker, close.
    text(d.x + pad, titleY, lm.fontTitle(), "Skills & Training Sessions", Theme::TitleText);
    const double closeW = btnH;
    widget("close", Kind::Button, UIRect{d.x + d.w - pad - closeW, titleY - lm.hPct(4), closeW, btnH}, "x");
    const DesignSubsystem* sub = design.findSubsystem(editor.slots().skillsController());
    if (!sub) sub = &design.mainSub;
    if (design.subsystemIds().size() > 1) {
        const std::string lbl = "Controller: " + sub->name + "  >";
        const double w = btnW(lbl);
        widget("ctrl", Kind::Button, UIRect{d.x + d.w - pad - closeW - lm.wPct(10) - w, titleY - lm.hPct(4), w, btnH},
               lbl);
    }

    // Help strip along the bottom.
    g.help = UIRect{d.x + pad, d.y + lm.hPct(8), d.w - 2 * pad, lm.hPct(22)};
    const double bodyTop = titleY - lm.hPct(14);
    const double bodyBottom = g.help.y + g.help.h + lm.hPct(8);
    const double leftW = (d.w - 3 * pad) * 0.37;
    g.left = UIRect{d.x + pad, bodyBottom, leftW, bodyTop - bodyBottom};
    g.right = UIRect{g.left.x + leftW + pad, bodyBottom, d.w - 3 * pad - leftW, bodyTop - bodyBottom};
    g.fills.push_back({g.right, Color{0.135, 0.145, 0.18}});

    // ---- Left: networks of the controller ----
    const bool designLocked = editor.isSimRunning();
    double y = g.left.y + g.left.h - lm.hPct(16);
    text(g.left.x, y, lm.fontBody(), "Networks of " + sub->name, Theme::SubheadText);
    y -= lm.hPct(8);
    const std::vector<TrainTarget> slots = editor.slots().controllerSlots(sub->id);
    const double listsH = y - (g.left.y + btnH + lm.hPct(30));
    const int netRowsWanted = std::max(2, (int)slots.size());
    const double netH = std::min(listsH * 0.5, rowH * netRowsWanted + 4);
    g.netList = UIRect{g.left.x, y - netH, g.left.w, netH};
    g.fills.push_back({g.netList, kListBg});
    g.netRows = std::max(1, (int)((netH - 4) / rowH));
    g.netCount = (int)slots.size();
    _netScroll = std::clamp(_netScroll, 0, std::max(0, g.netCount - g.netRows));

    // Default selection: the first network.
    if (_sel.empty() && !slots.empty()) _sel = "n:" + slotSpec(slots.front());
    if (_sel.rfind("n:", 0) == 0) {  // still a network of this controller?
        TrainTarget t;
        const bool ok = parseSlotSpec(_sel.substr(2), t) && validTrainTarget(design, t);
        if (!ok && !slots.empty()) _sel = "n:" + slotSpec(slots.front());
    }
    if (_sel.rfind("s:", 0) == 0 && !editor.slots().sessions().find(std::atoi(_sel.c_str() + 2)) && !slots.empty())
        _sel = "n:" + slotSpec(slots.front());

    for (int i = _netScroll; i < g.netCount && i < _netScroll + g.netRows; ++i) {
        const TrainTarget& t = slots[i];
        const std::string spec = slotSpec(t);
        const UIRect r{g.netList.x + 2, g.netList.y + g.netList.h - 2 - rowH * (i - _netScroll + 1), g.netList.w - 4,
                       rowH};
        Widget& w =
            widget("net", Kind::Row, r, (t.role == TrainTarget::Role::Skill ? "   " : "") + slotRowName(design, t),
                   _sel == "n:" + spec, true, spec);
        // Status: training > trained > not trained.
        TrainingSession* ts = editor.slots().sessionForSlot(t);
        const SessionSnapshot snap = ts ? ts->snapshot() : SessionSnapshot{};
        const std::string file = editor.slots().slotFile(t);
        if (ts && sessionActive(snap) && !snap.playback) {
            w.right = "training, gen " + std::to_string(snap.generation);
            w.rightColor = kBusy;
        } else if (const NetworkFileInfo* info = editor.slots().slotFileInfo(file)) {
            w.right = "trained  " + num(info->fitness);
            w.rightColor = kGood;
        } else {
            w.right = "not trained";
            w.rightColor = Theme::HintText;
        }
    }
    y = g.netList.y - lm.hPct(6) - btnH;
    {
        const bool single = sub->mode == DesignSubsystem::Mode::Single;
        const std::string a = single ? "Make skill library" : "+ Add skill";
        const double w1 = (g.left.w - lm.wPct(8)) * 0.45;
        widget("addSkill", Kind::Button, UIRect{g.left.x, y, w1, btnH}, a, false, !designLocked);
        if (!single)
            widget("trainUntrained", Kind::Button,
                   UIRect{g.left.x + w1 + lm.wPct(8), y, g.left.w - w1 - lm.wPct(8), btnH}, "Train all untrained");
    }

    // ---- Left: sessions ----
    y -= lm.hPct(24);
    text(g.left.x, y, lm.fontBody(), "Training sessions", Theme::SubheadText);
    y -= lm.hPct(8);
    g.sesList = UIRect{g.left.x, g.left.y, g.left.w, y - g.left.y};
    g.fills.push_back({g.sesList, kListBg});
    g.sesRows = std::max(1, (int)((g.sesList.h - 4) / rowH));
    const auto& sessions = editor.slots().sessions().sessions();
    g.sesCount = (int)sessions.size();
    _sesScroll = std::clamp(_sesScroll, 0, std::max(0, g.sesCount - g.sesRows));
    if (sessions.empty())
        text(g.sesList.x + lm.wPct(8), g.sesList.y + g.sesList.h - rowH + lm.hPct(4), ft,
             "None yet. Select a network and press Start training.", Theme::HintText);
    for (int i = _sesScroll; i < g.sesCount && i < _sesScroll + g.sesRows; ++i) {
        const TrainingSession& s = *sessions[i];
        const SessionSnapshot snap = s.snapshot();
        const UIRect r{g.sesList.x + 2, g.sesList.y + g.sesList.h - 2 - rowH * (i - _sesScroll + 1), g.sesList.w - 4,
                       rowH};
        std::string label = "#" + std::to_string(s.id()) + " " + s.label();
        if (s.designName() != design.name) label += " (" + s.designName() + ")";
        Widget& w =
            widget("ses", Kind::Row, r, label, _sel == "s:" + std::to_string(s.id()), true, std::to_string(s.id()));
        w.rightColor = stateColor(snap.state);
        if (snap.state == SessionSnapshot::State::Running || snap.state == SessionSnapshot::State::Paused)
            w.right = (snap.state == SessionSnapshot::State::Paused ? "paused  " : "") +
                      (snap.playback ? std::string("playing")
                                     : "gen " + std::to_string(snap.generation) +
                                           (snap.hasChampion ? "  " + num(snap.champion) : ""));
        else
            w.right = sessionStateName(snap.state);
        if (s.inForeground()) w.right += "  (main window)";
    }

    // ---- Right: details ----
    if (_sel.rfind("n:", 0) == 0)
        buildNetworkDetails(g, lm, editor, _sel.substr(2));
    else if (_sel.rfind("s:", 0) == 0)
        buildSessionDetails(g, lm, editor, std::atoi(_sel.c_str() + 2));
    return g;
}

// The right-hand details column, laid out top to bottom: y is the current line. Every widget it
// adds targets `spec` (the selected network).
struct SkillTrainer::DetailsColumn {
    Geometry& g;
    const LayoutMetrics& lm;
    std::string spec;
    double x, w, y;
    double btnH, fs, ft;
    bool locked;  // the main window is running: the design cannot change

    void text(double tx, double ty, double s, const std::string& str, Color color) {
        g.texts.push_back({tx, ty, s, fitText(str, s, x + w - tx), color});
    }
    Widget& widget(const std::string& id, Kind k, UIRect r, const std::string& label, bool on = false,
                   bool enabled = true) {
        Widget wd;
        wd.id = id;
        wd.kind = k;
        wd.rect = r;
        wd.label = label;
        wd.on = on;
        wd.enabled = enabled;
        wd.arg = spec;
        g.widgets.push_back(wd);
        return g.widgets.back();
    }
    double btnW(const std::string& label) const { return measureText(label, fs) + lm.wPct(22); }
    // Section caption with a rule under it.
    void heading(const std::string& h) {
        y -= lm.hPct(26);
        text(x, y, fs, h, Theme::CaptionText);
        g.fills.push_back({UIRect{x, y - lm.hPct(4), w, 1.0}, Theme::Divider});
        y -= lm.hPct(20);
    }
};

// Details of the selected network (a controller slot): what it is, its saved file, what it trains
// with, and its sessions.
void SkillTrainer::buildNetworkDetails(Geometry& g, const LayoutMetrics& lm, Editor& editor, const std::string& spec) {
    TrainTarget t;
    if (!parseSlotSpec(spec, t) || !validTrainTarget(editor.design(), t)) return;
    const double pad = lm.wPct(12);
    DetailsColumn c{g,
                    lm,
                    spec,
                    g.right.x + pad,
                    g.right.w - 2 * pad,
                    g.right.y + g.right.h - lm.hPct(24),
                    lm.hPct(22),
                    lm.fontSmall(),
                    lm.fontTiny(),
                    editor.isSimRunning()};
    detailsIntro(c, editor, t);
    detailsSavedNetwork(c, editor, t);
    detailsGoal(c, editor, t);
    detailsCourse(c, editor, t);
    detailsTrainingSettings(c, editor, t);
    detailsTrain(c, editor, t);
    detailsSessions(c, editor, t);
    if (c.locked)
        c.text(c.x, c.g.right.y + c.lm.hPct(6), c.ft,
               "The main window is running: stop it (Space) to change the design.", kBusy);
}

// Title, what kind of network it is, and (skills) the name field.
void SkillTrainer::detailsIntro(DetailsColumn& c, Editor& editor, const TrainTarget& t) {
    const RobotDesign& design = editor.design();
    const DesignSubsystem* sub = design.findSubsystem(t.subsystem);
    c.text(c.x, c.y, c.lm.fontTitle(), slotHeading(design, t), Theme::SelectionTitle);
    c.y -= c.lm.hPct(20);
    switch (t.role) {
        case TrainTarget::Role::Master:
            c.text(c.x, c.y, c.ft, "Decides which skill runs. While it trains, every skill plays its saved network.",
                   Theme::MutedText);
            break;
        case TrainTarget::Role::Skill:
            c.text(c.x, c.y, c.ft, "One behaviour of " + sub->name + ". It trains alone: the master is not used.",
                   Theme::MutedText);
            break;
        default: c.text(c.x, c.y, c.ft, "The only network of " + sub->name + ".", Theme::MutedText); break;
    }

    if (t.role == TrainTarget::Role::Skill) {
        c.y -= c.lm.hPct(30);
        c.text(c.x, c.y + c.lm.hPct(6), c.fs, "Name", Theme::LabelText);
        const double lx = c.x + c.lm.wPct(70);
        Widget& nw = c.widget("name", Kind::Field, UIRect{lx, c.y, std::min(c.lm.wPct(220), c.w - (lx - c.x)), c.btnH},
                              sub->skills[t.skill].name, false, !c.locked);
        nw.on = isEditing(nw);
    }
}

void SkillTrainer::detailsSavedNetwork(DetailsColumn& c, Editor& editor, const TrainTarget& t) {
    c.heading("SAVED NETWORK");
    const std::string file = editor.slots().slotFile(t);
    if (const NetworkFileInfo* info = editor.slots().slotFileInfo(file)) {
        {
            const bool armed = _armed == "resetNet" + c.spec;
            const std::string r = armed ? "Click again to reset" : "Reset network";
            Widget& rw =
                c.widget("resetNet", Kind::Button, UIRect{c.x + c.w - c.btnW(r), c.y - c.lm.hPct(6), c.btnW(r), c.btnH},
                         r, armed, !c.locked);
            if (armed) rw.labelColor = kBad;
        }
        c.text(c.x, c.y, c.fs, fileName(file), kGood);
        c.y -= c.lm.hPct(18);
        c.text(c.x, c.y, c.ft,
               "Fitness " + num(info->fitness) +
                   (info->generation >= 0 ? " at generation " + std::to_string(info->generation) : ""),
               Theme::MutedText);
    } else {
        c.text(c.x, c.y, c.fs, "Not trained yet", Theme::HintText);
        c.y -= c.lm.hPct(18);
        c.text(c.x, c.y, c.ft,
               file.empty() ? "Training saves it to a new file next to the design."
                            : "Training saves it to " + fileName(file) + ".",
               Theme::MutedText);
    }
}

void SkillTrainer::detailsGoal(DetailsColumn& c, Editor& editor, const TrainTarget& t) {
    c.heading("GOAL (FITNESS)");
    const FitnessConfig fit = editor.slots().slotFitness(t);
    const bool own = editor.slots().slotHasOwnFitness(t);
    c.text(c.x, c.y, c.fs, FitnessEditor::formula(fit, editor.design()), Color{0.65, 0.85, 0.55});
    c.y -= c.lm.hPct(18);
    c.text(c.x, c.y, c.ft,
           own ? "This skill's own fitness."
               : (t.role == TrainTarget::Role::Skill ? "Uses the design's fitness (edit it to give the skill its own)."
                                                     : "The design's fitness."),
           Theme::MutedText);
    c.y -= c.lm.hPct(8) + c.btnH;
    c.widget("fitness", Kind::Button, UIRect{c.x, c.y, c.btnW("Edit fitness..."), c.btnH}, "Edit fitness...", false,
             !c.locked);
    c.y -= c.lm.hPct(4);
}

void SkillTrainer::detailsCourse(DetailsColumn& c, Editor& editor, const TrainTarget& t) {
    c.heading("COURSE (TERRAIN)");
    std::string desc;
    const TerrainDesign terrain = editor.slots().slotTerrain(t, &desc);
    const std::string dir = !terrain.hasFinish()               ? "open ground, no finish line"
                            : terrain.finishX < terrain.spawnX ? "runs left  <-"
                                                               : "runs right  ->";
    c.text(c.x, c.y, c.fs, desc + "   " + dir, Theme::SubheadText);
    c.y -= c.lm.hPct(8) + c.btnH;
    {
        double bx = c.x;
        const bool ownTerrain = editor.slots().slotHasOwnTerrain(t);
        const std::string a = "Same as design", b = "Use editor's terrain";
        c.widget("terrainDesign", Kind::Toggle, UIRect{bx, c.y, c.btnW(a), c.btnH}, a, !ownTerrain, !c.locked);
        bx += c.btnW(a) + c.lm.wPct(6);
        c.widget("terrainEditor", Kind::Button, UIRect{bx, c.y, c.btnW(b), c.btnH}, b, false, !c.locked);
        bx += c.btnW(b) + c.lm.wPct(14);
        const std::string f = "Flip direction";
        c.widget("flip", Kind::Toggle, UIRect{bx, c.y, c.btnW(f), c.btnH}, f, editor.slots().slotTerrainFlipped(t),
                 !c.locked);
    }
    if (const int mis = editor.slots().slotDirectionMismatch(t)) {
        c.y -= c.lm.hPct(24);
        c.g.fills.push_back({UIRect{c.x - 4, c.y - c.lm.hPct(5), c.w + 8, c.lm.hPct(20)}, kWarnBg});
        c.text(c.x, c.y, c.ft,
               std::string("The fitness rewards moving ") + (mis > 0 ? "right" : "left") +
                   ", but this course runs the other way. Flip direction to fix it.",
               kBusy);
        for (auto& wd : c.g.widgets)
            if (wd.id == "flip") wd.labelColor = kBusy;  // outline the fix
    }
}

// Training parameters: the Train tab's, or this network's own.
void SkillTrainer::detailsTrainingSettings(DetailsColumn& c, Editor& editor, const TrainTarget& t) {
    c.heading("TRAINING SETTINGS");
    {
        const bool ownTrain = editor.slots().slotHasOwnTraining(t);
        const EvolutionConfig cfg = editor.slots().slotConfig(t);
        c.y -= c.btnH - c.lm.hPct(12);
        double bx = c.x;
        const std::string a = "Same as Train tab", b = "Own settings";
        c.widget("trainSame", Kind::Toggle, UIRect{bx, c.y, c.btnW(a), c.btnH}, a, !ownTrain, !c.locked);
        bx += c.btnW(a) + c.lm.wPct(6);
        c.widget("trainOwn", Kind::Toggle, UIRect{bx, c.y, c.btnW(b), c.btnH}, b, ownTrain, !c.locked);
        bx += c.btnW(b) + c.lm.wPct(14);
        const std::string st = std::string("Strategy: ") + strategyName(cfg.strategy);
        c.widget("trainStrategy", Kind::Button, UIRect{bx, c.y, c.btnW(st), c.btnH}, st, false, !c.locked);
        bx += c.btnW(st) + c.lm.wPct(14);
        if (editor.slots().slotCanRandomize(t))
            c.widget("trainRandom", Kind::Check, UIRect{bx, c.y + c.btnH * 0.15, c.btnH * 0.7, c.btnH * 0.7},
                     "New seed each gen", cfg.env.procedural, !c.locked);
        // Numbers: label + field, in one row.
        c.y -= c.lm.hPct(8) + c.btnH;
        struct F {
            const char* id;
            const char* label;
            std::string value;
        };
        const F fields[] = {
            {"trainPop", "Pop", std::to_string(cfg.population)},
            {"trainGens", "Gens", std::to_string(cfg.generations)},
            {"trainDur", "Time s", formatFixed(cfg.duration, 1)},
            {"trainStep", "Step", formatFixed(cfg.timeStep, 3)},
            {"trainGrav", "Gravity", formatFixed(cfg.gravity.y, 2)},
        };
        const double gap = c.lm.wPct(10), labelGap = c.lm.wPct(4);
        double labelsW = 0;
        for (auto& f : fields) labelsW += measureText(f.label, c.ft) + labelGap;
        const double fieldW = std::min(c.lm.wPct(70), (c.w - labelsW - gap * 4) / 5.0);
        bx = c.x;
        for (auto& f : fields) {
            c.g.texts.push_back(
                {bx, c.y + (c.btnH - 7 * c.ft) * 0.5, c.ft, f.label, ownTrain ? Theme::LabelText : Theme::HintText});
            bx += measureText(f.label, c.ft) + labelGap;
            Widget& fw = c.widget(f.id, Kind::Field, UIRect{bx, c.y, fieldW, c.btnH}, f.value, false, !c.locked);
            fw.on = isEditing(fw);
            bx += fieldW + gap;
        }
        if (!ownTrain) {
            c.y -= c.lm.hPct(16);
            c.text(c.x, c.y, c.ft, "The Train tab's settings. Change any value to give this network its own.",
                   Theme::MutedText);
        }
    }
}

// Train / watch / reset buttons.
void SkillTrainer::detailsTrain(DetailsColumn& c, Editor& editor, const TrainTarget& t) {
    const std::string file = editor.slots().slotFile(t);
    const DesignSubsystem* sub = editor.design().findSubsystem(t.subsystem);
    c.heading("TRAIN");
    {
        const std::string a = "Start training";
        const double tw = c.btnW(a) + c.lm.wPct(20);
        c.widget("train", Kind::Button, UIRect{c.x, c.y - c.btnH + c.lm.hPct(12), tw, c.btnH + 0}, a);
        const NetworkFileInfo* info = editor.slots().slotFileInfo(file);
        const std::string cap = info ? "Continues from " + fileName(file) + " (fitness " + num(info->fitness) + ")"
                                     : "Starts from random networks";
        c.text(c.x + tw + c.lm.wPct(10), c.y - c.btnH + c.lm.hPct(12) + (c.btnH - 7 * c.ft) * 0.5, c.ft, cap,
               Theme::MutedText);
        c.y -= c.btnH + c.lm.hPct(2);
        if (t.role == TrainTarget::Role::Master) {
            std::string missing;
            for (auto& sk : sub->skills)
                if (!networkFileExists(sk.network)) missing += (missing.empty() ? "" : ", ") + sk.name;
            if (!missing.empty()) {
                c.text(c.x, c.y, c.ft,
                       "Untrained skills (" + missing + ") do nothing while the master trains: train them first.",
                       kBusy);
                c.y -= c.lm.hPct(16);
            }
        }
        c.y -= c.btnH;
        const std::string p = "Play saved network";
        double bx = c.x;
        c.widget("play", Kind::Button, UIRect{bx, c.y, c.btnW(p), c.btnH}, p, false, info != nullptr);
        bx += c.btnW(p) + c.lm.wPct(8);
        if (t.role == TrainTarget::Role::Skill) {
            const bool armed = _armed == "remove" + c.spec;
            const std::string r = armed ? "Click again to remove" : "Remove skill";
            Widget& rm = c.widget("remove", Kind::Button, UIRect{c.x + c.w - c.btnW(r), c.y, c.btnW(r), c.btnH}, r,
                                  armed, !c.locked);
            if (armed) rm.labelColor = kBad;
        }
    }
}

void SkillTrainer::detailsSessions(DetailsColumn& c, Editor& editor, const TrainTarget& t) {
    const RobotDesign& design = editor.design();
    std::vector<const TrainingSession*> mine;
    for (auto& s : editor.slots().sessions().sessions())
        if (s->target() == t && s->designName() == design.name) mine.push_back(s.get());
    if (!mine.empty()) {
        c.heading("ITS SESSIONS");
        const double rowH = c.lm.hPct(22);
        for (const TrainingSession* s : mine) {
            if (c.y - rowH < c.g.right.y + c.lm.hPct(4)) break;
            const SessionSnapshot snap = s->snapshot();
            Widget wd;
            wd.id = "ses";
            wd.kind = Kind::Row;
            wd.arg = std::to_string(s->id());
            wd.rect = UIRect{c.x, c.y - rowH + c.lm.hPct(14), c.w, rowH};
            wd.label = "#" + std::to_string(s->id()) + " " + s->label();
            wd.right = std::string(sessionStateName(snap.state)) +
                       (snap.playback ? "" : ", gen " + std::to_string(snap.generation)) +
                       (snap.hasChampion ? ", best " + num(snap.champion) : "");
            wd.rightColor = stateColor(snap.state);
            c.g.widgets.push_back(wd);
            c.y -= rowH;
        }
    }
}

void SkillTrainer::buildSessionDetails(Geometry& g, const LayoutMetrics& lm, Editor& editor, int id) {
    TrainingSession* s = editor.slots().sessions().find(id);
    if (!s) return;
    const SessionSnapshot snap = s->snapshot();
    const bool live = sessionActive(snap);
    const double pad = lm.wPct(12);
    const double x = g.right.x + pad, w = g.right.w - 2 * pad;
    const double btnH = lm.hPct(22);
    const double fs = lm.fontSmall(), ft = lm.fontTiny();
    const std::string ids = std::to_string(id);
    double y = g.right.y + g.right.h - lm.hPct(24);

    auto text = [&](double tx, double ty, double sc, const std::string& str, Color c) {
        g.texts.push_back({tx, ty, sc, fitText(str, sc, x + w - tx), c});
    };
    auto widget = [&](const std::string& wid, Kind k, UIRect r, const std::string& label, bool on = false,
                      bool enabled = true) -> Widget& {
        Widget wd;
        wd.id = wid;
        wd.kind = k;
        wd.rect = r;
        wd.label = label;
        wd.on = on;
        wd.enabled = enabled;
        wd.arg = ids;
        g.widgets.push_back(wd);
        return g.widgets.back();
    };
    auto btnW = [&](const std::string& label) { return measureText(label, fs) + lm.wPct(22); };

    // Header
    const std::string head = "Session #" + ids + ": " + s->label();
    text(x, y, lm.fontTitle(), head, Theme::SelectionTitle);
    {
        const std::string st = sessionStateName(snap.state);
        g.texts.push_back({x + w - measureText(st, lm.fontBody()), y, lm.fontBody(), st, stateColor(snap.state)});
    }
    y -= lm.hPct(20);
    std::string sub = "Design " + s->designName();
    sub += s->slotPath().empty() ? "  -  no network file" : "  -  saves to " + fileName(s->slotPath());
    text(x, y, ft, sub, Theme::MutedText);
    if (snap.state == SessionSnapshot::State::Error) {
        y -= lm.hPct(16);
        text(x, y, ft, "Error: " + snap.error, kBad);
    }
    if (editor.design().name == s->designName()) {
        const std::string a = "Go to network";
        widget("gotoNet", Kind::Button, UIRect{x + w - btnW(a), y - lm.hPct(6), btnW(a), btnH}, a);
    }
    if (!s->summary().empty()) {  // what this run was started with (fixed for the run)
        y -= lm.hPct(22);
        text(x, y, ft, s->summary(), Theme::SubheadText);
    }

    // View tabs + view
    y -= lm.hPct(14) + btnH;
    {
        const std::string a = "Live: current leader", b = "Replay: best so far";
        widget("viewLive", Kind::Toggle, UIRect{x, y, btnW(a), btnH}, a, !_replay);
        widget("viewReplay", Kind::Toggle, UIRect{x + btnW(a) + lm.wPct(6), y, btnW(b), btnH}, b, _replay,
               !snap.playback);
        if (s->inForeground())
            text(x + btnW(a) + btnW(b) + lm.wPct(16), y + (btnH - 7 * ft) * 0.5, ft, "Also shown in the main window",
                 Theme::HintText);
    }
    const double controlsH = 3 * (btnH + lm.hPct(6)) + lm.hPct(10);
    const double graphH = lm.hPct(64);
    const double statsH = lm.hPct(22);
    const double viewTop = y - lm.hPct(4);
    const double viewBottom = g.right.y + lm.hPct(8) + controlsH + graphH + statsH + lm.hPct(10);
    g.view = UIRect{x, viewBottom, w, std::max(lm.hPct(60), viewTop - viewBottom)};
    g.viewSession = id;
    if (snap.playback && _replay) _replay = false;
    g.viewEmpty = !live && !snap.hasChampion;

    // Stats + graph
    y = g.view.y - lm.hPct(18);
    {
        std::string st;
        if (snap.playback)
            st = "Playing the saved network (no training)";
        else {
            st = "Generation " + std::to_string(snap.generation) + " / " + std::to_string(snap.maxGenerations);
            if (snap.hasChampion)
                st += "    best " + num(snap.champion) + " (gen " + std::to_string(snap.championGeneration) + ")";
            if (snap.savedVersion >= 0)
                st += snap.savedVersion == snap.championVersion ? "    saved" : "    newer best not saved";
            else if (snap.hasChampion)
                st += "    not saved";
        }
        text(x, y, ft, st, Theme::SubheadText);
    }
    g.graph = UIRect{x, y - lm.hPct(6) - graphH, w, graphH};
    g.history = snap.history;
    y = g.graph.y;

    // Controls, three rows grouped by purpose.
    const double gap = lm.wPct(6), rowGap = lm.hPct(6);
    y -= lm.hPct(10) + btnH;
    {  // Run
        double bx = x;
        const std::string p = s->paused() ? "Resume" : "Pause";
        widget("pause", Kind::Button, UIRect{bx, y, btnW(p), btnH}, p, s->paused(), live && !s->inForeground());
        bx += btnW(p) + gap;
        widget("stop", Kind::Button, UIRect{bx, y, btnW("Stop"), btnH}, "Stop", false, live);
        bx += btnW("Stop") + gap;
        widget("restart", Kind::Button, UIRect{bx, y, btnW("Restart"), btnH}, "Restart");
        bx += btnW("Restart") + gap * 3;
        const std::string f = "Train fast";
        widget("fast", Kind::Check, UIRect{bx, y + btnH * 0.15, btnH * 0.7, btnH * 0.7}, f + "  (off: real time)",
               s->speed() == TrainingSession::Speed::Fast, !snap.playback);
    }
    y -= btnH + rowGap;
    {  // Results
        double bx = x;
        widget("save", Kind::Button, UIRect{bx, y, btnW("Save best now"), btnH}, "Save best now", false,
               snap.hasChampion && !s->slotPath().empty() && !snap.playback);
        bx += btnW("Save best now") + gap * 3;
        widget("autoSave", Kind::Check, UIRect{bx, y + btnH * 0.15, btnH * 0.7, btnH * 0.7}, "Auto-save each new best",
               s->autoSave(), !s->slotPath().empty() && !snap.playback);
    }
    y -= btnH + rowGap;
    {  // View / end
        const std::string v = s->inForeground() ? "Shown in main window" : "Watch in main window";
        widget("watchMain", Kind::Button, UIRect{x, y, btnW(v), btnH}, v, s->inForeground(),
               live && !s->inForeground());
        const bool unsaved = snap.hasChampion && snap.savedVersion != snap.championVersion && !snap.playback;
        const bool armed = _armed == "closeSession" + ids;
        const std::string c = armed ? "Not saved - click again" : "Close session";
        Widget& cw = widget("closeSession", Kind::Button, UIRect{x + w - btnW(c), y, btnW(c), btnH}, c, armed);
        if (armed) cw.labelColor = kBad;
        cw.right = unsaved ? "unsaved" : "";
    }
}

// ---------------------------------------------------------------------------
// Rendering
// ---------------------------------------------------------------------------

}  // namespace mech
