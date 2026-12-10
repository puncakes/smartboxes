// Skills & Sessions window: manage and train the networks of one controller,
// and watch / control every background training session.
#include "editor/ui/ui_skill_trainer.h"
#include "editor/ui/ui_help.h"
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

namespace mech {

namespace {
using ui::fitText;

constexpr Color kGood{0.55, 0.88, 0.55};
constexpr Color kBusy{0.95, 0.82, 0.45};
constexpr Color kBad{0.95, 0.55, 0.45};
constexpr Color kWarnBg{0.30, 0.20, 0.12};
constexpr Color kListBg{0.12, 0.125, 0.155};
constexpr Color kSelBg{0.22, 0.30, 0.42};
constexpr Color kHoverBg{0.19, 0.20, 0.25};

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

void SkillTrainer::hide() {
    _visible = false;
    _armed.clear();
    cancelEdit();
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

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

void SkillTrainer::buildNetworkDetails(Geometry& g, const LayoutMetrics& lm, Editor& editor, const std::string& spec) {
    TrainTarget t;
    const RobotDesign& design = editor.design();
    if (!parseSlotSpec(spec, t) || !validTrainTarget(design, t)) return;
    const DesignSubsystem* sub = design.findSubsystem(t.subsystem);
    const bool locked = editor.isSimRunning();
    const double pad = lm.wPct(12);
    const double x = g.right.x + pad, w = g.right.w - 2 * pad;
    const double btnH = lm.hPct(22);
    const double fs = lm.fontSmall(), ft = lm.fontTiny();
    double y = g.right.y + g.right.h - lm.hPct(24);

    auto text = [&](double tx, double ty, double s, const std::string& str, Color c) {
        g.texts.push_back({tx, ty, s, fitText(str, s, x + w - tx), c});
    };
    auto widget = [&](const std::string& id, Kind k, UIRect r, const std::string& label, bool on = false,
                      bool enabled = true) -> Widget& {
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
    };
    auto btnW = [&](const std::string& label) { return measureText(label, fs) + lm.wPct(22); };
    auto heading = [&](const std::string& h) {
        y -= lm.hPct(26);
        text(x, y, fs, h, Theme::CaptionText);
        g.fills.push_back({UIRect{x, y - lm.hPct(4), w, 1.0}, Theme::Divider});
        y -= lm.hPct(20);
    };

    text(x, y, lm.fontTitle(), slotHeading(design, t), Theme::SelectionTitle);
    y -= lm.hPct(20);
    switch (t.role) {
        case TrainTarget::Role::Master:
            text(x, y, ft, "Decides which skill runs. While it trains, every skill plays its saved network.",
                 Theme::MutedText);
            break;
        case TrainTarget::Role::Skill:
            text(x, y, ft, "One behaviour of " + sub->name + ". It trains alone: the master is not used.",
                 Theme::MutedText);
            break;
        default: text(x, y, ft, "The only network of " + sub->name + ".", Theme::MutedText); break;
    }

    if (t.role == TrainTarget::Role::Skill) {
        y -= lm.hPct(30);
        text(x, y + lm.hPct(6), fs, "Name", Theme::LabelText);
        const double lx = x + lm.wPct(70);
        Widget& nw = widget("name", Kind::Field, UIRect{lx, y, std::min(lm.wPct(220), w - (lx - x)), btnH},
                            sub->skills[t.skill].name, false, !locked);
        nw.on = isEditing(nw);
    }

    // Saved network
    heading("SAVED NETWORK");
    const std::string file = editor.slots().slotFile(t);
    if (const NetworkFileInfo* info = editor.slots().slotFileInfo(file)) {
        {
            const bool armed = _armed == "resetNet" + spec;
            const std::string r = armed ? "Click again to reset" : "Reset network";
            Widget& rw = widget("resetNet", Kind::Button, UIRect{x + w - btnW(r), y - lm.hPct(6), btnW(r), btnH}, r,
                                armed, !locked);
            if (armed) rw.labelColor = kBad;
        }
        text(x, y, fs, fileName(file), kGood);
        y -= lm.hPct(18);
        text(x, y, ft,
             "Fitness " + num(info->fitness) +
                 (info->generation >= 0 ? " at generation " + std::to_string(info->generation) : ""),
             Theme::MutedText);
    } else {
        text(x, y, fs, "Not trained yet", Theme::HintText);
        y -= lm.hPct(18);
        text(x, y, ft,
             file.empty() ? "Training saves it to a new file next to the design."
                          : "Training saves it to " + fileName(file) + ".",
             Theme::MutedText);
    }

    // Goal
    heading("GOAL (FITNESS)");
    const FitnessConfig fit = editor.slots().slotFitness(t);
    const bool own = editor.slots().slotHasOwnFitness(t);
    text(x, y, fs, fit.formula(), Color{0.65, 0.85, 0.55});
    y -= lm.hPct(18);
    text(x, y, ft,
         own ? "This skill's own fitness."
             : (t.role == TrainTarget::Role::Skill ? "Uses the design's fitness (edit it to give the skill its own)."
                                                   : "The design's fitness."),
         Theme::MutedText);
    y -= lm.hPct(8) + btnH;
    widget("fitness", Kind::Button, UIRect{x, y, btnW("Edit fitness..."), btnH}, "Edit fitness...", false, !locked);
    y -= lm.hPct(4);

    // Course
    heading("COURSE (TERRAIN)");
    std::string desc;
    const TerrainDesign terrain = editor.slots().slotTerrain(t, &desc);
    const std::string dir = !terrain.hasFinish()               ? "open ground, no finish line"
                            : terrain.finishX < terrain.spawnX ? "runs left  <-"
                                                               : "runs right  ->";
    text(x, y, fs, desc + "   " + dir, Theme::SubheadText);
    y -= lm.hPct(8) + btnH;
    {
        double bx = x;
        const bool ownTerrain = editor.slots().slotHasOwnTerrain(t);
        const std::string a = "Same as design", b = "Use editor's terrain";
        widget("terrainDesign", Kind::Toggle, UIRect{bx, y, btnW(a), btnH}, a, !ownTerrain, !locked);
        bx += btnW(a) + lm.wPct(6);
        widget("terrainEditor", Kind::Button, UIRect{bx, y, btnW(b), btnH}, b, false, !locked);
        bx += btnW(b) + lm.wPct(14);
        const std::string f = "Flip direction";
        widget("flip", Kind::Toggle, UIRect{bx, y, btnW(f), btnH}, f, editor.slots().slotTerrainFlipped(t), !locked);
    }
    if (const int mis = editor.slots().slotDirectionMismatch(t)) {
        y -= lm.hPct(24);
        g.fills.push_back({UIRect{x - 4, y - lm.hPct(5), w + 8, lm.hPct(20)}, kWarnBg});
        text(x, y, ft,
             std::string("The fitness rewards moving ") + (mis > 0 ? "right" : "left") +
                 ", but this course runs the other way. Flip direction to fix it.",
             kBusy);
        for (auto& wd : g.widgets)
            if (wd.id == "flip") wd.labelColor = kBusy;  // outline the fix
    }

    // Training parameters: the Train tab's, or this network's own.
    heading("TRAINING SETTINGS");
    {
        const bool ownTrain = editor.slots().slotHasOwnTraining(t);
        const EvolutionConfig cfg = editor.slots().slotConfig(t);
        y -= btnH - lm.hPct(12);
        double bx = x;
        const std::string a = "Same as Train tab", b = "Own settings";
        widget("trainSame", Kind::Toggle, UIRect{bx, y, btnW(a), btnH}, a, !ownTrain, !locked);
        bx += btnW(a) + lm.wPct(6);
        widget("trainOwn", Kind::Toggle, UIRect{bx, y, btnW(b), btnH}, b, ownTrain, !locked);
        bx += btnW(b) + lm.wPct(14);
        const std::string st = std::string("Strategy: ") + strategyName(cfg.strategy);
        widget("trainStrategy", Kind::Button, UIRect{bx, y, btnW(st), btnH}, st, false, !locked);
        bx += btnW(st) + lm.wPct(14);
        if (editor.slots().slotCanRandomize(t))
            widget("trainRandom", Kind::Check, UIRect{bx, y + btnH * 0.15, btnH * 0.7, btnH * 0.7}, "New seed each gen",
                   cfg.env.procedural, !locked);
        // Numbers: label + field, in one row.
        y -= lm.hPct(8) + btnH;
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
        const double gap = lm.wPct(10), labelGap = lm.wPct(4);
        double labelsW = 0;
        for (auto& f : fields) labelsW += measureText(f.label, ft) + labelGap;
        const double fieldW = std::min(lm.wPct(70), (w - labelsW - gap * 4) / 5.0);
        bx = x;
        for (auto& f : fields) {
            g.texts.push_back(
                {bx, y + (btnH - 7 * ft) * 0.5, ft, f.label, ownTrain ? Theme::LabelText : Theme::HintText});
            bx += measureText(f.label, ft) + labelGap;
            Widget& fw = widget(f.id, Kind::Field, UIRect{bx, y, fieldW, btnH}, f.value, false, !locked);
            fw.on = isEditing(fw);
            bx += fieldW + gap;
        }
        if (!ownTrain) {
            y -= lm.hPct(16);
            text(x, y, ft, "The Train tab's settings. Change any value to give this network its own.",
                 Theme::MutedText);
        }
    }

    // Train
    heading("TRAIN");
    {
        const std::string a = "Start training";
        const double tw = btnW(a) + lm.wPct(20);
        widget("train", Kind::Button, UIRect{x, y - btnH + lm.hPct(12), tw, btnH + 0}, a);
        const NetworkFileInfo* info = editor.slots().slotFileInfo(file);
        const std::string cap = info ? "Continues from " + fileName(file) + " (fitness " + num(info->fitness) + ")"
                                     : "Starts from random networks";
        text(x + tw + lm.wPct(10), y - btnH + lm.hPct(12) + (btnH - 7 * ft) * 0.5, ft, cap, Theme::MutedText);
        y -= btnH + lm.hPct(2);
        if (t.role == TrainTarget::Role::Master) {
            std::string missing;
            for (auto& sk : sub->skills)
                if (!networkFileExists(sk.network)) missing += (missing.empty() ? "" : ", ") + sk.name;
            if (!missing.empty()) {
                text(x, y, ft,
                     "Untrained skills (" + missing + ") do nothing while the master trains: train them first.", kBusy);
                y -= lm.hPct(16);
            }
        }
        y -= btnH;
        const std::string p = "Play saved network";
        double bx = x;
        widget("play", Kind::Button, UIRect{bx, y, btnW(p), btnH}, p, false, info != nullptr);
        bx += btnW(p) + lm.wPct(8);
        if (t.role == TrainTarget::Role::Skill) {
            const bool armed = _armed == "remove" + spec;
            const std::string r = armed ? "Click again to remove" : "Remove skill";
            Widget& rm = widget("remove", Kind::Button, UIRect{x + w - btnW(r), y, btnW(r), btnH}, r, armed, !locked);
            if (armed) rm.labelColor = kBad;
        }
    }

    // Sessions of this network
    std::vector<const TrainingSession*> mine;
    for (auto& s : editor.slots().sessions().sessions())
        if (s->target() == t && s->designName() == design.name) mine.push_back(s.get());
    if (!mine.empty()) {
        heading("ITS SESSIONS");
        const double rowH = lm.hPct(22);
        for (const TrainingSession* s : mine) {
            if (y - rowH < g.right.y + lm.hPct(4)) break;
            const SessionSnapshot snap = s->snapshot();
            Widget wd;
            wd.id = "ses";
            wd.kind = Kind::Row;
            wd.arg = std::to_string(s->id());
            wd.rect = UIRect{x, y - rowH + lm.hPct(14), w, rowH};
            wd.label = "#" + std::to_string(s->id()) + " " + s->label();
            wd.right = std::string(sessionStateName(snap.state)) +
                       (snap.playback ? "" : ", gen " + std::to_string(snap.generation)) +
                       (snap.hasChampion ? ", best " + num(snap.champion) : "");
            wd.rightColor = stateColor(snap.state);
            g.widgets.push_back(wd);
            y -= rowH;
        }
    }
    if (locked)
        text(x, g.right.y + lm.hPct(6), ft, "The main window is running: stop it (Space) to change the design.", kBusy);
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

void SkillTrainer::render(Renderer& r, const LayoutMetrics& lm, Editor& editor) {
    if (!_visible) return;
    Geometry g = build(lm, editor);
    const UIRect& d = g.dialog;
    const auto [mx, uiY] = ui::mousePos(r, lm.winH);

    drawUIRect(r, 0, 0, lm.winW, lm.winH, Color{0, 0, 0, 0.45});
    drawUIRect(r, d, Theme::DialogBg);
    drawUIRectOutline(r, d, Theme::DialogBorder);
    for (auto& [rect, c] : g.fills) drawUIRect(r, rect, c);
    drawUIRectOutline(r, g.netList, Theme::SubBorder);
    drawUIRectOutline(r, g.sesList, Theme::SubBorder);
    drawUIRectOutline(r, g.right, Theme::SubBorder);

    // Session view (world drawing; restores the UI projection).
    if (g.viewSession >= 0) {
        drawUIRect(r, g.view, Color{0.07, 0.08, 0.10});
        if (!g.viewEmpty) editor.slots().drawSessionView(g.viewSession, _replay, g.view);
        if (g.viewEmpty) {
            const std::string t = "Starting...";
            drawText(r, g.view.x + (g.view.w - measureText(t, lm.fontBody())) * 0.5, g.view.y + g.view.h * 0.5,
                     lm.fontBody(), t, Theme::HintText);
        }
        drawUIRectOutline(r, g.view, Theme::SubBorder);

        // Progress graph: mean (dim) under best (bright), shared y range.
        const UIRect& gr = g.graph;
        drawUIRect(r, gr, Color{0.09, 0.10, 0.13});
        drawUIRectOutline(r, gr, Theme::SubBorder);
        const size_t n = g.history.size();
        if (n >= 2) {
            double lo = 1e300, hi = -1e300;
            for (auto& h : g.history) {
                lo = std::min({lo, h.best, h.mean});
                hi = std::max({hi, h.best, h.mean});
            }
            if (hi - lo < 1e-9) {
                hi += 0.5;
                lo -= 0.5;
            }
            const double p = 3.0, x0 = gr.x + p, w = gr.w - 2 * p, y0 = gr.y + p, h = gr.h - 2 * p;
            auto X = [&](size_t i) { return x0 + w * i / (n - 1); };
            auto Y = [&](double v) { return y0 + h * (v - lo) / (hi - lo); };
            if (lo < 0 && hi > 0) drawUILine(r, x0, Y(0), x0 + w, Y(0), Color{0.25, 0.26, 0.30});
            for (size_t i = 1; i < n; ++i)
                drawUILine(r, X(i - 1), Y(g.history[i - 1].mean), X(i), Y(g.history[i].mean), Color{0.45, 0.50, 0.62});
            for (size_t i = 1; i < n; ++i)
                drawUILine(r, X(i - 1), Y(g.history[i - 1].best), X(i), Y(g.history[i].best), kGood);
            const double ft = lm.fontTiny();
            drawText(r, gr.x + 4, gr.y + gr.h - 7 * ft - 3, ft, "best " + num(hi), Theme::MutedText);
            drawText(r, gr.x + 4, gr.y + 3, ft, num(lo), Theme::MutedText);
            const std::string leg = "green: best   grey: mean";
            drawText(r, gr.x + gr.w - measureText(leg, ft) - 4, gr.y + gr.h - 7 * ft - 3, ft, leg, Theme::HintText);
        } else {
            const std::string t = "Fitness per generation appears here after the first generations.";
            drawText(r, gr.x + 6, gr.y + (gr.h - 7 * lm.fontTiny()) * 0.5, lm.fontTiny(), t, Theme::HintText);
        }
    }

    for (auto& t : g.texts) drawText(r, t.x, t.y, t.scale, t.text, t.color);

    std::string hovered;
    const double fs = lm.fontSmall();
    for (auto& w : g.widgets) {
        const bool hov = w.rect.contains(mx, uiY) && w.enabled;
        if (hov)
            hovered = (w.id == "remove" && w.on)         ? "removeConfirm"
                      : (w.id == "resetNet" && w.on)     ? "resetNetConfirm"
                      : (w.id == "closeSession" && w.on) ? "closeConfirm"
                                                         : w.id;
        const Color dimmed{0.42, 0.43, 0.48};
        switch (w.kind) {
            case Kind::Row: {
                if (w.on)
                    drawUIRect(r, w.rect, kSelBg);
                else if (hov)
                    drawUIRect(r, w.rect, kHoverBg);
                const double ty = w.rect.y + (w.rect.h - 7 * fs) * 0.5;
                const double rw = w.right.empty() ? 0 : measureText(w.right, lm.fontTiny());
                drawText(r, w.rect.x + 6, ty, fs, fitText(w.label, fs, w.rect.w - rw - 18),
                         w.on ? Theme::TitleText : w.labelColor);
                if (!w.right.empty())
                    drawText(r, w.rect.x + w.rect.w - rw - 6, w.rect.y + (w.rect.h - 7 * lm.fontTiny()) * 0.5,
                             lm.fontTiny(), w.right, w.rightColor);
                break;
            }
            case Kind::Field:
                ui::drawTextField(r, w.rect, w.label, w.on ? &_edit : nullptr, lm.winH, lm.uiScale);
                if (!w.enabled) drawUIRect(r, w.rect, Color{0.16, 0.17, 0.22, 0.6});
                break;
            case Kind::Check: {
                const UIRect& b = w.rect;
                drawUIRect(r, b, hov ? Theme::FieldActive : Theme::FieldBg);
                drawUIRectOutline(r, b, w.enabled ? Theme::FieldBorder : dimmed);
                if (w.on) {
                    const double in = b.w * 0.22;
                    drawUIRect(r, b.x + in, b.y + in, b.w - 2 * in, b.h - 2 * in, Color{0.30, 0.70, 0.45});
                }
                drawText(r, b.x + b.w + 8, b.y + (b.h - 7 * fs) * 0.5, fs, w.label,
                         w.enabled ? Theme::LabelText : dimmed);
                break;
            }
            case Kind::Toggle:
                ui::drawToggle(r, w.rect, w.label, w.on, lm.uiScale, lm.winH);
                if (!w.enabled)
                    drawUIRect(r, w.rect, Color{0.16, 0.17, 0.22, 0.6});
                else if (w.labelColor.r != 0.85)
                    drawUIRectOutline(r, w.rect, w.labelColor);
                break;
            default:
                ui::drawButton(r, w.rect, w.label, w.on, lm.uiScale, lm.winH);
                if (!w.enabled)
                    drawUIRect(r, w.rect, Color{0.16, 0.17, 0.22, 0.6});
                else if (w.labelColor.r != 0.85)
                    drawUIRectOutline(r, w.rect, w.labelColor);
                break;
        }
    }

    // Help strip: what the hovered control does (debug: --screenshot-tooltip ID).
    if (hovered.empty() && !editor.screenshots().tooltipField.empty() &&
        skillTrainerHelp(editor.screenshots().tooltipField))
        hovered = editor.screenshots().tooltipField;
    const char* help = hovered.empty() ? nullptr : skillTrainerHelp(hovered);
    drawUIRect(r, g.help, Color{0.12, 0.13, 0.16});
    const std::string line = help ? help
                                  : "Select a network to set it up and train it, or a session to watch and control it. "
                                    "Esc closes; sessions keep training.";
    drawText(r, g.help.x + 8, g.help.y + (g.help.h - 7 * lm.fontTiny()) * 0.5, lm.fontTiny(),
             fitText(line, lm.fontTiny(), g.help.w - 16), help ? Color{0.80, 0.84, 0.92} : Theme::HintText);

    // Scroll hints
    auto more = [&](const UIRect& box, int count, int rows) {
        if (count <= rows) return;
        const std::string t = "scroll (" + std::to_string(count) + ")";
        drawText(r, box.x + box.w - measureText(t, lm.fontTiny()) - 4, box.y + 3, lm.fontTiny(), t, Theme::HintText);
    };
    more(g.netList, g.netCount, g.netRows);
    more(g.sesList, g.sesCount, g.sesRows);
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------

const SkillTrainer::Widget* SkillTrainer::hit(const Geometry& g, double mx, double uiY) const {
    for (auto& w : g.widgets)
        if (w.enabled && w.rect.contains(mx, uiY)) return &w;
    return nullptr;
}

void SkillTrainer::beginEdit(const Widget& w) {
    _editId = w.id;
    _editSlot = w.arg;
    _edit.begin(w.label, w.id == "name" ? TextFilter::Any : TextFilter::Numeric, w.id != "name");
}

bool SkillTrainer::editValid() const {
    if (_editId == "name") return !trimmed(_edit.text).empty();
    char* end = nullptr;
    const std::string s = trimmed(_edit.text);
    std::strtod(s.c_str(), &end);
    return !s.empty() && end && *end == '\0';
}

void SkillTrainer::commitEdit(Editor& editor) {
    TrainTarget t;
    if (editing() && parseSlotSpec(_editSlot, t)) {
        if (_editId == "name")
            editor.slots().renameSkill(t, _edit.text);
        else if (editValid())
            editor.slots().setSlotTrainingField(t, _editId, std::strtod(trimmed(_edit.text).c_str(), nullptr));
    }
    cancelEdit();
}

void SkillTrainer::activate(Editor& editor, const Widget& w) {
    const std::string armKey = w.id + w.arg;
    const bool wasArmed = _armed == armKey;
    _armed.clear();
    TrainTarget t;
    const bool slot = parseSlotSpec(w.arg, t);
    const int id = std::atoi(w.arg.c_str());
    if (w.id == "close") {
        hide();
        return;
    }
    if (w.id == "ctrl") {
        const auto ids = editor.design().subsystemIds();
        auto it = std::find(ids.begin(), ids.end(), editor.slots().skillsController());
        editor.slots().setSkillsController((it == ids.end() || it + 1 == ids.end()) ? ids.front() : *(it + 1));
        _sel.clear();
        _netScroll = 0;
        return;
    }
    if (w.id == "net") {
        _sel = "n:" + w.arg;
        return;
    }
    if (w.id == "ses") {
        _sel = "s:" + w.arg;
        return;
    }
    if (w.id == "addSkill") {
        const TrainTarget n = editor.slots().addSkill();
        _sel = "n:" + slotSpec(n);
        return;
    }
    if (w.id == "trainUntrained") {
        editor.slots().trainUntrained();
        return;
    }
    if (w.id == "gotoNet") {
        if (TrainingSession* s = editor.slots().sessions().find(id)) {
            editor.slots().setSkillsController(s->target().subsystem);
            _sel = "n:" + slotSpec(s->target());
        }
        return;
    }
    if (slot) {
        if (w.kind == Kind::Field) {
            beginEdit(w);
            return;
        }
        if (w.id == "fitness") {
            editor.slots().editSlotFitness(t);
            return;
        }
        if (w.id == "terrainDesign") {
            editor.slots().useDesignTerrainForSlot(t);
            return;
        }
        if (w.id == "terrainEditor") {
            editor.slots().useEditorTerrainForSlot(t);
            return;
        }
        if (w.id == "flip") {
            editor.slots().flipSlotTerrain(t);
            return;
        }
        if (w.id == "trainSame") {
            editor.slots().setSlotOwnTraining(t, false);
            return;
        }
        if (w.id == "trainOwn") {
            editor.slots().setSlotOwnTraining(t, true);
            return;
        }
        if (w.id == "trainStrategy") {
            editor.slots().cycleSlotStrategy(t);
            return;
        }
        if (w.id == "trainRandom") {
            editor.slots().toggleSlotTerrainRandomize(t);
            return;
        }
        if (w.id == "resetNet") {
            if (!wasArmed) {
                _armed = armKey;
                return;
            }
            editor.slots().resetSlotNetwork(t);
            return;
        }
        if (w.id == "train" || w.id == "play") {
            if (TrainingSession* s = editor.slots().startSession(t, w.id == "play")) {
                _sel = "s:" + std::to_string(s->id());
                _replay = false;
            }
            return;
        }
        if (w.id == "remove") {
            if (!wasArmed) {
                _armed = armKey;
                return;
            }
            editor.slots().removeSkill(t);
            _sel = "n:" + slotSpec(TrainTarget{t.subsystem, TrainTarget::Role::Master, -1});
            return;
        }
    }
    TrainingSession* s = editor.slots().sessions().find(id);
    if (!s) return;
    if (w.id == "viewLive")
        _replay = false;
    else if (w.id == "viewReplay")
        _replay = true;
    else if (w.id == "pause")
        s->setPaused(!s->paused());
    else if (w.id == "stop")
        editor.slots().stopSession(id);
    else if (w.id == "restart")
        editor.slots().restartSession(id);
    else if (w.id == "fast")
        s->setSpeed(s->speed() == TrainingSession::Speed::Fast ? TrainingSession::Speed::Realtime
                                                               : TrainingSession::Speed::Fast);
    else if (w.id == "autoSave")
        s->setAutoSave(!s->autoSave());
    else if (w.id == "save")
        editor.slots().saveSessionBest(id);
    else if (w.id == "watchMain")
        editor.slots().watchSessionInMain(id);
    else if (w.id == "closeSession") {
        if (!w.right.empty() && !wasArmed) {
            _armed = armKey;
            return;
        }  // unsaved best: confirm
        editor.slots().closeSession(id);
        _sel.clear();
    }
}

bool SkillTrainer::handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                                     const LayoutMetrics& lm) {
    if (!_visible) return false;
    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return true;
    Geometry g = build(lm, editor);
    const double uiY = lm.winH - my;
    const Widget* w = hit(g, mx, uiY);
    if (editing()) {
        if (w && isEditing(*w)) {
            _edit.mouseDown(w->rect, mx, lm.fontSmall(), (mods & GLFW_MOD_SHIFT) != 0);
            return true;
        }
        commitEdit(editor);
        g = build(lm, editor);
        w = hit(g, mx, uiY);
    }
    if (!w) {
        _armed.clear();
        if (!g.dialog.contains(mx, uiY)) hide();  // click outside closes
        return true;
    }
    const Widget copy = *w;  // activate may rebuild the design
    activate(editor, copy);
    if (copy.id == "name" && editing()) _edit.mouseDown(copy.rect, mx, lm.fontSmall(), false);
    return true;
}

bool SkillTrainer::handleKey(Editor& editor, int key, int mods, GLFWwindow* window) {
    if (!_visible) return false;
    if (editing()) {
        switch (_edit.handleKey(window, key, mods)) {
            case TextKeyResult::Commit:
            case TextKeyResult::TabNext:
            case TextKeyResult::TabPrev: commitEdit(editor); break;
            case TextKeyResult::Cancel: cancelEdit(); break;
            case TextKeyResult::Changed: _edit.invalid = !editValid(); break;
            default: break;
        }
        return true;
    }
    if (key == GLFW_KEY_ESCAPE || key == GLFW_KEY_K) hide();
    return true;
}

bool SkillTrainer::handleChar(Editor&, unsigned int cp) {
    if (!_visible) return false;
    if (editing() && _edit.handleChar(cp)) _edit.invalid = !editValid();
    return true;
}

bool SkillTrainer::handleScroll(Editor& editor, double yoff, double mx, double my, const LayoutMetrics& lm) {
    if (!_visible) return false;
    const Geometry g = build(lm, editor);
    const double uiY = lm.winH - my;
    const int step = yoff > 0 ? -1 : (yoff < 0 ? 1 : 0);
    if (g.netList.contains(mx, uiY))
        _netScroll = std::clamp(_netScroll + step, 0, std::max(0, g.netCount - g.netRows));
    else if (g.sesList.contains(mx, uiY))
        _sesScroll = std::clamp(_sesScroll + step, 0, std::max(0, g.sesCount - g.sesRows));
    return true;
}

}  // namespace mech
