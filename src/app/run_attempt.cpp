// --attempt: the design's saved networks try the terrain's objectives once, without a window.
// Nothing is trained: this is the exam for networks that were trained somewhere else.
#include "app/modes.h"
#include "robot/part_catalog.h"
#include "robot/robot_brain.h"
#include "robot/robot_design.h"
#include "sim/simulation_runner.h"
#include "training/slot_setup.h"
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace mech {

bool parseAssistPlan(const std::string& spec, std::vector<AssistEvent>& out, std::string& err) {
    std::stringstream list(spec);
    std::string tok;
    while (std::getline(list, tok, ',')) {
        if (tok.empty()) continue;
        std::vector<std::string> f;
        std::stringstream fields(tok);
        for (std::string s; std::getline(fields, s, ':');) f.push_back(s);
        AssistEvent e;
        if (f.size() < 2 || !levelAssistFromName(f[1], e.type)) {
            err = "'" + tok + "': expected TIME:waypoint:X:Y, TIME:air_strike:X:Y, TIME:recover or TIME:extra_time";
            return false;
        }
        e.time = std::atof(f[0].c_str());
        if (levelAssistNeedsPoint(e.type)) {
            if (f.size() < 4) {
                err = "'" + tok + "': " + levelAssistName(e.type) + " needs X and Y";
                return false;
            }
            e.pos = Vec2(std::atof(f[2].c_str()), std::atof(f[3].c_str()));
        }
        out.push_back(e);
    }
    std::stable_sort(out.begin(), out.end(), [](const AssistEvent& a, const AssistEvent& b) { return a.time < b.time; });
    return true;
}

namespace {
// --attempt-pilot: what a player's test keys would do, by attempt time.
struct PilotStep {
    double time = 0.0;
    std::string ctrl, skill;  // ctrl "" = the first switched controller; skill "-" = hands off
};

bool parsePilotPlan(const std::string& spec, std::vector<PilotStep>& out, std::string& err) {
    std::stringstream list(spec);
    for (std::string tok; std::getline(list, tok, ',');) {
        if (tok.empty()) continue;
        const size_t colon = tok.find(':');
        if (colon == std::string::npos || colon + 1 >= tok.size()) {
            err = "'" + tok + "': expected TIME:SKILL, TIME:CONTROLLER/SKILL or TIME:-";
            return false;
        }
        PilotStep st;
        st.time = std::atof(tok.substr(0, colon).c_str());
        st.skill = tok.substr(colon + 1);
        if (const size_t slash = st.skill.find('/'); slash != std::string::npos) {
            st.ctrl = st.skill.substr(0, slash);
            st.skill = st.skill.substr(slash + 1);
        }
        out.push_back(st);
    }
    std::stable_sort(out.begin(), out.end(), [](const PilotStep& a, const PilotStep& b) { return a.time < b.time; });
    return true;
}

// The design's test defaults, as an attempt in the game applies them while no key is down.
std::vector<RobotBrain::Override> defaultOverrides(const RobotDesign& design, const BrainTemplate& tpl) {
    std::vector<RobotBrain::Override> ovr(tpl.ctrls.size());
    for (const TestDefault& d : design.testDefaults) {
        const int ci = tpl.ctrlIndex(d.subsystem);
        if (ci < 0) continue;
        if (d.kind == TestDefault::Kind::None)
            ovr[ci].idle = true;
        else if (d.kind == TestDefault::Kind::Skill) {
            const auto& names = tpl.ctrls[ci].skillNames;
            const auto it = std::find(names.begin(), names.end(), d.skill);
            if (it != names.end()) ovr[ci].skill = (int)(it - names.begin());
        } else if (d.kind == TestDefault::Kind::Network)
            ovr[ci].alt = tpl.alternateIndex(ci, d.network);
    }
    return ovr;
}

// One step of the plan onto `ovr`. False (why): no such controller / skill.
bool applyPilotStep(const PilotStep& st, const BrainTemplate& tpl, const std::vector<RobotBrain::Override>& defaults,
                    std::vector<RobotBrain::Override>& ovr, std::string& why) {
    int ci = -1;
    for (size_t i = 0; i < tpl.ctrls.size() && ci < 0; ++i)
        if (st.ctrl.empty() ? tpl.ctrls[i].switched : tpl.ctrls[i].name == st.ctrl) ci = (int)i;
    if (ci < 0) {
        why = st.ctrl.empty() ? "the robot has no controller with skills" : "no controller '" + st.ctrl + "'";
        return false;
    }
    if (st.skill == "-") {
        ovr[ci] = defaults[ci];
        return true;
    }
    const auto& names = tpl.ctrls[ci].skillNames;
    const auto it = std::find(names.begin(), names.end(), st.skill);
    if (it == names.end()) {
        why = "no skill '" + st.skill + "'";
        return false;
    }
    ovr[ci] = RobotBrain::Override{};
    ovr[ci].skill = (int)(it - names.begin());
    return true;
}
}  // namespace

int runAttempt(CliOptions& o, const TerrainDesign& terrain) {
    RobotDesign design;  // default: the built-in walker
    if (!o.designPath.empty() && !design.loadFromFile(o.designPath)) {
        std::cerr << "Failed to load design " << o.designPath << "\n";
        return 2;
    }

    // --load-network: the file one slot uses in this attempt (default slot: main).
    if (!o.loadNetworkPath.empty()) {
        TrainTarget slot = sanitizeTrainTarget(design, TrainTarget{});
        std::string err;
        if (!o.trainTargetSpec.empty() && !parseTrainTarget(design, o.trainTargetSpec, slot, &err)) {
            std::cerr << "--train-target: " << err << "\n";
            return 2;
        }
        std::string* path = slotPathRef(design, slot);
        // A network linked to the design only fills a slot that has no file of its own.
        if (path && (!o.loadNetworkFromLink || path->empty())) *path = o.loadNetworkPath;
    }

    // A level with a budget turns away a robot that costs more.
    if (const int cost = (int)designCost(design); terrain.level.budget > 0 && cost > terrain.level.budget) {
        std::cout << "Attempt: REFUSED(budget) cost=" << cost << " budget=" << terrain.level.budget << "\n";
        return 2;
    }

    std::vector<AssistEvent> plan;
    std::string planErr;
    if (!parseAssistPlan(o.attemptAssists, plan, planErr)) {
        std::cerr << "--attempt-assists: " << planErr << "\n";
        return 2;
    }

    std::vector<PilotStep> pilot;
    if (!parsePilotPlan(o.attemptPilot, pilot, planErr)) {
        std::cerr << "--attempt-pilot: " << planErr << "\n";
        return 2;
    }

    SimulationRunner runner;
    runner.setQuiet(true);
    runner.setTerrain(terrain);
    runner.startAttempt(design, o.config, o.attemptSeed);
    if (!runner.isRunning()) {
        std::cerr << "Failed to start the attempt" << (runner.lastError().empty() ? "" : ": " + runner.lastError())
                  << "\n";
        return 2;
    }
    if (const auto& warned = runner.brainTemplate())
        for (const std::string& w : warned->warnings) std::cout << "Note: " << w << "\n";

    std::cout << "Level: " << terrain.name << " (" << terrain.level.requiredCount() << " required objective"
              << (terrain.level.requiredCount() == 1 ? "" : "s") << ")\n";
    for (const LevelObjective& ob : terrain.level.objectives) std::cout << "  - " << terrain.level.describe(ob) << "\n";

    const LevelData& level = runner.terrain().level;  // as this attempt plays it
    if (level.variation > 0.0) std::cout << "Variation: " << level.variation << " m, seed " << o.attemptSeed << "\n";
    if (level.control != LevelControl::Autonomous) std::cout << "Control: " << levelControlName(level.control) << "\n";

    // What drives each controller while nobody pilots: the design's test defaults.
    const auto& tpl = runner.brainTemplate();
    std::vector<RobotBrain::Override> defaults, ovr;
    if (tpl && !tpl->classic) {
        defaults = ovr = defaultOverrides(design, *tpl);
        runner.setManualOverrides(ovr);
    }

    // Spend the planned assists and press the planned keys when their time comes (both sorted by time).
    size_t next = 0, nextPilot = 0;
    double t = 0.0;
    while (!runner.attemptResult().finished) {
        for (; nextPilot < pilot.size() && pilot[nextPilot].time <= t + 1e-9; ++nextPilot) {
            const PilotStep& st = pilot[nextPilot];
            std::string why;
            std::cout << "Pilot t=" << t << " " << (st.ctrl.empty() ? "" : st.ctrl + "/") << st.skill;
            if (level.control != LevelControl::Piloted)
                std::cout << " refused: the level is not piloted";
            else if (ovr.empty() || !applyPilotStep(st, *tpl, defaults, ovr, why))
                std::cout << " refused: " << (ovr.empty() ? "the robot has one network and no skills" : why);
            else {
                runner.setManualOverrides(ovr);
                runner.noteAttemptPiloted();
            }
            std::cout << "\n";
        }
        for (; next < plan.size() && plan[next].time <= t + 1e-9; ++next) {
            const AssistEvent& e = plan[next];
            std::cout << "Assist t=" << t << " " << levelAssistName(e.type);
            if (levelAssistNeedsPoint(e.type)) std::cout << " (" << e.pos.x << ", " << e.pos.y << ")";
            if (!runner.useAssist(e.type, e.pos)) std::cout << " refused: " << runner.lastError();
            std::cout << "\n";
        }
        runner.step(o.config.timeStep);
        t += o.config.timeStep;
    }
    const AttemptResult result = runner.attemptResult();
    std::cout << "Attempt: " << result.summary() << "\n";
    runner.stop();
    return result.won() ? 0 : 1;
}

}  // namespace mech
