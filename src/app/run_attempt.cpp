// --attempt: the design's saved networks try the terrain's objectives once, without a window.
// Nothing is trained: this is the exam for networks that were trained somewhere else.
#include "app/modes.h"
#include "robot/part_catalog.h"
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

    SimulationRunner runner;
    runner.setQuiet(true);
    runner.setTerrain(terrain);
    runner.startAttempt(design, o.config, o.attemptSeed);
    if (!runner.isRunning()) {
        std::cerr << "Failed to start the attempt" << (runner.lastError().empty() ? "" : ": " + runner.lastError())
                  << "\n";
        return 2;
    }
    if (const auto& tpl = runner.brainTemplate())
        for (const std::string& w : tpl->warnings) std::cout << "Note: " << w << "\n";

    std::cout << "Level: " << terrain.name << " (" << terrain.level.requiredCount() << " required objective"
              << (terrain.level.requiredCount() == 1 ? "" : "s") << ")\n";
    for (const LevelObjective& ob : terrain.level.objectives) std::cout << "  - " << terrain.level.describe(ob) << "\n";

    const LevelData& level = runner.terrain().level;  // as this attempt plays it
    if (level.variation > 0.0) std::cout << "Variation: " << level.variation << " m, seed " << o.attemptSeed << "\n";
    if (level.control != LevelControl::Autonomous) std::cout << "Control: " << levelControlName(level.control) << "\n";

    // Spend the planned assists when their time comes (the plan is sorted by time).
    size_t next = 0;
    double t = 0.0;
    while (!runner.attemptResult().finished) {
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
