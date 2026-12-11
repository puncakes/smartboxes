#include "evolution/fitness_config.h"
#include "util/mini_json.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace mech {

const std::vector<FitnessTermInfo>& fitnessTermCatalog() {
    static const std::vector<FitnessTermInfo> cat = {
        {FitnessTermType::MoveRight, "move_right", "Move Right", "m",
         "Chest x at end minus start x. Rewards net travel to the right (+x).", "Progress", false, "", 1.0, 0.0},
        {FitnessTermType::MoveLeft, "move_left", "Move Left", "m",
         "Start x minus chest x at end. Rewards net travel to the left (-x).", "Progress", false, "", 1.0, 0.0},
        {FitnessTermType::MaxForwardDistance, "max_forward_distance", "Max Course Dist", "m",
         "Furthest distance reached from the start towards the terrain's finish (right if it has none). Forgiving of "
         "late stumbles.",
         "Progress", false, "", 1.0, 0.0},
        {FitnessTermType::AvgForwardVelocity, "avg_forward_velocity", "Avg Course Speed", "m/s",
         "Net displacement towards the terrain's finish (right if it has none) divided by elapsed time.", "Progress",
         false, "", 1.0, 0.0},
        {FitnessTermType::TargetSpeed, "target_speed", "Target Speed", "-m/s",
         "Negative mean ||vx| - target|: horizontal speed in either direction. Peaks at 0 when holding the target "
         "speed.",
         "Progress", true, "target m/s", 2.0, 1.0},
        {FitnessTermType::MaxHeight, "max_height", "Max Height", "m",
         "Highest chest y reached, relative to the terrain under it (legacy default objective).", "Posture", false, "",
         10.0, 0.0},
        {FitnessTermType::AvgHeight, "avg_height", "Avg Height", "m",
         "Mean chest y relative to the terrain under it. Rewards keeping the body raised.", "Posture", false, "", 1.0,
         0.0},
        {FitnessTermType::HeightGain, "height_gain", "Height Gain", "m",
         "Highest chest y reached minus its height when scoring starts (both terrain-relative). 0 for standing still; "
         "pair with a score delay so the spawn drop is not counted. Good for jumping.",
         "Posture", false, "", 10.0, 0.0},
        {FitnessTermType::Upright, "upright", "Upright", "[-1,1]",
         "Mean cos(chest angle vs start). 1 = level, -1 = upside down.", "Posture", false, "", 1.0, 0.0},
        {FitnessTermType::SurvivalTime, "survival_time", "Survival Time", "[0,1]",
         "Fraction of the episode before the chest drops below fall y (relative to the terrain) or into a gap.",
         "Survival", true, "fall y (m)", 2.0, 0.3},
        {FitnessTermType::FallPenalty, "fall_penalty", "Fall Penalty", "0/1",
         "1 if the chest ever dropped below fall y (relative to the terrain) or into a gap. Use a negative weight.",
         "Survival", true, "fall y (m)", -5.0, 0.3},
        {FitnessTermType::JointEffort, "joint_effort", "Joint Effort", "[0,1]",
         "Mean |motor speed| / max motor speed across joints. Penalize for efficiency.", "Efficiency", false, "", -0.5,
         0.0},
        {FitnessTermType::ThrusterUsage, "thruster_usage", "Thruster Usage", "[0,1]",
         "Mean thrust / max thrust. Penalize to favour legged gaits over flying.", "Efficiency", false, "", -0.5, 0.0},
        {FitnessTermType::EnergyUsed, "energy_used", "Energy Used", "100 J",
         "Energy spent by motors, thrusters and jumps (robot energy budget on), in 100 J. Penalize for efficiency.",
         "Efficiency", false, "", -0.5, 0.0},
        {FitnessTermType::AngularJitter, "angular_jitter", "Angular Jitter", "rad/s",
         "Mean |chest angular velocity|. Penalize to reduce wobble and spinning.", "Stability", false, "", -0.1, 0.0},
        {FitnessTermType::VerticalBounce, "vertical_bounce", "Vertical Bounce", "m/s",
         "Mean |chest vertical velocity|. Penalize for a smoother gait.", "Stability", false, "", -0.1, 0.0},
        {FitnessTermType::FootContact, "foot_contact", "Foot Contact", "[0,1]",
         "Fraction of steps any contact sensor touches. 0 if no sensors.", "Stability", false, "", 0.5, 0.0},
        {FitnessTermType::Drift, "drift", "Drift", "m",
         "Mean horizontal distance of the chest from where scoring started. Use a negative weight to keep a jump or "
         "a stand in place.",
         "Stability", false, "", -1.0, 0.0},
        {FitnessTermType::JointsBroken, "joints_broken", "Joints Broken", "count",
         "Joints that snapped (break force exceeded) during the episode. Use a negative weight.", "Stability", false,
         "", -2.0, 0.0},
        {FitnessTermType::GripTime, "grip_time", "Grip Time", "[0,1]",
         "Fraction of steps a sticky grip holds onto the ground.", "Stability", false, "", 0.5, 0.0},
        {FitnessTermType::CourseProgress, "course_progress", "Course Progress", "[0,1]",
         "Furthest point reached as a fraction of the way from spawn to the terrain's finish line (either side of "
         "spawn). 0 if the terrain has none.",
         "Terrain", false, "", 10.0, 0.0},
        {FitnessTermType::FinishBonus, "finish_bonus", "Finish Bonus", "[0,2]",
         "1 for crossing the finish line, plus the fraction of the episode left when it was crossed.", "Terrain", false,
         "", 5.0, 0.0},
        {FitnessTermType::GoalProximity, "goal_proximity", "Goal Proximity", "[0,1]",
         "Mean closeness to the finish line: 1 on it, 0.5 at param m away (0 = the spawn-to-finish distance, at "
         "least 1 m), either side. Rewards getting there early and staying. 0 if the terrain has none.",
         "Terrain", true, "half dist (m)", 10.0, 0.0},
        {FitnessTermType::Stuck, "stuck", "Stuck", "[0,1]",
         "Fraction of time spent in windows (param seconds) gaining < 0.1 m. Use a negative weight.", "Terrain", true,
         "window (s)", -2.0, 1.0},
        {FitnessTermType::ChestContact, "chest_contact", "Chest Contact", "[0,1]",
         "Fraction of steps the chest (part 0) touches the terrain. Use a negative weight.", "Terrain", false, "", -2.0,
         0.0},
        {FitnessTermType::Idle, "idle_death", "Idle Death", "0/1",
         "Robot dies (score freezes) once its chest stays within param m of one spot for param 2 seconds. "
         "1 once dead; use a negative weight, or 0 to just stop idle robots.",
         "Survival", true, "min move (m)", -2.0, 0.05, "window (s)", 2.0},
        {FitnessTermType::ObjectiveProgress, "objective_progress", "Objective Progress", "[0,1]",
         "How far through the course's objectives the robot got: completed objectives plus progress on the current "
         "one (closeness to its zone or to the nearest item, items so far, time served). Items collected / total on "
         "a course without objectives. 0 on a plain terrain.",
         "Level", false, "", 10.0, 0.0},
        {FitnessTermType::ItemsCollected, "items_collected", "Items Collected", "count",
         "Collectible items picked up (any part of the robot touching one collects it).", "Level", false, "", 1.0,
         0.0},
        {FitnessTermType::LevelComplete, "level_complete", "Level Complete", "[0,2]",
         "1 for completing every required objective, plus the fraction of the episode left when it happened.",
         "Level", false, "", 5.0, 0.0},
        {FitnessTermType::LevelFailed, "level_failed", "Level Failed", "0/1",
         "1 if the robot lost: fell off the course, entered a hazard zone or ran out of the level's time limit. Use "
         "a negative weight.",
         "Level", false, "", -3.0, 0.0},
        {FitnessTermType::DamageDealt, "damage_dealt", "Damage Dealt", "[0,1]",
         "Share of the course's enemy hit points the robot shot off (guns only: assists never count in training). "
         "The dense reward for learning to aim and fire.",
         "Level", false, "", 5.0, 0.0},
        {FitnessTermType::EnemiesDestroyed, "enemies_destroyed", "Enemies Destroyed", "count",
         "Enemies the robot destroyed.", "Level", false, "", 2.0, 0.0},
        {FitnessTermType::DamageTaken, "damage_taken", "Damage Taken", "[0,1]",
         "Share of the robot's own hit points (all parts) lost to enemy fire. Use a negative weight.", "Level",
         false, "", -3.0, 0.0},
    };
    return cat;
}

const FitnessTermInfo& fitnessTermInfo(FitnessTermType t) {
    for (auto& i : fitnessTermCatalog())
        if (i.type == t) return i;
    return fitnessTermCatalog().front();
}

const FitnessTermInfo* fitnessTermInfoById(const std::string& id) {
    // "forward_distance" was the only +x distance term before Move Left/Right.
    const std::string key = id == "forward_distance" ? std::string("move_right") : id;
    for (auto& i : fitnessTermCatalog())
        if (key == i.id) return &i;
    return nullptr;
}

FitnessTerm FitnessConfig::makeTerm(FitnessTermType t) {
    auto& info = fitnessTermInfo(t);
    return FitnessTerm{t, true, info.defaultWeight, info.defaultParam, info.defaultParam2};
}

const FitnessTerm* FitnessConfig::idleTerm() const {
    for (auto& t : terms)
        if (t.enabled && t.type == FitnessTermType::Idle) return &t;
    return nullptr;
}

double FitnessConfig::fallHeight() const {
    for (auto& t : terms)
        if (t.type == FitnessTermType::FallPenalty || t.type == FitnessTermType::SurvivalTime) return t.param;
    return 0.3;
}

double FitnessConfig::stuckWindow() const {
    for (auto& t : terms)
        if (t.type == FitnessTermType::Stuck) return std::max(0.1, t.param);
    return 1.0;
}

double FitnessConfig::goalScale(const FitnessStats& s) const {
    for (auto& t : terms)
        if (t.type == FitnessTermType::GoalProximity && t.param > 0.0) return t.param;
    const double len = std::fabs(s.finishX - s.courseStart);
    return std::isfinite(len) ? std::max(1.0, len) : 1.0;
}

double FitnessConfig::targetSpeed() const {
    for (auto& t : terms)
        if (t.type == FitnessTermType::TargetSpeed) return t.param;
    return 1.0;
}

// First scored step: remember where the robot started and which way its course runs.
static void startScoring(FitnessStats& s, const FitnessSample& in) {
    s.started = true;
    s.startPos = in.chestPos;
    s.lastPos = in.chestPos;
    s.groundOffset = in.hasGround ? in.groundOffset : 0.0;
    s.maxY = in.chestPos.y - s.groundOffset;
    if (!s.keepRef) {
        s.startAngle = in.chestAngle;
        s.baseY = s.maxY;
    }
    s.courseStart = in.startX;
    s.finishX = in.finishX;
    // Course direction: towards the finish line, right when there is none.
    s.courseDir = (std::isfinite(in.finishX) && in.finishX < in.startX) ? -1.0 : 1.0;
    s.maxX = s.courseDir * in.chestPos.x;
    s.windowStartTime = 0.0;
    s.windowStartMaxX = s.maxX;
    s.idleAnchor = in.chestPos;
    s.idleAnchorTime = 0.0;
}

// Idle death: the chest has to leave a circle of radius `param` around the anchor within
// `param2` seconds, otherwise the robot dies.
void FitnessConfig::updateIdleDeath(FitnessStats& s, const FitnessSample& in) const {
    if (s.idleDead || (stopScoringOnFall && s.fallen)) return;
    if (const FitnessTerm* idle = idleTerm()) {
        const double radius = std::max(0.0, idle->param);
        const double window = std::max(0.1, idle->param2);
        const Vec2 d = in.chestPos - s.idleAnchor;
        if (d.x * d.x + d.y * d.y > radius * radius) {
            s.idleAnchor = in.chestPos;
            s.idleAnchorTime = s.time;
        } else if (s.time - s.idleAnchorTime >= window && !s.reachedFinish) {
            s.idleDead = true;
            s.idleTime = s.time;
        }
    }
}

void FitnessConfig::accumulate(FitnessStats& s, const FitnessSample& in) const {
    // Score delay: let the robot settle after spawning before anything is measured.
    if (!s.started && s.warmupTime < scoreDelay - 1e-9) {
        s.warmupTime += in.dt;
        s.warmupSteps++;
        return;
    }
    if (!s.started) startScoring(s, in);
    s.time += in.dt;
    s.steps++;

    if (in.hasGround) s.groundOffset = in.groundOffset;
    // Chest height relative to the ground under it (legacy absolute y on flat ground).
    const double relY = in.chestPos.y - s.groundOffset;

    const bool wasDead = isDead(s);
    if (!s.fallen && (relY < fallHeight() || in.belowKill)) {
        s.fallen = true;
        s.fallTime = s.time;
    }

    updateIdleDeath(s, in);

    // Level: progress counts up to the step that kills the robot; an outcome freezes the score.
    if (!wasDead) {
        s.levelProgress = std::max(s.levelProgress, in.levelProgress);
        s.itemsCollected = std::max(s.itemsCollected, in.itemsCollected);
        s.damageDealt = std::max(s.damageDealt, in.damageDealt);
        s.damageTaken = std::max(s.damageTaken, in.damageTaken);
        s.enemiesDestroyed = std::max(s.enemiesDestroyed, in.enemiesDestroyed);
        if (in.levelWon || in.levelLost) {
            s.levelWon = in.levelWon;
            s.levelLost = in.levelLost;
            s.levelEndTime = s.time;
        }
    }

    const double target = targetSpeed();
    if (isDead(s)) {
        // Frozen: no further rewards/penalties, but count as standing still for speed tracking.
        s.sumSpeedErr += std::fabs(target);
        s.sumDrift += std::fabs(s.lastPos.x - s.startPos.x);
        return;
    }

    s.lastPos = in.chestPos;
    s.maxX = std::max(s.maxX, s.courseDir * in.chestPos.x);
    s.maxY = std::max(s.maxY, relY);
    s.sumY += relY;
    if (!s.reachedFinish && std::isfinite(s.finishX) && s.courseDir * (in.chestPos.x - s.finishX) >= 0.0) {
        s.reachedFinish = true;
        s.finishTime = s.time;
    }
    // Progress windows: a window that gains < 0.1 m counts as stuck.
    const double window = stuckWindow();
    if (s.time - s.windowStartTime >= window) {
        if (s.maxX - s.windowStartMaxX < 0.1 && !s.reachedFinish) s.stuckTime += s.time - s.windowStartTime;
        s.windowStartTime = s.time;
        s.windowStartMaxX = s.maxX;
    }
    if (in.chestContact) s.chestContactSteps++;
    s.sumUpright += std::cos(in.chestAngle - s.startAngle);
    s.sumJointEffort += in.jointEffort;
    s.sumThrust += in.thrustUsage;
    s.sumAbsAngVel += std::fabs(in.chestAngVel);
    s.sumAbsVy += std::fabs(in.chestVel.y);
    s.sumSpeedErr += std::fabs(std::fabs(in.chestVel.x) - target);
    s.sumDrift += std::fabs(in.chestPos.x - s.startPos.x);
    if (std::isfinite(s.finishX)) {
        const double scale = goalScale(s);
        s.sumGoalProx += scale / (scale + std::fabs(in.chestPos.x - s.finishX));
    }
    if (in.anyContact) s.contactSteps++;
    s.energyUsed += in.energyUsed;
    s.jointsBroken = std::max(s.jointsBroken, in.jointsBroken);
    if (in.gripping) s.gripSteps++;
}

double FitnessConfig::termValue(const FitnessTerm& t, const FitnessStats& s) {
    if (!s.started || s.steps == 0) return 0.0;
    const double n = (double)s.steps;
    const double time = std::max(s.time, 1e-9);
    switch (t.type) {
        case FitnessTermType::MoveRight: return s.lastPos.x - s.startPos.x;
        case FitnessTermType::MoveLeft: return s.startPos.x - s.lastPos.x;
        case FitnessTermType::MaxForwardDistance: return s.maxX - s.courseDir * s.startPos.x;
        case FitnessTermType::AvgForwardVelocity: return s.courseDir * (s.lastPos.x - s.startPos.x) / time;
        case FitnessTermType::TargetSpeed: return -s.sumSpeedErr / n;
        case FitnessTermType::MaxHeight: return s.maxY;
        case FitnessTermType::HeightGain: return s.maxY - s.baseY;
        case FitnessTermType::AvgHeight: return s.sumY / n;
        case FitnessTermType::Upright: return s.sumUpright / n;
        case FitnessTermType::SurvivalTime: {
            double alive = s.fallen ? s.fallTime : s.time;
            if (s.idleDead) alive = std::min(alive, s.idleTime);
            return alive / time;
        }
        case FitnessTermType::Idle: return s.idleDead ? 1.0 : 0.0;
        case FitnessTermType::FallPenalty: return s.fallen ? 1.0 : 0.0;
        case FitnessTermType::JointEffort: return s.sumJointEffort / n;
        case FitnessTermType::ThrusterUsage: return s.sumThrust / n;
        case FitnessTermType::AngularJitter: return s.sumAbsAngVel / n;
        case FitnessTermType::VerticalBounce: return s.sumAbsVy / n;
        case FitnessTermType::FootContact: return s.contactSteps / n;
        case FitnessTermType::CourseProgress: {
            const double len = s.courseDir * (s.finishX - s.courseStart);
            if (!std::isfinite(len) || len <= 1e-6) return 0.0;
            return std::clamp((s.maxX - s.courseDir * s.courseStart) / len, 0.0, 1.0);
        }
        case FitnessTermType::FinishBonus:
            return s.reachedFinish ? 1.0 + std::max(0.0, s.time - s.finishTime) / time : 0.0;
        case FitnessTermType::Stuck: {
            // Count a fallen or idle-dead robot's frozen remainder as stuck too.
            double stuck = s.stuckTime;
            if (s.fallen) stuck = std::max(stuck, s.time - s.fallTime);
            if (s.idleDead) stuck = std::max(stuck, s.time - s.idleTime);
            return std::clamp(stuck / time, 0.0, 1.0);
        }
        case FitnessTermType::ChestContact: return s.chestContactSteps / n;
        case FitnessTermType::EnergyUsed: return s.energyUsed / 100.0;
        case FitnessTermType::JointsBroken: return (double)s.jointsBroken;
        case FitnessTermType::GripTime: return s.gripSteps / n;
        case FitnessTermType::GoalProximity: return s.sumGoalProx / n;
        case FitnessTermType::Drift: return s.sumDrift / n;
        case FitnessTermType::ObjectiveProgress: return s.levelProgress;
        case FitnessTermType::ItemsCollected: return (double)s.itemsCollected;
        case FitnessTermType::LevelComplete:
            return s.levelWon ? 1.0 + std::max(0.0, s.time - s.levelEndTime) / time : 0.0;
        case FitnessTermType::LevelFailed: return s.levelLost ? 1.0 : 0.0;
        case FitnessTermType::DamageDealt: return s.damageDealt;
        case FitnessTermType::EnemiesDestroyed: return (double)s.enemiesDestroyed;
        case FitnessTermType::DamageTaken: return s.damageTaken;
    }
    return 0.0;
}

int FitnessConfig::episodeSteps(double duration, double dt) {
    if (dt <= 0.0) return 0;
    int n = 0;
    for (double t = 0.0; t < duration; t += dt) ++n;  // same float accumulation as the runner
    return n;
}

int FitnessConfig::delaySteps(double dt) const {
    if (dt <= 0.0) return 0;
    int n = 0;
    for (double t = 0.0; t < scoreDelay - 1e-9; t += dt) ++n;  // same float accumulation as accumulate()
    return n;
}

FitnessStats FitnessConfig::nextRound(const FitnessStats& done) {
    FitnessStats s;
    if (done.started) {
        s.keepRef = true;
        s.baseY = done.baseY;
        s.startAngle = done.startAngle;
    }
    return s;
}

void FitnessConfig::padToSteps(FitnessStats& s, int targetSteps, double dt) const {
    if (!s.started || dt <= 0.0) return;
    const double target = std::fabs(targetSpeed());
    const double drift = std::fabs(s.lastPos.x - s.startPos.x);
    for (int i = s.steps + s.warmupSteps; i < targetSteps; ++i) {  // frozen steps, as in accumulate()
        s.time += dt;
        s.steps++;
        s.sumSpeedErr += target;
        s.sumDrift += drift;
    }
}

double FitnessConfig::evaluate(const FitnessStats& s) const {
    double f = 0.0;
    for (auto& t : terms)
        if (t.enabled) f += t.weight * termValue(t, s);
    return std::isfinite(f) ? f : 0.0;
}

static std::string fmtNum(double v, int prec) {
    std::ostringstream o;
    o << std::fixed << std::setprecision(prec) << v;
    return o.str();
}

std::string FitnessConfig::formula() const {
    std::string out = "F =";
    bool first = true;
    for (auto& t : terms) {
        if (!t.enabled) continue;
        double w = t.weight;
        if (first)
            out += (w < 0 ? " -" : " ");
        else
            out += (w < 0 ? " - " : " + ");
        out += fmtNum(std::fabs(w), 2) + "*" + fitnessTermInfo(t.type).name;
        first = false;
    }
    if (first) out += " 0";
    return out;
}

std::string FitnessConfig::toJson() const {
    std::ostringstream o;
    o << "{\n  \"version\": 1,\n  \"stopOnFall\": " << (stopScoringOnFall ? 1 : 0) << ",\n";
    if (scoreDelay > 0.0) o << "  \"scoreDelay\": " << scoreDelay << ",\n";
    if (handsOffDelay) o << "  \"handsOffDelay\": 1,\n";
    if (rounds > 1) o << "  \"rounds\": " << rounds << ",\n";
    o << "  \"terms\": [\n";
    for (size_t i = 0; i < terms.size(); ++i) {
        auto& t = terms[i];
        o << "    {\"type\":\"" << fitnessTermInfo(t.type).id << "\", \"enabled\":" << (t.enabled ? 1 : 0)
          << ", \"weight\":" << t.weight << ", \"param\":" << t.param;
        if (fitnessTermInfo(t.type).hasParam2()) o << ", \"param2\":" << t.param2;
        o << "}";
        if (i + 1 < terms.size()) o << ",";
        o << "\n";
    }
    o << "  ]\n}\n";
    return o.str();
}

bool FitnessConfig::fromJson(const std::string& text) {
    if (text.find("\"terms\"") == std::string::npos) return false;
    FitnessConfig out;
    out.terms.clear();
    out.stopScoringOnFall = json::toInt(json::extractValue(text, "stopOnFall"), 0) != 0;
    out.scoreDelay = std::max(0.0, json::toDouble(json::extractValue(text, "scoreDelay"), 0.0));
    out.handsOffDelay = json::toInt(json::extractValue(text, "handsOffDelay"), 0) != 0;
    out.rounds = std::clamp(json::toInt(json::extractValue(text, "rounds"), 1), 1, kMaxRounds);
    bool ok = true;
    json::forEachArrayObject(text, "terms", [&](const std::string& obj) {
        auto* info = fitnessTermInfoById(json::extractValue(obj, "type"));
        if (!info) {
            ok = false;
            return;
        }
        FitnessTerm t;
        t.type = info->type;
        t.enabled = json::toInt(json::extractValue(obj, "enabled"), 1) != 0;
        t.weight = json::toDouble(json::extractValue(obj, "weight"), info->defaultWeight);
        t.param = json::toDouble(json::extractValue(obj, "param"), info->defaultParam);
        t.param2 = json::toDouble(json::extractValue(obj, "param2"), info->defaultParam2);
        out.terms.push_back(t);
    });
    if (!ok) return false;
    *this = out;
    return true;
}

bool FitnessConfig::saveToFile(const std::string& path) const {
    std::ofstream f(path);
    if (!f) return false;
    f << toJson();
    return f.good();
}

bool FitnessConfig::loadFromFile(const std::string& path) {
    for (const std::string& p : {path, "../" + path, "../../" + path}) {
        std::ifstream f(p);
        if (!f) continue;
        std::stringstream ss;
        ss << f.rdbuf();
        return fromJson(ss.str());
    }
    return false;
}

const std::vector<std::string>& FitnessConfig::presetNames() {
    static const std::vector<std::string> names = {"Walk 1m/s", "Efficient",  "Jump",   "Terrain",
                                                   "Go To",     "Objectives", "Combat", "Default"};
    return names;
}

FitnessConfig FitnessConfig::preset(const std::string& name) {
    using T = FitnessTermType;
    FitnessConfig c;
    if (name == "Walk 1m/s") {
        c.stopScoringOnFall = true;
        c.terms = {
            {T::TargetSpeed, true, 3.0, 1.0},     {T::MoveRight, true, 0.5, 0.0},
            {T::Upright, true, 2.0, 0.0},         {T::SurvivalTime, true, 2.0, 0.3},
            {T::FallPenalty, true, -5.0, 0.3},    {T::JointEffort, true, -0.2, 0.0},
            {T::ThrusterUsage, true, -1.0, 0.0},  {T::AngularJitter, true, -0.1, 0.0},
            {T::VerticalBounce, true, -0.2, 0.0},
        };
    } else if (name == "Efficient") {
        c.stopScoringOnFall = true;
        c.terms = {
            {T::MoveRight, true, 2.0, 0.0},    {T::Upright, true, 1.0, 0.0},        {T::FallPenalty, true, -5.0, 0.3},
            {T::JointEffort, true, -1.0, 0.0}, {T::ThrusterUsage, true, -2.0, 0.0},
        };
    } else if (name == "Terrain") {
        c.stopScoringOnFall = true;
        c.terms = {
            {T::CourseProgress, true, 10.0, 0.0}, {T::FinishBonus, true, 5.0, 0.0},
            {T::Upright, true, 1.0, 0.0},         {T::SurvivalTime, true, 2.0, 0.3},
            {T::FallPenalty, true, -3.0, 0.3},    {T::Stuck, true, -2.0, 1.0},
            {T::ChestContact, true, -2.0, 0.0},   {T::JointEffort, true, -0.1, 0.0},
            {T::ThrusterUsage, true, -1.0, 0.0},
        };
    } else if (name == "Jump") {
        // Three jumps per episode, each from the pose the robot was left in: the network is
        // hands-off during the delay, so it cannot pre-crouch and has to land ready for the next one.
        c.scoreDelay = 0.5;
        c.handsOffDelay = true;
        c.rounds = 3;
        c.terms = {
            {T::HeightGain, true, 10.0, 0.0},    {T::Upright, true, 1.0, 0.0}, {T::FallPenalty, true, -3.0, 0.3},
            {T::Drift, true, -2.0, 0.0},         {T::ThrusterUsage, true, -2.0, 0.0},
        };
    } else if (name == "Go To") {
        c.terms = {
            {T::GoalProximity, true, 10.0, 0.0}, {T::Upright, true, 1.0, 0.0},
            {T::FallPenalty, true, -3.0, 0.3},   {T::ChestContact, true, -2.0, 0.0},
            {T::JointEffort, true, -0.1, 0.0},
        };
    } else if (name == "Objectives") {
        // For courses with zones / items / objectives (hand-made, or generated with items / a goal
        // zone): give the robot a goal compass so it can sense where the current objective is.
        c.stopScoringOnFall = true;
        c.terms = {
            {T::ObjectiveProgress, true, 10.0, 0.0}, {T::LevelComplete, true, 5.0, 0.0},
            {T::LevelFailed, true, -3.0, 0.0},       {T::Upright, true, 1.0, 0.0},
            {T::FallPenalty, true, -3.0, 0.3},       {T::ChestContact, true, -2.0, 0.0},
            {T::JointEffort, true, -0.1, 0.0},
        };
    } else if (name == "Combat") {
        // For courses with enemies (generated with enemies=N, or hand-made): give the robot a gun, the
        // enemy compass and / or rays that sense enemies. Objective Progress already follows a
        // Destroy objective; Damage Dealt pays for every hit on the way there.
        c.terms = {
            {T::ObjectiveProgress, true, 10.0, 0.0}, {T::DamageDealt, true, 5.0, 0.0},
            {T::EnemiesDestroyed, true, 2.0, 0.0},   {T::DamageTaken, true, -3.0, 0.0},
            {T::LevelComplete, true, 5.0, 0.0},      {T::LevelFailed, true, -3.0, 0.0},
            {T::Upright, true, 1.0, 0.0},            {T::JointEffort, true, -0.1, 0.0},
        };
    }
    return c;  // "Default": legacy Max Height x10
}

}  // namespace mech
