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
         "Part x at end minus start x. Rewards net travel to the right (+x).", "Progress", false, "", 1.0, 0.0},
        {FitnessTermType::MoveLeft, "move_left", "Move Left", "m",
         "Start x minus part x at end. Rewards net travel to the left (-x).", "Progress", false, "", 1.0, 0.0},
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
         "Highest part y reached, relative to the terrain under it (legacy default objective).", "Posture", false, "",
         10.0, 0.0},
        {FitnessTermType::AvgHeight, "avg_height", "Avg Height", "m",
         "Mean part y relative to the terrain under it. Rewards keeping the body raised.", "Posture", false, "", 1.0,
         0.0},
        {FitnessTermType::HeightGain, "height_gain", "Height Gain", "m",
         "Highest part y reached minus its height when scoring starts (both terrain-relative). 0 for standing still; "
         "pair with a score delay so the spawn drop is not counted. Good for jumping.",
         "Posture", false, "", 10.0, 0.0},
        {FitnessTermType::Upright, "upright", "Upright", "[-1,1]",
         "Mean cos(part angle vs start). 1 = level, -1 = upside down.", "Posture", false, "", 1.0, 0.0},
        {FitnessTermType::SurvivalTime, "survival_time", "Survival Time", "[0,1]",
         "Fraction of the episode before the part drops below fall y (relative to the terrain) or into a gap. The "
         "first Survival Time / Fall Penalty term says when the robot has fallen.",
         "Survival", true, "fall y (m)", 2.0, 0.3},
        {FitnessTermType::FallPenalty, "fall_penalty", "Fall Penalty", "0/1",
         "1 if the part ever dropped below fall y (relative to the terrain) or into a gap. Use a negative weight. The "
         "first Survival Time / Fall Penalty term says when the robot has fallen.",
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
         "Mean |part angular velocity|. Penalize to reduce wobble and spinning.", "Stability", false, "", -0.1, 0.0},
        {FitnessTermType::AvgAngularVelocity, "avg_angular_velocity", "Avg Angular Vel", "rad/s",
         "Mean signed part angular velocity: + = clockwise, - = counter-clockwise. Rewards spinning one way (a "
         "flip); use a negative weight for counter-clockwise. For unsigned wobble see Angular Jitter.",
         "Stability", false, "", 1.0, 0.0},
        {FitnessTermType::MaxAngularVelocity, "max_angular_velocity", "Max Angular Vel", "rad/s",
         "Peak |part angular velocity| reached, either direction. Reward a fast spin, or penalize violent "
         "tumbles with a negative weight.",
         "Stability", false, "", -0.1, 0.0},
        {FitnessTermType::TargetAngularVelocity, "target_angular_velocity", "Target Angular Vel", "-rad/s",
         "Negative mean |part angular velocity - target|. The target is signed: + = clockwise, - = "
         "counter-clockwise, 0 = hold still. Peaks at 0 when spinning at the target rate.",
         "Stability", true, "target rad/s", 1.0, 3.0},
        {FitnessTermType::VerticalBounce, "vertical_bounce", "Vertical Bounce", "m/s",
         "Mean |part vertical velocity|. Penalize for a smoother gait.", "Stability", false, "", -0.1, 0.0},
        {FitnessTermType::FootContact, "foot_contact", "Foot Contact", "[0,1]",
         "Fraction of steps any contact sensor touches. 0 if no sensors.", "Stability", false, "", 0.5, 0.0},
        {FitnessTermType::Drift, "drift", "Drift", "m",
         "Mean horizontal distance of the part from where scoring started. Use a negative weight to keep a jump or "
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
        {FitnessTermType::ChestContact, "chest_contact", "Ground Contact", "[0,1]",
         "Fraction of steps the part touches the terrain. Use a negative weight (on the chest: don't crawl), or a "
         "positive one on a foot.",
         "Terrain", false, "", -2.0, 0.0},
        {FitnessTermType::Idle, "idle_death", "Idle Death", "0/1",
         "Robot dies (score freezes) once the part stays within param m of one spot for param 2 seconds. "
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

// Terms that measure one body; the rest read the whole robot (effort, energy, sensors, level).
static bool measuresBody(FitnessTermType t) {
    using T = FitnessTermType;
    switch (t) {
        case T::MoveRight:
        case T::MoveLeft:
        case T::MaxForwardDistance:
        case T::AvgForwardVelocity:
        case T::TargetSpeed:
        case T::MaxHeight:
        case T::AvgHeight:
        case T::HeightGain:
        case T::Upright:
        case T::SurvivalTime:
        case T::FallPenalty:
        case T::AngularJitter:
        case T::AvgAngularVelocity:
        case T::MaxAngularVelocity:
        case T::TargetAngularVelocity:
        case T::VerticalBounce:
        case T::Drift:
        case T::CourseProgress:
        case T::FinishBonus:
        case T::GoalProximity:
        case T::Stuck:
        case T::ChestContact:
        case T::Idle: return true;
        default: return false;
    }
}

bool FitnessTermInfo::perPart() const { return measuresBody(type); }

// The part a term measures: -1 = the chest (also for terms that read the whole robot).
static int termPart(const FitnessTerm& t) { return t.part >= 0 && measuresBody(t.type) ? t.part : -1; }

// First term matching `match` on `part`, else the first matching term anywhere, else null.
template <class Match>
static const FitnessTerm* findTerm(const std::vector<FitnessTerm>& terms, int part, Match match) {
    const FitnessTerm* any = nullptr;
    for (auto& t : terms) {
        if (!match(t)) continue;
        if (termPart(t) == part) return &t;
        if (!any) any = &t;
    }
    return any;
}

void FitnessConfig::scoredParts(std::vector<int>& out) const {
    out.clear();
    for (auto& t : terms) {
        const int p = termPart(t);
        if (p >= 0 && std::find(out.begin(), out.end(), p) == out.end()) out.push_back(p);
    }
}

const BodyStats& FitnessConfig::bodyOf(const FitnessStats& s, int part) const {
    if (part >= 0)
        for (size_t k = 0; k < s.partIds.size() && k < s.parts.size(); ++k)
            if (s.partIds[k] == part) return s.parts[k];
    return s.chest;
}

const FitnessTerm* FitnessConfig::idleTerm() const {
    for (auto& t : terms)
        if (t.enabled && t.type == FitnessTermType::Idle) return &t;
    return nullptr;
}

static bool isFallTerm(const FitnessTerm& t) {
    return t.type == FitnessTermType::FallPenalty || t.type == FitnessTermType::SurvivalTime;
}

double FitnessConfig::fallHeight(int part) const {
    const FitnessTerm* t = findTerm(terms, part, isFallTerm);
    return t ? t->param : 0.3;
}

int FitnessConfig::fallPart() const {
    for (auto& t : terms)
        if (isFallTerm(t)) return termPart(t);
    return -1;
}

double FitnessConfig::stuckWindow(int part) const {
    const FitnessTerm* t = findTerm(terms, part, [](const FitnessTerm& x) { return x.type == FitnessTermType::Stuck; });
    return t ? std::max(0.1, t->param) : 1.0;
}

double FitnessConfig::goalScale(const FitnessStats& s, int part) const {
    const FitnessTerm* t = findTerm(terms, part, [](const FitnessTerm& x) {
        return x.type == FitnessTermType::GoalProximity && x.param > 0.0;
    });
    if (t) return t->param;
    const double len = std::fabs(s.finishX - s.courseStart);
    return std::isfinite(len) ? std::max(1.0, len) : 1.0;
}

double FitnessConfig::targetSpeed(int part) const {
    const FitnessTerm* t =
        findTerm(terms, part, [](const FitnessTerm& x) { return x.type == FitnessTermType::TargetSpeed; });
    return t ? t->param : 1.0;
}

double FitnessConfig::targetAngVel(int part) const {
    const FitnessTerm* t =
        findTerm(terms, part, [](const FitnessTerm& x) { return x.type == FitnessTermType::TargetAngularVelocity; });
    return t ? t->param : 0.0;
}

// Sample of body k of s.parts (the chest's if the robot sent fewer).
static const BodySample& partSample(const FitnessSample& in, size_t k) {
    return k < in.parts.size() ? in.parts[k] : in.chest;
}

// Sample of the body that measures `part`.
static const BodySample& sampleOf(const FitnessStats& s, const FitnessSample& in, int part) {
    if (part >= 0)
        for (size_t k = 0; k < s.partIds.size(); ++k)
            if (s.partIds[k] == part) return partSample(in, k);
    return in.chest;
}

static void startBody(BodyStats& b, const BodySample& in, bool keepRef, double courseDir) {
    b.startPos = in.pos;
    b.lastPos = in.pos;
    b.groundOffset = in.hasGround ? in.groundOffset : 0.0;
    b.maxY = in.pos.y - b.groundOffset;
    if (!keepRef) {
        b.startAngle = in.angle;
        b.baseY = b.maxY;
    }
    b.maxX = courseDir * in.pos.x;
    b.windowStartTime = 0.0;
    b.windowStartMaxX = b.maxX;
}

// First scored step: remember where the robot started and which way its course runs.
void FitnessConfig::startScoring(FitnessStats& s, const FitnessSample& in) const {
    s.started = true;
    s.courseStart = in.startX;
    s.finishX = in.finishX;
    // Course direction: towards the finish line, right when there is none.
    s.courseDir = (std::isfinite(in.finishX) && in.finishX < in.startX) ? -1.0 : 1.0;
    scoredParts(s.partIds);
    s.parts.resize(s.partIds.size());  // a later round keeps its references (nextRound)
    startBody(s.chest, in.chest, s.keepRef, s.courseDir);
    for (size_t k = 0; k < s.parts.size(); ++k) startBody(s.parts[k], partSample(in, k), s.keepRef, s.courseDir);
    const FitnessTerm* idle = idleTerm();
    s.idleAnchor = sampleOf(s, in, idle ? termPart(*idle) : -1).pos;
    s.idleAnchorTime = 0.0;
}

// Idle death: the Idle term's body has to leave a circle of radius `param` around the anchor
// within `param2` seconds, otherwise the robot dies.
void FitnessConfig::updateIdleDeath(FitnessStats& s, const FitnessSample& in) const {
    if (s.idleDead || (stopScoringOnFall && s.fallen)) return;
    if (const FitnessTerm* idle = idleTerm()) {
        const int part = termPart(*idle);
        const Vec2 pos = sampleOf(s, in, part).pos;
        const double radius = std::max(0.0, idle->param);
        const double window = std::max(0.1, idle->param2);
        const Vec2 d = pos - s.idleAnchor;
        if (d.x * d.x + d.y * d.y > radius * radius) {
            s.idleAnchor = pos;
            s.idleAnchorTime = s.time;
        } else if (s.time - s.idleAnchorTime >= window && !bodyOf(s, part).reachedFinish) {
            s.idleDead = true;
            s.idleTime = s.time;
        }
    }
}

// Fall test of one body: below its fall height (relative to the ground under it) or killY.
void FitnessConfig::fallTest(BodyStats& b, const BodySample& in, int part, double time) const {
    if (in.hasGround) b.groundOffset = in.groundOffset;
    // Height relative to the ground under it (legacy absolute y on flat ground).
    const double relY = in.pos.y - b.groundOffset;
    if (!b.fallen && (relY < fallHeight(part) || in.belowKill)) {
        b.fallen = true;
        b.fallTime = time;
    }
}

// A scored step of one body.
void FitnessConfig::stepBody(BodyStats& b, const BodySample& in, int part, const FitnessStats& s) const {
    const double relY = in.pos.y - b.groundOffset;
    b.lastPos = in.pos;
    b.maxX = std::max(b.maxX, s.courseDir * in.pos.x);
    b.maxY = std::max(b.maxY, relY);
    b.sumY += relY;
    if (!b.reachedFinish && std::isfinite(s.finishX) && s.courseDir * (in.pos.x - s.finishX) >= 0.0) {
        b.reachedFinish = true;
        b.finishTime = s.time;
    }
    // Progress windows: a window that gains < 0.1 m counts as stuck.
    const double window = stuckWindow(part);
    if (s.time - b.windowStartTime >= window) {
        if (b.maxX - b.windowStartMaxX < 0.1 && !b.reachedFinish) b.stuckTime += s.time - b.windowStartTime;
        b.windowStartTime = s.time;
        b.windowStartMaxX = b.maxX;
    }
    if (in.contact) b.groundSteps++;
    b.sumUpright += std::cos(in.angle - b.startAngle);
    b.sumAbsAngVel += std::fabs(in.angVel);
    // Box2D's angular velocity is + counter-clockwise; the signed spin terms count clockwise as +.
    const double cwAngVel = -in.angVel;
    b.sumAngVel += cwAngVel;
    b.maxAbsAngVel = std::max(b.maxAbsAngVel, std::fabs(in.angVel));
    b.sumAngVelErr += std::fabs(cwAngVel - targetAngVel(part));
    b.sumAbsVy += std::fabs(in.vel.y);
    b.sumSpeedErr += std::fabs(std::fabs(in.vel.x) - targetSpeed(part));
    b.sumDrift += std::fabs(in.pos.x - b.startPos.x);
    if (std::isfinite(s.finishX)) {
        const double scale = goalScale(s, part);
        b.sumGoalProx += scale / (scale + std::fabs(in.pos.x - s.finishX));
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

    const bool wasDead = isDead(s);
    fallTest(s.chest, in.chest, -1, s.time);
    for (size_t k = 0; k < s.parts.size(); ++k) fallTest(s.parts[k], partSample(in, k), s.partIds[k], s.time);
    if (!s.fallen) {
        const BodyStats& f = bodyOf(s, fallPart());
        s.fallen = f.fallen;
        s.fallTime = f.fallTime;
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

    if (isDead(s)) {
        // Frozen: no further rewards/penalties, but count as standing still for speed tracking.
        auto frozen = [&](BodyStats& b, int part) {
            b.sumSpeedErr += std::fabs(targetSpeed(part));
            b.sumAngVelErr += std::fabs(targetAngVel(part));
            b.sumDrift += std::fabs(b.lastPos.x - b.startPos.x);
        };
        frozen(s.chest, -1);
        for (size_t k = 0; k < s.parts.size(); ++k) frozen(s.parts[k], s.partIds[k]);
        return;
    }

    stepBody(s.chest, in.chest, -1, s);
    for (size_t k = 0; k < s.parts.size(); ++k) stepBody(s.parts[k], partSample(in, k), s.partIds[k], s);
    s.sumJointEffort += in.jointEffort;
    s.sumThrust += in.thrustUsage;
    if (in.anyContact) s.contactSteps++;
    s.energyUsed += in.energyUsed;
    s.jointsBroken = std::max(s.jointsBroken, in.jointsBroken);
    if (in.gripping) s.gripSteps++;
}

double FitnessConfig::termValue(const FitnessTerm& t, const FitnessStats& s, const BodyStats& b) {
    if (!s.started || s.steps == 0) return 0.0;
    const double n = (double)s.steps;
    const double time = std::max(s.time, 1e-9);
    switch (t.type) {
        case FitnessTermType::MoveRight: return b.lastPos.x - b.startPos.x;
        case FitnessTermType::MoveLeft: return b.startPos.x - b.lastPos.x;
        case FitnessTermType::MaxForwardDistance: return b.maxX - s.courseDir * b.startPos.x;
        case FitnessTermType::AvgForwardVelocity: return s.courseDir * (b.lastPos.x - b.startPos.x) / time;
        case FitnessTermType::TargetSpeed: return -b.sumSpeedErr / n;
        case FitnessTermType::MaxHeight: return b.maxY;
        case FitnessTermType::HeightGain: return b.maxY - b.baseY;
        case FitnessTermType::AvgHeight: return b.sumY / n;
        case FitnessTermType::Upright: return b.sumUpright / n;
        case FitnessTermType::SurvivalTime: {
            double alive = b.fallen ? b.fallTime : s.time;
            if (s.idleDead) alive = std::min(alive, s.idleTime);
            return alive / time;
        }
        case FitnessTermType::Idle: return s.idleDead ? 1.0 : 0.0;
        case FitnessTermType::FallPenalty: return b.fallen ? 1.0 : 0.0;
        case FitnessTermType::JointEffort: return s.sumJointEffort / n;
        case FitnessTermType::ThrusterUsage: return s.sumThrust / n;
        case FitnessTermType::AngularJitter: return b.sumAbsAngVel / n;
        case FitnessTermType::VerticalBounce: return b.sumAbsVy / n;
        case FitnessTermType::FootContact: return s.contactSteps / n;
        case FitnessTermType::CourseProgress: {
            const double len = s.courseDir * (s.finishX - s.courseStart);
            if (!std::isfinite(len) || len <= 1e-6) return 0.0;
            return std::clamp((b.maxX - s.courseDir * s.courseStart) / len, 0.0, 1.0);
        }
        case FitnessTermType::FinishBonus:
            return b.reachedFinish ? 1.0 + std::max(0.0, s.time - b.finishTime) / time : 0.0;
        case FitnessTermType::Stuck: {
            // Count a fallen or idle-dead robot's frozen remainder as stuck too (the robot's fall).
            double stuck = b.stuckTime;
            if (s.fallen) stuck = std::max(stuck, s.time - s.fallTime);
            if (s.idleDead) stuck = std::max(stuck, s.time - s.idleTime);
            return std::clamp(stuck / time, 0.0, 1.0);
        }
        case FitnessTermType::ChestContact: return b.groundSteps / n;
        case FitnessTermType::EnergyUsed: return s.energyUsed / 100.0;
        case FitnessTermType::JointsBroken: return (double)s.jointsBroken;
        case FitnessTermType::GripTime: return s.gripSteps / n;
        case FitnessTermType::GoalProximity: return b.sumGoalProx / n;
        case FitnessTermType::Drift: return b.sumDrift / n;
        case FitnessTermType::ObjectiveProgress: return s.levelProgress;
        case FitnessTermType::ItemsCollected: return (double)s.itemsCollected;
        case FitnessTermType::LevelComplete:
            return s.levelWon ? 1.0 + std::max(0.0, s.time - s.levelEndTime) / time : 0.0;
        case FitnessTermType::LevelFailed: return s.levelLost ? 1.0 : 0.0;
        case FitnessTermType::DamageDealt: return s.damageDealt;
        case FitnessTermType::EnemiesDestroyed: return (double)s.enemiesDestroyed;
        case FitnessTermType::DamageTaken: return s.damageTaken;
        case FitnessTermType::AvgAngularVelocity: return b.sumAngVel / n;
        case FitnessTermType::MaxAngularVelocity: return b.maxAbsAngVel;
        case FitnessTermType::TargetAngularVelocity: return -b.sumAngVelErr / n;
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
        auto keep = [](BodyStats& to, const BodyStats& from) {
            to.baseY = from.baseY;
            to.startAngle = from.startAngle;
        };
        keep(s.chest, done.chest);
        s.partIds = done.partIds;
        s.parts.resize(done.parts.size());
        for (size_t k = 0; k < done.parts.size(); ++k) keep(s.parts[k], done.parts[k]);
    }
    return s;
}

void FitnessConfig::padToSteps(FitnessStats& s, int targetSteps, double dt) const {
    if (!s.started || dt <= 0.0) return;
    const int from = s.steps + s.warmupSteps;
    auto pad = [&](BodyStats& b, int part) {  // frozen steps, as in accumulate()
        const double target = std::fabs(targetSpeed(part));
        const double angTarget = std::fabs(targetAngVel(part));
        const double drift = std::fabs(b.lastPos.x - b.startPos.x);
        for (int i = from; i < targetSteps; ++i) {
            b.sumSpeedErr += target;
            b.sumAngVelErr += angTarget;
            b.sumDrift += drift;
        }
    };
    pad(s.chest, -1);
    for (size_t k = 0; k < s.parts.size(); ++k) pad(s.parts[k], s.partIds[k]);
    for (int i = from; i < targetSteps; ++i) {
        s.time += dt;
        s.steps++;
    }
}

double FitnessConfig::evaluate(const FitnessStats& s) const {
    double f = 0.0;
    for (auto& t : terms)
        if (t.enabled) f += t.weight * termValue(t, s, bodyOf(s, termPart(t)));
    return std::isfinite(f) ? f : 0.0;
}

static std::string fmtNum(double v, int prec) {
    std::ostringstream o;
    o << std::fixed << std::setprecision(prec) << v;
    return o.str();
}

std::string FitnessConfig::formula(const std::function<std::string(int)>& partName) const {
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
        if (const int p = termPart(t); p >= 0) out += "(" + (partName ? partName(p) : "#" + std::to_string(p)) + ")";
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
        if (termPart(t) >= 0) o << ", \"part\":" << t.part;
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
        t.part = std::max(-1, json::toInt(json::extractValue(obj, "part"), -1));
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
