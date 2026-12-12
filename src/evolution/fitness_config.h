#pragma once
#include "mech_math.h"
#include <functional>
#include <string>
#include <vector>

namespace mech {

// ---------------------------------------------------------------------------
// Weighted-sum fitness:  F = sum_i  w_i * term_i(stats)
// Terms are normalized (metres, m/s, or means in [-1,1] / [0,1]) so weights
// are roughly comparable. Penalties carry negative default weights.
// ---------------------------------------------------------------------------
enum class FitnessTermType {
    MoveRight,
    MaxForwardDistance,
    AvgForwardVelocity,
    TargetSpeed,
    MaxHeight,
    AvgHeight,
    Upright,
    SurvivalTime,
    FallPenalty,
    JointEffort,
    ThrusterUsage,
    EnergyUsed,
    AngularJitter,
    VerticalBounce,
    FootContact,
    JointsBroken,
    GripTime,
    // Terrain
    CourseProgress,
    FinishBonus,
    Stuck,
    ChestContact,
    Idle,
    MoveLeft,  // appended: enum order is not persisted (JSON uses ids)
    HeightGain,
    GoalProximity,
    Drift,
    // Level (terrains with zones / items / objectives)
    ObjectiveProgress,
    ItemsCollected,
    LevelComplete,
    LevelFailed,
    // Combat (levels with enemies)
    DamageDealt,
    EnemiesDestroyed,
    DamageTaken,
    // Rotation of the chest
    AvgAngularVelocity,
    MaxAngularVelocity,
    TargetAngularVelocity,
};

struct FitnessTermInfo {
    FitnessTermType type;
    const char* id;  // stable JSON id
    const char* name;  // UI label
    const char* unit;
    const char* description;
    const char* category;
    bool hasParam;
    const char* paramLabel;
    double defaultWeight;
    double defaultParam;
    const char* param2Label = nullptr;  // non-null: the term has a second param
    double defaultParam2 = 0.0;
    bool hasParam2() const { return param2Label != nullptr; }
    // Measures one body (the chest, or the part the term names) rather than the whole robot.
    bool perPart() const;
};

const std::vector<FitnessTermInfo>& fitnessTermCatalog();
const FitnessTermInfo& fitnessTermInfo(FitnessTermType t);
const FitnessTermInfo* fitnessTermInfoById(const std::string& id);

struct FitnessTerm {
    FitnessTermType type = FitnessTermType::MaxHeight;
    bool enabled = true;
    double weight = 1.0;
    double param = 0.0;
    double param2 = 0.0;  // only used by terms whose info has hasParam2()
    // Design part id the term measures (perPart() terms only); -1 = the chest (the design's first part).
    int part = -1;
};

// One physics-step observation of one body of a robot (the chest or another part).
struct BodySample {
    Vec2 pos, vel;
    double angle = 0.0, angVel = 0.0;
    // Terrain context. Heights are measured relative to the ground under the
    // body: groundOffset = groundY - legacy ground top (0 on the flat default),
    // so height terms and the fall test keep their meaning on hills and stairs.
    bool hasGround = true;  // false over a gap (keeps the last ground offset)
    double groundOffset = 0.0;
    bool belowKill = false;  // below the terrain's killY (fell into a gap / off the end)
    bool contact = false;  // touching terrain
};

// One physics-step observation of a robot, built by Robot::updateScore.
struct FitnessSample {
    BodySample chest;
    std::vector<BodySample> parts;  // parallel to FitnessConfig::scoredParts()
    double jointEffort = 0.0;  // mean |motorSpeed|/maxMotorSpeed over joints, [0,1]
    double thrustUsage = 0.0;  // mean force/maxForce over thrusters, [0,1]
    bool anyContact = false;  // any contact sensor touching
    double dt = 1.0 / 60.0;

    double startX = 0.0;  // course start (spawn x)
    double finishX = NAN;  // course finish line (NAN = none)
    double energyUsed = 0.0;  // J spent this step (energy budget on)
    int jointsBroken = 0;  // joints broken so far this episode
    bool gripping = false;  // a sticky grip weld is holding

    // Level state of the robot (LevelProgress); all zero on a plain terrain.
    double levelProgress = 0.0;  // [0,1]
    int itemsCollected = 0;
    double damageDealt = 0.0, damageTaken = 0.0;  // fractions of the enemies' / the robot's hit points
    int enemiesDestroyed = 0;
    bool levelWon = false, levelLost = false;
};

// Accumulated per body (the chest or another part) per episode.
struct BodyStats {
    Vec2 startPos, lastPos;
    double startAngle = 0.0;
    double maxX = 0.0, maxY = 0.0;  // maxX: furthest progress along courseDir (courseDir * x)
    double baseY = 0.0;  // height (terrain-relative) at the first scored step
    double sumY = 0.0, sumUpright = 0.0;
    double sumAbsAngVel = 0.0, sumAbsVy = 0.0, sumSpeedErr = 0.0;
    double sumAngVel = 0.0;  // signed angular velocity (+ = clockwise, the opposite of Box2D's sign)
    double maxAbsAngVel = 0.0;  // peak |angular velocity|
    double sumAngVelErr = 0.0;  // per-step |clockwise angular velocity - target| (frozen steps: |target|)
    double sumGoalProx = 0.0;  // per-step closeness to the finish line, each in [0,1]
    double sumDrift = 0.0;  // per-step |x - start x| (m); frozen steps repeat the last one
    bool fallen = false;  // dropped below its fall height (or killY) at some point
    double fallTime = 0.0;
    double groundOffset = 0.0;  // last known (kept over gaps)
    bool reachedFinish = false;
    double finishTime = 0.0;
    double stuckTime = 0.0;  // seconds spent in windows without progress
    double windowStartTime = 0.0, windowStartMaxX = 0.0;
    int groundSteps = 0;  // steps touching terrain
};

// Accumulated per robot per episode.
struct FitnessStats {
    bool started = false;
    BodyStats chest;
    std::vector<BodyStats> parts;  // parallel to partIds
    std::vector<int> partIds;  // FitnessConfig::scoredParts() when scoring started
    double courseDir = 1.0;  // +1 right, -1 left (towards the terrain's finish)
    double sumJointEffort = 0.0, sumThrust = 0.0;
    int steps = 0, contactSteps = 0;
    // The robot's fall: that of the body FitnessConfig::fallPart() names.
    bool fallen = false;
    double fallTime = 0.0, time = 0.0;

    // Terrain
    double courseStart = 0.0, finishX = NAN;
    double energyUsed = 0.0;
    int jointsBroken = 0;
    int gripSteps = 0;

    // Level: winning or losing ends the robot's episode (its score freezes, like a death).
    double levelProgress = 0.0;
    int itemsCollected = 0;
    double damageDealt = 0.0, damageTaken = 0.0;
    int enemiesDestroyed = 0;
    bool levelWon = false, levelLost = false;
    double levelEndTime = 0.0;  // when it was won or lost

    // Idle death: the Idle term's body stayed within a radius of idleAnchor for the window.
    bool idleDead = false;
    double idleTime = 0.0;  // when it died
    Vec2 idleAnchor;
    double idleAnchorTime = 0.0;

    // Score delay: steps before scoring starts (not counted in time / steps).
    double warmupTime = 0.0;
    int warmupSteps = 0;

    // Scoring rounds: a later round keeps the first round's height and angle references
    // (every body's baseY, startAngle), so ending a round crouched or tilted does not help the next one.
    bool keepRef = false;
};

struct FitnessConfig {
    std::vector<FitnessTerm> terms = {{FitnessTermType::MaxHeight, true, 10.0, 0.0}};
    // Once the chest drops below the fall height, positions freeze and
    // per-step rewards stop accumulating (speed error counts as standing still).
    bool stopScoringOnFall = false;
    // Seconds at the start of an episode that are not scored, so the robot can
    // settle after spawning. Start position / angle / height are taken when it ends.
    double scoreDelay = 0.0;
    // During the score delay the network being trained does not drive the robot (its outputs
    // are 0, like an idle controller in the test drive), so scoring starts from a pose it did
    // not choose.
    bool handsOffDelay = false;
    // The episode is split into this many equal rounds without respawning. Each round starts
    // with the score delay and is scored on its own; the fitness is the mean of the rounds.
    int rounds = 1;
    static constexpr int kMaxRounds = 20;

    void accumulate(FitnessStats& s, const FitnessSample& sample) const;
    // Episode ended early (whole population stopped): account for the remaining
    // time as if the robot stayed frozen, so scores match a full-length episode.
    // targetSteps: steps a full episode runs (see episodeSteps()).
    void padToSteps(FitnessStats& s, int targetSteps, double dt) const;
    // Steps the runner's `while (t < duration) t += dt` loop performs.
    static int episodeSteps(double duration, double dt);
    // Steps accumulate() spends in the score delay before scoring starts.
    int delaySteps(double dt) const;
    // Stats for the next scoring round of a robot whose round ended with `done`.
    static FitnessStats nextRound(const FitnessStats& done);
    double evaluate(const FitnessStats& s) const;
    // Value of term t; `body` is the stats of the body it measures (see bodyOf()).
    static double termValue(const FitnessTerm& t, const FitnessStats& s, const BodyStats& body);

    // The parts (design ids, chest excluded) that per-part terms measure, each once, in the order
    // of their first term: index k is FitnessSample::parts[k] and FitnessStats::parts[k].
    void scoredParts(std::vector<int>& out) const;
    // Stats of the body that measures `part` (-1 or a part no term names = the chest).
    const BodyStats& bodyOf(const FitnessStats& s, int part) const;

    // Per-body parameters: from the first term of that type on `part`, else the first of that
    // type anywhere, else the default. With every term on the chest these are the plain rules.
    double fallHeight(int part = -1) const;  // FallPenalty/SurvivalTime param, else 0.3
    double targetSpeed(int part = -1) const;  // TargetSpeed param, else 1.0
    double targetAngVel(int part = -1) const;  // TargetAngularVelocity param (signed, + = clockwise), else 0
    double stuckWindow(int part = -1) const;  // Stuck param, else 1.0 s
    // Goal Proximity half distance: Goal Proximity param if > 0, else the course length
    // (spawn to finish), at least 1 m.
    double goalScale(const FitnessStats& s, int part = -1) const;
    // The body whose fall is the robot's fall: part of the first FallPenalty/SurvivalTime term.
    int fallPart() const;
    const FitnessTerm* idleTerm() const;  // first enabled Idle term, or null (its part is watched)
    void updateIdleDeath(FitnessStats& s, const FitnessSample& sample) const;  // a step of accumulate()
    // Dead = score frozen: fell with stop-on-fall on, idle death, or the level was won or lost.
    bool isDead(const FitnessStats& s) const {
        return (stopScoringOnFall && s.fallen) || s.idleDead || s.levelWon || s.levelLost;
    }

    std::string toJson() const;
    bool fromJson(const std::string& json);
    bool saveToFile(const std::string& path) const;
    bool loadFromFile(const std::string& path);

    // Human-readable "F = 2.0*Distance + ..." summary. A term on a part shows as "Max Height(name)",
    // the name from partName(id) (none given: "#id").
    std::string formula(const std::function<std::string(int)>& partName = {}) const;

    static const std::vector<std::string>& presetNames();
    static FitnessConfig preset(const std::string& name);
    static FitnessTerm makeTerm(FitnessTermType t);

private:
    // Steps of accumulate().
    void startScoring(FitnessStats& s, const FitnessSample& in) const;
    void fallTest(BodyStats& b, const BodySample& in, int part, double time) const;
    void stepBody(BodyStats& b, const BodySample& in, int part, const FitnessStats& s) const;
};

}  // namespace mech
