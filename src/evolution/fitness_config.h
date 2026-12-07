#pragma once
#include "mech_math.h"
#include <string>
#include <vector>

namespace mech {

// ---------------------------------------------------------------------------
// Weighted-sum fitness:  F = sum_i  w_i * term_i(stats)
// Terms are normalized (metres, m/s, or means in [-1,1] / [0,1]) so weights
// are roughly comparable. Penalties carry negative default weights.
// ---------------------------------------------------------------------------
enum class FitnessTermType {
    ForwardDistance, MaxForwardDistance, AvgForwardVelocity, TargetSpeed,
    MaxHeight, AvgHeight, Upright,
    SurvivalTime, FallPenalty,
    JointEffort, ThrusterUsage,
    AngularJitter, VerticalBounce, FootContact,
};

struct FitnessTermInfo {
    FitnessTermType type;
    const char* id;          // stable JSON id
    const char* name;        // UI label
    const char* unit;
    const char* description;
    const char* category;
    bool hasParam;
    const char* paramLabel;
    double defaultWeight;
    double defaultParam;
};

const std::vector<FitnessTermInfo>& fitnessTermCatalog();
const FitnessTermInfo& fitnessTermInfo(FitnessTermType t);
const FitnessTermInfo* fitnessTermInfoById(const std::string& id);

struct FitnessTerm {
    FitnessTermType type = FitnessTermType::MaxHeight;
    bool enabled = true;
    double weight = 1.0;
    double param = 0.0;
};

// One physics-step observation of a robot, built by Robot::updateScore.
struct FitnessSample {
    Vec2 chestPos, chestVel;
    double chestAngle = 0.0, chestAngVel = 0.0;
    double jointEffort = 0.0;   // mean |motorSpeed|/maxMotorSpeed over joints, [0,1]
    double thrustUsage = 0.0;   // mean force/maxForce over thrusters, [0,1]
    bool anyContact = false;    // any contact sensor touching
    double dt = 1.0 / 60.0;
};

// Accumulated per robot per episode.
struct FitnessStats {
    bool started = false;
    Vec2 startPos, lastPos;
    double startAngle = 0.0;
    double maxX = 0.0, maxY = 0.0;
    double sumY = 0.0, sumUpright = 0.0;
    double sumJointEffort = 0.0, sumThrust = 0.0;
    double sumAbsAngVel = 0.0, sumAbsVy = 0.0, sumSpeedErr = 0.0;
    int steps = 0, contactSteps = 0;
    bool fallen = false;
    double fallTime = 0.0, time = 0.0;
};

struct FitnessConfig {
    std::vector<FitnessTerm> terms = { {FitnessTermType::MaxHeight, true, 10.0, 0.0} };
    // Once the chest drops below the fall height, positions freeze and
    // per-step rewards stop accumulating (speed error counts as standing still).
    bool stopScoringOnFall = false;

    void accumulate(FitnessStats& s, const FitnessSample& sample) const;
    double evaluate(const FitnessStats& s) const;
    static double termValue(const FitnessTerm& t, const FitnessStats& s);

    double fallHeight() const;   // from first FallPenalty/SurvivalTime param, else 0.3
    double targetSpeed() const;  // from first TargetSpeed param, else 1.0

    std::string toJson() const;
    bool fromJson(const std::string& json);
    bool saveToFile(const std::string& path) const;
    bool loadFromFile(const std::string& path);

    // Human-readable "F = 2.0*Distance + ..." summary.
    std::string formula() const;

    static const std::vector<std::string>& presetNames();
    static FitnessConfig preset(const std::string& name);
    static FitnessTerm makeTerm(FitnessTermType t);
};

} // namespace mech
