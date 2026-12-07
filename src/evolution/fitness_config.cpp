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
        {FitnessTermType::ForwardDistance,    "forward_distance",     "Forward Distance",  "m",
         "Chest x at end minus start x. Rewards net travel to the right.", "Progress", false, "", 1.0, 0.0},
        {FitnessTermType::MaxForwardDistance, "max_forward_distance", "Max Fwd Distance",  "m",
         "Furthest chest x reached minus start x. Forgiving of late stumbles.", "Progress", false, "", 1.0, 0.0},
        {FitnessTermType::AvgForwardVelocity, "avg_forward_velocity", "Avg Fwd Velocity",  "m/s",
         "Net forward displacement divided by elapsed time.", "Progress", false, "", 1.0, 0.0},
        {FitnessTermType::TargetSpeed,        "target_speed",         "Target Speed",      "-m/s",
         "Negative mean |vx - target|. Peaks at 0 when holding the target speed.", "Progress", true, "target m/s", 2.0, 1.0},
        {FitnessTermType::MaxHeight,          "max_height",           "Max Height",        "m",
         "Highest chest y reached (legacy default objective).", "Posture", false, "", 10.0, 0.0},
        {FitnessTermType::AvgHeight,          "avg_height",           "Avg Height",        "m",
         "Mean chest y. Rewards keeping the body raised off the ground.", "Posture", false, "", 1.0, 0.0},
        {FitnessTermType::Upright,            "upright",              "Upright",           "[-1,1]",
         "Mean cos(chest angle vs start). 1 = level, -1 = upside down.", "Posture", false, "", 1.0, 0.0},
        {FitnessTermType::SurvivalTime,       "survival_time",        "Survival Time",     "[0,1]",
         "Fraction of the episode before the chest drops below fall y.", "Survival", true, "fall y (m)", 2.0, 0.3},
        {FitnessTermType::FallPenalty,        "fall_penalty",         "Fall Penalty",      "0/1",
         "1 if the chest ever dropped below fall y. Use a negative weight.", "Survival", true, "fall y (m)", -5.0, 0.3},
        {FitnessTermType::JointEffort,        "joint_effort",         "Joint Effort",      "[0,1]",
         "Mean |motor speed| / max motor speed across joints. Penalize for efficiency.", "Efficiency", false, "", -0.5, 0.0},
        {FitnessTermType::ThrusterUsage,      "thruster_usage",       "Thruster Usage",    "[0,1]",
         "Mean thrust / max thrust. Penalize to favour legged gaits over flying.", "Efficiency", false, "", -0.5, 0.0},
        {FitnessTermType::AngularJitter,      "angular_jitter",       "Angular Jitter",    "rad/s",
         "Mean |chest angular velocity|. Penalize to reduce wobble and spinning.", "Stability", false, "", -0.1, 0.0},
        {FitnessTermType::VerticalBounce,     "vertical_bounce",      "Vertical Bounce",   "m/s",
         "Mean |chest vertical velocity|. Penalize for a smoother gait.", "Stability", false, "", -0.1, 0.0},
        {FitnessTermType::FootContact,        "foot_contact",         "Foot Contact",      "[0,1]",
         "Fraction of steps any contact sensor touches. 0 if no sensors.", "Stability", false, "", 0.5, 0.0},
    };
    return cat;
}

const FitnessTermInfo& fitnessTermInfo(FitnessTermType t) {
    for (auto& i : fitnessTermCatalog()) if (i.type == t) return i;
    return fitnessTermCatalog().front();
}

const FitnessTermInfo* fitnessTermInfoById(const std::string& id) {
    for (auto& i : fitnessTermCatalog()) if (id == i.id) return &i;
    return nullptr;
}

FitnessTerm FitnessConfig::makeTerm(FitnessTermType t) {
    auto& info = fitnessTermInfo(t);
    return FitnessTerm{t, true, info.defaultWeight, info.defaultParam};
}

double FitnessConfig::fallHeight() const {
    for (auto& t : terms)
        if (t.type == FitnessTermType::FallPenalty || t.type == FitnessTermType::SurvivalTime) return t.param;
    return 0.3;
}

double FitnessConfig::targetSpeed() const {
    for (auto& t : terms) if (t.type == FitnessTermType::TargetSpeed) return t.param;
    return 1.0;
}

void FitnessConfig::accumulate(FitnessStats& s, const FitnessSample& in) const {
    if (!s.started) {
        s.started = true;
        s.startPos = in.chestPos;
        s.lastPos = in.chestPos;
        s.startAngle = in.chestAngle;
        s.maxX = in.chestPos.x;
        s.maxY = in.chestPos.y;
    }
    s.time += in.dt;
    s.steps++;

    if (!s.fallen && in.chestPos.y < fallHeight()) {
        s.fallen = true;
        s.fallTime = s.time;
    }

    const double target = targetSpeed();
    if (stopScoringOnFall && s.fallen) {
        // Frozen: no further rewards/penalties, but count as standing still for speed tracking.
        s.sumSpeedErr += std::fabs(target);
        return;
    }

    s.lastPos = in.chestPos;
    s.maxX = std::max(s.maxX, in.chestPos.x);
    s.maxY = std::max(s.maxY, in.chestPos.y);
    s.sumY += in.chestPos.y;
    s.sumUpright += std::cos(in.chestAngle - s.startAngle);
    s.sumJointEffort += in.jointEffort;
    s.sumThrust += in.thrustUsage;
    s.sumAbsAngVel += std::fabs(in.chestAngVel);
    s.sumAbsVy += std::fabs(in.chestVel.y);
    s.sumSpeedErr += std::fabs(in.chestVel.x - target);
    if (in.anyContact) s.contactSteps++;
}

double FitnessConfig::termValue(const FitnessTerm& t, const FitnessStats& s) {
    if (!s.started || s.steps == 0) return 0.0;
    const double n = (double)s.steps;
    const double time = std::max(s.time, 1e-9);
    switch (t.type) {
        case FitnessTermType::ForwardDistance:    return s.lastPos.x - s.startPos.x;
        case FitnessTermType::MaxForwardDistance: return s.maxX - s.startPos.x;
        case FitnessTermType::AvgForwardVelocity: return (s.lastPos.x - s.startPos.x) / time;
        case FitnessTermType::TargetSpeed:        return -s.sumSpeedErr / n;
        case FitnessTermType::MaxHeight:          return s.maxY;
        case FitnessTermType::AvgHeight:          return s.sumY / n;
        case FitnessTermType::Upright:            return s.sumUpright / n;
        case FitnessTermType::SurvivalTime:       return (s.fallen ? s.fallTime : s.time) / time;
        case FitnessTermType::FallPenalty:        return s.fallen ? 1.0 : 0.0;
        case FitnessTermType::JointEffort:        return s.sumJointEffort / n;
        case FitnessTermType::ThrusterUsage:      return s.sumThrust / n;
        case FitnessTermType::AngularJitter:      return s.sumAbsAngVel / n;
        case FitnessTermType::VerticalBounce:     return s.sumAbsVy / n;
        case FitnessTermType::FootContact:        return s.contactSteps / n;
    }
    return 0.0;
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
        if (first) out += (w < 0 ? " -" : " ");
        else out += (w < 0 ? " - " : " + ");
        out += fmtNum(std::fabs(w), 2) + "*" + fitnessTermInfo(t.type).name;
        first = false;
    }
    if (first) out += " 0";
    return out;
}

std::string FitnessConfig::toJson() const {
    std::ostringstream o;
    o << "{\n  \"version\": 1,\n  \"stopOnFall\": " << (stopScoringOnFall ? 1 : 0) << ",\n  \"terms\": [\n";
    for (size_t i = 0; i < terms.size(); ++i) {
        auto& t = terms[i];
        o << "    {\"type\":\"" << fitnessTermInfo(t.type).id << "\", \"enabled\":" << (t.enabled ? 1 : 0)
          << ", \"weight\":" << t.weight << ", \"param\":" << t.param << "}";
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
    bool ok = true;
    json::forEachArrayObject(text, "terms", [&](const std::string& obj) {
        auto* info = fitnessTermInfoById(json::extractValue(obj, "type"));
        if (!info) { ok = false; return; }
        FitnessTerm t;
        t.type = info->type;
        t.enabled = json::toInt(json::extractValue(obj, "enabled"), 1) != 0;
        t.weight = json::toDouble(json::extractValue(obj, "weight"), info->defaultWeight);
        t.param = json::toDouble(json::extractValue(obj, "param"), info->defaultParam);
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
    static const std::vector<std::string> names = {"Walk 1m/s", "Efficient", "Jump", "Default"};
    return names;
}

FitnessConfig FitnessConfig::preset(const std::string& name) {
    using T = FitnessTermType;
    FitnessConfig c;
    if (name == "Walk 1m/s") {
        // Keep in sync with fitness_walk_upright_1ms.json
        c.stopScoringOnFall = true;
        c.terms = {
            {T::TargetSpeed,     true,  3.0, 1.0},
            {T::ForwardDistance, true,  0.5, 0.0},
            {T::Upright,         true,  2.0, 0.0},
            {T::SurvivalTime,    true,  2.0, 0.3},
            {T::FallPenalty,     true, -5.0, 0.3},
            {T::JointEffort,     true, -0.2, 0.0},
            {T::ThrusterUsage,   true, -1.0, 0.0},
            {T::AngularJitter,   true, -0.1, 0.0},
            {T::VerticalBounce,  true, -0.2, 0.0},
        };
    } else if (name == "Efficient") {
        c.stopScoringOnFall = true;
        c.terms = {
            {T::ForwardDistance, true,  2.0, 0.0},
            {T::Upright,         true,  1.0, 0.0},
            {T::FallPenalty,     true, -5.0, 0.3},
            {T::JointEffort,     true, -1.0, 0.0},
            {T::ThrusterUsage,   true, -2.0, 0.0},
        };
    } else if (name == "Jump") {
        c.terms = {
            {T::MaxHeight,      true, 10.0, 0.0},
            {T::Upright,        true,  1.0, 0.0},
            {T::ThrusterUsage,  true, -2.0, 0.0},
        };
    }
    return c; // "Default": legacy Max Height x10
}

} // namespace mech
