#include "robot/controller_layout.h"
#include "robot/robot_design.h"
#include <cstdlib>

namespace mech {

// ---------------------------------------------------------------------------
// Train targets
// ---------------------------------------------------------------------------

std::string trainTargetLabel(const RobotDesign& d, const TrainTarget& t) {
    const DesignSubsystem* s = d.findSubsystem(t.subsystem);
    std::string base = s ? s->name : "sub" + std::to_string(t.subsystem);
    switch (t.role) {
        case TrainTarget::Role::Single: return base;
        case TrainTarget::Role::Master: return base + ":master";
        case TrainTarget::Role::Skill:
            if (s && t.skill >= 0 && t.skill < (int)s->skills.size()) return base + ":skill:" + s->skills[t.skill].name;
            return base + ":skill:" + std::to_string(t.skill);
    }
    return base;
}

static bool isNumber(const std::string& s) {
    if (s.empty()) return false;
    for (char c : s)
        if (c < '0' || c > '9') return false;
    return true;
}

bool parseTrainTarget(const RobotDesign& d, const std::string& spec, TrainTarget& out, std::string* err) {
    auto fail = [&](const std::string& m) {
        if (err) *err = m;
        return false;
    };
    std::vector<std::string> parts;
    {
        size_t p = 0;
        while (true) {
            size_t c = spec.find(':', p);
            parts.push_back(spec.substr(p, c == std::string::npos ? std::string::npos : c - p));
            if (c == std::string::npos) break;
            p = c + 1;
        }
    }
    TrainTarget t;
    const DesignSubsystem* sub = nullptr;
    for (int id : d.subsystemIds()) {
        const DesignSubsystem* s = d.findSubsystem(id);
        if (s->name == parts[0] || (isNumber(parts[0]) && std::atoi(parts[0].c_str()) == id)) {
            sub = s;
            break;
        }
    }
    if (!sub) return fail("no subsystem named '" + parts[0] + "'");
    t.subsystem = sub->id;
    if (parts.size() == 1) {
        t.role = sub->mode == DesignSubsystem::Mode::Switched ? TrainTarget::Role::Master : TrainTarget::Role::Single;
    } else if (parts[1] == "master" && parts.size() == 2) {
        t.role = TrainTarget::Role::Master;
    } else if (parts[1] == "skill" && parts.size() == 3) {
        t.role = TrainTarget::Role::Skill;
        t.skill = -1;
        for (size_t i = 0; i < sub->skills.size(); ++i)
            if (sub->skills[i].name == parts[2]) {
                t.skill = (int)i;
                break;
            }
        if (t.skill < 0 && isNumber(parts[2])) t.skill = std::atoi(parts[2].c_str());
        if (t.skill < 0) return fail("subsystem '" + sub->name + "' has no skill '" + parts[2] + "'");
    } else {
        return fail("bad train target '" + spec + "' (use SUB, SUB:master or SUB:skill:NAME)");
    }
    if (!validTrainTarget(d, t, err)) return false;
    out = t;
    return true;
}

bool validTrainTarget(const RobotDesign& d, const TrainTarget& t, std::string* err) {
    auto fail = [&](const std::string& m) {
        if (err) *err = m;
        return false;
    };
    const DesignSubsystem* s = d.findSubsystem(t.subsystem);
    if (!s) return fail("subsystem " + std::to_string(t.subsystem) + " does not exist");
    const bool sw = s->mode == DesignSubsystem::Mode::Switched;
    switch (t.role) {
        case TrainTarget::Role::Single:
            if (sw) return fail("'" + s->name + "' is switched: train its master or one of its skills");
            return true;
        case TrainTarget::Role::Master:
            if (!sw) return fail("'" + s->name + "' has a single network, not a master");
            if (s->skills.empty()) return fail("'" + s->name + "' has no skills for a master to choose from");
            return true;
        case TrainTarget::Role::Skill:
            if (!sw) return fail("'" + s->name + "' has a single network, not skills");
            if (t.skill < 0 || t.skill >= (int)s->skills.size())
                return fail("'" + s->name + "' has no skill " + std::to_string(t.skill));
            return true;
    }
    return false;
}

std::vector<TrainTarget> allTrainTargets(const RobotDesign& d) {
    std::vector<TrainTarget> out;
    for (int id : d.subsystemIds()) {
        const DesignSubsystem* s = d.findSubsystem(id);
        if (s->mode == DesignSubsystem::Mode::Single) {
            out.push_back({id, TrainTarget::Role::Single, 0});
            continue;
        }
        if (!s->skills.empty()) out.push_back({id, TrainTarget::Role::Master, 0});
        for (int k = 0; k < (int)s->skills.size(); ++k) out.push_back({id, TrainTarget::Role::Skill, k});
    }
    return out;
}

TrainTarget sanitizeTrainTarget(const RobotDesign& d, const TrainTarget& t) {
    if (validTrainTarget(d, t)) return t;
    // Same subsystem first, then anything.
    auto all = allTrainTargets(d);
    for (auto& c : all)
        if (c.subsystem == t.subsystem) return c;
    if (!all.empty()) return all.front();
    return TrainTarget{};  // main switched without skills: nothing trainable
}

// ---------------------------------------------------------------------------
// Layouts
// ---------------------------------------------------------------------------

namespace {
struct Fnv {
    uint32_t h = 2166136261u;
    void add(int v) {
        for (int b = 0; b < 4; ++b) {
            h ^= (uint32_t)((v >> (8 * b)) & 0xff);
            h *= 16777619u;
        }
    }
    void add(char tag, int kind, int item, int sub) {
        add(tag);
        add(kind);
        add(item);
        add(sub);
    }
};
}  // namespace

int channelOwner(const RobotDesign& d, const InputChannel& ch) {
    using K = InputChannel::Kind;
    switch (ch.kind) {
        case K::JointAngle:
        case K::JointSpeed:
        case K::JointLoad: return d.subsystemOf(DesignItemKind::Joint, ch.itemId);
        case K::BodyRelPosX:
        case K::BodyRelPosY:
        case K::BodyRelAngle:
        case K::BodyVelX:
        case K::BodyVelY:
        case K::BodyAngVel:
            // The chest (parts[0]) is the robot's reference frame: everyone sees it.
            if (!d.parts.empty() && ch.itemId == d.parts[0].id) return -1;
            return d.subsystemOf(DesignItemKind::Part, ch.itemId);
        case K::ThrusterForce:
        case K::GunAim: return d.subsystemOf(DesignItemKind::Thruster, ch.itemId);
        case K::Contact:
        case K::ContactForce:
        case K::ContactSlope:
        case K::BodyHeight:
        case K::AccelX:
        case K::AccelY: return d.subsystemOf(DesignItemKind::Sensor, ch.itemId);
        case K::RayProximity:
        case K::RayHitObstacle:
        case K::RayHitFinish:
        case K::RayHitEnemy: return d.subsystemOf(DesignItemKind::RaySensor, ch.itemId);
        case K::ScannerHeight: return d.subsystemOf(DesignItemKind::Scanner, ch.itemId);
        case K::Memory: return 0;  // memory cells are written by main
        default: return -1;  // chest orientation/height, clocks, compass, energy
    }
}

int channelOwner(const RobotDesign& d, const OutputChannel& ch) {
    using K = OutputChannel::Kind;
    switch (ch.kind) {
        case K::JointDrive: return d.subsystemOf(DesignItemKind::Joint, ch.itemId);
        case K::ThrusterThrottle:
        case K::ThrusterGimbal: return d.subsystemOf(DesignItemKind::Thruster, ch.itemId);
        case K::Grip: return d.subsystemOf(DesignItemKind::Sensor, ch.itemId);
        default: return 0;  // memory, clock rate
    }
}

ControllerLayout buildControllerLayout(const RobotDesign& d, int subsystemId, ControllerRole role,
                                       const std::vector<InputChannel>& fullIn,
                                       const std::vector<OutputChannel>& fullOut) {
    ControllerLayout L;
    L.subsystem = subsystemId;
    L.role = role;
    const DesignSubsystem* s = d.findSubsystem(subsystemId);
    if (!s) return L;
    const bool all = s->scope == DesignSubsystem::Scope::All;
    Fnv h;
    auto in = [&](const InputChannel& c, int fullIndex) {
        if (fullIndex >= 0)
            L.inIdx.push_back(fullIndex);
        else
            L.extraIn.push_back(c);
        L.inNames.push_back(c.name);
        h.add('i', (int)c.kind, fullIndex >= 0 ? c.itemId : c.index, c.sub);
    };
    auto out = [&](const OutputChannel& c, int fullIndex) {
        if (fullIndex >= 0)
            L.outIdx.push_back(fullIndex);
        else
            L.extraOut.push_back(c);
        L.outNames.push_back(c.name);
        h.add('o', (int)c.kind, c.itemId, c.index);
    };

    for (int i = 0; i < (int)fullIn.size(); ++i) {
        const int owner = channelOwner(d, fullIn[i]);
        if (all || owner < 0 || owner == subsystemId) in(fullIn[i], i);
    }
    // Peer extras: signals, then the active-skill one-hot of switched peers.
    for (int pid : s->readPeers) {
        const DesignSubsystem* p = d.findSubsystem(pid);
        if (!p || pid == subsystemId) continue;
        for (int k = 0; k < p->signalCount; ++k)
            in({InputChannel::Kind::PeerSignal, pid, k, p->name + " signal" + std::to_string(k), -1}, -1);
        if (p->mode == DesignSubsystem::Mode::Switched)
            for (int k = 0; k < (int)p->skills.size(); ++k)
                in({InputChannel::Kind::PeerSkill, pid, k, p->name + " skill" + std::to_string(k), -1}, -1);
    }

    if (role == ControllerRole::Master) {
        const int K = (int)s->skills.size();
        for (int k = 0; k < K; ++k)
            in({InputChannel::Kind::SkillActive, 0, k, "skill" + std::to_string(k) + " active", -1}, -1);
        in({InputChannel::Kind::SkillTime, 0, 0, "skill time", -1}, -1);
        for (int k = 0; k < K; ++k)
            out({OutputChannel::Kind::SkillScore, k, "skill" + std::to_string(k) + " score", -1}, -1);
    } else {
        for (int i = 0; i < (int)fullOut.size(); ++i)
            if (channelOwner(d, fullOut[i]) == subsystemId) out(fullOut[i], i);
        for (int k = 0; k < s->signalCount; ++k)
            out({OutputChannel::Kind::Signal, k, "signal" + std::to_string(k), -1}, -1);
    }
    h.add('r', (int)role, 0, 0);
    L.hashValue = h.h ? h.h : 1;  // 0 means "unknown" in network files
    return L;
}

ControllerLayout buildControllerLayout(const RobotDesign& d, int subsystemId, ControllerRole role) {
    return buildControllerLayout(d, subsystemId, role, buildInputLayout(d), buildOutputLayout(d));
}

ControllerLayout trainTargetLayout(const RobotDesign& d, const TrainTarget& t) {
    return buildControllerLayout(d, t.subsystem,
                                 t.role == TrainTarget::Role::Master ? ControllerRole::Master : ControllerRole::Driver);
}

}  // namespace mech

namespace mech {

std::string slotSpec(const TrainTarget& t) {
    std::string s = std::to_string(t.subsystem) + ":";
    switch (t.role) {
        case TrainTarget::Role::Single: return s + "single";
        case TrainTarget::Role::Master: return s + "master";
        case TrainTarget::Role::Skill: return s + "skill:" + std::to_string(t.skill);
    }
    return s + "single";
}

bool parseSlotSpec(const std::string& spec, TrainTarget& t) {
    const size_t c = spec.find(':');
    if (c == std::string::npos) return false;
    t = TrainTarget{};
    t.subsystem = std::atoi(spec.c_str());
    const std::string role = spec.substr(c + 1);
    if (role == "single")
        t.role = TrainTarget::Role::Single;
    else if (role == "master")
        t.role = TrainTarget::Role::Master;
    else if (role.rfind("skill:", 0) == 0) {
        t.role = TrainTarget::Role::Skill;
        t.skill = std::atoi(role.c_str() + 6);
    } else
        return false;
    return true;
}

}  // namespace mech
