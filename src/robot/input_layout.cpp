#include "robot/input_layout.h"
#include "robot/robot_design.h"

namespace mech {

static std::string partLabel(const DesignPart& p) {
    return p.name.empty() ? "part" + std::to_string(p.id) : p.name;
}

DesignIoCounts designIoCounts(const RobotDesign& d) {
    DesignIoCounts c;
    c.bodies = (int)d.parts.size();
    for (auto& j : d.joints)
        if (d.findPart(j.bodyA) && d.findPart(j.bodyB)) ++c.joints;
    for (auto& t : d.thrusters)
        if (d.findPart(t.body)) ++c.thrusters;
    for (auto& s : d.sensors)
        if (d.findPart(s.body)) ++c.sensors;
    for (auto& s : d.raySensors)
        if (d.findPart(s.body)) ++c.raySensors;
    for (auto& s : d.scanners)
        if (d.findPart(s.body)) ++c.scanners;
    return c;
}

namespace {

using InputKind = InputChannel::Kind;

// Appends channels to a layout being built.
struct InputLayoutBuilder {
    std::vector<InputChannel> channels;
    void operator()(InputKind k, int index, std::string name, int sub = 0, int item = -1) {
        channels.push_back({k, index, sub, std::move(name), item});
    }
};

// The channels every design has, in the original order: old networks depend on it.
void addCoreChannels(const RobotDesign& d, InputLayoutBuilder& add) {
    using K = InputKind;

    // Joints (design order, valid only)
    {
        int ji = 0;
        for (auto& j : d.joints) {
            if (!d.findPart(j.bodyA) || !d.findPart(j.bodyB)) continue;
            std::string base = "hinge" + std::to_string(j.id);
            add(K::JointAngle, ji, base + " angle", 0, j.id);
            add(K::JointSpeed, ji, base + " speed", 0, j.id);
            ++ji;
        }
    }

    // Body pose relative to the chest (parts[0]); the chest itself only gets sin/cos.
    for (int i = 1; i < (int)d.parts.size(); ++i) {
        std::string n = partLabel(d.parts[i]);
        add(K::BodyRelPosX, i, n + " rel x", 0, d.parts[i].id);
        add(K::BodyRelPosY, i, n + " rel y", 0, d.parts[i].id);
        add(K::BodyRelAngle, i, n + " rel angle", 0, d.parts[i].id);
    }
    if (!d.parts.empty()) {
        add(K::ChestSin, 0, "chest sin");
        add(K::ChestCos, 0, "chest cos");
    }

    // Velocities (all bodies, chest frame)
    for (int i = 0; i < (int)d.parts.size(); ++i) {
        std::string n = partLabel(d.parts[i]);
        add(K::BodyVelX, i, n + " vel x", 0, d.parts[i].id);
        add(K::BodyVelY, i, n + " vel y", 0, d.parts[i].id);
        add(K::BodyAngVel, i, n + " ang vel", 0, d.parts[i].id);
    }

    {
        int ti = 0;
        for (auto& t : d.thrusters) {
            if (!d.findPart(t.body)) continue;
            add(K::ThrusterForce, ti++, "thruster" + std::to_string(t.id) + " force", 0, t.id);
        }
    }
    {
        int si = 0;
        for (auto& s : d.sensors) {
            if (!d.findPart(s.body)) continue;
            add(K::Contact, si++, "sensor" + std::to_string(s.id) + " contact", 0, s.id);
        }
    }

    {
        int ri = 0;
        for (auto& s : d.raySensors) {
            if (!d.findPart(s.body)) continue;
            for (int k = 0; k < s.count; ++k)
                add(K::RayProximity, ri, "ray" + std::to_string(s.id) + "[" + std::to_string(k) + "]", k, s.id);
            ++ri;
        }
    }

    if (!d.parts.empty()) add(K::GroundHeight, 0, "chest height");
}

// Optional channels, emitted only when enabled and always after the core ones, so designs
// without them keep the old layout. New kinds go at the end.
void addOptionalChannels(const RobotDesign& d, InputLayoutBuilder& add) {
    using K = InputKind;

    {
        int ji = 0;
        for (auto& j : d.joints) {
            if (!d.findPart(j.bodyA) || !d.findPart(j.bodyB)) continue;
            if (j.senseLoad)
                add(K::JointLoad, ji, std::string(jointTypeName(j.type)) + std::to_string(j.id) + " load", 0, j.id);
            ++ji;
        }
    }
    {
        int si = 0;
        for (auto& s : d.sensors) {
            if (!d.findPart(s.body)) continue;
            const std::string base = "sensor" + std::to_string(s.id);
            if (s.senseForce) add(K::ContactForce, si, base + " force", 0, s.id);
            if (s.senseSlope) add(K::ContactSlope, si, base + " slope", 0, s.id);
            if (s.senseHeight) add(K::BodyHeight, si, base + " height", 0, s.id);
            if (s.senseAccel) {
                add(K::AccelX, si, base + " accel x", 0, s.id);
                add(K::AccelY, si, base + " accel y", 0, s.id);
            }
            ++si;
        }
    }
    {
        int ri = 0;
        for (auto& s : d.raySensors) {
            if (!d.findPart(s.body)) continue;
            if (s.senseHitType)
                for (int k = 0; k < s.count; ++k) {
                    const std::string base = "ray" + std::to_string(s.id) + "[" + std::to_string(k) + "]";
                    add(K::RayHitObstacle, ri, base + " obstacle", k, s.id);
                    add(K::RayHitFinish, ri, base + " finish", k, s.id);
                }
            ++ri;
        }
    }
    {
        int ci = 0;
        for (auto& s : d.scanners) {
            if (!d.findPart(s.body)) continue;
            for (int k = 0; k < s.count; ++k)
                add(K::ScannerHeight, ci, "scan" + std::to_string(s.id) + "[" + std::to_string(k) + "]", k, s.id);
            ++ci;
        }
    }
    const BrainConfig& b = d.brain;
    for (int k = 0; k < b.clockCount; ++k) {
        add(K::ClockSin, 0, "clock" + std::to_string(k + 1) + " sin", k);
        add(K::ClockCos, 0, "clock" + std::to_string(k + 1) + " cos", k);
    }
    for (int k = 0; k < b.memoryCells; ++k) add(K::Memory, 0, "memory" + std::to_string(k), k);
    if (b.goalCompass) {
        add(K::CompassSin, 0, "goal sin");
        add(K::CompassCos, 0, "goal cos");
        add(K::CompassDist, 0, "goal dist");
    }
    if (b.energyEnabled) add(K::Energy, 0, "energy");
    // Combat channels come after everything older.
    if (b.enemyCompass) {
        add(K::EnemySin, 0, "enemy sin");
        add(K::EnemyCos, 0, "enemy cos");
        add(K::EnemyDist, 0, "enemy dist");
    }
    {
        int ti = 0;
        for (auto& t : d.thrusters) {
            if (!d.findPart(t.body)) continue;
            if (t.mode == DesignThruster::Mode::Gun) add(K::GunAim, ti, "gun" + std::to_string(t.id) + " aim", 0, t.id);
            ++ti;
        }
    }
    {
        int ri = 0;
        for (auto& s : d.raySensors) {
            if (!d.findPart(s.body)) continue;
            if (s.senseEnemy)
                for (int k = 0; k < s.count; ++k)
                    add(K::RayHitEnemy, ri, "ray" + std::to_string(s.id) + "[" + std::to_string(k) + "] enemy", k, s.id);
            ++ri;
        }
    }
}

}  // namespace

std::vector<InputChannel> buildInputLayout(const RobotDesign& d) {
    InputLayoutBuilder add;
    addCoreChannels(d, add);
    addOptionalChannels(d, add);
    return add.channels;
}

std::vector<OutputChannel> buildOutputLayout(const RobotDesign& d) {
    using K = OutputChannel::Kind;
    std::vector<OutputChannel> L;
    // Legacy order first: one per joint (Passive ones have none), one per thruster.
    {
        int ji = 0;
        for (auto& j : d.joints) {
            if (!d.findPart(j.bodyA) || !d.findPart(j.bodyB)) continue;
            if (j.hasOutput())
                L.push_back(
                    {K::JointDrive, ji,
                     std::string(jointTypeName(j.type)) + std::to_string(j.id) + " " + jointControlName(j.control),
                     j.id});
            ++ji;
        }
    }
    {
        int ti = 0;
        for (auto& t : d.thrusters) {
            if (!d.findPart(t.body)) continue;
            L.push_back(
                {K::ThrusterThrottle, ti,
                 (t.mode == DesignThruster::Mode::Gun ? "gun" : "thruster") + std::to_string(t.id) + (t.fires() ? " fire" : " throttle"),
                 t.id});
            ++ti;
        }
    }
    {
        int ti = 0;
        for (auto& t : d.thrusters) {
            if (!d.findPart(t.body)) continue;
            if (t.gimbalRange > 0)
                L.push_back({K::ThrusterGimbal, ti, "thruster" + std::to_string(t.id) + " gimbal", t.id});
            ++ti;
        }
    }
    {
        int si = 0;
        for (auto& s : d.sensors) {
            if (!d.findPart(s.body)) continue;
            if (s.grip != DesignSensor::Grip::None)
                L.push_back({K::Grip, si, "sensor" + std::to_string(s.id) + " grip", s.id});
            ++si;
        }
    }
    for (int k = 0; k < d.brain.memoryCells; ++k) L.push_back({K::Memory, k, "memory" + std::to_string(k)});
    if (d.brain.clockCount > 0 && d.brain.clockEvolve) L.push_back({K::ClockRate, 0, "clock rate"});
    return L;
}

}  // namespace mech
