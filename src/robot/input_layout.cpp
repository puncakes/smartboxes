#include "robot/input_layout.h"
#include "editor/robot_design.h"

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
    return c;
}

std::vector<InputChannel> buildInputLayout(const RobotDesign& d) {
    using K = InputChannel::Kind;
    std::vector<InputChannel> L;
    auto add = [&](K k, int i, std::string name, int sub = 0) { L.push_back({k, i, sub, std::move(name)}); };

    // Joints (design order, valid only)
    {
        int ji = 0;
        for (auto& j : d.joints) {
            if (!d.findPart(j.bodyA) || !d.findPart(j.bodyB)) continue;
            std::string base = "hinge" + std::to_string(j.id);
            add(K::JointAngle, ji, base + " angle");
            add(K::JointSpeed, ji, base + " speed");
            ++ji;
        }
    }

    // Body pose relative to the chest (parts[0]); the chest itself only gets sin/cos.
    for (int i = 1; i < (int)d.parts.size(); ++i) {
        std::string n = partLabel(d.parts[i]);
        add(K::BodyRelPosX, i, n + " rel x");
        add(K::BodyRelPosY, i, n + " rel y");
        add(K::BodyRelAngle, i, n + " rel angle");
    }
    if (!d.parts.empty()) {
        add(K::ChestSin, 0, "chest sin");
        add(K::ChestCos, 0, "chest cos");
    }

    // Velocities (all bodies, chest frame)
    for (int i = 0; i < (int)d.parts.size(); ++i) {
        std::string n = partLabel(d.parts[i]);
        add(K::BodyVelX, i, n + " vel x");
        add(K::BodyVelY, i, n + " vel y");
        add(K::BodyAngVel, i, n + " ang vel");
    }

    {
        int ti = 0;
        for (auto& t : d.thrusters) {
            if (!d.findPart(t.body)) continue;
            add(K::ThrusterForce, ti++, "thruster" + std::to_string(t.id) + " force");
        }
    }
    {
        int si = 0;
        for (auto& s : d.sensors) {
            if (!d.findPart(s.body)) continue;
            add(K::Contact, si++, "sensor" + std::to_string(s.id) + " contact");
        }
    }

    {
        int ri = 0;
        for (auto& s : d.raySensors) {
            if (!d.findPart(s.body)) continue;
            for (int k = 0; k < s.count; ++k)
                add(K::RayProximity, ri, "ray" + std::to_string(s.id) + "[" + std::to_string(k) + "]", k);
            ++ri;
        }
    }

    if (!d.parts.empty()) add(K::GroundHeight, 0, "chest height");
    return L;
}

} // namespace mech
