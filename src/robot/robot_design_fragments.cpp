// RobotDesign edits that move several items at once: copying and pasting groups of parts,
// re-parenting attachments and joints, inserting library presets.
#include "robot/robot_design.h"
#include <cmath>
#include <algorithm>
#include <unordered_map>

namespace mech {

RobotDesign RobotDesign::copyParts(const std::vector<int>& partIds) const {
    RobotDesign f;
    f.clear();
    f.name = "clipboard";
    auto in = [&](int id) { return std::find(partIds.begin(), partIds.end(), id) != partIds.end(); };
    for (auto& p : parts)
        if (in(p.id)) f.parts.push_back(p);
    for (auto& j : joints)
        if (in(j.bodyA) && in(j.bodyB)) f.joints.push_back(j);
    for (auto& t : thrusters)
        if (in(t.body)) f.thrusters.push_back(t);
    for (auto& s : sensors)
        if (in(s.body)) f.sensors.push_back(s);
    for (auto& s : raySensors)
        if (in(s.body)) f.raySensors.push_back(s);
    for (auto& s : scanners)
        if (in(s.body)) f.scanners.push_back(s);
    return f;
}

std::vector<int> RobotDesign::pasteFragment(const RobotDesign& frag, Vec2 offset) {
    std::unordered_map<int, int> idMap;
    std::vector<int> out;
    for (auto p : frag.parts) {
        const int newId = nextPartId++;
        idMap[p.id] = newId;
        p.id = newId;
        p.pos = p.pos + offset;
        if (p.name.size() < 5 || p.name.compare(p.name.size() - 5, 5, "_copy") != 0) p.name += "_copy";
        parts.push_back(p);
        out.push_back(newId);
    }
    auto mapped = [&](int id) {
        auto it = idMap.find(id);
        return it == idMap.end() ? -1 : it->second;
    };
    for (auto j : frag.joints) {
        j.bodyA = mapped(j.bodyA);
        j.bodyB = mapped(j.bodyB);
        if (j.bodyA < 0 || j.bodyB < 0) continue;
        j.id = nextJointId++;
        j.anchor = j.anchor + offset;
        refreshJointLocals(j, findPart(j.bodyA), findPart(j.bodyB));
        joints.push_back(j);
    }
    for (auto t : frag.thrusters) {
        if ((t.body = mapped(t.body)) < 0) continue;
        t.id = nextThrusterId++;
        thrusters.push_back(t);
    }
    for (auto s : frag.sensors) {
        if ((s.body = mapped(s.body)) < 0) continue;
        s.id = nextSensorId++;
        sensors.push_back(s);
    }
    for (auto s : frag.raySensors) {
        if ((s.body = mapped(s.body)) < 0) continue;
        s.id = nextRaySensorId++;
        raySensors.push_back(s);
    }
    for (auto s : frag.scanners) {
        if ((s.body = mapped(s.body)) < 0) continue;
        s.id = nextScannerId++;
        scanners.push_back(s);
    }
    return out;
}

bool RobotDesign::reparentAttachment(AttachKind kind, int id, int newHost) {
    const DesignPart* np = findPart(newHost);
    if (!np) return false;
    // Re-express an attach point (and optionally a direction angle) in the new host's frame.
    auto move = [&](int& body, Vec2& offset) -> double {
        const DesignPart* op = findPart(body);
        if (!op || body == newHost) return 0.0;
        const Vec2 world = op->pos + offset.rotated(op->angle);
        offset = toLocalSpace(world - np->pos, np->angle);
        body = newHost;
        return op->angle - np->angle;  // rotation to apply to host-relative directions
    };
    switch (kind) {
        case AttachKind::Thruster:
            if (auto* t = findThruster(id)) {
                const double d = move(t->body, t->localOffset);
                t->localDirection = t->localDirection.rotated(d);
                return true;
            }
            return false;
        case AttachKind::Sensor:
            if (auto* s = findSensor(id)) {
                move(s->body, s->localOffset);
                return true;
            }
            return false;
        case AttachKind::RaySensor:
            if (auto* s = findRaySensor(id)) {
                const double d = move(s->body, s->localOffset);
                if (!s->worldAligned) s->angle += d;
                return true;
            }
            return false;
        case AttachKind::Scanner:
            if (auto* s = findScanner(id)) {
                move(s->body, s->localOffset);
                return true;
            }
            return false;
    }
    return false;
}

bool RobotDesign::setJointBody(int jointId, bool bodyA, int newBody) {
    DesignJoint* j = findJoint(jointId);
    const DesignPart* np = findPart(newBody);
    if (!j || !np) return false;
    if (newBody == (bodyA ? j->bodyB : j->bodyA)) return false;
    if (bodyA) {
        // The slide axis lives in A's frame: keep it fixed in the world.
        if (const DesignPart* oa = findPart(j->bodyA)) j->axisAngle += oa->angle - np->angle;
        j->bodyA = newBody;
    } else {
        j->bodyB = newBody;
    }
    refreshJointLocals(*j, findPart(j->bodyA), findPart(j->bodyB));
    return true;
}

bool RobotDesign::swapJointBodies(int jointId) {
    DesignJoint* j = findJoint(jointId);
    if (!j) return false;
    const DesignPart* a = findPart(j->bodyA);
    const DesignPart* b = findPart(j->bodyB);
    if (!a || !b) return false;
    j->axisAngle += a->angle - b->angle;  // axis into the new A's (old B's) frame
    std::swap(j->bodyA, j->bodyB);
    // Hinge angle is measured B - A, so the limits flip sign.
    const double lo = j->lowerAngle, hi = j->upperAngle;
    j->lowerAngle = -hi;
    j->upperAngle = -lo;
    // Piston/wheel translation is measured B relative to A along the axis: flips too.
    const double tlo = j->lowerTranslation, thi = j->upperTranslation;
    j->lowerTranslation = -thi;
    j->upperTranslation = -tlo;
    refreshJointLocals(*j, findPart(j->bodyA), findPart(j->bodyB));
    return true;
}

// ---------------------------------------------------------------------------
// Library presets: a few parts with their joints, attached to a host part. Each returns the id of
// the preset's first part. Host values are passed by value: adding parts may move the part list.
// ---------------------------------------------------------------------------

namespace {

DesignJoint* addHinge(RobotDesign& d, int a, int b, Vec2 anchor) {
    return d.findJoint(d.addJoint(a, b, anchor));
}

int addTailPreset(RobotDesign& d, int hostId, Vec2 hostPos, Vec2 at) {
    // Two-segment tail: a light boom and a heavy tip on spring hinges.
    Vec2 dir = (at - hostPos).length() > 1e-6 ? (at - hostPos).normalized() : Vec2(-1, 0);
    const double ang = std::atan2(dir.y, dir.x);
    int boom = d.addCapsule(at + dir * 0.35, 0.7, 0.12, 0.3);
    int tip = d.addCircle(at + dir * 0.8, 0.14, 1.2);
    if (auto* p = d.findPart(boom)) {
        p->angle = ang;
        p->name = "TailBoom";
    }
    if (auto* p = d.findPart(tip)) p->name = "TailWeight";
    if (auto* j = addHinge(d, hostId, boom, at)) {
        j->control = DesignJoint::Control::Servo;
        j->limitEnabled = true;
        j->lowerAngle = -1.0;
        j->upperAngle = 1.0;
    }
    if (auto* j = addHinge(d, boom, tip, at + dir * 0.7)) {
        j->control = DesignJoint::Control::Spring;
        j->motorEnabled = false;
        j->springHz = 3.0;
    }
    return boom;
}

int addWheelPairPreset(RobotDesign& d, int hostId, Vec2 hostPos, Vec2 hostHalf) {
    const double r = 0.22;
    const Vec2 below(0, -(hostHalf.y + r * 0.8));
    int w1 = d.addCircle(hostPos + below + Vec2(-hostHalf.x * 0.7, 0), r, 0.5);
    int w2 = d.addCircle(hostPos + below + Vec2(hostHalf.x * 0.7, 0), r, 0.5);
    for (int w : {w1, w2}) {
        auto* p = d.findPart(w);
        if (!p) continue;
        p->name = "Wheel" + std::to_string(w);
        p->material = PartMaterial::Rubber;
        double density = 0;
        partMaterialValues(p->material, p->friction, p->restitution, density);
        const Vec2 c = p->pos;
        if (auto* j = addHinge(d, hostId, w, c)) {
            j->type = DesignJoint::Type::Wheel;
            j->axisAngle = M_PI / 2;  // suspension travels vertically
            j->lowerTranslation = -0.1;
            j->upperTranslation = 0.1;
            j->springHz = 5.0;
            j->springDamping = 0.7;
            j->maxForce = 20.0;
            j->maxMotorSpeed = 15.0;
        }
    }
    return w1;
}

int addPistonLegPreset(RobotDesign& d, int hostId, Vec2 at) {
    int leg = d.addBox(at + Vec2(0, -0.35), 0.12, 0.6, 0.5);
    int foot = d.addCapsule(at + Vec2(0, -0.7), 0.35, 0.1, 0.3);
    if (auto* p = d.findPart(leg)) p->name = "PistonLeg";
    if (auto* p = d.findPart(foot)) {
        p->name = "Foot";
        p->material = PartMaterial::Rubber;
        p->friction = 1.2;
        p->restitution = 0.6;
    }
    if (auto* j = addHinge(d, hostId, leg, at)) {
        j->control = DesignJoint::Control::Servo;
        j->limitEnabled = true;
        j->lowerAngle = -0.8;
        j->upperAngle = 0.8;
    }
    if (auto* j = addHinge(d, leg, foot, at + Vec2(0, -0.65))) {
        j->type = DesignJoint::Type::Piston;
        j->axisAngle = M_PI / 2;
        j->lowerTranslation = -0.15;
        j->upperTranslation = 0.15;
        j->limitEnabled = true;
        j->maxForce = 80.0;
        j->maxMotorSpeed = 3.0;
    }
    return leg;
}

int addSpringFootPreset(RobotDesign& d, int hostId, Vec2 at) {
    int foot = d.addCapsule(at + Vec2(0, -0.08), 0.4, 0.12, 0.3);
    if (auto* p = d.findPart(foot)) {
        p->name = "SpringFoot";
        p->material = PartMaterial::Rubber;
        p->friction = 1.2;
        p->restitution = 0.6;
    }
    if (auto* j = addHinge(d, hostId, foot, at)) {
        j->control = DesignJoint::Control::Spring;
        j->motorEnabled = false;
        j->springHz = 4.0;
        j->springDamping = 0.5;
        j->limitEnabled = true;
        j->lowerAngle = -0.6;
        j->upperAngle = 0.6;
    }
    d.addSensor(foot, Vec2(0, -0.05), 0.1);
    return foot;
}

}  // namespace

int RobotDesign::insertPreset(Preset preset, int hostId, Vec2 at) {
    const DesignPart* host = findPart(hostId);
    if (!host) return -1;
    const Vec2 hostPos = host->pos, hostHalf = host->halfExtents();
    switch (preset) {
        case Preset::Tail: return addTailPreset(*this, hostId, hostPos, at);
        case Preset::WheelPair: return addWheelPairPreset(*this, hostId, hostPos, hostHalf);
        case Preset::PistonLeg: return addPistonLegPreset(*this, hostId, at);
        case Preset::SpringFoot: return addSpringFootPreset(*this, hostId, at);
    }
    return -1;
}

}  // namespace mech
