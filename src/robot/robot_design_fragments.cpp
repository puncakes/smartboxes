// RobotDesign edits that move several items at once: copying and pasting groups of parts,
// attaching catalog fragments to a host part, re-parenting attachments and joints.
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
    const std::vector<int> out = attachFragment(frag, -1, -1, offset);
    for (int id : out)
        if (DesignPart* p = findPart(id))
            if (p->name.size() < 5 || p->name.compare(p->name.size() - 5, 5, "_copy") != 0) p->name += "_copy";
    return out;
}

std::vector<int> RobotDesign::attachFragment(const RobotDesign& frag, int fragHostId, int hostId, Vec2 offset,
                                             Vec2 pivot, double turn) {
    // By value: adding parts may move the part list.
    const DesignPart* fh = frag.findPart(fragHostId);
    const DesignPart* host = findPart(hostId);
    const bool hosted = fh != nullptr;
    if (hosted && !host) return {};
    const Vec2 fhPos = hosted ? fh->pos : Vec2(0, 0), hostPos = hosted ? host->pos : Vec2(0, 0);
    const double fhAngle = hosted ? fh->angle : 0.0, hostAngle = hosted ? host->angle : 0.0;
    // A direction fixed to the fragment's host, expressed in the real host's frame.
    const double hostTurn = fhAngle + turn - hostAngle;
    const auto place = [&](Vec2 p) { return turn == 0.0 ? p + offset : pivot + (p - pivot).rotated(turn) + offset; };
    // An attach point on the fragment's host -> the same world point, local to the real host.
    const auto onHost = [&](Vec2 local) { return toLocalSpace(place(fhPos + local.rotated(fhAngle)) - hostPos, hostAngle); };

    std::unordered_map<int, int> idMap;
    std::vector<int> out;
    for (auto p : frag.parts) {
        if (hosted && p.id == fragHostId) {
            idMap[p.id] = hostId;
            continue;
        }
        const int newId = nextPartId++;
        idMap[p.id] = newId;
        p.id = newId;
        p.pos = place(p.pos);
        p.angle += turn;
        parts.push_back(p);
        out.push_back(newId);
    }
    auto mapped = [&](int id) {
        auto it = idMap.find(id);
        return it == idMap.end() ? -1 : it->second;
    };
    for (auto j : frag.joints) {
        const bool aIsHost = hosted && j.bodyA == fragHostId;
        j.bodyA = mapped(j.bodyA);
        j.bodyB = mapped(j.bodyB);
        if (j.bodyA < 0 || j.bodyB < 0 || j.bodyA == j.bodyB) continue;
        j.id = nextJointId++;
        j.anchor = place(j.anchor);
        // The slide axis lives in A's frame: a fragment part turned with it, the host did not.
        if (aIsHost) j.axisAngle += hostTurn;
        refreshJointLocals(j, findPart(j.bodyA), findPart(j.bodyB));
        joints.push_back(j);
    }
    for (auto t : frag.thrusters) {
        if (hosted && t.body == fragHostId) {
            t.localOffset = onHost(t.localOffset);
            t.localDirection = t.localDirection.rotated(hostTurn);
        }
        if ((t.body = mapped(t.body)) < 0) continue;
        t.id = nextThrusterId++;
        thrusters.push_back(t);
    }
    for (auto s : frag.sensors) {
        if (hosted && s.body == fragHostId) s.localOffset = onHost(s.localOffset);
        if ((s.body = mapped(s.body)) < 0) continue;
        s.id = nextSensorId++;
        sensors.push_back(s);
    }
    for (auto s : frag.raySensors) {
        if (s.worldAligned)
            s.angle += turn;
        else if (hosted && s.body == fragHostId)
            s.angle += hostTurn;
        if (hosted && s.body == fragHostId) s.localOffset = onHost(s.localOffset);
        if ((s.body = mapped(s.body)) < 0) continue;
        s.id = nextRaySensorId++;
        raySensors.push_back(s);
    }
    for (auto s : frag.scanners) {
        if (hosted && s.body == fragHostId) s.localOffset = onHost(s.localOffset);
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

}  // namespace mech
