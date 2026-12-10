// RobotDesign: the editable blueprint. Adding, removing, finding and picking items.
// Other parts of the class: robot_design_parts.cpp (part geometry), robot_design_fragments.cpp
// (copy/paste, re-parenting, presets), robot_design_controllers.cpp (subsystems, test drive setup),
// robot_design_json.cpp (files).
#include "robot/robot_design.h"
#include "robot/input_layout.h"
#include <cmath>
#include <algorithm>

namespace mech {

void RobotDesign::clear() {
    parts.clear();
    joints.clear();
    thrusters.clear();
    sensors.clear();
    raySensors.clear();
    scanners.clear();
    brain = BrainConfig{};
    mainSub = makeMainSubsystem();
    subsystems.clear();
    nextSubsystemId = 1;
    testKeys.clear();
    testDefaults.clear();
    nextScannerId = 0;
    nextPartId = 0;
    nextJointId = 0;
    nextThrusterId = 0;
    nextSensorId = 0;
    nextRaySensorId = 0;
}

// Default walker: chest + two two-segment legs (matches examples/example_robot.json).
void RobotDesign::buildDefault() {
    clear();
    name = "DefaultWalker";
    gravity = Vec2(0, -9.81);

    auto box = [this](const char* partName, Vec2 pos, double w, double h, double mass) {
        int id = addBox(pos, w, h, mass);
        if (auto* p = findPart(id)) p->name = partName;
        return id;
    };
    int chest = box("Chest", Vec2(-0.0104327, 1.42421), 0.6, 0.4, 1.0);
    int lLeg = box("LeftLeg", Vec2(-0.260433, 1.02421), 0.15, 0.5, 0.5);
    int rLeg = box("RightLeg", Vec2(0.232141, 1.01392), 0.15, 0.5, 0.5);
    int lShin = box("LeftShin", Vec2(-0.265532, 0.491288), 0.15, 0.5, 1.0);
    int rShin = box("RightShin", Vec2(0.220301, 0.442385), 0.15, 0.5, 1.0);

    auto hinge = [this](int a, int b, Vec2 anchor, double maxSpeed) {
        int id = addJoint(a, b, anchor);
        if (auto* j = findJoint(id)) {
            j->maxForce = 60.0;
            j->maxMotorSpeed = maxSpeed;
        }
    };
    hinge(chest, lLeg, Vec2(-0.260433, 1.27421), 12.0);  // hips
    hinge(chest, rLeg, Vec2(0.232141, 1.26392), 12.0);
    hinge(rShin, rLeg, Vec2(0.238348, 0.799221), 8.0);  // knees
    hinge(lShin, lLeg, Vec2(-0.26102, 0.784621), 8.0);
}

int RobotDesign::addBox(Vec2 pos, double w, double h, double mass) {
    DesignPart p;
    p.id = nextPartId++;
    p.shape = DesignPart::Box;
    p.width = w;
    p.height = h;
    p.mass = mass;
    p.pos = pos;
    p.name = "Box" + std::to_string(p.id);
    parts.push_back(p);
    return p.id;
}
int RobotDesign::addCircle(Vec2 pos, double r, double mass) {
    DesignPart p;
    p.id = nextPartId++;
    p.shape = DesignPart::Circle;
    p.radius = r;
    p.mass = mass;
    p.pos = pos;
    p.name = "Circle" + std::to_string(p.id);
    parts.push_back(p);
    return p.id;
}
int RobotDesign::addCapsule(Vec2 pos, double len, double diameter, double mass) {
    DesignPart p;
    p.id = nextPartId++;
    p.shape = DesignPart::Capsule;
    p.width = std::max(len, diameter);
    p.height = diameter;
    p.mass = mass;
    p.pos = pos;
    p.name = "Capsule" + std::to_string(p.id);
    parts.push_back(p);
    return p.id;
}
int RobotDesign::addPolygon(Vec2 pos, int sides, double size, double mass) {
    DesignPart p;
    p.id = nextPartId++;
    p.shape = DesignPart::Polygon;
    p.width = size;
    p.height = size;
    p.makeRegularPolygon(sides);
    p.mass = mass;
    p.pos = pos;
    p.name = "Poly" + std::to_string(p.id);
    parts.push_back(p);
    return p.id;
}
int RobotDesign::duplicatePart(const DesignPart& src, Vec2 pos) {
    DesignPart p = src;
    p.id = nextPartId++;
    p.pos = pos;
    p.name = src.name + "_copy";
    parts.push_back(p);
    return p.id;
}

bool RobotDesign::removePart(int id) {
    auto it = std::find_if(parts.begin(), parts.end(), [id](auto& p) { return p.id == id; });
    if (it == parts.end()) return false;
    parts.erase(it);
    // also remove joints/thrusters/sensors attached to this part
    joints.erase(std::remove_if(joints.begin(), joints.end(), [id](auto& j) { return j.bodyA == id || j.bodyB == id; }),
                 joints.end());
    thrusters.erase(std::remove_if(thrusters.begin(), thrusters.end(), [id](auto& t) { return t.body == id; }),
                    thrusters.end());
    sensors.erase(std::remove_if(sensors.begin(), sensors.end(), [id](auto& s) { return s.body == id; }),
                  sensors.end());
    raySensors.erase(std::remove_if(raySensors.begin(), raySensors.end(), [id](auto& s) { return s.body == id; }),
                     raySensors.end());
    scanners.erase(std::remove_if(scanners.begin(), scanners.end(), [id](auto& s) { return s.body == id; }),
                   scanners.end());
    return true;
}
DesignPart* RobotDesign::findPart(int id) {
    for (auto& p : parts)
        if (p.id == id) return &p;
    return nullptr;
}
const DesignPart* RobotDesign::findPart(int id) const {
    for (auto& p : parts)
        if (p.id == id) return &p;
    return nullptr;
}

int RobotDesign::addJoint(int bodyA, int bodyB, Vec2 anchor) {
    if (bodyA == bodyB) return -1;
    if (!findPart(bodyA) || !findPart(bodyB)) return -1;
    DesignJoint j;
    j.id = nextJointId++;
    j.bodyA = bodyA;
    j.bodyB = bodyB;
    j.anchor = anchor;
    recomputeLocalAnchors(j);
    joints.push_back(j);
    return j.id;
}
bool RobotDesign::removeJoint(int id) {
    auto it = std::find_if(joints.begin(), joints.end(), [id](auto& j) { return j.id == id; });
    if (it == joints.end()) return false;
    joints.erase(it);
    return true;
}
DesignJoint* RobotDesign::findJoint(int id) {
    for (auto& j : joints)
        if (j.id == id) return &j;
    return nullptr;
}
const DesignJoint* RobotDesign::findJoint(int id) const {
    for (auto& j : joints)
        if (j.id == id) return &j;
    return nullptr;
}
void RobotDesign::recomputeLocalAnchors(DesignJoint& j) {
    auto* a = findPart(j.bodyA);
    auto* b = findPart(j.bodyB);
    if (!a || !b) return;
    j.localAnchorA = toLocalSpace(j.anchor - a->pos, a->angle);
    j.localAnchorB = toLocalSpace(j.anchor - b->pos, b->angle);
    j.hasLocalAnchors = true;
}

int RobotDesign::addThruster(int bodyId, Vec2 localOffset, Vec2 localDir) {
    if (!findPart(bodyId)) return -1;
    DesignThruster t;
    t.id = nextThrusterId++;
    t.body = bodyId;
    t.localOffset = localOffset;
    t.localDirection = localDir.normalized();
    thrusters.push_back(t);
    return t.id;
}
bool RobotDesign::removeThruster(int id) {
    auto it = std::find_if(thrusters.begin(), thrusters.end(), [id](auto& t) { return t.id == id; });
    if (it == thrusters.end()) return false;
    thrusters.erase(it);
    return true;
}
DesignThruster* RobotDesign::findThruster(int id) {
    for (auto& t : thrusters)
        if (t.id == id) return &t;
    return nullptr;
}
const DesignThruster* RobotDesign::findThruster(int id) const {
    for (auto& t : thrusters)
        if (t.id == id) return &t;
    return nullptr;
}

int RobotDesign::addSensor(int bodyId, Vec2 localOffset, double radius) {
    if (!findPart(bodyId)) return -1;
    DesignSensor s;
    s.id = nextSensorId++;
    s.body = bodyId;
    s.localOffset = localOffset;
    s.radius = radius;
    sensors.push_back(s);
    return s.id;
}
bool RobotDesign::removeSensor(int id) {
    auto it = std::find_if(sensors.begin(), sensors.end(), [id](auto& s) { return s.id == id; });
    if (it == sensors.end()) return false;
    sensors.erase(it);
    return true;
}
DesignSensor* RobotDesign::findSensor(int id) {
    for (auto& s : sensors)
        if (s.id == id) return &s;
    return nullptr;
}
const DesignSensor* RobotDesign::findSensor(int id) const {
    for (auto& s : sensors)
        if (s.id == id) return &s;
    return nullptr;
}

bool RobotDesign::bounds(Vec2& mn, Vec2& mx) const {
    if (parts.empty()) return false;
    mn = Vec2(1e300, 1e300);
    mx = Vec2(-1e300, -1e300);
    for (const auto& p : parts) {
        const Vec2 he = p.halfExtents();
        mn.x = std::min(mn.x, p.pos.x - he.x);
        mn.y = std::min(mn.y, p.pos.y - he.y);
        mx.x = std::max(mx.x, p.pos.x + he.x);
        mx.y = std::max(mx.y, p.pos.y + he.y);
    }
    return true;
}

int RobotDesign::inputCountNeeded() const {
    return (int)buildInputLayout(*this).size();
}
int RobotDesign::outputCountNeeded() const {
    return (int)buildOutputLayout(*this).size();
}

int RobotDesign::pickPart(Vec2 wp, double tol) const {
    // return id of topmost part containing point (with tolerance)
    // check in reverse (last drawn on top)
    for (int i = (int)parts.size() - 1; i >= 0; --i) {
        const auto& p = parts[i];
        if (p.contains(wp)) return p.id;
        // also allow tolerance
        double dx = p.pos.x - wp.x;
        double dy = p.pos.y - wp.y;
        double dist = std::sqrt(dx * dx + dy * dy);
        double rad = p.shape == DesignPart::Circle ? p.radius : p.boundRadius() * 0.85;
        if (dist < rad + tol) {
            // still inside tolerance? treat as hit for small parts
            // but prefer exact contain above; tolerance helps small clicks
        }
    }
    // second pass tolerance-based for small parts missed by exact
    for (int i = (int)parts.size() - 1; i >= 0; --i) {
        const auto& p = parts[i];
        double dx = p.pos.x - wp.x;
        double dy = p.pos.y - wp.y;
        double dist = std::sqrt(dx * dx + dy * dy);
        double rad = p.shape == DesignPart::Circle ? p.radius : p.boundRadius() * 0.85;
        if (dist < rad + tol * 0.5) return p.id;
    }
    return -1;
}
int RobotDesign::pickJoint(Vec2 wp, double radius) const {
    for (auto& j : joints) {
        double dx = j.anchor.x - wp.x;
        double dy = j.anchor.y - wp.y;
        if (std::sqrt(dx * dx + dy * dy) < radius) return j.id;
    }
    return -1;
}
int RobotDesign::pickThruster(Vec2 wp, double radius) const {
    for (auto& t : thrusters) {
        auto* part = findPart(t.body);
        if (!part) continue;
        // world position of thruster = body pos + rotated localOffset
        double c = std::cos(part->angle), s = std::sin(part->angle);
        Vec2 wOff(t.localOffset.x * c - t.localOffset.y * s, t.localOffset.x * s + t.localOffset.y * c);
        Vec2 wPos = part->pos + wOff;
        double dx = wPos.x - wp.x, dy = wPos.y - wp.y;
        if (std::sqrt(dx * dx + dy * dy) < radius) return t.id;
    }
    return -1;
}
int RobotDesign::addRaySensor(int bodyId, Vec2 localOffset) {
    if (!findPart(bodyId)) return -1;
    DesignRaySensor s;
    s.id = nextRaySensorId++;
    s.body = bodyId;
    s.localOffset = localOffset;
    raySensors.push_back(s);
    return s.id;
}
bool RobotDesign::removeRaySensor(int id) {
    auto it = std::find_if(raySensors.begin(), raySensors.end(), [id](auto& s) { return s.id == id; });
    if (it == raySensors.end()) return false;
    raySensors.erase(it);
    return true;
}
DesignRaySensor* RobotDesign::findRaySensor(int id) {
    for (auto& s : raySensors)
        if (s.id == id) return &s;
    return nullptr;
}
const DesignRaySensor* RobotDesign::findRaySensor(int id) const {
    for (auto& s : raySensors)
        if (s.id == id) return &s;
    return nullptr;
}
int RobotDesign::pickRaySensor(Vec2 wp, double radius) const {
    for (auto& s : raySensors) {
        auto* part = findPart(s.body);
        if (!part) continue;
        Vec2 wPos = part->pos + s.localOffset.rotated(part->angle);
        if ((wPos - wp).length() < radius) return s.id;
    }
    return -1;
}

int RobotDesign::addScanner(int bodyId, Vec2 localOffset) {
    if (!findPart(bodyId)) return -1;
    DesignScanner s;
    s.id = nextScannerId++;
    s.body = bodyId;
    s.localOffset = localOffset;
    scanners.push_back(s);
    return s.id;
}
bool RobotDesign::removeScanner(int id) {
    auto it = std::find_if(scanners.begin(), scanners.end(), [id](auto& s) { return s.id == id; });
    if (it == scanners.end()) return false;
    scanners.erase(it);
    return true;
}
DesignScanner* RobotDesign::findScanner(int id) {
    for (auto& s : scanners)
        if (s.id == id) return &s;
    return nullptr;
}
const DesignScanner* RobotDesign::findScanner(int id) const {
    for (auto& s : scanners)
        if (s.id == id) return &s;
    return nullptr;
}
int RobotDesign::pickScanner(Vec2 wp, double radius) const {
    for (auto& s : scanners) {
        auto* part = findPart(s.body);
        if (!part) continue;
        Vec2 wPos = part->pos + s.localOffset.rotated(part->angle);
        if ((wPos - wp).length() < radius) return s.id;
    }
    return -1;
}

int RobotDesign::pickSensor(Vec2 wp, double radius) const {
    for (auto& s : sensors) {
        auto* part = findPart(s.body);
        if (!part) continue;
        double c = std::cos(part->angle), s2 = std::sin(part->angle);
        Vec2 wOff(s.localOffset.x * c - s.localOffset.y * s2, s.localOffset.x * s2 + s.localOffset.y * c);
        Vec2 wPos = part->pos + wOff;
        double dx = wPos.x - wp.x, dy = wPos.y - wp.y;
        if (std::sqrt(dx * dx + dy * dy) < radius + s.radius) return s.id;
    }
    return -1;
}

}  // namespace mech
