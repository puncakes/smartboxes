#include "editor/robot_design.h"
#include "robot/input_layout.h"
#include "physics.h"
#include "util/mini_json.h"
#include <functional>
#include <fstream>
#include <sstream>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <filesystem>
#include <unordered_map>

namespace mech {

const char* partMaterialName(PartMaterial m) {
    switch (m) {
        case PartMaterial::Rubber: return "Rubber";
        case PartMaterial::Metal:  return "Metal";
        case PartMaterial::Wood:   return "Wood";
        case PartMaterial::Ice:    return "Ice";
        default: return "Custom";
    }
}
PartMaterial partMaterialFromName(const std::string& s) {
    for (int i = 0; i < kPartMaterialCount; ++i)
        if (s == partMaterialName((PartMaterial)i)) return (PartMaterial)i;
    return PartMaterial::Custom;
}
bool partMaterialValues(PartMaterial m, double& f, double& r, double& d) {
    switch (m) {
        case PartMaterial::Rubber: f = 1.2;  r = 0.6;  d = 1.2; return true;
        case PartMaterial::Metal:  f = 0.4;  r = 0.05; d = 8.0; return true;
        case PartMaterial::Wood:   f = 0.6;  r = 0.15; d = 0.7; return true;
        case PartMaterial::Ice:    f = 0.03; r = 0.05; d = 0.9; return true;
        default: return false;
    }
}
const char* jointTypeName(DesignJoint::Type t) {
    switch (t) { case DesignJoint::Type::Piston: return "Piston"; case DesignJoint::Type::Wheel: return "Wheel"; default: return "Hinge"; }
}
const char* jointControlName(DesignJoint::Control c) {
    switch (c) {
        case DesignJoint::Control::Servo: return "Servo";
        case DesignJoint::Control::Spring: return "Spring";
        case DesignJoint::Control::Passive: return "Passive";
        default: return "Speed";
    }
}

static bool pointInConvex(const std::vector<Vec2>& v, Vec2 p) {
    if (v.size() < 3) return false;
    // Works for either winding: all cross products share a sign.
    int sign = 0;
    for (size_t i = 0; i < v.size(); ++i) {
        Vec2 a = v[i], b = v[(i + 1) % v.size()];
        double c = Vec2::cross(b - a, p - a);
        if (std::fabs(c) < 1e-9) continue;
        int sg = c > 0 ? 1 : -1;
        if (sign == 0) sign = sg; else if (sg != sign) return false;
    }
    return true;
}

bool DesignPart::contains(Vec2 wp) const {
    Vec2 local = (wp - pos).unrotated(angle);
    switch (shape) {
    case Box:
        return std::fabs(local.x) <= width * 0.5 + 1e-5 && std::fabs(local.y) <= height * 0.5 + 1e-5;
    case Circle:
        return local.length() <= radius + 1e-5;
    case Capsule: {
        const double r = height * 0.5, h = std::max(0.0, width * 0.5 - r);
        const double cx = std::clamp(local.x, -h, h);
        return (local - Vec2(cx, 0)).length() <= r + 1e-5;
    }
    case Polygon:
        return pointInConvex(verts, local);
    }
    return false;
}

double DesignPart::area() const {
    switch (shape) {
    case Box: return width * height;
    case Circle: return M_PI * radius * radius;
    case Capsule: {
        const double r = height * 0.5, len = std::max(0.0, width - height);
        return M_PI * r * r + len * height;
    }
    case Polygon: {
        double a = 0;
        for (size_t i = 0; i < verts.size(); ++i) a += Vec2::cross(verts[i], verts[(i + 1) % verts.size()]);
        return std::fabs(a) * 0.5;
    }
    }
    return 0.0;
}

double DesignPart::boundRadius() const {
    switch (shape) {
    case Circle: return radius;
    case Box: return 0.5 * std::sqrt(width * width + height * height);
    case Capsule: return width * 0.5;
    case Polygon: {
        double r = 0;
        for (auto& v : verts) r = std::max(r, v.length());
        return r;
    }
    }
    return 0.0;
}

Vec2 DesignPart::halfExtents() const {
    const double c = std::fabs(std::cos(angle)), s = std::fabs(std::sin(angle));
    switch (shape) {
    case Circle: return Vec2(radius, radius);
    case Box: return Vec2(c * width * 0.5 + s * height * 0.5, s * width * 0.5 + c * height * 0.5);
    case Capsule: {
        const double r = height * 0.5, h = std::max(0.0, width * 0.5 - r);
        return Vec2(c * h + r, s * h + r);
    }
    case Polygon: {
        Vec2 e(0, 0);
        for (auto& v : verts) {
            Vec2 w = v.rotated(angle);
            e.x = std::max(e.x, std::fabs(w.x)); e.y = std::max(e.y, std::fabs(w.y));
        }
        return e;
    }
    }
    return Vec2(0, 0);
}

void DesignPart::normalizePolygon() {
    if (shape != Polygon) return;
    // Andrew's monotone chain.
    std::vector<Vec2> pts = verts;
    std::sort(pts.begin(), pts.end(), [](Vec2 a, Vec2 b){ return a.x < b.x || (a.x == b.x && a.y < b.y); });
    pts.erase(std::unique(pts.begin(), pts.end(), [](Vec2 a, Vec2 b){ return (a - b).length() < 1e-4; }), pts.end());
    std::vector<Vec2> hull;
    if (pts.size() >= 3) {
        hull.resize(pts.size() * 2);
        size_t k = 0;
        for (size_t i = 0; i < pts.size(); ++i) {
            while (k >= 2 && Vec2::cross(hull[k-1] - hull[k-2], pts[i] - hull[k-2]) <= 1e-9) --k;
            hull[k++] = pts[i];
        }
        for (size_t i = pts.size() - 1, t = k + 1; i > 0; --i) {
            while (k >= t && Vec2::cross(hull[k-1] - hull[k-2], pts[i-1] - hull[k-2]) <= 1e-9) --k;
            hull[k++] = pts[i-1];
        }
        hull.resize(k - 1);
    }
    if (hull.size() < 3) { makeRegularPolygon(std::max(3, (int)verts.size())); return; }
    while (hull.size() > 8) {
        // Drop the vertex whose removal loses the least area.
        size_t best = 0; double bestA = 1e300;
        for (size_t i = 0; i < hull.size(); ++i) {
            const Vec2 a = hull[(i + hull.size() - 1) % hull.size()], b = hull[i], c = hull[(i + 1) % hull.size()];
            const double area = std::fabs(Vec2::cross(b - a, c - a));
            if (area < bestA) { bestA = area; best = i; }
        }
        hull.erase(hull.begin() + best);
    }
    verts = hull;
    double mx = 0, my = 0;
    for (auto& v : verts) { mx = std::max(mx, std::fabs(v.x)); my = std::max(my, std::fabs(v.y)); }
    width = std::max(0.05, 2 * mx);
    height = std::max(0.05, 2 * my);
}

void DesignPart::makeRegularPolygon(int sides) {
    sides = std::clamp(sides, 3, 8);
    verts.clear();
    for (int i = 0; i < sides; ++i) {
        const double a = M_PI / 2 + 2.0 * M_PI * i / sides; // point up, counter-clockwise
        verts.push_back(Vec2(std::cos(a) * width * 0.5, std::sin(a) * height * 0.5));
    }
}

// ------------------------------------------------

void RobotDesign::clear() {
    parts.clear();
    joints.clear();
    thrusters.clear();
    sensors.clear();
    raySensors.clear();
    scanners.clear();
    brain = BrainConfig{};
    nextScannerId = 0;
    nextPartId = 0;
    nextJointId = 0;
    nextThrusterId = 0;
    nextSensorId = 0;
    nextRaySensorId = 0;
}

// Default walker: chest + two two-segment legs (matches example_robot.json).
void RobotDesign::buildDefault() {
    clear();
    name = "DefaultWalker";
    gravity = Vec2(0, -9.81);

    auto box = [this](const char* partName, Vec2 pos, double w, double h, double mass) {
        int id = addBox(pos, w, h, mass);
        if (auto* p = findPart(id)) p->name = partName;
        return id;
    };
    int chest     = box("Chest",     Vec2(-0.0104327, 1.42421),  0.6,  0.4, 1.0);
    int lLeg      = box("LeftLeg",   Vec2(-0.260433,  1.02421),  0.15, 0.5, 0.5);
    int rLeg      = box("RightLeg",  Vec2( 0.232141,  1.01392),  0.15, 0.5, 0.5);
    int lShin     = box("LeftShin",  Vec2(-0.265532,  0.491288), 0.15, 0.5, 1.0);
    int rShin     = box("RightShin", Vec2( 0.220301,  0.442385), 0.15, 0.5, 1.0);

    auto hinge = [this](int a, int b, Vec2 anchor, double maxSpeed) {
        int id = addJoint(a, b, anchor);
        if (auto* j = findJoint(id)) { j->maxForce = 60.0; j->maxMotorSpeed = maxSpeed; }
    };
    hinge(chest, lLeg,  Vec2(-0.260433, 1.27421),  12.0); // hips
    hinge(chest, rLeg,  Vec2( 0.232141, 1.26392),  12.0);
    hinge(rShin, rLeg,  Vec2( 0.238348, 0.799221),  8.0); // knees
    hinge(lShin, lLeg,  Vec2(-0.26102,  0.784621),  8.0);
}

int RobotDesign::addBox(Vec2 pos, double w, double h, double mass) {
    DesignPart p;
    p.id = nextPartId++;
    p.shape = DesignPart::Box;
    p.width = w; p.height = h;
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
    p.width = std::max(len, diameter); p.height = diameter;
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
    p.width = size; p.height = size;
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
    auto it = std::find_if(parts.begin(), parts.end(), [id](auto& p){ return p.id==id; });
    if (it == parts.end()) return false;
    parts.erase(it);
    // also remove joints/thrusters/sensors attached to this part
    joints.erase(std::remove_if(joints.begin(), joints.end(), [id](auto& j){ return j.bodyA==id || j.bodyB==id; }), joints.end());
    thrusters.erase(std::remove_if(thrusters.begin(), thrusters.end(), [id](auto& t){ return t.body==id; }), thrusters.end());
    sensors.erase(std::remove_if(sensors.begin(), sensors.end(), [id](auto& s){ return s.body==id; }), sensors.end());
    raySensors.erase(std::remove_if(raySensors.begin(), raySensors.end(), [id](auto& s){ return s.body==id; }), raySensors.end());
    scanners.erase(std::remove_if(scanners.begin(), scanners.end(), [id](auto& s){ return s.body==id; }), scanners.end());
    return true;
}
DesignPart* RobotDesign::findPart(int id) {
    for (auto& p: parts) if (p.id==id) return &p;
    return nullptr;
}
const DesignPart* RobotDesign::findPart(int id) const {
    for (auto& p: parts) if (p.id==id) return &p;
    return nullptr;
}

int RobotDesign::addJoint(int bodyA, int bodyB, Vec2 anchor) {
    if (bodyA==bodyB) return -1;
    if (!findPart(bodyA) || !findPart(bodyB)) return -1;
    DesignJoint j;
    j.id = nextJointId++;
    j.bodyA = bodyA; j.bodyB = bodyB;
    j.anchor = anchor;
    recomputeLocalAnchors(j);
    joints.push_back(j);
    return j.id;
}
bool RobotDesign::removeJoint(int id) {
    auto it = std::find_if(joints.begin(), joints.end(), [id](auto& j){ return j.id==id; });
    if (it==joints.end()) return false;
    joints.erase(it);
    return true;
}
DesignJoint* RobotDesign::findJoint(int id) {
    for (auto& j: joints) if (j.id==id) return &j;
    return nullptr;
}
const DesignJoint* RobotDesign::findJoint(int id) const {
    for (auto& j: joints) if (j.id==id) return &j;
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
    auto it = std::find_if(thrusters.begin(), thrusters.end(), [id](auto& t){ return t.id==id; });
    if (it==thrusters.end()) return false;
    thrusters.erase(it);
    return true;
}
DesignThruster* RobotDesign::findThruster(int id){
    for (auto& t: thrusters) if (t.id==id) return &t;
    return nullptr;
}
const DesignThruster* RobotDesign::findThruster(int id) const {
    for (auto& t: thrusters) if (t.id==id) return &t;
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
    auto it = std::find_if(sensors.begin(), sensors.end(), [id](auto& s){ return s.id==id; });
    if (it==sensors.end()) return false;
    sensors.erase(it);
    return true;
}
DesignSensor* RobotDesign::findSensor(int id){
    for (auto& s: sensors) if (s.id==id) return &s;
    return nullptr;
}
const DesignSensor* RobotDesign::findSensor(int id) const {
    for (auto& s: sensors) if (s.id==id) return &s;
    return nullptr;
}

bool RobotDesign::bounds(Vec2& mn, Vec2& mx) const {
    if (parts.empty()) return false;
    mn = Vec2(1e300, 1e300);
    mx = Vec2(-1e300, -1e300);
    for (const auto& p : parts) {
        const Vec2 he = p.halfExtents();
        mn.x = std::min(mn.x, p.pos.x - he.x); mn.y = std::min(mn.y, p.pos.y - he.y);
        mx.x = std::max(mx.x, p.pos.x + he.x); mx.y = std::max(mx.y, p.pos.y + he.y);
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
    for (int i=(int)parts.size()-1; i>=0; --i) {
        const auto& p = parts[i];
        if (p.contains(wp)) return p.id;
        // also allow tolerance
        double dx = p.pos.x - wp.x;
        double dy = p.pos.y - wp.y;
        double dist = std::sqrt(dx*dx+dy*dy);
        double rad = p.shape==DesignPart::Circle ? p.radius : p.boundRadius()*0.85;
        if (dist < rad + tol) {
            // still inside tolerance? treat as hit for small parts
            // but prefer exact contain above; tolerance helps small clicks
        }
    }
    // second pass tolerance-based for small parts missed by exact
    for (int i=(int)parts.size()-1; i>=0; --i) {
        const auto& p = parts[i];
        double dx = p.pos.x - wp.x;
        double dy = p.pos.y - wp.y;
        double dist = std::sqrt(dx*dx+dy*dy);
        double rad = p.shape==DesignPart::Circle ? p.radius : p.boundRadius()*0.85;
        if (dist < rad + tol*0.5) return p.id;
    }
    return -1;
}
int RobotDesign::pickJoint(Vec2 wp, double radius) const {
    for (auto& j: joints) {
        double dx = j.anchor.x - wp.x;
        double dy = j.anchor.y - wp.y;
        if (std::sqrt(dx*dx+dy*dy) < radius) return j.id;
    }
    return -1;
}
int RobotDesign::pickThruster(Vec2 wp, double radius) const {
    for (auto& t: thrusters) {
        auto* part = findPart(t.body);
        if (!part) continue;
        // world position of thruster = body pos + rotated localOffset
        double c = std::cos(part->angle), s = std::sin(part->angle);
        Vec2 wOff(t.localOffset.x*c - t.localOffset.y*s, t.localOffset.x*s + t.localOffset.y*c);
        Vec2 wPos = part->pos + wOff;
        double dx = wPos.x - wp.x, dy = wPos.y - wp.y;
        if (std::sqrt(dx*dx+dy*dy) < radius) return t.id;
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
    auto it = std::find_if(raySensors.begin(), raySensors.end(), [id](auto& s){ return s.id==id; });
    if (it==raySensors.end()) return false;
    raySensors.erase(it);
    return true;
}
DesignRaySensor* RobotDesign::findRaySensor(int id){
    for (auto& s: raySensors) if (s.id==id) return &s;
    return nullptr;
}
const DesignRaySensor* RobotDesign::findRaySensor(int id) const {
    for (auto& s: raySensors) if (s.id==id) return &s;
    return nullptr;
}
int RobotDesign::pickRaySensor(Vec2 wp, double radius) const {
    for (auto& s: raySensors) {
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
    auto it = std::find_if(scanners.begin(), scanners.end(), [id](auto& s){ return s.id==id; });
    if (it==scanners.end()) return false;
    scanners.erase(it);
    return true;
}
DesignScanner* RobotDesign::findScanner(int id){
    for (auto& s: scanners) if (s.id==id) return &s;
    return nullptr;
}
const DesignScanner* RobotDesign::findScanner(int id) const {
    for (auto& s: scanners) if (s.id==id) return &s;
    return nullptr;
}
int RobotDesign::pickScanner(Vec2 wp, double radius) const {
    for (auto& s: scanners) {
        auto* part = findPart(s.body);
        if (!part) continue;
        Vec2 wPos = part->pos + s.localOffset.rotated(part->angle);
        if ((wPos - wp).length() < radius) return s.id;
    }
    return -1;
}

RobotDesign RobotDesign::copyParts(const std::vector<int>& partIds) const {
    RobotDesign f;
    f.clear();
    f.name = "clipboard";
    auto in = [&](int id) { return std::find(partIds.begin(), partIds.end(), id) != partIds.end(); };
    for (auto& p : parts) if (in(p.id)) f.parts.push_back(p);
    for (auto& j : joints) if (in(j.bodyA) && in(j.bodyB)) f.joints.push_back(j);
    for (auto& t : thrusters) if (in(t.body)) f.thrusters.push_back(t);
    for (auto& s : sensors) if (in(s.body)) f.sensors.push_back(s);
    for (auto& s : raySensors) if (in(s.body)) f.raySensors.push_back(s);
    for (auto& s : scanners) if (in(s.body)) f.scanners.push_back(s);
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
    auto mapped = [&](int id) { auto it = idMap.find(id); return it == idMap.end() ? -1 : it->second; };
    for (auto j : frag.joints) {
        j.bodyA = mapped(j.bodyA); j.bodyB = mapped(j.bodyB);
        if (j.bodyA < 0 || j.bodyB < 0) continue;
        j.id = nextJointId++;
        j.anchor = j.anchor + offset;
        refreshJointLocals(j, findPart(j.bodyA), findPart(j.bodyB));
        joints.push_back(j);
    }
    for (auto t : frag.thrusters)  { if ((t.body = mapped(t.body)) < 0) continue; t.id = nextThrusterId++;  thrusters.push_back(t); }
    for (auto s : frag.sensors)    { if ((s.body = mapped(s.body)) < 0) continue; s.id = nextSensorId++;    sensors.push_back(s); }
    for (auto s : frag.raySensors) { if ((s.body = mapped(s.body)) < 0) continue; s.id = nextRaySensorId++; raySensors.push_back(s); }
    for (auto s : frag.scanners)   { if ((s.body = mapped(s.body)) < 0) continue; s.id = nextScannerId++;   scanners.push_back(s); }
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
        return op->angle - np->angle; // rotation to apply to host-relative directions
    };
    switch (kind) {
    case AttachKind::Thruster:
        if (auto* t = findThruster(id)) { const double d = move(t->body, t->localOffset); t->localDirection = t->localDirection.rotated(d); return true; }
        return false;
    case AttachKind::Sensor:
        if (auto* s = findSensor(id)) { move(s->body, s->localOffset); return true; }
        return false;
    case AttachKind::RaySensor:
        if (auto* s = findRaySensor(id)) { const double d = move(s->body, s->localOffset); if (!s->worldAligned) s->angle += d; return true; }
        return false;
    case AttachKind::Scanner:
        if (auto* s = findScanner(id)) { move(s->body, s->localOffset); return true; }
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
    j->axisAngle += a->angle - b->angle;   // axis into the new A's (old B's) frame
    std::swap(j->bodyA, j->bodyB);
    // Hinge angle is measured B - A, so the limits flip sign.
    const double lo = j->lowerAngle, hi = j->upperAngle;
    j->lowerAngle = -hi; j->upperAngle = -lo;
    // Piston/wheel translation is measured B relative to A along the axis: flips too.
    const double tlo = j->lowerTranslation, thi = j->upperTranslation;
    j->lowerTranslation = -thi; j->upperTranslation = -tlo;
    refreshJointLocals(*j, findPart(j->bodyA), findPart(j->bodyB));
    return true;
}

int RobotDesign::insertPreset(Preset preset, int hostId, Vec2 at) {
    const DesignPart* host = findPart(hostId);
    if (!host) return -1;
    auto hinge = [&](int a, int b, Vec2 anchor) -> DesignJoint* {
        int id = addJoint(a, b, anchor);
        return findJoint(id);
    };
    switch (preset) {
    case Preset::Tail: {
        // Two-segment tail: a light boom and a heavy tip on spring hinges.
        Vec2 dir = (at - host->pos).length() > 1e-6 ? (at - host->pos).normalized() : Vec2(-1, 0);
        const double ang = std::atan2(dir.y, dir.x);
        int boom = addCapsule(at + dir * 0.35, 0.7, 0.12, 0.3);
        int tip  = addCircle(at + dir * 0.8, 0.14, 1.2);
        if (auto* p = findPart(boom)) { p->angle = ang; p->name = "TailBoom"; }
        if (auto* p = findPart(tip))  p->name = "TailWeight";
        if (auto* j = hinge(hostId, boom, at)) { j->control = DesignJoint::Control::Servo; j->limitEnabled = true; j->lowerAngle = -1.0; j->upperAngle = 1.0; }
        if (auto* j = hinge(boom, tip, at + dir * 0.7)) { j->control = DesignJoint::Control::Spring; j->motorEnabled = false; j->springHz = 3.0; }
        return boom;
    }
    case Preset::WheelPair: {
        const double r = 0.22;
        const Vec2 below(0, -(host->halfExtents().y + r * 0.8));
        int w1 = addCircle(host->pos + below + Vec2(-host->halfExtents().x * 0.7, 0), r, 0.5);
        int w2 = addCircle(host->pos + below + Vec2( host->halfExtents().x * 0.7, 0), r, 0.5);
        for (int w : {w1, w2}) {
            auto* p = findPart(w);
            if (!p) continue;
            p->name = "Wheel" + std::to_string(w);
            p->material = PartMaterial::Rubber;
            double density = 0;
            partMaterialValues(p->material, p->friction, p->restitution, density);
            const Vec2 c = p->pos;
            if (auto* j = hinge(hostId, w, c)) {
                j->type = DesignJoint::Type::Wheel;
                j->axisAngle = M_PI / 2; // suspension travels vertically
                j->lowerTranslation = -0.1; j->upperTranslation = 0.1;
                j->springHz = 5.0; j->springDamping = 0.7;
                j->maxForce = 20.0; j->maxMotorSpeed = 15.0;
            }
        }
        return w1;
    }
    case Preset::PistonLeg: {
        int leg = addBox(at + Vec2(0, -0.35), 0.12, 0.6, 0.5);
        int foot = addCapsule(at + Vec2(0, -0.7), 0.35, 0.1, 0.3);
        if (auto* p = findPart(leg)) p->name = "PistonLeg";
        if (auto* p = findPart(foot)) { p->name = "Foot"; p->material = PartMaterial::Rubber; p->friction = 1.2; p->restitution = 0.6; }
        if (auto* j = hinge(hostId, leg, at)) { j->control = DesignJoint::Control::Servo; j->limitEnabled = true; j->lowerAngle = -0.8; j->upperAngle = 0.8; }
        if (auto* j = hinge(leg, foot, at + Vec2(0, -0.65))) {
            j->type = DesignJoint::Type::Piston;
            j->axisAngle = M_PI / 2;
            j->lowerTranslation = -0.15; j->upperTranslation = 0.15;
            j->limitEnabled = true; j->maxForce = 80.0; j->maxMotorSpeed = 3.0;
        }
        return leg;
    }
    case Preset::SpringFoot: {
        int foot = addCapsule(at + Vec2(0, -0.08), 0.4, 0.12, 0.3);
        if (auto* p = findPart(foot)) { p->name = "SpringFoot"; p->material = PartMaterial::Rubber; p->friction = 1.2; p->restitution = 0.6; }
        if (auto* j = hinge(hostId, foot, at)) {
            j->control = DesignJoint::Control::Spring; j->motorEnabled = false;
            j->springHz = 4.0; j->springDamping = 0.5; j->limitEnabled = true; j->lowerAngle = -0.6; j->upperAngle = 0.6;
        }
        addSensor(foot, Vec2(0, -0.05), 0.1);
        return foot;
    }
    }
    return -1;
}

int RobotDesign::pickSensor(Vec2 wp, double radius) const {
    for (auto& s: sensors) {
        auto* part = findPart(s.body);
        if (!part) continue;
        double c = std::cos(part->angle), s2 = std::sin(part->angle);
        Vec2 wOff(s.localOffset.x*c - s.localOffset.y*s2, s.localOffset.x*s2 + s.localOffset.y*c);
        Vec2 wPos = part->pos + wOff;
        double dx = wPos.x - wp.x, dy = wPos.y - wp.y;
        if (std::sqrt(dx*dx+dy*dy) < radius + s.radius) return s.id;
    }
    return -1;
}

// ---------- JSON serialization (minimal, hand-rolled) ----------

static std::string escapeJsonString(const std::string& s) { return json::escape(s); }

std::string RobotDesign::toJsonString() const {
    std::ostringstream oss;
    oss << "{\n";
    oss << "  \"version\": 2,\n";
    oss << "  \"name\": \"" << escapeJsonString(name) << "\",\n";
    oss << "  \"gravity\": [" << gravity.x << ", " << gravity.y << "],\n";
    oss << "  \"selfCollision\": " << (selfCollision ? 1 : 0) << ",\n";
    {
        // Robot-wide network extras; written only when something is on.
        const BrainConfig& b = brain;
        if (b.clockCount) oss << "  \"brainClockCount\": " << b.clockCount << ", \"brainClockHz\": " << b.clockHz
                              << ", \"brainClockEvolve\": " << (b.clockEvolve ? 1 : 0) << ",\n";
        if (b.memoryCells) oss << "  \"brainMemoryCells\": " << b.memoryCells << ",\n";
        if (b.goalCompass) oss << "  \"brainGoalCompass\": 1,\n";
        if (b.energyEnabled) oss << "  \"brainEnergy\": 1, \"brainEnergyCapacity\": " << b.energyCapacity
                                 << ", \"brainEnergyRegen\": " << b.energyRegen << ", \"brainThrusterEnergy\": " << b.thrusterEnergy << ",\n";
    }
    oss << "  \"parts\": [\n";
    for (size_t i=0;i<parts.size();++i){
        auto& p = parts[i];
        static const char* kShape[] = {"box", "circle", "capsule", "polygon"};
        oss << "    {\"id\":"<<p.id<<", \"name\":\""<<escapeJsonString(p.name)<<"\", \"shape\":\""<<kShape[p.shape]<<"\", ";
        oss << "\"x\":"<<p.pos.x<<", \"y\":"<<p.pos.y<<", \"angle\":"<<p.angle<<", ";
        if (p.shape==DesignPart::Circle) oss << "\"r\":"<<p.radius<<", ";
        else oss << "\"w\":"<<p.width<<", \"h\":"<<p.height<<", ";
        if (p.shape==DesignPart::Polygon) {
            oss << "\"verts\": [";
            for (size_t k=0;k<p.verts.size();++k) oss << (k?", ":"") << p.verts[k].x << ", " << p.verts[k].y;
            oss << "], ";
        }
        if (p.material != PartMaterial::Custom) oss << "\"material\":\"" << partMaterialName(p.material) << "\", ";
        oss << "\"mass\":"<<p.mass<<", \"friction\":"<<p.friction<<", \"restitution\":"<<p.restitution<<"}";
        if (i+1<parts.size()) oss << ",";
        oss << "\n";
    }
    oss << "  ],\n";
    oss << "  \"joints\": [\n";
    for (size_t i=0;i<joints.size();++i){
        auto& j=joints[i];
        oss << "    {\"id\":"<<j.id<<", \"bodyA\":"<<j.bodyA<<", \"bodyB\":"<<j.bodyB<<", \"ax\":"<<j.anchor.x<<", \"ay\":"<<j.anchor.y
            <<", \"laAx\":"<<j.localAnchorA.x<<", \"laAy\":"<<j.localAnchorA.y<<", \"laBx\":"<<j.localAnchorB.x<<", \"laBy\":"<<j.localAnchorB.y
            <<", \"hasLocal\":"<<(j.hasLocalAnchors?1:0)<<", \"maxForce\":"<<j.maxForce<<", \"maxSpeed\":"<<j.maxMotorSpeed<<", \"enabled\":"<<(j.motorEnabled?1:0);
        if (j.limitEnabled) oss << ", \"limit\":1, \"lower\":"<<j.lowerAngle<<", \"upper\":"<<j.upperAngle;
        const DesignJoint dj;
        if (j.type != DesignJoint::Type::Hinge)
            oss << ", \"type\":\"" << jointTypeName(j.type) << "\", \"axis\":" << j.axisAngle
                << ", \"lowerT\":" << j.lowerTranslation << ", \"upperT\":" << j.upperTranslation;
        if (j.control != DesignJoint::Control::Speed) oss << ", \"control\":\"" << jointControlName(j.control) << "\"";
        if (j.control == DesignJoint::Control::Servo || j.servoGain != dj.servoGain) oss << ", \"servoGain\":" << j.servoGain;
        if (j.control == DesignJoint::Control::Spring || j.type == DesignJoint::Type::Wheel ||
            j.springHz != dj.springHz || j.springDamping != dj.springDamping)
            oss << ", \"springHz\":" << j.springHz << ", \"springDamping\":" << j.springDamping;
        if (j.breakForce > 0) oss << ", \"breakForce\":" << j.breakForce;
        if (j.senseLoad) oss << ", \"senseLoad\":1";
        oss << "}";
        if (i+1<joints.size()) oss << ",";
        oss << "\n";
    }
    oss << "  ],\n";
    oss << "  \"thrusters\": [\n";
    for (size_t i=0;i<thrusters.size();++i){
        auto& t=thrusters[i];
        oss << "    {\"id\":"<<t.id<<", \"body\":"<<t.body<<", \"offX\":"<<t.localOffset.x<<", \"offY\":"<<t.localOffset.y
            <<", \"dirX\":"<<t.localDirection.x<<", \"dirY\":"<<t.localDirection.y<<", \"maxForce\":"<<t.maxForce;
        if (t.mode == DesignThruster::Mode::Impulse)
            oss << ", \"mode\":\"impulse\", \"impulse\":" << t.impulse << ", \"cooldown\":" << t.cooldown;
        if (t.gimbalRange > 0) oss << ", \"gimbal\":" << t.gimbalRange;
        oss << "}";
        if (i+1<thrusters.size()) oss << ",";
        oss << "\n";
    }
    oss << "  ],\n";
    // All sensors share one array, tagged by "type" (contact first, then ray).
    oss << "  \"sensors\": [\n";
    const size_t nSensors = sensors.size() + raySensors.size() + scanners.size();
    size_t written = 0;
    for (auto& s : sensors){
        oss << "    {\"type\":\"contact\", \"id\":"<<s.id<<", \"body\":"<<s.body<<", \"offX\":"<<s.localOffset.x<<", \"offY\":"<<s.localOffset.y<<", \"r\":"<<s.radius;
        if (s.senseForce) oss << ", \"senseForce\":1";
        if (s.senseSlope) oss << ", \"senseSlope\":1";
        if (s.senseHeight) oss << ", \"senseHeight\":1";
        if (s.senseAccel) oss << ", \"senseAccel\":1";
        if (s.grip != DesignSensor::Grip::None)
            oss << ", \"grip\":\"" << (s.grip == DesignSensor::Grip::Sticky ? "sticky" : "friction") << "\""
                << ", \"gripMinF\":" << s.gripMinFriction << ", \"gripMaxF\":" << s.gripMaxFriction
                << ", \"gripMaxForce\":" << s.gripMaxForce;
        oss << "}";
        if (++written<nSensors) oss << ",";
        oss << "\n";
    }
    for (auto& s : raySensors){
        oss << "    {\"type\":\"ray\", \"id\":"<<s.id<<", \"body\":"<<s.body<<", \"offX\":"<<s.localOffset.x<<", \"offY\":"<<s.localOffset.y
            <<", \"angle\":"<<s.angle<<", \"fov\":"<<s.fov<<", \"count\":"<<s.count<<", \"range\":"<<s.range
            <<", \"world\":"<<(s.worldAligned?1:0);
        if (s.senseHitType) oss << ", \"hitType\":1";
        oss << "}";
        if (++written<nSensors) oss << ",";
        oss << "\n";
    }
    for (auto& s : scanners){
        oss << "    {\"type\":\"scanner\", \"id\":"<<s.id<<", \"body\":"<<s.body<<", \"offX\":"<<s.localOffset.x<<", \"offY\":"<<s.localOffset.y
            <<", \"count\":"<<s.count<<", \"spacing\":"<<s.spacing<<", \"ahead\":"<<s.startAhead<<", \"range\":"<<s.range<<"}";
        if (++written<nSensors) oss << ",";
        oss << "\n";
    }
    oss << "  ]\n";
    oss << "}\n";
    return oss.str();
}

using json::toDouble;
using json::toInt;
static std::string extractJsonValue(const std::string& obj, const std::string& key) { return json::extractValue(obj, key); }

bool RobotDesign::fromJsonString(const std::string& json) {
    clear();
    // name
    std::string n = extractJsonValue(json, "name");
    if (!n.empty()) name = n;
    selfCollision = toInt(extractJsonValue(json, "selfCollision"), 0) != 0;
    brain.clockCount = std::clamp(toInt(extractJsonValue(json, "brainClockCount"), 0), 0, 8);
    brain.clockHz = std::clamp(toDouble(extractJsonValue(json, "brainClockHz"), 1.0), 0.01, 20.0);
    brain.clockEvolve = toInt(extractJsonValue(json, "brainClockEvolve"), 0) != 0;
    brain.memoryCells = std::clamp(toInt(extractJsonValue(json, "brainMemoryCells"), 0), 0, 16);
    brain.goalCompass = toInt(extractJsonValue(json, "brainGoalCompass"), 0) != 0;
    brain.energyEnabled = toInt(extractJsonValue(json, "brainEnergy"), 0) != 0;
    brain.energyCapacity = std::max(1.0, toDouble(extractJsonValue(json, "brainEnergyCapacity"), 200.0));
    brain.energyRegen = std::max(0.0, toDouble(extractJsonValue(json, "brainEnergyRegen"), 5.0));
    brain.thrusterEnergy = std::max(0.0, toDouble(extractJsonValue(json, "brainThrusterEnergy"), 1.0));

    // gravity array: look for "gravity": [x, y]
    {
        size_t p = json.find("\"gravity\"");
        if (p!=std::string::npos) {
            size_t lb = json.find('[', p);
            size_t rb = json.find(']', lb);
            if (lb!=std::string::npos && rb!=std::string::npos) {
                std::string arr = json.substr(lb+1, rb-lb-1);
                // split by comma
                size_t c = arr.find(',');
                if (c!=std::string::npos) {
                    gravity.x = toDouble(arr.substr(0,c));
                    gravity.y = toDouble(arr.substr(c+1));
                }
            }
        }
    }

    auto parseArrayObjects = [&](const std::string& key, const std::function<void(const std::string&)>& cb){
        mech::json::forEachArrayObject(json, key, cb);
    };

    parseArrayObjects("parts", [&](const std::string& obj){
        DesignPart p;
        p.id = toInt(extractJsonValue(obj, "id"));
        std::string shape = extractJsonValue(obj, "shape");
        p.shape = shape=="circle" ? DesignPart::Circle : shape=="capsule" ? DesignPart::Capsule
                : shape=="polygon" ? DesignPart::Polygon : DesignPart::Box;
        p.name = extractJsonValue(obj, "name");
        p.pos.x = toDouble(extractJsonValue(obj, "x"));
        p.pos.y = toDouble(extractJsonValue(obj, "y"));
        p.angle = toDouble(extractJsonValue(obj, "angle"));
        if (p.shape==DesignPart::Circle){
            p.radius = toDouble(extractJsonValue(obj, "r"), 0.5);
        } else {
            p.width = std::max(0.05, toDouble(extractJsonValue(obj, "w"), 0.6));
            p.height = std::max(0.05, toDouble(extractJsonValue(obj, "h"), 0.4));
        }
        if (p.shape==DesignPart::Capsule) p.width = std::max(p.width, p.height);
        if (p.shape==DesignPart::Polygon){
            std::vector<double> v = json::parseNumberArray(obj, "verts");
            for (size_t k=0;k+1<v.size() && p.verts.size()<8;k+=2) p.verts.push_back(Vec2(v[k], v[k+1]));
            if (p.verts.size() < 3) p.makeRegularPolygon(5);
        }
        p.material = partMaterialFromName(extractJsonValue(obj, "material"));
        p.mass = toDouble(extractJsonValue(obj, "mass"), 1.0);
        p.friction = toDouble(extractJsonValue(obj, "friction"), 0.6);
        p.restitution = toDouble(extractJsonValue(obj, "restitution"), 0.1);
        parts.push_back(p);
        nextPartId = std::max(nextPartId, p.id+1);
    });

    parseArrayObjects("joints", [&](const std::string& obj){
        DesignJoint j;
        j.id = toInt(extractJsonValue(obj, "id"));
        j.bodyA = toInt(extractJsonValue(obj, "bodyA"));
        j.bodyB = toInt(extractJsonValue(obj, "bodyB"));
        j.anchor.x = toDouble(extractJsonValue(obj, "ax"));
        j.anchor.y = toDouble(extractJsonValue(obj, "ay"));
        j.localAnchorA.x = toDouble(extractJsonValue(obj, "laAx"));
        j.localAnchorA.y = toDouble(extractJsonValue(obj, "laAy"));
        j.localAnchorB.x = toDouble(extractJsonValue(obj, "laBx"));
        j.localAnchorB.y = toDouble(extractJsonValue(obj, "laBy"));
        j.hasLocalAnchors = toInt(extractJsonValue(obj, "hasLocal"))!=0;
        j.maxForce = toDouble(extractJsonValue(obj, "maxForce"), 60);
        j.maxMotorSpeed = toDouble(extractJsonValue(obj, "maxSpeed"), 8);
        j.motorEnabled = toInt(extractJsonValue(obj, "enabled"),1)!=0;
        j.limitEnabled = toInt(extractJsonValue(obj, "limit"),0)!=0;
        j.lowerAngle = std::clamp(toDouble(extractJsonValue(obj, "lower"), -1.2), -3.0, 3.0);
        j.upperAngle = std::clamp(toDouble(extractJsonValue(obj, "upper"), 1.2), -3.0, 3.0);
        {
            const std::string type = extractJsonValue(obj, "type");
            j.type = type=="Piston" ? DesignJoint::Type::Piston : type=="Wheel" ? DesignJoint::Type::Wheel : DesignJoint::Type::Hinge;
            const std::string ctl = extractJsonValue(obj, "control");
            j.control = ctl=="Servo" ? DesignJoint::Control::Servo : ctl=="Spring" ? DesignJoint::Control::Spring
                      : ctl=="Passive" ? DesignJoint::Control::Passive : DesignJoint::Control::Speed;
            const DesignJoint dj;
            j.axisAngle = toDouble(extractJsonValue(obj, "axis"), dj.axisAngle);
            j.lowerTranslation = std::clamp(toDouble(extractJsonValue(obj, "lowerT"), dj.lowerTranslation), -5.0, 5.0);
            j.upperTranslation = std::clamp(toDouble(extractJsonValue(obj, "upperT"), dj.upperTranslation), -5.0, 5.0);
            j.servoGain = std::clamp(toDouble(extractJsonValue(obj, "servoGain"), dj.servoGain), 0.0, 200.0);
            j.springHz = std::clamp(toDouble(extractJsonValue(obj, "springHz"), dj.springHz), 0.0, 60.0);
            j.springDamping = std::clamp(toDouble(extractJsonValue(obj, "springDamping"), dj.springDamping), 0.0, 10.0);
            j.breakForce = std::max(0.0, toDouble(extractJsonValue(obj, "breakForce"), 0.0));
            j.senseLoad = toInt(extractJsonValue(obj, "senseLoad"), 0) != 0;
        }
        joints.push_back(j);
        nextJointId = std::max(nextJointId, j.id+1);
    });

    parseArrayObjects("thrusters", [&](const std::string& obj){
        DesignThruster t;
        t.id = toInt(extractJsonValue(obj, "id"));
        t.body = toInt(extractJsonValue(obj, "body"));
        t.localOffset.x = toDouble(extractJsonValue(obj, "offX"));
        t.localOffset.y = toDouble(extractJsonValue(obj, "offY"));
        t.localDirection.x = toDouble(extractJsonValue(obj, "dirX"),0);
        t.localDirection.y = toDouble(extractJsonValue(obj, "dirY"),1);
        t.maxForce = toDouble(extractJsonValue(obj, "maxForce"), 12);
        t.mode = extractJsonValue(obj, "mode")=="impulse" ? DesignThruster::Mode::Impulse : DesignThruster::Mode::Continuous;
        t.impulse = std::clamp(toDouble(extractJsonValue(obj, "impulse"), 4.0), 0.0, 500.0);
        t.cooldown = std::clamp(toDouble(extractJsonValue(obj, "cooldown"), 1.0), 0.05, 60.0);
        t.gimbalRange = std::clamp(toDouble(extractJsonValue(obj, "gimbal"), 0.0), 0.0, M_PI);
        thrusters.push_back(t);
        nextThrusterId = std::max(nextThrusterId, t.id+1);
    });

    auto parseRay = [&](const std::string& obj){
        DesignRaySensor s;
        s.id = toInt(extractJsonValue(obj, "id"));
        s.body = toInt(extractJsonValue(obj, "body"));
        s.localOffset.x = toDouble(extractJsonValue(obj, "offX"));
        s.localOffset.y = toDouble(extractJsonValue(obj, "offY"));
        s.angle = toDouble(extractJsonValue(obj, "angle"), -0.5);
        s.fov = std::clamp(toDouble(extractJsonValue(obj, "fov"), 1.0), 0.0, 2.0 * M_PI);
        s.count = std::clamp(toInt(extractJsonValue(obj, "count"), 5), 1, 64);
        s.range = std::clamp(toDouble(extractJsonValue(obj, "range"), 3.0), 0.1, 50.0);
        s.worldAligned = toInt(extractJsonValue(obj, "world"), 1) != 0;
        s.senseHitType = toInt(extractJsonValue(obj, "hitType"), 0) != 0;
        raySensors.push_back(s);
        nextRaySensorId = std::max(nextRaySensorId, s.id+1);
    };

    parseArrayObjects("sensors", [&](const std::string& obj){
        const std::string type = extractJsonValue(obj, "type");
        if (type == "ray") { parseRay(obj); return; }
        if (type == "scanner") {
            DesignScanner sc;
            sc.id = toInt(extractJsonValue(obj, "id"));
            sc.body = toInt(extractJsonValue(obj, "body"));
            sc.localOffset.x = toDouble(extractJsonValue(obj, "offX"));
            sc.localOffset.y = toDouble(extractJsonValue(obj, "offY"));
            sc.count = std::clamp(toInt(extractJsonValue(obj, "count"), 5), 1, 32);
            sc.spacing = std::clamp(toDouble(extractJsonValue(obj, "spacing"), 0.4), 0.05, 5.0);
            sc.startAhead = std::clamp(toDouble(extractJsonValue(obj, "ahead"), 0.3), -5.0, 10.0);
            sc.range = std::clamp(toDouble(extractJsonValue(obj, "range"), 2.0), 0.1, 20.0);
            scanners.push_back(sc);
            nextScannerId = std::max(nextScannerId, sc.id+1);
            return;
        }
        DesignSensor s;
        s.id = toInt(extractJsonValue(obj, "id"));
        s.body = toInt(extractJsonValue(obj, "body"));
        s.localOffset.x = toDouble(extractJsonValue(obj, "offX"));
        s.localOffset.y = toDouble(extractJsonValue(obj, "offY"));
        s.radius = toDouble(extractJsonValue(obj, "r"), 0.25);
        s.senseForce = toInt(extractJsonValue(obj, "senseForce"), 0) != 0;
        s.senseSlope = toInt(extractJsonValue(obj, "senseSlope"), 0) != 0;
        s.senseHeight = toInt(extractJsonValue(obj, "senseHeight"), 0) != 0;
        s.senseAccel = toInt(extractJsonValue(obj, "senseAccel"), 0) != 0;
        const std::string grip = extractJsonValue(obj, "grip");
        s.grip = grip=="sticky" ? DesignSensor::Grip::Sticky : grip=="friction" ? DesignSensor::Grip::Friction : DesignSensor::Grip::None;
        s.gripMinFriction = std::clamp(toDouble(extractJsonValue(obj, "gripMinF"), 0.05), 0.0, 3.0);
        s.gripMaxFriction = std::clamp(toDouble(extractJsonValue(obj, "gripMaxF"), 1.5), 0.0, 3.0);
        s.gripMaxForce = std::max(0.0, toDouble(extractJsonValue(obj, "gripMaxForce"), 80.0));
        sensors.push_back(s);
        nextSensorId = std::max(nextSensorId, s.id+1);
    });

    // Legacy: ray sensors in their own top-level array.
    parseArrayObjects("raySensors", parseRay);

    // if no next ids set correctly and file was empty, keep 0
    return true;
}

bool RobotDesign::saveToFile(const std::string& path) const {
    std::ofstream f(path);
    if (!f) return false;
    f << toJsonString();
    return f.good();
}
bool RobotDesign::loadFromFile(const std::string& path) {
    namespace fs = std::filesystem;
    std::vector<std::string> candidates;
    candidates.reserve(6);
    candidates.push_back(path);
    bool isAbs = !path.empty() && (path[0]=='/' || path[0]=='\\' || (path.size()>=2 && path[1]==':'));
    if (!isAbs) {
        candidates.push_back("../" + path);
        candidates.push_back("../../" + path);
        candidates.push_back("../../../" + path);
        try {
            fs::path cwd = fs::current_path();
            candidates.push_back((cwd / path).string());
            candidates.push_back((cwd.parent_path() / path).string());
            candidates.push_back((cwd.parent_path().parent_path() / path).string());
        } catch(...) {}
    }
    // Deduplicate while preserving order
    {
        std::vector<std::string> uniq;
        for (auto &c : candidates) {
            if (std::find(uniq.begin(), uniq.end(), c)==uniq.end()) uniq.push_back(c);
        }
        candidates.swap(uniq);
    }
    for (auto &p : candidates) {
        std::ifstream f(p);
        if (!f) continue;
        std::stringstream ss;
        ss << f.rdbuf();
        std::string content = ss.str();
        if (content.empty()) continue;
        // Basic check: must contain at least "parts"
        if (fromJsonString(content)) {
            if (p != path) std::cout << "Loaded design from " << p << " (requested " << path << ")\n";
            return true;
        } else {
            std::cerr << "Failed to parse " << p << "\n";
            return false;
        }
    }
    std::cerr << "Failed to load " << path << " (tried ";
    for (size_t i=0;i<candidates.size();++i){ if(i) std::cerr<<", "; std::cerr<<candidates[i]; }
    std::cerr << ")\n";
    return false;
}

} // namespace mech
