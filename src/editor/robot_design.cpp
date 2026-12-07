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

namespace mech {

bool DesignPart::contains(Vec2 wp) const {
    // transform world point into local space
    double c = std::cos(-angle);
    double s = std::sin(-angle);
    Vec2 d = wp - pos;
    Vec2 local(d.x * c - d.y * s, d.x * s + d.y * c);
    if (shape == Box) {
        return std::fabs(local.x) <= width * 0.5 + 1e-5 && std::fabs(local.y) <= height * 0.5 + 1e-5;
    } else {
        return local.length() <= radius + 1e-5;
    }
}

// ------------------------------------------------

void RobotDesign::clear() {
    parts.clear();
    joints.clear();
    thrusters.clear();
    sensors.clear();
    raySensors.clear();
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
bool RobotDesign::removePart(int id) {
    auto it = std::find_if(parts.begin(), parts.end(), [id](auto& p){ return p.id==id; });
    if (it == parts.end()) return false;
    parts.erase(it);
    // also remove joints/thrusters/sensors attached to this part
    joints.erase(std::remove_if(joints.begin(), joints.end(), [id](auto& j){ return j.bodyA==id || j.bodyB==id; }), joints.end());
    thrusters.erase(std::remove_if(thrusters.begin(), thrusters.end(), [id](auto& t){ return t.body==id; }), thrusters.end());
    sensors.erase(std::remove_if(sensors.begin(), sensors.end(), [id](auto& s){ return s.body==id; }), sensors.end());
    raySensors.erase(std::remove_if(raySensors.begin(), raySensors.end(), [id](auto& s){ return s.body==id; }), raySensors.end());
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
        Vec2 he;
        if (p.shape == DesignPart::Circle) {
            he = Vec2(p.radius, p.radius);
        } else {
            const double c = std::fabs(std::cos(p.angle)), s = std::fabs(std::sin(p.angle));
            he = Vec2(c * p.width * 0.5 + s * p.height * 0.5, s * p.width * 0.5 + c * p.height * 0.5);
        }
        mn.x = std::min(mn.x, p.pos.x - he.x); mn.y = std::min(mn.y, p.pos.y - he.y);
        mx.x = std::max(mx.x, p.pos.x + he.x); mx.y = std::max(mx.y, p.pos.y + he.y);
    }
    return true;
}

int RobotDesign::inputCountNeeded() const {
    return (int)buildInputLayout(*this).size();
}
int RobotDesign::outputCountNeeded() const {
    const DesignIoCounts c = designIoCounts(*this);
    return c.joints + c.thrusters;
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
        double rad = (p.shape==DesignPart::Box) ? std::max(p.width,p.height)*0.6 : p.radius;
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
        double rad = (p.shape==DesignPart::Box) ? std::max(p.width,p.height)*0.6 : p.radius;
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
    oss << "  \"parts\": [\n";
    for (size_t i=0;i<parts.size();++i){
        auto& p = parts[i];
        oss << "    {\"id\":"<<p.id<<", \"name\":\""<<escapeJsonString(p.name)<<"\", \"shape\":\""<<(p.shape==DesignPart::Box?"box":"circle")<<"\", ";
        oss << "\"x\":"<<p.pos.x<<", \"y\":"<<p.pos.y<<", \"angle\":"<<p.angle<<", ";
        if (p.shape==DesignPart::Box) oss << "\"w\":"<<p.width<<", \"h\":"<<p.height<<", ";
        else oss << "\"r\":"<<p.radius<<", ";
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
        oss << "}";
        if (i+1<joints.size()) oss << ",";
        oss << "\n";
    }
    oss << "  ],\n";
    oss << "  \"thrusters\": [\n";
    for (size_t i=0;i<thrusters.size();++i){
        auto& t=thrusters[i];
        oss << "    {\"id\":"<<t.id<<", \"body\":"<<t.body<<", \"offX\":"<<t.localOffset.x<<", \"offY\":"<<t.localOffset.y
            <<", \"dirX\":"<<t.localDirection.x<<", \"dirY\":"<<t.localDirection.y<<", \"maxForce\":"<<t.maxForce<<"}";
        if (i+1<thrusters.size()) oss << ",";
        oss << "\n";
    }
    oss << "  ],\n";
    // All sensors share one array, tagged by "type" (contact first, then ray).
    oss << "  \"sensors\": [\n";
    const size_t nSensors = sensors.size() + raySensors.size();
    size_t written = 0;
    for (auto& s : sensors){
        oss << "    {\"type\":\"contact\", \"id\":"<<s.id<<", \"body\":"<<s.body<<", \"offX\":"<<s.localOffset.x<<", \"offY\":"<<s.localOffset.y<<", \"r\":"<<s.radius<<"}";
        if (++written<nSensors) oss << ",";
        oss << "\n";
    }
    for (auto& s : raySensors){
        oss << "    {\"type\":\"ray\", \"id\":"<<s.id<<", \"body\":"<<s.body<<", \"offX\":"<<s.localOffset.x<<", \"offY\":"<<s.localOffset.y
            <<", \"angle\":"<<s.angle<<", \"fov\":"<<s.fov<<", \"count\":"<<s.count<<", \"range\":"<<s.range
            <<", \"world\":"<<(s.worldAligned?1:0)<<"}";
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
        p.shape = (shape=="circle"? DesignPart::Circle : DesignPart::Box);
        p.name = extractJsonValue(obj, "name");
        p.pos.x = toDouble(extractJsonValue(obj, "x"));
        p.pos.y = toDouble(extractJsonValue(obj, "y"));
        p.angle = toDouble(extractJsonValue(obj, "angle"));
        if (p.shape==DesignPart::Box){
            p.width = toDouble(extractJsonValue(obj, "w"), 0.6);
            p.height = toDouble(extractJsonValue(obj, "h"), 0.4);
        } else {
            p.radius = toDouble(extractJsonValue(obj, "r"), 0.5);
        }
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
        raySensors.push_back(s);
        nextRaySensorId = std::max(nextRaySensorId, s.id+1);
    };

    parseArrayObjects("sensors", [&](const std::string& obj){
        if (extractJsonValue(obj, "type") == "ray") { parseRay(obj); return; }
        DesignSensor s;
        s.id = toInt(extractJsonValue(obj, "id"));
        s.body = toInt(extractJsonValue(obj, "body"));
        s.localOffset.x = toDouble(extractJsonValue(obj, "offX"));
        s.localOffset.y = toDouble(extractJsonValue(obj, "offY"));
        s.radius = toDouble(extractJsonValue(obj, "r"), 0.25);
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
