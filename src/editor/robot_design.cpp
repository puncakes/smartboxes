#include "editor/robot_design.h"
#include "physics.h"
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
    nextPartId = 0;
    nextJointId = 0;
    nextThrusterId = 0;
    nextSensorId = 0;
}

void RobotDesign::buildDefault() {
    clear();
    name = "DefaultWalker";
    // replicate robot.cpp buildDefault at (0,1)
    int chest = addBox(Vec2(0, 1.0), 0.6, 0.4, 1.0);
    // tweak names
    if (auto* p = findPart(chest)) p->name = "Chest";
    int lLeg = addBox(Vec2(-0.25, 0.6), 0.15, 0.5, 0.5);
    if (auto* p = findPart(lLeg)) p->name = "LeftLeg";
    int rLeg = addBox(Vec2(0.25, 0.6), 0.15, 0.5, 0.5);
    if (auto* p = findPart(rLeg)) p->name = "RightLeg";

    Vec2 a1(-0.25, 0.85);
    Vec2 a2(0.25, 0.85);
    addJoint(chest, lLeg, a1);
    addJoint(chest, rLeg, a2);

    addThruster(chest, Vec2(-0.3, 0.0), Vec2(0,-1));
    addThruster(chest, Vec2(0.3, 0.0), Vec2(0,-1));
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

int RobotDesign::inputCountNeeded() const {
    int B = (int)parts.size();
    int H = (int)joints.size();
    int T = (int)thrusters.size();
    int S = (int)sensors.size();
    return 2*H + 6*B + T + S;
}
int RobotDesign::outputCountNeeded() const {
    return (int)joints.size() + (int)thrusters.size();
}

void RobotDesign::instantiate(PhysicsWorld& world, int ownerId,
                 std::vector<uint32_t>& outBodyIds,
                 uint32_t& outChestId,
                 std::vector<uint32_t>& outJointIndices,
                 std::vector<uint32_t>& outThrusterIndices) const {
    outBodyIds.clear();
    outJointIndices.clear();
    outThrusterIndices.clear();
    outChestId = 0;

    // map design part id -> Body*
    std::unordered_map<int, Body*> idToBody;
    std::unordered_map<int, uint32_t> idToBodyId;

    for (auto& dp : parts) {
        auto body = std::make_unique<Body>(dp.mass);
        body->shape = (dp.shape == DesignPart::Box) ? Body::Box : Body::Circle;
        body->width = dp.width;
        body->height = dp.height;
        body->radius = dp.radius;
        body->setMass(dp.mass);
        body->position = dp.pos;
        body->angle = dp.angle;
        body->friction = dp.friction;
        body->restitution = dp.restitution;
        body->ownerId = ownerId;
        Body* raw = world.addBody(std::move(body));
        idToBody[dp.id] = raw;
        idToBodyId[dp.id] = raw->id;
        outBodyIds.push_back(raw->id);
        if (&dp == &parts[0]) outChestId = raw->id;
    }

    for (auto& dj : joints) {
        auto itA = idToBody.find(dj.bodyA);
        auto itB = idToBody.find(dj.bodyB);
        if (itA==idToBody.end() || itB==idToBody.end()) continue;
        Joint j;
        j.type = Joint::Hinge;
        j.a = itA->second;
        j.b = itB->second;
        j.anchor = dj.anchor;
        j.localAnchorA = dj.localAnchorA;
        j.localAnchorB = dj.localAnchorB;
        j.hasLocalAnchors = dj.hasLocalAnchors;
        j.maxForce = dj.maxForce;
        j.maxMotorSpeed = dj.maxMotorSpeed;
        j.motorEnabled = dj.motorEnabled;
        j.motorSpeed = 0;
        world.addJoint(j);
        outJointIndices.push_back((uint32_t)(world.joints.size()-1));
    }

    for (auto& dt : thrusters) {
        auto it = idToBody.find(dt.body);
        if (it==idToBody.end()) continue;
        Thruster t;
        t.body = it->second;
        t.localOffset = dt.localOffset;
        t.localDirection = dt.localDirection;
        t.force = 0;
        t.maxForce = dt.maxForce;
        world.addThruster(t);
        outThrusterIndices.push_back((uint32_t)(world.thrusters.size()-1));
    }

    for (auto& ds : sensors) {
        auto it = idToBody.find(ds.body);
        if (it==idToBody.end()) continue;
        auto body = std::make_unique<Body>(ds.radius); // small mass; sensors are light
        body->shape = Body::Circle;
        body->radius = ds.radius;
        body->width = ds.radius * 2.0;
        body->height = ds.radius * 2.0;
        body->setMass(ds.radius); // light mass
        body->position = it->second->getWorldPoint(ds.localOffset);
        body->angle = it->second->angle;
        body->friction = 0.0;
        body->restitution = 0.0;
        body->ownerId = ownerId;
        body->isSensor = true;
        Body* raw = world.addBody(std::move(body));
        // Attach sensor to its host body with a fixed (non-motor) hinge at the sensor's local offset.
        Joint j;
        j.type = Joint::Hinge;
        j.a = it->second;
        j.b = raw;
        j.anchor = it->second->getWorldPoint(ds.localOffset);
        j.localAnchorA = ds.localOffset;
        j.localAnchorB = Vec2(0,0);
        j.hasLocalAnchors = true;
        j.maxForce = 60.0;
        j.maxMotorSpeed = 0.0;
        j.motorEnabled = false;
        world.addJoint(j);
    }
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

static std::string escapeJsonString(const std::string& s) {
    std::string out;
    for (char c: s) {
        if (c=='"') out += "\\\"";
        else if (c=='\\') out += "\\\\";
        else if (c=='\n') out += "\\n";
        else out += c;
    }
    return out;
}

std::string RobotDesign::toJsonString() const {
    std::ostringstream oss;
    oss << "{\n";
    oss << "  \"name\": \"" << escapeJsonString(name) << "\",\n";
    oss << "  \"gravity\": [" << gravity.x << ", " << gravity.y << "],\n";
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
            <<", \"hasLocal\":"<<(j.hasLocalAnchors?1:0)<<", \"maxForce\":"<<j.maxForce<<", \"maxSpeed\":"<<j.maxMotorSpeed<<", \"enabled\":"<<(j.motorEnabled?1:0)<<"}";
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
    oss << "  ]\n,";
    oss << "  \"sensors\": [\n";
    for (size_t i=0;i<sensors.size();++i){
        auto& s = sensors[i];
        oss << "    {\"id\":"<<s.id<<", \"body\":"<<s.body<<", \"offX\":"<<s.localOffset.x<<", \"offY\":"<<s.localOffset.y<<", \"r\":"<<s.radius<<"}";
        if (i+1<sensors.size()) oss << ",";
        oss << "\n";
    }
    oss << "  ]\n";
    oss << "}\n";
    return oss.str();
}

static std::string extractJsonValue(const std::string& obj, const std::string& key) {
    std::string qkey = "\"" + key + "\"";
    size_t p = obj.find(qkey);
    if (p==std::string::npos) return "";
    p = obj.find(":", p);
    if (p==std::string::npos) return "";
    p++;
    while (p<obj.size() && isspace(obj[p])) p++;
    if (p>=obj.size()) return "";
    if (obj[p]=='"') {
        size_t start = p+1;
        size_t end = obj.find('"', start);
        // handle escaped
        while (end!=std::string::npos && obj[end-1]=='\\') end = obj.find('"', end+1);
        if (end==std::string::npos) return "";
        return obj.substr(start, end-start);
    } else {
        size_t start = p;
        size_t end = start;
        while (end<obj.size() && obj[end]!=',' && obj[end]!='}' && obj[end]!=']') end++;
        // trim
        while (start<end && isspace(obj[start])) start++;
        while (end>start && isspace(obj[end-1])) end--;
        return obj.substr(start, end-start);
    }
}

static double toDouble(const std::string& s, double def=0){
    if (s.empty()) return def;
    try { return std::stod(s); } catch(...){ return def; }
}
static int toInt(const std::string& s, int def=0){
    if (s.empty()) return def;
    try { return std::stoi(s); } catch(...){ return def; }
}

bool RobotDesign::fromJsonString(const std::string& json) {
    clear();
    // name
    std::string n = extractJsonValue(json, "name");
    if (!n.empty()) name = n;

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

    // parts array
    auto parseArrayObjects = [&](const std::string& key, auto callback){
        size_t kp = json.find("\""+key+"\"");
        if (kp==std::string::npos) return;
        size_t lb = json.find('[', kp);
        if (lb==std::string::npos) return;
        size_t rb = lb;
        int depth=0;
        for (size_t i=lb;i<json.size();++i){
            if (json[i]=='[') depth++;
            else if (json[i]==']') { depth--; if (depth==0){ rb=i; break; } }
        }
        std::string arr = json.substr(lb+1, rb-lb-1);
        // iterate objects {...}
        size_t pos=0;
        while (pos<arr.size()){
            size_t ob = arr.find('{', pos);
            if (ob==std::string::npos) break;
            int d=0;
            size_t oe=ob;
            for (size_t i=ob;i<arr.size();++i){
                if (arr[i]=='{') d++;
                else if (arr[i]=='}'){ d--; if (d==0){ oe=i; break; } }
            }
            std::string obj = arr.substr(ob, oe-ob+1);
            callback(obj);
            pos = oe+1;
        }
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

    parseArrayObjects("sensors", [&](const std::string& obj){
        DesignSensor s;
        s.id = toInt(extractJsonValue(obj, "id"));
        s.body = toInt(extractJsonValue(obj, "body"));
        s.localOffset.x = toDouble(extractJsonValue(obj, "offX"));
        s.localOffset.y = toDouble(extractJsonValue(obj, "offY"));
        s.radius = toDouble(extractJsonValue(obj, "r"), 0.25);
        sensors.push_back(s);
        nextSensorId = std::max(nextSensorId, s.id+1);
    });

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
