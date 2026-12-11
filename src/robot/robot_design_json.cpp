// RobotDesign JSON serialization (toJsonString / fromJsonString / file I/O).
#include "robot/robot_design.h"
#include "util/mini_json.h"
#include "util/key_names.h"
#include <functional>
#include <fstream>
#include <sstream>
#include <iostream>
#include <cctype>
#include <cmath>
#include <algorithm>
#include <filesystem>
#include <unordered_map>

namespace mech {

namespace {

// ---------------------------------------------------------------------------
// Writing: one function per item kind. Each writes one object (no separator); key order and
// number formatting are part of the file format and must not change.
// ---------------------------------------------------------------------------

// Robot-wide network extras; written only when something is on.
void writeBrain(std::ostream& oss, const BrainConfig& b) {
    if (b.clockCount)
        oss << "  \"brainClockCount\": " << b.clockCount << ", \"brainClockHz\": " << b.clockHz
            << ", \"brainClockEvolve\": " << (b.clockEvolve ? 1 : 0) << ",\n";
    if (b.memoryCells) oss << "  \"brainMemoryCells\": " << b.memoryCells << ",\n";
    if (b.goalCompass) oss << "  \"brainGoalCompass\": 1,\n";
    if (b.enemyCompass) oss << "  \"brainEnemyCompass\": 1,\n";
    if (b.energyEnabled)
        oss << "  \"brainEnergy\": 1, \"brainEnergyCapacity\": " << b.energyCapacity
            << ", \"brainEnergyRegen\": " << b.energyRegen << ", \"brainThrusterEnergy\": " << b.thrusterEnergy
            << ",\n";
}

void writePart(std::ostream& oss, const DesignPart& p) {
    static const char* kShape[] = {"box", "circle", "capsule", "polygon"};
    oss << "    {\"id\":" << p.id << ", \"name\":\"" << json::escape(p.name) << "\", \"shape\":\"" << kShape[p.shape]
        << "\", ";
    oss << "\"x\":" << p.pos.x << ", \"y\":" << p.pos.y << ", \"angle\":" << p.angle << ", ";
    if (p.shape == DesignPart::Circle)
        oss << "\"r\":" << p.radius << ", ";
    else
        oss << "\"w\":" << p.width << ", \"h\":" << p.height << ", ";
    if (p.shape == DesignPart::Polygon) {
        oss << "\"verts\": [";
        for (size_t k = 0; k < p.verts.size(); ++k) oss << (k ? ", " : "") << p.verts[k].x << ", " << p.verts[k].y;
        oss << "], ";
    }
    if (p.material != PartMaterial::Custom) oss << "\"material\":\"" << partMaterialName(p.material) << "\", ";
    oss << "\"mass\":" << p.mass << ", \"friction\":" << p.friction << ", \"restitution\":" << p.restitution;
    if (p.hp > 0.0) oss << ", \"hp\":" << p.hp;
    if (!p.art.empty()) oss << ", \"art\":\"" << json::escape(p.art) << "\"";
    if (!p.sockets.empty()) {
        oss << ", \"sockets\": [";
        for (size_t k = 0; k < p.sockets.size(); ++k) oss << (k ? ", " : "") << p.sockets[k].x << ", " << p.sockets[k].y;
        oss << "]";
    }
    oss << "}";
}

void writeJoint(std::ostream& oss, const DesignJoint& j) {
    oss << "    {\"id\":" << j.id << ", \"bodyA\":" << j.bodyA << ", \"bodyB\":" << j.bodyB << ", \"ax\":" << j.anchor.x
        << ", \"ay\":" << j.anchor.y << ", \"laAx\":" << j.localAnchorA.x << ", \"laAy\":" << j.localAnchorA.y
        << ", \"laBx\":" << j.localAnchorB.x << ", \"laBy\":" << j.localAnchorB.y
        << ", \"hasLocal\":" << (j.hasLocalAnchors ? 1 : 0) << ", \"maxForce\":" << j.maxForce
        << ", \"maxSpeed\":" << j.maxMotorSpeed << ", \"enabled\":" << (j.motorEnabled ? 1 : 0);
    if (j.limitEnabled) oss << ", \"limit\":1, \"lower\":" << j.lowerAngle << ", \"upper\":" << j.upperAngle;
    const DesignJoint dj;
    if (j.type != DesignJoint::Type::Hinge)
        oss << ", \"type\":\"" << jointTypeName(j.type) << "\", \"axis\":" << j.axisAngle
            << ", \"lowerT\":" << j.lowerTranslation << ", \"upperT\":" << j.upperTranslation;
    if (j.control != DesignJoint::Control::Speed) oss << ", \"control\":\"" << jointControlName(j.control) << "\"";
    if (j.control == DesignJoint::Control::Servo || j.servoGain != dj.servoGain)
        oss << ", \"servoGain\":" << j.servoGain;
    if (j.control == DesignJoint::Control::Spring || j.type == DesignJoint::Type::Wheel || j.springHz != dj.springHz ||
        j.springDamping != dj.springDamping)
        oss << ", \"springHz\":" << j.springHz << ", \"springDamping\":" << j.springDamping;
    if (j.breakForce > 0) oss << ", \"breakForce\":" << j.breakForce;
    if (j.senseLoad) oss << ", \"senseLoad\":1";
    oss << "}";
}

void writeThruster(std::ostream& oss, const DesignThruster& t) {
    oss << "    {\"id\":" << t.id << ", \"body\":" << t.body << ", \"offX\":" << t.localOffset.x
        << ", \"offY\":" << t.localOffset.y << ", \"dirX\":" << t.localDirection.x
        << ", \"dirY\":" << t.localDirection.y << ", \"maxForce\":" << t.maxForce;
    if (t.mode == DesignThruster::Mode::Impulse)
        oss << ", \"mode\":\"impulse\", \"impulse\":" << t.impulse << ", \"cooldown\":" << t.cooldown;
    if (t.mode == DesignThruster::Mode::Gun)
        oss << ", \"mode\":\"gun\", \"impulse\":" << t.impulse << ", \"cooldown\":" << t.cooldown
            << ", \"gunDamage\":" << t.damage << ", \"gunRange\":" << t.range;
    if (t.gimbalRange > 0) oss << ", \"gimbal\":" << t.gimbalRange;
    oss << "}";
}

void writeContactSensor(std::ostream& oss, const DesignSensor& s) {
    oss << "    {\"type\":\"contact\", \"id\":" << s.id << ", \"body\":" << s.body << ", \"offX\":" << s.localOffset.x
        << ", \"offY\":" << s.localOffset.y << ", \"r\":" << s.radius;
    if (s.senseForce) oss << ", \"senseForce\":1";
    if (s.senseSlope) oss << ", \"senseSlope\":1";
    if (s.senseHeight) oss << ", \"senseHeight\":1";
    if (s.senseAccel) oss << ", \"senseAccel\":1";
    if (s.grip != DesignSensor::Grip::None)
        oss << ", \"grip\":\"" << (s.grip == DesignSensor::Grip::Sticky ? "sticky" : "friction") << "\""
            << ", \"gripMinF\":" << s.gripMinFriction << ", \"gripMaxF\":" << s.gripMaxFriction
            << ", \"gripMaxForce\":" << s.gripMaxForce;
    oss << "}";
}

void writeRaySensor(std::ostream& oss, const DesignRaySensor& s) {
    oss << "    {\"type\":\"ray\", \"id\":" << s.id << ", \"body\":" << s.body << ", \"offX\":" << s.localOffset.x
        << ", \"offY\":" << s.localOffset.y << ", \"angle\":" << s.angle << ", \"fov\":" << s.fov
        << ", \"count\":" << s.count << ", \"range\":" << s.range << ", \"world\":" << (s.worldAligned ? 1 : 0);
    if (s.senseHitType) oss << ", \"hitType\":1";
    if (s.senseEnemy) oss << ", \"hitEnemy\":1";
    oss << "}";
}

void writeScanner(std::ostream& oss, const DesignScanner& s) {
    oss << "    {\"type\":\"scanner\", \"id\":" << s.id << ", \"body\":" << s.body << ", \"offX\":" << s.localOffset.x
        << ", \"offY\":" << s.localOffset.y << ", \"count\":" << s.count << ", \"spacing\":" << s.spacing
        << ", \"ahead\":" << s.startAhead << ", \"range\":" << s.range << "}";
}

// Test-drive hotkey ("tk*" keys: never collide with top-level/subsystem lookups).
void writeTestKey(std::ostream& oss, const TestKey& k) {
    oss << "    {\"tkKey\":\"" << json::escape(keyName(k.key)) << "\", \"tkSub\":" << k.subsystem;
    if (!k.skill.empty())
        oss << ", \"tkSkill\":\"" << json::escape(k.skill) << "\"";
    else if (!k.network.empty())
        oss << ", \"tkNet\":\"" << json::escape(k.network) << "\"";
    else
        oss << ", \"tkAuto\":1";
    oss << ", \"tkHold\":" << (k.hold ? 1 : 0) << "}";
}

// Test-drive default ("td*" keys) of one controller that is not Auto.
void writeTestDefault(std::ostream& oss, const TestDefault& d) {
    oss << "    {\"tdSub\":" << d.subsystem << ", \"tdKind\":\""
        << (d.kind == TestDefault::Kind::Skill     ? "skill"
            : d.kind == TestDefault::Kind::Network ? "net"
                                                   : "none")
        << "\"";
    if (d.kind == TestDefault::Kind::Skill) oss << ", \"tdSkill\":\"" << json::escape(d.skill) << "\"";
    if (d.kind == TestDefault::Kind::Network) oss << ", \"tdNet\":\"" << json::escape(d.network) << "\"";
    oss << "}";
}

// One object per line, comma separated. `written` / `total` count across calls, for arrays filled
// from several lists (sensors).
template <typename T>
void writeObjectLines(std::ostream& oss, const std::vector<T>& items, void (*write)(std::ostream&, const T&),
                      size_t& written, size_t total) {
    for (const T& item : items) {
        write(oss, item);
        if (++written < total) oss << ",";
        oss << "\n";
    }
}
template <typename T>
void writeObjectLines(std::ostream& oss, const std::vector<T>& items, void (*write)(std::ostream&, const T&)) {
    size_t written = 0;
    writeObjectLines(oss, items, write, written, items.size());
}

}  // namespace

std::string RobotDesign::toJsonString() const {
    std::ostringstream oss;
    oss << "{\n";
    oss << "  \"version\": 2,\n";
    oss << "  \"name\": \"" << json::escape(name) << "\",\n";
    oss << "  \"gravity\": [" << gravity.x << ", " << gravity.y << "],\n";
    oss << "  \"selfCollision\": " << (selfCollision ? 1 : 0) << ",\n";
    writeBrain(oss, brain);

    oss << "  \"parts\": [\n";
    writeObjectLines(oss, parts, writePart);
    oss << "  ],\n";
    oss << "  \"joints\": [\n";
    writeObjectLines(oss, joints, writeJoint);
    oss << "  ],\n";
    oss << "  \"thrusters\": [\n";
    writeObjectLines(oss, thrusters, writeThruster);
    oss << "  ],\n";
    // All sensors share one array, tagged by "type" (contact first, then ray, then scanner).
    oss << "  \"sensors\": [\n";
    const size_t sensorCount = sensors.size() + raySensors.size() + scanners.size();
    size_t written = 0;
    writeObjectLines(oss, sensors, writeContactSensor, written, sensorCount);
    writeObjectLines(oss, raySensors, writeRaySensor, written, sensorCount);
    writeObjectLines(oss, scanners, writeScanner, written, sensorCount);
    oss << "  ]";

    // The sections below are written only when present, so older designs keep byte-identical files.
    writeControllersJson(oss);
    if (!testKeys.empty()) {
        oss << ",\n  \"testKeys\": [\n";
        writeObjectLines(oss, testKeys, writeTestKey);
        oss << "  ]";
    }
    if (!testDefaults.empty()) {
        oss << ",\n  \"testDefaults\": [\n";
        writeObjectLines(oss, testDefaults, writeTestDefault);
        oss << "  ]";
    }
    oss << "\n}\n";
    return oss.str();
}

namespace {
const char* kMemberKeys[kDesignItemKindCount] = {"ownParts",   "ownJoints", "ownThrusters",
                                                 "ownSensors", "ownRays",   "ownScanners"};

// `, "key": {...}`: an embedded JSON object, its later lines indented by `indent`.
void writeEmbedded(std::ostream& oss, const std::string& key, const std::string& json, const std::string& indent) {
    std::string obj = json;
    while (!obj.empty() && isspace((unsigned char)obj.back())) obj.pop_back();
    oss << ", \"" << key << "\": ";
    for (char ch : obj) {
        oss << ch;
        if (ch == '\n') oss << indent;
    }
}

// A slot's own course / training keys, prefixed "skill" or "ctrl" (distinct
// prefixes: first-match lookups on a subsystem must never see a skill's keys).
void writeSlotSetup(std::ostream& oss, const SlotSetup& st, const std::string& pre, const std::string& indent) {
    if (!st.terrain.empty()) oss << ", \"" << pre << "Terrain\":\"" << json::escape(st.terrain) << "\"";
    if (!st.terrainGen.empty()) oss << ", \"" << pre << "TerrainGen\":\"" << json::escape(st.terrainGen) << "\"";
    if (st.terrainFlip) oss << ", \"" << pre << "TerrainFlip\":1";
    if (!st.trainingJson.empty()) writeEmbedded(oss, pre + "Training", st.trainingJson, indent);
}
}  // namespace

bool RobotDesign::itemExists(DesignItemKind k, int id) const {
    switch (k) {
        case DesignItemKind::Part: return findPart(id) != nullptr;
        case DesignItemKind::Joint: return findJoint(id) != nullptr;
        case DesignItemKind::Thruster: return findThruster(id) != nullptr;
        case DesignItemKind::Sensor: return findSensor(id) != nullptr;
        case DesignItemKind::RaySensor: return findRaySensor(id) != nullptr;
        case DesignItemKind::Scanner: return findScanner(id) != nullptr;
    }
    return false;
}

// One subsystem object. Subsystem-level keys come before "skills" (and
// "network"/"master" are always written) so first-match lookups never pick a
// skill's value. Member ids of deleted items are dropped here.
void RobotDesign::writeSubsystemJson(std::ostream& oss, const DesignSubsystem& s, const std::string& indent) const {
    const bool sw = s.mode == DesignSubsystem::Mode::Switched;
    oss << "{\"id\":" << s.id << ", \"name\":\"" << json::escape(s.name) << "\", \"mode\":\""
        << (sw ? "switched" : "single") << "\", \"scope\":\""
        << (s.scope == DesignSubsystem::Scope::All ? "all" : "own") << "\", \"hold\":" << s.holdTime
        << ", \"signals\":" << s.signalCount << ", \"peers\":[";
    for (size_t i = 0; i < s.readPeers.size(); ++i) oss << (i ? ", " : "") << s.readPeers[i];
    oss << "], \"network\":\"" << json::escape(s.network) << "\", \"master\":\"" << json::escape(s.master) << "\"";
    if (s.id != 0)
        for (int k = 0; k < kDesignItemKindCount; ++k) {
            std::vector<int> ids;
            for (int id : s.members[k])
                if (itemExists((DesignItemKind)k, id)) ids.push_back(id);
            if (ids.empty()) continue;
            oss << ", \"" << kMemberKeys[k] << "\":[";
            for (size_t i = 0; i < ids.size(); ++i) oss << (i ? ", " : "") << ids[i];
            oss << "]";
        }
    writeSlotSetup(oss, s.ctrlSetup, "ctrl", indent);
    if (!s.skills.empty()) {
        oss << ", \"skills\": [";
        for (size_t i = 0; i < s.skills.size(); ++i) {
            const DesignSkill& sk = s.skills[i];
            oss << (i ? "," : "") << "\n"
                << indent << "  {\"name\":\"" << json::escape(sk.name) << "\", \"network\":\""
                << json::escape(sk.network) << "\"";
            writeSlotSetup(oss, sk.setup, "skill", indent + "  ");
            if (!sk.fitnessJson.empty()) writeEmbedded(oss, "skillFitness", sk.fitnessJson, indent + "  ");
            oss << "}";
        }
        oss << "\n" << indent << "]";
    }
    oss << "}";
}

// An embedded object as written (its closing brace indented like its key):
// remove that indentation from every line after the first, so re-saving does
// not keep indenting it further.
static std::string dedentObject(const std::string& obj) {
    const size_t lastNl = obj.rfind('\n');
    if (lastNl == std::string::npos) return obj;
    size_t n = 0;
    while (lastNl + 1 + n < obj.size() && obj[lastNl + 1 + n] == ' ') ++n;
    std::string out;
    out.reserve(obj.size());
    for (size_t i = 0; i < obj.size(); ++i) {
        out += obj[i];
        if (obj[i] != '\n') continue;
        size_t k = 0;
        while (k < n && i + 1 < obj.size() && obj[i + 1] == ' ') {
            ++i;
            ++k;
        }
    }
    return out;
}

static SlotSetup readSlotSetup(const std::string& obj, const std::string& pre) {
    SlotSetup st;
    st.terrain = json::extractValue(obj, pre + "Terrain");
    st.terrainGen = json::extractValue(obj, pre + "TerrainGen");
    st.terrainFlip = json::toInt(json::extractValue(obj, pre + "TerrainFlip"), 0) != 0;
    st.trainingJson = dedentObject(json::extractObject(obj, pre + "Training"));
    return st;
}

static DesignSubsystem parseSubsystem(const std::string& obj, DesignSubsystem s) {
    using json::toDouble;
    using json::toInt;
    // Cut the skills array off so subsystem-level lookups cannot match inside it.
    std::string head = obj;
    std::vector<DesignSkill> skills;
    json::forEachArrayObject(obj, "skills", [&](const std::string& so) {
        DesignSkill sk;
        sk.name = json::extractValue(so, "name");
        sk.network = json::extractValue(so, "network");
        sk.setup = readSlotSetup(so, "skill");
        sk.fitnessJson = dedentObject(json::extractObject(so, "skillFitness"));
        skills.push_back(sk);
    });
    {
        // findKey semantics: keys are written before "skills", but be safe.
        const size_t p = head.find("\"skills\"");
        if (p != std::string::npos) head = head.substr(0, p) + "}";
    }
    s.id = toInt(json::extractValue(head, "id"), s.id);
    const std::string nm = json::extractValue(head, "name");
    if (!nm.empty()) s.name = nm;
    s.mode = json::extractValue(head, "mode") == "switched" ? DesignSubsystem::Mode::Switched
                                                            : DesignSubsystem::Mode::Single;
    const std::string scope = json::extractValue(head, "scope");
    if (scope == "all")
        s.scope = DesignSubsystem::Scope::All;
    else if (scope == "own")
        s.scope = DesignSubsystem::Scope::Own;
    s.holdTime = std::clamp(toDouble(json::extractValue(head, "hold"), 0.3), 0.0, 60.0);
    s.signalCount = std::clamp(toInt(json::extractValue(head, "signals"), 0), 0, 16);
    s.readPeers.clear();
    for (double v : json::parseNumberArray(head, "peers")) s.readPeers.push_back((int)v);
    s.network = json::extractValue(head, "network");
    s.master = json::extractValue(head, "master");
    for (int k = 0; k < kDesignItemKindCount; ++k) {
        s.members[k].clear();
        for (double v : json::parseNumberArray(head, kMemberKeys[k])) s.members[k].push_back((int)v);
    }
    s.ctrlSetup = readSlotSetup(head, "ctrl");
    s.skills = std::move(skills);
    return s;
}

// Controllers: written only when they differ from the classic single network.
void RobotDesign::writeControllersJson(std::ostream& oss) const {
    const DesignSubsystem defMain = makeMainSubsystem();
    const DesignSubsystem& m = mainSub;
    const bool mainDefault = m.mode == defMain.mode && m.scope == defMain.scope && m.network.empty() &&
                             m.master.empty() && m.skills.empty() && m.holdTime == defMain.holdTime &&
                             m.signalCount == 0 && m.readPeers.empty() && m.ctrlSetup.empty();
    if (!mainDefault) {
        oss << ",\n  \"main\": ";
        writeSubsystemJson(oss, m, "  ");
    }
    if (!subsystems.empty()) {
        oss << ",\n  \"subsystems\": [\n";
        for (size_t i = 0; i < subsystems.size(); ++i) {
            oss << "    ";
            writeSubsystemJson(oss, subsystems[i], "    ");
            oss << (i + 1 < subsystems.size() ? ",\n" : "\n");
        }
        oss << "  ]";
    }
}

using json::toDouble;
using json::toInt;

namespace {

// ---------------------------------------------------------------------------
// Reading: one function per item kind, from the item's JSON object. Missing keys take the
// defaults given here; out-of-range values are clamped.
// ---------------------------------------------------------------------------

void readBrain(const std::string& json, BrainConfig& b) {
    b.clockCount = std::clamp(toInt(json::extractValue(json, "brainClockCount"), 0), 0, 8);
    b.clockHz = std::clamp(toDouble(json::extractValue(json, "brainClockHz"), 1.0), 0.01, 20.0);
    b.clockEvolve = toInt(json::extractValue(json, "brainClockEvolve"), 0) != 0;
    b.memoryCells = std::clamp(toInt(json::extractValue(json, "brainMemoryCells"), 0), 0, 16);
    b.goalCompass = toInt(json::extractValue(json, "brainGoalCompass"), 0) != 0;
    b.enemyCompass = toInt(json::extractValue(json, "brainEnemyCompass"), 0) != 0;
    b.energyEnabled = toInt(json::extractValue(json, "brainEnergy"), 0) != 0;
    b.energyCapacity = std::max(1.0, toDouble(json::extractValue(json, "brainEnergyCapacity"), 200.0));
    b.energyRegen = std::max(0.0, toDouble(json::extractValue(json, "brainEnergyRegen"), 5.0));
    b.thrusterEnergy = std::max(0.0, toDouble(json::extractValue(json, "brainThrusterEnergy"), 1.0));
}

// "gravity": [x, y]
void readGravity(const std::string& json, Vec2& gravity) {
    size_t p = json.find("\"gravity\"");
    if (p != std::string::npos) {
        size_t lb = json.find('[', p);
        size_t rb = json.find(']', lb);
        if (lb != std::string::npos && rb != std::string::npos) {
            std::string arr = json.substr(lb + 1, rb - lb - 1);
            // split by comma
            size_t c = arr.find(',');
            if (c != std::string::npos) {
                gravity.x = toDouble(arr.substr(0, c));
                gravity.y = toDouble(arr.substr(c + 1));
            }
        }
    }
}

DesignPart readPart(const std::string& obj) {
    DesignPart p;
    p.id = toInt(json::extractValue(obj, "id"));
    std::string shape = json::extractValue(obj, "shape");
    p.shape = shape == "circle"    ? DesignPart::Circle
              : shape == "capsule" ? DesignPart::Capsule
              : shape == "polygon" ? DesignPart::Polygon
                                   : DesignPart::Box;
    p.name = json::extractValue(obj, "name");
    p.pos.x = toDouble(json::extractValue(obj, "x"));
    p.pos.y = toDouble(json::extractValue(obj, "y"));
    p.angle = toDouble(json::extractValue(obj, "angle"));
    if (p.shape == DesignPart::Circle) {
        p.radius = toDouble(json::extractValue(obj, "r"), 0.5);
    } else {
        p.width = std::max(0.05, toDouble(json::extractValue(obj, "w"), 0.6));
        p.height = std::max(0.05, toDouble(json::extractValue(obj, "h"), 0.4));
    }
    if (p.shape == DesignPart::Capsule) p.width = std::max(p.width, p.height);
    if (p.shape == DesignPart::Polygon) {
        std::vector<double> v = json::parseNumberArray(obj, "verts");
        for (size_t k = 0; k + 1 < v.size() && p.verts.size() < 8; k += 2) p.verts.push_back(Vec2(v[k], v[k + 1]));
        if (p.verts.size() < 3) p.makeRegularPolygon(5);
    }
    p.material = partMaterialFromName(json::extractValue(obj, "material"));
    p.mass = toDouble(json::extractValue(obj, "mass"), 1.0);
    p.friction = toDouble(json::extractValue(obj, "friction"), 0.6);
    p.restitution = toDouble(json::extractValue(obj, "restitution"), 0.1);
    p.hp = std::clamp(toDouble(json::extractValue(obj, "hp"), 0.0), 0.0, 100000.0);
    p.art = json::extractValue(obj, "art");
    {
        const std::vector<double> v = json::parseNumberArray(obj, "sockets");
        for (size_t k = 0; k + 1 < v.size() && p.sockets.size() < 16; k += 2) p.sockets.push_back(Vec2(v[k], v[k + 1]));
    }
    return p;
}

DesignJoint readJoint(const std::string& obj) {
    DesignJoint j;
    j.id = toInt(json::extractValue(obj, "id"));
    j.bodyA = toInt(json::extractValue(obj, "bodyA"));
    j.bodyB = toInt(json::extractValue(obj, "bodyB"));
    j.anchor.x = toDouble(json::extractValue(obj, "ax"));
    j.anchor.y = toDouble(json::extractValue(obj, "ay"));
    j.localAnchorA.x = toDouble(json::extractValue(obj, "laAx"));
    j.localAnchorA.y = toDouble(json::extractValue(obj, "laAy"));
    j.localAnchorB.x = toDouble(json::extractValue(obj, "laBx"));
    j.localAnchorB.y = toDouble(json::extractValue(obj, "laBy"));
    j.hasLocalAnchors = toInt(json::extractValue(obj, "hasLocal")) != 0;
    j.maxForce = toDouble(json::extractValue(obj, "maxForce"), 60);
    j.maxMotorSpeed = toDouble(json::extractValue(obj, "maxSpeed"), 8);
    j.motorEnabled = toInt(json::extractValue(obj, "enabled"), 1) != 0;
    j.limitEnabled = toInt(json::extractValue(obj, "limit"), 0) != 0;
    j.lowerAngle = std::clamp(toDouble(json::extractValue(obj, "lower"), -1.2), -3.0, 3.0);
    j.upperAngle = std::clamp(toDouble(json::extractValue(obj, "upper"), 1.2), -3.0, 3.0);
    {
        const std::string type = json::extractValue(obj, "type");
        j.type = type == "Piston"  ? DesignJoint::Type::Piston
                 : type == "Wheel" ? DesignJoint::Type::Wheel
                                   : DesignJoint::Type::Hinge;
        const std::string ctl = json::extractValue(obj, "control");
        j.control = ctl == "Servo"     ? DesignJoint::Control::Servo
                    : ctl == "Spring"  ? DesignJoint::Control::Spring
                    : ctl == "Passive" ? DesignJoint::Control::Passive
                                       : DesignJoint::Control::Speed;
        const DesignJoint dj;
        j.axisAngle = toDouble(json::extractValue(obj, "axis"), dj.axisAngle);
        j.lowerTranslation = std::clamp(toDouble(json::extractValue(obj, "lowerT"), dj.lowerTranslation), -5.0, 5.0);
        j.upperTranslation = std::clamp(toDouble(json::extractValue(obj, "upperT"), dj.upperTranslation), -5.0, 5.0);
        j.servoGain = std::clamp(toDouble(json::extractValue(obj, "servoGain"), dj.servoGain), 0.0, 200.0);
        j.springHz = std::clamp(toDouble(json::extractValue(obj, "springHz"), dj.springHz), 0.0, 60.0);
        j.springDamping = std::clamp(toDouble(json::extractValue(obj, "springDamping"), dj.springDamping), 0.0, 10.0);
        j.breakForce = std::max(0.0, toDouble(json::extractValue(obj, "breakForce"), 0.0));
        j.senseLoad = toInt(json::extractValue(obj, "senseLoad"), 0) != 0;
    }
    return j;
}

DesignThruster readThruster(const std::string& obj) {
    DesignThruster t;
    t.id = toInt(json::extractValue(obj, "id"));
    t.body = toInt(json::extractValue(obj, "body"));
    t.localOffset.x = toDouble(json::extractValue(obj, "offX"));
    t.localOffset.y = toDouble(json::extractValue(obj, "offY"));
    t.localDirection.x = toDouble(json::extractValue(obj, "dirX"), 0);
    t.localDirection.y = toDouble(json::extractValue(obj, "dirY"), 1);
    t.maxForce = toDouble(json::extractValue(obj, "maxForce"), 12);
    const std::string mode = json::extractValue(obj, "mode");
    t.mode = mode == "impulse" ? DesignThruster::Mode::Impulse
             : mode == "gun"   ? DesignThruster::Mode::Gun
                               : DesignThruster::Mode::Continuous;
    t.damage = std::clamp(toDouble(json::extractValue(obj, "gunDamage"), 10.0), 0.0, 10000.0);
    t.range = std::clamp(toDouble(json::extractValue(obj, "gunRange"), 8.0), 0.1, 200.0);
    t.impulse = std::clamp(toDouble(json::extractValue(obj, "impulse"), 4.0), 0.0, 500.0);
    t.cooldown = std::clamp(toDouble(json::extractValue(obj, "cooldown"), 1.0), 0.05, 60.0);
    t.gimbalRange = std::clamp(toDouble(json::extractValue(obj, "gimbal"), 0.0), 0.0, M_PI);
    return t;
}

DesignSensor readContactSensor(const std::string& obj) {
    DesignSensor s;
    s.id = toInt(json::extractValue(obj, "id"));
    s.body = toInt(json::extractValue(obj, "body"));
    s.localOffset.x = toDouble(json::extractValue(obj, "offX"));
    s.localOffset.y = toDouble(json::extractValue(obj, "offY"));
    s.radius = toDouble(json::extractValue(obj, "r"), 0.25);
    s.senseForce = toInt(json::extractValue(obj, "senseForce"), 0) != 0;
    s.senseSlope = toInt(json::extractValue(obj, "senseSlope"), 0) != 0;
    s.senseHeight = toInt(json::extractValue(obj, "senseHeight"), 0) != 0;
    s.senseAccel = toInt(json::extractValue(obj, "senseAccel"), 0) != 0;
    const std::string grip = json::extractValue(obj, "grip");
    s.grip = grip == "sticky"     ? DesignSensor::Grip::Sticky
             : grip == "friction" ? DesignSensor::Grip::Friction
                                  : DesignSensor::Grip::None;
    s.gripMinFriction = std::clamp(toDouble(json::extractValue(obj, "gripMinF"), 0.05), 0.0, 3.0);
    s.gripMaxFriction = std::clamp(toDouble(json::extractValue(obj, "gripMaxF"), 1.5), 0.0, 3.0);
    s.gripMaxForce = std::max(0.0, toDouble(json::extractValue(obj, "gripMaxForce"), 80.0));
    return s;
}

DesignRaySensor readRaySensor(const std::string& obj) {
    DesignRaySensor s;
    s.id = toInt(json::extractValue(obj, "id"));
    s.body = toInt(json::extractValue(obj, "body"));
    s.localOffset.x = toDouble(json::extractValue(obj, "offX"));
    s.localOffset.y = toDouble(json::extractValue(obj, "offY"));
    s.angle = toDouble(json::extractValue(obj, "angle"), -0.5);
    s.fov = std::clamp(toDouble(json::extractValue(obj, "fov"), 1.0), 0.0, 2.0 * M_PI);
    s.count = std::clamp(toInt(json::extractValue(obj, "count"), 5), 1, 64);
    s.range = std::clamp(toDouble(json::extractValue(obj, "range"), 3.0), 0.1, 50.0);
    s.worldAligned = toInt(json::extractValue(obj, "world"), 1) != 0;
    s.senseHitType = toInt(json::extractValue(obj, "hitType"), 0) != 0;
    s.senseEnemy = toInt(json::extractValue(obj, "hitEnemy"), 0) != 0;
    return s;
}

DesignScanner readScanner(const std::string& obj) {
    DesignScanner sc;
    sc.id = toInt(json::extractValue(obj, "id"));
    sc.body = toInt(json::extractValue(obj, "body"));
    sc.localOffset.x = toDouble(json::extractValue(obj, "offX"));
    sc.localOffset.y = toDouble(json::extractValue(obj, "offY"));
    sc.count = std::clamp(toInt(json::extractValue(obj, "count"), 5), 1, 32);
    sc.spacing = std::clamp(toDouble(json::extractValue(obj, "spacing"), 0.4), 0.05, 5.0);
    sc.startAhead = std::clamp(toDouble(json::extractValue(obj, "ahead"), 0.3), -5.0, 10.0);
    sc.range = std::clamp(toDouble(json::extractValue(obj, "range"), 2.0), 0.1, 20.0);
    return sc;
}

}  // namespace

bool RobotDesign::fromJsonString(const std::string& json) {
    clear();
    const std::string n = json::extractValue(json, "name");
    if (!n.empty()) name = n;
    selfCollision = toInt(json::extractValue(json, "selfCollision"), 0) != 0;
    readBrain(json, brain);
    readGravity(json, gravity);

    const auto forEach = [&](const std::string& key, const std::function<void(const std::string&)>& cb) {
        mech::json::forEachArrayObject(json, key, cb);
    };
    // Appends an item and keeps the id counter of its kind ahead of every loaded id.
    const auto add = [](auto& list, int& nextId, const auto& item) {
        list.push_back(item);
        nextId = std::max(nextId, item.id + 1);
    };
    forEach("parts", [&](const std::string& obj) { add(parts, nextPartId, readPart(obj)); });
    forEach("joints", [&](const std::string& obj) { add(joints, nextJointId, readJoint(obj)); });
    forEach("thrusters", [&](const std::string& obj) { add(thrusters, nextThrusterId, readThruster(obj)); });
    // All sensors share one array, tagged by "type" (untagged = contact).
    forEach("sensors", [&](const std::string& obj) {
        const std::string type = json::extractValue(obj, "type");
        if (type == "ray")
            add(raySensors, nextRaySensorId, readRaySensor(obj));
        else if (type == "scanner")
            add(scanners, nextScannerId, readScanner(obj));
        else
            add(sensors, nextSensorId, readContactSensor(obj));
    });
    // Legacy: ray sensors in their own top-level array.
    forEach("raySensors", [&](const std::string& obj) { add(raySensors, nextRaySensorId, readRaySensor(obj)); });

    readControllersJson(json);
    readTestDriveJson(json);
    return true;
}

// "main" and "subsystems": every item ends up owned by at most one subsystem, peers are valid.
void RobotDesign::readControllersJson(const std::string& json) {
    const std::string m = json::extractObject(json, "main");
    if (!m.empty()) {
        mainSub = parseSubsystem(m, makeMainSubsystem());
        mainSub.id = 0;
        mainSub.name = "main";
        for (auto& l : mainSub.members) l.clear();
    }
    json::forEachArrayObject(json, "subsystems", [&](const std::string& obj) {
        DesignSubsystem s;
        s = parseSubsystem(obj, s);
        if (s.id <= 0 || findSubsystem(s.id)) s.id = nextSubsystemId;
        if (s.name.empty()) s.name = "sub" + std::to_string(s.id);
        subsystems.push_back(s);
        nextSubsystemId = std::max(nextSubsystemId, s.id + 1);
    });
    // An item belongs to at most one subsystem: the first one listing it.
    for (size_t i = 0; i < subsystems.size(); ++i)
        for (int k = 0; k < kDesignItemKindCount; ++k)
            for (size_t j = i + 1; j < subsystems.size(); ++j) {
                auto& l = subsystems[j].members[k];
                l.erase(std::remove_if(l.begin(), l.end(),
                                       [&](int id) { return subsystems[i].owns((DesignItemKind)k, id); }),
                        l.end());
            }
    auto validPeers = [&](DesignSubsystem& s) {
        std::vector<int> keep;
        for (int p : s.readPeers)
            if (p != s.id && findSubsystem(p) && std::find(keep.begin(), keep.end(), p) == keep.end())
                keep.push_back(p);
        s.readPeers = keep;
    };
    validPeers(mainSub);
    for (auto& s : subsystems) validPeers(s);
}

// Test-drive hotkeys and defaults. Dropped: bindings to a missing controller, an unknown key or a
// key already bound; defaults that name nothing or duplicate another.
void RobotDesign::readTestDriveJson(const std::string& json) {
    json::forEachArrayObject(json, "testKeys", [&](const std::string& obj) {
        TestKey k;
        k.key = parseKeyName(json::extractValue(obj, "tkKey"));
        k.subsystem = toInt(json::extractValue(obj, "tkSub"), 0);
        k.skill = json::extractValue(obj, "tkSkill");
        k.network = json::extractValue(obj, "tkNet");
        k.hold = toInt(json::extractValue(obj, "tkHold"), 0) != 0;
        const bool isAuto = toInt(json::extractValue(obj, "tkAuto"), 0) != 0;
        if (isAuto) {
            k.skill.clear();
            k.network.clear();
        }
        if (k.key <= 0 || !findSubsystem(k.subsystem) || (k.isAuto() && !isAuto)) return;
        for (const auto& o : testKeys)
            if (o.key == k.key) return;
        testKeys.push_back(k);
    });
    json::forEachArrayObject(json, "testDefaults", [&](const std::string& obj) {
        TestDefault d;
        d.subsystem = toInt(json::extractValue(obj, "tdSub"), 0);
        const std::string kind = json::extractValue(obj, "tdKind");
        if (kind == "skill") {
            d.kind = TestDefault::Kind::Skill;
            d.skill = json::extractValue(obj, "tdSkill");
        } else if (kind == "net") {
            d.kind = TestDefault::Kind::Network;
            d.network = json::extractValue(obj, "tdNet");
        } else if (kind == "none")
            d.kind = TestDefault::Kind::None;
        else
            return;
        if (!findSubsystem(d.subsystem) || testDefaultFor(d.subsystem)) return;
        if ((d.kind == TestDefault::Kind::Skill && d.skill.empty()) ||
            (d.kind == TestDefault::Kind::Network && d.network.empty()))
            return;
        testDefaults.push_back(d);
    });
}

namespace {
namespace fs = std::filesystem;

// `target` relative to `baseDir` (forward slashes). Files more than two levels
// up are stored absolute instead (a long ../../.. chain breaks when the design moves).
std::string relativeTo(const std::string& target, const fs::path& baseDir) {
    if (target.empty()) return target;
    try {
        const fs::path abs = fs::absolute(target).lexically_normal();
        fs::path rel = fs::proximate(abs, fs::absolute(baseDir.empty() ? fs::path(".") : baseDir));
        int up = 0;
        for (const auto& part : rel)
            if (part == "..") ++up;
        return (rel.empty() || up > 2 ? abs : rel).generic_string();
    } catch (...) {}
    return target;
}
// A stored link resolved against the design file's directory.
std::string resolveFrom(const std::string& stored, const fs::path& baseDir) {
    if (stored.empty()) return stored;
    fs::path p(stored);
    if (p.is_absolute() || baseDir.empty()) return p.lexically_normal().generic_string();
    return (baseDir / p).lexically_normal().generic_string();
}
}  // namespace

std::string RobotDesign::fileText(const std::string& path, const DesignLinks* links) const {
    std::string text;
    {
        // Controller network paths are stored relative to the design file.
        RobotDesign rel = *this;
        const fs::path dir = fs::path(path).parent_path();
        rel.forEachNetworkPath([&](std::string& p) { p = relativeTo(p, dir); });
        text = rel.toJsonString();
    }
    if (links && !links->empty()) {
        const fs::path dir = fs::path(path).parent_path();
        std::ostringstream extra;
        auto put = [&](const char* key, const std::string& v, bool isPath) {
            if (v.empty()) return;
            extra << ",\n  \"" << key << "\": \"" << json::escape(isPath ? relativeTo(v, dir) : v) << "\"";
        };
        put("linkNetwork", links->network, true);
        put("linkTerrain", links->terrain, true);
        if (links->terrain.empty()) put("linkTerrainGen", links->terrainGen, false);
        auto putObject = [&](const char* key, std::string obj) {
            if (obj.empty()) return;
            // Indent the embedded object one level.
            while (!obj.empty() && isspace((unsigned char)obj.back())) obj.pop_back();
            extra << ",\n  \"" << key << "\": ";
            for (char ch : obj) {
                extra << ch;
                if (ch == '\n') extra << "  ";
            }
        };
        putObject("training", links->trainingJson);
        putObject("fitness", links->fitnessJson);
        // Insert after the last top-level value (just before the final brace).
        size_t close = text.rfind('}');
        if (close != std::string::npos) {
            while (close > 0 && isspace((unsigned char)text[close - 1])) --close;
            text.insert(close, extra.str());
        }
    }
    return text;
}
bool RobotDesign::saveToFile(const std::string& path, const DesignLinks* links) const {
    std::ofstream f(path);
    if (!f) return false;
    f << fileText(path, links);
    return f.good();
}
bool RobotDesign::loadFromText(const std::string& content, const std::string& path, DesignLinks* links) {
    if (!fromJsonString(content)) return false;
    const fs::path dir = fs::path(path).parent_path();
    forEachNetworkPath([&](std::string& np) { np = resolveFrom(np, dir); });
    if (links) {
        *links = DesignLinks();
        links->fitnessJson = json::extractObject(content, "fitness");
        links->trainingJson = json::extractObject(content, "training");
        links->network = resolveFrom(json::extractValue(content, "linkNetwork"), dir);
        links->terrain = resolveFrom(json::extractValue(content, "linkTerrain"), dir);
        links->terrainGen = json::extractValue(content, "linkTerrainGen");
    }
    return true;
}
bool RobotDesign::loadFromFile(const std::string& path, DesignLinks* links) {
    std::vector<std::string> candidates;
    candidates.reserve(6);
    candidates.push_back(path);
    bool isAbs = !path.empty() && (path[0] == '/' || path[0] == '\\' || (path.size() >= 2 && path[1] == ':'));
    if (!isAbs) {
        candidates.push_back("../" + path);
        candidates.push_back("../../" + path);
        candidates.push_back("../../../" + path);
        try {
            fs::path cwd = fs::current_path();
            candidates.push_back((cwd / path).string());
            candidates.push_back((cwd.parent_path() / path).string());
            candidates.push_back((cwd.parent_path().parent_path() / path).string());
        } catch (...) {}
    }
    // Deduplicate while preserving order
    {
        std::vector<std::string> uniq;
        for (auto& c : candidates) {
            if (std::find(uniq.begin(), uniq.end(), c) == uniq.end()) uniq.push_back(c);
        }
        candidates.swap(uniq);
    }
    for (auto& p : candidates) {
        std::ifstream f(p);
        if (!f) continue;
        std::stringstream ss;
        ss << f.rdbuf();
        std::string content = ss.str();
        if (content.empty()) continue;
        if (loadFromText(content, p, links)) {
            if (p != path) std::cout << "Loaded design from " << p << " (requested " << path << ")\n";
            return true;
        } else {
            std::cerr << "Failed to parse " << p << "\n";
            return false;
        }
    }
    std::cerr << "Failed to load " << path << " (tried ";
    for (size_t i = 0; i < candidates.size(); ++i) {
        if (i) std::cerr << ", ";
        std::cerr << candidates[i];
    }
    std::cerr << ")\n";
    return false;
}

}  // namespace mech
