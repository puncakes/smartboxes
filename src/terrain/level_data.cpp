#include "terrain/level_data.h"
#include "terrain/level_events.h"
#include "util/mini_json.h"
#include <algorithm>
#include <sstream>

namespace mech {

namespace {
const char* const kZoneKinds[kLevelZoneKindCount] = {"goal", "hazard", "checkpoint", "switch", "trigger", "exit", "interact"};
const char* const kObjectiveTypes[kLevelObjectiveTypeCount] = {"reach_zone", "collect", "survive", "stay_in_zone",
                                                               "destroy",    "deliver", "protect"};
const char* const kEnemyKinds[kLevelEnemyKindCount] = {"target", "turret", "drone"};
const char* const kPropKinds[kLevelPropKindCount] = {"crate", "platform", "door"};
const char* const kControls[kLevelControlCount] = {"autonomous", "piloted", "assisted"};
const char* const kAssists[kLevelAssistCount] = {"waypoint", "recover", "extra_time", "air_strike"};
const char* const kAssistLabels[kLevelAssistCount] = {"Waypoint", "Recover", "+10 s", "Air strike"};

template <typename E, size_t N>
E enumFromName(const char* const (&names)[N], const std::string& s, E def) {
    for (size_t i = 0; i < N; ++i)
        if (s == names[i]) return (E)i;
    return def;
}

std::string fmtSeconds(double s) {
    std::ostringstream o;
    o.precision(3);
    o << s << " s";
    return o.str();
}
}  // namespace

const char* levelZoneKindName(LevelZone::Kind k) {
    const int i = (int)k;
    return i >= 0 && i < kLevelZoneKindCount ? kZoneKinds[i] : kZoneKinds[0];
}
const char* levelEnemyKindName(LevelEnemy::Kind k) {
    const int i = (int)k;
    return i >= 0 && i < kLevelEnemyKindCount ? kEnemyKinds[i] : kEnemyKinds[0];
}

const char* levelPropKindName(LevelProp::Kind k) {
    const int i = (int)k;
    return i >= 0 && i < kLevelPropKindCount ? kPropKinds[i] : kPropKinds[0];
}

// Platforms go to pos + travel and back at a steady speed.
Vec2 LevelProp::posAt(double time) const {
    const double len = travel.length();
    if (kind != Kind::Platform || len <= 1e-9 || speed <= 1e-9) return pos;
    const double period = 2.0 * len / speed, t = std::fmod(time, period) / period;  // 0..1
    return pos + travel * (t < 0.5 ? 2.0 * t : 2.0 - 2.0 * t);
}

// Drones fly a triangle wave around pos.x; everything else stays put.
Vec2 LevelEnemy::posAt(double time) const {
    if (kind != Kind::Drone || patrol <= 1e-9 || speed <= 1e-9) return pos;
    const double period = 4.0 * patrol / speed, t = std::fmod(time, period) / period;  // 0..1
    const double tri = t < 0.25 ? 4.0 * t : t < 0.75 ? 2.0 - 4.0 * t : 4.0 * t - 4.0;  // 0, 1, 0, -1, 0
    return Vec2(pos.x + patrol * tri, pos.y);
}

const char* levelObjectiveTypeName(LevelObjective::Type t) {
    const int i = (int)t;
    return i >= 0 && i < kLevelObjectiveTypeCount ? kObjectiveTypes[i] : kObjectiveTypes[0];
}
const char* levelControlName(LevelControl c) {
    const int i = (int)c;
    return i >= 0 && i < kLevelControlCount ? kControls[i] : kControls[0];
}

const char* levelAssistName(LevelAssist::Type t) {
    const int i = (int)t;
    return i >= 0 && i < kLevelAssistCount ? kAssists[i] : kAssists[0];
}
const char* levelAssistLabel(LevelAssist::Type t) {
    const int i = (int)t;
    return i >= 0 && i < kLevelAssistCount ? kAssistLabels[i] : kAssistLabels[0];
}
bool levelAssistFromName(const std::string& name, LevelAssist::Type& out) {
    for (int i = 0; i < kLevelAssistCount; ++i)
        if (name == kAssists[i]) {
            out = (LevelAssist::Type)i;
            return true;
        }
    return false;
}

int LevelData::assistUses(LevelAssist::Type t) const {
    for (const LevelAssist& a : assists)
        if (a.type == t) return a.uses;
    return 0;
}

void LevelData::setAssistUses(LevelAssist::Type t, int uses) {
    assists.erase(std::remove_if(assists.begin(), assists.end(), [&](const LevelAssist& a) { return a.type == t; }),
                  assists.end());
    if (uses <= 0) return;
    LevelAssist a;
    a.type = t;
    a.uses = uses;
    // Kept in type order, so the file does not depend on the order they were set in.
    assists.insert(std::upper_bound(assists.begin(), assists.end(), a,
                                    [](const LevelAssist& x, const LevelAssist& y) { return x.type < y.type; }),
                   a);
}

int LevelData::requiredCount() const {
    int n = 0;
    for (const auto& o : objectives)
        if (!o.optional) ++n;
    return n;
}

const LevelZone* LevelData::findZone(int id) const {
    for (const auto& z : zones)
        if (z.id == id) return &z;
    return nullptr;
}

int LevelData::nextZoneId() const {
    int id = 1;
    for (const auto& z : zones) id = std::max(id, z.id + 1);
    return id;
}

int LevelData::nextItemId() const {
    int id = 1;
    for (const auto& it : items) id = std::max(id, it.id + 1);
    return id;
}

int LevelData::nextEnemyId() const {
    int id = 1;
    for (const auto& e : enemies) id = std::max(id, e.id + 1);
    return id;
}

int LevelData::nextPropId() const {
    int id = 1;
    for (const auto& p : props) id = std::max(id, p.id + 1);
    return id;
}

int LevelData::crateCount() const {
    int n = 0;
    for (const auto& p : props)
        if (p.kind == LevelProp::Kind::Crate) ++n;
    return n;
}

int LevelData::cratesNeeded(const LevelObjective& o) const {
    const int all = crateCount();
    return o.count > 0 ? std::min(o.count, all) : all;
}

int LevelData::enemiesNeeded(const LevelObjective& o) const {
    const int all = (int)enemies.size();
    return o.count > 0 ? std::min(o.count, all) : all;
}

int LevelData::itemsNeeded(const LevelObjective& o) const {
    const int all = (int)items.size();
    return o.count > 0 ? std::min(o.count, all) : all;
}

std::string LevelData::describe(const LevelObjective& o) const {
    std::string s;
    switch (o.type) {
        case LevelObjective::Type::ReachZone:
        case LevelObjective::Type::StayInZone: {
            const LevelZone* z = findZone(o.zoneId);
            const std::string zone =
                z ? std::string(levelZoneKindName(z->kind)) + " zone " + std::to_string(z->id) : "a missing zone";
            s = o.type == LevelObjective::Type::ReachZone ? "Reach " + zone
                                                          : "Stay in " + zone + " for " + fmtSeconds(o.seconds);
            break;
        }
        case LevelObjective::Type::CollectItems: {
            const int need = itemsNeeded(o);
            s = o.count > 0 ? "Collect " + std::to_string(need) + (need == 1 ? " item" : " items")
                            : "Collect all items";
            break;
        }
        case LevelObjective::Type::Survive: s = "Survive " + fmtSeconds(o.seconds); break;
        case LevelObjective::Type::DestroyEnemies: {
            const int need = enemiesNeeded(o);
            s = o.count > 0 ? "Destroy " + std::to_string(need) + (need == 1 ? " enemy" : " enemies")
                            : "Destroy all enemies";
            break;
        }
        case LevelObjective::Type::Deliver: {
            const LevelZone* z = findZone(o.zoneId);
            const int need = cratesNeeded(o);
            // Kept short (it is a button label): the zone's kind is on the row below it.
            s = (o.count > 0 ? "Deliver " + std::to_string(need) + (need == 1 ? " crate" : " crates")
                             : std::string("Deliver crates")) +
                " to " + (z ? "zone " + std::to_string(z->id) : std::string("a missing zone"));
            break;
        }
        case LevelObjective::Type::Protect: {
            const int need = cratesNeeded(o);
            s = o.count > 0 ? "Keep " + std::to_string(need) + (need == 1 ? " crate" : " crates") + " intact"
                            : "Keep every crate intact";
            break;
        }
    }
    if (o.optional) s += " (bonus)";
    return s;
}

void LevelData::mirrorX(double about) {
    for (auto& z : zones) z.pos.x = 2.0 * about - z.pos.x;
    for (auto& it : items) it.pos.x = 2.0 * about - it.pos.x;
    for (auto& e : enemies) e.pos.x = 2.0 * about - e.pos.x;
    for (auto& p : props) {
        p.pos.x = 2.0 * about - p.pos.x;
        p.travel.x = -p.travel.x;
    }
    for (auto& e : events) {
        e.pos.x = 2.0 * about - e.pos.x;
        for (auto& a : e.actions)
            if (a.hasPoint()) a.pos.x = 2.0 * about - a.pos.x;
    }
    for (auto& s : spawners) s.pos.x = 2.0 * about - s.pos.x;
    for (auto& c : npcs) c.pos.x = 2.0 * about - c.pos.x;
}

std::string LevelData::toJsonMembers() const {
    if (empty()) return "";
    std::ostringstream o;
    o.precision(9);
    if (timeLimit > 0.0) o << ",\n  \"lvTimeLimit\": " << timeLimit;
    if (sequential) o << ",\n  \"lvSequential\": 1";
    if (control != LevelControl::Autonomous) o << ",\n  \"lvControl\": \"" << levelControlName(control) << "\"";
    if (variation > 0.0) o << ",\n  \"lvVariation\": " << variation;
    if (parTime > 0.0) o << ",\n  \"lvParTime\": " << parTime;
    if (!brief.empty()) o << ",\n  \"lvBrief\": \"" << json::escape(brief) << "\"";
    if (attemptOnly) o << ",\n  \"lvAttemptOnly\": 1";
    if (location) o << ",\n  \"lvLocation\": 1";
    if (proof.set())
        o << ",\n  \"lvProofHash\": \"" << json::escape(proof.hash) << "\",\n  \"lvProofTime\": " << proof.time
          << ",\n  \"lvProofHelp\": \"" << json::escape(proof.help) << "\"";
    if (budget > 0) o << ",\n  \"lvBudget\": " << budget;
    if (!zones.empty()) {
        o << ",\n  \"lvZones\": [\n";
        for (size_t i = 0; i < zones.size(); ++i) {
            const auto& z = zones[i];
            o << "    {\"id\": " << z.id << ", \"kind\": \"" << levelZoneKindName(z.kind) << "\", \"x\": " << z.pos.x
              << ", \"y\": " << z.pos.y << ", \"w\": " << z.w << ", \"h\": " << z.h;
            if (!z.name.empty()) o << ", \"zName\": \"" << json::escape(z.name) << "\"";
            if (!z.target.empty()) o << ", \"zTarget\": \"" << json::escape(z.target) << "\"";
            o << "}" << (i + 1 < zones.size() ? "," : "") << "\n";
        }
        o << "  ]";
    }
    if (!items.empty()) {
        o << ",\n  \"lvItems\": [\n";
        for (size_t i = 0; i < items.size(); ++i) {
            const auto& it = items[i];
            o << "    {\"id\": " << it.id << ", \"x\": " << it.pos.x << ", \"y\": " << it.pos.y
              << ", \"r\": " << it.radius << "}" << (i + 1 < items.size() ? "," : "") << "\n";
        }
        o << "  ]";
    }
    if (!objectives.empty()) {
        o << ",\n  \"lvObjectives\": [\n";
        for (size_t i = 0; i < objectives.size(); ++i) {
            const auto& ob = objectives[i];
            o << "    {\"type\": \"" << levelObjectiveTypeName(ob.type) << "\"";
            if (ob.usesZone()) o << ", \"zone\": " << ob.zoneId;
            if (ob.usesCount()) o << ", \"count\": " << ob.count;
            if (ob.usesSeconds()) o << ", \"seconds\": " << ob.seconds;
            if (ob.optional) o << ", \"optional\": 1";
            o << "}" << (i + 1 < objectives.size() ? "," : "") << "\n";
        }
        o << "  ]";
    }
    if (!assists.empty()) {
        o << ",\n  \"lvAssists\": [\n";
        for (size_t i = 0; i < assists.size(); ++i)
            o << "    {\"type\": \"" << levelAssistName(assists[i].type) << "\", \"uses\": " << assists[i].uses << "}"
              << (i + 1 < assists.size() ? "," : "") << "\n";
        o << "  ]";
    }
    if (!enemies.empty()) {
        o << ",\n  \"lvEnemies\": [\n";
        for (size_t i = 0; i < enemies.size(); ++i) {
            const auto& e = enemies[i];
            o << "    {\"id\": " << e.id << ", \"kind\": \"" << levelEnemyKindName(e.kind) << "\", \"x\": " << e.pos.x
              << ", \"y\": " << e.pos.y << ", \"r\": " << e.radius << ", \"hp\": " << e.hp;
            if (e.shoots())
                o << ", \"range\": " << e.range << ", \"damage\": " << e.damage << ", \"cooldown\": " << e.cooldown;
            if (e.kind == LevelEnemy::Kind::Drone) o << ", \"patrol\": " << e.patrol << ", \"speed\": " << e.speed;
            if (!e.robot.empty()) o << ", \"robot\": \"" << json::escape(e.robot) << "\"";
            o << "}" << (i + 1 < enemies.size() ? "," : "") << "\n";
        }
        o << "  ]";
    }
    if (!props.empty()) {
        o << ",\n  \"lvProps\": [\n";
        for (size_t i = 0; i < props.size(); ++i) {
            const auto& p = props[i];
            o << "    {\"id\": " << p.id << ", \"kind\": \"" << levelPropKindName(p.kind) << "\", \"x\": " << p.pos.x
              << ", \"y\": " << p.pos.y << ", \"w\": " << p.w << ", \"h\": " << p.h;
            if (p.kind == LevelProp::Kind::Crate) {
                o << ", \"mass\": " << p.mass;
                if (p.hp > 0.0) o << ", \"hp\": " << p.hp;
            } else {
                o << ", \"dx\": " << p.travel.x << ", \"dy\": " << p.travel.y << ", \"speed\": " << p.speed;
            }
            if (p.kind == LevelProp::Kind::Door) {
                o << ", \"zone\": " << p.zoneId;
                if (p.latch) o << ", \"latch\": 1";
            }
            o << "}" << (i + 1 < props.size() ? "," : "") << "\n";
        }
        o << "  ]";
    }
    o << levelEventsToJson(*this);
    return o.str();
}

void LevelData::fromJson(const std::string& text) {
    using namespace json;
    LevelData d;
    d.timeLimit = std::max(0.0, toDouble(extractValue(text, "lvTimeLimit"), 0.0));
    d.sequential = toInt(extractValue(text, "lvSequential"), 0) != 0;
    d.control = enumFromName(kControls, extractValue(text, "lvControl"), LevelControl::Autonomous);
    forEachArrayObject(text, "lvZones", [&](const std::string& obj) {
        LevelZone z;
        z.id = toInt(extractValue(obj, "id"), d.nextZoneId());
        z.kind = enumFromName(kZoneKinds, extractValue(obj, "kind"), LevelZone::Kind::Goal);
        z.pos = Vec2(toDouble(extractValue(obj, "x")), toDouble(extractValue(obj, "y")));
        z.w = std::max(0.05, toDouble(extractValue(obj, "w"), 2.0));
        z.h = std::max(0.05, toDouble(extractValue(obj, "h"), 2.0));
        z.name = extractValue(obj, "zName");
        z.target = extractValue(obj, "zTarget");
        d.zones.push_back(z);
    });
    forEachArrayObject(text, "lvItems", [&](const std::string& obj) {
        LevelItem it;
        it.id = toInt(extractValue(obj, "id"), d.nextItemId());
        it.pos = Vec2(toDouble(extractValue(obj, "x")), toDouble(extractValue(obj, "y")));
        it.radius = std::max(0.02, toDouble(extractValue(obj, "r"), 0.25));
        d.items.push_back(it);
    });
    forEachArrayObject(text, "lvObjectives", [&](const std::string& obj) {
        LevelObjective ob;
        ob.type = enumFromName(kObjectiveTypes, extractValue(obj, "type"), LevelObjective::Type::ReachZone);
        ob.zoneId = toInt(extractValue(obj, "zone"), 0);
        ob.count = std::max(0, toInt(extractValue(obj, "count"), 0));
        ob.seconds = std::max(0.0, toDouble(extractValue(obj, "seconds"), 5.0));
        ob.optional = toInt(extractValue(obj, "optional"), 0) != 0;
        d.objectives.push_back(ob);
    });
    d.variation = std::clamp(toDouble(extractValue(text, "lvVariation"), 0.0), 0.0, 50.0);
    d.parTime = std::max(0.0, toDouble(extractValue(text, "lvParTime"), 0.0));
    d.brief = extractValue(text, "lvBrief");
    d.attemptOnly = toInt(extractValue(text, "lvAttemptOnly"), 0) != 0;
    d.location = toInt(extractValue(text, "lvLocation"), 0) != 0;
    d.proof.hash = extractValue(text, "lvProofHash");
    d.proof.time = std::max(0.0, toDouble(extractValue(text, "lvProofTime"), 0.0));
    d.proof.help = extractValue(text, "lvProofHelp");
    d.budget = std::clamp(toInt(extractValue(text, "lvBudget"), 0), 0, 100000);
    forEachArrayObject(text, "lvAssists", [&](const std::string& obj) {
        LevelAssist::Type type;
        if (levelAssistFromName(extractValue(obj, "type"), type))
            d.setAssistUses(type, std::clamp(toInt(extractValue(obj, "uses"), 1), 0, 99));
    });
    forEachArrayObject(text, "lvEnemies", [&](const std::string& obj) {
        LevelEnemy e;
        e.id = toInt(extractValue(obj, "id"), d.nextEnemyId());
        e.kind = enumFromName(kEnemyKinds, extractValue(obj, "kind"), LevelEnemy::Kind::Target);
        e.pos = Vec2(toDouble(extractValue(obj, "x")), toDouble(extractValue(obj, "y")));
        e.radius = std::max(0.05, toDouble(extractValue(obj, "r"), e.radius));
        e.hp = std::max(1.0, toDouble(extractValue(obj, "hp"), e.hp));
        e.range = std::max(0.0, toDouble(extractValue(obj, "range"), e.range));
        e.damage = std::max(0.0, toDouble(extractValue(obj, "damage"), e.damage));
        e.cooldown = std::max(0.05, toDouble(extractValue(obj, "cooldown"), e.cooldown));
        e.patrol = std::max(0.0, toDouble(extractValue(obj, "patrol"), e.patrol));
        e.speed = std::max(0.0, toDouble(extractValue(obj, "speed"), e.speed));
        e.robot = extractValue(obj, "robot");
        d.enemies.push_back(e);
    });
    forEachArrayObject(text, "lvProps", [&](const std::string& obj) {
        LevelProp p;
        p.id = toInt(extractValue(obj, "id"), d.nextPropId());
        p.kind = enumFromName(kPropKinds, extractValue(obj, "kind"), LevelProp::Kind::Crate);
        p.pos = Vec2(toDouble(extractValue(obj, "x")), toDouble(extractValue(obj, "y")));
        p.w = std::clamp(toDouble(extractValue(obj, "w"), p.w), 0.1, 50.0);
        p.h = std::clamp(toDouble(extractValue(obj, "h"), p.h), 0.1, 50.0);
        p.mass = std::clamp(toDouble(extractValue(obj, "mass"), p.mass), 0.05, 1000.0);
        p.hp = std::max(0.0, toDouble(extractValue(obj, "hp"), 0.0));
        p.travel = Vec2(toDouble(extractValue(obj, "dx"), p.travel.x), toDouble(extractValue(obj, "dy"), p.travel.y));
        p.speed = std::clamp(toDouble(extractValue(obj, "speed"), p.speed), 0.0, 50.0);
        p.zoneId = toInt(extractValue(obj, "zone"), 0);
        p.latch = toInt(extractValue(obj, "latch"), 0) != 0;
        d.props.push_back(p);
    });
    levelEventsFromJson(text, d);
    *this = std::move(d);
}

}  // namespace mech
