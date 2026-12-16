#include "terrain/level_events.h"
#include "terrain/terrain.h"
#include "util/mini_json.h"
#include <algorithm>
#include <cmath>
#include <sstream>

namespace mech {

namespace {
const char* const kWhenNames[kLevelEventWhenCount] = {"start",          "time",            "every",          "zone_entered",
                                                      "objective_done", "enemy_destroyed", "item_collected", "event_done",
                                                      "interact"};
const char* const kWhenLabels[kLevelEventWhenCount] = {"At the start",   "At a time",       "Every so often", "Zone entered",
                                                       "Objective done", "Enemy destroyed", "Item collected", "After an event",
                                                       "Player uses it"};
const char* const kActionNames[kLevelActionTypeCount] = {"show",   "hide",   "spawn",    "open_door",
                                                         "camera", "dialog", "move_npc", "wait",
                                                         "move_enemy", "talk", "effect"};
const char* const kTargetNames[8] = {"", "enemy", "item", "spawner", "prop", "zone", "actor", "decor"};
const char* const kEnemyKindNames[kLevelEnemyKindCount] = {"target", "turret", "drone"};

uint64_t mix(uint64_t a, uint64_t b) {
    uint64_t z = a * 0x9E3779B97F4A7C15ULL + b + 0x632BE59BD9B4E019ULL;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

std::string seconds(double s) {
    std::ostringstream o;
    o.precision(3);
    o << s << " s";
    return o.str();
}
}  // namespace

const char* levelEventWhenName(LevelEvent::When w) {
    const int i = (int)w;
    return i >= 0 && i < kLevelEventWhenCount ? kWhenNames[i] : kWhenNames[0];
}
const char* levelEventWhenLabel(LevelEvent::When w) {
    const int i = (int)w;
    return i >= 0 && i < kLevelEventWhenCount ? kWhenLabels[i] : kWhenLabels[0];
}
const char* levelActionTypeName(const LevelAction& a) {
    const int i = (int)a.type;
    return i >= 0 && i < kLevelActionTypeCount ? kActionNames[i] : a.other.c_str();
}
const char* levelActionTargetName(LevelAction::Target t) {
    const int i = (int)t;
    return i >= 0 && i < 8 ? kTargetNames[i] : "";
}

double eventRoll(uint64_t seed, int eventId, int fire) {
    const uint64_t h = mix(mix(seed ^ 0x51ED27A4C0FFEE11ULL, (uint64_t)eventId), (uint64_t)fire);
    return (h >> 11) * (1.0 / 9007199254740992.0);  // 2^53
}

// ---- LevelData: events ----

bool LevelData::hasRandomEvents() const {
    if (!spawners.empty()) return true;
    for (const LevelEvent& e : events)
        if (e.chance < 1.0) return true;
    return false;
}

const LevelEvent* LevelData::findEvent(int id) const {
    for (const auto& e : events)
        if (e.id == id) return &e;
    return nullptr;
}

const LevelSpawner* LevelData::findSpawner(int id) const {
    for (const auto& s : spawners)
        if (s.id == id) return &s;
    return nullptr;
}

int LevelData::nextEventId() const {
    int id = 1;
    for (const auto& e : events) id = std::max(id, e.id + 1);
    return id;
}

const LevelNpc* LevelData::findNpc(int id) const {
    const int i = npcIndex(id);
    return i >= 0 ? &npcs[i] : nullptr;
}

int LevelData::npcIndex(int id) const {
    for (size_t i = 0; i < npcs.size(); ++i)
        if (npcs[i].id == id) return (int)i;
    return -1;
}

int LevelData::nextNpcId() const {
    int id = 1;
    for (const auto& c : npcs) id = std::max(id, c.id + 1);
    return id;
}

const LevelTalk* LevelData::findTalk(int id) const {
    const int i = talkIndex(id);
    return i >= 0 ? &talks[i] : nullptr;
}

int LevelData::talkIndex(int id) const {
    for (size_t i = 0; i < talks.size(); ++i)
        if (talks[i].id == id) return (int)i;
    return -1;
}

int LevelData::nextTalkId() const {
    int id = 1;
    for (const auto& t : talks) id = std::max(id, t.id + 1);
    return id;
}

int LevelData::nextSpawnerId() const {
    int id = 1;
    for (const auto& s : spawners) id = std::max(id, s.id + 1);
    return id;
}

bool LevelData::shownByEvent(LevelAction::Target kind, int id) const {
    for (const LevelEvent& e : events)
        for (const LevelAction& a : e.actions)
            if (a.type == LevelAction::Type::Show && a.kind == kind && a.target == id) return true;
    return false;
}

std::string LevelData::describe(const LevelEvent& e) const {
    const std::string ref = std::to_string(e.ref);
    std::string s;
    switch (e.when) {
        case LevelEvent::When::Start: s = "At the start"; break;
        case LevelEvent::When::Time: s = "At " + seconds(e.seconds); break;
        case LevelEvent::When::Every: s = "Every " + seconds(e.seconds); break;
        case LevelEvent::When::ZoneEntered: s = findZone(e.ref) ? "Zone " + ref + " entered" : "Zone entered (pick one)"; break;
        case LevelEvent::When::ObjectiveDone:
            s = e.ref >= 0 && e.ref < (int)objectives.size() ? "Objective " + std::to_string(e.ref + 1) + " done"
                                                             : "Objective done (pick one)";
            break;
        case LevelEvent::When::EnemyDestroyed:
            s = e.ref > 0 ? "Enemy " + ref + " destroyed" : e.ref == 0 ? "No enemy left" : "Enemy destroyed (pick one)";
            break;
        case LevelEvent::When::ItemCollected:
            s = e.ref > 0 ? "Item " + ref + " collected" : e.ref == 0 ? "No item left" : "Item collected (pick one)";
            break;
        case LevelEvent::When::EventDone: s = findEvent(e.ref) ? "After event " + ref : "After an event (pick one)"; break;
        case LevelEvent::When::Interact: {
            const LevelNpc* c = e.refKind == LevelAction::Target::Npc ? findNpc(e.ref) : nullptr;
            s = c && !c->name.empty()             ? "Player uses " + c->name
                : e.refKind == LevelAction::Target::None || e.ref <= 0 ? std::string("Player uses (pick what)")
                : "Player uses " + std::string(e.refKind == LevelAction::Target::Decor ? "scenery" : levelActionTargetName(e.refKind)) + " " + ref;
            break;
        }
    }
    if (!e.cond.empty()) s += " if " + e.cond;
    if (e.repeats() && e.repeat > 1) s += ", " + std::to_string(e.repeat) + "x";
    if (e.chance < 1.0) s += ", " + std::to_string((int)std::lround(e.chance * 100.0)) + "%";
    return s;
}

std::string LevelData::describe(const LevelAction& a) const {
    std::string s;
    std::string what = a.kind == LevelAction::Target::None
                           ? std::string("nothing")
                           : std::string(levelActionTargetName(a.kind)) + " " + std::to_string(a.target);
    if (a.kind == LevelAction::Target::Npc)
        if (const LevelNpc* c = findNpc(a.target))
            if (!c->name.empty()) what = c->name;
    if (a.kind == LevelAction::Target::Decor) what = "scenery " + std::to_string(a.target);
    const auto timed = [&](const std::string& verb) {
        return a.seconds > 0.0 ? verb + " in " + seconds(a.seconds) : verb;
    };
    switch (a.type) {
        case LevelAction::Type::Show: s = "Show " + what; break;
        case LevelAction::Type::Hide: s = "Hide " + what; break;
        case LevelAction::Type::Spawn: s = "Spawn from " + what; break;
        case LevelAction::Type::OpenDoor: s = "Open " + what; break;
        case LevelAction::Type::Camera: s = "Camera" + (a.seconds > 0.0 ? " for " + seconds(a.seconds) : std::string()); break;
        case LevelAction::Type::Dialog:
            s = (a.kind == LevelAction::Target::Npc ? what + ": " : std::string("Say: ")) + a.text;
            break;
        case LevelAction::Type::MoveNpc:
        case LevelAction::Type::MoveEnemy: s = timed("Move " + what); break;
        case LevelAction::Type::Wait: s = "Wait " + seconds(a.seconds); break;
        case LevelAction::Type::Talk: {
            const LevelTalk* t = findTalk(a.target);
            s = t ? "Talk: " + (t->name.empty() ? "conversation " + std::to_string(t->id) : t->name) : "Talk (pick one)";
            break;
        }
        case LevelAction::Type::Effect: s = "Do: " + a.text; break;
        case LevelAction::Type::Other: s = a.other; break;
    }
    if (a.delay > 0.0) s += " after " + seconds(a.delay);
    return s;
}

void LevelData::forgetTarget(LevelAction::Target kind, int id) {
    for (LevelEvent& e : events) {
        e.actions.erase(std::remove_if(e.actions.begin(), e.actions.end(),
                                       [&](const LevelAction& a) { return a.kind == kind && a.target == id; }),
                        e.actions.end());
        // -1 = watches nothing (0 means "all of them" for enemies and items).
        const bool watches = (kind == LevelAction::Target::Zone && e.when == LevelEvent::When::ZoneEntered) ||
                             (kind == LevelAction::Target::Enemy && e.when == LevelEvent::When::EnemyDestroyed) ||
                             (kind == LevelAction::Target::Item && e.when == LevelEvent::When::ItemCollected) ||
                             (kind == e.refKind && e.when == LevelEvent::When::Interact);
        if (watches && e.ref == id) e.ref = -1;
    }
}

void LevelData::removeObjective(int index) {
    if (index < 0 || index >= (int)objectives.size()) return;
    objectives.erase(objectives.begin() + index);
    for (LevelEvent& e : events) {
        if (e.when != LevelEvent::When::ObjectiveDone) continue;
        if (e.ref == index)
            e.ref = -1;
        else if (e.ref > index)
            --e.ref;
    }
}

// ---- Expansion ----

void expandEvents(LevelData& lv, const TerrainDesign* terrain) {
    if (lv.expanded) return;
    lv.expanded = true;
    if (!lv.hasEvents()) return;
    for (LevelEnemy& e : lv.enemies) e.hidden = lv.shownByEvent(LevelAction::Target::Enemy, e.id);
    for (LevelItem& it : lv.items) it.hidden = lv.shownByEvent(LevelAction::Target::Item, it.id);

    for (const LevelSpawner& s : lv.spawners) {
        // A stream per spawner: adding one to a level leaves the others' places alone.
        Rng r(mix(lv.eventSeed ^ 0x3C6EF372FE94F82BULL, (uint64_t)s.id));
        const int n = std::clamp(s.max, 1, kMaxSpawnerTotal);
        const double radius = s.make == LevelSpawner::Make::Enemy ? s.proto.radius : s.itemRadius;
        for (int k = 0; k < n; ++k) {
            Vec2 p(s.pos.x + r.nextDouble(-0.5, 0.5) * s.w, s.pos.y + r.nextDouble(-0.5, 0.5) * s.h);
            if (s.onGround && terrain) {
                const double g = terrain->heightAt(p.x);
                if (g > terrain->killY) p.y = g + radius;
            }
            if (s.make == LevelSpawner::Make::Enemy) {
                LevelEnemy e = s.proto;
                e.id = lv.nextEnemyId();
                e.pos = p;
                e.spawner = s.id;
                e.hidden = true;
                lv.enemies.push_back(e);
            } else {
                LevelItem it;
                it.id = lv.nextItemId();
                it.pos = p;
                it.radius = s.itemRadius;
                it.spawner = s.id;
                it.hidden = true;
                lv.items.push_back(it);
            }
        }
    }
}

// ---- JSON ----
// Keys are prefixed per nesting level ("ev", "ac", "sp"): mini_json lookups are first-match.

std::string levelEventsToJson(const LevelData& lv) {
    std::ostringstream o;
    o.precision(9);
    if (!lv.events.empty()) {
        o << ",\n  \"lvEvents\": [\n";
        for (size_t i = 0; i < lv.events.size(); ++i) {
            const LevelEvent& e = lv.events[i];
            o << "    {\"evId\": " << e.id;
            if (!e.name.empty()) o << ", \"evName\": \"" << json::escape(e.name) << "\"";
            o << ", \"evX\": " << e.pos.x << ", \"evY\": " << e.pos.y << ", \"evWhen\": \"" << levelEventWhenName(e.when)
              << "\"";
            if (e.usesRef()) o << ", \"evRef\": " << e.ref;
            if (e.when == LevelEvent::When::Interact && e.refKind != LevelAction::Target::None)
                o << ", \"evRefKind\": \"" << levelActionTargetName(e.refKind) << "\"";
            if (!e.cond.empty()) o << ", \"evIf\": \"" << json::escape(e.cond) << "\"";
            if (e.usesSeconds()) o << ", \"evSeconds\": " << e.seconds;
            if (e.repeats() && e.repeat != 1) o << ", \"evRepeat\": " << e.repeat;
            if (e.chance < 1.0) o << ", \"evChance\": " << e.chance;
            o << ", \"evActions\": [";
            for (size_t k = 0; k < e.actions.size(); ++k) {
                const LevelAction& a = e.actions[k];
                o << (k ? ", " : "") << "{\"acType\": \"" << json::escape(levelActionTypeName(a)) << "\"";
                if (a.delay > 0.0) o << ", \"acDelay\": " << a.delay;
                if (a.kind != LevelAction::Target::None)
                    o << ", \"acKind\": \"" << levelActionTargetName(a.kind) << "\", \"acTarget\": " << a.target;
                else if (a.target != 0)  // a Talk action: its target is a conversation, not an element
                    o << ", \"acTarget\": " << a.target;
                if (!a.text.empty()) o << ", \"acText\": \"" << json::escape(a.text) << "\"";
                if (a.hasPoint() || a.pos.x != 0.0 || a.pos.y != 0.0) o << ", \"acX\": " << a.pos.x << ", \"acY\": " << a.pos.y;
                if (a.seconds > 0.0) o << ", \"acSeconds\": " << a.seconds;
                if (a.zoom > 0.0) o << ", \"acZoom\": " << a.zoom;
                o << "}";
            }
            o << "]}" << (i + 1 < lv.events.size() ? "," : "") << "\n";
        }
        o << "  ]";
    }
    if (!lv.spawners.empty()) {
        o << ",\n  \"lvSpawners\": [\n";
        for (size_t i = 0; i < lv.spawners.size(); ++i) {
            const LevelSpawner& s = lv.spawners[i];
            const bool enemy = s.make == LevelSpawner::Make::Enemy;
            o << "    {\"spId\": " << s.id << ", \"spX\": " << s.pos.x << ", \"spY\": " << s.pos.y << ", \"spW\": " << s.w
              << ", \"spH\": " << s.h << ", \"spMake\": \"" << (enemy ? "enemy" : "item") << "\", \"spAtStart\": "
              << s.atStart << ", \"spEvery\": " << s.every << ", \"spAlive\": " << s.alive << ", \"spMax\": " << s.max;
            if (s.onGround) o << ", \"spGround\": 1";
            if (enemy) {
                const LevelEnemy& e = s.proto;
                o << ", \"spKind\": \"" << kEnemyKindNames[std::clamp((int)e.kind, 0, kLevelEnemyKindCount - 1)]
                  << "\", \"spR\": " << e.radius << ", \"spHp\": " << e.hp;
                if (e.shoots())
                    o << ", \"spRange\": " << e.range << ", \"spDamage\": " << e.damage << ", \"spCooldown\": "
                      << e.cooldown;
                if (e.kind == LevelEnemy::Kind::Drone) o << ", \"spPatrol\": " << e.patrol << ", \"spSpeed\": " << e.speed;
            } else {
                o << ", \"spR\": " << s.itemRadius;
            }
            o << "}" << (i + 1 < lv.spawners.size() ? "," : "") << "\n";
        }
        o << "  ]";
    }
    if (!lv.npcs.empty()) {
        o << ",\n  \"lvNpcs\": [\n";
        for (size_t i = 0; i < lv.npcs.size(); ++i) {
            const LevelNpc& c = lv.npcs[i];
            o << "    {\"npId\": " << c.id;
            if (!c.name.empty()) o << ", \"npName\": \"" << json::escape(c.name) << "\"";
            o << ", \"npX\": " << c.pos.x << ", \"npY\": " << c.pos.y << ", \"npH\": " << c.height;
            if (c.tint != 0) o << ", \"npTint\": " << c.tint;
            if (!c.art.empty()) o << ", \"npArt\": \"" << json::escape(c.art) << "\"";
            if (c.talk != 0) o << ", \"npTalk\": " << c.talk;
            o << "}" << (i + 1 < lv.npcs.size() ? "," : "") << "\n";
        }
        o << "  ]";
    }
    o << talksToJson(lv.talks);
    o << shopsToJson(lv.shops);
    return o.str();
}

void levelEventsFromJson(const std::string& text, LevelData& d) {
    using namespace json;
    d.events.clear();
    d.spawners.clear();
    d.npcs.clear();
    forEachArrayObject(text, "lvEvents", [&](const std::string& obj) {
        LevelEvent e;
        e.id = toInt(extractValue(obj, "evId"), d.nextEventId());
        e.name = extractValue(obj, "evName");
        e.pos = Vec2(toDouble(extractValue(obj, "evX")), toDouble(extractValue(obj, "evY")));
        const std::string when = extractValue(obj, "evWhen");
        for (int i = 0; i < kLevelEventWhenCount; ++i)
            if (when == kWhenNames[i]) e.when = (LevelEvent::When)i;
        e.ref = toInt(extractValue(obj, "evRef"), 0);
        const std::string refKind = extractValue(obj, "evRefKind");
        for (int i = 1; i < 8; ++i)
            if (refKind == kTargetNames[i]) e.refKind = (LevelAction::Target)i;
        e.cond = extractValue(obj, "evIf");
        e.seconds = std::clamp(toDouble(extractValue(obj, "evSeconds"), e.seconds), 0.0, 3600.0);
        e.repeat = std::clamp(toInt(extractValue(obj, "evRepeat"), 1), 1, kMaxEventRepeat);
        e.chance = std::clamp(toDouble(extractValue(obj, "evChance"), 1.0), 0.0, 1.0);
        forEachArrayObject(obj, "evActions", [&](const std::string& act) {
            LevelAction a;
            const std::string type = extractValue(act, "acType");
            a.type = LevelAction::Type::Other;
            a.other = type;
            for (int i = 0; i < kLevelActionTypeCount; ++i)
                if (type == kActionNames[i]) {
                    a.type = (LevelAction::Type)i;
                    a.other.clear();
                }
            a.delay = std::clamp(toDouble(extractValue(act, "acDelay"), 0.0), 0.0, 3600.0);
            const std::string kind = extractValue(act, "acKind");
            for (int i = 1; i < 8; ++i)
                if (kind == kTargetNames[i]) a.kind = (LevelAction::Target)i;
            a.target = toInt(extractValue(act, "acTarget"), 0);
            a.text = extractValue(act, "acText");
            a.pos = Vec2(toDouble(extractValue(act, "acX")), toDouble(extractValue(act, "acY")));
            a.seconds = std::max(0.0, toDouble(extractValue(act, "acSeconds"), 0.0));
            a.zoom = std::clamp(toDouble(extractValue(act, "acZoom"), 0.0), 0.0, 100.0);
            e.actions.push_back(a);
        });
        d.events.push_back(e);
    });
    forEachArrayObject(text, "lvSpawners", [&](const std::string& obj) {
        LevelSpawner s;
        s.id = toInt(extractValue(obj, "spId"), d.nextSpawnerId());
        s.pos = Vec2(toDouble(extractValue(obj, "spX")), toDouble(extractValue(obj, "spY")));
        s.w = std::clamp(toDouble(extractValue(obj, "spW"), s.w), 0.05, 200.0);
        s.h = std::clamp(toDouble(extractValue(obj, "spH"), s.h), 0.05, 200.0);
        s.make = extractValue(obj, "spMake") == "item" ? LevelSpawner::Make::Item : LevelSpawner::Make::Enemy;
        s.atStart = std::clamp(toInt(extractValue(obj, "spAtStart"), s.atStart), 0, kMaxSpawnerTotal);
        s.every = std::clamp(toDouble(extractValue(obj, "spEvery"), s.every), 0.0, 3600.0);
        s.alive = std::clamp(toInt(extractValue(obj, "spAlive"), 0), 0, kMaxSpawnerTotal);
        s.max = std::clamp(toInt(extractValue(obj, "spMax"), s.max), 1, kMaxSpawnerTotal);
        s.onGround = toInt(extractValue(obj, "spGround"), 0) != 0;
        if (s.make == LevelSpawner::Make::Enemy) {
            LevelEnemy& e = s.proto;
            const std::string kind = extractValue(obj, "spKind");
            for (int i = 0; i < kLevelEnemyKindCount; ++i)
                if (kind == kEnemyKindNames[i]) e.kind = (LevelEnemy::Kind)i;
            e.radius = std::max(0.05, toDouble(extractValue(obj, "spR"), e.radius));
            e.hp = std::max(1.0, toDouble(extractValue(obj, "spHp"), e.hp));
            e.range = std::max(0.0, toDouble(extractValue(obj, "spRange"), e.range));
            e.damage = std::max(0.0, toDouble(extractValue(obj, "spDamage"), e.damage));
            e.cooldown = std::max(0.05, toDouble(extractValue(obj, "spCooldown"), e.cooldown));
            e.patrol = std::max(0.0, toDouble(extractValue(obj, "spPatrol"), e.patrol));
            e.speed = std::max(0.0, toDouble(extractValue(obj, "spSpeed"), e.speed));
        } else {
            s.itemRadius = std::max(0.02, toDouble(extractValue(obj, "spR"), s.itemRadius));
        }
        d.spawners.push_back(s);
    });
    forEachArrayObject(text, "lvNpcs", [&](const std::string& obj) {
        LevelNpc c;
        c.id = toInt(extractValue(obj, "npId"), d.nextNpcId());
        c.name = extractValue(obj, "npName");
        c.pos = Vec2(toDouble(extractValue(obj, "npX")), toDouble(extractValue(obj, "npY")));
        c.height = std::clamp(toDouble(extractValue(obj, "npH"), c.height), 0.3, 10.0);
        c.tint = std::clamp(toInt(extractValue(obj, "npTint"), 0), 0, kNpcTintCount - 1);
        c.art = extractValue(obj, "npArt");
        c.talk = toInt(extractValue(obj, "npTalk"), 0);
        d.npcs.push_back(c);
    });
    talksFromJson(text, d.talks);
    shopsFromJson(text, d.shops);
}

}  // namespace mech
