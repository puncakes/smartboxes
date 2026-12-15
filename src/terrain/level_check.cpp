#include "terrain/level_check.h"
#include <algorithm>
#include <cstdint>
#include <cstdio>

namespace mech {

std::vector<LevelProblem> checkLevel(const TerrainDesign& t) {
    std::vector<LevelProblem> out;
    const LevelData& lv = t.level;
    if (lv.empty()) return out;
    const auto add = [&](bool blocks, const std::string& text) { out.push_back(LevelProblem{blocks, text}); };
    const auto num = [](int n) { return std::to_string(n); };

    // Spawners add to what there is. One that nothing ever fires only brings in its first ones.
    const auto firedByEvent = [&](const LevelSpawner& s) {
        for (const LevelEvent& e : lv.events)
            for (const LevelAction& a : e.actions)
                if (a.type == LevelAction::Type::Spawn && a.kind == LevelAction::Target::Spawner && a.target == s.id)
                    return true;
        return false;
    };
    int enemyCount = (int)lv.enemies.size(), itemCount = (int)lv.items.size();  // all there can be
    int enemyReach = enemyCount, itemReach = itemCount;  // those that can appear
    for (const LevelSpawner& s : lv.spawners) {
        const int reach = s.every > 0.0 || firedByEvent(s) ? s.max : std::min(s.atStart, s.max);
        (s.make == LevelSpawner::Make::Enemy ? enemyCount : itemCount) += s.max;
        (s.make == LevelSpawner::Make::Enemy ? enemyReach : itemReach) += reach;
        const std::string who = "Spawner " + num(s.id) + ": ";
        if (reach == 0) add(false, who + "nothing fires it");
        if (s.pos.y + s.h * 0.5 < t.killY) add(false, who + "below the kill line");
    }

    if (lv.requiredCount() == 0) add(true, "Nothing to win: add an objective");
    if (t.heightAt(t.spawnX) <= t.killY) add(true, "The robot starts over a gap");

    for (size_t i = 0; i < lv.objectives.size(); ++i) {
        const LevelObjective& o = lv.objectives[i];
        const std::string who = "Objective " + num((int)i + 1) + ": ";
        const bool blocks = !o.optional;  // a bonus that cannot be done only costs the third star
        const LevelZone* zone = o.usesZone() ? lv.findZone(o.zoneId) : nullptr;
        if (o.usesZone() && !zone)
            add(blocks, who + "pick its zone");
        else if (zone && zone->kind == LevelZone::Kind::Hazard && o.type != LevelObjective::Type::Deliver)
            add(blocks, who + "its zone is a hazard");
        switch (o.type) {
            case LevelObjective::Type::CollectItems:
                if (itemCount == 0)
                    add(blocks, who + "no items to collect");
                else if (o.count > itemCount)
                    add(blocks, who + "needs " + num(o.count) + " items, has " + num(itemCount));
                else if ((o.count > 0 ? o.count : itemCount) > itemReach)
                    add(blocks, who + "needs items that never appear");
                break;
            case LevelObjective::Type::DestroyEnemies:
                if (enemyCount == 0)
                    add(blocks, who + "no enemies to destroy");
                else if (o.count > enemyCount)
                    add(blocks, who + "needs " + num(o.count) + " enemies, has " + num(enemyCount));
                else if ((o.count > 0 ? o.count : enemyCount) > enemyReach)
                    add(blocks, who + "needs enemies that never appear");
                break;
            case LevelObjective::Type::Deliver:
            case LevelObjective::Type::Protect:
                if (lv.crateCount() == 0)
                    add(blocks, who + "no crates");
                else if (o.count > lv.crateCount())
                    add(blocks, who + "needs " + num(o.count) + " crates, has " + num(lv.crateCount()));
                break;
            case LevelObjective::Type::Survive:
            case LevelObjective::Type::StayInZone:
                if (lv.timeLimit > 0.0 && o.seconds > lv.timeLimit) add(blocks, who + "exceeds the time limit");
                break;
            default: break;
        }
    }
    if (lv.timeLimit > 0.0 && lv.parTime > lv.timeLimit) add(false, "Par time is beyond the time limit");

    for (const LevelProp& p : lv.props) {
        const std::string who = std::string(p.kind == LevelProp::Kind::Crate      ? "Crate "
                                            : p.kind == LevelProp::Kind::Platform ? "Platform "
                                                                                  : "Door ") +
                                num(p.id) + ": ";
        if (p.kind == LevelProp::Kind::Door) {
            const LevelZone* sw = lv.findZone(p.zoneId);
            if (!sw)
                add(false, who + "no switch zone, never opens");
            else if (sw->kind != LevelZone::Kind::Switch)
                add(false, who + "its zone is not a switch");
        }
        if (p.moves() && p.travel.length() < 1e-6) add(false, who + "no travel, it stays put");
        if (p.pos.y < t.killY) add(p.kind == LevelProp::Kind::Crate, who + "below the kill line");
    }
    for (const LevelZone& z : lv.zones) {
        const std::string who = "Zone " + num(z.id) + ": ";
        if (z.pos.y + z.h * 0.5 < t.killY) add(false, who + "below the kill line");
        if (z.kind == LevelZone::Kind::Trigger) {
            bool named = false;
            for (const LevelEvent& e : lv.events)
                named = named || (e.when == LevelEvent::When::ZoneEntered && e.ref == z.id);
            if (!named) add(false, who + "trigger without an event");
        }
        if (z.kind != LevelZone::Kind::Switch) continue;
        bool used = false;
        for (const LevelProp& p : lv.props) used = used || (p.kind == LevelProp::Kind::Door && p.zoneId == z.id);
        if (!used) add(false, who + "switch without a door");
    }
    for (const LevelItem& it : lv.items)
        if (it.pos.y < t.killY) add(false, "Item " + num(it.id) + ": below the kill line");

    for (const LevelEvent& e : lv.events) {
        const std::string who = "Event " + num(e.id) + ": ";
        if (e.actions.empty()) add(false, who + "does nothing");
        const bool unset = (e.when == LevelEvent::When::ZoneEntered && !lv.findZone(e.ref)) ||
                           (e.when == LevelEvent::When::ObjectiveDone && (e.ref < 0 || e.ref >= (int)lv.objectives.size())) ||
                           (e.when == LevelEvent::When::EventDone && (!lv.findEvent(e.ref) || e.ref == e.id)) ||
                           ((e.when == LevelEvent::When::EnemyDestroyed || e.when == LevelEvent::When::ItemCollected) &&
                            e.ref < 0);
        if (unset) add(false, who + "pick what it waits for");
        for (const LevelAction& a : e.actions) {
            // What is only shown needs a target when it is about a story actor.
            if (!a.gameplay() && a.kind != LevelAction::Target::Npc && a.type != LevelAction::Type::MoveNpc) continue;
            bool found = false;
            switch (a.kind) {
                case LevelAction::Target::Enemy:
                    for (const auto& x : lv.enemies) found = found || x.id == a.target;
                    break;
                case LevelAction::Target::Item:
                    for (const auto& x : lv.items) found = found || x.id == a.target;
                    break;
                case LevelAction::Target::Spawner: found = lv.findSpawner(a.target) != nullptr; break;
                case LevelAction::Target::Prop:
                    for (const auto& x : lv.props) found = found || x.id == a.target;
                    break;
                case LevelAction::Target::Zone: found = lv.findZone(a.target) != nullptr; break;
                case LevelAction::Target::Npc: found = lv.findNpc(a.target) != nullptr; break;
                case LevelAction::Target::None: break;
            }
            if (!found) add(false, who + "an action has no target");
        }
    }
    for (const LevelNpc& c : lv.npcs) {
        bool used = false;
        for (const LevelEvent& e : lv.events)
            for (const LevelAction& a : e.actions) used = used || (a.kind == LevelAction::Target::Npc && a.target == c.id);
        if (!used) add(false, "Actor " + num(c.id) + ": no event uses it (it just stands there)");
    }
    return out;
}

std::string levelContentHash(const TerrainDesign& terrain) {
    TerrainDesign t = terrain;
    t.name.clear();
    t.level.brief.clear();
    t.level.proof = LevelProof();
    t.tileset = TerrainDesign::kDefaultTileset;  // the biome is a look: picking another keeps the proof
    t.level.npcs.clear();  // story actors are only shown
    // Of the events, what changes a run counts: not where a marker sits, what it is called, or the
    // presentation actions (camera, dialog, ...), which are only cues.
    for (LevelEvent& e : t.level.events) {
        e.name.clear();
        e.pos = Vec2();
        e.actions.erase(std::remove_if(e.actions.begin(), e.actions.end(),
                                       [](const LevelAction& a) { return !a.gameplay(); }),
                        e.actions.end());
    }
    const std::string json = t.toJson();
    uint64_t h = 1469598103934665603ULL;  // FNV-1a
    for (unsigned char c : json) {
        h ^= c;
        h *= 1099511628211ULL;
    }
    char buf[20];
    std::snprintf(buf, sizeof(buf), "%016llx", (unsigned long long)h);
    return buf;
}

bool levelVerified(const TerrainDesign& terrain) {
    return terrain.level.proof.set() && terrain.level.proof.hash == levelContentHash(terrain);
}

}  // namespace mech
