#include "terrain/level_check.h"
#include "terrain/story_script.h"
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

    if (lv.location) {
        // A location is walked, not won: what belongs to a robot's exam does nothing there.
        if (!lv.objectives.empty()) add(false, "Objectives do nothing in a location");
        if (!lv.enemies.empty()) add(false, "Enemies do nothing in a location");
        bool wayOut = false;
        for (const LevelZone& z : lv.zones) wayOut = wayOut || z.kind == LevelZone::Kind::Exit;
        if (!wayOut) add(false, "No way out: add a door (Story > Door / Exit)");
    } else if (lv.requiredCount() == 0)
        add(true, "Nothing to win: add an objective");
    if (t.heightAt(t.spawnX) <= t.killY) add(true, lv.location ? "The character starts over a gap" : "The robot starts over a gap");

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
        if (z.kind == LevelZone::Kind::Exit) {
            const std::string door = "Door '" + z.name + "': ";
            StoryTerm to;
            if (!lv.location) add(false, door + "only a location's character uses doors");
            if (z.target.empty())
                add(false, door + "leads nowhere");
            else if (!parseExitTarget(z.target, to))
                add(false, door + "'" + z.target + "' is not a place (LOCATION#DOOR, level:ID, workshop, shop:ID)");
            if (z.name.empty()) add(false, who + "a door without a name (other doors cannot lead to it)");
            for (const LevelZone& o : lv.zones)
                if (&o < &z && o.kind == LevelZone::Kind::Exit && !z.name.empty() && o.name == z.name)
                    add(false, door + "two doors have this name");
        }
        if (z.kind == LevelZone::Kind::Interact) {
            bool waited = false;
            for (const LevelEvent& e : lv.events)
                waited = waited || (e.when == LevelEvent::When::Interact && e.refKind == LevelAction::Target::Zone && e.ref == z.id);
            if (!waited) add(false, "Spot '" + z.name + "': no event waits for it");
            if (!lv.location) add(false, "Spot '" + z.name + "': only a location's character uses spots");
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
                           (e.when == LevelEvent::When::Interact &&
                            !(e.refKind == LevelAction::Target::Npc    ? lv.findNpc(e.ref) != nullptr
                              : e.refKind == LevelAction::Target::Zone ? lv.findZone(e.ref) != nullptr
                              : e.refKind == LevelAction::Target::Decor && t.scenery.decorIndex(e.ref) >= 0)) ||
                           ((e.when == LevelEvent::When::EnemyDestroyed || e.when == LevelEvent::When::ItemCollected) &&
                            e.ref < 0);
        if (unset) add(false, who + "pick what it waits for");
        for (const LevelAction& a : e.actions) {
            // What is only shown needs a target when it is about a story actor or a scenery object.
            if (a.type == LevelAction::Type::Talk) {
                if (!lv.findTalk(a.target)) add(false, who + "pick the conversation it starts");
                continue;
            }
            if (a.type == LevelAction::Type::Effect) {
                const std::string wrong = checkStoryEffects(a.text);
                if (a.text.empty()) add(false, who + "an effect action does nothing yet");
                if (!wrong.empty()) add(false, who + wrong);
                continue;
            }
            if (!a.gameplay() && a.kind != LevelAction::Target::Npc && a.kind != LevelAction::Target::Decor &&
                a.type != LevelAction::Type::MoveNpc)
                continue;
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
                case LevelAction::Target::Decor: found = t.scenery.decorIndex(a.target) >= 0; break;
                case LevelAction::Target::None: break;
            }
            if (!found) add(false, who + "an action has no target");
        }
    }
    for (const LevelNpc& c : lv.npcs) {
        bool used = false;
        for (const LevelEvent& e : lv.events)
            for (const LevelAction& a : e.actions) used = used || (a.kind == LevelAction::Target::Npc && a.target == c.id);
        for (const LevelEvent& e : lv.events)
            used = used || (e.when == LevelEvent::When::Interact && e.refKind == LevelAction::Target::Npc && e.ref == c.id);
        for (const LevelTalk& t : lv.talks)
            for (const TalkNode& n : t.nodes) used = used || n.speaker == c.id;
        const std::string name = c.name.empty() ? "Actor " + num(c.id) : c.name;
        if (c.talk != 0 && !lv.findTalk(c.talk)) add(false, name + ": the conversation it starts is not there");
        if (!used && c.talk == 0) add(false, name + ": no event or conversation uses it (it just stands there)");
    }
    // Shops: stock that does not parse, a shop nothing opens, something opening a shop that is not there.
    {
        std::vector<std::string> opened;  // the ids every "shop:ID" of this level names
        const auto collect = [&](const std::string& effects) {
            for (const std::string& term : splitStoryList(effects)) {
                StoryTerm st;
                if (parseStoryEffect(term, st) && st.verb == StoryTerm::Verb::Shop) opened.push_back(st.arg);
            }
        };
        for (const LevelTalk& tk : lv.talks)
            for (const TalkNode& n : tk.nodes) collect(n.effects);
        for (const LevelEvent& e : lv.events)
            for (const LevelAction& a : e.actions)
                if (a.type == LevelAction::Type::Effect) collect(a.text);
        for (const LevelZone& z : lv.zones)
            if (z.kind == LevelZone::Kind::Exit) collect(z.target);
        for (size_t i = 0; i < lv.shops.size(); ++i) {
            const LevelShop& s = lv.shops[i];
            const std::string who = "Shop '" + s.id + "': ";
            if (const std::string bad = checkShopStock(s.stock); !bad.empty()) add(false, who + bad);
            if (parseShopStock(s.stock).empty()) add(false, who + "sells nothing");
            if (std::find(opened.begin(), opened.end(), s.id) == opened.end())
                add(false, who + "nothing opens it (the effect shop:" + s.id + " of a conversation, an event or a door)");
            for (size_t k = 0; k < i; ++k)
                if (lv.shops[k].id == s.id) add(false, who + "two shops have this id");
            if (!lv.location) add(false, who + "only a location has shops");
        }
        std::sort(opened.begin(), opened.end());
        opened.erase(std::unique(opened.begin(), opened.end()), opened.end());
        for (const std::string& id : opened)
            if (!lv.findShop(id)) add(false, "shop:" + id + " opens a shop that is not there");
    }
    // Conversations: lines that lead nowhere, lines nothing leads to, script that does not parse.
    for (const LevelTalk& t : lv.talks) {
        const std::string name = "Conversation " + (t.name.empty() ? num(t.id) : "'" + t.name + "'") + ": ";
        if (t.nodes.empty()) {
            add(false, name + "no lines yet");
            continue;
        }
        std::vector<char> reached(t.nodes.size(), 0);
        std::vector<int> open{0};
        const auto go = [&](int from, int next, const std::string& what) {
            if (next > 0 && t.nodeIndex(next) < 0) add(false, name + what + " leads to a line that is not there");
            const int to = t.follow(from, next);
            if (to >= 0 && !reached[to]) open.push_back(to);
        };
        while (!open.empty()) {
            const int at = open.back();
            open.pop_back();
            if (reached[at]) continue;
            reached[at] = 1;
            const TalkNode& n = t.nodes[at];
            const std::string line = "line " + num(at + 1);
            // Replies whose conditions all fail fall back to `next`; a line that is skipped hands
            // over to the line below it.
            go(at, n.next, line);
            if (!n.cond.empty()) go(at, kTalkNext, line);
            for (size_t k = 0; k < n.choices.size(); ++k) {
                go(at, n.choices[k].next, line + ", reply " + num((int)k + 1));
                const std::string wrong = checkStoryConds(n.choices[k].cond);
                if (!wrong.empty()) add(false, name + line + ", reply " + num((int)k + 1) + ": " + wrong);
                if (n.choices[k].text.empty()) add(false, name + line + ", reply " + num((int)k + 1) + " has no text");
            }
            const std::string badIf = checkStoryConds(n.cond), badDo = checkStoryEffects(n.effects);
            if (!badIf.empty()) add(false, name + line + ": " + badIf);
            if (!badDo.empty()) add(false, name + line + ": " + badDo);
            if (n.speaker > 0 && !lv.findNpc(n.speaker)) add(false, name + line + ": its speaker is not there");
            if (n.text.empty() && n.effects.empty() && n.choices.empty()) add(false, name + line + " is empty");
        }
        for (size_t i = 0; i < t.nodes.size(); ++i)
            if (!reached[i]) add(false, name + "line " + num((int)i + 1) + " is never reached");
        bool started = false;
        for (const LevelNpc& c : lv.npcs) started = started || c.talk == t.id;
        for (const LevelEvent& e : lv.events)
            for (const LevelAction& a : e.actions) started = started || (a.type == LevelAction::Type::Talk && a.target == t.id);
        if (!started) add(false, name + "nothing starts it (an actor's \"When used\", or an event's Talk action)");
    }
    for (const LevelEvent& e : lv.events) {
        const std::string wrong = checkStoryConds(e.cond);
        if (!wrong.empty()) add(false, "Event " + num(e.id) + ": " + wrong);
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
    t.level.talks.clear();  // so are conversations
    t.level.shops.clear();  // and shops
    // An event the player's character sets off never fires in a robot's run.
    t.level.events.erase(std::remove_if(t.level.events.begin(), t.level.events.end(),
                                        [](const LevelEvent& e) { return e.when == LevelEvent::When::Interact; }),
                         t.level.events.end());
    t.scenery = Scenery();  // so is the scenery
    // Of the events, what changes a run counts: not where a marker sits, what it is called, or the
    // presentation actions (camera, dialog, ...), which are only cues.
    for (LevelEvent& e : t.level.events) {
        e.name.clear();
        e.pos = Vec2();
        e.cond.clear();  // a robot's run ignores it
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
