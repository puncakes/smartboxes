#include "terrain/level_check.h"
#include <cstdint>
#include <cstdio>

namespace mech {

std::vector<LevelProblem> checkLevel(const TerrainDesign& t) {
    std::vector<LevelProblem> out;
    const LevelData& lv = t.level;
    if (lv.empty()) return out;
    const auto add = [&](bool blocks, const std::string& text) { out.push_back(LevelProblem{blocks, text}); };
    const auto num = [](int n) { return std::to_string(n); };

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
                if (lv.items.empty())
                    add(blocks, who + "no items to collect");
                else if (o.count > (int)lv.items.size())
                    add(blocks, who + "needs " + num(o.count) + " items, has " + num((int)lv.items.size()));
                break;
            case LevelObjective::Type::DestroyEnemies:
                if (lv.enemies.empty())
                    add(blocks, who + "no enemies to destroy");
                else if (o.count > (int)lv.enemies.size())
                    add(blocks, who + "needs " + num(o.count) + " enemies, has " + num((int)lv.enemies.size()));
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
        if (z.kind != LevelZone::Kind::Switch) continue;
        bool used = false;
        for (const LevelProp& p : lv.props) used = used || (p.kind == LevelProp::Kind::Door && p.zoneId == z.id);
        if (!used) add(false, who + "switch without a door");
    }
    for (const LevelItem& it : lv.items)
        if (it.pos.y < t.killY) add(false, "Item " + num(it.id) + ": below the kill line");
    return out;
}

std::string levelContentHash(const TerrainDesign& terrain) {
    TerrainDesign t = terrain;
    t.name.clear();
    t.level.brief.clear();
    t.level.proof = LevelProof();
    t.tileset = TerrainDesign::kDefaultTileset;  // the biome is a look: picking another keeps the proof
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
