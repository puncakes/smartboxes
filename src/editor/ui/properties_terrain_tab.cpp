// Terrain tab: generator settings, spawn / finish / kill line, terrain edit mode and the level
// elements (zones, items, objectives).
#include "editor/ui/properties_builder.h"
#include "render/tileset.h"
#include "terrain/level_check.h"

namespace mech {
namespace props {

// Level section: what turns the terrain into a level or a training course with objectives.
void Builder::levelSection() {
    const TerrainDesign& t = editor.terrain();
    const LevelData& lv = t.level;
    const TerrainEditor& te = editor.terrainEditor();
    buttonPair("addZone", "Add Zone", "addItem", "Add Item");
    buttonPair("addEnemy", "Add Enemy", "addProp", "Add Crate");
    const int a = te.selA();
    if (te.selType() == TerrainEditor::Sel::Zone && a >= 0 && a < (int)lv.zones.size()) {
        const LevelZone& z = lv.zones[a];
        subhead("Zone " + std::to_string(z.id));
        curY -= lm.gapL();
        fullButton("zoneKindCycle", std::string("Kind: ") + levelZoneKindName(z.kind));
        fieldRow(z, "tZoneX");
        fieldRow(z, "tZoneY");
        fieldRow(z, "tZoneW");
        fieldRow(z, "tZoneH");
    } else if (te.selType() == TerrainEditor::Sel::Item && a >= 0 && a < (int)lv.items.size()) {
        const LevelItem& it = lv.items[a];
        subhead("Item " + std::to_string(it.id));
        curY -= lm.gapL();
        fieldRow(it, "tItemX");
        fieldRow(it, "tItemY");
        fieldRow(it, "tItemR");
    } else if (te.selType() == TerrainEditor::Sel::Enemy && a >= 0 && a < (int)lv.enemies.size()) {
        const LevelEnemy& e = lv.enemies[a];
        subhead("Enemy " + std::to_string(e.id));
        curY -= lm.gapL();
        fullButton("enemyKindCycle", std::string("Kind: ") + levelEnemyKindName(e.kind));
        fieldRow(e, "tEnemyX");
        fieldRow(e, "tEnemyY");
        fieldRow(e, "tEnemyR");
        fieldRow(e, "tEnemyHp");
        if (e.shoots()) {
            fieldRow(e, "tEnemyRange");
            fieldRow(e, "tEnemyDamage");
            fieldRow(e, "tEnemyCooldown");
        }
        if (e.kind == LevelEnemy::Kind::Drone) {
            fieldRow(e, "tEnemyPatrol");
            fieldRow(e, "tEnemySpeed");
        }
    } else if (te.selType() == TerrainEditor::Sel::Prop && a >= 0 && a < (int)lv.props.size()) {
        const LevelProp& p = lv.props[a];
        std::string kind = levelPropKindName(p.kind);
        kind[0] = (char)std::toupper((unsigned char)kind[0]);
        subhead(kind + " " + std::to_string(p.id));
        curY -= lm.gapL();
        fullButton("propKindCycle", std::string("Kind: ") + levelPropKindName(p.kind));
        fieldRow(p, "tPropX");
        fieldRow(p, "tPropY");
        fieldRow(p, "tPropW");
        fieldRow(p, "tPropH");
        if (p.kind == LevelProp::Kind::Crate) {
            fieldRow(p, "tPropMass");
            fieldRow(p, "tPropHp");
        } else {
            fieldRow(p, "tPropDx");
            fieldRow(p, "tPropDy");
            fieldRow(p, "tPropSpeed");
        }
        if (p.kind == LevelProp::Kind::Door) {
            const LevelZone* sw = lv.findZone(p.zoneId);
            fullButton("propZoneCycle", sw ? "Switch: zone " + std::to_string(sw->id) : std::string("Switch: none"));
            fullButton("propLatch", p.latch ? "Once open: stays open" : "Once open: closes again");
        }
    } else if (te.selType() == TerrainEditor::Sel::Spawner && a >= 0 && a < (int)lv.spawners.size()) {
        // A spawner: when and how many, then what it makes (the enemy rows, for its template).
        const LevelSpawner& s = lv.spawners[a];
        const bool item = s.make == LevelSpawner::Make::Item;
        subhead("Spawner " + std::to_string(s.id));
        curY -= lm.gapL();
        fullButton("spawnerKindCycle",
                   std::string("Makes: ") + (item ? "collectible" : levelEnemyKindName(s.proto.kind)));
        fieldRow(s, "tSpnStart");
        fieldRow(s, "tSpnEvery");
        fieldRow(s, "tSpnAlive");
        fieldRow(s, "tSpnMax");
        fullButton("spawnerGround", s.onGround ? "Place: on the ground" : "Place: anywhere in the area");
        fieldRow(s, "tSpnX");
        fieldRow(s, "tSpnY");
        fieldRow(s, "tSpnW");
        fieldRow(s, "tSpnH");
        if (item) {
            fieldRow(s, "tSpnItemR");
        } else {
            const LevelEnemy& e = s.proto;
            fieldRow(e, "tEnemyR");
            fieldRow(e, "tEnemyHp");
            if (e.shoots()) {
                fieldRow(e, "tEnemyRange");
                fieldRow(e, "tEnemyDamage");
                fieldRow(e, "tEnemyCooldown");
            }
            if (e.kind == LevelEnemy::Kind::Drone) {
                fieldRow(e, "tEnemyPatrol");
                fieldRow(e, "tEnemySpeed");
            }
        }
        note("New places every generation / attempt");
    } else if (te.selType() == TerrainEditor::Sel::Event && a >= 0 && a < (int)lv.events.size()) {
        // An event: when it fires, then what it does, one block per action.
        const LevelEvent& e = lv.events[a];
        subhead("Event " + std::to_string(e.id));
        curY -= lm.gapL();
        fullButton("eventWhenCycle", std::string("When: ") + levelEventWhenLabel(e.when));
        if (e.usesRef()) fullButton("eventRefCycle", lv.describe(e));
        if (e.usesSeconds()) fieldRow(e, "tEvSeconds");
        if (e.repeats()) fieldRow(e, "tEvRepeat");
        fieldRow(e, "tEvChance");
        for (size_t i = 0; i < e.actions.size(); ++i) {
            const LevelAction& ac = e.actions[i];
            const std::string n = std::to_string(i);
            fullButton("actType:" + n, std::to_string(i + 1) + ". " + lv.describe(ac));
            if (ac.type == LevelAction::Type::Dialog) {
                fieldRow("tActText:" + n, "Text:", ac.text);
                const LevelNpc* who = ac.kind == LevelAction::Target::Npc ? lv.findNpc(ac.target) : nullptr;
                if (!lv.npcs.empty())
                    fullButton("actTarget:" + n, who ? "Speaker: " + who->name : std::string("Speaker: none"));
            }
            if (ac.type == LevelAction::Type::MoveNpc || ac.type == LevelAction::Type::MoveEnemy)
                fullButton("actTarget:" + n, "Next " + std::string(ac.type == LevelAction::Type::MoveNpc ? "actor" : "enemy"));
            if (ac.hasPoint()) {
                fieldRow("tActX:" + n, "Point X:", formatFixed(ac.pos.x, 2));
                fieldRow("tActY:" + n, "Point Y:", formatFixed(ac.pos.y, 2));
            }
            if (ac.hasPoint() || ac.type == LevelAction::Type::Dialog)
                fieldRow("tActSeconds:" + n, ac.type == LevelAction::Type::Camera ? "Stays (s):"
                                             : ac.hasPoint()                      ? "Takes (s):"
                                                                                  : "Shown (s):",
                         formatFixed(ac.seconds, 1));
            if (ac.type == LevelAction::Type::Camera) fieldRow("tActZoom:" + n, "Zoom (m):", formatFixed(ac.zoom, 1));
            fieldRow("tActDelay:" + n, "After (s):", formatFixed(ac.delay, 1));
            buttonPair("actDel:" + n, "Remove", i > 0 ? "actUp:" + n : std::string(), "Move up");
            curY -= lm.gapXS();
        }
        if (e.actions.empty()) {
            note("Does nothing yet: drag its violet");
            note("knob onto an enemy, item or spawner");
        }
        buttonPair("addDialog", "Add Dialog", "addCameraMove", "Add Camera");
        buttonPair("addActorMove", "Move Actor", "addEnemyMove", "Move Enemy");
        fieldRow(e, "tEvX");
        fieldRow(e, "tEvY");
    } else if (te.selType() == TerrainEditor::Sel::Npc && a >= 0 && a < (int)lv.npcs.size()) {
        const LevelNpc& c = lv.npcs[a];
        subhead("Story actor " + std::to_string(c.id));
        curY -= lm.gapL();
        fieldRow("tNpcName", "Name:", c.name);
        fullButton("npcTint", "Colour: " + std::to_string(c.tint + 1) + " of " + std::to_string(kNpcTintCount));
        fieldRow(c, "tNpcX");
        fieldRow(c, "tNpcY");
        fieldRow(c, "tNpcH");
        note("Shown only: it never changes a run.");
        note("Events show, hide and move it;");
        note("a dialog line can be its own.");
    } else {
        if (te.selCount() > 1) note(std::to_string(te.selCount()) + " selected: drag, arrows, Ctrl+C/D, Del");
        note("Zones: " + std::to_string(lv.zones.size()) + "   Items: " + std::to_string(lv.items.size()));
        note("Enemies: " + std::to_string(lv.enemies.size()) + "   Objects: " + std::to_string(lv.props.size()));
        if (lv.hasEvents())
            note("Spawners: " + std::to_string(lv.spawners.size()) + "   Events: " + std::to_string(lv.events.size()));
    }

    subhead("Objectives");
    curY -= lm.gapL();
    for (size_t i = 0; i < lv.objectives.size(); ++i) {
        const LevelObjective& o = lv.objectives[i];
        const std::string n = std::to_string(i);
        fullButton("objType:" + n, std::to_string(i + 1) + ". " + lv.describe(o));
        if (o.usesZone()) {
            const LevelZone* z = lv.findZone(o.zoneId);
            fullButton("objZone:" + n, z ? std::string("Zone: ") + levelZoneKindName(z->kind) + " " +
                                               std::to_string(z->id)
                                         : std::string("Zone: pick one"));
        }
        if (o.usesCount())
            fieldRow("tObjCount:" + n, "Needed:", o.count > 0 ? std::to_string(o.count) : std::string("all"));
        if (o.usesSeconds()) fieldRow("tObjSeconds:" + n, "Seconds:", formatFixed(o.seconds, 1));
        buttonPair("objOptional:" + n, o.optional ? "Bonus" : "Required", "objDel:" + n, "Remove");
        if (i > 0) fullButton("objUp:" + n, "Move up");
        curY -= lm.gapXS();
    }
    if (lv.objectives.empty()) note("None: nothing to win or lose yet");
    fullButton("addObjective", "Add Objective");
    if (lv.objectives.size() > 1)
        fullButton("levelSequential", lv.sequential ? "Order: as listed" : "Order: any");
    fieldRow(lv, "tLevelTime");

    subhead("Attempt");
    curY -= lm.gapL();
    fullButton("levelControl", std::string("Control: ") + levelControlName(lv.control));
    if (lv.control != LevelControl::Autonomous) {
        fieldRow(lv, "tAssistWaypoint");
        fieldRow(lv, "tAssistRecover");
        fieldRow(lv, "tAssistTime");
        if (!lv.enemies.empty() || lv.assistUses(LevelAssist::Type::AirStrike) > 0) fieldRow(lv, "tAssistStrike");
    }
    fieldRow(lv, "tLevelPar");
    fieldRow(lv, "tLevelBudget");
    fieldRow(lv, "tLevelVariation");

    // What would stop the level from being won, and whether its author has won it as it stands.
    subhead("Check");
    curY -= lm.gapL();
    const std::vector<LevelProblem> problems = checkLevel(t);
    for (const LevelProblem& p : problems) note((p.blocks ? "! " : "- ") + p.text);
    if (problems.empty()) note(lv.empty() ? "Nothing to check yet" : "No problems found");
    if (lv.requiredCount() > 0) {
        actButton("testAttempt", "Playtest  [F5]");
        const std::string how = lv.proof.help == "none" ? "unaided" : lv.proof.help;
        note(levelVerified(t)  ? "Verified: won in " + formatFixed(lv.proof.time, 1) + " s, " + how
             : lv.proof.set() ? "Changed since your win: retest"
                              : "Not verified: win a playtest");
    }

    subhead("Game");
    curY -= lm.gapL();
    fieldRow("tLevelName", "Name:", t.name);
    fieldRow("tLevelBrief", "Briefing:", lv.brief);
    fullButton("levelAttemptOnly", lv.attemptOnly ? "Use: level (attempt only)" : "Use: level or course");
    fullButton("saveUserLevel", "Save to My Levels");
}

void Builder::terrainTab() {
    const TerrainDesign& t = editor.terrain();
    title(t.name);
    if (out.isSimRunning) {
        note("Simulation running: terrain edits apply");
        note("to the next run.");
        return;
    }
    if (section("gen", "Generator")) {
        std::string typeLabel = std::string("Type: ") + (t.generator.enabled ? terrainGenTypeName(t.generator.type)
                                                                             : (t.name == "Flat" ? "flat" : "custom"));
        buttonPair("terrainTypeCycle", typeLabel, t.generator.enabled ? "terrainNewSeed" : "", "New Seed");
        if (t.generator.enabled) {
            fieldRow("terrainSeed", "Seed:", std::to_string(t.generator.seed));
            fieldRow(t.generator, "terrainDifficulty");
            fieldRow(t.generator, "terrainLength");
            fieldRow(t.generator, "terrainItems");
            fieldRow(t.generator, "terrainEnemies");
            fieldRow(t.generator, "terrainCrates");
            fieldRow(t.generator, "terrainSpawners");
            fullButton("terrainGoalToggle", t.generator.goalZone ? "Goal zone: On" : "Goal zone: Off");
            fullButton("terrainRandomToggle", editor.terrainEditor().randomize() ? "Training: new seed each gen"
                                                                                 : "Training: this terrain only");
        } else {
            note("Click Type to pick a generator.");
        }
    }
    curY -= lm.gapXS();
    if (section("biome", "Biome: " + tilesetLabel(t.tileset))) {
        // One button per tileset of gfx/, three to a row; the current one is lit.
        std::vector<std::pair<std::string, std::string>> row;
        for (const std::string& name : tilesetNames()) {
            row.push_back({"act:biome:" + (name.empty() ? std::string("none") : name), tilesetLabel(name)});
            if (row.size() == 3) {
                buttonRow(row);
                row.clear();
            }
        }
        buttonRow(row);
    }
    curY -= lm.gapXS();
    if (section("course", "Course")) {
        fieldRow(t, "tSpawnX");
        if (t.hasFinish()) fieldRow(t, "tFinishX");
        fieldRow(t, "tKillY");
        if (!t.hasFinish()) fullButton("addFinish", "Add Finish Line");
        fullButton("act:terrainMirror",
                   std::string("Course runs: ") +
                       (t.hasFinish() && t.finishX < t.spawnX ? "left (mirror)" : "right (mirror)"));
    }
    curY -= lm.gapXS();
    if (section("level", "Level", (int)t.level.objectives.size())) levelSection();
    curY -= lm.gapXS();
    if (section("geom", "Geometry")) {
        fullButton("terrainEditToggle",
                   editor.terrainEditor().editMode() ? "Editing geometry (Tab to stop)" : "Edit geometry [Tab]");
        if (editor.terrainEditor().editMode()) {
            const auto ts = editor.terrainEditor().selType();
            const int a = editor.terrainEditor().selA(), b = editor.terrainEditor().selB();
            if (ts == TerrainEditor::Sel::Obstacle && a >= 0 && a < (int)t.obstacles.size()) {
                const auto& o = t.obstacles[a];
                subhead("Obstacle #" + std::to_string(a));
                curY -= lm.gapL();
                fieldRow(o, "tObsX");
                fieldRow(o, "tObsY");
                fieldRow(o, "tObsW");
                fieldRow(o, "tObsH");
                fieldRow(o, "tObsAngle");
                fieldRow(o, "tObsFriction");
            } else if (ts == TerrainEditor::Sel::Vertex && a >= 0 && a < (int)t.surfaces.size() && b >= 0 &&
                       b < (int)t.surfaces[a].points.size()) {
                const auto& p = t.surfaces[a].points[b];
                subhead("Surface " + std::to_string(a) + ", vertex " + std::to_string(b));
                curY -= lm.gapL();
                fieldRow("tVertX", "X:", formatFixed(p.x, 2));
                fieldRow("tVertY", "Y:", formatFixed(p.y, 2));
                fieldRow(t.surfaces[a], "tSurfFriction");
            }
            const double snap = editor.terrainEditor().snapStep();
            buttonPair("addObstacle", "Add Obstacle", "terrainSnapCycle",
                       snap > 0.0 ? "Snap: " + formatFixed(snap, 2) + " m" : std::string("Snap: off"));
            note("Left panel: pick, then click to place");
            note("Drag elements and their handles");
            note("Shift+click: add to the selection,");
            note("or a vertex on a surface");
            note("Drag empty space: select a box");
            note("Double-click vertex: whole surface");
            note("Ctrl+C / V / D, arrows, Del");
            note("Edits switch the generator off");
        } else {
            note(std::to_string(t.surfaces.size()) + " surfaces, " + std::to_string(t.obstacles.size()) + " obstacles");
        }
    }
}

// ===========================================================================
// Robot tab: robot settings + structure, or the selected item's properties
// ===========================================================================

}  // namespace props
}  // namespace mech
