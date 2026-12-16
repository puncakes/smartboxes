// The workshop's Terrain tab: the training course (generator, biome, markers) and a summary of the
// level on it. Everything a level is made of is edited in the Level Designer (properties_designer.cpp),
// which shares the three sections below.
#include "editor/ui/properties_builder.h"
#include "render/tileset.h"

namespace mech {
namespace props {

void Builder::generatorSection() {
    const TerrainDesign& t = editor.terrain();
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

// One button per tileset of gfx/, three to a row; the current one is lit.
void Builder::biomeSection() {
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

void Builder::markersSection() {
    const TerrainDesign& t = editor.terrain();
    fieldRow(t, "tSpawnX");
    if (t.hasFinish()) fieldRow(t, "tFinishX");
    fieldRow(t, "tKillY");
    if (!t.hasFinish()) fullButton("addFinish", "Add Finish Line");
    fullButton("act:terrainMirror", std::string("Course runs: ") +
                                        (t.hasFinish() && t.finishX < t.spawnX ? "left (mirror)" : "right (mirror)"));
}

void Builder::terrainTab() {
    const TerrainDesign& t = editor.terrain();
    const LevelData& lv = t.level;
    title(t.name);
    if (out.isSimRunning) {
        note("Simulation running: terrain edits apply");
        note("to the next run.");
        return;
    }
    if (section("gen", "Generator")) generatorSection();
    curY -= lm.gapXS();
    if (section("biome", "Biome: " + tilesetLabel(t.tileset))) biomeSection();
    curY -= lm.gapXS();
    if (section("course", "Course")) markersSection();
    curY -= lm.gapXS();
    // What is on the terrain, in short: it is made in the Level Designer.
    if (section("level", "Level", (int)lv.objectives.size())) {
        for (size_t i = 0; i < lv.objectives.size(); ++i)
            note(std::to_string(i + 1) + ". " + lv.describe(lv.objectives[i]) + (lv.objectives[i].optional ? " (bonus)" : ""));
        if (lv.objectives.empty()) note("No objectives: a plain course");
        note(std::to_string(t.surfaces.size()) + " surfaces, " + std::to_string(t.obstacles.size()) + " obstacles");
        if (!lv.empty()) {
            note("Zones: " + std::to_string(lv.zones.size()) + "   Items: " + std::to_string(lv.items.size()));
            note("Enemies: " + std::to_string(lv.enemies.size()) + "   Objects: " + std::to_string(lv.props.size()));
            if (lv.hasEvents())
                note("Spawners: " + std::to_string(lv.spawners.size()) + "   Events: " + std::to_string(lv.events.size()));
        }
        fullButton("terrainEditToggle", "Open Level Designer  [Tab]");
        if (lv.requiredCount() > 0) actButton("testAttempt", "Attempt  [F5]");
    }
}

}  // namespace props
}  // namespace mech
