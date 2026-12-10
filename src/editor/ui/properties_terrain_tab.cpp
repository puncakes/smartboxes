// Terrain tab: generator settings, spawn / finish / kill line and terrain edit mode.
#include "editor/ui/properties_builder.h"

namespace mech {
namespace props {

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
            fullButton("terrainRandomToggle", editor.terrainEditor().randomize() ? "Training: new seed each gen"
                                                                                 : "Training: this terrain only");
        } else {
            note("Click Type to pick a generator.");
        }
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
            fullButton("addObstacle", "Add Obstacle");
            note("Drag vertices, obstacles, markers");
            note("Shift+click surface: add vertex");
            note("Del: remove selection");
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
