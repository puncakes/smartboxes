// Default mode: the robot editor. Also applies the --screenshot* flags, which drive the editor
// without interaction (see AGENTS.md > Verifying changes).
#include "app/modes.h"
#include "editor/editor.h"
#include "util/key_names.h"
#include <cstdio>
#include <fstream>
#include <iostream>

namespace mech {

namespace {

// Design the editor opens when no --design is given (if the file exists).
const char* kDefaultEditorDesign = "examples/example_robot.json";

void loadStartupDesign(Editor& editor, const CliOptions& o) {
    if (!o.designPath.empty()) {
        // Links were already folded into the CLI paths (applyDesignLinks).
        editor.loadDesign(o.designPath, false, /*applyLinks=*/false);
        if (!o.fitnessPath.empty()) editor.loadFitness(o.fitnessPath);
        if (!o.loadNetworkPath.empty()) editor.loadNetwork(o.loadNetworkPath);
        return;
    }
    // Same search as RobotDesign::loadFromFile (cwd, then parents, e.g. when run from build/).
    // Opened untitled so saving asks for a name instead of overwriting the example.
    // Missing file: keep the built-in default robot quietly.
    const std::string name = kDefaultEditorDesign;
    for (const std::string& p : {name, "../" + name, "../../" + name, "../../../" + name})
        if (std::ifstream(p).good()) {
            editor.loadDesign(p, /*untitled=*/true);
            break;
        }
}

SelType selTypeForPrefix(char k) {
    switch (k) {
        case 't': return SelType::Thruster;
        case 'j': return SelType::Joint;
        case 'x': return SelType::Sensor;
        case 'y': return SelType::RaySensor;
        case 's': return SelType::Scanner;
        default: return SelType::Part;
    }
}

// --screenshot-select SEL[:open]: select an item, optionally simulating a drag (forms in AGENTS.md).
void applyScreenshotSelect(Editor& editor, std::string sel) {
    if (sel.empty()) return;
    // A trailing ":open" opens the parent chooser of the selection.
    bool openChooser = false;
    if (sel.size() > 5 && sel.compare(sel.size() - 5, 5, ":open") == 0) {
        openChooser = true;
        sel.resize(sel.size() - 5);
    }
    const char k = sel[0];
    const bool prefixed = k == 't' || k == 'j' || k == 'x' || k == 'y' || k == 's';
    const char* rest = sel.c_str() + 1;  // after the prefix letter
    int id = -1, handle = -1;
    double dx = 0, dy = 0;
    if (std::sscanf(prefixed ? rest : sel.c_str(), "%d:m:%lf:%lf", &id, &dx, &dy) == 3) {
        // [t|j|x|y|s]ID:m:DX:DY: snapped move drag of a part / thruster / joint anchor / sensor
        editor.manipulator().debugMove(selTypeForPrefix(k), id, Vec2(dx, dy));
    } else if (k == 'c' && std::sscanf(rest, "%d", &id) == 1) {
        editor.select(SelType::Subsystem, id);  // controller (0 = main)
    } else if ((k == 'x' || k == 'y' || k == 's') && std::sscanf(rest, "%d", &id) == 1) {
        editor.select(selTypeForPrefix(k), id);
    } else if (k == 'j') {  // joint: jID[:DX:DY] drags its axis handle
        const int n = std::sscanf(rest, "%d:%lf:%lf", &id, &dx, &dy);
        if (n >= 1) editor.manipulator().debugSelectJoint(id, n >= 3, Vec2(dx, dy));
    } else if (k == 't') {  // thruster: tID[:DX:DY] drags its rotate handle
        const int n = std::sscanf(rest, "%d:%lf:%lf", &id, &dx, &dy);
        if (n >= 1) editor.manipulator().debugSelectThruster(id, n >= 3, Vec2(dx, dy));
    } else if (std::sscanf(sel.c_str(), "%d:%d:%lf:%lf", &id, &handle, &dx, &dy) >= 1) {
        editor.manipulator().debugSelectPart(id, handle, Vec2(dx, dy));  // part: ID[:HANDLE:DX:DY]
    }
    if (openChooser) editor.debugOpenParentChooser();
}

void applyScreenshotOptions(Editor& editor, const ScreenshotOptions& shot) {
    ScreenshotDriver& driver = editor.screenshots();
    driver.path = shot.path;
    driver.frames = shot.path.empty() ? 0 : shot.frames;
    driver.autoRun = shot.run;
    driver.tooltipField = shot.tooltip;
    driver.sessions = shot.sessions;
    driver.viewSession = shot.viewSession;
    driver.skills = shot.skills;
    driver.fitness = shot.fitness;
    // --screenshot-test K1,K2,...
    for (size_t p = 0; p < shot.testKeys.size();) {
        size_t c = shot.testKeys.find(',', p);
        if (c == std::string::npos) c = shot.testKeys.size();
        if (int k = parseKeyName(shot.testKeys.substr(p, c - p))) driver.testKeys.push_back(k);
        p = c + 1;
    }
    applyScreenshotSelect(editor, shot.select);

    static const std::pair<const char*, RightTab> kTabs[] = {{"robot", RightTab::Robot},
                                                             {"train", RightTab::Train},
                                                             {"terrain", RightTab::Terrain},
                                                             {"render", RightTab::Render}};
    for (auto& [name, tab] : kTabs)
        if (shot.tab == name) editor.debugShowTab(tab);

    static const std::pair<const char*, OpenMenu> kMenus[] = {{"file", OpenMenu::File},
                                                              {"edit", OpenMenu::Edit},
                                                              {"simulate", OpenMenu::Simulate},
                                                              {"view", OpenMenu::View},
                                                              {"terrain", OpenMenu::Terrain}};
    for (auto& [name, menu] : kMenus)
        if (shot.menu == name) editor.debugOpenMenu(menu);
}

}  // namespace

int runEditor(const CliOptions& o, const TerrainDesign& terrain) {
    Editor editor;
    if (!editor.init(o.width, o.height, "NeuralMech CPP - Robot Editor")) {
        std::cerr << "Failed to initialize editor\n";
        return 1;
    }
    editor.terrainEditor().set(terrain, o.terrainGenSpec.empty() ? o.terrainPath : std::string());
    loadStartupDesign(editor, o);
    if (o.editTerrain) editor.terrainEditor().toggleEditMode();
    applyScreenshotOptions(editor, o.shot);

    std::cout << "=== Robot Editor Mode ===\n"
              << "Design your robot with mouse clicks/drags.\n"
              << "Top menu / toolbar for adding parts.\n"
              << "Right panel is the hierarchical properties menu for the selected part.\n"
              << "File menu Save/Load (Ctrl+S / Ctrl+O) saves/loads robot design JSON\n"
              << "Press SPACE or Run to simulate the edited robot with physics.\n";
    editor.run();
    editor.shutdown();
    return 0;
}

}  // namespace mech
