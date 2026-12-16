#include "editor/ui/ui_status_bar.h"
#include "robot/part_catalog.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h"
#include <cctype>
#include <sstream>
#include <iomanip>

namespace mech {

void StatusBar::render(Renderer& renderer, const LayoutMetrics& layout, Editor& editor) {
    double px = layout.wPct(8);
    double y = layout.hPct(6);
    std::string mode;
    const SimulationRunner* runner = &editor.runner();
    if (editor.testDrive().capturingKey())
        mode = "PRESS A KEY - Esc cancels, Del removes";
    else if (editor.isSimRunning())
        mode = runner->isAttempt() ? "ATTEMPT" : runner->isTest() ? "TEST DRIVE" : runner->isPlayback() ? "PLAYBACK" : "SIMULATING";
    else if (editor.terrainEditor().editMode()) {  // the level designer: its mode
        mode = TerrainEditor::modeLabel(editor.terrainEditor().mode());
        for (char& c : mode) c = (char)std::toupper((unsigned char)c);
    }
    else if (!editor.tools().pickParentSlot.empty()) {
        const std::string& s = editor.tools().pickParentSlot;
        mode = std::string("PICK ") +
               (s == "A"   ? "PARENT (A)"
                : s == "B" ? "CHILD (B)"
                           : "PARENT") +
               " - click a part, Esc cancels";
    } else {
        Tool t = editor.tools().tool;
        if (t == Tool::Select)
            mode = "SELECT";
        else if (t == Tool::AddBox)
            mode = "ADD BOX";
        else if (t == Tool::AddCircle)
            mode = "ADD CIRCLE";
        else if (t == Tool::AddCapsule)
            mode = "ADD CAPSULE";
        else if (t == Tool::AddPolygon)
            mode = "ADD POLYGON";
        else if (t == Tool::AddJoint || t == Tool::AddPiston || t == Tool::AddWheel) {
            int jfb = editor.tools().jointFirstBody;
            const char* what = t == Tool::AddPiston ? "PISTON" : t == Tool::AddWheel ? "WHEEL" : "JOINT";
            mode = std::string("ADD ") + what + " [step " + std::to_string(jfb == -1 ? 1 : 2) + "/2]";
        } else if (t == Tool::AddSensor)
            mode = "ADD SENSOR";
        else if (t == Tool::AddRaySensor)
            mode = "ADD RAY SENSOR";
        else if (t == Tool::AddScanner)
            mode = "ADD TERRAIN SCANNER";
        else if (t == Tool::AddThruster)
            mode = "ADD THRUSTER";
        else if (t == Tool::AddJumpPad)
            mode = "ADD JUMP PAD";
        else if (t == Tool::AddGun)
            mode = "ADD GUN";
        else if (t == Tool::PlacePreset) {
            const CatalogEntry* e = findCatalogEntry(editor.tools().presetId);
            mode = e && e->root() ? "PLACE CORE" : "PLACE PART";
        }
        else
            mode = "?";
    }
    ui::drawLabel(renderer, px, y, layout.fontSmall(), "Mode: " + mode, Color{0.75, 0.76, 0.82});
    px += layout.wPct(160);
    Vec2 wp = editor.lastWorldPos();
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << "World: (" << wp.x << "," << wp.y << ")";
    ui::drawLabel(renderer, px, y, layout.fontTiny(), oss.str(), Theme::MutedText);
    px += layout.wPct(150);
    SelType st = editor.selection().type;
    int sid = editor.selection().id;
    if (editor.terrainEditor().editMode()) {  // terrain edit mode has its own selection
        const std::string text = editor.terrainEditor().statusText();
        ui::drawLabel(renderer, px, y, layout.fontTiny(), text,
                      text == "No selection" ? Theme::MutedText : Color{0.95, 0.92, 0.55});
    } else if (st != SelType::None && st != SelType::MultiPart) {
        std::string selStr;
        if (st == SelType::Part)
            selStr = "Selected Part #" + std::to_string(sid);
        else if (st == SelType::Joint)
            selStr = "Selected Joint #" + std::to_string(sid);
        else if (st == SelType::Thruster)
            selStr = "Selected Thruster #" + std::to_string(sid);
        else if (st == SelType::Sensor)
            selStr = "Selected Sensor #" + std::to_string(sid);
        else if (st == SelType::RaySensor)
            selStr = "Selected Ray Sensor #" + std::to_string(sid);
        else if (st == SelType::Scanner)
            selStr = "Selected Terrain Scanner #" + std::to_string(sid);
        ui::drawLabel(renderer, px, y, layout.fontTiny(), selStr, Color{0.95, 0.92, 0.55});
    } else if (st == SelType::MultiPart) {
        ui::drawLabel(renderer, px, y, layout.fontTiny(),
                      "Multi-select " + std::to_string(editor.selection().multiIds.size()) + " parts",
                      Color{0.95, 0.92, 0.55});
    } else {
        ui::drawLabel(renderer, px, y, layout.fontTiny(), "No selection", Theme::MutedText);
    }
    const std::string toast = editor.toast();
    if (!toast.empty())
        ui::drawLabel(renderer, px + layout.wPct(120), y, layout.fontTiny(), toast, Color{0.55, 0.9, 0.95});
    if (runner->hasSeedNetwork()) {
        std::string seed = runner->seedInfo().path;
        auto slash = seed.find_last_of("/\\");
        if (slash != std::string::npos) seed = seed.substr(slash + 1);
        ui::drawLabel(renderer, px + layout.wPct(170), y, layout.fontTiny(), "Seed: " + seed, Color{0.55, 0.85, 0.55});
    }
    std::string fpsStr = std::to_string((int)(1.0 / 0.016)) + " FPS";
    double tw = measureText(fpsStr, layout.fontTiny());
    sessionsRect = UIRect{};
    if (const int n = editor.slots().sessions().activeCount(); n > 0) {
        const std::string ses = std::to_string(n) + (n == 1 ? " session training" : " sessions training");
        const double sw = measureText(ses, layout.fontTiny());
        const double sx = layout.winW - layout.rightPanelW() - tw - sw - 30;
        sessionsRect = UIRect{sx - 4, 0, sw + 8, layout.statusH()};
        const auto [mx, uiY] = ui::mousePos(renderer, layout.winH);
        const bool hov = sessionsRect.contains(mx, uiY);
        if (hov) drawUIRect(renderer, sessionsRect, Color{0.18, 0.22, 0.18});
        ui::drawLabel(renderer, sx, y, layout.fontTiny(), ses, hov ? Color{0.80, 0.98, 0.70} : Color{0.65, 0.85, 0.55});
    }
    ui::drawLabel(renderer, layout.winW - layout.rightPanelW() - tw - 12, y, layout.fontTiny(), fpsStr,
                  Color{0.45, 0.46, 0.52});
}

}  // namespace mech
