#include "editor/ui/ui_menu_bar.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "editor/editor.h"
#include "editor/commands/actions.h"
#include "render/renderer.h"
#include <GLFW/glfw3.h>

namespace mech {

namespace {
struct MenuDef {
    OpenMenu id;
    const char* label;
    double widthPct;
};  // width: wPct(widthPct)
const MenuDef kMenus[] = {
    {OpenMenu::File, "File", 38}, {OpenMenu::Edit, "Edit", 38},       {OpenMenu::Simulate, "Simulate", 62},
    {OpenMenu::View, "View", 38}, {OpenMenu::Terrain, "Terrain", 52},
};

double dropdownWidth(const LayoutMetrics& lm) {
    return lm.wPct(160);
}
double rowHeight(const LayoutMetrics& lm) {
    return lm.hPct(19);
}
double separatorHeight(const LayoutMetrics& lm) {
    return lm.hPct(8);
}
double barTextY(const LayoutMetrics& lm) {
    return lm.winH - lm.topBarH() + (lm.topBarH() - 7 * lm.fontSmall()) * 0.5;
}
}  // namespace

// ---------------------------------------------------------------------------
// Menu contents
// ---------------------------------------------------------------------------

std::vector<MenuBar::Item> MenuBar::items(OpenMenu menu, bool simRunning) {
    const Item sep{"", nullptr};
    switch (menu) {
        case OpenMenu::File:
            return {
                {"Main Menu", [](Editor& e) { e.shell().open(GameShell::Screen::MainMenu); }},
                {"Play Levels...", [](Editor& e) { e.shell().open(GameShell::Screen::Levels); }},
                sep,
                {"New", [](Editor& e) { e.requestNew(); }},
                {"Save As...", [](Editor& e) { e.ui().showSaveDialog(); }},
                {"Save", [](Editor& e) { e.saveDesignToCurrentFile(); }},
                {"Load...", [](Editor& e) { e.requestLoad(); }},
                sep,
                {"Export Robot (one file)...", [](Editor& e) { e.requestExportRobot(); }},
                {"Import Robot...", [](Editor& e) { e.ui().showRobotImportDialog(); }},
                sep,
                {"Quit", [](Editor& e) { e.requestQuit(); }},
            };
        case OpenMenu::Edit:
            return {
                {"Undo [Ctrl+Z]", [](Editor& e) { e.undo(); }},
                {"Redo [Ctrl+Y]", [](Editor& e) { e.redo(); }},
                sep,
                {"Copy [Ctrl+C]", [](Editor& e) { e.tools().copySelection(); }},
                {"Paste [Ctrl+V]", [](Editor& e) { e.tools().pasteClipboard(false); }},
                {"Duplicate [Ctrl+D]", [](Editor& e) { e.tools().duplicateSelection(); }},
                {"Select All [Ctrl+A]", [](Editor& e) { e.tools().selectAll(); }},
                sep,
                {"Delete [Del]", [](Editor& e) { e.deleteSelected(); }},
            };
        case OpenMenu::Simulate:
            return {
                {simRunning ? "Stop [Space]" : "Run [Space]", [](Editor& e) { e.toggleSimulation(); }},
                {"Reset [R]", [](Editor& e) { e.resetSimulation(); }},
                {"Gravity Earth", [](Editor& e) { e.setGravity(Vec2(0, -9.81)); }},
                {"Gravity Low", [](Editor& e) { e.setGravity(Vec2(0, -3.0)); }},
                {"Fitness Function...", [](Editor& e) { e.ui().showFitnessEditor(); }},
                {"Skills & Sessions [K]", [](Editor& e) { e.slots().openSkillTrainer(); }},
                {"Test Drive / Stop (hotkeys)", [](Editor& e) { runAction(e, "act:testDrive"); }},
                {"Attempt Level / Stop", [](Editor& e) { runAction(e, "act:testAttempt"); }},
                sep,
                {"Save Best Network...", [](Editor& e) { e.ui().showNetworkSaveDialog(); }},
                {"Load Network...", [](Editor& e) { e.ui().showNetworkLoadDialog(); }},
                {"Watch Loaded Network", [](Editor& e) { e.watchNetwork(); }},
                {"Clear Loaded Network", [](Editor& e) { e.clearNetwork(); }},
            };
        case OpenMenu::Terrain: {
            std::vector<Item> out;
            const char* kTypeLabels[kTerrainGenTypeCount] = {"Flat",   "Hills", "Stairs", "Gaps",
                                                             "Rubble", "Slope", "Mixed"};
            for (int i = 0; i < kTerrainGenTypeCount; ++i)
                out.push_back({kTypeLabels[i], [i](Editor& e) { e.terrainEditor().setType((TerrainGenType)i); }});
            out.insert(out.end(), {
                                      sep,
                                      {"New Seed", [](Editor& e) { e.terrainEditor().newSeed(); }},
                                      {"Harder (+0.1)", [](Editor& e) { e.terrainEditor().adjustDifficulty(0.1); }},
                                      {"Easier (-0.1)", [](Editor& e) { e.terrainEditor().adjustDifficulty(-0.1); }},
                                      {"Mirror (run left/right)", [](Editor& e) { e.mirrorTerrain(); }},
                                      sep,
                                      {"Next Biome", [](Editor& e) { e.terrainEditor().cycleTileset(); }},
                                      sep,
                                      {"Load Terrain...", [](Editor& e) { e.ui().showTerrainLoadDialog(); }},
                                      {"Load Underground Test",
                                       [](Editor& e) { e.terrainEditor().load("examples/terrain_underground.json"); }},
                                      {"Save Terrain As...", [](Editor& e) { e.ui().showTerrainSaveDialog(); }},
                                      {"Save to My Levels", [](Editor& e) { e.shell().saveUserLevel(e.terrain()); }},
                                      {"Import Level...", [](Editor& e) { e.ui().showLevelImportDialog(); }},
                                      {"New Level", [](Editor& e) { e.terrainEditor().newLevel(); }},
                                      {"Playtest Level [F5]", [](Editor& e) { runAction(e, "act:testAttempt"); }},
                                      sep,
                                      {"Edit Terrain [Tab]", [](Editor& e) { e.terrainEditor().toggleEditMode(); }},
                                      {"Add Obstacle", [](Editor& e) { e.terrainEditor().addObstacle(); }},
                                      {"Add Finish Line", [](Editor& e) { e.terrainEditor().addFinish(); }},
                                      sep,
                                      {"Add Goal Zone",
                                       [](Editor& e) { e.terrainEditor().addZone(LevelZone::Kind::Goal); }},
                                      {"Add Hazard Zone",
                                       [](Editor& e) { e.terrainEditor().addZone(LevelZone::Kind::Hazard); }},
                                      {"Add Switch Zone",
                                       [](Editor& e) { e.terrainEditor().addZone(LevelZone::Kind::Switch); }},
                                      {"Add Item", [](Editor& e) { e.terrainEditor().addItem(); }},
                                      {"Add Crate",
                                       [](Editor& e) { e.terrainEditor().addProp(LevelProp::Kind::Crate); }},
                                      {"Add Platform",
                                       [](Editor& e) { e.terrainEditor().addProp(LevelProp::Kind::Platform); }},
                                      {"Add Door",
                                       [](Editor& e) { e.terrainEditor().addProp(LevelProp::Kind::Door); }},
                                      {"Add Target",
                                       [](Editor& e) { e.terrainEditor().addEnemy(LevelEnemy::Kind::Target); }},
                                      {"Add Turret",
                                       [](Editor& e) { e.terrainEditor().addEnemy(LevelEnemy::Kind::Turret); }},
                                      {"Add Drone",
                                       [](Editor& e) { e.terrainEditor().addEnemy(LevelEnemy::Kind::Drone); }},
                                      {"Add Objective", [](Editor& e) { e.terrainEditor().addObjective(); }},
                                  });
            return out;
        }
        case OpenMenu::View:
            return {
                {"Home [H]", [](Editor& e) { e.resetCamera(); }},
                {"Zoom In", [](Editor& e) { e.zoomIn(); }},
                {"Zoom Out", [](Editor& e) { e.zoomOut(); }},
                {"Top View", nullptr},  // placeholder: closes the menu, no action yet
                {"Toggle Preview [P]", [](Editor& e) { e.preview().toggle(); }},
                {"Preview Live/Replay [L]", [](Editor& e) { e.preview().cycleMode(); }},
                {"Reset Preview Window", [](Editor& e) { e.preview().resetWindow(); }},
                {"Render Options...", [](Editor& e) { e.ui().showRenderTab(); }},
            };
        default: return {};
    }
}

// ---------------------------------------------------------------------------
// Geometry (shared by drawing and hit testing)
// ---------------------------------------------------------------------------

std::vector<MenuBar::Tab> MenuBar::tabs(const LayoutMetrics& lm) const {
    std::vector<Tab> out;
    double x = lm.wPct(8);
    for (auto& def : kMenus) {
        double w = lm.wPct(def.widthPct);
        out.push_back(
            {def.id, def.label, UIRect{x, lm.winH - lm.topBarH() + lm.gapXS() * 0.5, w, lm.topBarH() - lm.gapXS()}});
        x += w + lm.gapS();
    }
    return out;
}

MenuBar::Dropdown MenuBar::dropdown(const LayoutMetrics& lm, OpenMenu menu, bool simRunning) const {
    Dropdown out;
    if (menu == OpenMenu::None) return out;
    out.items = items(menu, simRunning);
    double dropH = 0;
    for (auto& it : out.items) dropH += it.isSeparator() ? separatorHeight(lm) : rowHeight(lm);
    // Aligned under its tab.
    double dropX = 0;
    for (auto& t : tabs(lm))
        if (t.menu == menu) dropX = t.rect.x;
    const double dropW = dropdownWidth(lm), dropY = lm.winH - lm.topBarH() - dropH;
    out.bounds = UIRect{dropX, dropY, dropW, dropH};
    double top = dropY + dropH;
    for (auto& it : out.items) {
        double h = it.isSeparator() ? separatorHeight(lm) : rowHeight(lm);
        top -= h;
        out.rows.push_back(UIRect{dropX, top, dropW, h});
    }
    return out;
}

// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------

void MenuBar::render(Renderer& renderer, const LayoutMetrics& layout, OpenMenu openMenu) const {
    const auto [mx, uiY] = ui::mousePos(renderer, layout.winH);
    const double textY = barTextY(layout);
    for (auto& tab : tabs(layout)) {
        bool active = (openMenu == tab.menu);
        bool hov = tab.rect.contains(mx, uiY);
        Color bg = Theme::PanelBg;
        if (active)
            bg = Color{0.22, 0.23, 0.30};
        else if (hov)
            bg = Theme::BtnBg;
        drawUIRect(renderer, tab.rect, bg);
        if (active || hov) drawUIRectOutline(renderer, tab.rect, Color{0.28, 0.29, 0.34});
        double fs = layout.fontSmall();
        double tw = measureText(tab.label, fs);
        drawText(renderer, tab.rect.x + (tab.rect.w - tw) * 0.5, textY, fs, tab.label, Color{0.86, 0.87, 0.91});
    }
}

void MenuBar::renderDropdown(Renderer& renderer, const LayoutMetrics& layout, OpenMenu openMenu,
                             bool simRunning) const {
    if (openMenu == OpenMenu::None) return;
    auto dd = dropdown(layout, openMenu, simRunning);
    drawUIRect(renderer, dd.bounds, Theme::BtnBg);
    drawUIRectOutline(renderer, dd.bounds, Color{0.27, 0.28, 0.33});
    const auto [mx, uiY] = ui::mousePos(renderer, layout.winH);
    for (size_t i = 0; i < dd.items.size(); ++i) {
        UIRect row = dd.rows[i];
        if (dd.items[i].isSeparator()) {
            double ly = row.y + row.h * 0.5;
            drawUILine(renderer, row.x + layout.wPct(6), ly, row.x + row.w - layout.wPct(6), ly,
                       Color{0.30, 0.31, 0.37});
            continue;
        }
        bool hov = row.contains(mx, uiY);
        if (hov)
            drawUIRect(renderer, row.x + layout.gapXS() * 0.5, row.y + layout.gapXS() * 0.5, row.w - layout.gapXS(),
                       row.h - layout.gapXS(), Color{0.22, 0.24, 0.31});
        double fs = layout.fontSmall();
        drawText(renderer, row.x + layout.wPct(8), row.y + (row.h - 7 * fs) * 0.5, fs, dd.items[i].label,
                 Color{hov ? 1.0 : 0.88, hov ? 0.93 : 0.86, 0.90});
    }
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------

bool MenuBar::handleMouseButton(Editor& editor, int button, int action, double mx, double my,
                                const LayoutMetrics& layout, OpenMenu& openMenu) const {
    if (action != GLFW_PRESS || button != GLFW_MOUSE_BUTTON_LEFT) return false;
    const double uiY = layout.winH - my;
    // Click in the bar: toggle the menu under the cursor (or close when none).
    if (my < layout.topBarH()) {
        OpenMenu hit = OpenMenu::None;
        for (auto& t : tabs(layout))
            if (t.rect.contains(mx, uiY)) hit = t.menu;
        openMenu = (hit != OpenMenu::None && openMenu != hit) ? hit : OpenMenu::None;
        return true;
    }
    if (openMenu == OpenMenu::None) return false;
    auto dd = dropdown(layout, openMenu, editor.isSimRunning());
    if (dd.bounds.contains(mx, uiY)) {
        for (size_t i = 0; i < dd.rows.size(); ++i) {
            if (!dd.rows[i].contains(mx, uiY)) continue;
            if (dd.items[i].isSeparator()) return true;  // keep the menu open
            if (dd.items[i].action) dd.items[i].action(editor);
            openMenu = OpenMenu::None;
            return true;
        }
    }
    // Outside the dropdown: close it. A click just below the bar is swallowed;
    // anything else falls through (e.g. to the canvas).
    openMenu = OpenMenu::None;
    return my < layout.topBarH() + 5;
}

}  // namespace mech
