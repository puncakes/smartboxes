#include "editor/ui/ui_library_panel.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "editor/ui/ui_help.h"
#include "render/renderer.h"
#include "render/robot_painter.h"
#include "render/sprite.h"
#include "robot/part_catalog.h"
#include "editor/editor.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <initializer_list>

namespace mech {

LibraryPanel::LibraryPanel() {
    buildDefaultCategories();
    buildLevelCategories();
}

// The Level Library: everything a terrain can hold. An item's id is what TerrainEditor::armPlace
// takes ("level_select" = no placing tool).
void LibraryPanel::setLevelPalette(int mode, bool events) {
    if (mode == _levelPalette && events == _levelEvents) return;
    if (mode != _levelPalette && _levelMode) _scrollOffset = 0.0;
    _levelPalette = mode;
    _levelEvents = events;
    buildLevelCategories();
}

void LibraryPanel::buildLevelCategories() {
    _levelCategories.clear();
    struct Row {
        const char* id;
        const char* label;
        const char* description;
    };
    const auto cat = [&](const char* name, std::initializer_list<Row> items) {
        LibraryCategory c;
        c.name = name;
        for (const Row& it : items)
            c.items.push_back(LibraryItem{it.id, it.label, it.description, name, Tool::Select, ""});
        _collapsed[c.name] = false;
        _levelCategories.push_back(std::move(c));
    };
    // Descriptions are one short line: the panel is narrow. Each mode of the designer lists only
    // what it places (TerrainEditor::modeOfPlace says which mode an id belongs to).
    using Mode = TerrainEditor::Mode;
    const Mode mode = (Mode)_levelPalette;
    cat("Select", {{"level_select", "Select / Move", "Drag, resize, turn"}});  // ("Tools" is a parts category)
    if (mode == Mode::Ground)
        cat("Ground", {{"surface", "Surface", "Click point by point"},
                       {"obstacle", "Obstacle", "Solid box"},
                       {"finish", "Finish Line", "End of a plain course"}});
    if (mode == Mode::Gameplay) {
        cat("Zones", {{"zone_goal", "Goal Zone", "Reach it / stay in it"},
                      {"zone_hazard", "Hazard Zone", "Touch it and lose"},
                      {"zone_checkpoint", "Checkpoint", "Recover returns here"},
                      {"zone_switch", "Switch Zone", "Opens its doors"}});
        cat("Pickups", {{"item", "Collectible", "Picked up on touch"}});
        cat("Enemies", {{"enemy_target", "Target", "Harmless, to shoot"},
                        {"enemy_turret", "Turret", "Shoots what it sees"},
                        {"enemy_drone", "Drone", "A turret that patrols"}});
        cat("Objects", {{"crate", "Crate", "Push, deliver, protect"},
                        {"platform", "Moving Platform", "Goes there and back"},
                        {"door", "Door", "Opened by a switch"}});
        // Spawners run themselves: all a training course needs for things that pop up at random.
        cat("Spawners", {{"spawner_target", "Target Spawner", "Targets pop up at random"},
                         {"spawner_turret", "Turret Spawner", "Turrets appear on the ground"},
                         {"spawner_drone", "Drone Spawner", "Drones fly in"},
                         {"spawner_item", "Pickup Spawner", "Collectibles appear"}});
    }
    // Scenery: every picture of gfx/scenery, grouped by the part of its name before the first
    // underscore ("town_house_small" = Town > House small). No code lists them: a new file shows up.
    if (mode == Mode::Scenery) {
        std::vector<std::string> order;
        std::unordered_map<std::string, LibraryCategory> groups;
        for (const std::string& art : sceneryNames()) {
            const size_t us = art.find('_');
            std::string group = us == std::string::npos ? std::string("other") : art.substr(0, us);
            std::string label = us == std::string::npos ? art : art.substr(us + 1);
            for (char& ch : label)
                if (ch == '_') ch = ' ';
            group[0] = (char)std::toupper((unsigned char)group[0]);
            if (!label.empty()) label[0] = (char)std::toupper((unsigned char)label[0]);
            double w = 1.0, hgt = 1.0;
            scenerySize(art, w, hgt);
            char size[48];
            std::snprintf(size, sizeof size, "%.1f x %.1f m", w, hgt);
            if (!groups.count(group)) {
                order.push_back(group);
                groups[group].name = group;
            }
            LibraryItem it{"scene_" + art, label, size, group, Tool::Select, ""};
            it.picture = art;
            groups[group].items.push_back(it);
        }
        for (const std::string& g : order) {
            if (!_collapsed.count(g)) _collapsed[g] = false;
            _levelCategories.push_back(std::move(groups[g]));
        }
    }
    // Scripting is for levels only (TerrainEditor::offersEvents): a course never lists it.
    if (mode == Mode::Story && _levelEvents) {
        cat("Actors", {{"npc", "Story Actor", "Shown only: walks, talks"}});
        cat("Events", {{"event_timer", "Timer", "After a time, do things"},
                       {"event_zone", "Trigger Zone", "When the robot enters"},
                       {"event_chain", "When...", "Enemy, item, objective, event"},
                       {"event_use", "When used...", "The player uses an actor"}});
        cat("Places", {{"story_exit", "Door / Exit", "Leads to a place or a level"},
                       {"story_spot", "Interact Spot", "A spot the player can use"}});
    }
}

void LibraryPanel::buildDefaultCategories() {
    _categories.clear();
    _collapsed.clear();
    LibraryCategory bodies;
    bodies.name = "Bodies";
    bodies.items.push_back(LibraryItem{"box", "Box", "Rectangular rigid body", "Bodies", Tool::AddBox, "B"});
    bodies.items.push_back(LibraryItem{"circle", "Circle", "Round rigid body", "Bodies", Tool::AddCircle, "C"});
    bodies.items.push_back(
        LibraryItem{"capsule", "Capsule", "Rounded rod (limbs, feet)", "Bodies", Tool::AddCapsule, ""});
    bodies.items.push_back(
        LibraryItem{"polygon", "Polygon", "Convex polygon, drag its corners", "Bodies", Tool::AddPolygon, ""});
    LibraryCategory joints;
    joints.name = "Joints";
    joints.items.push_back(LibraryItem{"joint", "Hinge Joint", "Connect two bodies", "Joints", Tool::AddJoint, "J"});
    joints.items.push_back(
        LibraryItem{"piston", "Piston", "Linear actuator: B slides on an axis", "Joints", Tool::AddPiston, ""});
    joints.items.push_back(
        LibraryItem{"wheel", "Wheel", "Motorized wheel with suspension", "Joints", Tool::AddWheel, ""});
    LibraryCategory actuators;
    actuators.name = "Actuators";
    actuators.items.push_back(
        LibraryItem{"thruster", "Thruster", "Directional force emitter", "Actuators", Tool::AddThruster, "T"});
    actuators.items.push_back(
        LibraryItem{"jump_pad", "Jump Pad", "Impulse kick with a cooldown", "Actuators", Tool::AddJumpPad, ""});
    actuators.items.push_back(
        LibraryItem{"gun", "Gun", "Shoots enemies in its line of fire", "Actuators", Tool::AddGun, ""});
    LibraryCategory tools;
    tools.name = "Tools";
    tools.items.push_back(LibraryItem{"select", "Select / Move", "Click & drag to select", "Tools", Tool::Select, "V"});
    LibraryCategory sensors;
    sensors.name = "Sensors";
    sensors.items.push_back(
        LibraryItem{"contact_sensor", "Contact Sensor", "Circle contact sensor", "Sensors", Tool::AddSensor, "X"});
    sensors.items.push_back(
        LibraryItem{"ray_sensor", "Ray Sensor", "Ray-cast terrain vision", "Sensors", Tool::AddRaySensor, "Y"});
    sensors.items.push_back(
        LibraryItem{"scanner", "Terrain Scanner", "Ground heights ahead", "Sensors", Tool::AddScanner, ""});
    bodies.advanced = joints.advanced = actuators.advanced = sensors.advanced = true;
    _categories.push_back(std::move(bodies));
    _categories.push_back(std::move(joints));
    _categories.push_back(std::move(actuators));
    _categories.push_back(std::move(tools));
    _categories.push_back(std::move(sensors));
    // The part catalog (parts/*.json): one category per catCategory, in catalog order.
    for (const CatalogEntry& e : partCatalog()) {
        if (!e.problem.empty()) continue;
        if (_categories.empty() || _categories.back().name != e.category) {
            LibraryCategory c;
            c.name = e.category;
            _categories.push_back(std::move(c));
        }
        LibraryItem it{e.id, e.label, e.about, e.category, Tool::PlacePreset, ""};
        it.entry = &e;
        _categories.back().items.push_back(std::move(it));
    }
    for (auto& c : _categories) _collapsed[c.name] = false;
    _basicCategories.clear();
    for (const auto& c : _categories)
        if (!c.advanced) _basicCategories.push_back(c);
}

std::string LibraryPanel::lower(const std::string& s) const {
    std::string out = s;
    for (auto& ch : out) ch = std::tolower((unsigned char)ch);
    return out;
}
bool LibraryPanel::matchesSearch(const LibraryItem& it, const std::string& qLower) const {
    if (qLower.empty()) return true;
    std::string lbl = lower(it.label);
    std::string desc = lower(it.description);
    std::string cat = lower(it.category);
    std::string id = lower(it.id);
    return lbl.find(qLower) != std::string::npos || desc.find(qLower) != std::string::npos ||
           cat.find(qLower) != std::string::npos || id.find(qLower) != std::string::npos;
}

UIRect LibraryPanel::searchFieldRect(const LayoutMetrics& layout) const {
    return LibraryLayout::searchFieldRect(layout);
}

double LibraryPanel::contentHeight(const LayoutMetrics& layout) const {
    return LibraryLayout::contentHeight(layout, cats(), _collapsed, _searchQuery);
}

void LibraryPanel::render(Renderer& renderer, const LayoutMetrics& layout, Tool currentTool, bool isSimRunning,
                          const std::string& activePreset, bool levelMode, const std::string& placing) {
    if (levelMode != _levelMode) _scrollOffset = 0.0;
    _levelMode = levelMode;
    double px = layout.leftPanelX0();
    double pw = layout.leftPanelW();
    double pyTop = layout.topBarY0();
    double panelY0 = layout.statusH();
    double panelH = layout.winH - layout.topBarH() - layout.statusH();

    drawUIRect(renderer, px, panelY0, pw, panelH, Theme::PanelBg);
    drawUIRectOutline(renderer, px, panelY0, pw, panelH, Theme::PanelBorder);

    double curY = pyTop - layout.gapL() - layout.gapS();
    drawText(renderer, px + layout.wPct(10), curY, layout.fontTitle(),
             _levelMode ? TerrainEditor::modeLabel((TerrainEditor::Mode)_levelPalette) : "Parts Library",
             Theme::TitleText);
    curY -= layout.gapXS();
    drawUILine(renderer, px + layout.wPct(8), curY, px + pw - layout.wPct(8), curY, Color{0.22, 0.23, 0.27});
    curY -= layout.gapM();
    drawText(renderer, px + layout.wPct(8), curY, layout.fontSmall(), "Search:", Color{0.68, 0.70, 0.74});
    std::string tipId;
    if (!_levelMode && advanced) {
        const UIRect r = LibraryLayout::advancedToggleRect(layout);
        if (ui::drawCheckbox(renderer, r, "Advanced", *advanced, layout.uiScale, layout.winH)) tipId = "libAdvanced";
    }
    curY -= layout.gapM() + layout.gapS();

    // Use single source layout for everything below
    auto lyt = LibraryLayout::build(layout, cats(), _collapsed, _searchQuery, _scrollOffset);
    // update clamped scroll
    _scrollOffset = lyt.scroll;

    UIRect field = lyt.searchField;
    {
        ui::drawTextField(renderer, field, _searchQuery, _search.active ? &_search : nullptr, layout.winH,
                          layout.uiScale, _levelMode ? "Filter elements..." : "Filter parts...");
        if (!_searchQuery.empty()) {
            UIRect clearBtn = lyt.clearButton;
            drawText(renderer, clearBtn.x + layout.wPct(2), clearBtn.y + layout.hPct(2), layout.fontSmall(), "x",
                     Color{0.6, 0.6, 0.65});
        }
    }

    // Draw categories/rows from layout
    for (auto& cat : lyt.categories) {
        if (cat.headerVisible) {
            const auto [mx, uiY] = ui::mousePos(renderer, layout.winH);
            bool hov =
                cat.headerRect.contains(mx, uiY) && mx < px + pw && uiY < lyt.contentTopY && uiY > lyt.contentBottomY;
            if (hov)
                drawUIRect(renderer, cat.headerRect, Color{0.205, 0.215, 0.28});
            else
                drawUIRect(renderer, cat.headerRect, Color{0.185, 0.195, 0.255});
            std::string arrow = cat.collapsed ? ">" : "v";
            drawText(renderer, cat.headerRect.x + layout.wPct(4),
                     cat.headerRect.y + (cat.headerRect.h - 7 * layout.fontSmall()) * 0.5, layout.fontSmall(), arrow,
                     Color{0.68, 0.70, 0.74});
            drawText(renderer, cat.headerRect.x + layout.wPct(14),
                     cat.headerRect.y + (cat.headerRect.h - 7 * layout.fontSmall()) * 0.5, layout.fontSmall(),
                     cat.name + " (" + std::to_string(cat.items.size()) + ")", Color{0.88, 0.90, 0.96});
            drawUILine(renderer, cat.headerRect.x, cat.headerRect.y, cat.headerRect.x + cat.headerRect.w,
                       cat.headerRect.y, Theme::SubBorder, 0.8);
        }
        if (cat.collapsed) continue;
        for (size_t i = 0; i < cat.items.size(); ++i) {
            const LibraryItem& it = *cat.items[i];
            UIRect row = cat.rowRects[i];
            bool rowVisible = cat.rowVisible[i];
            if (!rowVisible) continue;
            const auto [mx, uiY] = ui::mousePos(renderer, layout.winH);
            bool hover = row.contains(mx, uiY) && mx < px + pw && uiY < lyt.contentTopY && uiY > lyt.contentBottomY;
            bool isActive =
                (!isSimRunning && it.tool == currentTool && (it.tool != Tool::PlacePreset || it.id == activePreset));
            if (_levelMode) isActive = !isSimRunning && (it.id == "level_select" ? placing.empty() : it.id == placing);
            if (isActive) {
                drawUIRect(renderer, row, Theme::BtnActive);
            } else if (hover) {
                drawUIRect(renderer, row, Theme::BtnHover);
            } else {
                drawUIRect(renderer, row, Theme::PanelBg2);
            }
            drawUIRectOutline(renderer, row, Theme::BtnBorder.withAlpha(0.9));
            // A catalog part the campaign has not handed out yet: dimmed, and it says what unlocks it.
            const std::string locked = it.entry && lockReason ? lockReason(it.entry->id) : std::string();
            // A catalog part shows what it looks like; everything else its colour.
            double textX = row.x + layout.wPct(18);
            if (it.entry) {
                const double box = row.h - layout.hPct(6);
                const UIRect thumb{row.x + layout.wPct(3), row.y + (row.h - box) * 0.5, box, box};
                drawUIRect(renderer, thumb, Color{0.10, 0.11, 0.14});
                RobotPainter::drawThumbnail(renderer, it.entry->fragment, it.entry->hostId, thumb.x + box * 0.5,
                                            thumb.y + box * 0.5, box - layout.hPct(6));
                textX = thumb.x + box + layout.wPct(5);
            } else if (!it.picture.empty()) {
                // A scenery picture: itself, fitted into the box.
                const double box = row.h - layout.hPct(6);
                const UIRect thumb{row.x + layout.wPct(3), row.y + (row.h - box) * 0.5, box, box};
                drawUIRect(renderer, thumb, Color{0.10, 0.11, 0.14});
                if (const Sprite* sp = findScenery(it.picture); sp && sp->w > 0 && sp->h > 0) {
                    const double k = (box - layout.hPct(4)) / std::max(sp->w, sp->h), w = sp->w * k, h = sp->h * k;
                    const double x0 = thumb.x + (box - w) * 0.5, y0 = thumb.y + (box - h) * 0.5;
                    glEnable(GL_TEXTURE_2D);
                    glBindTexture(GL_TEXTURE_2D, sp->tex);
                    glColor4d(1.0, 1.0, 1.0, 1.0);
                    glBegin(GL_QUADS);
                    glTexCoord2d(0.0, 1.0), glVertex2d(x0, y0);
                    glTexCoord2d(1.0, 1.0), glVertex2d(x0 + w, y0);
                    glTexCoord2d(1.0, 0.0), glVertex2d(x0 + w, y0 + h);
                    glTexCoord2d(0.0, 0.0), glVertex2d(x0, y0 + h);
                    glEnd();
                    glBindTexture(GL_TEXTURE_2D, 0);
                    glDisable(GL_TEXTURE_2D);
                }
                textX = thumb.x + box + layout.wPct(5);
            } else {
                drawUIRect(renderer, row.x + layout.wPct(4), row.y + (row.h - layout.hPct(10)) * 0.5, layout.wPct(9),
                           layout.hPct(9), libraryItemColor(it.id));
            }
            // Text is truncated to the row so it never spills into the canvas.
            double scW = 0;
            if (!it.shortcut.empty()) {
                std::string sc = "[" + it.shortcut + "]";
                double fs = layout.fontTiny();
                scW = measureText(sc, fs) + layout.wPct(6);
                drawText(renderer, row.x + row.w - scW + layout.wPct(2),
                         row.y + (row.h - 7 * fs) * 0.5 + layout.hPct(1), fs, sc, Color{0.58, 0.60, 0.66});
            }
            drawText(renderer, textX, row.y + row.h - 7 * layout.fontSmall() - layout.hPct(2), layout.fontSmall(),
                     ui::fitText(it.label, layout.fontSmall(), row.x + row.w - scW - textX - layout.wPct(2)),
                     locked.empty() ? Color{0.92, 0.93, 0.96} : Color{0.55, 0.56, 0.60});
            const double tinyH = 7 * layout.fontTiny();
            // Catalog rows have a third line: what the part adds to the robot's cost.
            const double aboutY = it.entry || !it.picture.empty() ? row.y + (row.h - tinyH) * 0.5 - layout.hPct(1)
                                                                  : row.y + layout.gapXS();
            drawText(renderer, textX, aboutY, layout.fontTiny(),
                     ui::fitText(locked.empty() ? it.description : locked[0] == '$' ? "Locked: sold at" : "Locked: first win",
                                 layout.fontTiny(), row.x + row.w - textX - layout.wPct(4)),
                     Color{0.53, 0.55, 0.60});
            if (it.entry)
                drawText(renderer, textX, row.y + layout.gapXS(), layout.fontTiny(),
                         locked.empty() ? "Cost " + std::to_string((int)it.entry->cost)
                                        : ui::fitText(locked[0] == '$' ? locked.substr(1) : locked, layout.fontTiny(),
                                                      row.x + row.w - textX - layout.wPct(4)),
                         locked.empty() ? Color{0.86, 0.74, 0.38} : Color{0.90, 0.55, 0.40});
            if (!locked.empty()) drawUIRect(renderer, row, Color{0.05, 0.06, 0.08, 0.45});
        }
    }

    if (lyt.contentTopY - lyt.finalY < lyt.visibleH) {
        drawText(renderer, px + layout.wPct(8), panelY0 + layout.gapS(), layout.fontTiny(),
                 !_levelMode                      ? "Click to select tool"
                 : _levelCategories.size() > 1  ? "Click, then click the terrain"
                 : _levelPalette == (int)TerrainEditor::Mode::Story ? "Scripting is for levels (Settings)"
                 : _levelPalette == (int)TerrainEditor::Mode::Scenery ? "No pictures in gfx/scenery"
                                                                    : "Nothing to place in this mode",
                 Color{0.44, 0.45, 0.51});
    }
    if (lyt.hasScrollbar) {
        drawUIRect(renderer, lyt.scrollbarThumb, Color{0.32, 0.33, 0.38});
    }
    const double now = glfwGetTime();
    _tip.update(tipId, now);
    if (_tip.ready(now))
        if (const char* help = renderWidgetHelp(tipId)) {
            const auto [mx, uiY] = ui::mousePos(renderer, layout.winH);
            ui::drawTooltip(renderer, mx, uiY, layout.winW, layout.winH, help, layout.fontSmall(), layout.uiScale);
        }
}

bool LibraryPanel::handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                                     const LayoutMetrics& layout) {
    (void)mods;
    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return false;
    double px = layout.leftPanelX0();
    double pw = layout.leftPanelW();
    if (mx < px || mx > px + pw) return false;
    double uiY = layout.winH - my;
    double panelY0 = layout.statusH();
    double pyTop = layout.topBarY0();
    if (uiY < panelY0 || uiY > pyTop) return false;

    _levelMode = editor.terrainEditor().editMode();
    if (!_levelMode && advanced && LibraryLayout::advancedToggleRect(layout).contains(mx, uiY)) {
        editor.renderSettings().advancedParts = !editor.renderSettings().advancedParts;
        editor.markRenderSettingsChanged();
        _scrollOffset = 0.0;
        return true;
    }
    auto lyt = LibraryLayout::build(layout, cats(), _collapsed, _searchQuery, _scrollOffset);
    _scrollOffset = lyt.scroll;

    if (lyt.hasClear && lyt.clearButton.contains(mx, uiY)) {
        _searchQuery.clear();
        _search.end();
        _scrollOffset = 0;
        return true;
    }
    if (lyt.searchField.contains(mx, uiY)) {
        bool wasActive = _search.active;
        if (!wasActive) {
            editor.ui().applyEditBuffer();  // only one field edits at a time
            _search.begin(_searchQuery, TextFilter::Any, false);
        }
        _search.mouseDown(lyt.searchField, mx, layout.fontSmall(), wasActive && (mods & GLFW_MOD_SHIFT));
        return true;
    }
    _search.end();

    for (auto& cat : lyt.categories) {
        if (cat.headerVisible && cat.headerRect.contains(mx, uiY)) {
            bool isSearching = !_searchQuery.empty();
            if (!isSearching) {
                _collapsed[cat.name] = !cat.collapsed;
            }
            return true;
        }
        if (cat.collapsed) continue;
        for (size_t i = 0; i < cat.items.size(); ++i) {
            if (!cat.rowVisible[i]) continue;
            UIRect row = cat.rowRects[i];
            if (row.contains(mx, uiY)) {
                const LibraryItem* itPtr = cat.items[i];
                if (_levelMode) {
                    editor.terrainEditor().armPlace(itPtr->id == "level_select" ? "" : itPtr->id);
                } else if (const std::string locked = itPtr->entry && lockReason ? lockReason(itPtr->entry->id) : "";
                           !locked.empty()) {
                    editor.showToast(locked[0] == '$'
                                         ? itPtr->label + " is locked: it is sold at " + locked.substr(1) + " for credits"
                                         : itPtr->label + " is locked: win '" + locked + "' in the campaign (File > Play Levels)");
                } else if (!itPtr->isAction) {
                    editor.tools().setTool(itPtr->tool);
                    if (itPtr->tool == Tool::PlacePreset) editor.tools().presetId = itPtr->id;
                }
                return true;
            }
        }
    }
    return true;
}

bool LibraryPanel::handleKey(int key, int scancode, int action, int mods, GLFWwindow* window) {
    (void)scancode;
    if (!_search.active) return false;
    if (action != GLFW_PRESS && action != GLFW_REPEAT) return false;
    switch (_search.handleKey(window, key, mods)) {
        case TextKeyResult::Commit:
        case TextKeyResult::TabNext:
        case TextKeyResult::TabPrev: _search.end(); break;
        case TextKeyResult::Cancel:  // Esc clears the filter
            _searchQuery.clear();
            _search.end();
            _scrollOffset = 0;
            break;
        case TextKeyResult::Changed:
            _searchQuery = _search.text;
            _scrollOffset = 0;
            break;
        default: break;
    }
    return true;
}
bool LibraryPanel::handleChar(unsigned int cp) {
    if (!_search.active) return false;
    if (_search.handleChar(cp)) {
        _searchQuery = _search.text;
        _scrollOffset = 0;
    }
    return true;
}
bool LibraryPanel::handleScroll(double xoff, double yoff, double mx, double my, const LayoutMetrics& layout) {
    (void)xoff;
    double px = layout.leftPanelX0();
    double pw = layout.leftPanelW();
    double panelY0 = layout.statusH();
    double pyTop = layout.topBarY0();
    double uiY = layout.winH - my;
    if (mx < px || mx > px + pw || uiY < panelY0 || uiY > pyTop) return false;
    auto lyt = LibraryLayout::build(layout, cats(), _collapsed, _searchQuery, _scrollOffset);
    _scrollOffset -= yoff * layout.gapXL();
    if (_scrollOffset < 0) _scrollOffset = 0;
    if (_scrollOffset > lyt.maxScroll) _scrollOffset = lyt.maxScroll;
    return true;
}

}  // namespace mech
