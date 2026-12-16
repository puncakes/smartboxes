#pragma once
#include "editor/ui/ui_types.h"
#include <string>
#include <vector>
#include <unordered_map>

namespace mech {

struct CatalogEntry;

struct LibraryItem {
    std::string id;
    std::string label;
    std::string description;
    std::string category;
    Tool tool;
    std::string shortcut;
    bool isAction = false;
    const CatalogEntry* entry = nullptr;  // a catalog part (robot/part_catalog.h): a taller row with a thumbnail
    std::string picture{};  // a scenery picture (render/sprite.h findScenery): a taller row with a thumbnail
};

// Icon colour for a library item id (also used for rows in the properties list).
inline Color libraryItemColor(const std::string& id) {
    if (id == "box") return Color{0.45, 0.7, 0.88};
    if (id == "circle") return Color{0.88, 0.58, 0.42};
    if (id == "capsule") return Color{0.55, 0.8, 0.6};
    if (id == "polygon") return Color{0.75, 0.55, 0.9};
    if (id == "joint") return Color{0.88, 0.82, 0.22};
    if (id == "piston") return Color{0.4, 0.85, 1.0};
    if (id == "wheel") return Color{0.85, 0.85, 0.4};
    if (id == "thruster") return Color{0.88, 0.35, 0.16};
    if (id == "jump_pad") return Color{1.0, 0.75, 0.2};
    if (id == "select") return Color{0.58, 0.82, 0.52};
    if (id == "contact_sensor") return Color{0.9, 0.7, 0.3};
    if (id == "ray_sensor") return Color{0.3, 0.85, 0.95};
    if (id == "scanner") return Color{0.7, 0.5, 1.0};
    // Level Library (terrain edit mode): the colours the elements are drawn in.
    if (id == "level_select") return Color{0.58, 0.82, 0.52};
    if (id == "surface") return Color{0.3, 0.85, 0.95};
    if (id == "obstacle") return Color{0.7, 0.75, 0.85};
    if (id == "finish") return Color{0.95, 0.95, 0.98};
    if (id == "zone_goal") return Color{0.35, 0.85, 0.45};
    if (id == "zone_hazard") return Color{0.9, 0.3, 0.25};
    if (id == "zone_checkpoint") return Color{0.4, 0.65, 0.95};
    if (id == "zone_switch") return Color{1.0, 0.6, 0.15};
    if (id == "item") return Color{1.0, 0.85, 0.25};
    if (id.rfind("enemy_", 0) == 0) return Color{0.85, 0.3, 0.35};
    if (id == "crate") return Color{0.72, 0.52, 0.3};
    if (id == "platform") return Color{0.6, 0.62, 0.68};
    if (id == "door") return Color{0.6, 0.4, 0.25};
    if (id.rfind("spawner_", 0) == 0) return Color{0.95, 0.5, 0.75};
    if (id.rfind("event_", 0) == 0) return Color{0.72, 0.5, 1.0};
    if (id == "story_exit") return Color{0.35, 0.85, 0.95};
    if (id == "story_spot") return Color{0.95, 0.85, 0.40};
    if (id == "npc") return Color{0.35, 0.75, 0.95};
    return Color{0.6, 0.65, 0.75};
}

struct LibraryCategory {
    std::string name;
    bool advanced = false;  // plain building blocks without art: listed only with the Advanced toggle on
    std::vector<LibraryItem> items;
};

class LibraryLayout {
public:
    struct CategoryLayout {
        std::string name;
        UIRect headerRect;
        bool collapsed = false;
        bool headerVisible = false;
        std::vector<const LibraryItem*> items;  // filtered visible
        std::vector<UIRect> rowRects;
        std::vector<bool> rowVisible;
    };

    struct Layout {
        UIRect searchField;
        UIRect clearButton;
        bool hasClear = false;
        double panelX = 0, panelW = 0, panelY0 = 0, panelH = 0;
        double contentTopY = 0;
        double contentBottomY = 0;
        double visibleH = 0;
        double totalH = 0;
        double maxScroll = 0;
        double scroll = 0;  // clamped
        std::vector<CategoryLayout> categories;
        bool hasScrollbar = false;
        UIRect scrollbarThumb;
        double finalY = 0;
        double pyTop = 0;
    };

    static Layout build(const LayoutMetrics& lm, const std::vector<LibraryCategory>& categories,
                        const std::unordered_map<std::string, bool>& collapsedMap, const std::string& searchQuery,
                        double scrollOffset);

    // Height of an item's row: catalog parts get room for a thumbnail and a third line.
    static double rowH(const LayoutMetrics& lm, const LibraryItem& it) { return it.entry || !it.picture.empty() ? lm.hPct(42) : lm.itemH(); }
    static UIRect searchFieldRect(const LayoutMetrics& lm);
    static UIRect clearButtonRect(const LayoutMetrics& lm, const UIRect& field);
    // The Parts Library's "Advanced" checkbox, right of the "Search:" label.
    static UIRect advancedToggleRect(const LayoutMetrics& lm);
    static double contentHeight(const LayoutMetrics& lm, const std::vector<LibraryCategory>& categories,
                                const std::unordered_map<std::string, bool>& collapsedMap,
                                const std::string& searchQuery);

private:
    static std::string lower(const std::string& s);
    static bool matchesSearch(const LibraryItem& it, const std::string& qLower);
};

}  // namespace mech
