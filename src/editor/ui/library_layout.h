#pragma once
#include "editor/ui/ui_types.h"
#include <string>
#include <vector>
#include <unordered_map>

namespace mech {

struct LibraryItem {
    std::string id;
    std::string label;
    std::string description;
    std::string category;
    Tool tool;
    std::string shortcut;
    bool isAction = false;
};

struct LibraryCategory {
    std::string name;
    std::vector<LibraryItem> items;
};

class LibraryLayout {
public:
    struct CategoryLayout {
        std::string name;
        UIRect headerRect;
        bool collapsed = false;
        bool headerVisible = false;
        std::vector<const LibraryItem*> items; // filtered visible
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
        double scroll = 0; // clamped
        std::vector<CategoryLayout> categories;
        bool hasScrollbar = false;
        UIRect scrollbarThumb;
        double finalY = 0;
        double pyTop = 0;
    };

    static Layout build(const LayoutMetrics& lm,
                        const std::vector<LibraryCategory>& categories,
                        const std::unordered_map<std::string,bool>& collapsedMap,
                        const std::string& searchQuery,
                        double scrollOffset);

    static UIRect searchFieldRect(const LayoutMetrics& lm);
    static UIRect clearButtonRect(const LayoutMetrics& lm, const UIRect& field);
    static double contentHeight(const LayoutMetrics& lm,
                                const std::vector<LibraryCategory>& categories,
                                const std::unordered_map<std::string,bool>& collapsedMap,
                                const std::string& searchQuery);

private:
    static std::string lower(const std::string& s);
    static bool matchesSearch(const LibraryItem& it, const std::string& qLower);
};

} // namespace mech
