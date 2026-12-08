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

// Icon colour for a library item id (also used for rows in the properties list).
inline void libraryItemColor(const std::string& id, double& r, double& g, double& b) {
    r = 0.6; g = 0.65; b = 0.75;
    if (id=="box")                 { r=0.45; g=0.7;  b=0.88; }
    else if (id=="circle")         { r=0.88; g=0.58; b=0.42; }
    else if (id=="capsule")        { r=0.55; g=0.8;  b=0.6;  }
    else if (id=="polygon")        { r=0.75; g=0.55; b=0.9;  }
    else if (id=="joint")          { r=0.88; g=0.82; b=0.22; }
    else if (id=="piston")         { r=0.4;  g=0.85; b=1.0;  }
    else if (id=="wheel")          { r=0.85; g=0.85; b=0.4;  }
    else if (id=="thruster")       { r=0.88; g=0.35; b=0.16; }
    else if (id=="jump_pad")       { r=1.0;  g=0.75; b=0.2;  }
    else if (id=="select")         { r=0.58; g=0.82; b=0.52; }
    else if (id=="contact_sensor") { r=0.9;  g=0.7;  b=0.3;  }
    else if (id=="ray_sensor")     { r=0.3;  g=0.85; b=0.95; }
    else if (id=="scanner")        { r=0.7;  g=0.5;  b=1.0;  }
    else if (id.rfind("preset_",0)==0) { r=0.95; g=0.5; b=0.7; }
}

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
