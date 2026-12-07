#pragma once
#include "editor/ui/ui_types.h"
#include <vector>
#include <string>

namespace mech {
class Editor;

class EditorMenu {
public:
    EditorMenu();

    struct MenuDef {
        OpenMenu id;
        std::string label;
        double widthPct; // e.g. 38 -> wPct(38)
    };

    const std::vector<MenuDef>& menus() const { return _menus; }

    // An item equal to kSeparator is drawn as a divider line and is not clickable.
    static constexpr const char* kSeparator = "-";
    static bool isSeparator(const std::string& item) { return item == kSeparator; }

    std::vector<std::string> itemsForMenu(OpenMenu menu, bool simRunning) const;
    void dispatch(Editor& editor, OpenMenu menu, int idx) const;

    struct BarLayout {
        struct Tab { OpenMenu menu; std::string label; UIRect rect; };
        std::vector<Tab> tabs;
        double textY;
    };
    BarLayout buildBar(const LayoutMetrics& lm) const;

    struct DropdownLayout {
        UIRect bounds;
        std::vector<UIRect> rows;
        std::vector<std::string> items;
        double rowH;
        double dropW;
    };
    DropdownLayout buildDropdown(const LayoutMetrics& lm, OpenMenu menu, bool simRunning) const;

    // Hit testing using the same geometry
    OpenMenu hitTestBar(const LayoutMetrics& lm, double mx, double uiY) const;
    // returns item index, kSeparatorHit on a separator, or -1 if not in dropdown
    static constexpr int kSeparatorHit = -2;
    int hitTestDropdown(const LayoutMetrics& lm, OpenMenu menu, bool simRunning, double mx, double uiY) const;

    // Single-rect helpers (backwards compat / for dropdownRect API)
    UIRect tabRect(const LayoutMetrics& lm, OpenMenu menu) const;
    UIRect dropdownRect(OpenMenu menu, const LayoutMetrics& lm, int nItems) const;

private:
    std::vector<MenuDef> _menus;
    const MenuDef* findDef(OpenMenu m) const;
    double dropdownWidth(const LayoutMetrics& lm) const;
    double rowHeight(const LayoutMetrics& lm) const;
    double separatorHeight(const LayoutMetrics& lm) const;
    double itemsHeight(const LayoutMetrics& lm, const std::vector<std::string>& items) const;
};

} // namespace mech
