#pragma once
#include "editor/ui/ui_types.h"
#include <functional>
#include <string>
#include <vector>

namespace mech {
class Renderer;
class Editor;

// Top menu bar: menu definitions (label + action per item), geometry, drawing and clicks.
class MenuBar {
public:
    // A dropdown entry. An empty label is a separator (drawn as a line, not clickable);
    // an item without an action closes the menu and does nothing.
    struct Item {
        std::string label;
        std::function<void(Editor&)> action;
        bool isSeparator() const { return label.empty(); }
    };
    static std::vector<Item> items(OpenMenu menu, bool simRunning);

    void render(Renderer& renderer, const LayoutMetrics& lm, OpenMenu openMenu) const;
    void renderDropdown(Renderer& renderer, const LayoutMetrics& lm, OpenMenu openMenu, bool simRunning) const;
    // Opens/closes menus and runs the clicked item. True when the click was consumed.
    bool handleMouseButton(Editor& editor, int button, int action, double mx, double my, const LayoutMetrics& lm,
                           OpenMenu& openMenu) const;

private:
    struct Tab {
        OpenMenu menu;
        std::string label;
        UIRect rect;
    };
    struct Dropdown {
        UIRect bounds;
        std::vector<Item> items;
        std::vector<UIRect> rows;  // one per item (separators are shorter)
    };
    std::vector<Tab> tabs(const LayoutMetrics& lm) const;
    Dropdown dropdown(const LayoutMetrics& lm, OpenMenu menu, bool simRunning) const;
};

}  // namespace mech
