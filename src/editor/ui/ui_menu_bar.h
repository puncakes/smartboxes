#pragma once
#include "editor/ui/ui_types.h"
#include <vector>
#include <string>

namespace mech {
class Renderer;
class Editor; // forward

class MenuBar {
public:
    MenuBar() = default;

    void render(Renderer& renderer, const LayoutMetrics& layout, OpenMenu openMenu);
    // dropdown render after other UI so it overlays
    void renderDropdown(Renderer& renderer, const LayoutMetrics& layout, OpenMenu openMenu, bool simRunning);

    // Handles clicks in top bar and dropdown; returns true if consumed, updates openMenu reference
    // If dropdown item is chosen, it executes action via Editor and closes
    bool handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout, OpenMenu& openMenu);

    // Helpers exposed for hit testing
    UIRect fileRect(const LayoutMetrics& l) const;
    UIRect editRect(const LayoutMetrics& l) const;
    UIRect simRect(const LayoutMetrics& l) const;
    UIRect viewRect(const LayoutMetrics& l) const;
    UIRect dropdownRect(OpenMenu menu, const LayoutMetrics& l, int nItems) const;

private:
    std::vector<std::string> itemsForMenu(OpenMenu menu, bool simRunning) const;
    void dispatch(Editor& editor, OpenMenu menu, int idx);
};

} // namespace mech
