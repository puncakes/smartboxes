#pragma once
#include "editor/ui/ui_types.h"
#include "editor/ui/editor_menu.h"
#include <vector>
#include <string>

namespace mech {
class Renderer;
class Editor;

class MenuBar {
public:
    MenuBar() = default;

    void render(Renderer& renderer, const LayoutMetrics& layout, OpenMenu openMenu);
    void renderDropdown(Renderer& renderer, const LayoutMetrics& layout, OpenMenu openMenu, bool simRunning);

    bool handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout, OpenMenu& openMenu);

    // Helpers exposed for hit testing — now delegate to EditorMenu (single source)
    UIRect fileRect(const LayoutMetrics& l) const;
    UIRect editRect(const LayoutMetrics& l) const;
    UIRect simRect(const LayoutMetrics& l) const;
    UIRect viewRect(const LayoutMetrics& l) const;
    UIRect dropdownRect(OpenMenu menu, const LayoutMetrics& l, int nItems) const;

    const EditorMenu& menuSpec() const { return _menu; }

private:
    EditorMenu _menu;
    std::vector<std::string> itemsForMenu(OpenMenu menu, bool simRunning) const;
    void dispatch(Editor& editor, OpenMenu menu, int idx);
};

} // namespace mech
