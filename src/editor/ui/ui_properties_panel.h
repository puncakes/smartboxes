#pragma once
#include "editor/ui/ui_types.h"
#include "editor/ui/properties_layout.h"
#include <string>
#include <vector>

namespace mech {
class Renderer;
class Editor;
class RobotDesign;

// Robot / Train / Terrain tabs of the right panel (Render has its own panel).
class PropertiesPanel {
public:
    void render(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, RightTab tab);
    bool handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my,
                           const LayoutMetrics& layout, RightTab tab);
    bool handleScroll(double yoff, const LayoutMetrics& layout, Editor& editor, RightTab tab);
    // Clipped layout at the tab's current scroll (also used for field focus / Tab cycling).
    PropertiesLayout::Layout layout(const LayoutMetrics& lm, Editor& editor, RightTab tab);

private:
    double _scroll[3] = {0, 0, 0};              // per tab (Robot, Train, Terrain)
    std::map<std::string, bool> _collapsed;     // section id -> collapsed
    std::string _tipField;                      // field under the mouse (tooltip)
    double _tipStart = 0.0;                     // when the mouse arrived on it
    static int tabIndex(RightTab t) { return t == RightTab::Train ? 1 : t == RightTab::Terrain ? 2 : 0; }
};

} // namespace mech
