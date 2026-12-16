#pragma once
#include "editor/ui/ui_widgets.h"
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
    bool handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                           const LayoutMetrics& layout, RightTab tab);
    bool handleScroll(double yoff, const LayoutMetrics& layout, Editor& editor, RightTab tab);
    // Clipped layout at the tab's current scroll (also used for field focus / Tab cycling).
    PropertiesLayout::Layout layout(const LayoutMetrics& lm, Editor& editor, RightTab tab);

    // Selecting in a list (the structure tree). A press on a row starts a gesture that is applied
    // on release, so the page does not change under the mouse while it is dragged over rows:
    // click = that row; Ctrl+click = toggle a part; Shift+click = the parts from the last clicked
    // row to this one; a drag = the parts of the rows passed over (Ctrl: added to the selection).
    bool rowGestureActive() const { return _gesture.active; }
    void dragRows(Editor& editor, double mx, double my, const LayoutMetrics& lm, RightTab tab);
    void endRowGesture(Editor& editor);

private:
    struct RowKey {
        SelType type = SelType::None;
        int id = -1;
        bool is(const PropertiesLayout::ListRow& r) const { return r.type == type && r.id == id; }
    };
    struct RowGesture {
        bool active = false;
        RowKey press, from, cur;  // from = where the range starts (the anchor with Shift, else the press)
        bool ctrl = false, shift = false, moved = false;
        std::vector<int> base;  // parts selected at the press (kept with Ctrl)
        std::vector<PropertiesLayout::ListRow> order;  // every row at the press, in list order
    };
    struct Pick {  // what the gesture selects if released now
        bool single = true;  // the row `row` itself (any item kind)
        RowKey row;
        std::vector<int> parts;  // else these parts (none = nothing)
    };
    Pick pendingPick() const;
    RowGesture _gesture;
    RowKey _anchor;  // the last row clicked without Shift

    // Scroll per tab (Robot, Train, Terrain), then per page of the level designer: each of its
    // modes has one, and another while a single element's card is shown.
    static constexpr int kScrollSlots = 19;
    double _scroll[kScrollSlots] = {};
    std::map<std::string, bool> _collapsed;  // section id -> collapsed
    ui::TooltipTimer _tip;  // field/button under the mouse
    static int tabIndex(const Editor& editor, RightTab t);
};

}  // namespace mech
