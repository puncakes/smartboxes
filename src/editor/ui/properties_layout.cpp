// Right-panel content (Robot / Train / Terrain tabs, or the test panel): builds the layout with
// props::Builder (properties_builder.h and the properties_*_tab.cpp files) and clips it to the panel.
#include "editor/ui/properties_builder.h"

namespace mech {

using props::Builder;
using Layout = PropertiesLayout::Layout;

PropertiesLayout::Layout PropertiesLayout::build(const LayoutMetrics& lm, Editor& editor, RightTab tab, double scroll,
                                                 const std::map<std::string, bool>& collapsed) {
    Layout out = buildUnclipped(lm, editor, tab, scroll, collapsed);
    out.contentH = std::max(0.0, out.startY - out.curY + lm.gapL());
    // Keep only what lies inside the clip rect (like RenderPanelLayout).
    const UIRect& c = out.clip;
    const double cTop = c.y + c.h;
    auto inRect = [&](const UIRect& r) { return r.y >= c.y && r.y + r.h <= cTop; };
    auto inY = [&](double y, double h) { return y >= c.y && y + h <= cTop; };
    auto erase = [](auto& v, auto pred) { v.erase(std::remove_if(v.begin(), v.end(), pred), v.end()); };
    erase(out.fields, [&](const Field& f) { return !inRect(f.rect); });
    erase(out.buttons, [&](const Button& b) { return !inRect(b.rect); });
    out.allRows = out.rows;
    erase(out.rows, [&](const ListRow& r) { return !inRect(r.rect); });
    erase(out.headers, [&](const Header& h) { return !inRect(h.bgRect); });
    erase(out.statics,
          [&](const StaticText& t) { return !inY(t.y, 7.0 * (t.fontScale != 0 ? t.fontScale : lm.fontBody())); });
    erase(out.lines, [&](const Line& l) { return !inY(std::min(l.y0, l.y1), std::fabs(l.y1 - l.y0)); });
    return out;
}

PropertiesLayout::Layout PropertiesLayout::buildUnclipped(const LayoutMetrics& lm, Editor& editor, RightTab tab,
                                                          double scroll, const std::map<std::string, bool>& collapsed) {
    Builder b(lm, editor, scroll, collapsed);
    if (editor.isTestDriving()) {
        b.testPanel();
        b.out.curY = b.curY;
        return std::move(b.out);
    }  // any tab
    switch (tab) {
        case RightTab::Train: b.trainTab(); break;
        case RightTab::Terrain: b.terrainTab(); break;
        case RightTab::Designer: b.designerPage(); break;
        default: b.robotTab(); break;
    }
    b.out.curY = b.curY;
    return std::move(b.out);
}

}  // namespace mech
