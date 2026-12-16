#include "editor/ui/ui_properties_panel.h"
#include "editor/ui/library_layout.h"
#include "editor/ui/ui_help.h"
#include "editor/commands/property_fields.h"
#include "editor/commands/actions.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h"
#include "robot/robot_design.h"
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>
#include <GLFW/glfw3.h>

namespace mech {

using ListRow = PropertiesLayout::ListRow;

int PropertiesPanel::tabIndex(const Editor& editor, RightTab t) {
    if (t == RightTab::Designer) {
        const TerrainEditor& te = editor.terrainEditor();
        return std::min(kScrollSlots - 1, 3 + (int)te.mode() * 2 + (te.selCount() == 1 ? 1 : 0));
    }
    return t == RightTab::Train ? 1 : t == RightTab::Terrain ? 2 : 0;
}

PropertiesLayout::Layout PropertiesPanel::layout(const LayoutMetrics& lm, Editor& editor, RightTab tab) {
    double& scroll = _scroll[tabIndex(editor, tab)];
    auto lyt = PropertiesLayout::build(lm, editor, tab, scroll, _collapsed);
    const double maxScroll = std::max(0.0, lyt.contentH - lyt.clip.h);
    if (scroll > maxScroll) {  // content shrank (collapse, resize, selection change)
        scroll = maxScroll;
        lyt = PropertiesLayout::build(lm, editor, tab, scroll, _collapsed);
    }
    return lyt;
}

bool PropertiesPanel::handleScroll(double yoff, const LayoutMetrics& lm, Editor& editor, RightTab tab) {
    double& scroll = _scroll[tabIndex(editor, tab)];
    scroll = std::max(0.0, scroll - yoff * lm.rowH() * 2.0);
    layout(lm, editor, tab);  // clamps
    return true;
}

// Icon colour of a structure-list row: the matching library item's colour.
static Color rowIcon(const Editor& editor, SelType t, int id) {
    switch (t) {
        case SelType::Part: {
            auto* p = editor.design().findPart(id);
            static const char* kShapeId[] = {"box", "circle", "capsule", "polygon"};
            return libraryItemColor(p ? kShapeId[p->shape] : "box");
        }
        case SelType::Joint: {
            auto* j = editor.design().findJoint(id);
            return libraryItemColor(!j || j->type == DesignJoint::Type::Hinge ? "joint"
                                    : j->type == DesignJoint::Type::Piston    ? "piston"
                                                                              : "wheel");
        }
        case SelType::Scanner: return libraryItemColor("scanner");
        case SelType::Thruster: return libraryItemColor("thruster");
        case SelType::Sensor: return libraryItemColor("contact_sensor");
        case SelType::RaySensor: return libraryItemColor("ray_sensor");
        default: return Color{0.6, 0.6, 0.6};
    }
}

void PropertiesPanel::render(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, RightTab tab) {
    double px = layout.rightPanelX0();
    auto lyt = this->layout(layout, editor, tab);
    const auto [mx, uiY] = ui::mousePos(renderer, layout.winH);

    for (auto& h : lyt.headers) {
        const bool hov = !h.id.empty() && h.bgRect.contains(mx, uiY);
        drawUIRect(renderer, h.bgRect, Color{hov ? 0.23 : 0.19, hov ? 0.24 : 0.20, hov ? 0.32 : 0.27});
        ui::drawLabel(renderer, h.textX, h.textY, layout.fontMedium(), h.text, Color{0.9, 0.92, 0.98});
    }
    for (auto& s : lyt.statics) {
        double sc = s.fontScale != 0 ? s.fontScale : layout.fontBody();
        ui::drawLabel(renderer, s.x, s.y, sc, ui::fitText(s.text, sc, px + layout.rightPanelW() - s.x - layout.wPct(6)),
                      s.color);
    }
    for (auto& ln : lyt.lines) {
        drawUILine(renderer, ln.x0, ln.y0, ln.x1, ln.y1, ln.color);
    }
    for (auto& f : lyt.fields) {
        bool active = editor.ui().isEditingField() && editor.ui().getEditFieldName() == f.name &&
                      editor.ui().getEditPartId() == f.partId;
        ui::drawTextField(renderer, f.rect, f.value, active ? &editor.ui().fieldEdit() : nullptr, layout.winH,
                          layout.uiScale);
        if (f.name == "multiMass") {
            drawText(renderer, px + layout.wPct(100) + layout.wPct(4), f.labelY + layout.hPct(2), layout.fontTiny(),
                     "(set all)", Color{0.5, 0.51, 0.55});
        }
    }
    // While a list gesture runs, rows show what it would select.
    const Pick pick = _gesture.active ? pendingPick() : Pick{};
    const Selection& cur = editor.selection();
    for (auto& r : lyt.rows) {
        const bool sel =
            _gesture.active
                ? (pick.single ? pick.row.is(r)
                               : r.type == SelType::Part &&
                                     std::find(pick.parts.begin(), pick.parts.end(), r.id) != pick.parts.end())
                : (cur.type == r.type && cur.id == r.id) ||
                      (r.type == SelType::Part && cur.type == SelType::MultiPart && cur.hasMultiPart(r.id));
        const bool under = r.rect.contains(mx, uiY);
        if (under) editor.manipulator().setUiHover(r.type, r.id);  // highlights the item in the canvas
        const bool canvasHov = editor.manipulator().hoverType() == r.type && editor.manipulator().hoverId() == r.id;
        const bool hov = under || sel || canvasHov;
        if (hov) drawUIRect(renderer, r.rect, Color{sel ? 0.28 : 0.20, sel ? 0.35 : 0.21, sel ? 0.45 : 0.28});
        drawUIRect(renderer, r.rect.x + layout.wPct(2), r.rect.y + layout.hPct(3), layout.wPct(8), layout.hPct(8),
                   rowIcon(editor, r.type, r.id));
        const double fs = layout.fontSmall();
        drawText(renderer, r.rect.x + layout.wPct(14), r.rect.y + layout.hPct(4), fs,
                 ui::fitText(r.displayLabel, fs, r.rect.w - layout.wPct(16)), Color{hov ? 0.95 : 0.78, 0.78, 0.80});
    }

    // Draw buttons
    for (auto& b : lyt.buttons) {
        const bool highlighted = actionIsOn(editor, b.id);
        ui::drawButton(renderer, b.rect, b.label, highlighted, layout.uiScale, layout.winH);
    }

    // Help tooltip for the text field (or its label) or button under the mouse,
    // after a short delay. Keys: "f:<field name>" / "b:<button id>".
    std::string hovered;
    double tipX = mx, tipY = uiY;
    if (!editor.uiModalOpen()) {
        for (auto& f : lyt.fields) {
            const UIRect row{f.labelX, f.rect.y, f.rect.x + f.rect.w - f.labelX, f.rect.h};
            if (row.contains(mx, uiY)) {
                hovered = "f:" + f.name;
                break;
            }
        }
        if (hovered.empty())
            for (auto& b : lyt.buttons)
                if (b.rect.contains(mx, uiY)) {
                    hovered = "b:" + b.id;
                    break;
                }
    }
    // --screenshot-tooltip NAME: a field name, or a button id.
    bool forced = false;
    if (!editor.screenshots().tooltipField.empty()) {
        const std::string& want = editor.screenshots().tooltipField;
        for (auto& f : lyt.fields)
            if (f.name == want) {
                hovered = "f:" + want;
                tipX = f.rect.x + f.rect.w * 0.5;
                tipY = f.rect.y + f.rect.h * 0.5;
                forced = true;
            }
        for (auto& b : lyt.buttons)
            if (!forced && b.id == want) {
                hovered = "b:" + want;
                tipX = b.rect.x + b.rect.w * 0.5;
                tipY = b.rect.y + b.rect.h * 0.5;
                forced = true;
            }
    }
    const double now = glfwGetTime();
    _tip.update(hovered, forced ? -1e9 : now);
    if (_tip.ready(now)) {
        const char* help = hovered[0] == 'f' ? fieldHelp(hovered.substr(2)) : buttonHelp(hovered.substr(2));
        if (help)
            ui::drawTooltip(renderer, tipX, tipY, layout.winW, layout.winH, help, layout.fontSmall(), layout.uiScale);
    }
}

bool PropertiesPanel::handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                                        const LayoutMetrics& layout, RightTab tab) {
    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return false;
    double uiY = layout.winH - my;
    double px = layout.rightPanelX0();
    if (mx < px) return false;

    auto lyt = this->layout(layout, editor, tab);
    for (auto& h : lyt.headers) {
        if (!h.id.empty() && h.bgRect.contains(mx, uiY)) {
            _collapsed[h.id] = h.open;  // toggle
            this->layout(layout, editor, tab);  // re-clamp scroll
            return true;
        }
    }
    // While a run is shown only run-related buttons work (actionAllowedWhileRunning).
    const bool running = editor.isSimRunning();

    for (auto& f : lyt.fields) {
        if (running) break;
        if (f.rect.contains(mx, uiY)) {
            bool alreadyActive = editor.ui().isEditingField() && editor.ui().getEditFieldName() == f.name &&
                                 editor.ui().getEditPartId() == f.partId;
            if (!alreadyActive) editor.beginEditField(f.name, f.value, f.partId, false);
            editor.ui().fieldEdit().mouseDown(f.rect, mx, layout.fontSmall(), alreadyActive && (mods & GLFW_MOD_SHIFT));
            return true;
        }
    }
    for (auto& r : lyt.rows) {
        if (running) break;
        if (r.rect.contains(mx, uiY)) {
            const RowKey key{r.type, r.id};
            _gesture = RowGesture{};
            _gesture.active = true;
            _gesture.press = _gesture.cur = key;
            _gesture.ctrl = (mods & (GLFW_MOD_CONTROL | GLFW_MOD_SUPER)) != 0;
            _gesture.shift = (mods & GLFW_MOD_SHIFT) != 0;
            _gesture.order = lyt.allRows;
            const bool anchorListed = std::any_of(lyt.allRows.begin(), lyt.allRows.end(),
                                                  [&](const ListRow& row) { return _anchor.is(row); });
            _gesture.from = _gesture.shift && anchorListed ? _anchor : key;
            const Selection& sel = editor.selection();
            if (sel.type == SelType::Part)
                _gesture.base = {sel.id};
            else if (sel.type == SelType::MultiPart)
                _gesture.base = sel.multiIds;
            return true;
        }
    }
    for (auto& b : lyt.buttons)
        if (b.rect.contains(mx, uiY) && runAction(editor, b.id)) return true;
    // Click in right panel but not on interactive element still consumes
    return true;
}

PropertiesPanel::Pick PropertiesPanel::pendingPick() const {
    const RowGesture& g = _gesture;
    Pick out;
    out.row = g.cur;
    if (!g.moved && !g.shift) {
        if (!g.ctrl || g.cur.type != SelType::Part) return out;  // a plain click: that row
        out.single = false;
        out.parts = g.base;
        auto it = std::find(out.parts.begin(), out.parts.end(), g.cur.id);
        if (it != out.parts.end())
            out.parts.erase(it);
        else
            out.parts.push_back(g.cur.id);
        return out;
    }
    // A range: every part row from `from` to `cur`, in list order.
    int a = -1, b = -1;
    for (int i = 0; i < (int)g.order.size(); ++i) {
        if (a < 0 && g.from.is(g.order[i])) a = i;
        if (b < 0 && g.cur.is(g.order[i])) b = i;
    }
    if (b < 0) return out;
    if (a < 0) a = b;
    std::vector<int> ids = g.ctrl ? g.base : std::vector<int>{};
    for (int i = std::min(a, b); i <= std::max(a, b); ++i) {
        const ListRow& r = g.order[i];
        if (r.type == SelType::Part && std::find(ids.begin(), ids.end(), r.id) == ids.end()) ids.push_back(r.id);
    }
    if (ids.empty()) return out;  // no part in the range: just the row
    out.single = false;
    out.parts = std::move(ids);
    return out;
}

// The row nearest the mouse (vertically) becomes the end of the range. Past the top or bottom of
// the panel the list scrolls, and the first / last row in view is taken.
void PropertiesPanel::dragRows(Editor& editor, double mx, double my, const LayoutMetrics& lm, RightTab tab) {
    (void)mx;
    if (!_gesture.active) return;
    const double uiY = lm.winH - my;
    auto lyt = layout(lm, editor, tab);
    double& scroll = _scroll[tabIndex(editor, tab)];
    if (uiY > lyt.clip.y + lyt.clip.h && scroll > 0) {
        scroll = std::max(0.0, scroll - lm.rowH() * 0.5);
        lyt = layout(lm, editor, tab);
    } else if (uiY < lyt.clip.y) {
        scroll += lm.rowH() * 0.5;
        lyt = layout(lm, editor, tab);  // clamps
    }
    const ListRow* best = nullptr;
    double bestD = 1e18;
    for (auto& r : lyt.rows) {
        const double d = std::fabs(r.rect.y + r.rect.h * 0.5 - uiY);
        if (d < bestD) {
            bestD = d;
            best = &r;
        }
    }
    if (!best || _gesture.cur.is(*best)) return;
    _gesture.cur = RowKey{best->type, best->id};
    _gesture.moved = true;
}

void PropertiesPanel::endRowGesture(Editor& editor) {
    if (!_gesture.active) return;
    const Pick pick = pendingPick();
    if (!_gesture.shift) _anchor = _gesture.press;
    _gesture = RowGesture{};
    if (editor.isSimRunning()) return;
    if (pick.single)
        editor.select(pick.row.type, pick.row.id);
    else if (pick.parts.empty())
        editor.select(SelType::None, -1);
    else
        editor.selectPartIds(pick.parts);
}

}  // namespace mech
