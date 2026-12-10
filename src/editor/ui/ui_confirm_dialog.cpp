#include "editor/ui/ui_confirm_dialog.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "render/renderer.h"
#include <GLFW/glfw3.h>
#include <algorithm>

namespace mech {

ConfirmDialog::Geometry ConfirmDialog::build(const LayoutMetrics& lm) const {
    Geometry g;
    const double w = std::min(lm.wPct(420), lm.winW - 40.0);
    const double h = lm.hPct(130);
    g.dialog = UIRect{(lm.winW - w) * 0.5, (lm.winH - h) * 0.5, w, h};
    const double pad = lm.wPct(14);
    g.titleY = g.dialog.y + h - pad - 7 * lm.fontTitle();
    g.msgY = g.titleY - lm.gapL();

    const double bh = lm.hPct(22);
    const double bw = (w - 4 * pad) / 3.0;
    const double by = g.dialog.y + pad;
    // Right-to-left: Save is the primary (rightmost) button.
    g.save = UIRect{g.dialog.x + w - pad - bw, by, bw, bh};
    g.discard = UIRect{g.save.x - pad - bw, by, bw, bh};
    g.cancel = UIRect{g.discard.x - pad - bw, by, bw, bh};
    return g;
}

void ConfirmDialog::render(Renderer& r, const LayoutMetrics& lm) {
    if (!_visible) return;
    Geometry g = build(lm);
    const UIRect& d = g.dialog;
    const double pad = lm.wPct(14);

    drawUIRect(r, 0, 0, lm.winW, lm.winH, Color{0, 0, 0, 0.45});
    drawUIRect(r, d, Theme::DialogBg);
    drawUIRectOutline(r, d, Theme::DialogBorder);

    drawText(r, d.x + pad, g.titleY, lm.fontTitle(), "Unsaved Changes", Theme::TitleText);
    drawText(r, d.x + pad, g.msgY, lm.fontSmall(), ui::fitTextLeft(_message, lm.fontSmall(), d.w - 2 * pad),
             Color{0.80, 0.81, 0.86});

    ui::drawButton(r, g.cancel, "Cancel", false, lm.uiScale, lm.winH);
    ui::drawButton(r, g.discard, "Don't Save", false, lm.uiScale, lm.winH);
    ui::drawButton(r, g.save, "Save", true, lm.uiScale, lm.winH);
}

ConfirmDialog::Choice ConfirmDialog::handleMouseButton(int button, int action, double mx, double my,
                                                       const LayoutMetrics& lm) {
    if (!_visible) return Choice::None;
    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return Choice::None;
    Geometry g = build(lm);
    const double uiY = lm.winH - my;
    Choice c = Choice::None;
    if (g.save.contains(mx, uiY))
        c = Choice::Save;
    else if (g.discard.contains(mx, uiY))
        c = Choice::Discard;
    else if (g.cancel.contains(mx, uiY))
        c = Choice::Cancel;
    if (c != Choice::None) hide();
    return c;
}

ConfirmDialog::Choice ConfirmDialog::handleKey(int key) {
    if (!_visible) return Choice::None;
    Choice c = Choice::None;
    if (key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER)
        c = Choice::Save;
    else if (key == GLFW_KEY_ESCAPE)
        c = Choice::Cancel;
    if (c != Choice::None) hide();
    return c;
}

}  // namespace mech
