#include "editor/ui/ui_render_panel.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_help.h"
#include "editor/ui/ui_text.h"
#include "render/renderer.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace mech {

using Kind = RenderPanelLayout::Kind;

void RenderPanel::render(Renderer& renderer, const LayoutMetrics& lm, const RenderSettings& s, bool allowTooltip) {
    clampScroll(lm, s);  // window may have been resized
    auto lyt = build(lm, s);
    for (auto& w : lyt.widgets) {
        switch (w.kind) {
            case Kind::Header: {
                drawUIRect(renderer, w.rect, Color{0.19, 0.20, 0.27});
                double ts = lm.fontMedium();
                double ty = w.rect.y + (w.rect.h - 7 * ts) * 0.5;
                ui::drawLabel(renderer, w.rect.x + lm.wPct(6), ty, ts, std::string(w.on ? "- " : "+ ") + w.label,
                              Color{0.9, 0.92, 0.98});
                break;
            }
            case Kind::Label: {
                if (w.id == "deadHint") {
                    double tt = lm.fontTiny();
                    ui::drawLabel(renderer, w.rect.x, w.rect.y + (w.rect.h - 7 * tt) * 0.5, tt,
                                  ui::fitText(w.label, tt, w.rect.w), Color{0.5, 0.51, 0.55});
                    break;
                }
                double ts = lm.fontSmall();
                ui::drawLabel(renderer, w.rect.x, w.rect.y + (w.rect.h - 7 * ts) * 0.5, ts,
                              ui::fitText(w.label, ts, w.rect.w - 4), Theme::LabelText);
                break;
            }
            case Kind::Checkbox: ui::drawCheckbox(renderer, w.rect, w.label, w.on, lm.uiScale, lm.winH); break;
            case Kind::Slider:
                ui::drawSlider(renderer, w.rect, w.value, w.minV, w.maxV, w.valueText, _dragId == w.id, lm.uiScale,
                               lm.winH);
                break;
            case Kind::Cycle: ui::drawButton(renderer, w.rect, w.valueText, false, lm.uiScale, lm.winH); break;
            case Kind::Button: ui::drawButton(renderer, w.rect, w.label, false, lm.uiScale, lm.winH); break;
        }
    }
    // Scroll indicator when content overflows.
    if (lyt.contentH > lyt.clip.h + 1) {
        double barH = std::max(12.0, lyt.clip.h * lyt.clip.h / lyt.contentH);
        double maxScroll = lyt.contentH - lyt.clip.h;
        double f = std::clamp(_scroll / maxScroll, 0.0, 1.0);
        double bx = lyt.clip.x + lyt.clip.w - lm.wPct(4);
        double by = lyt.clip.y + lyt.clip.h - barH - f * (lyt.clip.h - barH);
        drawUIRect(renderer, bx, by, lm.wPct(2.5), barH, Color{0.35, 0.37, 0.45, 0.8});
    }
    // Tooltips for checkboxes / cycle buttons / buttons.
    const auto [mx, uiY] = ui::mousePos(renderer, lm.winH);
    std::string hovered;
    if (allowTooltip && _dragId.empty())
        for (auto& w : lyt.widgets)
            if ((w.kind == Kind::Checkbox || w.kind == Kind::Cycle || w.kind == Kind::Button) &&
                w.rect.contains(mx, uiY)) {
                hovered = w.id;
                break;
            }
    const double now = glfwGetTime();
    _tip.update(hovered, now);
    if (_tip.ready(now))
        if (const char* help = renderWidgetHelp(hovered))
            ui::drawTooltip(renderer, mx, uiY, lm.winW, lm.winH, help, lm.fontSmall(), lm.uiScale);
}

void RenderPanel::setSlider(RenderSettings& s, const std::string& id, double v) {
    if (id.rfind("op:", 0) == 0) {
        int i = std::atoi(id.c_str() + 3);
        if (i >= 0 && i < kRenderLayerCount) s.layers[i].opacity = v;
    } else if (id == "topN")
        s.topN = (int)std::lround(v);
    else if (id == "ghost")
        s.ghostOpacity = v;
    else if (id == "deadOp")
        s.deadOpacity = v;
    else if (id == "outlineThk")
        s.outlineThickness = v;
    else if (id == "trailSec")
        s.trailSeconds = v;
    else if (id == "flame")
        s.flameScale = v;
    else if (id == "jointThk")
        s.jointThickness = v;
    s.clamp();
}

void RenderPanel::toggle(RenderSettings& s, const std::string& id) {
    if (id.rfind("vis:", 0) == 0) {
        int i = std::atoi(id.c_str() + 4);
        if (i >= 0 && i < kRenderLayerCount) s.layers[i].visible = !s.layers[i].visible;
    } else if (id == "outlines")
        s.outlines = !s.outlines;
    else if (id == "partArt")
        s.partArt = !s.partArt;
    else if (id == "partArt")
        s.partArt = !s.partArt;
    else if (id == "trail")
        s.leaderTrail = !s.leaderTrail;
    else if (id == "vel")
        s.velocityVectors = !s.velocityVectors;
    else if (id == "motor")
        s.jointMotorColor = !s.jointMotorColor;
    else if (id == "com")
        s.comMarkers = !s.comMarkers;
    else if (id == "skills")
        s.skillLabels = !s.skillLabels;
    else if (id == "depth")
        s.depthEffects = !s.depthEffects;
    else if (id == "shadows")
        s.contactShadows = !s.contactShadows;
    else if (id == "fgProps")
        s.foregroundProps = !s.foregroundProps;
    else if (id == "deadTint")
        s.deadTint = !s.deadTint;
    else if (id == "deadDetails")
        s.deadHideDetails = !s.deadHideDetails;
    else if (id == "fallenDead")
        s.fallenIsDead = !s.fallenIsDead;
    else if (id == "deadMode")
        s.deadMode = (RenderSettings::DeadMode)(((int)s.deadMode + 1) % 3);
    else if (id == "popMode")
        s.populationMode = (RenderSettings::PopulationMode)(((int)s.populationMode + 1) % 3);
    else if (id == "colorMode")
        s.colorMode = (RenderSettings::BodyColorMode)(((int)s.colorMode + 1) % 3);
}

bool RenderPanel::handleMouseButton(int button, int action, double mx, double my, const LayoutMetrics& lm,
                                    RenderSettings& s, bool& changed) {
    if (button != GLFW_MOUSE_BUTTON_LEFT) return false;
    if (action == GLFW_RELEASE) {
        if (_dragId.empty()) return false;
        _dragId.clear();
        changed = true;
        return true;
    }
    if (action != GLFW_PRESS) return false;
    double uiY = lm.winH - my;
    auto lyt = build(lm, s);
    if (!lyt.clip.contains(mx, uiY)) return false;
    for (auto& w : lyt.widgets) {
        if (!w.rect.contains(mx, uiY)) continue;
        switch (w.kind) {
            case Kind::Header: {
                int sec = std::atoi(w.id.c_str() + 4);
                if (sec >= 0 && sec < RenderPanelLayout::SectionCount) _collapsed[sec] = !_collapsed[sec];
                clampScroll(lm, s);
                return true;
            }
            case Kind::Checkbox:
            case Kind::Cycle:
                toggle(s, w.id);
                clampScroll(lm, s);  // rows may appear/disappear
                changed = true;
                return true;
            case Kind::Slider:
                _dragId = w.id;
                _dragRect = w.rect;
                _dragMin = w.minV;
                _dragMax = w.maxV;
                setSlider(s, w.id, ui::sliderValueAt(w.rect, mx, w.minV, w.maxV, lm.uiScale));
                return true;
            case Kind::Button:
                if (w.id == "reset") {
                    s.resetDefaults();
                    clampScroll(lm, s);
                    changed = true;
                }
                return true;
            case Kind::Label: break;
        }
    }
    return true;
}

bool RenderPanel::handleCursor(double mx, const LayoutMetrics& lm, RenderSettings& s) {
    if (_dragId.empty()) return false;
    setSlider(s, _dragId, ui::sliderValueAt(_dragRect, mx, _dragMin, _dragMax, lm.uiScale));
    return true;
}

void RenderPanel::clampScroll(const LayoutMetrics& lm, const RenderSettings& s) {
    auto lyt = RenderPanelLayout::build(lm, s, 0.0, _collapsed);
    double maxScroll = std::max(0.0, lyt.contentH - lyt.clip.h);
    _scroll = std::clamp(_scroll, 0.0, maxScroll);
}

bool RenderPanel::handleScroll(double yoff, const LayoutMetrics& lm, const RenderSettings& s) {
    _scroll -= yoff * lm.rowH() * 2.0;
    clampScroll(lm, s);
    return true;
}

}  // namespace mech
