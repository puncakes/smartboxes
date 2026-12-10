#pragma once
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_types.h"
#include "editor/ui/render_panel_layout.h"
#include "render/render_settings.h"
#include <string>

namespace mech {
class Renderer;

// Render tab of the right panel: live controls for RenderSettings.
class RenderPanel {
public:
    void render(Renderer& renderer, const LayoutMetrics& lm, const RenderSettings& s, bool allowTooltip = true);
    // Returns true when consumed. Sets `changed` when settings were modified and
    // the edit is finished (toggle / button / slider release) — i.e. time to save.
    bool handleMouseButton(int button, int action, double mx, double my, const LayoutMetrics& lm, RenderSettings& s,
                           bool& changed);
    // While a slider is dragged: update it and return true.
    bool handleCursor(double mx, const LayoutMetrics& lm, RenderSettings& s);
    bool handleScroll(double yoff, const LayoutMetrics& lm, const RenderSettings& s);
    bool isDragging() const { return !_dragId.empty(); }

private:
    RenderPanelLayout build(const LayoutMetrics& lm, const RenderSettings& s) const {
        return RenderPanelLayout::build(lm, s, _scroll, _collapsed);
    }
    void clampScroll(const LayoutMetrics& lm, const RenderSettings& s);
    static void setSlider(RenderSettings& s, const std::string& id, double v);
    static void toggle(RenderSettings& s, const std::string& id);

    double _scroll = 0;
    bool _collapsed[RenderPanelLayout::SectionCount] = {};
    std::string _dragId;
    ui::TooltipTimer _tip;
    UIRect _dragRect{};
    double _dragMin = 0, _dragMax = 1;
};

}  // namespace mech
