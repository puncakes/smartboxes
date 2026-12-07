#pragma once
#include "editor/ui/ui_types.h"
#include "render/render_settings.h"
#include <string>
#include <vector>

namespace mech {

// Geometry for the Render tab of the right panel; shared by render + hit testing.
struct RenderPanelLayout {
    enum class Kind { Header, Checkbox, Slider, Cycle, Button, Label };
    enum Section { Layers, Population, Dead, Bodies, Overlays, Scale, SectionCount };

    struct Widget {
        Kind kind;
        std::string id;          // e.g. "vis:3", "op:3", "ghost", "hdr:1"
        UIRect rect;
        std::string label;
        std::string valueText{}; // sliders / cycle buttons
        double value = 0, minV = 0, maxV = 1;
        bool on = false;         // checkbox state / header expanded
    };

    std::vector<Widget> widgets;   // only those inside the visible area
    UIRect clip;                   // visible content area (UI pixels)
    double contentH = 0;           // full content height, for scroll clamping

    // scroll: pixels the content is moved up. collapsed: per Section.
    static RenderPanelLayout build(const LayoutMetrics& lm, const RenderSettings& s,
                                   double scroll, const bool collapsed[SectionCount]);
};

} // namespace mech
