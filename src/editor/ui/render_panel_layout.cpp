#include "editor/ui/render_panel_layout.h"
#include "editor/ui/ui_text.h"

namespace mech {

RenderPanelLayout RenderPanelLayout::build(const LayoutMetrics& lm, const RenderSettings& s, double scroll,
                                           const bool collapsed[SectionCount]) {
    RenderPanelLayout out;
    using K = Kind;
    const double px = lm.rightPanelX0();
    const double pw = lm.rightPanelW();
    const double top = lm.rightContentTop();
    const double bottom = lm.statusH() + lm.hPct(4);
    out.clip = UIRect{px, bottom, pw, top - bottom};

    const double x0 = px + lm.wPct(10);
    const double fullW = pw - lm.wPct(20);
    const double rowH = lm.rowH();
    const double step = rowH + lm.hPct(5);
    const double labelW = fullW * 0.42;
    const double ctrlX = x0 + labelW;
    const double ctrlW = fullW - labelW;

    double y = top - lm.gapS() + scroll;  // top edge of the next row
    double startY = y;
    auto next = [&](double h) {
        y -= h;
        return y;
    };

    auto add = [&](Widget w) { out.widgets.push_back(std::move(w)); };
    auto header = [&](int sec, const std::string& title) {
        double ry = next(lm.headerH() + lm.hPct(2));
        Widget w{K::Header, "hdr:" + std::to_string(sec), UIRect{px + lm.wPct(8), ry, pw - lm.wPct(16), lm.headerH()},
                 title};
        w.on = !collapsed[sec];
        add(w);
        y -= lm.hPct(5);
        return !collapsed[sec];
    };
    auto checkbox = [&](const std::string& id, const std::string& label, bool on) {
        double ry = next(step);
        Widget w{K::Checkbox, id, UIRect{x0, ry, fullW, rowH}, label};
        w.on = on;
        add(w);
    };
    auto slider = [&](const std::string& id, const std::string& label, double v, double mn, double mx, int prec) {
        double ry = next(step);
        add(Widget{K::Label, id + ":lbl", UIRect{x0, ry, labelW, rowH}, label});
        Widget w{K::Slider, id, UIRect{ctrlX, ry, ctrlW, rowH}, label, formatFixed(v, prec), v, mn, mx};
        add(w);
    };
    auto cycle = [&](const std::string& id, const std::string& label, const std::string& value) {
        double ry = next(step);
        add(Widget{K::Label, id + ":lbl", UIRect{x0, ry, labelW, rowH}, label});
        add(Widget{K::Cycle, id, UIRect{ctrlX, ry, ctrlW, rowH}, label, value});
    };

    if (header(Layers, "Layers")) {
        for (int i = 0; i < kRenderLayerCount; ++i) {
            const auto& L = s.layers[i];
            double ry = next(step);
            Widget cb{K::Checkbox, "vis:" + std::to_string(i), UIRect{x0, ry, labelW + lm.wPct(6), rowH},
                      renderLayerName((RenderLayer)i)};
            cb.on = L.visible;
            add(cb);
            add(Widget{K::Slider, "op:" + std::to_string(i), UIRect{ctrlX + lm.wPct(8), ry, ctrlW - lm.wPct(8), rowH},
                       "Opacity", formatFixed(L.opacity, 2), L.opacity, 0.0, 1.0});
        }
        y -= lm.gapXS();
    }
    if (header(Population, "Population")) {
        cycle("popMode", "Show", RenderSettings::populationModeName(s.populationMode));
        if (s.populationMode == RenderSettings::PopulationMode::TopN) slider("topN", "Top N", s.topN, 1, 100, 0);
        slider("ghost", "Ghost opacity", s.ghostOpacity, 0.0, 1.0, 2);
        y -= lm.gapXS();
    }
    if (header(Dead, "Dead robots")) {
        {
            double ry = next(step);
            add(Widget{K::Label, "deadHint", UIRect{x0, ry, fullW, rowH},
                       s.fallenIsDead ? "Dead = fallen below fall height"
                                      : "Dead = scoring stopped (fall + Stop on fall, or idle)"});
        }
        cycle("deadMode", "Dead robots", RenderSettings::deadModeName(s.deadMode));
        if (s.deadMode == RenderSettings::DeadMode::Fade) slider("deadOp", "Dead opacity", s.deadOpacity, 0.0, 1.0, 2);
        checkbox("deadTint", "Tint dead (grey-red)", s.deadTint);
        checkbox("deadDetails", "Hide dead joints/thrusters", s.deadHideDetails);
        checkbox("fallenDead", "Count fallen as dead", s.fallenIsDead);
        y -= lm.gapXS();
    }
    if (header(Bodies, "Bodies")) {
        cycle("colorMode", "Color", RenderSettings::colorModeName(s.colorMode));
        checkbox("partArt", "Part art", s.partArt);
        checkbox("partArt", "Part art", s.partArt);
        checkbox("outlines", "Outlines", s.outlines);
        if (s.outlines) slider("outlineThk", "Outline width", s.outlineThickness, 0.5, 4.0, 1);
        y -= lm.gapXS();
    }
    if (header(Overlays, "Overlays")) {
        checkbox("trail", "Leader trail", s.leaderTrail);
        if (s.leaderTrail) slider("trailSec", "Trail length", s.trailSeconds, 0.5, 10.0, 1);
        checkbox("vel", "Velocity vectors", s.velocityVectors);
        checkbox("motor", "Joint motor color", s.jointMotorColor);
        checkbox("com", "Center of mass", s.comMarkers);
        checkbox("skills", "Active skill", s.skillLabels);
        checkbox("depth", "2.5D depth", s.depthEffects);
        if (s.depthEffects) checkbox("shadows", "Shadows", s.contactShadows);
        if (s.depthEffects) checkbox("fgProps", "Foreground props", s.foregroundProps);
        y -= lm.gapXS();
    }
    if (header(Scale, "Scale")) {
        slider("flame", "Flame scale", s.flameScale, 0.0, 3.0, 2);
        slider("jointThk", "Joint width", s.jointThickness, 0.5, 5.0, 1);
        y -= lm.gapXS();
    }
    {
        double ry = next(lm.hPct(18) + lm.gapS());
        add(Widget{K::Button, "reset", UIRect{x0, ry, fullW, lm.hPct(18)}, "Reset to defaults"});
    }
    out.contentH = (startY - y) + lm.gapS();

    // Cull rows that fall outside the visible area (partially visible are dropped too,
    // so nothing is drawn over the tab strip or the status bar).
    std::vector<Widget> visible;
    for (auto& w : out.widgets)
        if (w.rect.y >= out.clip.y && w.rect.y + w.rect.h <= out.clip.y + out.clip.h) visible.push_back(w);
    out.widgets.swap(visible);
    return out;
}

}  // namespace mech
