#pragma once
#include "render/color.h"
#include <string>

namespace mech {

// How world objects are drawn in the editor (Render tab). Pure data, no GL,
// persisted as flat JSON (render_settings.json).

struct LayerStyle {
    bool visible = true;
    double opacity = 1.0;
};

enum class RenderLayer {
    Ground,
    GroundMarkers,
    Grid,
    Bodies,
    Joints,
    Thrusters,
    ThrusterFlames,
    Sensors,
    VisionRays,
    Count
};
constexpr int kRenderLayerCount = (int)RenderLayer::Count;

const char* renderLayerName(RenderLayer l);  // UI label, e.g. "Thruster flames"
const char* renderLayerKey(RenderLayer l);  // JSON key prefix, e.g. "flames"

struct RenderSettings {
    enum class PopulationMode { All, LeaderOnly, TopN };
    enum class BodyColorMode { Default, Fitness, PerRobot };
    enum class DeadMode { Show, Fade, Hide };

    LayerStyle layers[kRenderLayerCount];

    // Population
    PopulationMode populationMode = PopulationMode::All;
    int topN = 10;
    double ghostOpacity = 0.18;  // alpha of non-leader robots

    // Dead robots (fitness no longer updating: fell with "stop scoring on fall")
    DeadMode deadMode = DeadMode::Show;
    double deadOpacity = 0.08;  // alpha in Fade mode (replaces ghost opacity)
    bool deadTint = false;  // desaturate + redden dead bodies
    bool deadHideDetails = false;  // skip joints/thrusters/sensors/overlays of dead robots
    bool fallenIsDead = false;  // treat any fallen robot as dead, even if still scoring

    // Bodies
    BodyColorMode colorMode = BodyColorMode::Default;
    bool outlines = false;
    bool partArt = true;  // parts with art are drawn as their sprite (off: every part as its flat shape)
    double outlineThickness = 1.5;

    // Overlays
    bool leaderTrail = false;
    double trailSeconds = 3.0;
    bool velocityVectors = false;
    bool jointMotorColor = false;
    bool comMarkers = false;
    bool skillLabels = true;
    bool depthEffects = true;  // 2.5D look for tileset terrains (top faces, layers, shadows)
    bool contactShadows = true;  // soft shadows under robot bodies (needs depthEffects; costs with big populations)
    bool foregroundProps =
        false;  // near-camera silhouettes over the robots (needs depthEffects)        // active skill of switched controllers above the leader

    // Scales
    double flameScale = 1.0;
    double jointThickness = 1.5;

    // Editor side-panel layout (fractions of the window width). Kept across
    // "Reset to defaults", which only resets drawing options.
    double leftPanelFrac = 0.19, rightPanelFrac = 0.27;
    bool leftPanelCollapsed = false, rightPanelCollapsed = false;
    // Parts Library: also list the plain building blocks (bodies, joints, actuators, sensors) that have
    // no art. Off: only the catalog's art-backed parts and the select tool.
    bool advancedParts = false;
    static constexpr double kLeftPanelMin = 0.15, kLeftPanelMax = 0.45;
    static constexpr double kRightPanelMin = 0.22, kRightPanelMax = 0.5;
    static constexpr double kMinCanvasFrac = 0.25;  // panels never squeeze the canvas below this
    // Preview window as fractions of the canvas (left, bottom, width, height);
    // previewW <= 0 = default placement (bottom-right corner).
    double previewX = 0, previewY = 0, previewW = -1, previewH = -1;

    LayerStyle& layer(RenderLayer l) { return layers[(int)l]; }
    const LayerStyle& layer(RenderLayer l) const { return layers[(int)l]; }
    bool visible(RenderLayer l) const { return layer(l).visible; }
    // base alpha scaled by the layer's opacity (0 when hidden)
    double alpha(RenderLayer l, double base = 1.0) const {
        const auto& s = layer(l);
        return s.visible ? base * s.opacity : 0.0;
    }

    void resetDefaults() {
        const double l = leftPanelFrac, r = rightPanelFrac;
        const bool lc = leftPanelCollapsed, rc = rightPanelCollapsed, adv = advancedParts;
        const double px = previewX, py = previewY, pw = previewW, ph = previewH;
        *this = RenderSettings();
        leftPanelFrac = l;
        rightPanelFrac = r;
        leftPanelCollapsed = lc;
        rightPanelCollapsed = rc;
        advancedParts = adv;
        previewX = px;
        previewY = py;
        previewW = pw;
        previewH = ph;
    }
    void clamp();

    std::string toJson() const;
    bool fromJson(const std::string& json);
    static constexpr const char* kDefaultFile = "render_settings.json";
    bool save(const std::string& path) const;
    bool load(const std::string& path);

    static const char* populationModeName(PopulationMode m);
    static const char* colorModeName(BodyColorMode m);
    static const char* deadModeName(DeadMode m);
};

// Colour helpers for the body colour modes. h,s,v in [0,1].
Color hsvToRgb(double h, double s, double v);
// t in [0,1]: dark blue -> cyan -> yellow -> red
Color heatColor(double t);
// t in [-1,1]: blue -> grey -> red
Color signedColor(double t);

}  // namespace mech
