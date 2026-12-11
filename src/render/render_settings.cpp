#include "render/render_settings.h"
#include "util/mini_json.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace mech {

namespace {
struct LayerInfo {
    const char* name;
    const char* key;
};
const LayerInfo kLayers[kRenderLayerCount] = {
    {"Ground", "ground"},          {"Ground markers", "markers"}, {"Grid / axes", "grid"},
    {"Bodies", "bodies"},          {"Joints", "joints"},          {"Thrusters", "thrusters"},
    {"Thruster flames", "flames"}, {"Sensors", "sensors"},        {"Vision rays", "rays"},
};
}  // namespace

const char* renderLayerName(RenderLayer l) {
    return kLayers[(int)l].name;
}
const char* renderLayerKey(RenderLayer l) {
    return kLayers[(int)l].key;
}

const char* RenderSettings::populationModeName(PopulationMode m) {
    switch (m) {
        case PopulationMode::All: return "All";
        case PopulationMode::LeaderOnly: return "Leader only";
        case PopulationMode::TopN: return "Top N";
    }
    return "?";
}

const char* RenderSettings::colorModeName(BodyColorMode m) {
    switch (m) {
        case BodyColorMode::Default: return "Default";
        case BodyColorMode::Fitness: return "Fitness";
        case BodyColorMode::PerRobot: return "Per robot";
    }
    return "?";
}

const char* RenderSettings::deadModeName(DeadMode m) {
    switch (m) {
        case DeadMode::Show: return "Show";
        case DeadMode::Fade: return "Fade";
        case DeadMode::Hide: return "Hide";
    }
    return "?";
}

void RenderSettings::clamp() {
    for (auto& l : layers) l.opacity = std::clamp(l.opacity, 0.0, 1.0);
    topN = std::clamp(topN, 1, 1000);
    ghostOpacity = std::clamp(ghostOpacity, 0.0, 1.0);
    deadOpacity = std::clamp(deadOpacity, 0.0, 1.0);
    outlineThickness = std::clamp(outlineThickness, 0.5, 4.0);
    trailSeconds = std::clamp(trailSeconds, 0.5, 10.0);
    flameScale = std::clamp(flameScale, 0.0, 3.0);
    jointThickness = std::clamp(jointThickness, 0.5, 5.0);
    leftPanelFrac = std::clamp(leftPanelFrac, kLeftPanelMin, kLeftPanelMax);
    rightPanelFrac = std::clamp(rightPanelFrac, kRightPanelMin, kRightPanelMax);
    if (previewW > 0) {
        previewW = std::clamp(previewW, 0.05, 1.0);
        previewH = std::clamp(previewH, 0.05, 1.0);
        previewX = std::clamp(previewX, 0.0, 1.0 - previewW);
        previewY = std::clamp(previewY, 0.0, 1.0 - previewH);
    }
    if (leftPanelFrac + rightPanelFrac > 1.0 - kMinCanvasFrac)
        rightPanelFrac = std::max(kRightPanelMin, 1.0 - kMinCanvasFrac - leftPanelFrac);
}

std::string RenderSettings::toJson() const {
    std::ostringstream o;
    o << "{\n  \"version\": 1,\n";
    for (int i = 0; i < kRenderLayerCount; ++i) {
        const char* k = kLayers[i].key;
        o << "  \"" << k << "Visible\": " << (layers[i].visible ? 1 : 0) << ",\n";
        o << "  \"" << k << "Opacity\": " << layers[i].opacity << ",\n";
    }
    o << "  \"populationMode\": " << (int)populationMode << ",\n";
    o << "  \"topN\": " << topN << ",\n";
    o << "  \"ghostOpacity\": " << ghostOpacity << ",\n";
    o << "  \"deadMode\": " << (int)deadMode << ",\n";
    o << "  \"deadOpacity\": " << deadOpacity << ",\n";
    o << "  \"deadTint\": " << (deadTint ? 1 : 0) << ",\n";
    o << "  \"deadHideDetails\": " << (deadHideDetails ? 1 : 0) << ",\n";
    o << "  \"fallenIsDead\": " << (fallenIsDead ? 1 : 0) << ",\n";
    o << "  \"colorMode\": " << (int)colorMode << ",\n";
    o << "  \"outlines\": " << (outlines ? 1 : 0) << ",\n";
    o << "  \"partArt\": " << (partArt ? 1 : 0) << ",\n";
    o << "  \"outlineThickness\": " << outlineThickness << ",\n";
    o << "  \"leaderTrail\": " << (leaderTrail ? 1 : 0) << ",\n";
    o << "  \"trailSeconds\": " << trailSeconds << ",\n";
    o << "  \"velocityVectors\": " << (velocityVectors ? 1 : 0) << ",\n";
    o << "  \"jointMotorColor\": " << (jointMotorColor ? 1 : 0) << ",\n";
    o << "  \"comMarkers\": " << (comMarkers ? 1 : 0) << ",\n";
    o << "  \"skillLabels\": " << (skillLabels ? 1 : 0) << ",\n";
    o << "  \"depthEffects\": " << (depthEffects ? 1 : 0) << ",\n";
    o << "  \"contactShadows\": " << (contactShadows ? 1 : 0) << ",\n";
    o << "  \"foregroundProps\": " << (foregroundProps ? 1 : 0) << ",\n";
    o << "  \"flameScale\": " << flameScale << ",\n";
    o << "  \"jointThickness\": " << jointThickness << ",\n";
    o << "  \"leftPanelFrac\": " << leftPanelFrac << ",\n";
    o << "  \"rightPanelFrac\": " << rightPanelFrac << ",\n";
    o << "  \"leftPanelCollapsed\": " << (leftPanelCollapsed ? 1 : 0) << ",\n";
    o << "  \"rightPanelCollapsed\": " << (rightPanelCollapsed ? 1 : 0) << ",\n";
    o << "  \"advancedParts\": " << (advancedParts ? 1 : 0) << ",\n";
    o << "  \"previewX\": " << previewX << ",\n";
    o << "  \"previewY\": " << previewY << ",\n";
    o << "  \"previewW\": " << previewW << ",\n";
    o << "  \"previewH\": " << previewH << "\n";
    o << "}\n";
    return o.str();
}

bool RenderSettings::fromJson(const std::string& text) {
    if (text.find('{') == std::string::npos) return false;
    RenderSettings d;  // defaults for missing keys
    RenderSettings out;
    auto num = [&](const char* key, double def) {
        std::string v = json::extractValue(text, key);
        return v.empty() ? def : json::toDouble(v, def);
    };
    auto flag = [&](const char* key, bool def) { return num(key, def ? 1 : 0) != 0.0; };
    for (int i = 0; i < kRenderLayerCount; ++i) {
        std::string k = kLayers[i].key;
        out.layers[i].visible = flag((k + "Visible").c_str(), d.layers[i].visible);
        out.layers[i].opacity = num((k + "Opacity").c_str(), d.layers[i].opacity);
    }
    int pm = (int)num("populationMode", (int)d.populationMode);
    out.populationMode = (pm >= 0 && pm <= 2) ? (PopulationMode)pm : d.populationMode;
    out.topN = (int)num("topN", d.topN);
    out.ghostOpacity = num("ghostOpacity", d.ghostOpacity);
    int dm = (int)num("deadMode", (int)d.deadMode);
    out.deadMode = (dm >= 0 && dm <= 2) ? (DeadMode)dm : d.deadMode;
    out.deadOpacity = num("deadOpacity", d.deadOpacity);
    out.deadTint = flag("deadTint", d.deadTint);
    out.deadHideDetails = flag("deadHideDetails", d.deadHideDetails);
    out.fallenIsDead = flag("fallenIsDead", d.fallenIsDead);
    int cm = (int)num("colorMode", (int)d.colorMode);
    out.colorMode = (cm >= 0 && cm <= 2) ? (BodyColorMode)cm : d.colorMode;
    out.outlines = flag("outlines", d.outlines);
    out.partArt = flag("partArt", d.partArt);
    out.outlineThickness = num("outlineThickness", d.outlineThickness);
    out.leaderTrail = flag("leaderTrail", d.leaderTrail);
    out.trailSeconds = num("trailSeconds", d.trailSeconds);
    out.velocityVectors = flag("velocityVectors", d.velocityVectors);
    out.jointMotorColor = flag("jointMotorColor", d.jointMotorColor);
    out.comMarkers = flag("comMarkers", d.comMarkers);
    out.skillLabels = flag("skillLabels", d.skillLabels);
    out.depthEffects = flag("depthEffects", d.depthEffects);
    out.contactShadows = flag("contactShadows", d.contactShadows);
    out.foregroundProps = flag("foregroundProps", d.foregroundProps);
    out.flameScale = num("flameScale", d.flameScale);
    out.jointThickness = num("jointThickness", d.jointThickness);
    out.leftPanelFrac = num("leftPanelFrac", d.leftPanelFrac);
    out.rightPanelFrac = num("rightPanelFrac", d.rightPanelFrac);
    out.leftPanelCollapsed = flag("leftPanelCollapsed", d.leftPanelCollapsed);
    out.rightPanelCollapsed = flag("rightPanelCollapsed", d.rightPanelCollapsed);
    out.advancedParts = flag("advancedParts", d.advancedParts);
    out.previewX = num("previewX", d.previewX);
    out.previewY = num("previewY", d.previewY);
    out.previewW = num("previewW", d.previewW);
    out.previewH = num("previewH", d.previewH);
    out.clamp();
    *this = out;
    return true;
}

bool RenderSettings::save(const std::string& path) const {
    std::ofstream f(path);
    if (!f) return false;
    f << toJson();
    return f.good();
}

bool RenderSettings::load(const std::string& path) {
    std::ifstream f(path);
    if (!f) return false;
    std::stringstream ss;
    ss << f.rdbuf();
    return fromJson(ss.str());
}

Color hsvToRgb(double h, double s, double v) {
    double r, g, b;
    h = h - std::floor(h);
    double i = std::floor(h * 6.0);
    double f = h * 6.0 - i;
    double p = v * (1 - s), q = v * (1 - f * s), t = v * (1 - (1 - f) * s);
    switch ((int)i % 6) {
        case 0:
            r = v;
            g = t;
            b = p;
            break;
        case 1:
            r = q;
            g = v;
            b = p;
            break;
        case 2:
            r = p;
            g = v;
            b = t;
            break;
        case 3:
            r = p;
            g = q;
            b = v;
            break;
        case 4:
            r = t;
            g = p;
            b = v;
            break;
        default:
            r = v;
            g = p;
            b = q;
            break;
    }
    return Color{r, g, b};
}

Color heatColor(double t) {
    double r, g, b;
    t = std::clamp(t, 0.0, 1.0);
    // stops: 0 dark blue, 0.33 cyan, 0.66 yellow, 1 red
    static const double stops[4][3] = {{0.15, 0.20, 0.55}, {0.20, 0.75, 0.85}, {0.95, 0.85, 0.25}, {0.95, 0.25, 0.20}};
    double x = t * 3.0;
    int i = std::min(2, (int)x);
    double f = x - i;
    r = stops[i][0] + (stops[i + 1][0] - stops[i][0]) * f;
    g = stops[i][1] + (stops[i + 1][1] - stops[i][1]) * f;
    b = stops[i][2] + (stops[i + 1][2] - stops[i][2]) * f;
    return Color{r, g, b};
}

Color signedColor(double t) {
    double r, g, b;
    t = std::clamp(t, -1.0, 1.0);
    const double gr = 0.55, gg = 0.56, gb = 0.62;
    if (t >= 0) {
        r = gr + (0.95 - gr) * t;
        g = gg + (0.30 - gg) * t;
        b = gb + (0.25 - gb) * t;
    } else {
        double u = -t;
        r = gr + (0.25 - gr) * u;
        g = gg + (0.55 - gg) * u;
        b = gb + (0.95 - gb) * u;
    }
    return Color{r, g, b};
}

}  // namespace mech
