#pragma once
#include <string>
#include <vector>
#include "mech_math.h"
#include "simulation_runner.h"

namespace mech {

// ---------------------------------------------------------------------------
// Geometry helpers for UI
// ---------------------------------------------------------------------------
struct UIRect {
    double x = 0, y = 0, w = 0, h = 0;
    bool contains(double px, double py) const {
        return px >= x && px <= x + w && py >= y && py <= y + h;
    }
};

// ---------------------------------------------------------------------------
// Layout metrics – percentage-based (1000x700 design reference)
// ---------------------------------------------------------------------------
struct LayoutMetrics {
    int winW = 1000, winH = 700;
    double uiScale = 1.0;
    double dpiScaleX = 1.0, dpiScaleY = 1.0;

    double wPct(double px) const { return winW * (px / 1000.0); }
    double hPct(double px) const { return winH * (px / 700.0); }
    double pctW(double p) const { return winW * p; }
    double pctH(double p) const { return winH * p; }

    double topBarH() const { return pctH(0.04); }       // 28/700
    // Toolbar removed – kept for compat as 0
    double toolBarH() const { return 0; }
    double statusH() const { return pctH(0.0314286); } // 22/700
    double rightPanelW() const { return pctW(0.27); }  // 270/1000
    double leftPanelW() const { return pctW(0.19); }   // 190/1000 – new left toolbox

    double scaledText(double base) const { return base * uiScale; }
    double uiPx(double v) const { return hPct(v); }

    double canvasX() const { return leftPanelW(); }
    double canvasY() const { return statusH(); }
    double canvasW() const { return winW - leftPanelW() - rightPanelW(); }
    double canvasH() const { return winH - topBarH() - statusH(); }
    double rightPanelX0() const { return winW - rightPanelW(); }
    double leftPanelX0() const { return 0; }
    double leftPanelX1() const { return leftPanelW(); }
    double topBarY0() const { return winH - topBarH(); }
    double toolBarY0() const { return winH - topBarH(); } // no toolbar gap
};

// ---------------------------------------------------------------------------
// Editor domain types (shared between Editor and UI)
// ---------------------------------------------------------------------------
enum class SelType { None, Part, Joint, Thruster, MultiPart };
enum class Tool { Select, AddBox, AddCircle, AddJoint, AddThruster };
enum class OpenMenu { None, File, Edit, Simulate, View, Add };

struct SimParams {
    int population = 50;
    double duration = 7.0;
    double timeStep = 1.0/60.0;
    double gravityY = -9.81;
    double mutationChance = 0.15;
    double percentBreeding = 0.3;
    double breedingPoolPct = 0.5;
    bool elitism = true;
    bool useEvolution = false;
    int generations = 30;
    double maxMotorSpeed = 8.0;
    double maxForce = 60.0;

    EvolutionConfig toEvolutionConfig() const {
        EvolutionConfig c;
        c.population = population;
        c.duration = duration;
        c.timeStep = timeStep;
        c.gravity = Vec2(0, gravityY);
        c.mutationChance = mutationChance;
        c.percentBreeding = percentBreeding;
        c.breedingPoolPercentage = breedingPoolPct;
        c.elitism = elitism;
        c.generations = generations;
        c.useSineBlend = !useEvolution;
        return c;
    }
};

// ---------------------------------------------------------------------------
// Theme colours
// ---------------------------------------------------------------------------
namespace Theme {
    // top bar / panels
    constexpr double PanelBgR = 0.13, PanelBgG = 0.14, PanelBgB = 0.18;
    constexpr double PanelBorderR = 0.22, PanelBorderG = 0.23, PanelBorderB = 0.28;
    // buttons
    constexpr double BtnBgR = 0.18, BtnBgG = 0.20, BtnBgB = 0.26;
    constexpr double BtnHoverR = 0.24, BtnHoverG = 0.26, BtnHoverB = 0.34;
    constexpr double BtnActiveR = 0.24, BtnActiveG = 0.55, BtnActiveB = 0.35;
    constexpr double BtnBorderR = 0.35, BtnBorderG = 0.37, BtnBorderB = 0.45;
    // text field
    constexpr double FieldBgR = 0.11, FieldBgG = 0.12, FieldBgB = 0.15;
    constexpr double FieldActiveR = 0.15, FieldActiveG = 0.18, FieldActiveB = 0.22;
    constexpr double FieldBorderR = 0.32, FieldBorderG = 0.33, FieldBorderB = 0.38;
    constexpr double FieldActiveBorderR = 0.40, FieldActiveBorderG = 0.65, FieldActiveBorderB = 0.90;
}

} // namespace mech
