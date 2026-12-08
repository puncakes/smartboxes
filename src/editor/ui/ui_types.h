#pragma once
#include <string>
#include <vector>
#include "mech_math.h"
#include "evolution/evolution_config.h"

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
// Design system — consistent spacing + typography (700p reference)
// Spacing based on 4px grid, typography ~13px base
// ---------------------------------------------------------------------------
namespace Style {
    // Gaps (reference px at 1000x700) – use LayoutMetrics::gap* helpers
    constexpr double GapXS = 4;
    constexpr double GapS  = 8;
    constexpr double GapM  = 12;
    constexpr double GapL  = 16;
    constexpr double GapXL = 20;
    constexpr double Gap2XL= 24;

    // Font scales – these map to ~11/12/13.5/14.5/16px at uiScale=1
    constexpr double FontTiny   = 1.10; // captions, hints
    constexpr double FontSmall  = 1.22; // labels, values
    constexpr double FontBody   = 1.32; // button text, list rows
    constexpr double FontMedium = 1.42; // section headers
    constexpr double FontTitle  = 1.52; // panel titles

    // Field / row metrics
    constexpr double FieldH = 17;
    constexpr double RowH   = 17;
    constexpr double HeaderH= 17;
    constexpr double ItemH  = 24;
}

// ---------------------------------------------------------------------------
// Layout metrics – percentage-based (1000x700 design reference)
// ---------------------------------------------------------------------------
struct LayoutMetrics {
    int winW = 1000, winH = 700;
    double uiScale = 1.0;
    double dpiScaleX = 1.0, dpiScaleY = 1.0;
    // Side panels: width as a fraction of the window width (user-adjustable by
    // dragging their inner edge), or a thin strip when collapsed.
    double leftFrac = 0.19, rightFrac = 0.27;
    bool leftCollapsed = false, rightCollapsed = false;

    double wPct(double px) const { return winW * (px / 1000.0); }
    double hPct(double px) const { return winH * (px / 700.0); }
    double pctW(double p) const { return winW * p; }
    double pctH(double p) const { return winH * p; }

    double topBarH() const { return pctH(0.04); }       // 28/700
    // Toolbar removed – kept for compat as 0
    double toolBarH() const { return 0; }
    double statusH() const { return pctH(0.0314286); } // 22/700
    double collapsedPanelW() const { return hPct(22); }  // strip holding the expand button
    double rightPanelW() const { return rightCollapsed ? collapsedPanelW() : pctW(rightFrac); }
    double leftPanelW() const { return leftCollapsed ? collapsedPanelW() : pctW(leftFrac); }
    double panelButtonSize() const { return hPct(16); }  // collapse/expand button

    double scaledText(double base) const { return base * uiScale; }
    double uiPx(double v) const { return hPct(v); }

    // Style helpers — consistent spacing / typography
    double gapXS()  const { return hPct(Style::GapXS); }
    double gapS()   const { return hPct(Style::GapS); }
    double gapM()   const { return hPct(Style::GapM); }
    double gapL()   const { return hPct(Style::GapL); }
    double gapXL()  const { return hPct(Style::GapXL); }
    double gap2XL() const { return hPct(Style::Gap2XL); }
    double fontTiny()   const { return scaledText(Style::FontTiny); }
    double fontSmall()  const { return scaledText(Style::FontSmall); }
    double fontBody()   const { return scaledText(Style::FontBody); }
    double fontMedium() const { return scaledText(Style::FontMedium); }
    double fontTitle()  const { return scaledText(Style::FontTitle); }
    // field/row heights in current window space
    double fieldH() const { return hPct(Style::FieldH); }
    double rowH()   const { return hPct(Style::RowH); }
    double headerH()const { return hPct(Style::HeaderH); }
    double itemH()  const { return hPct(Style::ItemH); }

    double canvasX() const { return leftPanelW(); }
    double canvasY() const { return statusH(); }
    double canvasW() const { return winW - leftPanelW() - rightPanelW(); }
    double canvasH() const { return winH - topBarH() - statusH(); }
    double rightPanelX0() const { return winW - rightPanelW(); }
    double leftPanelX0() const { return 0; }
    double leftPanelX1() const { return leftPanelW(); }
    double topBarY0() const { return winH - topBarH(); }
    double toolBarY0() const { return winH - topBarH(); } // no toolbar gap
    // Right panel: tab strip ([Properties] [Render]) then the active tab's content
    double rightTabH() const { return hPct(22); }
    double rightContentTop() const { return toolBarY0() - rightTabH(); }
};

// ---------------------------------------------------------------------------
// Editor domain types (shared between Editor and UI)
// ---------------------------------------------------------------------------
enum class SelType { None, Part, Joint, Thruster, Sensor, RaySensor, Scanner, MultiPart };
enum class Tool { Select, AddBox, AddCircle, AddJoint, AddThruster, AddSensor, AddRaySensor,
                  AddCapsule, AddPolygon, AddPiston, AddWheel, AddScanner, AddJumpPad, PlacePreset };
enum class OpenMenu { None, File, Edit, Simulate, View, Terrain, Add };
enum class RightTab { Robot, Train, Terrain, Render };

struct SimParams {
    int population = 50;
    double duration = 7.0;
    double timeStep = 1.0/60.0;
    double gravityY = -9.81;
    double mutationChance = 1.0;
    double percentBreeding = 0.7;
    double breedingPoolPct = 0.5;
    bool elitism = true;
    int generations = 30;
    double maxMotorSpeed = 8.0;
    double maxForce = 60.0;

    EvoStrategyType strategy = EvoStrategyType::NEAT;

    // OpenAI-ES specific UI state
    double esLearningRate = 0.02;
    double esSigma = 0.02;
    double esWeightDecay = 0.005;
    bool esMirrored = true;
    bool esUseAdam = true;
    bool esRankNorm = true;
    int esHiddenSize = 32;

    FitnessConfig fitness;

    EvolutionConfig toEvolutionConfig() const {
        EvolutionConfig c;
        c.strategy = strategy;
        c.population = population;
        c.duration = duration;
        c.timeStep = timeStep;
        c.gravity = Vec2(0, gravityY);
        c.neat.mutationChance = mutationChance;
        c.neat.percentBreeding = percentBreeding;
        c.neat.breedingPoolPercentage = breedingPoolPct;
        c.neat.elitism = elitism;
        c.generations = generations;
        c.es.learningRate = esLearningRate;
        c.es.sigma = esSigma;
        c.es.weightDecay = esWeightDecay;
        c.es.mirroredSampling = esMirrored;
        c.es.useAdam = esUseAdam;
        c.es.rankNormalization = esRankNorm;
        c.es.hiddenSize = esHiddenSize;
        c.fitness = fitness;
        // ES population must be even when mirrored
        if (c.strategy == EvoStrategyType::OpenAI_ES && c.es.mirroredSampling && (c.population % 2 == 1))
            c.population++;
        return c;
    }
};

// ---------------------------------------------------------------------------
// Theme colours — softened, less saturated for compact UI
// ---------------------------------------------------------------------------
namespace Theme {
    // panels
    constexpr double PanelBgR = 0.13, PanelBgG = 0.14, PanelBgB = 0.175;
    constexpr double PanelBg2R= 0.155, PanelBg2G=0.16, PanelBg2B=0.195;
    constexpr double PanelBorderR = 0.215, PanelBorderG = 0.225, PanelBorderB = 0.27;
    constexpr double SubBorderR = 0.20, SubBorderG = 0.205, SubBorderB = 0.245;
    // buttons
    constexpr double BtnBgR = 0.175, BtnBgG = 0.185, BtnBgB = 0.23;
    constexpr double BtnHoverR = 0.215, BtnHoverG = 0.225, BtnHoverB = 0.285;
    constexpr double BtnActiveR = 0.205, BtnActiveG = 0.48, BtnActiveB = 0.33;
    constexpr double BtnBorderR = 0.30, BtnBorderG = 0.315, BtnBorderB = 0.37;
    // text field
    constexpr double FieldBgR = 0.12, FieldBgG = 0.125, FieldBgB = 0.155;
    constexpr double FieldActiveR = 0.15, FieldActiveG = 0.165, FieldActiveB = 0.205;
    constexpr double FieldBorderR = 0.28, FieldBorderG = 0.29, FieldBorderB = 0.33;
    constexpr double FieldActiveBorderR = 0.36, FieldActiveBorderG = 0.52, FieldActiveBorderB = 0.78;
}

} // namespace mech
