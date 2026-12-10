#pragma once
#include <string>
#include <vector>
#include "mech_math.h"
#include "evolution/evolution_config.h"

namespace mech {

// ---------------------------------------------------------------------------
// Geometry helpers for UI
// ---------------------------------------------------------------------------
// RGBA colour, components 0..1.
struct Color {
    double r = 0, g = 0, b = 0, a = 1.0;
    constexpr Color withAlpha(double alpha) const { return Color{r, g, b, alpha}; }
};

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
    double statusH() const { return pctH(0.0314286); } // 22/700
    double collapsedPanelW() const { return hPct(22); }  // strip holding the expand button
    double rightPanelW() const { return rightCollapsed ? collapsedPanelW() : pctW(rightFrac); }
    double leftPanelW() const { return leftCollapsed ? collapsedPanelW() : pctW(leftFrac); }
    double panelButtonSize() const { return hPct(16); }  // collapse/expand button

    double scaledText(double base) const { return base * uiScale; }

    // Style helpers — consistent spacing / typography
    double gapXS()  const { return hPct(Style::GapXS); }
    double gapS()   const { return hPct(Style::GapS); }
    double gapM()   const { return hPct(Style::GapM); }
    double gapL()   const { return hPct(Style::GapL); }
    double gapXL()  const { return hPct(Style::GapXL); }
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
    double topBarY0() const { return winH - topBarH(); }
    // Right panel: tab strip ([Properties] [Render]) then the active tab's content
    double rightTabH() const { return hPct(22); }
    double rightContentTop() const { return topBarY0() - rightTabH(); }
};

// ---------------------------------------------------------------------------
// Editor domain types (shared between Editor and UI)
// ---------------------------------------------------------------------------
// Subsystem: a controller (id = subsystem id, 0 = main), selected from the Robot tab.
enum class SelType { None, Part, Joint, Thruster, Sensor, RaySensor, Scanner, MultiPart, Subsystem };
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

    EvoStrategyType strategy = EvoStrategyType::OpenAI_ES;   // default for new runs

    // OpenAI-ES specific UI state
    double esLearningRate = 0.02;
    double esSigma = 0.1;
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
        // ES population must be even when mirrored (applied here, not stored)
        if (c.strategy == EvoStrategyType::OpenAI_ES && c.es.mirroredSampling && (c.population % 2 == 1))
            c.population++;
        return c;
    }
    // Inverse of toEvolutionConfig for the training fields (not gravity/fitness).
    void setTraining(const EvolutionConfig& c) {
        strategy = c.strategy;
        population = c.population;
        duration = c.duration;
        timeStep = c.timeStep;
        generations = c.generations;
        mutationChance = c.neat.mutationChance;
        percentBreeding = c.neat.percentBreeding;
        breedingPoolPct = c.neat.breedingPoolPercentage;
        elitism = c.neat.elitism;
        esLearningRate = c.es.learningRate;
        esSigma = c.es.sigma;
        esWeightDecay = c.es.weightDecay;
        esMirrored = c.es.mirroredSampling;
        esUseAdam = c.es.useAdam;
        esRankNorm = c.es.rankNormalization;
        esHiddenSize = c.es.hiddenSize;
    }
};

// ---------------------------------------------------------------------------
// Theme colours — softened, less saturated for compact UI
// ---------------------------------------------------------------------------
namespace Theme {
    // panels
    constexpr Color PanelBg{0.13, 0.14, 0.175};
    constexpr Color PanelBg2{0.155, 0.16, 0.195};
    constexpr Color PanelBorder{0.215, 0.225, 0.27};
    constexpr Color SubBorder{0.20, 0.205, 0.245};
    constexpr Color Divider{0.25, 0.26, 0.32};
    // dialogs
    constexpr Color DialogBg{0.16, 0.17, 0.22};
    constexpr Color DialogBorder{0.30, 0.31, 0.38};
    // buttons
    constexpr Color BtnBg{0.175, 0.185, 0.23};
    constexpr Color BtnHover{0.215, 0.225, 0.285};
    constexpr Color BtnActive{0.205, 0.48, 0.33};
    constexpr Color BtnBorder{0.30, 0.315, 0.37};
    // text field
    constexpr Color FieldBg{0.12, 0.125, 0.155};
    constexpr Color FieldActive{0.15, 0.165, 0.205};
    constexpr Color FieldBorder{0.28, 0.29, 0.33};
    constexpr Color FieldActiveBorder{0.36, 0.52, 0.78};
    // text, brightest to dimmest
    constexpr Color TitleText{0.95, 0.96, 0.98};      // panel / dialog titles
    constexpr Color SelectionTitle{0.95, 0.96, 0.85}; // name of the selected item
    constexpr Color SubheadText{0.85, 0.86, 0.92};    // sub-section headings
    constexpr Color LabelText{0.7, 0.71, 0.76};       // field labels
    constexpr Color CaptionText{0.6, 0.62, 0.68};     // column headers, captions
    constexpr Color MutedText{0.55, 0.56, 0.62};      // notes, status info
    constexpr Color HintText{0.5, 0.51, 0.57};        // empty-state hints
    constexpr Color ActiveText{0.55, 0.92, 0.55};     // in effect right now (test keys)
}

} // namespace mech
