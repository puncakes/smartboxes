#include "editor/ui/ui_properties_panel.h"
#include "editor/ui/library_layout.h"
#include "editor/ui/ui_help.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "render/renderer.h"
#include "editor/editor.h"
#include "robot/robot_design.h"
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <GLFW/glfw3.h>

namespace mech {

PropertiesLayout::Layout PropertiesPanel::layout(const LayoutMetrics& lm, Editor& editor, RightTab tab) {
    double& scroll = _scroll[tabIndex(tab)];
    auto lyt = PropertiesLayout::build(lm, editor, tab, scroll, _collapsed);
    const double maxScroll = std::max(0.0, lyt.contentH - lyt.clip.h);
    if (scroll > maxScroll) {  // content shrank (collapse, resize, selection change)
        scroll = maxScroll;
        lyt = PropertiesLayout::build(lm, editor, tab, scroll, _collapsed);
    }
    return lyt;
}

bool PropertiesPanel::handleScroll(double yoff, const LayoutMetrics& lm, Editor& editor, RightTab tab) {
    _scroll[tabIndex(tab)] = std::max(0.0, _scroll[tabIndex(tab)] - yoff * lm.rowH() * 2.0);
    layout(lm, editor, tab);  // clamps
    return true;
}

// Icon colour of a structure-list row: the matching library item's colour.
static Color rowIcon(const Editor& editor, SelType t, int id) {
    switch (t) {
        case SelType::Part: {
            auto* p = editor.getDesign() ? editor.getDesign()->findPart(id) : nullptr;
            static const char* kShapeId[] = {"box", "circle", "capsule", "polygon"};
            return libraryItemColor(p ? kShapeId[p->shape] : "box");
        }
        case SelType::Joint: {
            auto* j = editor.getDesign() ? editor.getDesign()->findJoint(id) : nullptr;
            return libraryItemColor(!j || j->type == DesignJoint::Type::Hinge ? "joint"
                                    : j->type == DesignJoint::Type::Piston    ? "piston"
                                                                              : "wheel");
        }
        case SelType::Scanner: return libraryItemColor("scanner");
        case SelType::Thruster: return libraryItemColor("thruster");
        case SelType::Sensor: return libraryItemColor("contact_sensor");
        case SelType::RaySensor: return libraryItemColor("ray_sensor");
        default: return Color{0.6, 0.6, 0.6};
    }
}

void PropertiesPanel::render(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, RightTab tab) {
    double px = layout.rightPanelX0();
    auto lyt = this->layout(layout, editor, tab);
    const auto [mx, uiY] = ui::mousePos(renderer, layout.winH);

    for (auto& h : lyt.headers) {
        const bool hov = !h.id.empty() && h.bgRect.contains(mx, uiY);
        drawUIRect(renderer, h.bgRect, Color{hov ? 0.23 : 0.19, hov ? 0.24 : 0.20, hov ? 0.32 : 0.27});
        ui::drawLabel(renderer, h.textX, h.textY, layout.fontMedium(), h.text, Color{0.9, 0.92, 0.98});
    }
    for (auto& s : lyt.statics) {
        double sc = s.fontScale != 0 ? s.fontScale : layout.fontBody();
        ui::drawLabel(renderer, s.x, s.y, sc, ui::fitText(s.text, sc, px + layout.rightPanelW() - s.x - layout.wPct(6)),
                      s.color);
    }
    for (auto& ln : lyt.lines) {
        drawUILine(renderer, ln.x0, ln.y0, ln.x1, ln.y1, ln.color);
    }
    for (auto& f : lyt.fields) {
        bool active =
            editor.isEditingField() && editor.getEditFieldName() == f.name && editor.getEditPartId() == f.partId;
        ui::drawTextField(renderer, f.rect, f.value, active ? editor.fieldEdit() : nullptr, layout.winH,
                          layout.uiScale);
        if (f.name == "multiMass") {
            drawText(renderer, px + layout.wPct(100) + layout.wPct(4), f.labelY + layout.hPct(2), layout.fontTiny(),
                     "(set all)", Color{0.5, 0.51, 0.55});
        }
    }
    for (auto& r : lyt.rows) {
        const bool sel = editor.getSelType() == r.type && editor.getSelId() == r.id;
        const bool under = r.rect.contains(mx, uiY);
        if (under) editor.setUiHover(r.type, r.id);  // highlights the item in the canvas
        const bool canvasHov = editor.canvasHoverType() == r.type && editor.canvasHoverId() == r.id;
        const bool hov = under || sel || canvasHov;
        if (hov) drawUIRect(renderer, r.rect, Color{sel ? 0.28 : 0.20, sel ? 0.35 : 0.21, sel ? 0.45 : 0.28});
        drawUIRect(renderer, r.rect.x + layout.wPct(2), r.rect.y + layout.hPct(3), layout.wPct(8), layout.hPct(8),
                   rowIcon(editor, r.type, r.id));
        const double fs = layout.fontSmall();
        drawText(renderer, r.rect.x + layout.wPct(14), r.rect.y + layout.hPct(4), fs,
                 ui::fitText(r.displayLabel, fs, r.rect.w - layout.wPct(16)), Color{hov ? 0.95 : 0.78, 0.78, 0.80});
    }

    // Draw buttons
    for (auto& b : lyt.buttons) {
        bool highlighted = false;
        if (b.id.rfind("act:", 0) == 0) {
            highlighted = editor.designActionOn(b.id.substr(4));
        } else if (b.id == "jointMotorToggle") {
            auto* j = editor.getDesign() ? editor.getDesign()->findJoint(editor.getSelId()) : nullptr;
            highlighted = j ? j->motorEnabled : false;
        } else if (b.id == "jointLimitToggle") {
            auto* j = editor.getDesign() ? editor.getDesign()->findJoint(editor.getSelId()) : nullptr;
            highlighted = j ? j->limitEnabled : false;
        } else if (b.id == "selfCollisionToggle") {
            highlighted = editor.getDesign() && editor.getDesign()->selfCollision;
        } else if (b.id == "terrainRandomToggle") {
            highlighted = editor.terrainRandomize();
        } else if (b.id == "rayWorldToggle") {
            auto* rs = editor.getDesign() ? editor.getDesign()->findRaySensor(editor.getSelId()) : nullptr;
            highlighted = rs ? rs->worldAligned : false;
        } else if (b.id == "terrainEditToggle") {
            highlighted = editor.terrainEditMode();
        } else if (b.id == "strategyToggle") {
            auto* sp = editor.getSimParams();
            highlighted = sp && sp->strategy == EvoStrategyType::OpenAI_ES;
        } else if (b.id == "elitismToggle") {
            auto* sp = editor.getSimParams();
            highlighted = sp ? sp->elitism : false;
        } else if (b.id == "esMirroredToggle") {
            auto* sp = editor.getSimParams();
            highlighted = sp ? sp->esMirrored : false;
        } else if (b.id == "esAdamToggle") {
            auto* sp = editor.getSimParams();
            highlighted = sp ? sp->esUseAdam : false;
        } else if (b.id == "esRankNormToggle") {
            auto* sp = editor.getSimParams();
            highlighted = sp ? sp->esRankNorm : false;
        }
        ui::drawButton(renderer, b.rect, b.label, highlighted, layout.uiScale, layout.winH);
    }

    // Help tooltip for the text field (or its label) or button under the mouse,
    // after a short delay. Keys: "f:<field name>" / "b:<button id>".
    std::string hovered;
    double tipX = mx, tipY = uiY;
    if (!editor.uiModalOpen()) {
        for (auto& f : lyt.fields) {
            const UIRect row{f.labelX, f.rect.y, f.rect.x + f.rect.w - f.labelX, f.rect.h};
            if (row.contains(mx, uiY)) {
                hovered = "f:" + f.name;
                break;
            }
        }
        if (hovered.empty())
            for (auto& b : lyt.buttons)
                if (b.rect.contains(mx, uiY)) {
                    hovered = "b:" + b.id;
                    break;
                }
    }
    // --screenshot-tooltip NAME: a field name, or a button id.
    bool forced = false;
    if (!editor.debugTooltipField.empty()) {
        const std::string& want = editor.debugTooltipField;
        for (auto& f : lyt.fields)
            if (f.name == want) {
                hovered = "f:" + want;
                tipX = f.rect.x + f.rect.w * 0.5;
                tipY = f.rect.y + f.rect.h * 0.5;
                forced = true;
            }
        for (auto& b : lyt.buttons)
            if (!forced && b.id == want) {
                hovered = "b:" + want;
                tipX = b.rect.x + b.rect.w * 0.5;
                tipY = b.rect.y + b.rect.h * 0.5;
                forced = true;
            }
    }
    const double now = glfwGetTime();
    _tip.update(hovered, forced ? -1e9 : now);
    if (_tip.ready(now)) {
        const char* help = hovered[0] == 'f' ? fieldHelp(hovered.substr(2)) : buttonHelp(hovered.substr(2));
        if (help)
            ui::drawTooltip(renderer, tipX, tipY, layout.winW, layout.winH, help, layout.fontSmall(), layout.uiScale);
    }
}

bool PropertiesPanel::handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                                        const LayoutMetrics& layout, RightTab tab) {
    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return false;
    double uiY = layout.winH - my;
    double px = layout.rightPanelX0();
    if (mx < px) return false;

    auto lyt = this->layout(layout, editor, tab);
    for (auto& h : lyt.headers) {
        if (!h.id.empty() && h.bgRect.contains(mx, uiY)) {
            _collapsed[h.id] = h.open;  // toggle
            this->layout(layout, editor, tab);  // re-clamp scroll
            return true;
        }
    }
    // While a run is shown only run-related buttons work (sessions, Skills & Sessions, save best).
    const bool running = editor.isSimRunning();
    auto runButton = [](const std::string& id) {
        return id.rfind("act:ses:", 0) == 0 || id == "act:skills" || id == "act:saveToTarget" ||
               id.rfind("act:test", 0) == 0;  // the test panel edits keys while driving
    };

    for (auto& f : lyt.fields) {
        if (running) break;
        if (f.rect.contains(mx, uiY)) {
            bool alreadyActive =
                editor.isEditingField() && editor.getEditFieldName() == f.name && editor.getEditPartId() == f.partId;
            if (!alreadyActive) editor.beginEditField(f.name, f.value, f.partId, false);
            editor.fieldEdit()->mouseDown(f.rect, mx, layout.fontSmall(), alreadyActive && (mods & GLFW_MOD_SHIFT));
            return true;
        }
    }
    for (auto& r : lyt.rows) {
        if (running) break;
        if (r.rect.contains(mx, uiY)) {
            editor.select(r.type, r.id);
            return true;
        }
    }
    for (auto& b : lyt.buttons) {
        if (running && !runButton(b.id)) continue;
        if (b.rect.contains(mx, uiY)) {
            if (b.id.rfind("act:", 0) == 0) {
                editor.designAction(b.id.substr(4));
                return true;
            } else if (b.id == "strategyToggle") {
                auto* sp = editor.getSimParams();
                if (sp)
                    sp->strategy =
                        (sp->strategy == EvoStrategyType::NEAT ? EvoStrategyType::OpenAI_ES : EvoStrategyType::NEAT);
                return true;
            } else if (b.id == "elitismToggle") {
                auto* sp = editor.getSimParams();
                if (sp) sp->elitism = !sp->elitism;
                return true;
            } else if (b.id == "esMirroredToggle") {
                auto* sp = editor.getSimParams();
                if (sp) sp->esMirrored = !sp->esMirrored;
                return true;
            } else if (b.id == "esAdamToggle") {
                auto* sp = editor.getSimParams();
                if (sp) sp->esUseAdam = !sp->esUseAdam;
                return true;
            } else if (b.id == "esRankNormToggle") {
                auto* sp = editor.getSimParams();
                if (sp) sp->esRankNorm = !sp->esRankNorm;
                return true;
            } else if (b.id == "jointLimitToggle") {
                auto* j = editor.getDesign() ? editor.getDesign()->findJoint(editor.getSelId()) : nullptr;
                if (j) j->limitEnabled = !j->limitEnabled;
                return true;
            } else if (b.id == "selfCollisionToggle") {
                if (auto* d = editor.getDesign()) d->selfCollision = !d->selfCollision;
                return true;
            } else if (b.id == "rayWorldToggle") {
                auto* s = editor.getDesign() ? editor.getDesign()->findRaySensor(editor.getSelId()) : nullptr;
                if (s) s->worldAligned = !s->worldAligned;
                return true;
            } else if (b.id == "terrainTypeCycle") {
                const TerrainDesign& t = editor.terrain();
                int cur = t.generator.enabled ? (int)t.generator.type : (int)TerrainGenType::Flat;
                editor.setTerrainType((TerrainGenType)((cur + 1) % kTerrainGenTypeCount));
                return true;
            } else if (b.id == "openFitness") {
                editor.showFitnessEditor();
                return true;
            } else if (b.id == "clearSeed") {
                editor.clearNetwork();
                return true;
            } else if (b.id == "terrainEditToggle") {
                editor.toggleTerrainEdit();
                return true;
            } else if (b.id == "addObstacle") {
                editor.addTerrainObstacle();
                return true;
            } else if (b.id == "addFinish") {
                editor.addTerrainFinish();
                return true;
            } else if (b.id == "terrainRandomToggle") {
                editor.toggleTerrainRandomize();
                return true;
            } else if (b.id == "terrainNewSeed") {
                editor.newTerrainSeed();
                return true;
            } else if (b.id == "toggleShape") {
                editor.togglePartShape(editor.getSelId());
                return true;
            } else if (b.id == "jointMotorToggle") {
                auto* j = editor.getDesign() ? editor.getDesign()->findJoint(editor.getSelId()) : nullptr;
                if (j) j->motorEnabled = !j->motorEnabled;
                return true;
            } else if (b.id.rfind("delete", 0) == 0) {
                editor.deleteSelected();
                return true;
            }
        }
    }
    // Click in right panel but not on interactive element still consumes
    return true;
}

}  // namespace mech
