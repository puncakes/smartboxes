// Skills & Sessions window: manage and train the networks of one controller, and watch / control
// every background training session. This file draws the window and handles its input; the
// geometry comes from ui_skill_trainer_layout.cpp.
#include "editor/ui/ui_skill_trainer.h"
#include "editor/ui/ui_help.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "editor/editor.h"
#include "robot/robot_brain.h"
#include "render/renderer.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include "editor/ui/ui_skill_trainer_style.h"

namespace mech {

using namespace skilltrainer;
using ui::fitText;

void SkillTrainer::hide() {
    _visible = false;
    _armed.clear();
    cancelEdit();
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

void SkillTrainer::render(Renderer& r, const LayoutMetrics& lm, Editor& editor) {
    if (!_visible) return;
    Geometry g = build(lm, editor);
    const UIRect& d = g.dialog;
    const auto [mx, uiY] = ui::mousePos(r, lm.winH);

    drawUIRect(r, 0, 0, lm.winW, lm.winH, Color{0, 0, 0, 0.45});
    drawUIRect(r, d, Theme::DialogBg);
    drawUIRectOutline(r, d, Theme::DialogBorder);
    for (auto& [rect, c] : g.fills) drawUIRect(r, rect, c);
    drawUIRectOutline(r, g.netList, Theme::SubBorder);
    drawUIRectOutline(r, g.sesList, Theme::SubBorder);
    drawUIRectOutline(r, g.right, Theme::SubBorder);

    // Session view (world drawing; restores the UI projection).
    if (g.viewSession >= 0) {
        drawUIRect(r, g.view, Color{0.07, 0.08, 0.10});
        if (!g.viewEmpty) editor.slots().drawSessionView(g.viewSession, _replay, g.view);
        if (g.viewEmpty) {
            const std::string t = "Starting...";
            drawText(r, g.view.x + (g.view.w - measureText(t, lm.fontBody())) * 0.5, g.view.y + g.view.h * 0.5,
                     lm.fontBody(), t, Theme::HintText);
        }
        drawUIRectOutline(r, g.view, Theme::SubBorder);

        // Progress graph: mean (dim) under best (bright), shared y range.
        const UIRect& gr = g.graph;
        drawUIRect(r, gr, Color{0.09, 0.10, 0.13});
        drawUIRectOutline(r, gr, Theme::SubBorder);
        const size_t n = g.history.size();
        if (n >= 2) {
            double lo = 1e300, hi = -1e300;
            for (auto& h : g.history) {
                lo = std::min({lo, h.best, h.mean});
                hi = std::max({hi, h.best, h.mean});
            }
            if (hi - lo < 1e-9) {
                hi += 0.5;
                lo -= 0.5;
            }
            const double p = 3.0, x0 = gr.x + p, w = gr.w - 2 * p, y0 = gr.y + p, h = gr.h - 2 * p;
            auto X = [&](size_t i) { return x0 + w * i / (n - 1); };
            auto Y = [&](double v) { return y0 + h * (v - lo) / (hi - lo); };
            if (lo < 0 && hi > 0) drawUILine(r, x0, Y(0), x0 + w, Y(0), Color{0.25, 0.26, 0.30});
            for (size_t i = 1; i < n; ++i)
                drawUILine(r, X(i - 1), Y(g.history[i - 1].mean), X(i), Y(g.history[i].mean), Color{0.45, 0.50, 0.62});
            for (size_t i = 1; i < n; ++i)
                drawUILine(r, X(i - 1), Y(g.history[i - 1].best), X(i), Y(g.history[i].best), kGood);
            const double ft = lm.fontTiny();
            drawText(r, gr.x + 4, gr.y + gr.h - 7 * ft - 3, ft, "best " + formatFixed(hi), Theme::MutedText);
            drawText(r, gr.x + 4, gr.y + 3, ft, formatFixed(lo), Theme::MutedText);
            const std::string leg = "green: best   grey: mean";
            drawText(r, gr.x + gr.w - measureText(leg, ft) - 4, gr.y + gr.h - 7 * ft - 3, ft, leg, Theme::HintText);
        } else {
            const std::string t = "Fitness per generation appears here after the first generations.";
            drawText(r, gr.x + 6, gr.y + (gr.h - 7 * lm.fontTiny()) * 0.5, lm.fontTiny(), t, Theme::HintText);
        }
    }

    for (auto& t : g.texts) drawText(r, t.x, t.y, t.scale, t.text, t.color);

    std::string hovered;
    const double fs = lm.fontSmall();
    for (auto& w : g.widgets) {
        const bool hov = w.rect.contains(mx, uiY) && w.enabled;
        if (hov)
            hovered = (w.id == "remove" && w.on)         ? "removeConfirm"
                      : (w.id == "resetNet" && w.on)     ? "resetNetConfirm"
                      : (w.id == "closeSession" && w.on) ? "closeConfirm"
                                                         : w.id;
        const Color dimmed{0.42, 0.43, 0.48};
        switch (w.kind) {
            case Kind::Row: {
                if (w.on)
                    drawUIRect(r, w.rect, kSelBg);
                else if (hov)
                    drawUIRect(r, w.rect, kHoverBg);
                const double ty = w.rect.y + (w.rect.h - 7 * fs) * 0.5;
                const double rw = w.right.empty() ? 0 : measureText(w.right, lm.fontTiny());
                drawText(r, w.rect.x + 6, ty, fs, fitText(w.label, fs, w.rect.w - rw - 18),
                         w.on ? Theme::TitleText : w.labelColor);
                if (!w.right.empty())
                    drawText(r, w.rect.x + w.rect.w - rw - 6, w.rect.y + (w.rect.h - 7 * lm.fontTiny()) * 0.5,
                             lm.fontTiny(), w.right, w.rightColor);
                break;
            }
            case Kind::Field:
                ui::drawTextField(r, w.rect, w.label, w.on ? &_edit : nullptr, lm.winH, lm.uiScale);
                if (!w.enabled) drawUIRect(r, w.rect, Color{0.16, 0.17, 0.22, 0.6});
                break;
            case Kind::Check: {
                const UIRect& b = w.rect;
                drawUIRect(r, b, hov ? Theme::FieldActive : Theme::FieldBg);
                drawUIRectOutline(r, b, w.enabled ? Theme::FieldBorder : dimmed);
                if (w.on) {
                    const double in = b.w * 0.22;
                    drawUIRect(r, b.x + in, b.y + in, b.w - 2 * in, b.h - 2 * in, Color{0.30, 0.70, 0.45});
                }
                drawText(r, b.x + b.w + 8, b.y + (b.h - 7 * fs) * 0.5, fs, w.label,
                         w.enabled ? Theme::LabelText : dimmed);
                break;
            }
            case Kind::Toggle:
                ui::drawToggle(r, w.rect, w.label, w.on, lm.uiScale, lm.winH);
                if (!w.enabled)
                    drawUIRect(r, w.rect, Color{0.16, 0.17, 0.22, 0.6});
                else if (w.labelColor.r != 0.85)
                    drawUIRectOutline(r, w.rect, w.labelColor);
                break;
            default:
                ui::drawButton(r, w.rect, w.label, w.on, lm.uiScale, lm.winH);
                if (!w.enabled)
                    drawUIRect(r, w.rect, Color{0.16, 0.17, 0.22, 0.6});
                else if (w.labelColor.r != 0.85)
                    drawUIRectOutline(r, w.rect, w.labelColor);
                break;
        }
    }

    // Help strip: what the hovered control does (debug: --screenshot-tooltip ID).
    if (hovered.empty() && !editor.screenshots().tooltipField.empty() &&
        skillTrainerHelp(editor.screenshots().tooltipField))
        hovered = editor.screenshots().tooltipField;
    const char* help = hovered.empty() ? nullptr : skillTrainerHelp(hovered);
    drawUIRect(r, g.help, Color{0.12, 0.13, 0.16});
    const std::string line = help ? help
                                  : "Select a network to set it up and train it, or a session to watch and control it. "
                                    "Esc closes; sessions keep training.";
    drawText(r, g.help.x + 8, g.help.y + (g.help.h - 7 * lm.fontTiny()) * 0.5, lm.fontTiny(),
             fitText(line, lm.fontTiny(), g.help.w - 16), help ? Color{0.80, 0.84, 0.92} : Theme::HintText);

    // Scroll hints
    auto more = [&](const UIRect& box, int count, int rows) {
        if (count <= rows) return;
        const std::string t = "scroll (" + std::to_string(count) + ")";
        drawText(r, box.x + box.w - measureText(t, lm.fontTiny()) - 4, box.y + 3, lm.fontTiny(), t, Theme::HintText);
    };
    more(g.netList, g.netCount, g.netRows);
    more(g.sesList, g.sesCount, g.sesRows);
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------

const SkillTrainer::Widget* SkillTrainer::hit(const Geometry& g, double mx, double uiY) const {
    for (auto& w : g.widgets)
        if (w.enabled && w.rect.contains(mx, uiY)) return &w;
    return nullptr;
}

void SkillTrainer::beginEdit(const Widget& w) {
    _editId = w.id;
    _editSlot = w.arg;
    _edit.begin(w.label, w.id == "name" ? TextFilter::Any : TextFilter::Numeric, w.id != "name");
}

bool SkillTrainer::editValid() const {
    if (_editId == "name") return !trimmed(_edit.text).empty();
    char* end = nullptr;
    const std::string s = trimmed(_edit.text);
    std::strtod(s.c_str(), &end);
    return !s.empty() && end && *end == '\0';
}

void SkillTrainer::commitEdit(Editor& editor) {
    TrainTarget t;
    if (editing() && parseSlotSpec(_editSlot, t)) {
        if (_editId == "name")
            editor.slots().renameSkill(t, _edit.text);
        else if (editValid())
            editor.slots().setSlotTrainingField(t, _editId, std::strtod(trimmed(_edit.text).c_str(), nullptr));
    }
    cancelEdit();
}

void SkillTrainer::activate(Editor& editor, const Widget& w) {
    const std::string armKey = w.id + w.arg;
    const bool wasArmed = _armed == armKey;
    _armed.clear();
    TrainTarget t;
    const bool slot = parseSlotSpec(w.arg, t);
    const int id = std::atoi(w.arg.c_str());
    if (w.id == "close") {
        hide();
        return;
    }
    if (w.id == "ctrl") {
        const auto ids = editor.design().subsystemIds();
        auto it = std::find(ids.begin(), ids.end(), editor.slots().skillsController());
        editor.slots().setSkillsController((it == ids.end() || it + 1 == ids.end()) ? ids.front() : *(it + 1));
        _sel.clear();
        _netScroll = 0;
        return;
    }
    if (w.id == "net") {
        _sel = "n:" + w.arg;
        return;
    }
    if (w.id == "ses") {
        _sel = "s:" + w.arg;
        return;
    }
    if (w.id == "addSkill") {
        const TrainTarget n = editor.slots().addSkill();
        _sel = "n:" + slotSpec(n);
        return;
    }
    if (w.id == "trainUntrained") {
        editor.slots().trainUntrained();
        return;
    }
    if (w.id == "gotoNet") {
        if (TrainingSession* s = editor.slots().sessions().find(id)) {
            editor.slots().setSkillsController(s->target().subsystem);
            _sel = "n:" + slotSpec(s->target());
        }
        return;
    }
    if (slot) {
        if (w.kind == Kind::Field) {
            beginEdit(w);
            return;
        }
        if (w.id == "fitness") {
            editor.slots().editSlotFitness(t);
            return;
        }
        if (w.id == "terrainDesign") {
            editor.slots().useDesignTerrainForSlot(t);
            return;
        }
        if (w.id == "terrainEditor") {
            editor.slots().useEditorTerrainForSlot(t);
            return;
        }
        if (w.id == "flip") {
            editor.slots().flipSlotTerrain(t);
            return;
        }
        if (w.id == "trainSame") {
            editor.slots().setSlotOwnTraining(t, false);
            return;
        }
        if (w.id == "trainOwn") {
            editor.slots().setSlotOwnTraining(t, true);
            return;
        }
        if (w.id == "trainStrategy") {
            editor.slots().cycleSlotStrategy(t);
            return;
        }
        if (w.id == "trainRandom") {
            editor.slots().toggleSlotTerrainRandomize(t);
            return;
        }
        if (w.id == "resetNet") {
            if (!wasArmed) {
                _armed = armKey;
                return;
            }
            editor.slots().resetSlotNetwork(t);
            return;
        }
        if (w.id == "train" || w.id == "play") {
            if (TrainingSession* s = editor.slots().startSession(t, w.id == "play")) {
                _sel = "s:" + std::to_string(s->id());
                _replay = false;
            }
            return;
        }
        if (w.id == "remove") {
            if (!wasArmed) {
                _armed = armKey;
                return;
            }
            editor.slots().removeSkill(t);
            _sel = "n:" + slotSpec(TrainTarget{t.subsystem, TrainTarget::Role::Master, -1});
            return;
        }
    }
    TrainingSession* s = editor.slots().sessions().find(id);
    if (!s) return;
    if (w.id == "viewLive")
        _replay = false;
    else if (w.id == "viewReplay")
        _replay = true;
    else if (w.id == "pause")
        s->setPaused(!s->paused());
    else if (w.id == "stop")
        editor.slots().stopSession(id);
    else if (w.id == "restart")
        editor.slots().restartSession(id);
    else if (w.id == "fast")
        s->setSpeed(s->speed() == TrainingSession::Speed::Fast ? TrainingSession::Speed::Realtime
                                                               : TrainingSession::Speed::Fast);
    else if (w.id == "autoSave")
        s->setAutoSave(!s->autoSave());
    else if (w.id == "save")
        editor.slots().saveSessionBest(id);
    else if (w.id == "watchMain")
        editor.slots().watchSessionInMain(id);
    else if (w.id == "closeSession") {
        if (!w.right.empty() && !wasArmed) {
            _armed = armKey;
            return;
        }  // unsaved best: confirm
        editor.slots().closeSession(id);
        _sel.clear();
    }
}

bool SkillTrainer::handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                                     const LayoutMetrics& lm) {
    if (!_visible) return false;
    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return true;
    Geometry g = build(lm, editor);
    const double uiY = lm.winH - my;
    const Widget* w = hit(g, mx, uiY);
    if (editing()) {
        if (w && isEditing(*w)) {
            _edit.mouseDown(w->rect, mx, lm.fontSmall(), (mods & GLFW_MOD_SHIFT) != 0);
            return true;
        }
        commitEdit(editor);
        g = build(lm, editor);
        w = hit(g, mx, uiY);
    }
    if (!w) {
        _armed.clear();
        if (!g.dialog.contains(mx, uiY)) hide();  // click outside closes
        return true;
    }
    const Widget copy = *w;  // activate may rebuild the design
    activate(editor, copy);
    if (copy.id == "name" && editing()) _edit.mouseDown(copy.rect, mx, lm.fontSmall(), false);
    return true;
}

bool SkillTrainer::handleKey(Editor& editor, int key, int mods, GLFWwindow* window) {
    if (!_visible) return false;
    if (editing()) {
        switch (_edit.handleKey(window, key, mods)) {
            case TextKeyResult::Commit:
            case TextKeyResult::TabNext:
            case TextKeyResult::TabPrev: commitEdit(editor); break;
            case TextKeyResult::Cancel: cancelEdit(); break;
            case TextKeyResult::Changed: _edit.invalid = !editValid(); break;
            default: break;
        }
        return true;
    }
    if (key == GLFW_KEY_ESCAPE || key == GLFW_KEY_K) hide();
    return true;
}

bool SkillTrainer::handleChar(Editor&, unsigned int cp) {
    if (!_visible) return false;
    if (editing() && _edit.handleChar(cp)) _edit.invalid = !editValid();
    return true;
}

bool SkillTrainer::handleScroll(Editor& editor, double yoff, double mx, double my, const LayoutMetrics& lm) {
    if (!_visible) return false;
    const Geometry g = build(lm, editor);
    const double uiY = lm.winH - my;
    const int step = yoff > 0 ? -1 : (yoff < 0 ? 1 : 0);
    if (g.netList.contains(mx, uiY))
        _netScroll = std::clamp(_netScroll + step, 0, std::max(0, g.netCount - g.netRows));
    else if (g.sesList.contains(mx, uiY))
        _sesScroll = std::clamp(_sesScroll + step, 0, std::max(0, g.sesCount - g.sesRows));
    return true;
}

}  // namespace mech
