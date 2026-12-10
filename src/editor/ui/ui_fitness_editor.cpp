#include "editor/ui/ui_fitness_editor.h"
#include "editor/ui/ui_help.h"
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_text.h"
#include "editor/editor.h"
#include "render/renderer.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cmath>

namespace mech {

namespace {
using ui::fitText;

const char* const kDelayLabel = "Score delay (s)";
const char* const kHandsOffLabel = "Hands-off";
const char* const kRoundsLabel = "Rounds";

bool hasTerm(const FitnessConfig& cfg, FitnessTermType t) {
    for (auto& term : cfg.terms)
        if (term.type == t) return true;
    return false;
}

// Bare tick box (no label), drawn in the term table.
void drawTermCheckbox(Renderer& r, const UIRect& rc, bool on, bool hover) {
    drawUIRect(
        r, rc,
        Color{hover ? 0.16 : Theme::FieldBg.r, hover ? 0.17 : Theme::FieldBg.g, hover ? 0.21 : Theme::FieldBg.b});
    drawUIRectOutline(r, rc, Theme::FieldBorder);
    if (on) {
        double in = rc.w * 0.22;
        drawUIRect(r, rc.x + in, rc.y + in, rc.w - 2 * in, rc.h - 2 * in,
                   Color{Theme::BtnActive.r, Theme::BtnActive.g + 0.15, Theme::BtnActive.b});
    }
}
}  // namespace

// ---------------------------------------------------------------------------
// Geometry (single source for render + hit testing)
// ---------------------------------------------------------------------------
std::vector<FitnessEditor::CatalogRow> FitnessEditor::allCatalogRows() {
    const auto& cat = fitnessTermCatalog();
    std::vector<std::string> categories;
    for (auto& info : cat)
        if (std::find(categories.begin(), categories.end(), info.category) == categories.end())
            categories.push_back(info.category);
    std::vector<CatalogRow> rows;
    for (auto& c : categories) {
        rows.push_back(CatalogRow{-1, true, c, {}});
        for (int i = 0; i < (int)cat.size(); ++i)
            if (c == cat[i].category) rows.push_back(CatalogRow{i, false, std::string("+ ") + cat[i].name, {}});
    }
    return rows;
}

FitnessEditor::Geometry FitnessEditor::build(const LayoutMetrics& lm, const FitnessConfig& cfg) const {
    Geometry g;
    double dw = std::min(lm.wPct(780), lm.winW - lm.wPct(20));
    double dh = std::min(lm.hPct(540), lm.winH - lm.hPct(20));
    g.dialog = UIRect{(lm.winW - dw) * 0.5, (lm.winH - dh) * 0.5, dw, dh};
    const UIRect& d = g.dialog;
    double pad = lm.wPct(14);
    double top = d.y + d.h;

    g.titleY = top - lm.hPct(28);
    g.formulaY = top - lm.hPct(50);
    double listTop = top - lm.hPct(84);
    double listBottom = d.y + lm.hPct(112);
    g.footerHintY = d.y + lm.hPct(96);
    g.noteY = d.y + lm.hPct(22);
    g.rowH = lm.hPct(22);

    double leftW = (d.w - 3 * pad) * 0.64;
    g.termList = UIRect{d.x + pad, listBottom, leftW, listTop - listBottom};
    g.catalog = UIRect{d.x + 2 * pad + leftW, listBottom, d.w - 3 * pad - leftW, listTop - listBottom};

    // --- Active term rows ---
    g.visibleTermRows = std::max(1, (int)(g.termList.h / g.rowH));
    _visibleTermRows = g.visibleTermRows;
    int first = std::clamp(_termScroll, 0, std::max(0, (int)cfg.terms.size() - g.visibleTermRows));
    double fieldH = g.rowH - lm.hPct(6);
    double box = fieldH * 0.85;
    double removeW = lm.wPct(20);
    double paramW = lm.wPct(56);
    double weightW = lm.wPct(62);
    for (int i = first; i < (int)cfg.terms.size() && i < first + g.visibleTermRows; ++i) {
        TermRow tr;
        tr.termIndex = i;
        double y = g.termList.y + g.termList.h - (i - first + 1) * g.rowH;
        tr.row = UIRect{g.termList.x, y, g.termList.w, g.rowH};
        double cy = y + (g.rowH - fieldH) * 0.5;
        tr.toggle = UIRect{g.termList.x + lm.wPct(6), y + (g.rowH - box) * 0.5, box, box};
        double x = g.termList.x + g.termList.w - lm.wPct(4) - removeW;
        tr.remove = UIRect{x, cy, removeW, fieldH};
        x -= lm.wPct(6) + paramW;
        const FitnessTermInfo& info = fitnessTermInfo(cfg.terms[i].type);
        tr.hasParam = info.hasParam;
        tr.hasParam2 = info.hasParam && info.hasParam2();
        tr.param = UIRect{x, cy, paramW, fieldH};
        tr.param2 = UIRect{};
        if (tr.hasParam2) {  // split the param column in two
            double gap = lm.wPct(3);
            double half = (paramW - gap) * 0.5;
            tr.param = UIRect{x, cy, half, fieldH};
            tr.param2 = UIRect{x + half + gap, cy, half, fieldH};
        }
        x -= lm.wPct(6) + weightW;
        tr.weight = UIRect{x, cy, weightW, fieldH};
        g.termRows.push_back(tr);
    }

    // --- Catalog rows (category headers + items) ---
    double catRowH = lm.hPct(18);
    g.visibleCatalogRows = std::max(1, (int)(g.catalog.h / catRowH));
    std::vector<CatalogRow> all = allCatalogRows();
    int cFirst = std::clamp(_catalogScroll, 0, std::max(0, (int)all.size() - g.visibleCatalogRows));
    for (int i = cFirst; i < (int)all.size() && i < cFirst + g.visibleCatalogRows; ++i) {
        CatalogRow r = all[i];
        r.rect = UIRect{g.catalog.x, g.catalog.y + g.catalog.h - (i - cFirst + 1) * catRowH, g.catalog.w, catRowH};
        g.catalogRows.push_back(r);
    }

    // --- Footer controls ---
    double btnH = lm.hPct(24);
    double row1Y = d.y + lm.hPct(52);
    double row2Y = d.y + lm.hPct(14);
    double cbSize = btnH * 0.6;
    g.widgets.push_back({Hit::StopOnFall, 0, UIRect{d.x + pad, row1Y + (btnH - cbSize) * 0.5, cbSize, cbSize}});

    const auto& presets = FitnessConfig::presetNames();
    double presetW = lm.wPct(72);
    double px = d.x + d.w - pad - presets.size() * (presetW + lm.wPct(6)) + lm.wPct(6);
    for (int i = 0; i < (int)presets.size(); ++i)
        g.widgets.push_back({Hit::Preset, i, UIRect{px + i * (presetW + lm.wPct(6)), row1Y, presetW, btnH}});

    double bw = lm.wPct(76);
    double bx = d.x + pad;
    g.widgets.push_back({Hit::Save, 0, UIRect{bx, row2Y, bw, btnH}});
    bx += bw + lm.wPct(6);
    g.widgets.push_back({Hit::Load, 0, UIRect{bx, row2Y, bw, btnH}});
    bx += bw + lm.wPct(6);
    g.widgets.push_back({Hit::Reset, 0, UIRect{bx, row2Y, bw, btnH}});
    bx += bw;
    // Score delay field (its label is drawn to the left of it).
    bx += lm.wPct(20) + measureText(kDelayLabel, lm.fontSmall()) + lm.wPct(8);
    g.widgets.push_back({Hit::ScoreDelay, 0, UIRect{bx, row2Y + (btnH - fieldH) * 0.5, lm.wPct(56), fieldH}});
    // What the delay is for: hands-off tick box and the number of scoring rounds (labels drawn beside them).
    bx += lm.wPct(56) + lm.wPct(14);
    g.widgets.push_back({Hit::HandsOff, 0, UIRect{bx, row2Y + (btnH - cbSize) * 0.5, cbSize, cbSize}});
    bx += cbSize + lm.wPct(6) + measureText(kHandsOffLabel, lm.fontSmall()) + lm.wPct(14) +
          measureText(kRoundsLabel, lm.fontSmall()) + lm.wPct(8);
    g.widgets.push_back({Hit::Rounds, 0, UIRect{bx, row2Y + (btnH - fieldH) * 0.5, lm.wPct(34), fieldH}});
    g.widgets.push_back({Hit::Close, 0, UIRect{d.x + d.w - pad - bw, row2Y, bw, btnH}});
    return g;
}

FitnessEditor::Hit FitnessEditor::hitTest(const Geometry& g, double mx, double uiY, int& index) const {
    index = -1;
    for (auto& tr : g.termRows) {
        index = tr.termIndex;
        if (tr.toggle.contains(mx, uiY)) return Hit::Toggle;
        if (tr.weight.contains(mx, uiY)) return Hit::Weight;
        if (tr.hasParam && tr.param.contains(mx, uiY)) return Hit::Param;
        if (tr.hasParam2 && tr.param2.contains(mx, uiY)) return Hit::Param2;
        if (tr.remove.contains(mx, uiY)) return Hit::Remove;
    }
    for (auto& cr : g.catalogRows) {
        if (!cr.isHeader && cr.rect.contains(mx, uiY)) {
            index = cr.catalogIndex;
            return Hit::CatalogItem;
        }
    }
    for (auto& w : g.widgets) {
        if (w.rect.contains(mx, uiY)) {
            index = w.index;
            return w.hit;
        }
    }
    index = -1;
    if (g.dialog.contains(mx, uiY)) return Hit::Panel;
    return Hit::None;
}

// ---------------------------------------------------------------------------
// Rendering
// ---------------------------------------------------------------------------
void FitnessEditor::render(Renderer& r, const LayoutMetrics& lm, Editor& editor) {
    if (!_visible) return;
    auto* sp = &editor.training();
    if (!sp) return;
    FitnessConfig& cfg = sp->fitness;
    Geometry g = build(lm, cfg);
    const UIRect& d = g.dialog;
    double pad = lm.wPct(14);

    const auto [mx, uiY] = ui::mousePos(r, lm.winH);

    drawUIRect(r, 0, 0, lm.winW, lm.winH, Color{0, 0, 0, 0.45});
    drawUIRect(r, d, Theme::DialogBg);
    drawUIRectOutline(r, d, Theme::DialogBorder);

    drawText(r, d.x + pad, g.titleY, lm.fontTitle(), "Fitness Function", Theme::TitleText);
    {
        std::string sub = "weighted sum";
        double fs = lm.fontTiny();
        drawText(r, d.x + d.w - pad - measureText(sub, fs), g.titleY, fs, sub, Theme::HintText);
    }
    drawText(r, d.x + pad, g.formulaY, lm.fontSmall(), fitText(cfg.formula(), lm.fontSmall(), d.w - 2 * pad),
             Color{0.65, 0.85, 0.55});
    double sepY = g.formulaY - lm.hPct(10);
    drawUILine(r, d.x + lm.wPct(12), sepY, d.x + d.w - lm.wPct(12), sepY, Theme::Divider);

    // Column headers
    double hdrY = g.termList.y + g.termList.h + lm.hPct(8);
    drawText(r, g.termList.x, hdrY, lm.fontSmall(), "Active terms", Color{0.78, 0.80, 0.86});
    {
        double fs = lm.fontTiny();
        std::string hw = "weight", hp = "param";
        if (!g.termRows.empty()) {
            auto& tr = g.termRows.front();
            drawText(r, tr.weight.x, hdrY, fs, hw, Theme::MutedText);
            drawText(r, tr.param.x, hdrY, fs, hp, Theme::MutedText);
        }
    }
    drawText(r, g.catalog.x, hdrY, lm.fontSmall(), "Add term", Color{0.78, 0.80, 0.86});

    // List backgrounds
    for (const UIRect* box : {&g.termList, &g.catalog}) {
        drawUIRect(r, box->x, box->y, box->w, box->h, Color{0.12, 0.125, 0.155});
        drawUIRectOutline(r, box->x, box->y, box->w, box->h, Theme::SubBorder);
    }

    std::string hint;

    // Active terms
    if (cfg.terms.empty()) {
        drawText(r, g.termList.x + lm.wPct(8), g.termList.y + g.termList.h - g.rowH, lm.fontSmall(),
                 "No terms - add some from the right.", Theme::HintText);
    }
    for (auto& tr : g.termRows) {
        const FitnessTerm& t = cfg.terms[tr.termIndex];
        const FitnessTermInfo& info = fitnessTermInfo(t.type);
        bool rowHover = tr.row.contains(mx, uiY);
        if (rowHover) {
            drawUIRect(r, tr.row.x + 1, tr.row.y, tr.row.w - 2, tr.row.h, Color{0.17, 0.18, 0.23});
            hint = std::string(info.name) + " [" + info.unit + "]: " + info.description;
        }
        drawTermCheckbox(r, tr.toggle, t.enabled, tr.toggle.contains(mx, uiY));
        double nameX = tr.toggle.x + tr.toggle.w + lm.wPct(8);
        double nameMaxW = tr.weight.x - nameX - lm.wPct(6);
        double c = t.enabled ? 0.90 : 0.50;
        drawText(r, nameX, tr.row.y + (tr.row.h - 7 * lm.fontSmall()) * 0.5, lm.fontSmall(),
                 fitText(info.name, lm.fontSmall(), nameMaxW), Color{c, c, c + 0.03});

        auto editing = [&](int f) { return _editRow == tr.termIndex && _editField == f; };
        ui::drawTextField(r, tr.weight, formatFixed(t.weight), editing(FieldWeight) ? &_edit : nullptr, lm.winH,
                          lm.uiScale);
        if (tr.hasParam) {
            ui::drawTextField(r, tr.param, formatFixed(t.param), editing(FieldParam) ? &_edit : nullptr, lm.winH,
                              lm.uiScale);
            if (tr.param.contains(mx, uiY)) hint = std::string("Param: ") + info.paramLabel;
        }
        if (tr.hasParam2) {
            ui::drawTextField(r, tr.param2, formatFixed(t.param2), editing(FieldParam2) ? &_edit : nullptr, lm.winH,
                              lm.uiScale);
            if (tr.param2.contains(mx, uiY)) hint = std::string("Param 2: ") + info.param2Label;
        }
        ui::drawButton(r, tr.remove, "x", false, lm.uiScale, lm.winH);
    }
    if ((int)cfg.terms.size() > g.visibleTermRows) {
        std::string more = "scroll for more (" + std::to_string(cfg.terms.size()) + ")";
        double fs = lm.fontTiny();
        drawText(r, g.termList.x + g.termList.w - measureText(more, fs) - lm.wPct(4), g.termList.y + lm.hPct(3), fs,
                 more, Color{0.45, 0.46, 0.52});
    }

    // Catalog
    const auto& cat = fitnessTermCatalog();
    for (auto& cr : g.catalogRows) {
        double ty = cr.rect.y + (cr.rect.h - 7 * lm.fontSmall()) * 0.5;
        if (cr.isHeader) {
            drawText(r, cr.rect.x + lm.wPct(6), ty, lm.fontTiny(), cr.label, Color{0.55, 0.62, 0.80});
            continue;
        }
        const auto& info = cat[cr.catalogIndex];
        bool added = hasTerm(cfg, info.type);
        bool hov = cr.rect.contains(mx, uiY);
        if (hov) {
            if (!added) drawUIRect(r, cr.rect.x + 1, cr.rect.y, cr.rect.w - 2, cr.rect.h, Color{0.22, 0.24, 0.31});
            hint = std::string(info.name) + " [" + info.unit + "]: " + info.description;
        }
        double c = added ? 0.42 : (hov ? 0.98 : 0.84);
        std::string label = added ? std::string("  ") + info.name + " (added)" : cr.label;
        drawText(r, cr.rect.x + lm.wPct(12), ty, lm.fontSmall(),
                 fitText(label, lm.fontSmall(), cr.rect.w - lm.wPct(16)), Color{c, c, c + 0.03});
    }

    // Hint line
    if (hint.empty())
        hint = "Click a term to add it. Click a value to edit (Tab moves, Esc cancels). Negative weights = penalties.";
    drawText(r, d.x + pad, g.footerHintY, lm.fontTiny(), fitText(hint, lm.fontTiny(), d.w - 2 * pad),
             Color{0.62, 0.64, 0.70});

    // Footer controls
    const auto& presets = FitnessConfig::presetNames();
    for (auto& w : g.widgets) {
        switch (w.hit) {
            case Hit::StopOnFall: {
                drawTermCheckbox(r, w.rect, cfg.stopScoringOnFall, w.rect.contains(mx, uiY));
                drawText(r, w.rect.x + w.rect.w + lm.wPct(8), w.rect.y + (w.rect.h - 7 * lm.fontSmall()) * 0.5,
                         lm.fontSmall(), "Stop scoring after fall", Color{0.85, 0.86, 0.90});
                break;
            }
            case Hit::ScoreDelay: {
                double fs = lm.fontSmall();
                drawText(r, w.rect.x - measureText(kDelayLabel, fs) - lm.wPct(8), w.rect.y + (w.rect.h - 7 * fs) * 0.5,
                         fs, kDelayLabel, Color{0.85, 0.86, 0.90});
                ui::drawTextField(r, w.rect, formatFixed(cfg.scoreDelay),
                                  _editFooter == Hit::ScoreDelay ? &_edit : nullptr, lm.winH, lm.uiScale);
                break;
            }
            case Hit::HandsOff: {
                drawTermCheckbox(r, w.rect, cfg.handsOffDelay, w.rect.contains(mx, uiY));
                drawText(r, w.rect.x + w.rect.w + lm.wPct(6), w.rect.y + (w.rect.h - 7 * lm.fontSmall()) * 0.5,
                         lm.fontSmall(), kHandsOffLabel, Color{0.85, 0.86, 0.90});
                break;
            }
            case Hit::Rounds: {
                double fs = lm.fontSmall();
                drawText(r, w.rect.x - measureText(kRoundsLabel, fs) - lm.wPct(8), w.rect.y + (w.rect.h - 7 * fs) * 0.5,
                         fs, kRoundsLabel, Color{0.85, 0.86, 0.90});
                ui::drawTextField(r, w.rect, std::to_string(cfg.rounds), _editFooter == Hit::Rounds ? &_edit : nullptr,
                                  lm.winH, lm.uiScale);
                break;
            }
            case Hit::Preset:
                if (w.index == 0) {
                    double fs = lm.fontSmall();
                    drawText(r, w.rect.x - measureText("Presets:", fs) - lm.wPct(8),
                             w.rect.y + (w.rect.h - 7 * fs) * 0.5, fs, "Presets:", Theme::LabelText);
                }
                ui::drawButton(r, w.rect, presets[w.index], false, lm.uiScale, lm.winH);
                break;
            case Hit::Save: ui::drawButton(r, w.rect, "Save...", false, lm.uiScale, lm.winH); break;
            case Hit::Load: ui::drawButton(r, w.rect, "Load...", false, lm.uiScale, lm.winH); break;
            case Hit::Reset: ui::drawButton(r, w.rect, "Reset", false, lm.uiScale, lm.winH); break;
            case Hit::Close: {
                ui::drawButton(r, w.rect, "Close", false, lm.uiScale, lm.winH);
                std::string note = editor.isSimRunning() ? "Applies on next Run / Reset" : "Applies on next Run";
                double fs = lm.fontTiny();
                double noteX = w.rect.x - measureText(note, fs) - lm.wPct(10);
                double minX = d.x;  // keep clear of the fields left of it
                for (auto& o : g.widgets)
                    if (o.hit == Hit::Rounds) minX = o.rect.x + o.rect.w + lm.wPct(10);
                if (noteX >= minX) drawText(r, noteX, w.rect.y + (w.rect.h - 7 * fs) * 0.5, fs, note, Theme::HintText);
                break;
            }
            default: break;
        }
    }

    // Tooltips for the buttons and checkboxes (terms have the hint line instead).
    std::string tipKey;
    for (auto& tr : g.termRows) {
        if (tr.toggle.contains(mx, uiY))
            tipKey = "enable";
        else if (tr.remove.contains(mx, uiY))
            tipKey = "remove";
    }
    for (auto& w : g.widgets) {
        if (!w.rect.contains(mx, uiY)) continue;
        switch (w.hit) {
            case Hit::StopOnFall: tipKey = "stopOnFall"; break;
            case Hit::ScoreDelay: tipKey = "scoreDelay"; break;
            case Hit::HandsOff: tipKey = "handsOffDelay"; break;
            case Hit::Rounds: tipKey = "rounds"; break;
            case Hit::Preset: tipKey = "preset:" + presets[w.index]; break;
            case Hit::Save: tipKey = "save"; break;
            case Hit::Load: tipKey = "load"; break;
            case Hit::Reset: tipKey = "reset"; break;
            case Hit::Close: tipKey = "close"; break;
            default: break;
        }
    }
    const double now = glfwGetTime();
    _tip.update(tipKey, now);
    if (_tip.ready(now))
        if (const char* help = fitnessButtonHelp(tipKey))
            ui::drawTooltip(r, mx, uiY, lm.winW, lm.winH, help, lm.fontSmall(), lm.uiScale);
}

// ---------------------------------------------------------------------------
// Editing
// ---------------------------------------------------------------------------
static double& termField(FitnessTerm& t, int field) {
    return field == 1 ? t.param : field == 2 ? t.param2 : t.weight;
}

void FitnessEditor::beginEdit(int row, int field, const FitnessConfig& cfg, bool selectAll) {
    if (row < 0 || row >= (int)cfg.terms.size()) return;
    _editRow = row;
    _editField = field;
    FitnessTerm t = cfg.terms[row];
    _edit.begin(formatFixed(termField(t, field)), TextFilter::Numeric, selectAll);
}

void FitnessEditor::beginFooterEdit(Hit field, const FitnessConfig& cfg, bool selectAll) {
    _editRow = -1;
    _editFooter = field;
    _edit.begin(field == Hit::Rounds ? std::to_string(cfg.rounds) : formatFixed(cfg.scoreDelay), TextFilter::Numeric,
                selectAll);
}

void FitnessEditor::commitEdit(FitnessConfig& cfg) {
    double v;
    if (_editFooter == Hit::ScoreDelay && evalNumber(_edit.text, v))
        cfg.scoreDelay = std::max(0.0, v);
    else if (_editFooter == Hit::Rounds && evalNumber(_edit.text, v))
        cfg.rounds = (int)std::clamp(std::round(v), 1.0, (double)FitnessConfig::kMaxRounds);
    else if (_editRow >= 0 && _editRow < (int)cfg.terms.size() && evalNumber(_edit.text, v))
        termField(cfg.terms[_editRow], _editField) = v;
    // invalid input: keep old value
    cancelEdit();
}

// Tab order: weight -> param -> param 2 (where the term has them) -> next row's weight.
void FitnessEditor::tabEdit(FitnessConfig& cfg, int dir) {
    if (_editFooter != Hit::None) {
        commitEdit(cfg);
        return;
    }
    int row = _editRow;
    int field = _editField;
    commitEdit(cfg);
    std::vector<std::pair<int, int>> order;
    for (int i = 0; i < (int)cfg.terms.size(); ++i) {
        const FitnessTermInfo& info = fitnessTermInfo(cfg.terms[i].type);
        order.push_back({i, FieldWeight});
        if (info.hasParam) order.push_back({i, FieldParam});
        if (info.hasParam && info.hasParam2()) order.push_back({i, FieldParam2});
    }
    if (order.empty()) return;
    int n = (int)order.size(), idx = 0;
    for (int i = 0; i < n; ++i)
        if (order[i].first == row && order[i].second == field) {
            idx = i;
            break;
        }
    auto next = order[((idx + dir) % n + n) % n];
    if (next.first < _termScroll)
        _termScroll = next.first;
    else if (next.first >= _termScroll + _visibleTermRows)
        _termScroll = next.first - _visibleTermRows + 1;
    beginEdit(next.first, next.second, cfg, true);
}

bool FitnessEditor::handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                                      const LayoutMetrics& lm) {
    if (!_visible) return false;
    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return true;
    auto* sp = &editor.training();
    if (!sp) return true;
    FitnessConfig& cfg = sp->fitness;
    Geometry g = build(lm, cfg);
    double uiY = lm.winH - my;
    int idx = -1;
    Hit hit = hitTest(g, mx, uiY, idx);

    const int hitField = hit == Hit::Weight   ? FieldWeight
                         : hit == Hit::Param  ? FieldParam
                         : hit == Hit::Param2 ? FieldParam2
                                              : -1;
    const bool footerField = hit == Hit::ScoreDelay || hit == Hit::Rounds;
    const UIRect* footerRect = nullptr;
    for (auto& w : g.widgets)
        if (footerField && w.hit == hit) footerRect = &w.rect;
    if (footerRect && _editFooter == hit) {  // click inside the field being edited: move the caret
        _edit.mouseDown(*footerRect, mx, lm.fontSmall(), (mods & GLFW_MOD_SHIFT) != 0);
        return true;
    }
    bool clickedActiveField = _editRow >= 0 && idx == _editRow && hitField == _editField;
    if (clickedActiveField) {
        for (auto& tr : g.termRows)
            if (tr.termIndex == idx)
                _edit.mouseDown(tr.field(_editField), mx, lm.fontSmall(), (mods & GLFW_MOD_SHIFT) != 0);
        return true;
    }
    if (isEditing()) commitEdit(cfg);

    auto startEdit = [&](int field) {
        beginEdit(idx, field, cfg, false);
        for (auto& tr : g.termRows)
            if (tr.termIndex == idx) _edit.mouseDown(tr.field(field), mx, lm.fontSmall(), false);
    };
    switch (hit) {
        case Hit::Toggle: cfg.terms[idx].enabled = !cfg.terms[idx].enabled; break;
        case Hit::Weight: startEdit(FieldWeight); break;
        case Hit::Param: startEdit(FieldParam); break;
        case Hit::Param2: startEdit(FieldParam2); break;
        case Hit::Remove: cfg.terms.erase(cfg.terms.begin() + idx); break;
        case Hit::CatalogItem: {
            auto type = fitnessTermCatalog()[idx].type;
            if (!hasTerm(cfg, type)) {
                cfg.terms.push_back(FitnessConfig::makeTerm(type));
                _termScroll = std::max(0, (int)cfg.terms.size() - g.visibleTermRows);
            }
            break;
        }
        case Hit::StopOnFall: cfg.stopScoringOnFall = !cfg.stopScoringOnFall; break;
        case Hit::HandsOff: cfg.handsOffDelay = !cfg.handsOffDelay; break;
        case Hit::ScoreDelay:
        case Hit::Rounds:
            beginFooterEdit(hit, cfg, false);
            if (footerRect) _edit.mouseDown(*footerRect, mx, lm.fontSmall(), false);
            break;
        case Hit::Preset:
            cfg = FitnessConfig::preset(FitnessConfig::presetNames()[idx]);
            _termScroll = 0;
            break;
        case Hit::Reset:
            cfg = FitnessConfig{};
            _termScroll = 0;
            break;
        case Hit::Save: editor.ui().showFitnessSaveDialog(); break;
        case Hit::Load: editor.ui().showFitnessLoadDialog(); break;
        case Hit::Close: hide(); break;
        default: break;
    }
    return true;
}

bool FitnessEditor::handleKey(Editor& editor, int key, int mods, GLFWwindow* window) {
    if (!_visible) return false;
    auto* sp = &editor.training();
    if (isEditing()) {
        if (!sp) {
            cancelEdit();
            return true;
        }
        double v;
        switch (_edit.handleKey(window, key, mods)) {
            case TextKeyResult::Commit: commitEdit(sp->fitness); break;
            case TextKeyResult::Cancel: cancelEdit(); break;
            case TextKeyResult::TabNext: tabEdit(sp->fitness, +1); break;
            case TextKeyResult::TabPrev: tabEdit(sp->fitness, -1); break;
            case TextKeyResult::Changed: _edit.invalid = !evalNumber(_edit.text, v); break;
            default: break;
        }
        return true;
    }
    if (key == GLFW_KEY_TAB && sp && !sp->fitness.terms.empty()) {  // Tab from nothing: first field
        beginEdit(0, false, sp->fitness, true);
        _termScroll = 0;
        return true;
    }
    if (key == GLFW_KEY_ESCAPE) hide();
    return true;  // modal
}

bool FitnessEditor::handleChar(unsigned int cp) {
    if (!_visible) return false;
    double v;
    if (isEditing() && _edit.handleChar(cp)) _edit.invalid = !evalNumber(_edit.text, v);
    return true;
}

bool FitnessEditor::handleScroll(Editor& editor, double yoff, double mx, double my, const LayoutMetrics& lm) {
    if (!_visible) return false;
    auto* sp = &editor.training();
    if (!sp) return true;
    const FitnessConfig& cfg = sp->fitness;
    double uiY = lm.winH - my;
    Geometry g = build(lm, cfg);
    int step = yoff > 0 ? -1 : (yoff < 0 ? 1 : 0);
    if (g.termList.contains(mx, uiY)) {
        int maxScroll = std::max(0, (int)cfg.terms.size() - g.visibleTermRows);
        _termScroll = std::clamp(_termScroll + step, 0, maxScroll);
    } else if (g.catalog.contains(mx, uiY)) {
        int rows = (int)allCatalogRows().size();
        int maxScroll = std::max(0, rows - g.visibleCatalogRows);
        _catalogScroll = std::clamp(_catalogScroll + step, 0, maxScroll);
    }
    return true;
}

}  // namespace mech
