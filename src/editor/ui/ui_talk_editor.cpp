#include "editor/ui/ui_talk_editor.h"
#include "editor/ui/ui_skill_trainer_style.h"
#include "editor/ui/ui_text.h"
#include "editor/ui/ui_widgets.h"
#include "editor/editor.h"
#include "render/renderer.h"
#include "terrain/story_script.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cstdlib>

namespace mech {
using namespace skilltrainer;

namespace {
std::string speakerName(const LevelData& lv, int speaker) {
    if (speaker == kTalkPlayer) return "You";
    if (speaker == kTalkNarrator) return "Narrator";
    const LevelNpc* c = lv.findNpc(speaker);
    return !c ? std::string("?") : c->name.empty() ? "Actor " + std::to_string(c->id) : c->name;
}

// "3  Mara: Want a job?"
std::string lineLabel(const LevelData& lv, const LevelTalk& t, int index) {
    const TalkNode& n = t.nodes[index];
    return std::to_string(index + 1) + "  " + speakerName(lv, n.speaker) + ": " +
           (n.text.empty() ? (n.effects.empty() ? std::string("(nothing yet)") : "(does: " + n.effects + ")") : n.text);
}

std::string nextLabel(const LevelTalk& t, int next) {
    if (next == kTalkNext) return "The line below";
    if (next == kTalkEnd) return "The end";
    const int i = t.nodeIndex(next);
    return i < 0 ? std::string("?") : "Line " + std::to_string(i + 1);
}

std::string dropKey(const std::string& id, const std::string& arg) {
    return id + ":" + arg;
}
}  // namespace

bool TalkEditor::isVisible(const Editor& editor) {
    return editor.terrainEditor().editMode() && editor.terrainEditor().talkOpen() != 0;
}

const char* TalkEditor::help(const std::string& id) {
    struct Row {
        const char* id;
        const char* text;
    };
    static const Row kRows[] = {
        {"name", "What the conversation is called in the designer's lists (the player never sees it)."},
        {"close", "Close the dialog editor [Esc]. Every change is already in the level; Ctrl+Z undoes."},
        {"talkDel", "Delete this conversation. Actors and events that started it then start nothing. Click twice."},
        {"line", "Select this line to edit it on the right. Lines are said from the top down unless a line or a reply "
                 "says where to go. [Up / Down] move the selection, [Enter] edits the text."},
        {"lineAdd", "Add a line below the selected one and type it [Ins, or Ctrl+Enter while typing a line]. In a "
                    "conversation between two it is the other one's turn."},
        {"lineDel", "Remove the selected line [Del]. Whatever led to it ends the conversation instead."},
        {"lineUp", "Move the selected line up: it is said earlier."},
        {"lineDown", "Move the selected line down: it is said later."},
        {"speaker", "Who says the line: a story actor of this level (a speech bubble marks it), the player's character, "
                    "or nobody (a narrator's box)."},
        {"text", "What is said. Leave it empty for a line that only changes the story (its effects) and goes on."},
        {"cond", "Only if: a story condition. Unless it holds, the line is skipped and the line below gets its turn "
                 "(put the special case above the usual one). flag:NAME, !flag:NAME, won:LEVEL, "
                 "quest:ID=new|active|done, credits>=N, owns:PART, separated by commas."},
        {"effects", "Does: story effects applied when the line comes up, separated by commas: set:NAME, clear:NAME, "
                    "credits:+N, quest:start:ID, quest:done:ID, part:ID, robot:PACK, and where the player goes when "
                    "the conversation ends: shop:ID, level:ID, goto:LOCATION#DOOR, workshop."},
        {"next", "Where the conversation goes after this line: the line below it, another line, or the end. With "
                 "replies this is where it goes when none of them is on offer."},
        {"replyAdd", "Add a reply the player can choose (up to four). A line with replies waits for a choice."},
        {"replyText", "What the reply says on the player's button."},
        {"replyNext", "The line this reply leads to, or the end of the conversation."},
        {"replyCond", "Optional story condition: the reply is offered only while it holds (credits>=50, flag:has_key)."},
        {"replyDel", "Remove this reply."},
        {"pvStart", "Play the conversation from its first line, as the player will get it [F5]. Conditions are asked "
                    "of, and effects applied to, the preview's own story: nothing of the level or the save changes."},
        {"pvNext", "On to the next line [Space]."},
        {"pvPick", "Choose this reply."},
        {"pvReset", "Forget what the preview's story has collected (flags, quests, credits) and start over."},
        {"opt", "Choose this."},
    };
    for (const Row& r : kRows)
        if (id == r.id) return r.text;
    return nullptr;
}

// ---------------------------------------------------------------------------
// Geometry
// ---------------------------------------------------------------------------

TalkEditor::Geometry TalkEditor::build(const LayoutMetrics& lm, Editor& editor) {
    Geometry g;
    const TerrainEditor& te = editor.terrainEditor();
    const LevelData& lv = editor.terrain().level;
    const LevelTalk* talk = lv.findTalk(te.talkOpen());
    const double s = lm.uiScale, fs = lm.fontSmall(), fb = lm.fontBody();
    const double pad = 10 * s, rh = 22 * s, gap = 5 * s;
    const double w = std::min((double)lm.winW - 30 * s, 1040 * s), h = std::min((double)lm.winH - 40 * s, 680 * s);
    g.dialog = UIRect{(lm.winW - w) * 0.5, (lm.winH - h) * 0.5, w, h};
    const UIRect& d = g.dialog;
    g.help = UIRect{d.x, d.y, d.w, 24 * s};
    if (!talk) return g;
    const auto button = [&](const std::string& id, const std::string& arg, const UIRect& r, const std::string& label,
                            bool on = false, bool enabled = true) {
        Widget b;
        b.id = id, b.arg = arg, b.rect = r, b.label = label, b.on = on, b.enabled = enabled;
        g.widgets.push_back(b);
    };

    // Title row: the name, delete, close.
    const double top = d.y + d.h - pad - rh;
    const std::string head = "Conversation";
    g.texts.push_back({d.x + pad, top + (rh - 7 * fb) * 0.5, fb, head, Theme::TitleText});
    Widget name;
    name.id = "name", name.kind = Kind::Field, name.label = talk->name;
    name.rect = UIRect{d.x + pad + measureText(head, fb) + 10 * s, top, 280 * s, rh};
    name.on = _editId == "name";
    g.widgets.push_back(name);
    button("close", "", UIRect{d.x + d.w - pad - 80 * s, top, 80 * s, rh}, "Close");
    button("talkDel", "", UIRect{d.x + d.w - pad - 80 * s - gap - 190 * s, top, 190 * s, rh},
           _armedDelete ? "Click again to delete" : "Delete Conversation", _armedDelete);

    const double bodyTop = top - gap * 2, bodyBot = g.help.y + g.help.h + pad;
    g.left = UIRect{d.x + pad, bodyBot, d.w * 0.40 - pad, bodyTop - bodyBot};
    g.right = UIRect{g.left.x + g.left.w + pad, bodyBot, d.w - g.left.w - pad * 3, bodyTop - bodyBot};

    // Left: the outline. One row per line, its replies indented below it.
    struct Entry {
        int node;  // index
        std::string label;
        bool reply;
    };
    std::vector<Entry> entries;
    for (size_t i = 0; i < talk->nodes.size(); ++i) {
        const TalkNode& n = talk->nodes[i];
        std::string label = lineLabel(lv, *talk, (int)i);
        if (n.choices.empty() && n.next != kTalkNext) label += "   -> " + nextLabel(*talk, n.next);
        entries.push_back({(int)i, label, false});
        for (const TalkChoice& c : n.choices)
            entries.push_back({(int)i, "      > " + c.text + "   -> " + nextLabel(*talk, c.next), true});
    }
    const double rowH = 20 * s, listTop = g.left.y + g.left.h, listBot = g.left.y + rh + gap;
    g.count = (int)entries.size();
    g.rows = std::max(1, (int)((listTop - listBot) / rowH));
    _scroll = std::clamp(_scroll, 0, std::max(0, g.count - g.rows));
    for (int k = 0; k < g.rows && k + _scroll < g.count; ++k) {
        const Entry& e = entries[k + _scroll];
        Widget row;
        row.id = "line", row.kind = Kind::Row, row.arg = std::to_string(talk->nodes[e.node].id);
        row.rect = UIRect{g.left.x + 1, listTop - (k + 1) * rowH, g.left.w - 2, rowH};
        row.label = e.label;
        row.on = !e.reply && talk->nodes[e.node].id == te.talkLine();
        row.enabled = !e.reply;  // (drawn dim; a click still selects its line)
        g.widgets.push_back(row);
    }
    const double bw = (g.left.w - gap * 3) / 4.0;
    const int at = talk->nodeIndex(te.talkLine());
    button("lineAdd", "", UIRect{g.left.x, g.left.y, bw, rh}, "Add Line");
    button("lineDel", "", UIRect{g.left.x + (bw + gap), g.left.y, bw, rh}, "Remove", false, at >= 0);
    button("lineUp", "", UIRect{g.left.x + (bw + gap) * 2, g.left.y, bw, rh}, "Up", false, at > 0);
    button("lineDown", "", UIRect{g.left.x + (bw + gap) * 3, g.left.y, bw, rh}, "Down", false,
           at >= 0 && at + 1 < (int)talk->nodes.size());

    // Right: the selected line above, the preview below.
    const double pvH = std::max(120 * s, g.right.h * 0.30);
    g.preview = UIRect{g.right.x, g.right.y, g.right.w, pvH};
    buildLine(g, lm, editor, UIRect{g.right.x, g.right.y + pvH + gap, g.right.w, g.right.h - pvH - gap});
    buildPreview(g, lm, editor);

    // The open pick list, over everything.
    for (const Widget& wdg : g.widgets) {
        if (wdg.kind != Kind::Drop || dropKey(wdg.id, wdg.arg) != _drop) continue;
        const double mh = wdg.options.size() * rowH;
        double y0 = wdg.rect.y - mh;
        if (y0 < d.y + 4 * s) y0 = std::min(wdg.rect.y + wdg.rect.h, d.y + d.h - mh - 4 * s);  // no room below: above
        g.menuBox = UIRect{wdg.rect.x, y0, std::max(wdg.rect.w, 240 * s), mh};
        for (size_t k = 0; k < wdg.options.size(); ++k) {
            Widget row;
            row.id = "opt", row.kind = Kind::Row, row.arg = wdg.options[k].first;
            row.label = wdg.options[k].second;
            row.on = row.label == wdg.label;
            row.rect = UIRect{g.menuBox.x, y0 + mh - (k + 1) * rowH, g.menuBox.w, rowH};
            g.menu.push_back(row);
        }
    }
    (void)fs;
    return g;
}

void TalkEditor::buildLine(Geometry& g, const LayoutMetrics& lm, Editor& editor, const UIRect& area) {
    const TerrainEditor& te = editor.terrainEditor();
    const LevelData& lv = editor.terrain().level;
    const LevelTalk& talk = *lv.findTalk(te.talkOpen());
    const double s = lm.uiScale, fs = lm.fontSmall(), rh = 21 * s, gap = 4 * s, lw = 78 * s;
    const int at = talk.nodeIndex(te.talkLine());
    double y = area.y + area.h;
    if (at < 0) {
        g.texts.push_back({area.x + 8 * s, y - rh, fs, "No line selected: Add Line starts the conversation.", Theme::HintText});
        return;
    }
    const TalkNode& n = talk.nodes[at];
    const auto label = [&](const std::string& text, double x, const Color& c = Theme::LabelText) {
        g.texts.push_back({x, y + (rh - 7 * fs) * 0.5, fs, text, c});
    };
    const auto field = [&](const std::string& id, const std::string& arg, const UIRect& r, const std::string& value) {
        Widget f;
        f.id = id, f.arg = arg, f.kind = Kind::Field, f.rect = r, f.label = value;
        f.on = _editId == id && _editArg == arg;
        g.widgets.push_back(f);
    };
    const auto drop = [&](const std::string& id, const std::string& arg, const UIRect& r, const std::string& shown,
                          const Options& options) {
        Widget b;
        b.id = id, b.arg = arg, b.kind = Kind::Drop, b.rect = r, b.label = shown, b.options = options;
        b.on = _drop == dropKey(id, arg);
        g.widgets.push_back(b);
    };
    const auto row = [&]() {
        y -= rh + gap;
        return y >= area.y;  // what does not fit is left out (a small window)
    };
    Options lines = {{std::to_string(kTalkNext), "The line below"}, {std::to_string(kTalkEnd), "The end"}};
    for (size_t i = 0; i < talk.nodes.size(); ++i)
        if ((int)i != at) lines.push_back({std::to_string(talk.nodes[i].id), ui::fitText(lineLabel(lv, talk, (int)i), fs, 300 * s)});
    const double fx = area.x + lw, fw = area.w - lw;

    if (!row()) return;
    label("Line " + std::to_string(at + 1) + " of " + std::to_string(talk.nodes.size()), area.x, Theme::SelectionTitle);
    if (!row()) return;
    label("Speaker:", area.x);
    Options who = {{std::to_string(kTalkNarrator), "Narrator"}, {std::to_string(kTalkPlayer), "You"}};
    for (const LevelNpc& c : lv.npcs) who.push_back({std::to_string(c.id), speakerName(lv, c.id)});
    drop("speaker", "", UIRect{fx, y, std::min(fw, 260 * s), rh}, speakerName(lv, n.speaker), who);
    if (!row()) return;
    label("Says:", area.x);
    field("text", "", UIRect{fx, y, fw, rh}, n.text);
    if (!row()) return;
    label("Only if:", area.x);
    field("cond", "", UIRect{fx, y, fw, rh}, n.cond);
    if (!row()) return;
    label("Does:", area.x);
    field("effects", "", UIRect{fx, y, fw, rh}, n.effects);
    if (!row()) return;
    label(n.choices.empty() ? "Then:" : "Else:", area.x);
    drop("next", "", UIRect{fx, y, std::min(fw, 260 * s), rh}, nextLabel(talk, n.next), lines);
    if (!row()) return;
    label(n.choices.empty() ? "Replies: none (the line just goes on)"
                            : "Replies (" + std::to_string(n.choices.size()) + "): the player chooses",
          area.x, Theme::SubheadText);
    for (size_t k = 0; k < n.choices.size(); ++k) {
        const std::string arg = std::to_string(k);
        if (!row()) return;
        label(std::to_string(k + 1) + ".", area.x + 4 * s);
        field("replyText", arg, UIRect{area.x + 22 * s, y, area.w - 22 * s - 26 * s - gap, rh}, n.choices[k].text);
        Widget del;
        del.id = "replyDel", del.arg = arg, del.rect = UIRect{area.x + area.w - 26 * s, y, 26 * s, rh}, del.label = "x";
        g.widgets.push_back(del);
        if (!row()) return;
        const double half = (area.w - 22 * s) * 0.5;
        label("to", area.x + 22 * s);
        drop("replyNext", arg, UIRect{area.x + 44 * s, y, half - 30 * s, rh}, nextLabel(talk, n.choices[k].next), lines);
        label("if", area.x + 22 * s + half);
        field("replyCond", arg, UIRect{area.x + 40 * s + half, y, half - 18 * s, rh}, n.choices[k].cond);
    }
    if (!row()) return;
    Widget add;
    add.id = "replyAdd", add.rect = UIRect{area.x, y, 130 * s, rh}, add.label = "Add Reply";
    add.enabled = (int)n.choices.size() < TerrainEditor::kMaxTalkReplies;
    g.widgets.push_back(add);
}

void TalkEditor::buildPreview(Geometry& g, const LayoutMetrics& lm, Editor& editor) {
    const LevelData& lv = editor.terrain().level;
    const double s = lm.uiScale, fs = lm.fontSmall(), ft = lm.fontTiny(), rh = 21 * s, gap = 4 * s, pad = 8 * s;
    const UIRect& p = g.preview;
    if (_previewTalk != editor.terrainEditor().talkOpen()) _preview.stop();
    const auto button = [&](const std::string& id, const std::string& arg, const UIRect& r, const std::string& label) {
        Widget b;
        b.id = id, b.arg = arg, b.rect = r, b.label = label;
        g.widgets.push_back(b);
    };
    double y = p.y + p.h - pad - rh;
    g.texts.push_back({p.x + pad, y + (rh - 7 * fs) * 0.5, fs, "Preview", Theme::SubheadText});
    button("pvStart", "", UIRect{p.x + p.w - pad - 150 * s, y, 150 * s, rh}, _preview.active() ? "Start Over" : "Play [F5]");
    button("pvReset", "", UIRect{p.x + p.w - pad - 150 * s - gap - 110 * s, y, 110 * s, rh}, "New Story");
    // The story the preview has collected, and where its last effect would have sent the player.
    g.texts.push_back({p.x + pad, p.y + pad * 0.6, ft,
                       ui::fitText(_story.summary() + (_request.empty() ? "" : "   then: " + _request), ft, p.w - pad * 2),
                       Theme::MutedText});
    if (!_preview.active()) {
        g.texts.push_back({p.x + pad, y - rh, fs, "Play it to hear it as the player will. Conditions and effects use a",
                           Theme::HintText});
        g.texts.push_back({p.x + pad, y - rh - 9 * fs, fs, "story of the preview's own: nothing in the level changes.",
                           Theme::HintText});
        return;
    }
    const TalkNode& n = *_preview.line();
    const std::string said = (n.speaker == kTalkNarrator ? std::string() : speakerName(lv, n.speaker) + ": ") + n.text;
    const std::vector<std::string> wrapped = ui::wrapText(said, fs, p.w - pad * 2);
    for (size_t k = 0; k < wrapped.size() && k < 3; ++k) {
        y -= 9 * fs;
        g.texts.push_back({p.x + pad, y, fs, wrapped[k], Theme::TitleText});
    }
    y -= rh + gap;
    if (_preview.choices().empty()) {
        button("pvNext", "", UIRect{p.x + pad, y, 110 * s, rh}, "Next [Space]");
        return;
    }
    const double bw = (p.w - pad * 2 - gap * 3) / 4.0;
    for (size_t k = 0; k < _preview.choices().size() && k < 4; ++k)
        button("pvPick", std::to_string(k), UIRect{p.x + pad + (bw + gap) * k, y, bw, rh},
               std::to_string(k + 1) + ". " + n.choices[_preview.choices()[k]].text);
}

// ---------------------------------------------------------------------------
// Drawing
// ---------------------------------------------------------------------------

void TalkEditor::render(Renderer& r, const LayoutMetrics& lm, Editor& editor) {
    if (!isVisible(editor)) return;
    Geometry g = build(lm, editor);
    const UIRect& d = g.dialog;
    const auto [mx, uiY] = ui::mousePos(r, lm.winH);
    const double fs = lm.fontSmall(), ft = lm.fontTiny();
    drawUIRect(r, 0, 0, lm.winW, lm.winH, Color{0, 0, 0, 0.45});
    drawUIRect(r, d, Theme::DialogBg);
    drawUIRectOutline(r, d, Theme::DialogBorder);
    const UIRect list{g.left.x, g.left.y + 27 * lm.uiScale, g.left.w, g.left.h - 27 * lm.uiScale};
    drawUIRect(r, list, kListBg);
    drawUIRectOutline(r, list, Theme::SubBorder);
    drawUIRect(r, g.preview, Color{0.10, 0.11, 0.14});
    drawUIRectOutline(r, g.preview, Theme::SubBorder);
    for (const Text& t : g.texts) drawText(r, t.x, t.y, t.scale, t.text, t.color);

    std::string hovered;
    const bool menuOpen = !g.menu.empty();
    const auto drawRow = [&](const Widget& w, bool hov) {
        if (w.on)
            drawUIRect(r, w.rect, kSelBg);
        else if (hov)
            drawUIRect(r, w.rect, kHoverBg);
        drawText(r, w.rect.x + 6, w.rect.y + (w.rect.h - 7 * fs) * 0.5, fs, ui::fitText(w.label, fs, w.rect.w - 12),
                 w.on ? Theme::TitleText : w.enabled ? Color{0.85, 0.86, 0.90} : Theme::MutedText);
    };
    for (const Widget& w : g.widgets) {
        const bool hov = !menuOpen && w.rect.contains(mx, uiY);
        if (hov) hovered = w.id;
        switch (w.kind) {
            case Kind::Row: drawRow(w, hov); break;
            case Kind::Field:
                ui::drawTextField(r, w.rect, w.label, w.on ? &_edit : nullptr, lm.winH, lm.uiScale,
                                  w.id == "cond" || w.id == "replyCond" ? "always"
                                  : w.id == "effects"                    ? "nothing"
                                  : w.id == "text"                       ? "(says nothing)"
                                                                         : "");
                break;
            case Kind::Drop: ui::drawButton(r, w.rect, w.label + (w.on ? "  ^" : "  v"), w.on, lm.uiScale, lm.winH); break;
            default:
                ui::drawButton(r, w.rect, w.label, w.on, lm.uiScale, lm.winH);
                if (!w.enabled) drawUIRect(r, w.rect, Color{0.16, 0.17, 0.22, 0.6});
                break;
        }
    }
    if (g.count > g.rows) {
        const std::string t = "scroll (" + std::to_string(g.count) + ")";
        drawText(r, list.x + list.w - measureText(t, ft) - 4, list.y + 3, ft, t, Theme::HintText);
    }
    if (menuOpen) {
        drawUIRect(r, g.menuBox, Theme::PanelBg2);
        for (const Widget& w : g.menu) {
            const bool hov = w.rect.contains(mx, uiY);
            if (hov) hovered = "opt";
            drawRow(w, hov);
        }
        drawUIRectOutline(r, g.menuBox, Theme::FieldActiveBorder);
    }

    // Help strip: what the hovered control does; while a script field is edited, its language.
    if (hovered.empty() && !editor.screenshots().tooltipField.empty() && help(editor.screenshots().tooltipField))
        hovered = editor.screenshots().tooltipField;
    if (hovered.empty() && editing()) hovered = _editId;
    const char* tip = hovered.empty() ? nullptr : help(hovered);
    drawUIRect(r, g.help, Color{0.12, 0.13, 0.16});
    const std::string line = tip ? tip
                                 : "Lines are said from the top down. Select one to edit it; give it replies to let "
                                   "the player choose. [Ins] new line, [F5] play, [Esc] close.";
    const std::vector<std::string> wrapped = ui::wrapText(line, ft, g.help.w - 16);
    drawText(r, g.help.x + 8, g.help.y + (g.help.h - 7 * ft) * 0.5, ft,
             wrapped.size() > 1 ? ui::fitText(line, ft, g.help.w - 16) : line, tip ? Color{0.80, 0.84, 0.92} : Theme::HintText);
    // A tip too long for the strip is shown in full above it.
    if (tip && wrapped.size() > 1) {
        const double lh = 9 * ft, bh = wrapped.size() * lh + 8;
        const UIRect box{g.help.x, g.help.y, g.help.w, bh};
        drawUIRect(r, box, Color{0.12, 0.13, 0.16});
        drawUIRectOutline(r, box, Theme::SubBorder);
        for (size_t k = 0; k < wrapped.size(); ++k)
            drawText(r, box.x + 8, box.y + bh - 4 - (k + 1) * lh + 1, ft, wrapped[k], Color{0.80, 0.84, 0.92});
    }
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------

void TalkEditor::close(Editor& editor) {
    if (editing() && !commitEdit(editor)) cancelEdit();
    _drop.clear();
    _armedDelete = false;
    _preview.stop();
    editor.terrainEditor().editTalk(0);
}

void TalkEditor::startPreview(Editor& editor) {
    const TerrainEditor& te = editor.terrainEditor();
    const LevelTalk* talk = editor.terrain().level.findTalk(te.talkOpen());
    if (!talk) return;
    _request.clear();
    _previewTalk = talk->id;
    _preview.start(*talk, [this](const std::string& cond) { return storyHolds(cond, _story); },
                   [this](const std::string& effect) {
                       StoryRequest req;
                       _story.apply(effect, &req);
                       if (req.kind != StoryRequest::Kind::None) _request = effect;
                   });
}

void TalkEditor::beginEdit(Editor& editor, const std::string& id, const std::string& arg) {
    const TerrainEditor& te = editor.terrainEditor();
    const LevelTalk* talk = editor.terrain().level.findTalk(te.talkOpen());
    if (!talk) return;
    const int at = talk->nodeIndex(te.talkLine()), k = std::atoi(arg.c_str());
    const TalkNode* n = at >= 0 ? &talk->nodes[at] : nullptr;
    std::string value;
    if (id == "name")
        value = talk->name;
    else if (!n)
        return;
    else if (id == "text")
        value = n->text;
    else if (id == "cond")
        value = n->cond;
    else if (id == "effects")
        value = n->effects;
    else if ((id == "replyText" || id == "replyCond") && k >= 0 && k < (int)n->choices.size())
        value = id == "replyText" ? n->choices[k].text : n->choices[k].cond;
    else
        return;
    _editId = id;
    _editArg = arg;
    _edit.begin(value, TextFilter::Any, true);
}

bool TalkEditor::commitEdit(Editor& editor) {
    if (!editing()) return true;
    TerrainEditor& te = editor.terrainEditor();
    const std::string text = _edit.text;
    const int k = std::atoi(_editArg.c_str());
    bool ok = true;
    if (_editId == "name")
        te.setTalkName(text);
    else if (_editId == "text")
        te.setTalkText(text);
    else if (_editId == "cond")
        ok = te.setTalkCond(text);
    else if (_editId == "effects")
        ok = te.setTalkEffects(text);
    else if (_editId == "replyText")
        te.setReplyText(k, text);
    else if (_editId == "replyCond")
        ok = te.setReplyCond(k, text);
    if (!ok) {  // script that does not parse: the toast says why, the field stays open
        _edit.invalid = true;
        return false;
    }
    cancelEdit();
    return true;
}

void TalkEditor::choose(Editor& editor, const std::string& drop, const std::string& value) {
    TerrainEditor& te = editor.terrainEditor();
    const size_t colon = drop.find(':');
    const std::string id = drop.substr(0, colon), arg = colon == std::string::npos ? "" : drop.substr(colon + 1);
    const int v = std::atoi(value.c_str());
    if (id == "speaker")
        te.setTalkSpeaker(v);
    else if (id == "next")
        te.setTalkNext(v);
    else if (id == "replyNext")
        te.setReplyNext(std::atoi(arg.c_str()), v);
}

void TalkEditor::activate(Editor& editor, const Widget& w) {
    TerrainEditor& te = editor.terrainEditor();
    const bool wasArmed = _armedDelete;
    _armedDelete = false;
    if (!w.enabled && w.kind != Kind::Row) return;
    if (w.kind == Kind::Field) return beginEdit(editor, w.id, w.arg);
    if (w.kind == Kind::Drop) {
        _drop = _drop == dropKey(w.id, w.arg) ? "" : dropKey(w.id, w.arg);
        return;
    }
    if (w.id == "close") return close(editor);
    if (w.id == "talkDel") {
        if (!wasArmed) {
            _armedDelete = true;
            return;
        }
        _preview.stop();
        return te.removeTalk(te.talkOpen());
    }
    if (w.id == "line") return te.selectTalkLine(std::atoi(w.arg.c_str()));
    if (w.id == "lineAdd") {
        te.addTalkLine();
        _scroll += 1;  // (clamped by build: keeps a line added at the end in view)
        return beginEdit(editor, "text", "");
    }
    if (w.id == "lineDel") return te.removeTalkLine();
    if (w.id == "lineUp") return te.moveTalkLine(-1);
    if (w.id == "lineDown") return te.moveTalkLine(1);
    if (w.id == "replyAdd") {
        const LevelTalk* talk = editor.terrain().level.findTalk(te.talkOpen());
        const int at = talk ? talk->nodeIndex(te.talkLine()) : -1;
        te.addTalkReply();
        if (at >= 0) beginEdit(editor, "replyText", std::to_string(talk->nodes[at].choices.size() - 1));
        return;
    }
    if (w.id == "replyDel") return te.removeTalkReply(std::atoi(w.arg.c_str()));
    if (w.id == "pvStart") return startPreview(editor);
    if (w.id == "pvNext") return _preview.advance();
    if (w.id == "pvPick") return _preview.choose(std::atoi(w.arg.c_str()));
    if (w.id == "pvReset") {
        _story.clear();
        _request.clear();
        _preview.stop();
    }
}

bool TalkEditor::handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                                   const LayoutMetrics& lm) {
    if (!isVisible(editor)) return false;
    if (button != GLFW_MOUSE_BUTTON_LEFT || action != GLFW_PRESS) return true;
    Geometry g = build(lm, editor);
    const double uiY = lm.winH - my;
    if (!g.menu.empty()) {  // a pick list is open: the click picks from it or closes it
        const std::string drop = _drop;
        _drop.clear();
        for (const Widget& row : g.menu)
            if (row.rect.contains(mx, uiY)) choose(editor, drop, row.arg);
        return true;
    }
    const auto hit = [&](const Geometry& geo) -> const Widget* {
        for (const Widget& w : geo.widgets)
            if (w.rect.contains(mx, uiY)) return &w;
        return nullptr;
    };
    const Widget* w = hit(g);
    if (editing()) {
        if (w && w->kind == Kind::Field && w->on) {
            _edit.mouseDown(w->rect, mx, lm.fontSmall(), (mods & GLFW_MOD_SHIFT) != 0);
            return true;
        }
        if (!commitEdit(editor)) return true;
        g = build(lm, editor);
        w = hit(g);
    }
    if (!w) {
        _armedDelete = false;
        if (!g.dialog.contains(mx, uiY)) close(editor);  // a click outside closes
        return true;
    }
    const Widget copy = *w;  // activate changes the level
    activate(editor, copy);
    if (copy.kind == Kind::Field && editing()) _edit.mouseDown(copy.rect, mx, lm.fontSmall(), false);
    return true;
}

bool TalkEditor::handleKey(Editor& editor, int key, int mods, GLFWwindow* window) {
    if (!isVisible(editor)) return false;
    TerrainEditor& te = editor.terrainEditor();
    const bool ctrl = (mods & (GLFW_MOD_CONTROL | GLFW_MOD_SUPER)) != 0;
    if (editing()) {
        // Ctrl+Enter in a line's text: done with it, on to the next line.
        if (key == GLFW_KEY_ENTER && ctrl && _editId == "text") {
            if (commitEdit(editor)) {
                te.addTalkLine();
                _scroll += 1;
                beginEdit(editor, "text", "");
            }
            return true;
        }
        switch (_edit.handleKey(window, key, mods)) {
            case TextKeyResult::Commit: commitEdit(editor); break;
            case TextKeyResult::TabNext: {  // down the line's fields
                const std::string id = _editId;
                if (commitEdit(editor) && (id == "text" || id == "cond"))
                    beginEdit(editor, id == "text" ? "cond" : "effects", "");
                break;
            }
            case TextKeyResult::TabPrev: commitEdit(editor); break;
            case TextKeyResult::Cancel: cancelEdit(); break;
            case TextKeyResult::Changed: _edit.invalid = false; break;
            default: break;
        }
        return true;
    }
    if (!_drop.empty()) {
        if (key == GLFW_KEY_ESCAPE) _drop.clear();
        return true;
    }
    const LevelTalk* talk = editor.terrain().level.findTalk(te.talkOpen());
    const int at = talk ? talk->nodeIndex(te.talkLine()) : -1;
    if (key == GLFW_KEY_ESCAPE) {
        close(editor);
    } else if (ctrl && key == GLFW_KEY_Z) {
        (mods & GLFW_MOD_SHIFT) ? editor.redo() : editor.undo();
    } else if (ctrl && key == GLFW_KEY_Y) {
        editor.redo();
    } else if ((key == GLFW_KEY_UP || key == GLFW_KEY_DOWN) && talk && !talk->nodes.empty()) {
        const int to = std::clamp(at + (key == GLFW_KEY_UP ? -1 : 1), 0, (int)talk->nodes.size() - 1);
        te.selectTalkLine(talk->nodes[to].id);
    } else if (key == GLFW_KEY_ENTER || key == GLFW_KEY_F2) {
        beginEdit(editor, "text", "");
    } else if (key == GLFW_KEY_INSERT || (ctrl && key == GLFW_KEY_N)) {
        te.addTalkLine();
        _scroll += 1;
        beginEdit(editor, "text", "");
    } else if (key == GLFW_KEY_DELETE) {
        te.removeTalkLine();
    } else if (key == GLFW_KEY_F5) {
        startPreview(editor);
    } else if (key == GLFW_KEY_SPACE && _preview.active() && _preview.choices().empty()) {
        _preview.advance();
    } else if (key >= GLFW_KEY_1 && key <= GLFW_KEY_4 && _preview.active()) {
        _preview.choose(key - GLFW_KEY_1);
    }
    return true;
}

bool TalkEditor::handleChar(Editor& editor, unsigned int cp) {
    if (!isVisible(editor)) return false;
    if (editing() && _edit.handleChar(cp)) _edit.invalid = false;
    return true;
}

bool TalkEditor::handleScroll(Editor& editor, double yoff) {
    if (!isVisible(editor)) return false;
    _scroll -= yoff > 0 ? 1 : yoff < 0 ? -1 : 0;  // (clamped by build)
    return true;
}

}  // namespace mech
