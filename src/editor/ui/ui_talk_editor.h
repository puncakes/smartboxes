#pragma once
#include "editor/ui/text_edit.h"
#include "editor/ui/ui_types.h"
#include "game/story_save.h"
#include "terrain/level_talk.h"
#include <string>
#include <utility>
#include <vector>

struct GLFWwindow;

namespace mech {
class Renderer;
class Editor;

// The dialog editor: the Level Designer's window for one conversation (TerrainEditor::talkOpen()).
// Modal, built like the Skills & Sessions window: build() makes the geometry that render and hit
// testing share. Left: the lines in order, with their replies. Right: the selected line (who says
// it, the text, when it is said, what it changes, where it goes on, its replies) and a preview that
// plays the conversation against a scratch story. Every edit goes through TerrainEditor
// (story_edit.cpp), so undo and the level file follow.
class TalkEditor {
public:
    static bool isVisible(const Editor& editor);
    void render(Renderer& renderer, const LayoutMetrics& lm, Editor& editor);
    // All return true while visible (modal).
    bool handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                           const LayoutMetrics& lm);
    bool handleKey(Editor& editor, int key, int mods, GLFWwindow* window);
    bool handleChar(Editor& editor, unsigned int cp);
    bool handleScroll(Editor& editor, double yoff);
    // What a control does (the help strip; also --screenshot-tooltip).
    static const char* help(const std::string& id);

private:
    enum class Kind { Button, Field, Row, Drop };
    using Options = std::vector<std::pair<std::string, std::string>>;  // value, label
    struct Widget {
        std::string id, arg;
        Kind kind = Kind::Button;
        UIRect rect;
        std::string label;
        bool on = false;  // Row: selected; Button: lit
        bool enabled = true;
        Options options;  // Drop
    };
    struct Text {
        double x, y, scale;
        std::string text;
        Color color;
    };
    struct Geometry {
        UIRect dialog, left, right, preview, help;
        std::vector<Widget> widgets;
        std::vector<Text> texts;
        std::vector<Widget> menu;  // the open pick list's rows (Kind::Row, id "opt", arg = value), over everything
        UIRect menuBox;
        int rows = 1, count = 0;  // the outline: rows that fit, rows there are
    };
    Geometry build(const LayoutMetrics& lm, Editor& editor);
    void buildLine(Geometry& g, const LayoutMetrics& lm, Editor& editor, const UIRect& area);
    void buildPreview(Geometry& g, const LayoutMetrics& lm, Editor& editor);
    void activate(Editor& editor, const Widget& w);
    void choose(Editor& editor, const std::string& drop, const std::string& value);
    void beginEdit(Editor& editor, const std::string& id, const std::string& arg);
    bool commitEdit(Editor& editor);  // false: the text was refused (the field stays open)
    void cancelEdit() {
        _editId.clear();
        _edit.end();
    }
    bool editing() const { return !_editId.empty(); }
    void startPreview(Editor& editor);
    void close(Editor& editor);

    int _scroll = 0;
    std::string _editId, _editArg;  // the field being edited ("" = none)
    TextEdit _edit;
    std::string _drop;  // id + ":" + arg of the open pick list
    bool _armedDelete = false;  // "Delete conversation" waits for its second click
    // Preview: the conversation as the game would play it, on a story of its own.
    TalkRunner _preview;
    StorySave _story;
    std::string _request;  // where the last effect would have sent the player
    int _previewTalk = 0;
};

}  // namespace mech
