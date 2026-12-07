#pragma once
#include "editor/ui/ui_types.h"
#include <string>

struct GLFWwindow;

namespace mech {

// Which characters a field accepts (typed or pasted).
enum class TextFilter { Any, Numeric };

// What a key press asks the owner of the field to do.
enum class TextKeyResult { None, Changed, Commit, Cancel, TabNext, TabPrev };

// Single-line text editing model shared by every UI text field: caret,
// selection, clipboard, word navigation. Rendering lives in ui::drawTextField.
struct TextEdit {
    std::string text;
    int cursor = 0;          // caret index (0..text.size())
    int anchor = 0;          // selection anchor; selection = [min, max) of cursor/anchor
    int viewStart = 0;       // first visible character (horizontal scroll)
    bool active = false;
    bool dragging = false;   // left button held after mouseDown inside the field
    bool invalid = false;    // set by owners (e.g. unparsable number) -> red border
    TextFilter filter = TextFilter::Any;
    double lastInputTime = 0.0;   // caret stays solid shortly after input
    double lastClickTime = -1.0;

    void begin(const std::string& s, TextFilter f, bool selectAll);
    void end();
    void setText(const std::string& s);   // replaces text, caret at end

    bool hasSelection() const { return cursor != anchor; }
    int selStart() const { return cursor < anchor ? cursor : anchor; }
    int selEnd() const { return cursor < anchor ? anchor : cursor; }
    std::string selectedText() const;
    void selectAll();
    void deleteSelection();
    void insert(const std::string& s);    // filtered; replaces selection

    // Returns Changed when the text was modified, or an action for the owner.
    TextKeyResult handleKey(GLFWwindow* window, int key, int mods);
    bool handleChar(unsigned int cp);     // true when text changed

    // Mouse press inside the field rect. Double-click selects all,
    // shift-click extends the selection; dragging is tracked by drawTextField.
    void mouseDown(const UIRect& r, double mx, double scale, bool shift);
    int indexAtX(const UIRect& r, double mx, double scale) const;

    // Text layout shared by hit testing and rendering.
    static double textX(const UIRect& r) { return r.x + 6.0; }
    static double charW(double scale) { return 6.0 * scale; }

private:
    bool accepts(char c) const;
    void moveTo(int pos, bool extend);
    int wordLeft(int pos) const;
    int wordRight(int pos) const;
    void touch();
};

// Evaluates a simple arithmetic expression: numbers (incl. 1e-3), + - * / ( )
// and unary +/-. Returns false on syntax errors or non-finite results.
bool evalNumber(const std::string& s, double& out);

} // namespace mech
