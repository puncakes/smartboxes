#include "editor/ui/text_edit.h"
#include <GLFW/glfw3.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>

namespace mech {

namespace {
#ifdef __APPLE__
constexpr int kCmdMod = GLFW_MOD_SUPER;  // Cmd+A/C/X/V, Cmd+Left/Right = Home/End
constexpr int kWordMod = GLFW_MOD_ALT;  // Alt+Left/Right, Alt+Backspace
#else
constexpr int kCmdMod = GLFW_MOD_CONTROL;
constexpr int kWordMod = GLFW_MOD_CONTROL;
#endif

bool isWordChar(char c) {
    return std::isalnum((unsigned char)c) || c == '_' || c == '.';
}
}  // namespace

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
void TextEdit::begin(const std::string& s, TextFilter f, bool selAll) {
    text = s;
    filter = f;
    active = true;
    dragging = false;
    invalid = false;
    viewStart = 0;
    cursor = (int)text.size();
    anchor = selAll ? 0 : cursor;
    lastClickTime = -1.0;
    touch();
}

void TextEdit::end() {
    active = false;
    dragging = false;
    invalid = false;
    text.clear();
    cursor = anchor = viewStart = 0;
}

void TextEdit::setText(const std::string& s) {
    text = s;
    cursor = anchor = (int)text.size();
    touch();
}

std::string TextEdit::selectedText() const {
    return text.substr(selStart(), selEnd() - selStart());
}

void TextEdit::selectAll() {
    anchor = 0;
    cursor = (int)text.size();
}

void TextEdit::deleteSelection() {
    if (!hasSelection()) return;
    int s = selStart();
    text.erase(s, selEnd() - s);
    cursor = anchor = s;
}

bool TextEdit::accepts(char c) const {
    if (c < 32 || c >= 127) return false;
    if (filter == TextFilter::Numeric)
        return std::isdigit((unsigned char)c) || std::string(".-+eE*/() ").find(c) != std::string::npos;
    return true;
}

void TextEdit::insert(const std::string& s) {
    std::string clean;
    for (char c : s)
        if (accepts(c)) clean.push_back(c);
    if (clean.empty()) return;
    deleteSelection();
    text.insert(cursor, clean);
    cursor += (int)clean.size();
    anchor = cursor;
    touch();
}

void TextEdit::touch() {
    lastInputTime = glfwGetTime();
}

void TextEdit::moveTo(int pos, bool extend) {
    cursor = std::clamp(pos, 0, (int)text.size());
    if (!extend) anchor = cursor;
    touch();
}

int TextEdit::wordLeft(int pos) const {
    while (pos > 0 && !isWordChar(text[pos - 1])) --pos;
    while (pos > 0 && isWordChar(text[pos - 1])) --pos;
    return pos;
}

int TextEdit::wordRight(int pos) const {
    int n = (int)text.size();
    while (pos < n && !isWordChar(text[pos])) ++pos;
    while (pos < n && isWordChar(text[pos])) ++pos;
    return pos;
}

// ---------------------------------------------------------------------------
// Input
// ---------------------------------------------------------------------------
TextKeyResult TextEdit::handleKey(GLFWwindow* window, int key, int mods) {
    bool shift = (mods & GLFW_MOD_SHIFT) != 0;
    bool cmd = (mods & kCmdMod) != 0;
    bool word = (mods & kWordMod) != 0;

    switch (key) {
        case GLFW_KEY_ENTER:
        case GLFW_KEY_KP_ENTER: return TextKeyResult::Commit;
        case GLFW_KEY_ESCAPE: return TextKeyResult::Cancel;
        case GLFW_KEY_TAB: return shift ? TextKeyResult::TabPrev : TextKeyResult::TabNext;

        case GLFW_KEY_LEFT:
            if (cmd && !word)
                moveTo(0, shift);
            else if (word)
                moveTo(wordLeft(cursor), shift);
            else if (hasSelection() && !shift)
                moveTo(selStart(), false);
            else
                moveTo(cursor - 1, shift);
            return TextKeyResult::None;
        case GLFW_KEY_RIGHT:
            if (cmd && !word)
                moveTo((int)text.size(), shift);
            else if (word)
                moveTo(wordRight(cursor), shift);
            else if (hasSelection() && !shift)
                moveTo(selEnd(), false);
            else
                moveTo(cursor + 1, shift);
            return TextKeyResult::None;
        case GLFW_KEY_HOME: moveTo(0, shift); return TextKeyResult::None;
        case GLFW_KEY_END: moveTo((int)text.size(), shift); return TextKeyResult::None;

        case GLFW_KEY_BACKSPACE:
            if (!hasSelection()) {
                if (cursor == 0) return TextKeyResult::None;
                anchor = cmd && !word ? 0 : (word ? wordLeft(cursor) : cursor - 1);
            }
            deleteSelection();
            touch();
            return TextKeyResult::Changed;
        case GLFW_KEY_DELETE:
            if (!hasSelection()) {
                if (cursor >= (int)text.size()) return TextKeyResult::None;
                anchor = word ? wordRight(cursor) : cursor + 1;
            }
            deleteSelection();
            touch();
            return TextKeyResult::Changed;
        default: break;
    }

    if (cmd) {
        switch (key) {
            case GLFW_KEY_A:
                selectAll();
                touch();
                return TextKeyResult::None;
            case GLFW_KEY_C:
                if (hasSelection() && window) glfwSetClipboardString(window, selectedText().c_str());
                return TextKeyResult::None;
            case GLFW_KEY_X:
                if (!hasSelection()) return TextKeyResult::None;
                if (window) glfwSetClipboardString(window, selectedText().c_str());
                deleteSelection();
                touch();
                return TextKeyResult::Changed;
            case GLFW_KEY_V: {
                const char* clip = window ? glfwGetClipboardString(window) : nullptr;
                if (!clip) return TextKeyResult::None;
                std::string before = text;
                insert(clip);
                return text != before ? TextKeyResult::Changed : TextKeyResult::None;
            }
            default: break;
        }
    }
    return TextKeyResult::None;
}

bool TextEdit::handleChar(unsigned int cp) {
    if (cp >= 127 || !accepts((char)cp)) return false;
    insert(std::string(1, (char)cp));
    return true;
}

int TextEdit::indexAtX(const UIRect& r, double mx, double scale) const {
    int i = viewStart + (int)std::lround((mx - textX(r)) / charW(scale));
    return std::clamp(i, 0, (int)text.size());
}

void TextEdit::mouseDown(const UIRect& r, double mx, double scale, bool shift) {
    double now = glfwGetTime();
    bool dbl = lastClickTime >= 0 && now - lastClickTime < 0.35;
    lastClickTime = dbl ? -1.0 : now;  // a third click starts over
    if (dbl) {
        selectAll();
        dragging = false;
    } else {
        moveTo(indexAtX(r, mx, scale), shift);
        dragging = true;
    }
    touch();
}

// ---------------------------------------------------------------------------
// Expression evaluation (recursive descent)
// ---------------------------------------------------------------------------
namespace {
struct ExprParser {
    const std::string& s;
    size_t i = 0;
    bool ok = true;

    void ws() {
        while (i < s.size() && s[i] == ' ') ++i;
    }
    bool eat(char c) {
        ws();
        if (i < s.size() && s[i] == c) {
            ++i;
            return true;
        }
        return false;
    }

    double primary() {
        ws();
        if (eat('(')) {
            double v = expr();
            if (!eat(')')) ok = false;
            return v;
        }
        if (eat('-')) return -primary();
        if (eat('+')) return primary();
        const char* start = s.c_str() + i;
        char* end = nullptr;
        double v = std::strtod(start, &end);
        if (end == start) {
            ok = false;
            return 0;
        }
        i += (size_t)(end - start);
        return v;
    }
    double term() {
        double v = primary();
        while (ok) {
            if (eat('*'))
                v *= primary();
            else if (eat('/'))
                v /= primary();
            else
                break;
        }
        return v;
    }
    double expr() {
        double v = term();
        while (ok) {
            if (eat('+'))
                v += term();
            else if (eat('-'))
                v -= term();
            else
                break;
        }
        return v;
    }
};
}  // namespace

bool evalNumber(const std::string& s, double& out) {
    ExprParser p{s};
    double v = p.expr();
    p.ws();
    if (!p.ok || p.i != s.size() || !std::isfinite(v)) return false;
    out = v;
    return true;
}

}  // namespace mech
