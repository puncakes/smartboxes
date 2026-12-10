#pragma once
#include "editor/ui/ui_types.h"
#include <string>

namespace mech {
class Renderer;

// Small modal asking what to do with unsaved changes: Save / Don't Save / Cancel.
class ConfirmDialog {
public:
    enum class Choice { None, Save, Discard, Cancel };

    bool isVisible() const { return _visible; }
    void show(const std::string& message) {
        _visible = true;
        _message = message;
    }
    void hide() { _visible = false; }

    void render(Renderer& r, const LayoutMetrics& lm);
    // Both consume all input while visible; a non-None choice hides the dialog.
    Choice handleMouseButton(int button, int action, double mx, double my, const LayoutMetrics& lm);
    Choice handleKey(int key);

private:
    struct Geometry {
        UIRect dialog, save, discard, cancel;
        double titleY, msgY;
    };
    Geometry build(const LayoutMetrics& lm) const;

    bool _visible = false;
    std::string _message;
};

}  // namespace mech
