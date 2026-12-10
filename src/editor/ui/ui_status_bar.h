#pragma once
#include "editor/ui/ui_types.h"

namespace mech {
class Renderer;
class Editor;

class StatusBar {
public:
    void render(Renderer& renderer, const LayoutMetrics& layout, Editor& editor);
    UIRect sessionsRect{};  // "N sessions training" (click: Skills & Sessions window); set by render
};

}  // namespace mech
