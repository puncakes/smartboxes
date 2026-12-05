#pragma once
#include "editor/ui/ui_types.h"

namespace mech {
class Renderer;
class Editor;

class Toolbar {
public:
    void render(Renderer& renderer, const LayoutMetrics& layout, Tool currentTool, bool isSimRunning, int jointFirstBody);
    bool handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout, Tool& currentTool);
};

} // namespace mech
