#pragma once
#include "editor/ui/ui_types.h"
#include <vector>
#include <string>

namespace mech {
class Renderer;
class Editor;

class Toolbar {
public:
    void render(Renderer& renderer, const LayoutMetrics& layout, Tool currentTool, bool isSimRunning, int jointFirstBody);
    bool handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout, Tool& currentTool);

    // Single source of truth for toolbar geometry
    struct ButtonSpec { std::string label; double widthPct; UIRect rect; int id; };
    struct Layout { std::vector<ButtonSpec> buttons; std::vector<UIRect> dividers; UIRect runRect; UIRect resetRect; bool hasReset=false; };
    static Layout buildLayout(const LayoutMetrics& layout, bool isSimRunning);
};

} // namespace mech
