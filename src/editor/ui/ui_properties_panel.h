#pragma once
#include "editor/ui/ui_types.h"
#include "editor/ui/properties_layout.h"
#include <string>
#include <vector>

namespace mech {
class Renderer;
class Editor;
class RobotDesign;

class PropertiesPanel {
public:
    void render(Renderer& renderer, const LayoutMetrics& layout, Editor& editor);
    bool handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout);
};

} // namespace mech
