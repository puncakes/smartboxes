#pragma once
#include "editor/ui/ui_types.h"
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

private:
    // helpers to create rows; they are shared between render and hit test to ensure geometry matches
    struct FieldEntry {
        std::string fieldName;
        std::string label;
        std::string valueStr; // displayed value
        UIRect fieldRect;
        int partId = -1;
        bool isButton = false; // e.g., delete, toggle
        std::string buttonLabel;
        UIRect buttonRect;
    };

    // Build list of interactive entries for current state (mirrors rendering code)
    // Used by handleMouseButton to avoid duplicating layout math inline.
    // We compute curY exactly as render does, in same order.
    void buildEntries(const LayoutMetrics& layout, Editor& editor,
                      std::vector<FieldEntry>& fields,
                      std::vector<UIRect>& selectableRows,
                      std::vector<int>& selectableIds, // parallel to rows: part/joint/thruster ids
                      std::vector<SelType>& selectableTypes,
                      std::vector<UIRect>& buttonRects,
                      std::vector<std::string>& buttonIds);

    void renderNoneSelection(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY);
    void renderMultiPart(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY);
    void renderPart(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY);
    void renderJoint(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY);
    void renderThruster(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY);
    void renderSensor(Renderer& renderer, const LayoutMetrics& layout, Editor& editor, double px, double& curY);

    void handleSelectRow(Editor& editor, const std::vector<UIRect>& rows, const std::vector<int>& ids, const std::vector<SelType>& types, double mx,double my, const LayoutMetrics& layout);
};

} // namespace mech
