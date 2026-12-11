#pragma once
#include "editor/editor_types.h"
#include "mech_math.h"
#include <string>

namespace mech {

class Editor;
class Renderer;
class RobotDesign;
class UIManager;
struct Selection;

// The canvas tools: which tool is active and its in-progress state, the clipboard of copied parts,
// and re-parenting of the selected joint or attachment (slots "A" / "B" for a joint's bodies,
// "host" for an attachment's part).
class CanvasTools {
public:
    CanvasTools(Editor& editor, RobotDesign& design, Renderer& renderer, UIManager& ui, Selection& selection)
        : _ed(editor), _design(design), _renderer(renderer), _uiManager(ui), _sel(selection) {}

    // ---- Active tool ----
    Tool tool = Tool::Select;
    int jointFirstBody = -1;  // AddJoint: the first part clicked (-1 = none yet)
    std::string presetId;  // catalog entry placed by Tool::PlacePreset (robot/part_catalog.h; its file stem)
    // Places catalog entry `id` as a click at worldPos would: mounted on the part there (the click snaps
    // to a socket nearby), a root freely or onto the part under it. False (with a toast) if refused.
    bool placeCatalog(const std::string& id, Vec2 worldPos);
    void setTool(Tool t) {
        tool = t;
        jointFirstBody = -1;
    }
    void applyTool(Vec2 worldPos);  // a canvas click with any tool but Select: places its item

    // ---- Copy / paste of the selected part(s) with their joints and attachments ----
    void selectAll();
    void copySelection();
    void pasteClipboard(bool atCursor);  // atCursor: centred on the mouse if it is over the canvas
    void duplicateSelection();

    // ---- Parents of the selection ----
    std::string parentChooser;  // slot whose inline part list is open ("" = none)
    std::string pickParentSlot;  // slot waiting for a canvas click ("" = off)
    // Parent part ids of the current selection: A (or host) and B (joints), -1 if none.
    void selectionParents(int& parent, int& child) const;
    void setParent(const std::string& slot, int partId);

private:
    Editor& _ed;
    RobotDesign& _design;
    Renderer& _renderer;
    UIManager& _uiManager;
    Selection& _sel;

    void addPartAt(Vec2 worldPos);
    void jointToolClick(Vec2 worldPos);
    void addThrusterAt(Vec2 worldPos);
    void addSensorAt(Vec2 worldPos);
    void addRaySensorAt(Vec2 worldPos);
    void addScannerAt(Vec2 worldPos);
    void placePresetAt(Vec2 worldPos);

    std::string _clipboard;  // copied fragment (design JSON with a clipboard marker)
    int _pasteCount = 0;  // consecutive pastes without the cursor, for the offset
};

}  // namespace mech
