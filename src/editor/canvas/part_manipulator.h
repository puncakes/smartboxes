#pragma once
#include "editor/editor_types.h"
#include "robot/robot_design.h"
#include <string>
#include <unordered_map>
#include <vector>

namespace mech {

class Editor;
class Renderer;
class UIManager;
struct EditorCamera;
struct Selection;

// Direct manipulation of the design on the canvas: what the mouse hovers, the selected item's
// resize / rotate / vertex handles, move drags of parts, joint anchors and attachments, and
// snapping of a move drag to other parts' sides (Alt drags freely).
//
// Handle ids: box corners 0-3, edges 4-7, rotate 8; circle radius 9; the selected thruster's
// rotate handle and the selected piston/wheel joint's axis handle have their own ids below;
// polygon vertex i is kVertexHandleBase + i. A multi-selection gets the box handles on the box
// around its parts: they scale the parts about the opposite side (Shift: about the centre, corners
// keep the aspect ratio) and rotate them about the box centre (Shift: 15 degree steps).
class PartManipulator {
public:
    PartManipulator(Editor& editor, RobotDesign& design, Renderer& renderer, UIManager& ui, Selection& selection,
                    EditorCamera& camera)
        : _ed(editor), _design(design), _renderer(renderer), _uiManager(ui), _sel(selection), _cam(camera) {}

    static constexpr int kThrusterRotateHandle = 10;
    static constexpr int kJointAxisHandle = 11;
    static constexpr int kVertexHandleBase = 20;

    // ---- Picking and hover ----
    int pickHandle(Vec2 worldPos) const;  // handle id on the selected item, or -1
    bool hitSelected(Vec2 worldPos) const;  // a click lands on the current selection
    bool pickAny(Vec2 worldPos, SelType& t, int& id) const;  // same order as Editor::handleCanvasClick
    void updateHover();  // per frame: what a click would act on, cursor shape
    // Hover is shared with the properties panel: it reports the list row under the mouse each
    // frame, the canvas reports its own, and either highlights in both places.
    void setUiHover(SelType t, int id) {
        _uiHoverType = t;
        _uiHoverId = id;
    }
    SelType hoverType() const { return _hoverType; }
    int hoverId() const { return _hoverId; }
    SelType uiHoverType() const { return _uiHoverType; }
    int uiHoverId() const { return _uiHoverId; }

    // ---- Drags ----
    enum class DragMode { None, Move, Resize, Rotate };
    void beginMoveDrag(Vec2 worldPos);
    bool beginMultiDrag(Vec2 worldPos, bool toggleOnRelease);  // press on a part of the multi-selection
    void beginHandleDrag(int handle, Vec2 worldPos);
    void updateHandleDrag(Vec2 worldPos, bool shift);
    void updateDrag(Vec2 worldPos);  // move drag of the selection (snapped)
    void resetMultiDrag();  // forget the multi-selection gesture state

    // Gesture state, shared with the canvas input code (Editor::onMouseButton / onCursorPos).
    DragMode dragMode = DragMode::None;
    int dragHandle = -1;
    bool draggingPart = false;
    Vec2 dragStartWorld;  // mouse at press
    Vec2 dragStartPartPos;  // dragged item at press
    std::unordered_map<int, Vec2> dragStartMultiPos;  // part id -> position at press
    std::unordered_map<int, Vec2> dragStartJointAnchors;  // joint id -> anchor at press
    int pendingMultiClickId = -1;  // part clicked inside a multi-selection: resolved on release
    bool pendingCtrl = false;
    bool hasDraggedMulti = false;

    // ---- Drawing ----
    void drawHoverHighlight();
    void drawPartHandles();
    void drawThrusterHandle();
    void drawJointAxisHandle();
    void drawParentLinks();  // selected joint / attachment: outline + link to its parent (/ child)
    void drawSnapGuides();  // design space
    void drawSnapLabels();  // UI pass
    void drawDragLabel();  // UI pass

    // ---- Snapping (part_snap.cpp) ----
    struct SnapBox {
        double minX = 0, maxX = 0, minY = 0, maxY = 0;  // design coords
    };
    void beginSnap();  // after the drag-start state is captured
    bool snapShowing() const;

    // ---- Screenshot aids (--screenshot-select) ----
    void debugSelectPart(int partId, int handle, Vec2 delta);  // ID[:HANDLE:DX:DY]
    void debugMove(SelType t, int id, Vec2 delta);  // [t|j|x|y|s]ID:m:DX:DY (snapped move)
    void debugSelectThruster(int thrusterId, bool drag, Vec2 delta);  // tID[:DX:DY]
    void debugSelectJoint(int jointId, bool drag, Vec2 delta);  // jID[:DX:DY]
    void debugSelectGroup(const std::vector<int>& partIds, int handle, Vec2 delta);  // gID,ID,...[:HANDLE:DX:DY]

private:
    Editor& _ed;
    RobotDesign& _design;
    Renderer& _renderer;
    UIManager& _uiManager;
    Selection& _sel;
    EditorCamera& _cam;

    // Hover
    SelType _hoverType = SelType::None;
    int _hoverId = -1;  // canvas
    SelType _uiHoverType = SelType::None;
    int _uiHoverId = -1;  // properties row
    int _hoverHandle = -1;

    // Handles
    enum class HandleKind { Corner, Edge, Radius, Rotate, Vertex };
    struct PartHandle {
        int id;  // stable per handle
        HandleKind kind;
        Vec2 sign;  // local axis signs (-1/0/1)
        Vec2 world;
    };
    std::vector<PartHandle> partHandles(const DesignPart& p) const;
    static const PartHandle* findHandle(const std::vector<PartHandle>& hs, int id);
    // What the box handles sit on: the selected part, or for a multi-selection a box part around
    // its parts (axis-aligned; turned by the rotation so far while its rotate handle is dragged).
    bool handleFrame(DesignPart& out) const;
    void updateGroupDrag(Vec2 worldPos, bool shift);  // resize / rotate of a multi-selection
    static SnapBox boxOf(const DesignPart& p);  // part_snap.cpp
    bool thrusterRotateHandle(Vec2& base, Vec2& tip, Vec2& handle) const;  // world positions
    bool jointAxisHandle(Vec2& anchor, Vec2& handle) const;  // world positions

    // State captured when a handle drag starts
    DesignPart _dragStartPart;
    double _dragStartMouseAngle = 0.0;
    double _dragStartAxis = 0.0;
    Vec2 _dragStartThrusterDir;
    std::vector<Vec2> _dragStartVerts;
    std::unordered_map<int, Vec2> _dragStartThrusterOff, _dragStartSensorOff, _dragStartRayOff, _dragStartScanOff;
    std::unordered_map<int, DesignPart> _dragStartGroup;  // multi-selection: part id -> part at press
    double _groupTurn = 0.0;  // multi-selection rotate drag: rotation so far

    // Snapping
    struct SnapGuide {
        int axis;  // 0: line x = at, y from..to
        double at, from, to;
    };
    struct SnapGap {
        int axis = -1;
        int dSide = 0, tSide = 0;  // sides: 0 = min, 1 = max
        double a = 0, b = 0, across = 0, value = 0;  // a..b along axis
    };
    std::vector<SnapBox> _snapTargets;  // every part not being dragged, at drag start
    SnapBox _snapDragBox;  // dragged part(s) at drag start
    bool _snapHasBox = false;
    bool _snapFree = false;  // Alt held at the last update
    bool _snapStarted = false;  // moved past the click threshold
    std::vector<SnapGuide> _snapGuides;
    SnapGap _snapGap[2];
    double snapStep() const;  // gap step for the current zoom
    bool snapDisabled() const;
    Vec2 snapMove(Vec2 rawDelta);  // snapped drag delta
    bool snapPointDrag() const;  // dragging a joint anchor / attachment
    std::string moveDragLabel() const;
};

}  // namespace mech
