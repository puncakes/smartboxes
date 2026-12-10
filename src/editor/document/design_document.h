#pragma once
#include "editor/document/design_history.h"
#include "robot/robot_design.h"
#include <string>

namespace mech {

// The design being edited, with its undo history and unsaved-changes tracking. Undo is snapshot
// based: a step is the design's JSON (RobotDesign::toJsonString), so anything that JSON leaves out
// (fitness, training parameters, file links) is neither undone nor counted as a change.
struct DesignDocument {
    RobotDesign design;
    DesignHistory history;
    std::string fileOnDisk;  // file the design was last loaded from / saved to ("" = untitled)
    bool dirty = false;  // differs from what was last saved / loaded / created

    // Records an undo step if the design changed, and refreshes `dirty`.
    void checkpoint() {
        const std::string json = design.toJsonString();
        history.checkpoint(json);
        dirty = (json != _savedJson);
    }
    void refreshDirty() { dirty = (design.toJsonString() != _savedJson); }
    // The design as it is now is what is on disk.
    void markSaved() {
        _savedJson = design.toJsonString();
        history.checkpoint(_savedJson);
        dirty = false;
    }
    // New baseline after New / Load / startup: no undo steps, not dirty.
    void resetHistory() {
        _savedJson = design.toJsonString();
        history.reset(_savedJson);
        dirty = false;
    }
    // Replaces the design by an undo / redo snapshot.
    void restore(const std::string& json) {
        design.fromJsonString(json);
        history.replaceCurrent(design.toJsonString());
        dirty = (history.current() != _savedJson);
    }

private:
    std::string _savedJson;  // design JSON at the last save / load / new
};

}  // namespace mech
