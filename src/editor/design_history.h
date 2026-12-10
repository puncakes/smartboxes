#pragma once
#include <string>
#include <vector>

namespace mech {

// Snapshot-based undo/redo for the robot design. Each snapshot is the
// design's JSON (RobotDesign::toJsonString). The editor calls checkpoint()
// after input events; a step is recorded only when the JSON actually changed.
class DesignHistory {
public:
    static constexpr size_t kMaxSteps = 200;

    // Start a fresh history at `json` (after New / Load / startup).
    void reset(const std::string& json);

    // Record `json` as the new current state if it differs from the last one.
    // Returns true if a step was recorded.
    bool checkpoint(const std::string& json);

    // Move one step back/forward. On success `out` holds the state to restore.
    bool undo(std::string& out);
    bool redo(std::string& out);

    // Replace the current state without recording a step (e.g. after a
    // restore whose re-serialization differs only in formatting).
    void replaceCurrent(const std::string& json) { _current = json; }

    bool canUndo() const { return !_undo.empty(); }
    bool canRedo() const { return !_redo.empty(); }
    const std::string& current() const { return _current; }

private:
    std::string _current;
    std::vector<std::string> _undo;
    std::vector<std::string> _redo;
};

}  // namespace mech
