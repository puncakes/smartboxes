#include "editor/document/design_history.h"
#include <utility>

namespace mech {

void DesignHistory::reset(const std::string& json) {
    _current = json;
    _undo.clear();
    _redo.clear();
}

bool DesignHistory::checkpoint(const std::string& json) {
    if (json == _current) return false;
    _undo.push_back(std::move(_current));
    if (_undo.size() > kMaxSteps) _undo.erase(_undo.begin());
    _redo.clear();
    _current = json;
    return true;
}

bool DesignHistory::undo(std::string& out) {
    if (_undo.empty()) return false;
    _redo.push_back(std::move(_current));
    _current = std::move(_undo.back());
    _undo.pop_back();
    out = _current;
    return true;
}

bool DesignHistory::redo(std::string& out) {
    if (_redo.empty()) return false;
    _undo.push_back(std::move(_current));
    _current = std::move(_redo.back());
    _redo.pop_back();
    out = _current;
    return true;
}

}  // namespace mech
