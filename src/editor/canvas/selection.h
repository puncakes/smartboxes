#pragma once
#include "editor/editor_types.h"
#include <algorithm>
#include <vector>

namespace mech {

// What is selected on the canvas: one item (type + id), or several parts (type MultiPart, ids in
// multiIds, id = -1). Changing it goes through Editor::select(), which also commits pending edits.
struct Selection {
    SelType type = SelType::None;
    int id = -1;
    std::vector<int> multiIds;

    bool is(SelType t) const { return type == t; }
    bool is(SelType t, int itemId) const { return type == t && id == itemId; }
    bool hasMultiPart(int partId) const {
        return std::find(multiIds.begin(), multiIds.end(), partId) != multiIds.end();
    }
};

}  // namespace mech
