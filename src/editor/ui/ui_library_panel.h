#pragma once
#include "editor/ui/ui_types.h"
#include "editor/ui/library_layout.h"
#include "editor/ui/text_edit.h"
#include "editor/ui/ui_widgets.h"
#include <functional>
#include <string>
#include <vector>
#include <unordered_map>

namespace mech {
class Renderer;
class Editor;

class LibraryPanel {
public:
    LibraryPanel();

    // `levelMode`: terrain edit mode, where the panel is the Level Library (what can be placed on a
    // terrain) and `placing` the element being placed (TerrainEditor::placing()).
    // The level designer's palette: what its mode (TerrainEditor::Mode as an int) can place.
    // `events`: the terrain is a level, so the Story mode offers event scripting.
    void setLevelPalette(int mode, bool events);
    void render(Renderer& renderer, const LayoutMetrics& layout, Tool currentTool, bool isSimRunning,
                const std::string& activePreset = "", bool levelMode = false, const std::string& placing = "");

    bool handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                           const LayoutMetrics& layout);
    bool handleKey(int key, int scancode, int action, int mods, GLFWwindow* window);
    bool handleChar(unsigned int cp);
    bool handleScroll(double xoff, double yoff, double mx, double my, const LayoutMetrics& layout);

    // The campaign level that has to be won before a catalog part can be used ("Scrap Run"; "" =
    // free). Set by the editor: the campaign hands parts out as its levels are won. Unset = nothing is locked.
    std::function<std::string(const std::string& catalogId)> lockReason;
    // RenderSettings::advancedParts (set by the editor): the plain building blocks are listed too.
    // Null = everything is listed.
    const bool* advanced = nullptr;

    bool isEditingSearch() const { return _search.active; }
    const std::string& searchQuery() const { return _searchQuery; }
    // The query filters live while typing, so blurring just ends editing.
    void blurSearchIfEditing() { _search.end(); }
    // --screenshot-place "find:TEXT": the filter as if typed.
    void debugSetSearch(const std::string& query) {
        _searchQuery = query;
        _scrollOffset = 0.0;
    }

public:
    UIRect searchFieldRect(const LayoutMetrics& layout) const;

private:
    std::vector<LibraryCategory> _categories;
    std::vector<LibraryCategory> _basicCategories;  // _categories without the `advanced` ones
    std::vector<LibraryCategory> _levelCategories;  // the Level Library; item ids = TerrainEditor::armPlace ids
    bool _levelMode = false;  // which of the two the panel shows (set every frame by render)
    bool showAdvanced() const { return !advanced || *advanced; }
    const std::vector<LibraryCategory>& cats() const {
        return _levelMode ? _levelCategories : showAdvanced() ? _categories : _basicCategories;
    }
    ui::TooltipTimer _tip;  // the Advanced checkbox
    std::unordered_map<std::string, bool> _collapsed;  // category -> collapsed
    std::string _searchQuery;
    TextEdit _search;
    double _scrollOffset = 0.0;

    void buildDefaultCategories();
    void buildLevelCategories();
    bool _levelEvents = false;  // the Story palette lists events (the terrain is a level)
    int _levelPalette = 0;  // TerrainEditor::Mode whose palette _levelCategories holds
    // legacy helpers now delegate to LibraryLayout
    std::string lower(const std::string& s) const;
    bool matchesSearch(const LibraryItem& it, const std::string& qLower) const;
    double contentHeight(const LayoutMetrics& layout) const;
};

}  // namespace mech
