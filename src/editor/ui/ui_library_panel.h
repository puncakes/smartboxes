#pragma once
#include "editor/ui/ui_types.h"
#include "editor/ui/library_layout.h"
#include "editor/ui/text_edit.h"
#include <string>
#include <vector>
#include <unordered_map>

namespace mech {
class Renderer;
class Editor;

class LibraryPanel {
public:
    LibraryPanel();

    void render(Renderer& renderer, const LayoutMetrics& layout, Tool currentTool, bool isSimRunning,
                const std::string& activePreset = "");

    bool handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout);
    bool handleKey(int key,int scancode,int action,int mods, GLFWwindow* window);
    bool handleChar(unsigned int cp);
    bool handleScroll(double xoff,double yoff,double mx,double my, const LayoutMetrics& layout);

    bool isEditingSearch() const { return _search.active; }
    const std::string& searchQuery() const { return _searchQuery; }
    void setSearchQuery(const std::string& q){ _searchQuery=q; }
    // The query filters live while typing, so blurring just ends editing.
    void blurSearchIfEditing(){ _search.end(); }

public:
    UIRect searchFieldRect(const LayoutMetrics& layout) const;
private:
    std::vector<LibraryCategory> _categories;
    std::unordered_map<std::string,bool> _collapsed; // category -> collapsed
    std::string _searchQuery;
    TextEdit _search;
    double _scrollOffset = 0.0;

    void buildDefaultCategories();
    // legacy helpers now delegate to LibraryLayout
    std::string lower(const std::string& s) const;
    bool matchesSearch(const LibraryItem& it, const std::string& qLower) const;
    double contentHeight(const LayoutMetrics& layout) const;
};

} // namespace mech
