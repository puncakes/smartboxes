#pragma once
#include "editor/ui/ui_types.h"
#include <string>
#include <vector>
#include <unordered_map>

namespace mech {
class Renderer;
class Editor;

struct LibraryItem {
    std::string id;          // internal id: "box", "circle", "joint", "thruster", "select"
    std::string label;       // display name
    std::string description; // subtitle
    std::string category;    // category name
    Tool tool;               // tool to activate
    std::string shortcut;    // e.g. "B"
    bool isAction = false;   // if true, triggers action instead of tool (e.g. Delete)
};

struct LibraryCategory {
    std::string name;
    std::vector<LibraryItem> items;
};

class LibraryPanel {
public:
    LibraryPanel();

    void render(Renderer& renderer, const LayoutMetrics& layout, Tool currentTool, bool isSimRunning);

    bool handleMouseButton(Editor& editor, int button,int action,int mods,double mx,double my, const LayoutMetrics& layout);
    bool handleKey(int key,int scancode,int action,int mods);
    bool handleChar(unsigned int cp);
    bool handleScroll(double xoff,double yoff,double mx,double my, const LayoutMetrics& layout);

    bool isEditingSearch() const { return _editingSearch; }
    const std::string& searchQuery() const { return _searchQuery; }
    void setSearchQuery(const std::string& q){ _searchQuery=q; }
    void cancelSearchEdit(){ _editingSearch=false; _searchEditBuf=_searchQuery; }
    void commitSearchEdit(){ _searchQuery=_searchEditBuf; _editingSearch=false; _scrollOffset=0; }
    void blurSearchIfEditing(){ if(_editingSearch) commitSearchEdit(); }

public:
    UIRect searchFieldRect(const LayoutMetrics& layout) const;
private:
    std::vector<LibraryCategory> _categories;
    std::unordered_map<std::string,bool> _collapsed; // category -> collapsed
    std::string _searchQuery;
    std::string _searchEditBuf;
    bool _editingSearch = false;
    double _scrollOffset = 0.0;

    std::string lower(const std::string& s) const;
    bool matchesSearch(const LibraryItem& it, const std::string& qLower) const;
    void buildDefaultCategories();
    double contentHeight(const LayoutMetrics& layout) const;
};

} // namespace mech
