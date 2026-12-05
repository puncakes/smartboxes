#pragma once
#include "editor/ui/ui_types.h"
#include <string>

namespace mech {
class Renderer;

class FileDialog {
public:
    bool isVisible() const { return _showSave || _showLoad; }
    bool isSaveDialog() const { return _showSave; }
    bool isLoadDialog() const { return _showLoad; }
    bool isEditingFilename() const { return _editingFilename; }
    const std::string& filenameEditBuf() const { return _filenameEditBuf; }
    const std::string& filename() const { return _filename; }

    void showSave(const std::string& cur) { _showSave=true; _showLoad=false; _filename=cur; _filenameEditBuf=cur; _editingFilename=false; }
    void showLoad(const std::string& cur) { _showLoad=true; _showSave=false; _filename=cur; _filenameEditBuf=cur; _editingFilename=false; }
    void hide() { _showSave=false; _showLoad=false; _editingFilename=false; }
    void setFilename(const std::string& f) { _filename=f; }
    void setEditBuf(const std::string& b) { _filenameEditBuf=b; }
    void setEditing(bool e) { _editingFilename=e; }
    std::string& editBufRef() { return _filenameEditBuf; }
    std::string& filenameRef() { return _filename; }

    // Geometry helpers – must match rendering and hit test
    UIRect dialogRect(const LayoutMetrics& layout) const;
    UIRect fieldRect(const LayoutMetrics& layout) const;
    UIRect okButtonRect(const LayoutMetrics& layout) const;
    UIRect cancelButtonRect(const LayoutMetrics& layout) const;

    void render(Renderer& renderer, const LayoutMetrics& layout);
    // returns true if consumed; handles clicks inside dialog, updates buffers via manager state
    bool handleMouseButton(int button,int action,int mods,double mx,double my, const LayoutMetrics& layout,
                           std::string& outFilename, bool& doSave, bool& doLoad);

private:
    bool _showSave = false;
    bool _showLoad = false;
    bool _editingFilename = false;
    std::string _filename = "robot.json";
    std::string _filenameEditBuf = "robot.json";
};

} // namespace mech
