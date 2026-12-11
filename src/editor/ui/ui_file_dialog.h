#pragma once
#include "editor/ui/ui_types.h"
#include "editor/ui/text_edit.h"
#include <filesystem>
#include <string>
#include <vector>

namespace mech {
class Renderer;

// RobotPack: a robot as one file (export / import); Level: a level file to bring into My Levels.
enum class FileDialogPurpose { Design, Fitness, Network, Terrain, RobotPack, Level };

// Modal file browser used for Save/Load of robot designs and fitness functions.
// Folder, filename and recent files are remembered separately per purpose.
class FileDialog {
public:
    FileDialog();

    bool isVisible() const { return _visible; }
    FileDialogPurpose purpose() const { return _purpose; }

    void show(bool save, FileDialogPurpose p);
    void hide() { _visible = false; }

    // Last confirmed path per purpose (relative default until first confirm).
    const std::string& designFilename() const { return state(FileDialogPurpose::Design).lastPath; }
    void setLastPath(FileDialogPurpose p, const std::string& path) { state(p).lastPath = path; }
    // The name the next show() of that purpose starts with.
    void setFilename(FileDialogPurpose p, const std::string& name) { state(p).filename = name; }

    void render(Renderer& renderer, const LayoutMetrics& lm);
    // All handlers consume input while visible. On confirm they set outPath
    // (absolute) + outSave, hide the dialog and return true via `confirmed`.
    bool handleMouseButton(int button, int action, int mods, double mx, double my, const LayoutMetrics& lm,
                           std::string& outPath, bool& outSave, bool& confirmed);
    bool handleKey(int key, int mods, GLFWwindow* window, std::string& outPath, bool& outSave, bool& confirmed);
    bool handleChar(unsigned int cp);
    bool handleScroll(double yoff, double mx, double my, const LayoutMetrics& lm);

private:
    using Path = std::filesystem::path;

    struct Entry {
        std::string name;
        bool isDir = false;
        bool isParent = false;  // ".."
        std::string size;  // formatted, files only
        std::string modified;  // formatted
    };
    struct Place {
        std::string label;
        Path dir;
        std::string file;  // for Recent entries
        bool isHeader = false;
    };
    struct PurposeState {
        Path dir;  // empty until first open
        std::string filename;
        std::string lastPath;
        std::vector<std::string> recent;
    };

    enum class Hit { None, Panel, Back, Up, Place, Entry, Name, JsonOnly, Ok, Cancel };
    struct Geometry {
        UIRect dialog, back, up, places, list, listHeader, name, jsonOnly, jsonHit, ok, cancel;
        double titleY = 0, pathY = 0, messageY = 0, rowH = 0, placeRowH = 0;
        int visibleRows = 1;
        double sizeColX = 0, dateColX = 0;
    };
    Geometry build(const LayoutMetrics& lm) const;
    Hit hitTest(const Geometry& g, double mx, double uiY, int& index) const;

    PurposeState& state(FileDialogPurpose p) { return _states[(int)p]; }
    const PurposeState& state(FileDialogPurpose p) const { return _states[(int)p]; }

    void refresh();
    void buildPlaces();
    bool navigate(const Path& dir, bool pushHistory = true);
    void select(int index);
    void ensureVisible();
    bool confirm(std::string& outPath, bool& outSave);
    void setMessage(const std::string& m, bool error) {
        _message = m;
        _messageIsError = error;
    }
    int maxScroll() const;
    void onNameEdited();
    void autocomplete();

    PurposeState _states[6];
    bool _visible = false;
    bool _save = false;
    FileDialogPurpose _purpose = FileDialogPurpose::Design;

    Path _dir;
    std::vector<Entry> _entries;
    std::vector<Place> _places;
    std::vector<Path> _backStack;
    int _selected = -1;
    bool _dirSelectedLast = false;  // Enter opens selected folder unless the name was typed since
    int _scroll = 0;
    int _visibleRows = 10;  // updated from geometry each render
    TextEdit _name;  // always active while visible
    bool _jsonOnly = true;
    std::string _message;
    bool _messageIsError = false;
    bool _pendingOverwrite = false;
    double _lastClickTime = -1.0;
    int _lastClickIndex = -1;
};

}  // namespace mech
