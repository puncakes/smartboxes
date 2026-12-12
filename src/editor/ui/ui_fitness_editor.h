#pragma once
#include "editor/ui/ui_widgets.h"
#include "editor/ui/ui_types.h"
#include "evolution/fitness_config.h"
#include "editor/ui/text_edit.h"
#include <string>
#include <vector>

namespace mech {
class Renderer;
class Editor;
class RobotDesign;

// Modal editor for the weighted-sum fitness function (Editor::training().fitness).
// Geometry is produced by build() and shared by render + hit testing.
class FitnessEditor {
public:
    bool isVisible() const { return _visible; }
    void show() {
        _visible = true;
        cancelEdit();
        _partChooser = -1;
    }
    void hide() {
        _visible = false;
        cancelEdit();
        _partChooser = -1;
    }
    bool isEditing() const { return _editRow >= 0 || _editFooter != Hit::None; }
    // Open the part chooser of term `row` (screenshots); ignored unless that term measures a part.
    void openPartChooser(int row) {
        _partChooser = row;
        _partChooserScroll = 0;
    }

    // Name of the part a term measures: "chest" for -1, else the part's name ("part<id>" unnamed,
    // "#<id> missing" when the design has no such part).
    static std::string partLabel(const RobotDesign& design, int partId);
    // FitnessConfig::formula() with the design's part names.
    static std::string formula(const FitnessConfig& cfg, const RobotDesign& design);

    void render(Renderer& renderer, const LayoutMetrics& lm, Editor& editor);
    // All return true when consumed (modal consumes everything while visible).
    bool handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                           const LayoutMetrics& lm);
    bool handleKey(Editor& editor, int key, int mods, GLFWwindow* window);
    bool handleChar(unsigned int cp);
    bool handleScroll(Editor& editor, double yoff, double mx, double my, const LayoutMetrics& lm);

private:
    enum class Hit {
        None,
        Toggle,
        Weight,
        Param,
        Param2,
        Part,  // a term's part cell: opens the part chooser
        PartItem,  // an entry of the open part chooser
        Remove,
        CatalogItem,
        StopOnFall,
        ScoreDelay,
        HandsOff,
        Rounds,
        Preset,
        Save,
        Load,
        Reset,
        Close,
        Panel
    };
    // Editable value fields of a term row.
    enum Field { FieldWeight = 0, FieldParam = 1, FieldParam2 = 2 };
    struct Widget {
        Hit hit;
        int index;
        UIRect rect;
    };
    struct TermRow {
        int termIndex;
        UIRect row, toggle, part, weight, param, param2, remove;
        bool hasPart, hasParam, hasParam2;
        const UIRect& field(int f) const { return f == FieldParam ? param : f == FieldParam2 ? param2 : weight; }
    };
    struct CatalogRow {
        int catalogIndex;
        bool isHeader;
        std::string label;
        UIRect rect;
    };
    // An entry of the part chooser: the chest (-1) or a part of the design.
    struct PartItem {
        int partId;
        std::string label;
        UIRect rect;
    };
    struct Geometry {
        UIRect dialog, termList, catalog;
        double titleY, formulaY, footerHintY, noteY;
        double rowH;
        int visibleTermRows, visibleCatalogRows;
        std::vector<TermRow> termRows;
        std::vector<Widget> widgets;  // buttons + toggles outside the lists
        std::vector<CatalogRow> catalogRows;
        // The open part chooser (chooserOpen: its term row is visible and measures a part).
        bool chooserOpen = false;
        UIRect chooser;
        int chooserCount = 0, chooserVisible = 0;  // entries in all / on screen
        std::vector<PartItem> partItems;  // the visible entries
    };
    // Every catalog row (rect unset): one header per category, in first-appearance order,
    // followed by all of that category's terms, wherever they sit in fitnessTermCatalog().
    static std::vector<CatalogRow> allCatalogRows();
    Geometry build(const LayoutMetrics& lm, const FitnessConfig& cfg, const RobotDesign& design) const;
    void buildPartChooser(Geometry& g, const LayoutMetrics& lm, const FitnessConfig& cfg,
                          const RobotDesign& design) const;
    Hit hitTest(const Geometry& g, double mx, double uiY, int& index) const;

    void beginEdit(int row, int field, const FitnessConfig& cfg, bool selectAll);
    void commitEdit(FitnessConfig& cfg);
    void cancelEdit() {
        _editRow = -1;
        _editFooter = Hit::None;
        _edit.end();
    }
    void beginFooterEdit(Hit field, const FitnessConfig& cfg, bool selectAll);
    ui::TooltipTimer _tip;
    void tabEdit(FitnessConfig& cfg, int dir);

    bool _visible = false;
    int _termScroll = 0;
    int _catalogScroll = 0;
    int _editRow = -1;
    int _editField = FieldWeight;
    Hit _editFooter = Hit::None;  // footer field being edited (not a term): ScoreDelay or Rounds
    int _partChooser = -1;  // term whose part chooser is open, -1 = closed
    int _partChooserScroll = 0;
    TextEdit _edit;
    mutable int _visibleTermRows = 1;  // from last build, for Tab scrolling
};

}  // namespace mech
