#pragma once
#include "robot/controller_layout.h"
#include "editor/ui/ui_types.h"
#include "editor/ui/text_edit.h"
#include <string>
#include <vector>

struct GLFWwindow;

namespace mech {
class Renderer;
class Editor;
struct GenStats;

// "Skills & Sessions" window: the networks of one controller (master, skills
// or its single network) and every background training session. Modal, like
// the fitness editor. Left: two selectable lists; right: the selected row's
// details (a network's setup, or a session's live view, graph and controls).
// Geometry comes from build() and is shared by render and hit testing.
class SkillTrainer {
public:
    bool isVisible() const { return _visible; }
    // `select`: a slot label ("main:skill:walk"), "s<id>" (a session) or "" (keep).
    void show(const std::string& select) {
        _visible = true;
        _armed.clear();
        if (!select.empty()) _pendingSelect = select;
    }
    void hide();

    void render(Renderer& renderer, const LayoutMetrics& lm, Editor& editor);
    // All return true while visible (modal).
    bool handleMouseButton(Editor& editor, int button, int action, int mods, double mx, double my,
                           const LayoutMetrics& lm);
    bool handleKey(Editor& editor, int key, int mods, GLFWwindow* window);
    bool handleChar(Editor& editor, unsigned int cp);
    bool handleScroll(Editor& editor, double yoff, double mx, double my, const LayoutMetrics& lm);

private:
    enum class Kind { Button, Toggle, Check, Field, Row };
    struct Widget {
        std::string id, arg;  // what it does (see ui_help skillTrainerHelp) and its target
        Kind kind = Kind::Button;
        UIRect rect;
        std::string label, right;  // Row: left / right text
        Color labelColor{0.85, 0.86, 0.90}, rightColor{0.6, 0.62, 0.68};
        bool on = false;  // Toggle / Check state, Row selected
        bool enabled = true;
    };
    struct Text {
        double x, y, scale;
        std::string text;
        Color color;
    };
    struct Geometry {
        UIRect dialog, left, right, help;
        UIRect netList, sesList;  // list frames (scrolling)
        std::vector<Widget> widgets;
        std::vector<Text> texts;
        std::vector<std::pair<UIRect, Color>> fills;  // section backgrounds, warnings
        // Session selected: live view + progress graph.
        int viewSession = -1;
        UIRect view, graph;
        std::vector<GenStats> history;
        bool viewEmpty = false;  // nothing to show yet (starting)
        int netRows = 1, sesRows = 1, netCount = 0, sesCount = 0;
    };
    Geometry build(const LayoutMetrics& lm, Editor& editor);
    void buildNetworkDetails(Geometry& g, const LayoutMetrics& lm, Editor& editor, const std::string& spec);
    // buildNetworkDetails sections, top to bottom (ui_skill_trainer_layout.cpp).
    struct DetailsColumn;
    void detailsIntro(DetailsColumn& c, Editor& editor, const TrainTarget& t);
    void detailsSavedNetwork(DetailsColumn& c, Editor& editor, const TrainTarget& t);
    void detailsGoal(DetailsColumn& c, Editor& editor, const TrainTarget& t);
    void detailsCourse(DetailsColumn& c, Editor& editor, const TrainTarget& t);
    void detailsTrainingSettings(DetailsColumn& c, Editor& editor, const TrainTarget& t);
    void detailsTrain(DetailsColumn& c, Editor& editor, const TrainTarget& t);
    void detailsSessions(DetailsColumn& c, Editor& editor, const TrainTarget& t);
    void buildSessionDetails(Geometry& g, const LayoutMetrics& lm, Editor& editor, int id);
    const Widget* hit(const Geometry& g, double mx, double uiY) const;
    void activate(Editor& editor, const Widget& w);
    // Text fields: the skill name and the slot's training numbers.
    void beginEdit(const Widget& w);
    void commitEdit(Editor& editor);
    void cancelEdit() {
        _editId.clear();
        _editSlot.clear();
        _edit.end();
    }
    bool editing() const { return !_editId.empty(); }
    bool isEditing(const Widget& w) const { return editing() && w.id == _editId && w.arg == _editSlot; }
    bool editValid() const;

    bool _visible = false;
    std::string _sel;  // "n:<slotSpec>" (a network) or "s:<id>" (a session)
    std::string _pendingSelect;  // from show(), resolved on the next build
    bool _replay = false;  // session view: best replay instead of the live leader
    std::string _armed;  // id+arg of a button waiting for its confirming second click
    int _netScroll = 0, _sesScroll = 0;
    std::string _editId;  // field being edited ("" = none): "name", "trainPop", ...
    std::string _editSlot;  // slot spec it belongs to
    TextEdit _edit;
};

}  // namespace mech
