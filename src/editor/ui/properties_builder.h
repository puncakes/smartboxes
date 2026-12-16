#pragma once
// Shared by the properties_*_tab.cpp files: the Builder that lays out one right-panel tab top to
// bottom. Its building blocks are defined here; each tab / page is a method defined in its own file.
#include "editor/ui/properties_layout.h"
#include "editor/editor.h"
#include "editor/commands/property_fields.h"
#include "editor/commands/actions.h"
#include "robot/robot_design.h"
#include "editor/ui/ui_text.h"
#include "editor/ui/ui_widgets.h"
#include "util/key_names.h"
#include "robot/controller_layout.h"
#include "robot/robot_brain.h"
#include <filesystem>
#include <sstream>
#include <functional>
#include <iomanip>
#include <cmath>
#include <algorithm>

namespace mech {
namespace props {

using Layout = PropertiesLayout::Layout;
using Field = PropertiesLayout::Field;
using Button = PropertiesLayout::Button;
using ListRow = PropertiesLayout::ListRow;
using Header = PropertiesLayout::Header;
using StaticText = PropertiesLayout::StaticText;
using Line = PropertiesLayout::Line;

// "walk.json", "not trained yet" or "no file".
inline std::string slotStatus(const std::string& path) {
    if (path.empty()) return "no file";
    const std::string leaf = std::filesystem::path(path).filename().string();
    return networkFileExists(path) ? leaf : leaf + " (not trained yet)";
}

// Display name of a part ("part<id>" if unnamed / missing).
inline std::string partName(const RobotDesign* d, int id) {
    const DesignPart* p = d ? d->findPart(id) : nullptr;
    if (!p) return "?" + std::to_string(id);
    return p->name.empty() ? "part" + std::to_string(id) : p->name;
}

// Lays out one right-panel tab top to bottom: each helper appends widgets at
// curY and (where noted) moves curY down.
struct Builder {
    const LayoutMetrics& lm;
    Editor& editor;
    const std::map<std::string, bool>& collapsed;
    RobotDesign* design;
    const EvolutionConfig& training;  // the Train tab's parameters
    Layout out;
    double curY = 0;

    Builder(const LayoutMetrics& lm_, Editor& editor_, double scroll, const std::map<std::string, bool>& collapsed_)
        : lm(lm_), editor(editor_), collapsed(collapsed_), design(&editor_.design()), training(editor_.training()) {
        out.px = lm.rightPanelX0();
        out.pyTop = lm.rightContentTop();
        const double clipBottom = lm.statusH() + lm.hPct(4);
        out.clip = UIRect{out.px, clipBottom, lm.rightPanelW(), out.pyTop - lm.gapXS() - clipBottom};
        curY = out.pyTop - lm.gapL() + scroll;
        out.startY = curY;
        out.isSimRunning = editor.isSimRunning();
    }

    // --- Building blocks -------------------------------------------------

    // Text at the left margin; does not advance.
    void label(const std::string& text, double font, const Color& color) {
        out.statics.push_back(StaticText{text, out.px + lm.wPct(10), curY, font, color});
    }
    void crumb(const std::string& text) {
        label(text, lm.fontTiny(), Theme::MutedText);
        curY -= lm.gapM();
    }  // "Robot > Part"
    void title(const std::string& text) {
        label(text, lm.fontMedium(), Theme::SelectionTitle);
        curY -= lm.gapL();
    }
    void subhead(const std::string& text) { label(text, lm.fontBody(), Theme::SubheadText); }
    // Divider under the title (does not advance).
    void divider() {
        out.lines.push_back(Line{out.px + lm.wPct(10), curY + lm.hPct(8), out.px + lm.rightPanelW() - lm.wPct(10),
                                 curY + lm.hPct(8), Theme::Divider});
    }
    // Sub-heading with a thin rule below it (part properties).
    void subheadRule(const std::string& text) {
        subhead(text);
        curY -= lm.gapS();
        out.lines.push_back(Line{out.px + lm.wPct(10), curY + lm.hPct(6), out.px + lm.rightPanelW() - lm.wPct(10),
                                 curY + lm.hPct(6), Color{0.20, 0.21, 0.27}});
        curY -= lm.gapS();
    }
    void note(const std::string& text) {
        out.statics.push_back(StaticText{text, out.px + lm.wPct(10), curY, lm.fontTiny(), Theme::MutedText});
        curY -= lm.gapM();
    }
    // Network cost of the selected item.
    void ioNote(int in, int outs) {
        note("Network: +" + std::to_string(in) + " input" + (in == 1 ? "" : "s") + ", +" + std::to_string(outs) +
             " output" + (outs == 1 ? "" : "s"));
    }

    // Labelled text field; the label sits at px+labelXOff on line labelY. Does not advance.
    void addField(const std::string& name, const std::string& label, double labelY, const std::string& value, int pid,
                  double labelXOff) {
        UIRect r{out.px + lm.wPct(100), labelY - lm.hPct(2), lm.rightPanelW() - lm.wPct(120), lm.fieldH()};
        out.fields.push_back(Field{name, label, r, value, pid, out.px + labelXOff, labelY});
        out.statics.push_back(StaticText{label, out.px + labelXOff, labelY, lm.fontSmall(), Theme::LabelText});
    }
    // Indented field on the current line (does not advance) / plus one row down.
    void field(const std::string& name, const std::string& label, const std::string& value, int pid = -1) {
        addField(name, label, curY, value, pid, lm.wPct(12));
    }
    void fieldRow(const std::string& name, const std::string& label, const std::string& value, int pid = -1) {
        field(name, label, value, pid);
        curY -= lm.gapL();
    }
    // The same for a field of `object`'s table (commands/property_fields.h): label, value and
    // formatting come from its row. `label` overrides the row's when the wording depends on context.
    template <typename T>
    void field(const T& object, const char* name, int pid = -1, const char* label = nullptr) {
        const ItemField<T>* f = fieldTable<T>().find(name);
        field(name, label ? label : f->label, formatFieldValue(f->get(object), f->decimals), pid);
    }
    template <typename T>
    void fieldRow(const T& object, const char* name, int pid = -1, const char* label = nullptr) {
        field(object, name, pid, label);
        curY -= lm.gapL();
    }

    void fullButton(const std::string& id, const std::string& label) {
        UIRect r{out.px + lm.wPct(12), curY - lm.hPct(2), lm.rightPanelW() - lm.wPct(24), lm.hPct(14)};
        out.buttons.push_back(Button{id, label, r});
        curY -= lm.gapL();
    }
    // Toggle/cycle button of the action table or an area dispatch ("act:<name>", commands/actions.h).
    void actButton(const std::string& name, const std::string& label) { fullButton("act:" + name, label); }
    // "Label  [On|Off]" row.
    void toggleRow(const std::string& id, const std::string& label, bool on) {
        out.statics.push_back(StaticText{label, out.px + lm.wPct(12), curY, lm.fontSmall(), Theme::LabelText});
        UIRect t{out.px + lm.wPct(100), curY - lm.hPct(2), lm.wPct(50), lm.hPct(14)};
        out.buttons.push_back(Button{id, on ? "On" : "Off", t});
        curY -= lm.gapL();
    }
    // Two buttons side by side (second optional); advances one row.
    void buttonPair(const std::string& id1, const std::string& label1, const std::string& id2,
                    const std::string& label2) {
        double w = (lm.rightPanelW() - lm.wPct(28)) / 2;
        out.buttons.push_back(Button{id1, label1, UIRect{out.px + lm.wPct(12), curY - lm.hPct(2), w, lm.hPct(14)}});
        if (!id2.empty())
            out.buttons.push_back(
                Button{id2, label2, UIRect{out.px + lm.wPct(16) + w, curY - lm.hPct(2), w, lm.hPct(14)}});
        curY -= lm.gapL();
    }
    // Small button right of a field on the current line.
    void sideButton(const std::string& id, const std::string& label) {
        out.buttons.push_back(
            Button{id, label, UIRect{out.px + lm.wPct(160), curY - lm.hPct(2), lm.wPct(50), lm.hPct(14)}});
    }
    // Tall delete button at the bottom of a selection's properties (does not advance).
    void deleteButton(const std::string& id, const std::string& label) {
        UIRect delR{out.px + lm.wPct(12), curY - lm.hPct(6), lm.rightPanelW() - lm.wPct(24), lm.hPct(18)};
        out.buttons.push_back(Button{id, label, delR});
    }

    // Parent selector: "Label  [Name (#id)  v]" plus, when open, an inline list
    // of parts (and "Pick on canvas"). `other` (joint's other body) is greyed out.
    void parentRow(const std::string& slot, const std::string& label, int partId, int other) {
        out.statics.push_back(StaticText{label, out.px + lm.wPct(12), curY, lm.fontSmall(), Theme::LabelText});
        const bool open = editor.tools().parentChooser == slot;
        UIRect r{out.px + lm.wPct(100), curY - lm.hPct(2), lm.rightPanelW() - lm.wPct(112), lm.hPct(14)};
        out.buttons.push_back(
            Button{"act:parentOpen:" + slot,
                   partName(design, partId) + " (#" + std::to_string(partId) + ")" + (open ? "  ^" : "  v"), r});
        curY -= lm.gapL();
        if (!open) return;
        const double x0 = out.px + lm.wPct(100), w = lm.rightPanelW() - lm.wPct(112);
        out.buttons.push_back(
            Button{"act:pickParent:" + slot, "Pick on canvas...", UIRect{x0, curY - lm.hPct(2), w, lm.hPct(14)}});
        curY -= lm.gapL();
        for (auto& p : design->parts) {
            const std::string name = partName(design, p.id) + " (#" + std::to_string(p.id) + ")";
            if (p.id == other) {
                out.statics.push_back(
                    StaticText{name + "  (other end)", x0 + lm.wPct(4), curY, lm.fontSmall(), Color{0.45, 0.46, 0.5}});
            } else {
                out.buttons.push_back(Button{"act:parent:" + slot + ":" + std::to_string(p.id), name,
                                             UIRect{x0, curY - lm.hPct(2), w, lm.hPct(14)}});
            }
            curY -= lm.gapL();
        }
        curY -= lm.gapXS();
    }

    // Pick list (the level designer): "Label  [Chosen  v]" and, while it is open, one row per
    // option under it. `id` names the list (commands/actions.h: chooserValue and the "pick:" /
    // "pickSet:" buttons); options are (value, label). `none`: what the button says when the value
    // chosen now is not among the options. An empty `label` makes the button as wide as the panel
    // (a list that adds something: "Add action...").
    using Options = std::vector<std::pair<std::string, std::string>>;
    void chooserRow(const std::string& id, const std::string& label, const Options& options,
                    const std::string& none = "pick one") {
        const std::string value = chooserValue(editor, id);
        std::string chosen = none;
        for (const auto& o : options)
            if (o.first == value) chosen = o.second;
        const bool open = chooserOpen(editor, id);
        const double x0 = out.px + (label.empty() ? lm.wPct(12) : lm.wPct(100));
        const double w = lm.rightPanelW() - (label.empty() ? lm.wPct(24) : lm.wPct(112));
        if (!label.empty())
            out.statics.push_back(StaticText{label, out.px + lm.wPct(12), curY, lm.fontSmall(), Theme::LabelText});
        out.buttons.push_back(
            Button{"pick:" + id, chosen + (open ? " ^" : " v"), UIRect{x0, curY - lm.hPct(2), w, lm.hPct(14)}});
        curY -= lm.gapL();
        if (!open) return;
        for (const auto& o : options) {
            out.buttons.push_back(Button{"pickSet:" + id + ":" + o.first, o.second,
                                         UIRect{x0 + lm.wPct(6), curY - lm.hPct(2), w - lm.wPct(6), lm.hPct(14)}});
            curY -= lm.gapL();
        }
        if (options.empty()) note("  (nothing to choose from yet)");
        curY -= lm.gapXS();
    }

    // Collapsible section header; returns true when open. Sections with more
    // than `autoCollapse` items start collapsed until toggled.
    bool section(const std::string& id, const std::string& title, int count = -1, int autoCollapse = 1000) {
        bool open = count < 0 || count <= autoCollapse;
        auto it = collapsed.find(id);
        if (it != collapsed.end()) open = !it->second;
        std::string text =
            std::string(open ? "- " : "+ ") + title + (count >= 0 ? " (" + std::to_string(count) + ")" : "");
        Header h{UIRect{out.px + lm.wPct(8), curY - lm.hPct(4), lm.rightPanelW() - lm.wPct(16), lm.hPct(16)},
                 text,
                 out.px + lm.wPct(14),
                 curY,
                 id,
                 open};
        out.headers.push_back(h);
        curY -= lm.gapL();
        return open;
    }

    // --- Tabs ------------------------------------------------------------

    void trainTab();
    void trainStats(const SimulationRunner& runner);
    void terrainTab();
    void generatorSection();  // shared by the Terrain tab and the designer's Ground page
    void biomeSection();
    void markersSection();  // spawn, finish, kill line, direction
    // The level designer (properties_designer.cpp): the selected element's card, else the mode's page.
    void designerPage();
    bool elementCard();  // false: nothing (or more than one element) is selected
    void groundPage();
    void gameplayPage();
    void sceneryPage();
    void storyPage();
    void settingsPage();
    void objectiveList();
    void levelCheck();  // problems, playtest, proof
    void robotTab();
    void robotOverview();
    void structureTree();
    void brainSection();
    void partProps();
    void multiPartProps();
    void jointProps();
    void thrusterProps();
    void sensorProps();
    void raySensorProps();
    void scannerProps();
    // Controllers (subsystems / skill libraries)
    void subsystemProps();
    void controllersSection();
    void controllerRow();  // "Driven by" cycle on a selected item
    void slotRows(const TrainTarget& slot, const std::string& label, bool removable);
    void trainTargetSection();
    void skillsSummary();
    void buttonRow(const std::vector<std::pair<std::string, std::string>>& idLabels);
    void testDriveSection();
    void testPanel();
};

}  // namespace props
}  // namespace mech
