// Robot tab, controllers: the list of controllers, a controller's page (skills, slots, peers).
#include "editor/ui/properties_builder.h"

namespace mech {
namespace props {

// Train tab: where a test drive starts. Its keys live in the test panel.
void Builder::testDriveSection() {
    if (!section("testDrive", "Test drive (manual control)")) return;
    fullButton("act:testDrive", "Test drive");
    const size_t n = design->testKeys.size();
    note(n == 0 ? "Hotkeys: none yet." : "Hotkeys: " + std::to_string(n) + " set.");
    note("Set keys while driving.");
}

// Buttons sharing one row evenly.
void Builder::buttonRow(const std::vector<std::pair<std::string, std::string>>& idLabels) {
    if (idLabels.empty()) return;
    const double gap = lm.wPct(4), x0 = out.px + lm.wPct(12);
    const double w = (lm.rightPanelW() - lm.wPct(24) - gap * (idLabels.size() - 1)) / idLabels.size();
    for (size_t i = 0; i < idLabels.size(); ++i)
        out.buttons.push_back(Button{idLabels[i].first, idLabels[i].second,
                                     UIRect{x0 + i * (w + gap), curY - lm.hPct(2), w, lm.hPct(14)}});
    curY -= lm.gapL();
}

// Robot overview: the controllers, main first. Rows select one (SelType::Subsystem).
void Builder::controllersSection() {
    const int n = (int)design->subsystems.size() + 1;
    if (!section("controllers", "Controllers", n)) return;
    const double rowW = lm.rightPanelW() - lm.wPct(20);
    for (int id : design->subsystemIds()) {
        const DesignSubsystem& s = *design->findSubsystem(id);
        std::string text = s.name + "  -  ";
        if (s.mode == DesignSubsystem::Mode::Switched)
            text += "master + " + std::to_string(s.skills.size()) + (s.skills.size() == 1 ? " skill" : " skills");
        else
            text += "single network";
        out.rows.push_back(
            ListRow{UIRect{out.px + lm.wPct(10), curY - lm.hPct(2), rowW, lm.hPct(16)}, id, SelType::Subsystem, text});
        curY -= lm.gapL();
    }
    fullButton("act:subAdd", "Add Controller");
    if (design->classicController()) note("One network drives the whole robot.");
}

// "Driven by: <controller>" on an item's page (only once there are subsystems).
void Builder::controllerRow() {
    if (!design || design->subsystems.empty()) return;
    const int sub = editor.selection().type == SelType::None ? -1 : editor.slots().selectionSubsystem();
    if (sub < 0) return;
    const DesignSubsystem* s = design->findSubsystem(sub);
    actButton("subsystemCycle", "Driven by: " + (s ? s->name : std::string("main")));
}

// One network slot: status line, then Train / File... / Clear (/ Remove for skills).
void Builder::slotRows(const TrainTarget& slot, const std::string& label, bool removable) {
    const std::string spec = slotSpec(slot);
    out.statics.push_back(StaticText{label, out.px + lm.wPct(12), curY, lm.fontSmall(), Theme::LabelText});
    out.statics.push_back(StaticText{slotStatus(editor.slots().slotFile(slot)), out.px + lm.wPct(100), curY,
                                     lm.fontSmall(), Theme::CaptionText});
    curY -= lm.gapL();
    std::vector<std::pair<std::string, std::string>> b = {
        {"act:train:" + spec, "Train"}, {"act:slotLoad:" + spec, "File..."}, {"act:slotClear:" + spec, "Clear"}};
    if (removable) b.push_back({"act:skillRemove:" + std::to_string(slot.skill), "Remove"});
    buttonRow(b);
}

void Builder::subsystemProps() {
    auto* s = design ? design->findSubsystem(editor.selection().id) : nullptr;
    if (!s) return;
    const bool isMain = s->id == 0, sw = s->mode == DesignSubsystem::Mode::Switched;
    crumb("Robot > Controller");
    title(s->name + (isMain ? "  (main)" : ""));
    if (!isMain) {
        addField("subName", "Name:", curY, s->name, s->id, lm.wPct(10));
        curY -= lm.gapL();
    }
    divider();
    if (isMain) {
        note("Drives every item no other");
        note("controller owns.");
    } else {
        int counts[kDesignItemKindCount] = {};
        for (int k = 0; k < kDesignItemKindCount; ++k)
            for (int id : s->members[k])
                if (design->itemExists((DesignItemKind)k, id)) ++counts[k];
        note("Owns " + std::to_string(counts[0]) + " parts, " + std::to_string(counts[1]) + " joints, " +
             std::to_string(counts[2] + counts[3] + counts[4] + counts[5]) + " attachments.");
        note("Assign items with 'Driven by' on");
        note("their pages (parts bring theirs).");
    }
    curY -= lm.gapXS();
    actButton("subMode", sw ? "Mode: master + skills" : "Mode: single network");
    actButton("subScope",
              s->scope == DesignSubsystem::Scope::All ? "Inputs: all robot sensors" : "Inputs: own items only");
    if (sw) fieldRow("subHold", "Hold (s):", formatFixed(s->holdTime, 2), s->id);
    fieldRow("subSignals", "Signals:", std::to_string(s->signalCount), s->id);
    if (!design->subsystems.empty()) {
        subhead("Reads from");
        curY -= lm.gapL();
        for (int id : design->subsystemIds()) {
            if (id == s->id) continue;
            const DesignSubsystem& p = *design->findSubsystem(id);
            const bool on = std::find(s->readPeers.begin(), s->readPeers.end(), id) != s->readPeers.end();
            toggleRow("act:subPeer:" + std::to_string(id), p.name, on);
        }
        note("Their signals (and active skill)");
        note("become inputs here.");
    }
    curY -= lm.gapS();

    const ControllerLayout drv = buildControllerLayout(*design, s->id, ControllerRole::Driver);
    subheadRule(sw ? "Master and skills" : "Network");
    note(std::string(sw ? "Each skill: " : "Network: ") + std::to_string(drv.networkInputs()) + " in / " +
         std::to_string(drv.networkOutputs()) + " out");
    if (!sw) {
        slotRows(TrainTarget{s->id, TrainTarget::Role::Single, 0}, "Network:", false);
    } else {
        const ControllerLayout mst = buildControllerLayout(*design, s->id, ControllerRole::Master);
        note("Master: " + std::to_string(mst.networkInputs()) + " in / " + std::to_string(mst.networkOutputs()) +
             " out (skill scores)");
        if (!s->skills.empty()) slotRows(TrainTarget{s->id, TrainTarget::Role::Master, 0}, "Master:", false);
        for (int k = 0; k < (int)s->skills.size(); ++k) {
            curY -= lm.gapXS();
            addField("skillName:" + std::to_string(k), "Skill " + std::to_string(k + 1) + ":", curY, s->skills[k].name,
                     s->id, lm.wPct(12));
            curY -= lm.gapL();
            slotRows(TrainTarget{s->id, TrainTarget::Role::Skill, k}, "File:", true);
        }
        fullButton("act:skillAdd", "Add Skill");
        if (s->skills.empty()) note("Add skills, train each, then the master.");
    }
    curY -= lm.gapS();
    if (!isMain) deleteButton("act:subDelete", "Delete Controller");
}

// Train tab: one-line state of every network and session, and the way into
// the Skills & Sessions window.
void Builder::skillsSummary() {
    if (!section("skills", "Skills & training sessions")) return;
    if (design) {
        int slots = 0, trained = 0;
        for (int id : design->subsystemIds())
            for (const TrainTarget& t : editor.slots().controllerSlots(id)) {
                ++slots;
                if (networkFileExists(editor.slots().slotFile(t))) ++trained;
            }
        note(std::to_string(slots) + (slots == 1 ? " network, " : " networks, ") + std::to_string(trained) +
             " trained");
    }
    const int n = editor.slots().sessions().activeCount();
    note(n == 0 ? std::string("No background sessions running")
                : std::to_string(n) +
                      (n == 1 ? " session training in the background" : " sessions training in the background"));
    fullButton("act:skills", "Open Skills & Sessions...  (K)");
}

}  // namespace props
}  // namespace mech
