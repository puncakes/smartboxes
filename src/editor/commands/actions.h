#pragma once
// Buttons of the properties panels. A button's id names an action; the table in actions.cpp gives,
// per id, what a click does, whether the button shows as on, and its tooltip.
//
// Ids starting with "act:" that are not in the table belong to an area with its own dispatch,
// tried in this order: training sessions (SlotController::sessionAction), the test drive
// (TestDrive::action), then, only while no run is shown, controllers (SlotController::controllerAction).
// Their tooltips are in ui/ui_help.cpp (buttonHelp).
//
// Adding a button: one row in actions.cpp and one button in the layout with that id.
#include <string>

namespace mech {

class Editor;

struct ActionSpec {
    const char* id;
    bool prefix;  // id is a prefix; the rest of the button id is the argument (e.g. "act:parent:A:3")
    void (*run)(Editor&, const std::string& arg);
    bool (*isOn)(const Editor&, const std::string& arg);  // null = never shown as on
    const char* help;  // tooltip (null = none)
};

// The table row for a button id (exact ids before prefixes); `arg` receives the part after a prefix.
const ActionSpec* findAction(const std::string& id, std::string* arg = nullptr);

// Clicks the button. False: no such action, or it is not available while a run is shown.
bool runAction(Editor& editor, const std::string& id);
// Whether the button shows as on (highlighted).
bool actionIsOn(const Editor& editor, const std::string& id);
// Tooltip of a table action (null for ids outside the table).
const char* actionHelp(const std::string& id);
// While a run is shown only run-related buttons work: sessions, Skills & Sessions, save best, test panel.
bool actionAllowedWhileRunning(const std::string& id);

// Pick lists of the level designer (Builder::chooserRow). A list's id is "<name>" or
// "<name>.<index>" (objType.0 = the type of objective 0); the table in actions.cpp gives, per name,
// what is chosen now, what choosing a value does, and the tooltip. Buttons: "pick:<id>" opens or
// closes the list, "pickSet:<id>:<value>" chooses.
// The value chosen now ("" = none of the options).
std::string chooserValue(const Editor& editor, const std::string& id);
bool chooserOpen(const Editor& editor, const std::string& id);

}  // namespace mech
