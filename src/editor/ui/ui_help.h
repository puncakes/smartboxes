#pragma once
#include <string>

namespace mech {

// Tooltip texts for the editor UI. Each returns nullptr when there is no help.

// Properties-panel text field, by field name (e.g. "jointMaxSpeed").
const char* fieldHelp(const std::string& fieldName);
// Properties-panel button, by button id (e.g. "act:jointControl", "deletePart").
const char* buttonHelp(const std::string& buttonId);
// Render-tab widget, by widget id (e.g. "vis:3", "popMode").
const char* renderWidgetHelp(const std::string& widgetId);
// Fitness-editor footer buttons ("stopOnFall", "save", "load", "reset", "close",
// "remove", "enable") and presets ("preset:Walk 1m/s").
const char* fitnessButtonHelp(const std::string& key);
// Skills & Sessions window widgets ("train", "flip", "autoSave", ...); shown in its help strip.
const char* skillTrainerHelp(const std::string& id);

}  // namespace mech
