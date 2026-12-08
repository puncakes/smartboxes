#pragma once
#include <string>

namespace mech {

// Tooltip text for a properties-panel text field (by its field name, e.g.
// "jointMaxSpeed"). Returns nullptr when there is no help for the field.
const char* fieldHelp(const std::string& fieldName);

} // namespace mech
