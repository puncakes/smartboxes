#pragma once

#include <string>

namespace mech {
namespace profile {

// The player's folder: progress, their own levels. Default per platform (%APPDATA%\NeuralMech,
// ~/Library/Application Support/NeuralMech, $XDG_DATA_HOME/neuralmech or ~/.local/share/neuralmech;
// ./profile when none of those can be found). --profile DIR overrides it (tests, screenshots).
void setDir(const std::string& dir);
const std::string& dir();  // not created until something is written
// dir()/rel with forward slashes. create: make the folder the path lies in.
std::string path(const std::string& rel, bool create = false);

}  // namespace profile
}  // namespace mech
