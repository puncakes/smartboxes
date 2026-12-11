#pragma once
#include "terrain/terrain.h"
#include <string>
#include <vector>

namespace mech {

// What is wrong with a level as authored. `blocks`: it cannot be won (or attempted) like this;
// otherwise a remark about something that probably was not meant.
struct LevelProblem {
    bool blocks = false;
    std::string text;  // short: one line of the Terrain tab
};

// Checks a terrain's level elements against each other and the ground: objectives without what
// they need, doors without a switch, things below the kill line, a start over a gap.
// A terrain without level elements has no problems.
std::vector<LevelProblem> checkLevel(const TerrainDesign& terrain);

// Fingerprint of everything that decides how the level plays (ground, elements, objectives,
// rules; not its name, briefing or proof). The author's winning playtest stores it as
// LevelData::proof: a level is "verified" while the two still match.
std::string levelContentHash(const TerrainDesign& terrain);
bool levelVerified(const TerrainDesign& terrain);

}  // namespace mech
