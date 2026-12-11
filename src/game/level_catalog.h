#pragma once

#include "terrain/terrain.h"
#include <string>
#include <vector>

namespace mech {

// One level the player can attempt: a terrain file with at least one required objective.
struct LevelEntry {
    std::string id;  // "campaign/01_first_steps", "user/my_level": the key of its progress record
    std::string path;
    bool campaign = false;  // shipped with the game (else one of the player's own)
    bool verified = false;  // its author won it as it is (levelVerified)
    TerrainDesign terrain;  // loaded; terrain.name is the title, terrain.level.brief the briefing
};

constexpr const char* kCampaignLevelDir = "levels";  // next to the binary, like examples/ and gfx/

// Every level in the campaign folder, then the player's own (profile "levels" folder), each in
// file-name order. Files that are not terrains or have nothing to win are left out.
std::vector<LevelEntry> scanLevels(const std::string& campaignDir, const std::string& userDir);

// File a level called `name` is saved to in `userDir` ("My Level!" -> userDir/my_level.json).
std::string userLevelPath(const std::string& userDir, const std::string& name);

}  // namespace mech
