#include "game/level_catalog.h"
#include "terrain/level_check.h"
#include <algorithm>
#include <cctype>
#include <filesystem>

namespace mech {

namespace {
void scanDir(const std::string& dir, bool campaign, std::vector<LevelEntry>& out) {
    namespace fs = std::filesystem;
    std::error_code ec;
    std::vector<fs::path> files;
    for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec))
        if (it->is_regular_file(ec) && it->path().extension() == ".json") files.push_back(it->path());
    std::sort(files.begin(), files.end());
    for (const fs::path& f : files) {
        LevelEntry e;
        if (!e.terrain.loadFromFile(f.generic_string()) || e.terrain.level.requiredCount() == 0) continue;
        e.id = std::string(campaign ? "campaign/" : "user/") + f.stem().generic_string();
        e.path = f.generic_string();
        e.campaign = campaign;
        e.verified = levelVerified(e.terrain);
        out.push_back(std::move(e));
    }
}
}  // namespace

std::vector<LevelEntry> scanLevels(const std::string& campaignDir, const std::string& userDir) {
    std::vector<LevelEntry> out;
    scanDir(campaignDir, true, out);
    scanDir(userDir, false, out);
    return out;
}

std::string userLevelPath(const std::string& userDir, const std::string& name) {
    std::string stem;
    for (char c : name) {
        if (std::isalnum((unsigned char)c))
            stem += (char)std::tolower((unsigned char)c);
        else if (!stem.empty() && stem.back() != '_')
            stem += '_';
    }
    while (!stem.empty() && stem.back() == '_') stem.pop_back();
    if (stem.empty()) stem = "level";
    return (std::filesystem::path(userDir) / (stem + ".json")).generic_string();
}

}  // namespace mech
